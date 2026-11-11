/* Host simulation of the adaptive obstacle bypass (avoid_logic.c) inside the
 * real navigation core, driving the real motion planner and the real bypass
 * motion gate. No hardware is accessed and nothing here is a measurement of
 * the robot: the sonar, floor and motors are models.
 *
 * World: the line runs along x = 0 toward +y. The robot starts on it and
 * follows it toward an obstacle. Motion errors are the bench ones (encoders
 * over-read, true = 0.86 x encoder; true track 115 mm; a planner "left" turn
 * rotates the car physically right).
 *
 * Sonar model (the behaviour that defeated the stopped head scan):
 *   - a flat face returns its perpendicular (mirror) echo whenever the foot of
 *     the perpendicular lies on the face (plus a 15 mm corner tail) and the
 *     face normal is within 22 deg of the sonar axis, whatever the head angle;
 *   - a corner returns a weak echo within 10 deg of the axis, up to 50 cm;
 *   - otherwise a clean no-return. The head turns 19 deg right / 28 deg left
 *     for commanded 30 / 150, as estimated from the photos. */
#include "navigation_logic.h"
#include "avoid_logic.h"
#include "motion_plan.h"
#include "robot_time.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define DEG (PI / 180.0)
#define BEAM_MIRROR_DEG 22.0
#define BEAM_CORNER_DEG 10.0
#define MAX_BOXES 8

typedef struct
{
    double x0, x1, y0, y1;
    bool obstacle; /* counts for the collision check (arena walls do not) */
} Box;
typedef struct
{
    const char *name;
    Box boxes[MAX_BOXES];
    unsigned box_count;
    double start_y;       /* axle position at the start (robot on the line, heading +y) */
    double line_end_y;    /* the line exists for y below this */
    double decoy_x;       /* a second line parallel to the first at this x (0 = none) */
    bool imu;             /* compass valid: compass-closed turns */
    unsigned miss_every;  /* every n-th ping is lost (0 = none) */
    /* Events */
    int remove_box_at_stop;  /* remove box 0 once the car has stopped for it */
    double shift_box_at_stop; /* move box 0 this many mm toward the car once it has stopped */
    unsigned stop_in_state;  /* press STOP when the bypass reaches this AvoidState (0 = never) */
    unsigned sonar_dies_in_state; /* sonar stops answering probes from this AvoidState on */
    /* Expectations */
    bool expect_follow;      /* ends back in line following */
    unsigned expect_reason;  /* final avoid_reason */
    int expect_side;         /* 0 any, 1 left, 2 right */
    bool expect_passed;      /* ended beyond the obstacle (false for "obstacle gone") */
} Scenario;

typedef struct
{
    double x, y, heading; /* axle, mm; heading rad, left positive, 0 = +y */
    double left, right;   /* encoder mm */
} Pose;

static double head_physical(unsigned commanded)
{
    return commanded >= 90U ? (commanded - 90.0) * AVOID_HEAD_LEFT_PHYS_DEG / 60.0 * DEG
                            : -(90.0 - commanded) * AVOID_HEAD_RIGHT_PHYS_DEG / 60.0 * DEG;
}
static double wrap(double a)
{
    while (a > PI) a -= 2 * PI;
    while (a <= -PI) a += 2 * PI;
    return a;
}
/* True if the segment from (sx, sy) to (cx, cy) passes through the box interior. */
static bool through_box(const Box *b, double sx, double sy, double cx, double cy)
{
    for (int i = 1; i < 40; ++i)
    {
        double px = sx + (cx - sx) * i / 40.0, py = sy + (cy - sy) * i / 40.0;
        if (px > b->x0 + 2 && px < b->x1 - 2 && py > b->y0 + 2 && py < b->y1 - 2) return true;
    }
    return false;
}
/* Range in cm, or SCAN_RAW_NO_RETURN. */
static unsigned sonar(const Scenario *w, const Pose *p, unsigned head)
{
    double axis = p->heading + head_physical(head);
    double ax = -sin(axis), ay = cos(axis);
    double sx = p->x - AVOID_SENSOR_FORWARD_MM * sin(p->heading), sy = p->y + AVOID_SENSOR_FORWARD_MM * cos(p->heading);
    double best = 1e9;
    for (unsigned i = 0; i < w->box_count; ++i)
    {
        const Box *b = &w->boxes[i];
        /* Faces: outward normal (nx, ny), plane coordinate, extent along the face. */
        const double faces[4][5] = {{0, -1, b->y0, b->x0, b->x1}, {0, 1, b->y1, b->x0, b->x1},
                                    {-1, 0, b->x0, b->y0, b->y1}, {1, 0, b->x1, b->y0, b->y1}};
        for (unsigned f = 0; f < 4; ++f)
        {
            double nx = faces[f][0], ny = faces[f][1];
            double d = nx != 0 ? (sx - faces[f][2]) * nx : (sy - faces[f][2]) * ny;
            double along = nx != 0 ? sy : sx;
            if (d <= 0 || along < faces[f][3] - 15 || along > faces[f][4] + 15) continue;
            double off = acos(fmax(-1.0, fmin(1.0, -(ax * nx + ay * ny))));
            if (off <= BEAM_MIRROR_DEG * DEG && d < best) best = d;
        }
        const double corners[4][2] = {{b->x0, b->y0}, {b->x1, b->y0}, {b->x0, b->y1}, {b->x1, b->y1}};
        for (unsigned c = 0; c < 4; ++c)
        {
            double dx = corners[c][0] - sx, dy = corners[c][1] - sy, r = hypot(dx, dy);
            if (r < 1 || r > 500) continue;
            double off = acos(fmax(-1.0, fmin(1.0, (ax * dx + ay * dy) / r)));
            if (off <= BEAM_CORNER_DEG * DEG && r < best && !through_box(b, sx, sy, corners[c][0], corners[c][1])) best = r;
        }
    }
    if (best > 4000) return SCAN_RAW_NO_RETURN;
    unsigned cm = (unsigned)lround(best / 10.0);
    return cm < 2U ? 2U : cm;
}
static double body_clearance(const Scenario *w, const Pose *p)
{
    /* Body: half width 80, AVOID_BODY_FRONT_MM ahead and AVOID_BODY_REAR_MM behind the axle. */
    double least = 1e9;
    for (int i = -8; i <= 8; ++i)
        for (int j = 0; j <= 20; ++j)
        {
            double bx = i * 10.0, by = -AVOID_BODY_REAR_MM + j * (AVOID_BODY_FRONT_MM + AVOID_BODY_REAR_MM) / 20.0;
            double wx = p->x + bx * cos(p->heading) - by * sin(p->heading);
            double wy = p->y + bx * sin(p->heading) + by * cos(p->heading);
            for (unsigned k = 0; k < w->box_count; ++k)
            {
                const Box *b = &w->boxes[k];
                if (!b->obstacle) continue;
                double dx = fmax(fmax(b->x0 - wx, 0.0), wx - b->x1), dy = fmax(fmax(b->y0 - wy, 0.0), wy - b->y1);
                double d = hypot(dx, dy);
                if (d < least) least = d;
            }
        }
    return least;
}

typedef struct
{
    bool followed, stopped;
    unsigned reason, side, final_state;
    double least_clearance, max_lateral, end_x, end_y, end_heading, seconds;
    unsigned looks, safety_trips, line_early;
    unsigned edge_lo, edge_hi, end_lo, end_hi;
} Outcome;

static Outcome run(Scenario w)
{
    NavigationCore n;
    navigation_core_init(&n);
    MotionPlan plan = {0};
    RobotState s = {0};
    Pose p = {0, w.start_y, 0, 0, 0};
    Outcome out = {0};
    out.least_clearance = 1e9;
    s.encoder_valid = s.encoder_calibrated = 1;
    s.ultrasonic_enabled = 1;
    s.servo_pwm_status = 1;
    s.motor_stopped = 1;
    s.base_speed_dcms = 80;
    s.line_state = LINE_ON_TRACK;
    /* Perception model state. */
    unsigned head = 90, ping_counter = 0, valid_run = 0, quiet = 0, probe_pings = 0;
    unsigned last[3] = {0};
    uint16_t raw[5] = {0};
    uint8_t probe_serving = 0;
    uint32_t head_ready = 0, next_ping = 0, stopped_since = 0, leg_bad_since = 0;
    bool was_held = false, event_done = false, sonar_dead = false, stop_pressed = false;
    unsigned previous_peeks = 0;
    const double home = 123.0; /* compass heading on the line, degrees */
    for (uint32_t now = 1000; now < 400000U; now += 20U)
    {
        /* GP20 after the forward range has settled (as on the robot). */
        if (now == 1500U) s.is_running = 1;
        /* ---- events ---- */
        if (!event_done && n.state == NAV_SCAN && s.motor_stopped)
        {
            event_done = true;
            if (w.remove_box_at_stop) w.boxes[0].x0 = w.boxes[0].x1 = w.boxes[0].y0 = w.boxes[0].y1 = 1e6;
            w.boxes[0].y0 -= w.shift_box_at_stop;
        }
        if (w.sonar_dies_in_state && s.avoid_state == w.sonar_dies_in_state) sonar_dead = true;
        if (w.stop_in_state && s.avoid_state == w.stop_in_state && !stop_pressed)
        {
            stop_pressed = true; /* GP21: stop_mission() */
            ++s.control_epoch;
            s.is_running = 0;
            s.safety_stop = 1;
            s.probe_hold = 0;
            s.avoid_guard = AVG_NONE;
        }
        /* ---- compass and line sensors ---- */
        s.sweep_imu_ok = w.imu;
        double compass = fmod(home + SWEEP_IMU_LEFT_SIGN * p.heading / DEG + 3600.0, 360.0);
        s.sweep_imu_heading_cd = w.imu ? (uint16_t)lround(compass * 100.0) % 36000U : 0U;
        double ix = p.x - AVOID_IR_FORWARD_MM * sin(p.heading), iy = p.y + AVOID_IR_FORWARD_MM * cos(p.heading);
        bool on_line = (fabs(ix) < 10.0 && iy < w.line_end_y) || (w.decoy_x != 0 && fabs(ix - w.decoy_x) < 10.0);
        s.line_state = on_line ? LINE_ON_TRACK : LINE_LOST;
        s.line_timestamp_ms = now;
        /* ---- perception model: one ping every 60 ms ---- */
        bool held = s.probe_hold && s.is_running;
        if (held != was_held || (held && head != s.probe_head_deg))
        {
            unsigned target = held ? s.probe_head_deg : 90U, delta = target > head ? target - head : head - target;
            head = target;
            head_ready = now + (delta ? AVOID_SETTLE_BASE_MS + AVOID_SETTLE_PER_DEG_MS * delta : 0U);
            valid_run = quiet = probe_pings = 0;
            s.range_valid = s.range_open = 0;
            was_held = held;
        }
        if (held && s.probe_request_seq != probe_serving)
        {
            probe_serving = s.probe_request_seq;
            probe_pings = 0;
        }
        if ((int32_t)(now - head_ready) >= 0 && (int32_t)(now - next_ping) >= 0)
        {
            next_ping = now + 60U;
            unsigned cm = sonar(&w, &p, head);
            /* Lost pings during the bypass only: while following, the existing
             * mission rule already stops on a single missing echo. */
            if (w.miss_every && s.avoid_state != AV_IDLE && s.avoid_state != AV_DONE &&
                ++ping_counter % w.miss_every == 0U)
                cm = SCAN_RAW_NO_RETURN;
            if (held)
            {
                if (!sonar_dead && s.probe_result_seq != s.probe_request_seq && s.motor_stopped && !s.motion_busy)
                {
                    raw[probe_pings++] = (uint16_t)cm;
                    bool agree = s.probe_early && probe_pings == 3U;
                    for (unsigned i = 0; agree && i < 3U; ++i)
                        agree = raw[i] <= 400U && raw[i] + 2U >= raw[0] && raw[0] + 2U >= raw[i];
                    if (probe_pings >= AVOID_PROBE_PINGS || agree)
                    {
                        for (unsigned i = 0; i < 5U; ++i) s.probe_cm[i] = i < probe_pings ? raw[i] : 0U;
                        s.probe_count = probe_pings;
                        s.probe_result_seq = s.probe_request_seq;
                        s.probe_timestamp_ms = now;
                        probe_pings = 0;
                    }
                }
            }
            else
            {
                bool leg = s.is_running && s.avoid_guard == AVG_LEG;
                bool provisional = false;
                if (cm <= 400U)
                {
                    last[0] = last[1];
                    last[1] = last[2];
                    last[2] = cm;
                    if (valid_run < 3U) ++valid_run;
                    quiet = 0;
                }
                else
                {
                    provisional = leg && valid_run == 3U && quiet == 0U && s.range_valid &&
                                  robot_sample_age_ms(now, s.range_timestamp_ms) <= 200U;
                    if (!provisional) valid_run = 0;
                    if (quiet < 3U) ++quiet;
                }
                if (!provisional)
                {
                    unsigned a = last[0], b = last[1], c = last[2];
                    unsigned median = a > b ? (b > c ? b : a > c ? c : a) : (a > c ? a : b > c ? c : b);
                    s.range_valid = valid_run == 3U;
                    s.front_distance_cm = s.range_valid ? median : 0U;
                    s.range_open = !s.range_valid && quiet >= 3U;
                    s.range_timestamp_ms = now;
                }
            }
        }
        /* ---- navigation ---- */
        s.navigation_timestamp_ms = now;
        navigation_core_step(&n, &s, ACT_LINE_FOLLOW, now);
        if (s.avoid_state == AV_PEEK_AHEAD || s.avoid_state == AV_PEEK_IN)
        {
            if (n.avoid.peeks != previous_peeks) ++out.looks;
            previous_peeks = n.avoid.peeks;
        }
        /* ---- watchdog model (safety_task range rule) ---- */
        if (s.is_running)
        {
            bool scanning = s.nav_state == NAV_SCAN || s.nav_state == NAV_OBSTACLE_STOP;
            bool bad = !scanning && (!s.range_valid || robot_sample_age_ms(now, s.range_timestamp_ms) > 300U ||
                                     s.front_distance_cm <= 15U);
            if (s.avoid_guard == AVG_LEG)
            {
                bool close = s.range_valid && s.front_distance_cm <= AVOID_LEG_WATCHDOG_CM;
                if (avoid_leg_range_ok(&s, now)) leg_bad_since = 0;
                else if (!leg_bad_since) leg_bad_since = now;
                bad = close || (leg_bad_since && now - leg_bad_since > 300U);
            }
            else
            {
                leg_bad_since = 0;
                if (avoid_range_exempt(&s)) bad = false;
            }
            /* Counted during the bypass only: line following keeps its own rule
             * (a valid forward range), which the bypass does not change. */
            if (bad && n.state != NAV_FAULT && s.avoid_state != AV_IDLE && s.avoid_state != AV_DONE)
            {
                if (!out.safety_trips && getenv("BYPASS_TRACE"))
                    fprintf(stderr, "%s: watchdog at %u ms nav %u bypass %u guard %u valid %u open %u front %u age %u\n",
                            w.name, (unsigned)now, (unsigned)n.state, (unsigned)s.avoid_state, (unsigned)s.avoid_guard,
                            (unsigned)s.range_valid, (unsigned)s.range_open, (unsigned)s.front_distance_cm,
                            (unsigned)robot_sample_age_ms(now, s.range_timestamp_ms));
                ++out.safety_trips;
            }
        }
        /* ---- motion gate, planner and chassis ---- */
        bool mission_gate = s.avoid_guard == AVG_NONE;
        bool permitted = avoid_motion_permitted(&s, now, &n.request) ||
            (mission_gate && s.is_running && !s.safety_stop && s.range_valid &&
             robot_sample_age_ms(now, s.range_timestamp_ms) <= 300U &&
             s.front_distance_cm > (n.request.mode == MOTION_TURN ? 15U : 25U));
        int16_t lt = 0, rt = 0;
        motion_plan_update(&plan, &n.request, s.left_distance_mm, s.right_distance_mm, now, permitted,
                           ROBOT_TRACK_WIDTH_MM, &lt, &rt);
        double dl = lt * 0.02, dr = rt * 0.02;
        double pl = dl * 0.86, pr = dr * 0.86, ds = (pl + pr) / 2.0;
        double dpsi = SWEEP_CHASSIS_TURN_SIGN * (pr - pl) / 115.0, mid = p.heading + dpsi / 2.0;
        p.x -= ds * sin(mid);
        p.y += ds * cos(mid);
        p.heading = wrap(p.heading + dpsi);
        p.left += dl;
        p.right += dr;
        s.left_distance_mm = (int32_t)lround(p.left);
        s.right_distance_mm = (int32_t)lround(p.right);
        s.motion_sequence = plan.sequence;
        s.motion_busy = plan.active;
        s.motion_failed = plan.failed;
        s.motion_timestamp_ms = now;
        if (lt || rt) stopped_since = 0;
        else if (!stopped_since) stopped_since = now;
        s.motor_stopped = stopped_since && now - stopped_since >= 140U;
        /* ---- checks ---- */
        double clearance = body_clearance(&w, &p);
        if (clearance < out.least_clearance) out.least_clearance = clearance;
        if (fabs(p.x) > out.max_lateral) out.max_lateral = fabs(p.x);
        if (clearance <= 0.0)
        {
            fprintf(stderr, "%s: collision at x %.0f y %.0f heading %.0f, bypass state %u\n", w.name, p.x, p.y,
                    p.heading / DEG, (unsigned)s.avoid_state);
            assert(false);
        }
        out.seconds = (now - 1000U) / 1000.0;
        if (n.state == NAV_FOLLOW && s.avoid_state == AV_DONE)
        {
            out.followed = true;
            break;
        }
        if (now > 1500U && (n.state == NAV_FAULT || n.state == NAV_DISARMED) && s.motor_stopped &&
            n.request.mode == MOTION_STOP)
        {
            out.stopped = true;
            break;
        }
    }
    out.reason = s.avoid_reason;
    out.side = s.avoid_side;
    out.final_state = s.avoid_state;
    out.end_x = p.x;
    out.end_y = p.y;
    out.end_heading = p.heading / DEG;
    out.line_early = s.avoid_line_early;
    out.edge_lo = s.avoid_edge_lo_mm;
    out.edge_hi = s.avoid_edge_hi_mm;
    out.end_lo = s.avoid_end_lo_mm;
    out.end_hi = s.avoid_end_hi_mm;
    /* Whatever happened, the bypass has let go of the head and the motion gate. */
    assert(!s.probe_hold && s.avoid_guard == AVG_NONE);
    printf("  %-34s %s in %5.1f s, reason %2u, side %u, looks %2u, least clearance %3.0f mm, max offset %3.0f mm, "
           "end x %4.0f y %4.0f heading %4.0f\n",
           w.name, out.followed ? "FOLLOW " : out.stopped ? "STOPPED" : "TIMEOUT", out.seconds, out.reason, out.side,
           out.looks, out.least_clearance > 1e8 ? 999.0 : out.least_clearance, out.max_lateral, out.end_x, out.end_y,
           out.end_heading);
    assert(out.followed || out.stopped); /* never an endless search */
    assert(out.followed == w.expect_follow);
    assert(out.reason == w.expect_reason);
    if (w.expect_side) assert(out.side == (unsigned)w.expect_side);
    assert(out.safety_trips == 0U); /* the watchdog rule never fired on a route the bypass chose */
    if (out.followed)
    {
        assert(s.is_running && !s.safety_stop && !s.motion_failed);
        if (w.expect_passed)
        {
            double far_end = 0;
            for (unsigned i = 0; i < w.box_count; ++i)
                if (w.boxes[i].obstacle && fabs(w.boxes[i].x0 + w.boxes[i].x1) < 400 && w.boxes[i].y1 > far_end)
                    far_end = w.boxes[i].y1;
            assert(fabs(out.end_x) <= 40.0);         /* back on the line */
            assert(fabs(out.end_heading) <= 20.0);   /* roughly along it; the follower takes over */
            assert(out.end_y - AVOID_BODY_REAR_MM > far_end); /* the whole car is past the obstacle */
            assert(out.least_clearance >= 15.0);     /* the body kept clear of it */
            assert(out.max_lateral <= AVOID_LATERAL_MAX_MM + 60.0);
        }
    }
    else assert(!s.is_running && s.safety_stop);
    return out;
}

/* Arena walls 2 m away on every side, so each travel direction has an echo. */
static void arena(Scenario *w)
{
    const Box walls[4] = {{-2100, -2000, -1000, 4000, false}, {2000, 2100, -1000, 4000, false},
                          {-2100, 2100, 3500, 3600, false}, {-2100, 2100, -1100, -1000, false}};
    for (unsigned i = 0; i < 4; ++i) w->boxes[w->box_count++] = walls[i];
}
static Scenario base(const char *name, double width, double depth, double centre)
{
    Scenario w = {0};
    w.name = name;
    /* Near face 600 mm ahead of the starting axle position. */
    w.boxes[0] = (Box){centre - width / 2, centre + width / 2, 600, 600 + depth, true};
    w.box_count = 1;
    w.line_end_y = 1e9;
    w.imu = true;
    w.expect_follow = true;
    w.expect_reason = AVR_COMPLETED;
    w.expect_passed = true;
    return w;
}

int main(void)
{
    Scenario w;
    Outcome o;
    puts("Adaptive bypass simulation (models, not robot measurements):");
    /* Boxes of different width and depth, centred and offset. */
    w = base("box 125 x 200, centred", 125, 200, 0);
    arena(&w);
    o = run(w);
    /* The near edge is bracketed by the sideways looks: 62 mm from the line. */
    assert(o.edge_hi && o.edge_lo < 63U + 45U && o.edge_hi + 1U >= 62U);
    /* The far end is bracketed by the crossing looks: length 200 mm. */
    assert(o.end_hi && o.end_lo <= 200U + 30U && o.end_hi + 25U >= 200U);
    w = base("box 215 x 200, centred", 215, 200, 0);
    arena(&w);
    (void)run(w);
    w = base("box 100 x 100, 30 mm right", 100, 100, 30);
    arena(&w);
    (void)run(w);
    w = base("thin board 300 x 20", 300, 20, 0);
    arena(&w);
    (void)run(w);
    w = base("long box 150 x 450", 150, 450, 0);
    arena(&w);
    o = run(w);
    assert(o.looks >= 5U); /* several "has it ended?" looks */
    w = base("wide box 380 x 150", 380, 150, 0);
    arena(&w);
    (void)run(w);
    /* No arena walls: sideways and beyond the obstacle nothing is in range. */
    w = base("open floor (no walls)", 150, 200, 0);
    (void)run(w);
    /* Encoder turns when the compass is not valid at the obstacle stop. */
    w = base("no compass: encoder turns", 150, 200, 0);
    w.imu = false;
    arena(&w);
    (void)run(w);
    /* Every seventh ping lost: an isolated missing echo never reads as clear. */
    w = base("every 7th echo missing", 150, 200, 0);
    w.miss_every = 7;
    arena(&w);
    (void)run(w);
    /* A wall close on the preferred side: measured facing it, then the other side. */
    w = base("wall 28 cm to the left", 150, 200, 0);
    w.boxes[w.box_count++] = (Box){-330, -280, -500, 2500, true};
    arena(&w);
    w.expect_side = 2;
    o = run(w);
    w = base("wall 28 cm to the right", 150, 200, 0);
    w.boxes[w.box_count++] = (Box){280, 330, -500, 2500, true};
    arena(&w);
    w.expect_side = 1;
    (void)run(w);
    /* Walls on both sides: stop, never squeeze through. */
    w = base("walls both sides", 150, 200, 0);
    w.boxes[w.box_count++] = (Box){-330, -280, -500, 2500, true};
    w.boxes[w.box_count++] = (Box){280, 330, -500, 2500, true};
    arena(&w);
    w.expect_follow = false;
    w.expect_reason = AVR_SIDES_BLOCKED;
    (void)run(w);
    /* Obstacle wider than the sideways limit on both sides. */
    w = base("barrier 1.6 m wide", 1600, 100, 0);
    arena(&w);
    w.expect_follow = false;
    w.expect_reason = AVR_LATERAL_LIMIT;
    (void)run(w);
    /* Obstacle longer than the travel limit. */
    w = base("obstacle 1.4 m long", 150, 1400, 0);
    arena(&w);
    w.expect_follow = false;
    w.expect_reason = AVR_ALONG_LIMIT;
    (void)run(w);
    /* Obstacle taken away while the car stands in front of it: continue. */
    w = base("obstacle removed", 150, 200, 0);
    arena(&w);
    w.remove_box_at_stop = 1;
    w.expect_reason = AVR_OBSTACLE_GONE;
    w.expect_passed = false;
    o = run(w);
    assert(o.max_lateral < 5.0 && o.seconds < 12.0);
    /* Obstacle pushed to 9 cm after the stop: short reverse, then the bypass. */
    w = base("obstacle pushed close", 150, 200, 0);
    arena(&w);
    w.shift_box_at_stop = 140;
    (void)run(w);
    /* The line stops before the far side of the obstacle: bounded search, then stop. */
    w = base("line ends behind the obstacle", 150, 200, 0);
    arena(&w);
    w.line_end_y = 700;
    w.expect_follow = false;
    w.expect_reason = AVR_LINE_NOT_FOUND;
    o = run(w);
    assert(o.seconds < AVOID_TIME_LIMIT_MS / 1000.0);
    /* A second line 15 cm to the side: crossed early, not mistaken for the route. */
    w = base("second line 15 cm to the left", 150, 200, 0);
    arena(&w);
    w.decoy_x = -150;
    o = run(w);
    if (o.side == 1U) assert(o.line_early);
    w = base("second line 15 cm to the right", 150, 200, 0);
    arena(&w);
    w.boxes[w.box_count++] = (Box){-330, -280, -500, 2500, true}; /* forces the right side */
    w.decoy_x = 150;
    w.expect_side = 2;
    o = run(w);
    assert(o.line_early);
    /* Sonar stops answering during a look: stop with the reason, no guess. */
    w = base("sonar silent during a look", 150, 200, 0);
    arena(&w);
    w.sonar_dies_in_state = AV_PEEK_AHEAD;
    w.expect_follow = false;
    w.expect_reason = AVR_PROBE_TIMEOUT;
    (void)run(w);
    /* STOP (GP21) while alongside the obstacle. */
    w = base("STOP pressed alongside", 150, 200, 0);
    arena(&w);
    w.stop_in_state = AV_ALONG;
    w.expect_follow = false;
    w.expect_reason = AVR_STOPPED;
    (void)run(w);
    w = base("STOP pressed during a turn", 150, 200, 0);
    arena(&w);
    w.stop_in_state = AV_TURN_IN;
    w.expect_follow = false;
    w.expect_reason = AVR_STOPPED;
    (void)run(w);
    puts("Adaptive bypass: boxes 100-380 mm wide and 20-450 mm long passed without contact and the line "
         "reacquired; blocked sides, oversize obstacles, a lost line, a silent sonar and STOP all end stopped "
         "with a reason (simulated).");
    return 0;
}
