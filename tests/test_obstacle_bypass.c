/* Obstacle bypass against a simulated car, box and tape.
 *
 * Same car model as tests/test_width_probe.c (turn slip, 0.86 odometry,
 * chassis turning the "wrong" way for the planner, sideways slide on every
 * turn), plus what the bypass needs:
 *   - the box is a rectangle with depth; obstacles are a list of rectangles;
 *   - the sonar hears any face it is within accept_cd of square to, while
 *     its (beam-shifted) position is in front of that face or less than the
 *     range-scaled spill past it: the probe's front-face model, on every face;
 *   - a drive can be stopped part way (MOTION_STOP), as the bypass does on
 *     the tape;
 *   - the car body (150 mm ahead of the axle, 50 behind, 160 wide) is checked
 *     against every obstacle at every tick: nearest gap and any contact.
 * World: x along the line, y to the car's LEFT (CCW +); the tape runs along
 * y = tape_y. Planner side 0 (a planner-positive turn) is the car's right,
 * world -y, because chassis_sign is -1. */
#include "obstacle_bypass.h"
#include "width_probe.h"
#include "navigation_logic.h"
#include "fixed_math.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

bool barcode_is_active(void) { return false; }

#define SENSOR_FWD 78
#define BODY_FRONT 150
#define BODY_REAR 50
#define BODY_HALF 80
#define MAX_RECTS 4

typedef struct
{
    int32_t x0, x1, y0, y1; /* mm, x0 < x1, y0 < y1 */
} Rect;

static const ObstacleBypass *cur_bypass; /* the bypass under test, for align_err_cd */

typedef struct
{
    Rect rect[MAX_RECTS];
    unsigned rects;
    int32_t tape_y;
    bool tape;
    int64_t x_um, y_um;
    int32_t theta_cd;
    int32_t slip_permille, slip_neg_permille;
    int chassis_sign;
    int32_t push_um;
    int32_t align_err_cd;  /* extra heading error on the turn onto the line (bypass in BP_ALIGN) */
    int32_t align_push_um; /* the turn onto the line also slides the car this far along y */
    int32_t ahead_err_cd;  /* extra heading error on the turn back to the line heading after the side-step */
    int32_t accept_cd;
    int32_t odom_true_permille;
    unsigned noise;
    uint32_t rng;
    /* motion in progress */
    uint16_t seq_done;
    uint32_t busy_until;
    int32_t enc_mm, diff_mm;
    int64_t x0_um, y0_um, x1_um, y1_um;
    int32_t enc0_mm, enc1_mm;
    uint32_t drive_t0, drive_ms;
    int32_t turn_th0, turn_th1, diff0_mm, diff1_mm;
    uint32_t turn_t0, turn_ms;
    unsigned pings[3], ping_n;
    /* outcome */
    double min_gap_mm;
    bool contact;
    unsigned drives, turns;
    double path_mm;
    RobotState s;
    MotionRequest r;
} Sim;

static uint32_t rnd(Sim *w)
{
    w->rng = w->rng * 1103515245U + 12345U;
    return (w->rng >> 16) & 0x7fffU;
}
static int32_t wrap(int32_t d)
{
    while (d > 18000) d -= 36000;
    while (d <= -18000) d += 36000;
    return d;
}

/* Pose at time now (interpolated through a running drive / turn). */
static void pose(const Sim *w, uint32_t now, double *x, double *y, int32_t *th, int32_t *enc, int32_t *diff)
{
    *x = (double)w->x_um / 1000.0;
    *y = (double)w->y_um / 1000.0;
    *th = w->theta_cd;
    *enc = w->enc_mm;
    *diff = w->diff_mm;
    if (w->drive_ms && now - w->drive_t0 < w->drive_ms)
    {
        double f = (double)(now - w->drive_t0) / w->drive_ms;
        *x = (w->x0_um + (w->x1_um - w->x0_um) * f) / 1000.0;
        *y = (w->y0_um + (w->y1_um - w->y0_um) * f) / 1000.0;
        *enc = w->enc0_mm + (int32_t)((w->enc1_mm - w->enc0_mm) * f);
    }
    if (w->turn_ms && now - w->turn_t0 < w->turn_ms)
    {
        double f = (double)(now - w->turn_t0) / w->turn_ms;
        *th = wrap(w->turn_th0 + (int32_t)(wrap(w->turn_th1 - w->turn_th0) * f));
        *diff = w->diff0_mm + (int32_t)((w->diff1_mm - w->diff0_mm) * f);
    }
}

/* ---- Sonar ---------------------------------------------------------------- */
static unsigned sonar_cm(const Sim *w, uint32_t now)
{
    double x, y;
    int32_t th, enc, diff;
    pose(w, now, &x, &y, &th, &enc, &diff);
    double c = cos(th * M_PI / 18000.0), s = sin(th * M_PI / 18000.0);
    double sx = x + SENSOR_FWD * c, sy = y + SENSOR_FWD * s;
    /* Beam aimed toward the probe's side 2 (as on the car): shift the
     * effective sensor point across the car, as test_width_probe.c does. */
    double ex = sx + w->chassis_sign * WP_BEAM_SHIFT_MM * -s, ey = sy + w->chassis_sign * WP_BEAM_SHIFT_MM * c;
    double best = 4000.0;
    for (unsigned i = 0; i < w->rects; ++i)
    {
        const Rect *q = &w->rect[i];
        /* faces: facing -x (x0), +x (x1), -y (y0), +y (y1); the sonar must
         * look against the face normal within accept_cd */
        struct { int32_t look_cd; double d, lat, lo, hi; } f[4] = {
            {0, q->x0 - sx, ey, q->y0, q->y1},
            {18000, sx - q->x1, ey, q->y0, q->y1},
            {9000, q->y0 - sy, ex, q->x0, q->x1},
            {-9000, sy - q->y1, ex, q->x0, q->x1},
        };
        for (unsigned k = 0; k < 4U; ++k)
        {
            if (labs((long)wrap(th - f[k].look_cd)) >= w->accept_cd || f[k].d <= 0) continue;
            double spill = f[k].d * WP_EDGE_SPILL_PERMILLE / 1000.0;
            if (f[k].lat < f[k].lo - spill || f[k].lat > f[k].hi + spill) continue;
            if (f[k].d < best) best = f[k].d;
        }
    }
    return best >= 4000.0 ? 400U : (unsigned)((best + 5) / 10);
}

/* ---- Body clearance --------------------------------------------------------- */
static double seg_point(double ax, double ay, double bx, double by, double px, double py)
{
    double dx = bx - ax, dy = by - ay, l = dx * dx + dy * dy;
    double t = l > 0 ? ((px - ax) * dx + (py - ay) * dy) / l : 0;
    t = t < 0 ? 0 : t > 1 ? 1 : t;
    double qx = ax + t * dx - px, qy = ay + t * dy - py;
    return sqrt(qx * qx + qy * qy);
}
static bool inside_body(const double bx[4], const double by[4], double px, double py)
{
    bool pos = false, neg = false;
    for (unsigned i = 0; i < 4U; ++i)
    {
        unsigned j = (i + 1U) % 4U;
        double cr = (bx[j] - bx[i]) * (py - by[i]) - (by[j] - by[i]) * (px - bx[i]);
        if (cr > 0) pos = true;
        if (cr < 0) neg = true;
    }
    return !(pos && neg);
}
static void check_body(Sim *w, uint32_t now)
{
    double x, y;
    int32_t th, enc, diff;
    pose(w, now, &x, &y, &th, &enc, &diff);
    double c = cos(th * M_PI / 18000.0), s = sin(th * M_PI / 18000.0);
    static const double fx[4] = {BODY_FRONT, BODY_FRONT, -BODY_REAR, -BODY_REAR};
    static const double fy[4] = {BODY_HALF, -BODY_HALF, -BODY_HALF, BODY_HALF};
    double bx[4], by[4];
    for (unsigned i = 0; i < 4U; ++i)
    {
        bx[i] = x + fx[i] * c - fy[i] * s;
        by[i] = y + fx[i] * s + fy[i] * c;
    }
    for (unsigned k = 0; k < w->rects; ++k)
    {
        const Rect *q = &w->rect[k];
        double rx[4] = {q->x0, q->x1, q->x1, q->x0}, ry[4] = {q->y0, q->y0, q->y1, q->y1};
        double gap = 1e9;
        for (unsigned i = 0; i < 4U; ++i)
        {
            if (inside_body(bx, by, rx[i], ry[i]) ||
                (bx[i] > q->x0 && bx[i] < q->x1 && by[i] > q->y0 && by[i] < q->y1))
                w->contact = true;
            for (unsigned j = 0; j < 4U; ++j)
            {
                unsigned jn = (j + 1U) % 4U;
                double g1 = seg_point(bx[j], by[j], bx[jn], by[jn], rx[i], ry[i]);
                double g2 = seg_point(rx[j], ry[j], rx[jn], ry[jn], bx[i], by[i]);
                if (g1 < gap) gap = g1;
                if (g2 < gap) gap = g2;
            }
        }
        if (gap < w->min_gap_mm) w->min_gap_mm = gap;
    }
}

/* ---- Motion and sensing --------------------------------------------------- */
static void apply_motion(Sim *w, uint32_t now)
{
    if (w->r.sequence == w->seq_done) return;
    w->seq_done = w->r.sequence;
    if (w->r.mode == MOTION_STOP)
    {
        /* Stop a drive where it is (the bypass stops on the tape). */
        if (w->drive_ms && now - w->drive_t0 < w->drive_ms)
        {
            double x, y;
            int32_t th, enc, diff;
            pose(w, now, &x, &y, &th, &enc, &diff);
            w->path_mm -= hypot((w->x1_um - w->x0_um) / 1000.0, (w->y1_um - w->y0_um) / 1000.0) -
                          hypot(x - w->x0_um / 1000.0, y - w->y0_um / 1000.0);
            w->x_um = w->x1_um = (int64_t)(x * 1000.0);
            w->y_um = w->y1_um = (int64_t)(y * 1000.0);
            w->enc_mm = w->enc1_mm = enc;
            w->drive_ms = 0;
        }
        if (w->turn_ms && now - w->turn_t0 < w->turn_ms)
        {
            double x, y;
            int32_t th, enc, diff;
            pose(w, now, &x, &y, &th, &enc, &diff);
            w->theta_cd = w->turn_th1 = th;
            w->diff_mm = w->diff1_mm = diff;
            w->turn_ms = 0;
        }
        w->busy_until = now;
        return;
    }
    if (w->r.mode == MOTION_TURN)
    {
        int32_t slip = w->r.angle_ddeg < 0 && w->slip_neg_permille ? w->slip_neg_permille : w->slip_permille;
        int32_t phys = (int32_t)((int64_t)w->r.angle_ddeg * 10 * slip / 1000);
        if (cur_bypass && cur_bypass->state == BP_ALIGN)
        {
            phys += w->align_err_cd;
            w->y_um += w->align_push_um;
        }
        if (cur_bypass && cur_bypass->state == BP_TURN_AHEAD) phys += w->ahead_err_cd;
        w->turn_th0 = w->theta_cd;
        w->diff0_mm = w->diff_mm;
        w->turn_t0 = now;
        w->turn_ms = 300U + (uint32_t)abs(w->r.angle_ddeg);
        w->theta_cd = w->turn_th1 = wrap(w->theta_cd + w->chassis_sign * phys);
        w->diff_mm = w->diff1_mm = w->diff_mm + w->r.angle_ddeg * 120 / 573;
        w->y_um += (int64_t)w->push_um * abs(w->r.angle_ddeg) / WP_TURN_90_DDEG;
        w->busy_until = now + 400U + (uint32_t)abs(w->r.angle_ddeg);
        ++w->turns;
    }
    else if (w->r.mode == MOTION_DISTANCE)
    {
        double c = cos(w->theta_cd * M_PI / 18000.0), s = sin(w->theta_cd * M_PI / 18000.0);
        double true_mm = (double)w->r.distance_mm * w->odom_true_permille / 1000.0;
        w->x0_um = w->x_um;
        w->y0_um = w->y_um;
        w->enc0_mm = w->enc_mm;
        w->drive_t0 = now;
        w->drive_ms = (uint32_t)abs(w->r.distance_mm) * 10U;
        w->x_um = w->x1_um = w->x_um + (int64_t)(true_mm * 1000.0 * c);
        w->y_um = w->y1_um = w->y_um + (int64_t)(true_mm * 1000.0 * s);
        w->enc_mm = w->enc1_mm = w->enc_mm + w->r.distance_mm;
        w->busy_until = now + 300U + w->drive_ms;
        w->path_mm += fabs(true_mm);
        ++w->drives;
    }
}
static void ir(const Sim *w, uint32_t now, bool *left, bool *right)
{
    double x, y;
    int32_t th, enc, diff;
    pose(w, now, &x, &y, &th, &enc, &diff);
    double c = cos(th * M_PI / 18000.0), s = sin(th * M_PI / 18000.0);
    /* As on the car (21 Nov): "Right IR" is the middle module, on the centre
     * line; "Left IR" sits BP_IR_SPACING_MM to the car's physical right
     * (world y is the car's left). */
    double iy = y + WP_IR_FORWARD_MM * s;
    *right = w->tape && fabs(iy - w->tape_y) <= 9.0;
    *left = w->tape && fabs(iy - BP_IR_SPACING_MM * c - w->tape_y) <= 9.0;
}
static void sense(Sim *w, uint32_t now)
{
    bool busy = (int32_t)(now - w->busy_until) < 0;
    w->s.motion_sequence = w->seq_done;
    w->s.motion_busy = busy;
    w->s.motor_stopped = (int32_t)(now - w->busy_until) >= 150;
    double x, y;
    int32_t th, enc, diff;
    pose(w, now, &x, &y, &th, &enc, &diff);
    w->s.left_distance_mm = enc + diff / 2;
    w->s.right_distance_mm = enc + diff / 2 - diff;
    bool l, r;
    ir(w, now, &l, &r);
    w->s.line_left = l;
    w->s.line_right = r;
    w->s.line_state = l && r ? LINE_ON_TRACK : l ? LINE_LEFT : r ? LINE_RIGHT : LINE_LOST;
    if (now % 60U == 0U)
    {
        unsigned cm = sonar_cm(w, now);
        if (w->noise)
        {
            unsigned roll = rnd(w) % 100U;
            if (roll < 10U && cm > 1U && cm < 400U) --cm;
            else if (roll < 20U && cm < 399U) ++cm;
            else if (roll < 23U) cm = cm < 394U ? cm + 6U : 400U;
        }
        w->pings[0] = w->pings[1];
        w->pings[1] = w->pings[2];
        w->pings[2] = cm;
        if (w->ping_n < 3U) ++w->ping_n;
        unsigned a = w->pings[0], b = w->pings[1], c = w->pings[2];
        unsigned med = a > b ? (b > c ? b : a > c ? c : a) : (a > c ? a : b > c ? c : b);
        w->s.range_valid = 1;
        w->s.front_distance_cm = w->ping_n < 3U ? cm : med;
        w->s.range_timestamp_ms = now;
    }
    w->s.navigation_timestamp_ms = now;
    w->s.sweep_imu_ok = 0;
}

/* Box: face 200 mm ahead of the sonar, `depth` deep, `right`/`left` mm either
 * side of the car's start (world y = start_y). */
static void init(Sim *w, int32_t range, int32_t right, int32_t left, int32_t depth)
{
    memset(w, 0, sizeof(*w));
    int32_t face_x = SENSOR_FWD + range;
    w->rect[0] = (Rect){face_x, face_x + depth, -right, left};
    w->rects = 1;
    w->tape = true;
    w->slip_permille = 1084; /* 830 planner units = 90 deg */
    w->chassis_sign = -1;
    w->accept_cd = 2000;
    w->odom_true_permille = 860;
    w->push_um = -(int32_t)WP_SLIDE_START_DMM * 50; /* slides toward side 1 as on the car */
    w->rng = 11;
    w->min_gap_mm = 1e9;
}

typedef struct
{
    ObstacleBypassState st;
    unsigned reason;
    double end_x, end_y, end_deg, gap;
    bool on_tape, contact, right_on;
    unsigned side;
    double seconds;
} Outcome;

static unsigned gap_state;
static Outcome run_bypass(Sim *w, const ObstacleBypassInput *in, ObstacleBypass *b)
{
    uint32_t now = 1000;
    sense(w, now);
    w->s.is_running = 1;
    memset(b, 0, sizeof(*b));
    cur_bypass = b;
    obstacle_bypass_start(b, in, now);
    ObstacleBypassState st = BP_LOOK;
    uint8_t cursor = 0;
    for (unsigned tick = 0; tick < BP_TIME_LIMIT_MS / 20U + 200U; ++tick)
    {
        now += 20U;
        sense(w, now);
        st = obstacle_bypass_step(b, &w->s, &w->r, now);
        ObstacleBypassLog rec;
        while (obstacle_bypass_next_log(b, &cursor, &rec))
            if (getenv("BP_TRACE"))
                printf("      log k%u side%u flag%u turns%u a%d b%d c%d d%d | car (%lld, %lld) %.1f deg\n", rec.kind,
                       rec.side, rec.flag, rec.turns, rec.a, rec.b, rec.c, rec.d, (long long)(w->x_um / 1000),
                       (long long)(w->y_um / 1000), wrap(w->theta_cd) / 100.0);
        if (st == BP_DONE || st == BP_FAILED) break;
        assert(obstacle_bypass_motion_ok(&w->s, &w->r, now) || w->r.mode == MOTION_STOP);
        apply_motion(w, now);
        double before = w->min_gap_mm;
        check_body(w, now);
        if (w->min_gap_mm < before) gap_state = b->state;
    }
    Outcome o;
    o.st = st;
    o.reason = b->reason;
    o.end_x = w->x_um / 1000.0;
    o.end_y = w->y_um / 1000.0 - w->tape_y;
    o.end_deg = wrap(w->theta_cd) / 100.0;
    o.gap = w->min_gap_mm;
    o.contact = w->contact;
    o.on_tape = w->s.line_left || w->s.line_right;
    o.right_on = w->s.line_right && !w->s.line_left;
    o.side = b->side;
    o.seconds = (now - 1000U) / 1000.0;
    return o;
}

/* Inputs as the width probe would give them (true edges +/- err). */
static ObstacleBypassInput probe_input(const Sim *w, int32_t err0, int32_t err1)
{
    ObstacleBypassInput in;
    obstacle_bypass_default_input(&in);
    in.edges_known = true;
    int32_t car_y = (int32_t)(w->y_um / 1000);
    in.edge_mm[0] = car_y - w->rect[0].y0 + err0; /* side 0 = car's right = world -y */
    in.edge_mm[1] = w->rect[0].y1 - car_y + err1;
    in.width_mm = in.edge_mm[0] + in.edge_mm[1];
    return in;
}

static unsigned failures;
/* Body-to-box gap the bypass must keep: nominal runs, and runs with large
 * turn errors or slide (which come straight off the lane margin). */
#define GAP_NOMINAL 50.0
#define GAP_PERTURBED 25.0
static double min_gap = GAP_NOMINAL;
/* Off-line end allowed: the search found the tape by turning, so the car
 * sits on it at an angle and a few cm out; the line follower takes over. */
static bool loose_end;
static void expect_ok(const char *name, Sim *w, const ObstacleBypassInput *in, int want_side)
{
    ObstacleBypass b;
    Outcome o = run_bypass(w, in, &b);
    double box_end = w->rect[0].x1;
    bool ok = o.st == BP_DONE && o.reason == BPR_OK && !o.contact && o.gap >= min_gap && (loose_end ? fabs(o.end_deg) <= 20.0 : fabs(o.end_y) <= 15.0 && fabs(o.end_deg) <= 12.0 && o.right_on) && o.on_tape && o.end_x > box_end && (want_side < 0 || (int)o.side == want_side);
    printf("%-40s %s side %u  gap %5.1f mm  end y %+5.1f mm %+5.1f deg, %4.0f mm past the box  "
           "%u turns %u drives path %4.0f mm  %4.1f s%s\n",
           name, o.st == BP_DONE ? "DONE" : "FAIL", o.side, o.gap, o.end_y, o.end_deg, o.end_x - box_end, w->turns,
           w->drives, w->path_mm, o.seconds, ok ? "" : "  <-- BAD");
    if (!ok)
        printf("    state %d reason %u contact %d on tape %d, nearest in state %u\n", o.st, o.reason, o.contact,
               o.on_tape, gap_state);
    if (!ok) printf("    end IR: left %d right %d (want only Right IR, the middle one)\n", w->s.line_left, w->s.line_right);
    failures += !ok;
}
static void expect_fail(const char *name, Sim *w, const ObstacleBypassInput *in, unsigned reason)
{
    ObstacleBypass b;
    Outcome o = run_bypass(w, in, &b);
    bool ok = o.st == BP_FAILED && o.reason == reason && !o.contact && w->r.mode == MOTION_STOP;
    printf("%-40s state %d reason %u (want %u)  gap %5.1f mm%s\n", name, o.st, o.reason, reason, o.gap,
           ok ? "" : "  <-- BAD");
    failures += !ok;
}

/* Mission: line following meets the box, the width probe measures it, the
 * bypass goes round, line following carries on past the box. */
static void mission(int32_t right, int32_t left, int32_t depth)
{
    Sim w;
    init(&w, 400, right, left, depth);
    NavigationCore n;
    navigation_core_init(&n);
    w.s.is_running = 1;
    w.s.base_speed_dcms = 60;
    uint32_t now = 1000;
    bool probed = false, bypassed = false, resumed = false;
    double resume_x = 0;
    for (unsigned tick = 0; tick < 30000U; ++tick, now += 20U)
    {
        sense(&w, now);
        /* Line following: straight ahead at the commanded speed. */
        if (w.r.mode == MOTION_SPEED && w.r.left_dcms > 0)
        {
            double v = (w.r.left_dcms + w.r.right_dcms) / 2.0 * 0.02; /* mm per tick */
            double c = cos(w.theta_cd * M_PI / 18000.0), s = sin(w.theta_cd * M_PI / 18000.0);
            w.x_um += (int64_t)(v * 1000.0 * c);
            w.y_um += (int64_t)(v * 1000.0 * s);
            w.enc_mm += (int32_t)(v * 1000.0 / w.odom_true_permille);
            w.busy_until = now + 200U;
        }
        navigation_core_step(&n, &w.s, ACT_LINE_FOLLOW, now);
        if (w.s.width_probe_active) probed = true;
        if (w.s.bypass_active)
        {
            bypassed = true;
            assert(obstacle_bypass_motion_ok(&w.s, &n.request, now));
        }
        if (bypassed && !w.s.bypass_active && w.s.nav_state == NAV_FOLLOW && !resumed)
        {
            resumed = true;
            resume_x = w.x_um / 1000.0;
        }
        w.r = n.request;
        apply_motion(&w, now);
        check_body(&w, now);
        if (!w.s.is_running) break;
        /* The sim's line following drives straight (no steering), so only the
         * hand-over and the first 10 cm of following are checked. */
        if (resumed && w.x_um / 1000.0 > resume_x + 100.0) break;
    }
    bool ok = probed && bypassed && resumed && w.s.is_running && w.s.nav_state == NAV_FOLLOW && !w.contact &&
              n.bypass.reason == BPR_OK && w.s.width_probe_state == WP_DONE && w.x_um / 1000.0 > w.rect[0].x1;
    printf("mission %3ld x %3ld mm box: probe %u width %u cm, bypass reason %u side %u, follows on at x %4.0f "
           "(box ends %ld), gap %5.1f mm%s\n",
           (long)(right + left), (long)depth, (unsigned)w.s.width_probe_state, (unsigned)w.s.apparent_width_cm,
           (unsigned)n.bypass.reason, (unsigned)n.bypass.side, resume_x, (long)w.rect[0].x1, w.min_gap_mm,
           ok ? "" : "  <-- BAD");
    failures += !ok;
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    Sim w;
    ObstacleBypassInput in;
    /* The three boxes from the 20 Nov room, about as deep as wide, centred. */
    static const int32_t boxes[][2] = {{105, 105}, {162, 162}, {200, 200}, {162, 80}, {105, 300}};
    for (unsigned i = 0; i < sizeof(boxes) / sizeof(boxes[0]); ++i)
    {
        char name[64];
        init(&w, 200, boxes[i][0] / 2, boxes[i][0] - boxes[i][0] / 2, boxes[i][1]);
        in = probe_input(&w, 0, 0);
        snprintf(name, sizeof(name), "%ld wide x %ld deep, centred", (long)boxes[i][0], (long)boxes[i][1]);
        expect_ok(name, &w, &in, 0); /* tie: side 0 (right) */
    }
    /* Off-centre: the shorter side-step is taken, either way. */
    init(&w, 200, 40, 122, 160);
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, 4 cm on the right", &w, &in, 0);
    init(&w, 200, 122, 40, 160);
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, 4 cm on the left", &w, &in, 1);
    /* Perturbed runs: errors the car cannot see eat into the margin. */
    min_gap = GAP_PERTURBED;
    /* Probe error: edges 2 cm short (the car passes nearer). */
    init(&w, 200, 81, 81, 160);
    in = probe_input(&w, -20, -20);
    expect_ok("162 box, edges read 2 cm short", &w, &in, -1);
    /* Car stopped 2.5 cm off the tape (probe start = car). */
    init(&w, 200, 81, 81, 160);
    w.tape_y = 25;
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, car 2.5 cm right of the tape", &w, &in, 0);
    init(&w, 200, 81, 81, 160);
    w.tape_y = -25;
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, car 2.5 cm left of the tape", &w, &in, 0);
    /* Turn errors: 90 deg commands 5 % long / short, and uneven left/right. */
    static const int32_t slips[][2] = {{1140, 0}, {1030, 0}, {1084, 1040}, {1084, 1130}};
    for (unsigned i = 0; i < 4U; ++i)
    {
        char name[64];
        init(&w, 200, 81, 81, 160);
        w.slip_permille = slips[i][0];
        w.slip_neg_permille = slips[i][1];
        in = probe_input(&w, 0, 0);
        snprintf(name, sizeof(name), "162 box, turn slip %ld / %ld", (long)slips[i][0], (long)slips[i][1]);
        expect_ok(name, &w, &in, 0);
    }
    /* More sideways slide per turn (3 cm per few moves), both ways. */
    init(&w, 200, 81, 81, 160);
    w.push_um = -8000;
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, 8 mm slide per turn (to side 1)", &w, &in, 0);
    init(&w, 200, 81, 81, 160);
    w.push_um = 8000;
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, 8 mm slide per turn (to side 0)", &w, &in, 0);
    /* Car not square to the line at the start (4 deg), sonar noise. */
    init(&w, 200, 81, 81, 160);
    w.theta_cd = 400;
    w.noise = 1;
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, car 4 deg off, sonar noise", &w, &in, 0);
    /* The turn onto the line comes out 6 deg off: the IR misses the tape,
     * the small search turns find it. */
    init(&w, 200, 81, 81, 160);
    w.align_err_cd = 600;
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, turn onto the line 6 deg off", &w, &in, 0);
    init(&w, 200, 81, 81, 160);
    w.align_err_cd = -600;
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, turn onto the line -6 deg off", &w, &in, 0);
    /* 21 Nov 18:46 field run: on the way in the tape came under the IR much
     * earlier than the car expected and was not taken. Here the tape is 15 cm
     * nearer the passing side than the car thinks (start / slide error). */
    init(&w, 200, 81, 81, 160);
    w.tape_y = -150;
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, tape 15 cm nearer than expected", &w, &in, 0);
    /* 21 Nov field run, 16.2 cm box: the turn onto the line left the car
     * square to it but ~2 cm beside it, neither IR on the tape. The search
     * turns (+-20 deg) must find it, either side. */
    static const int32_t pushes[] = {25000, -25000, 35000, -35000};
    for (unsigned i = 0; i < 4U; ++i)
    {
        char name[64];
        init(&w, 200, 81, 81, 160);
        w.align_push_um = pushes[i];
        in = probe_input(&w, 0, 0);
        snprintf(name, sizeof(name), "162 box, last turn slides %+ld mm", (long)(pushes[i] / 1000));
        loose_end = true;
        expect_ok(name, &w, &in, 0);
        loose_end = false;
    }
    /* 21 Nov 19:19 field run: the first look, sonar just past the face, read
     * clear beside the box: the car was ~15 deg off square and the flat side
     * bounced the ping away. Square-up must find the side and fix the heading.
     * + = drifting away from the box (15-18 deg, cone 12 deg), - = toward it
     * (8-10 deg, cone narrowed so the side still goes silent). Toward the box
     * the 33 cm drive alongside already costs ~6 cm of lane before the first
     * look, so those runs only have to stay clear of the box (5 mm); without
     * the square-up they drive into it. */
    static const int32_t offs[] = {1500, -1000, 1800, -800};
    static const int32_t cones[] = {1200, 600, 1200, 500};
    for (unsigned i = 0; i < 4U; ++i)
    {
        char name[64];
        init(&w, 200, 81, 81, 160);
        w.accept_cd = cones[i];
        w.ahead_err_cd = offs[i];
        in = probe_input(&w, 0, 0);
        snprintf(name, sizeof(name), "162 box, %+ld deg off at look 1, cone %ld", (long)(offs[i] / 100), (long)(cones[i] / 100));
        min_gap = offs[i] < 0 ? 5.0 : GAP_PERTURBED;
        expect_ok(name, &w, &in, 0);
    }
    for (unsigned i = 0; i < 2U; ++i)
    {
        char name[64];
        init(&w, 200, 100, 100, 200);
        w.accept_cd = cones[i];
        w.ahead_err_cd = offs[i];
        in = probe_input(&w, 0, 0);
        snprintf(name, sizeof(name), "200 box, %+ld deg off at look 1, cone %ld", (long)(offs[i] / 100), (long)(cones[i] / 100));
        min_gap = offs[i] < 0 ? 5.0 : GAP_PERTURBED;
        expect_ok(name, &w, &in, 0);
    }
    min_gap = GAP_PERTURBED;
    /* A box shallower than the first look's 3 cm: one step more than needed. */
    init(&w, 200, 81, 81, 20);
    in = probe_input(&w, 0, 0);
    expect_ok("162 wide x 2 cm deep", &w, &in, 0);
    /* A deep box: the first look still hears its side, one more step. */
    init(&w, 200, 52, 53, 450);
    in = probe_input(&w, 0, 0);
    expect_ok("105 wide x 450 deep (extra looks)", &w, &in, 0);
    /* Something beside the car on the right: the bypass goes left. */
    init(&w, 200, 81, 81, 160);
    w.rect[w.rects++] = (Rect){-150, 150, -330, -280};
    in = probe_input(&w, 0, 0);
    expect_ok("162 box, wall 28 cm to the right", &w, &in, 1);
    min_gap = GAP_NOMINAL;
    /* Probe off: assumed 12 cm edges, default side. */
    init(&w, 200, 81, 81, 160);
    obstacle_bypass_default_input(&in);
    expect_ok("probe off, 162 box (assumed edges)", &w, &in, BP_DEFAULT_SIDE);
    /* Failures stop the car with a reason. */
    init(&w, 200, 81, 81, 160);
    w.rect[w.rects++] = (Rect){-150, 150, -330, -280};
    w.rect[w.rects++] = (Rect){-150, 150, 280, 330};
    in = probe_input(&w, 0, 0);
    expect_fail("walls on both sides", &w, &in, BPR_NO_ROOM_SIDE);
    init(&w, 200, 81, 81, 160);
    w.tape = false;
    in = probe_input(&w, 0, 0);
    if (BP_LINE_SEEK_FOREVER)
    {
        /* No window on the way in: still driving in for the tape when the
         * run ends (well past the old 150 s limit), never given up. */
        ObstacleBypass nb;
        Outcome o = run_bypass(&w, &in, &nb);
        bool ok = o.st == BP_DIAG && !o.contact && nb.seek_more && w.r.mode == MOTION_DISTANCE;
        printf("%-40s state %d seek_more %u car (%lld, %lld) mm%s\n", "no tape beyond the box: keeps seeking", o.st,
               (unsigned)nb.seek_more, (long long)(w.x_um / 1000), (long long)(w.y_um / 1000), ok ? "" : "  <-- BAD");
        failures += !ok;
    }
    else
        expect_fail("no tape beyond the box", &w, &in, BPR_NO_LINE);
    init(&w, 200, 52, 53, 1400);
    in = probe_input(&w, 0, 0);
    expect_fail("box 1.4 m deep", &w, &in, BPR_TOO_LONG);
    /* The box was taken away: carry on following. */
    init(&w, 200, 81, 81, 160);
    w.rects = 0;
    in = probe_input(&w, 0, 0);
    {
        ObstacleBypass b;
        Outcome o = run_bypass(&w, &in, &b);
        printf("%-40s state %d reason %u, %u moves\n", "box removed before the bypass", o.st, o.reason, w.turns + w.drives);
        failures += !(o.st == BP_DONE && o.reason == BPR_GONE && w.turns + w.drives == 0U);
    }
    /* Whole mission through navigation_logic.c. */
    mission(52, 53, 105);
    mission(81, 81, 162);
    mission(100, 100, 200);
    mission(40, 122, 160);
    if (failures)
    {
        printf("test_obstacle_bypass: %u FAILED\n", failures);
        return 1;
    }
    puts("test_obstacle_bypass: all passed");
    return 0;
}
