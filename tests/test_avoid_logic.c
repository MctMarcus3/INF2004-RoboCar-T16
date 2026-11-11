/* Adaptive bypass decisions (avoid_logic.c) stepped directly: the motion gate
 * for each guard, the status words sent to the dashboard, the assess / scan /
 * plan decisions (continue, stop, reverse, side), confirmation of a clear
 * look, stale and missing sensor data, compass turns, limits and STOP.
 * "--vectors" prints status words for the desktop decoder test. */
#include "avoid_logic.h"
#include "navigation_logic.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NR SCAN_RAW_NO_RETURN
typedef void (*World)(unsigned deg, uint16_t raw[5]);
typedef struct
{
    AvoidCore a;
    RobotState s;
    MotionRequest r;
    uint32_t now;
    World world;       /* answers scan probes; NULL = the sonar never answers */
    const uint16_t (*looks)[5]; /* scripted batches for looks at head 90 */
    unsigned look_count, look_at, probes;
    bool hold_motion;  /* primitives stay busy (the car is still moving) */
    bool fresh_range;  /* keep the forward range timestamp current */
    int32_t heading_cd; /* physical heading for compass turns */
    unsigned stops_seen, distance_requests;
    int last_distance;
} Rig;

static void box(unsigned deg, uint16_t raw[5])
{
    for (unsigned i = 0; i < 5; ++i) raw[i] = deg >= 60U && deg <= 130U ? 22U : NR;
}
static void box_left_neighbour(unsigned deg, uint16_t raw[5])
{
    for (unsigned i = 0; i < 5; ++i) raw[i] = deg >= 145U ? 35U : deg >= 60U && deg <= 120U ? 22U : NR;
}
static void box_right_neighbour(unsigned deg, uint16_t raw[5])
{
    for (unsigned i = 0; i < 5; ++i) raw[i] = deg <= 35U ? 35U : deg >= 60U && deg <= 120U ? 22U : NR;
}
static void box_both_neighbours(unsigned deg, uint16_t raw[5])
{
    for (unsigned i = 0; i < 5; ++i) raw[i] = deg <= 35U || deg >= 145U ? 35U : deg >= 60U && deg <= 120U ? 22U : NR;
}
static void box_left_faulty(unsigned deg, uint16_t raw[5])
{
    for (unsigned i = 0; i < 5; ++i) raw[i] = deg > 130U ? 0U : deg >= 60U ? 22U : NR;
}
static void box_right_neighbour_left_faulty(unsigned deg, uint16_t raw[5])
{
    for (unsigned i = 0; i < 5; ++i) raw[i] = deg <= 35U ? 35U : deg > 120U ? 0U : deg >= 60U ? 22U : NR;
}
static void box_close(unsigned deg, uint16_t raw[5])
{
    for (unsigned i = 0; i < 5; ++i) raw[i] = deg >= 50U && deg <= 140U ? 9U : NR;
}
static void garbage(unsigned deg, uint16_t raw[5])
{
    (void)deg;
    for (unsigned i = 0; i < 5; ++i) raw[i] = i == 2U ? 22U : 0U;
}
static void empty(unsigned deg, uint16_t raw[5])
{
    (void)deg;
    for (unsigned i = 0; i < 5; ++i) raw[i] = NR;
}

static void rig_init(Rig *g, World world)
{
    memset(g, 0, sizeof(*g));
    g->now = 10000;
    g->world = world;
    g->fresh_range = true;
    g->s.is_running = 1;
    g->s.ultrasonic_enabled = g->s.encoder_calibrated = g->s.encoder_valid = 1;
    g->s.servo_pwm_status = 1;
    g->s.motor_stopped = 1;
    g->s.range_valid = 1;
    g->s.front_distance_cm = 22;
    g->s.line_state = LINE_LOST;
    g->s.nav_state = NAV_SCAN;
    avoid_begin(&g->a, &g->s, g->now);
}
static unsigned tick(Rig *g)
{
    g->now += 20U;
    if (g->fresh_range) g->s.range_timestamp_ms = g->now;
    g->s.navigation_timestamp_ms = g->now;
    g->s.sweep_imu_heading_cd = (uint16_t)(((g->heading_cd % 36000) + 36000) % 36000);
    /* Perception: one batch per request, answered on the next release. */
    if (g->s.probe_hold && g->s.probe_result_seq != g->s.probe_request_seq)
    {
        bool answered = false;
        if (g->s.probe_head_deg == 90U && g->looks && g->look_at < g->look_count)
        {
            memcpy(g->s.probe_cm, g->looks[g->look_at++], sizeof(g->s.probe_cm));
            answered = true;
        }
        else if (g->world && !(g->looks && g->s.avoid_state >= AV_PEEK_AHEAD))
        {
            g->world(g->s.probe_head_deg, g->s.probe_cm);
            answered = true;
        }
        if (answered)
        {
            g->s.probe_count = 5;
            g->s.probe_result_seq = g->s.probe_request_seq;
            ++g->probes;
        }
    }
    uint16_t before = g->r.sequence;
    unsigned out = avoid_step(&g->a, &g->s, &g->r, g->now);
    g->s.nav_state = avoid_nav_state(&g->a);
    if (g->r.sequence != before)
    {
        if (g->r.mode == MOTION_STOP) ++g->stops_seen;
        if (g->r.mode == MOTION_DISTANCE)
        {
            ++g->distance_requests;
            g->last_distance = g->r.distance_mm;
        }
    }
    /* Chassis: primitives finish at once unless the test holds them. */
    if (g->r.mode == MOTION_SPEED)
    {
        /* Compass turn: 2 degrees per release in the commanded direction. */
        bool left = g->r.right_dcms * SWEEP_CHASSIS_TURN_SIGN > 0;
        assert(g->r.left_dcms == -g->r.right_dcms && g->s.avoid_guard == AVG_PIVOT);
        g->heading_cd += (left ? 200 : -200) * SWEEP_IMU_LEFT_SIGN;
        g->s.motion_busy = 1;
        g->s.motor_stopped = 0;
        g->s.motion_sequence = g->r.sequence;
    }
    else if (g->r.sequence != g->s.motion_sequence && !g->hold_motion)
    {
        if (g->r.mode == MOTION_DISTANCE)
        {
            g->s.left_distance_mm += g->r.distance_mm;
            g->s.right_distance_mm += g->r.distance_mm;
        }
        g->s.motion_sequence = g->r.sequence;
        g->s.motion_busy = 0;
        g->s.motor_stopped = 1;
    }
    else if (g->r.mode == MOTION_STOP)
    {
        g->s.motion_busy = 0;
        g->s.motor_stopped = 1;
        g->s.motion_sequence = g->r.sequence;
    }
    else if (g->hold_motion && g->r.sequence != g->s.motion_sequence)
    {
        g->s.motion_busy = 1;
        g->s.motor_stopped = 0;
    }
    return out;
}
/* Steps until the bypass reaches the state, ends, or the bound runs out. */
static unsigned run_to(Rig *g, unsigned state, unsigned limit)
{
    unsigned out = AVOID_RUNNING;
    for (unsigned i = 0; i < limit && out == AVOID_RUNNING && g->a.state != state; ++i) out = tick(g);
    return out;
}
static void finished_cleanly(const Rig *g)
{
    assert(!g->s.probe_hold && g->s.avoid_guard == AVG_NONE); /* head and motion gate released */
}

static void gate_tests(void)
{
    RobotState s = {0};
    MotionRequest stop = {0}, turn = {0}, spin = {0}, forward = {0}, reverse = {0}, drive = {0};
    turn.mode = MOTION_TURN;
    turn.angle_ddeg = 830;
    turn.speed_dcms = 60;
    spin.mode = MOTION_SPEED;
    spin.left_dcms = -50;
    spin.right_dcms = 50;
    forward.mode = reverse.mode = MOTION_DISTANCE;
    forward.distance_mm = 200;
    reverse.distance_mm = -70;
    forward.speed_dcms = reverse.speed_dcms = 70;
    drive.mode = MOTION_SPEED;
    drive.left_dcms = drive.right_dcms = 80;
    s.is_running = s.ultrasonic_enabled = s.encoder_calibrated = 1;
    s.servo_pwm_status = 1;
    s.nav_state = NAV_BYPASS;
    s.navigation_timestamp_ms = s.range_timestamp_ms = 5000;
    const MotionRequest *all[] = {&turn, &spin, &forward, &reverse, &drive};
    /* Outside the bypass this gate permits nothing (the mission gate decides). */
    s.avoid_guard = AVG_NONE;
    assert(!avoid_motion_permitted(&s, 5000, &stop));
    for (unsigned i = 0; i < 5; ++i) assert(!avoid_motion_permitted(&s, 5000, all[i]));
    /* Standing look: nothing moves. */
    s.avoid_guard = AVG_HOLD;
    assert(avoid_motion_permitted(&s, 5000, &stop));
    for (unsigned i = 0; i < 5; ++i) assert(!avoid_motion_permitted(&s, 5000, all[i]));
    assert(avoid_range_exempt(&s));
    /* Turn on the spot: rotation only, without any forward range. */
    s.avoid_guard = AVG_PIVOT;
    assert(avoid_motion_permitted(&s, 5000, &turn) && avoid_motion_permitted(&s, 5000, &spin));
    assert(!avoid_motion_permitted(&s, 5000, &forward) && !avoid_motion_permitted(&s, 5000, &reverse) &&
           !avoid_motion_permitted(&s, 5000, &drive));
    spin.right_dcms = 40; /* unequal wheels would translate */
    assert(!avoid_motion_permitted(&s, 5000, &spin));
    spin.left_dcms = -(AVOID_SPEED_LIMIT_DCMS + 10);
    spin.right_dcms = AVOID_SPEED_LIMIT_DCMS + 10;
    assert(!avoid_motion_permitted(&s, 5000, &spin));
    assert(avoid_range_exempt(&s));
    /* Short reverse only. */
    s.avoid_guard = AVG_REVERSE;
    assert(avoid_motion_permitted(&s, 5000, &reverse) && !avoid_motion_permitted(&s, 5000, &forward) &&
           !avoid_motion_permitted(&s, 5000, &turn));
    reverse.distance_mm = -(AVOID_REVERSE_MAX_ENCODER_MM + 1);
    assert(!avoid_motion_permitted(&s, 5000, &reverse));
    reverse.distance_mm = -70;
    /* Leg: forward step on a fresh range above the leg gate, or fresh "nothing in range". */
    s.avoid_guard = AVG_LEG;
    assert(!avoid_range_exempt(&s));
    assert(!avoid_motion_permitted(&s, 5000, &forward) && !avoid_leg_range_ok(&s, 5000)); /* no observation at all */
    s.range_valid = 1;
    s.front_distance_cm = 40;
    assert(avoid_motion_permitted(&s, 5000, &forward) && avoid_leg_range_ok(&s, 5000));
    assert(!avoid_motion_permitted(&s, 5000, &reverse) && !avoid_motion_permitted(&s, 5000, &turn) &&
           !avoid_motion_permitted(&s, 5000, &drive));
    s.front_distance_cm = AVOID_LEG_GATE_CM;
    assert(!avoid_motion_permitted(&s, 5000, &forward));
    s.front_distance_cm = AVOID_LEG_WATCHDOG_CM;
    assert(!avoid_leg_range_ok(&s, 5000));
    s.front_distance_cm = 40;
    assert(!avoid_motion_permitted(&s, 5000 + 301, &forward) && !avoid_leg_range_ok(&s, 5000 + 301)); /* stale */
    s.range_valid = 0;
    s.front_distance_cm = 0;
    s.range_open = 1;
    assert(avoid_motion_permitted(&s, 5000, &forward) && avoid_leg_range_ok(&s, 5000));
    assert(!avoid_motion_permitted(&s, 5000 + 301, &forward)); /* stale "nothing in range" */
    /* Mission health always applies. */
    s.range_valid = 1;
    s.front_distance_cm = 40;
    RobotState bad = s;
    bad.is_running = 0;
    assert(!avoid_motion_permitted(&bad, 5000, &forward) && !avoid_motion_permitted(&bad, 5000, &stop));
    bad = s;
    bad.safety_stop = 1;
    assert(!avoid_motion_permitted(&bad, 5000, &forward));
    bad = s;
    bad.servo_pwm_status = 3;
    assert(!avoid_motion_permitted(&bad, 5000, &forward));
    bad = s;
    bad.ultrasonic_enabled = 0;
    assert(!avoid_motion_permitted(&bad, 5000, &forward));
    bad = s;
    bad.imu_calibrating = 1;
    assert(!avoid_motion_permitted(&bad, 5000, &forward));
    bad = s;
    bad.nav_state = NAV_FOLLOW;
    assert(!avoid_motion_permitted(&bad, 5000, &forward));
    assert(!avoid_motion_permitted(&s, 5000 + 101, &forward)); /* navigation task stale */
}

static void fill_status(RobotState *s)
{
    memset(s, 0, sizeof(*s));
    s->avoid_state = AV_PEEK_IN;
    s->avoid_side = 2;
    s->avoid_plan = AVP_RIGHT;
    s->avoid_guard = AVG_HOLD;
    s->avoid_confidence = 3;
    s->avoid_reason = AVR_SWITCHED_SIDE;
    s->avoid_event_seq = 201;
    s->avoid_line_early = 1;
    s->avoid_closest_cm = 23;
    s->avoid_closest_deg = 95;
    s->avoid_width_state = SCAN_WIDTH_UPPER_BOUND;
    s->avoid_width_max_mm = 374;
    s->avoid_left = SCAN_SIDE_BLOCKED;
    s->avoid_right = SCAN_SIDE_QUIET;
    s->avoid_lateral_mm = 361;
    s->avoid_along_mm = -60;
    s->avoid_edge_lo_mm = 100;
    s->avoid_edge_hi_mm = 161;
    s->avoid_end_lo_mm = 130;
    s->avoid_end_hi_mm = 252;
    s->avoid_peek_cm = 12;
    s->avoid_peek_class = PEEK_BLOCKED;
    s->avoid_peek_kind = AVOID_PEEK_CROSSING;
}
static void status_tests(bool print)
{
    RobotState s;
    uint16_t w[AVOID_OP_COUNT];
    uint8_t op[AVOID_OP_COUNT];
    fill_status(&s);
    avoid_status_words(&s, w, op);
    assert(op[0] == 33 && op[6] == 39 && op[7] == 57 && op[9] == 59); /* clear of 8..32 and 40..54 */
    assert((w[0] & 31U) == AV_PEEK_IN && ((w[0] >> 5U) & 3U) == 2U && ((w[0] >> 7U) & 7U) == AVP_RIGHT &&
           ((w[0] >> 10U) & 7U) == AVG_HOLD && (w[0] >> 13U) == 3U);
    assert((w[1] & 31U) == AVR_SWITCHED_SIDE && ((w[1] >> 5U) & 255U) == 201U && (w[1] >> 13U) == 1U);
    assert((w[2] & 511U) == 23U && (w[2] >> 9U) == 19U);
    assert((w[3] & 3U) == SCAN_WIDTH_UPPER_BOUND && (w[3] >> 2U) == 37U);
    assert((w[4] & 7U) == SCAN_SIDE_BLOCKED && (w[4] >> 3U) == SCAN_SIDE_QUIET);
    assert(w[5] == 2361U && w[6] == 1940U);
    assert((w[7] & 255U) == 10U && (w[7] >> 8U) == 17U); /* edge between 10 and 17 cm from the line */
    assert((w[8] & 255U) == 13U && (w[8] >> 8U) == 26U);
    assert((w[9] & 511U) == 12U && ((w[9] >> 9U) & 3U) == PEEK_BLOCKED && (w[9] >> 11U) == AVOID_PEEK_CROSSING);
    if (print)
        for (unsigned i = 0; i < AVOID_OP_COUNT; ++i) printf("%u %u\n", (unsigned)op[i], (unsigned)w[i]);
}

int main(int argc, char **argv)
{
    Rig g;
    if (argc > 1 && !strcmp(argv[1], "--vectors"))
    {
        status_tests(true);
        return 0;
    }
    gate_tests();
    status_tests(false);

    /* ---- Assess: is the obstacle still there? ---- */
    rig_init(&g, box);
    g.s.front_distance_cm = 60; /* way ahead open again */
    assert(run_to(&g, AV_DONE, 100) == AVOID_FOLLOW);
    assert(g.s.avoid_reason == AVR_OBSTACLE_GONE && g.s.avoid_plan == AVP_CONTINUE && g.probes == 0U);
    assert(g.now - 10000U >= 500U); /* not on a single far sample */
    finished_cleanly(&g);
    rig_init(&g, box);
    g.s.range_valid = 0; /* no forward range at all: never a guess */
    g.s.front_distance_cm = 0;
    assert(run_to(&g, AV_DONE, 400) == AVOID_FAILED && g.s.avoid_reason == AVR_RANGE_INVALID);
    assert(g.now - 10000U > AVOID_RANGE_WAIT_MS && g.now - 10000U < AVOID_RANGE_WAIT_MS + 200U);
    finished_cleanly(&g);
    rig_init(&g, box);
    g.fresh_range = false; /* stale forward range */
    g.s.range_timestamp_ms = g.now - 1000U;
    assert(run_to(&g, AV_DONE, 400) == AVOID_FAILED && g.s.avoid_reason == AVR_RANGE_INVALID);

    /* ---- Scan and plan ---- */
    rig_init(&g, box);
    assert(run_to(&g, AV_TURN_OUT, 400) == AVOID_RUNNING && g.a.state == AV_TURN_OUT);
    assert(g.s.avoid_plan == AVP_RIGHT); /* both sides quiet: tie goes right */
    assert(g.s.avoid_closest_cm == 22U && g.s.avoid_confidence == 3U && g.s.avoid_width_state == SCAN_WIDTH_UNRESOLVED);
    assert(g.s.avoid_left == SCAN_SIDE_QUIET && g.s.avoid_right == SCAN_SIDE_QUIET && !g.a.tried_other);
    assert(g.probes >= 15U && g.probes <= 20U && !g.distance_requests); /* scanned standing still */
    rig_init(&g, box_left_neighbour);
    assert(run_to(&g, AV_TURN_OUT, 400) == AVOID_RUNNING);
    assert(g.s.avoid_plan == AVP_RIGHT && g.s.avoid_left == SCAN_SIDE_BLOCKED && g.a.tried_other);
    rig_init(&g, box_right_neighbour);
    assert(run_to(&g, AV_TURN_OUT, 400) == AVOID_RUNNING);
    assert(g.s.avoid_plan == AVP_LEFT && g.s.avoid_right == SCAN_SIDE_BLOCKED && g.a.tried_other);
    rig_init(&g, box_both_neighbours);
    assert(run_to(&g, AV_DONE, 400) == AVOID_FAILED && g.s.avoid_reason == AVR_SIDES_BLOCKED);
    assert(g.s.avoid_plan == AVP_STOP && !g.distance_requests);
    finished_cleanly(&g);
    /* Only one side observed: take the observed side; the other stays an
     * unverified fallback (not ruled out, not assumed clear). */
    rig_init(&g, box_left_faulty);
    assert(run_to(&g, AV_TURN_OUT, 600) == AVOID_RUNNING);
    assert(g.s.avoid_plan == AVP_RIGHT && g.s.avoid_left == SCAN_SIDE_UNOBSERVED && !g.a.tried_other);
    assert(g.s.avoid_confidence == 2U);
    /* The observed side is blocked and the other unobserved: the unobserved
     * side may be tried, but only behind a direct measurement (next test). */
    rig_init(&g, box_right_neighbour_left_faulty);
    assert(run_to(&g, AV_TURN_OUT, 600) == AVOID_RUNNING);
    assert(g.s.avoid_plan == AVP_LEFT && g.s.avoid_left == SCAN_SIDE_UNOBSERVED && g.a.tried_other);
    g.s.front_distance_cm = 20; /* facing that side: only 20 cm free */
    assert(run_to(&g, AV_DONE, 400) == AVOID_FAILED && g.s.avoid_reason == AVR_SIDES_BLOCKED);
    assert(!g.distance_requests && g.s.avoid_peek_kind == AVOID_PEEK_SIDEWAYS && g.s.avoid_peek_cm == 20U);
    /* Too close to turn: short reverses, bounded, then stop. */
    rig_init(&g, box_close);
    g.s.front_distance_cm = 9;
    assert(run_to(&g, AV_REVERSE, 400) == AVOID_RUNNING && g.s.avoid_plan == AVP_REVERSE);
    assert(run_to(&g, AV_DONE, 2000) == AVOID_FAILED && g.s.avoid_reason == AVR_TOO_CLOSE);
    assert(g.distance_requests == AVOID_REVERSE_LIMIT && g.last_distance < 0 &&
           g.last_distance >= -AVOID_REVERSE_MAX_ENCODER_MM);
    /* No usable echoes at the obstacle: one repeat scan, then stop. */
    rig_init(&g, garbage);
    assert(run_to(&g, AV_DONE, 2000) == AVOID_FAILED && g.s.avoid_reason == AVR_SCAN_INVALID);
    assert(g.probes == 20U && !g.distance_requests); /* 5 coarse + 5 retries, twice */
    /* The scan finds nothing at all, confidently: the obstacle has gone. */
    rig_init(&g, empty);
    assert(run_to(&g, AV_DONE, 400) == AVOID_FOLLOW && g.s.avoid_reason == AVR_OBSTACLE_GONE);
    /* Sonar or servo never delivers a batch. */
    rig_init(&g, NULL);
    assert(run_to(&g, AV_DONE, 400) == AVOID_FAILED && g.s.avoid_reason == AVR_PROBE_TIMEOUT);
    assert(g.r.mode == MOTION_STOP);
    finished_cleanly(&g);

    /* ---- Confirming a clear look ---- */
    {
        static const uint16_t clear_then_clear[][5] = {{NR, NR, NR, NR, NR}, {NR, NR, NR, NR, NR}};
        static const uint16_t clear_unknown_clear[][5] = {{NR, NR, NR, NR, NR}, {22, NR, NR, NR, NR}, {180, NR, NR, NR, NR}};
        static const uint16_t unknown_only[][5] = {{22, NR, NR, NR, NR}, {NR, 0, 0, NR, NR}, {22, NR, NR, NR, NR}};
        static const uint16_t clear_then_blocked[][5] = {{NR, NR, NR, NR, NR}, {22, 23, NR, NR, NR}};
        static const uint16_t face_with_a_miss[][5] = {{22, 22, NR, 22, 22}};
        const struct
        {
            const uint16_t (*batches)[5];
            unsigned count, expect_class;
            bool clear;
        } cases[] = {{clear_then_clear, 2, PEEK_CLEAR, true},
                     {clear_unknown_clear, 3, PEEK_CLEAR, true},
                     {unknown_only, 3, PEEK_UNKNOWN, false},
                     {clear_then_blocked, 2, PEEK_BLOCKED, false},
                     {face_with_a_miss, 1, PEEK_BLOCKED, false}};
        for (unsigned i = 0; i < 5; ++i)
        {
            rig_init(&g, box);
            g.s.front_distance_cm = 22;
            assert(run_to(&g, AV_TURN_OUT, 400) == AVOID_RUNNING);
            g.s.front_distance_cm = 150; /* room on that side */
            g.looks = cases[i].batches;
            g.look_count = cases[i].count;
            assert(run_to(&g, AV_PEEK_AHEAD, 400) == AVOID_RUNNING && g.a.state == AV_PEEK_AHEAD);
            assert(g.a.lateral_mm >= AVOID_LATERAL_FIRST_MM - 3 && g.a.lateral_mm <= AVOID_LATERAL_FIRST_MM + 3);
            assert(run_to(&g, AV_TURN_OUT, 400) == AVOID_RUNNING && g.a.state == AV_TURN_OUT);
            assert(g.look_at == cases[i].count); /* a single clear batch never ends a look */
            assert(g.s.avoid_peek_class == cases[i].expect_class && g.s.avoid_peek_kind == AVOID_PEEK_AHEAD);
            if (cases[i].clear)
            {
                /* First clear look: edge bracketed, go one full lane beyond it. */
                assert(g.a.lateral_clear_mm == g.a.lateral_mm);
                assert(g.a.lateral_goal_mm == g.a.lateral_clear_mm + AVOID_LANE_MM);
                assert(g.s.avoid_edge_lo_mm == 0U && g.s.avoid_edge_hi_mm >= 97U && g.s.avoid_edge_hi_mm <= 103U);
            }
            else
            {
                /* Not clear (blocked or unresolved): step farther out, edge still unknown. */
                assert(g.a.lateral_clear_mm < 0 && g.a.lateral_goal_mm == g.a.lateral_mm + AVOID_LATERAL_STEP_MM);
                assert(g.s.avoid_edge_hi_mm == 0U && g.s.avoid_edge_lo_mm >= 97U);
            }
        }
    }

    /* ---- Legs: stale range, something closer than measured ---- */
    rig_init(&g, box);
    assert(run_to(&g, AV_TURN_OUT, 400) == AVOID_RUNNING);
    g.s.front_distance_cm = 150;
    assert(run_to(&g, AV_LATERAL, 60) == AVOID_RUNNING);
    g.hold_motion = true; /* the sideways leg keeps running */
    for (unsigned i = 0; i < 60 && !(g.a.state == AV_LATERAL && g.a.phase == 1U); ++i) (void)tick(&g);
    assert(g.a.state == AV_LATERAL && g.s.avoid_guard == AVG_LEG && g.r.mode == MOTION_DISTANCE && g.r.distance_mm > 0);
    g.fresh_range = false; /* the forward range stops updating */
    assert(run_to(&g, AV_DONE, 60) == AVOID_FAILED && g.s.avoid_reason == AVR_RANGE_INVALID && g.r.mode == MOTION_STOP);
    finished_cleanly(&g);
    rig_init(&g, box);
    assert(run_to(&g, AV_TURN_OUT, 400) == AVOID_RUNNING);
    g.s.front_distance_cm = 150;
    assert(run_to(&g, AV_LATERAL, 60) == AVOID_RUNNING);
    g.hold_motion = true;
    for (unsigned i = 0; i < 60 && !(g.a.state == AV_LATERAL && g.a.phase == 1U); ++i) (void)tick(&g);
    g.s.front_distance_cm = AVOID_LEG_STOP_CM; /* something moved in */
    (void)tick(&g);
    assert(g.r.mode == MOTION_STOP && g.s.avoid_peek_kind == AVOID_PEEK_SIDEWAYS && g.s.avoid_peek_class == PEEK_BLOCKED);
    g.hold_motion = false;
    g.s.front_distance_cm = 150;
    for (unsigned i = 0; i < 10 && g.a.state == AV_LATERAL; ++i) (void)tick(&g);
    /* That side is given up and the other tried once. */
    assert(g.a.state == AV_TURN_OUT && g.a.tried_other && g.s.avoid_reason == AVR_SWITCHED_SIDE &&
           g.s.avoid_plan == AVP_LEFT);
    /* The step itself is refused when the measured room is too small. */
    rig_init(&g, box);
    assert(run_to(&g, AV_TURN_OUT, 400) == AVOID_RUNNING);
    g.s.front_distance_cm = (AVOID_LATERAL_FIRST_MM + AVOID_NOSE_GAP_MM) / 10 - 1;
    assert(run_to(&g, AV_DONE, 600) == AVOID_FAILED && g.s.avoid_reason == AVR_SIDES_BLOCKED && !g.distance_requests);

    /* ---- Compass turns ---- */
    rig_init(&g, box);
    g.s.sweep_imu_ok = 1;
    g.heading_cd = 12300;
    assert(run_to(&g, AV_LATERAL, 600) == AVOID_RUNNING && g.a.state == AV_LATERAL);
    {
        int32_t turned = SWEEP_IMU_LEFT_SIGN * (g.heading_cd - 12300); /* physical, left positive */
        assert(g.a.home_valid && abs(turned - (-9000)) <= AVOID_TURN_TOLERANCE_CD); /* 90 degrees right */
    }
    rig_init(&g, box);
    g.s.sweep_imu_ok = 1;
    assert(run_to(&g, AV_TURN_OUT, 400) == AVOID_RUNNING);
    for (unsigned i = 0; i < 10; ++i) (void)tick(&g);
    assert(g.r.mode == MOTION_SPEED);
    g.s.sweep_imu_ok = 0; /* compass lost mid-turn */
    (void)tick(&g);
    assert(g.r.mode == MOTION_STOP); /* never rotate on a stale heading */
    assert(run_to(&g, AV_DONE, 60) == AVOID_FAILED && g.s.avoid_reason == AVR_TURN_FAILED);
    finished_cleanly(&g);

    /* ---- Limits and stops ---- */
    rig_init(&g, box);
    assert(run_to(&g, AV_TURN_OUT, 400) == AVOID_RUNNING);
    g.now += AVOID_TIME_LIMIT_MS;
    assert(tick(&g) == AVOID_FAILED && g.s.avoid_reason == AVR_TIME_LIMIT && g.r.mode == MOTION_STOP);
    rig_init(&g, box);
    assert(run_to(&g, AV_SCAN, 100) == AVOID_RUNNING);
    (void)tick(&g);
    assert(g.s.probe_hold);
    avoid_abort(&g.a, &g.s, AVR_STOPPED); /* GP21 / watchdog during the scan */
    avoid_idle(&g.a, &g.s);
    assert(g.s.avoid_state == AV_FAILED && g.s.avoid_reason == AVR_STOPPED && g.a.state == AV_IDLE);
    finished_cleanly(&g);
    avoid_idle(&g.a, &g.s); /* idle keeps the final report */
    assert(g.s.avoid_state == AV_FAILED);
    puts("Avoid logic: motion gate per guard, status words, continue / stop / reverse / side decisions, "
         "one-side and unobserved-side handling, two-batch clear confirmation, stale range, compass turns, "
         "limits and STOP passed.");
    return 0;
}
