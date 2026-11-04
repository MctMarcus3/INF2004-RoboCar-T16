#include "motion_plan.h"
#include "navigation_logic.h"
#include "obstacle_profile.h"
#include "barcode_decode.h"
#include "robot_range_policy.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static void test_motion(void)
{
    MotionPlan p = {0};
    MotionRequest r = {0};
    int16_t l, rr;
    r.sequence = 1;
    r.mode = MOTION_DISTANCE;
    r.distance_mm = 100;
    r.speed_dcms = 100;
    motion_plan_update(&p, &r, 0, 0, 0, true, 145, &l, &rr);
    assert(l == 100 && rr == 100 && p.active);
    motion_plan_update(&p, &r, 30, 10, 200, true, 145, &l, &rr);
    assert(l == 75 && rr == 100);
    motion_plan_update(&p, &r, 100, 100, 1000, true, 145, &l, &rr);
    assert(!l && !rr && !p.active);
    r.sequence = 2;
    r.mode = MOTION_TURN;
    r.angle_ddeg = 900;
    motion_plan_update(&p, &r, 100, 100, 2000, true, 145, &l, &rr);
    assert(l == -100 && rr == 100);
    motion_plan_update(&p, &r, -14, 214, 3200, true, 145, &l, &rr);
    assert(!p.active && !l && !rr);
    r.sequence = 3;
    r.mode = MOTION_DISTANCE;
    r.distance_mm = -100;
    motion_plan_update(&p, &r, 0, 0, 0xffffff00U, true, 145, &l, &rr);
    assert(l == -100 && rr == -100);
    motion_plan_update(&p, &r, -100, -100, 0x300U, true, 145, &l, &rr);
    assert(!p.active && !p.failed);
    r.sequence = 4;
    r.distance_mm = 100;
    motion_plan_update(&p, &r, 0, 0, 0, true, 145, &l, &rr);
    motion_plan_update(&p, &r, 0, 0, 6001, true, 145, &l, &rr);
    assert(p.failed && !l && !rr);
    r.sequence = 5;
    motion_plan_update(&p, &r, 0, 0, 7000, false, 145, &l, &rr);
    assert(!l && !rr && p.active && !p.failed);
    motion_plan_update(&p, &r, 0, 0, 7100, true, 145, &l, &rr);
    assert(l == 100 && rr == 100 && p.active);
    motion_plan_update(&p, &r, 0, 0, 7200, false, 145, &l, &rr);
    motion_plan_update(&p, &r, 0, 0, 7701, false, 145, &l, &rr);
    assert(p.failed && !p.active && !l && !rr);
    r.mode = MOTION_TURN;
    r.angle_ddeg = 900;
    r.sequence = 6;
    motion_plan_update(&p, &r, 0, 0, 8000, true, 0, &l, &rr);
    assert(p.failed && !l && !rr);
}
static void test_obstacle_coarse_hold(void)
{
    NavigationCore n;
    navigation_core_init(&n);
    RobotState s = {0};
    s.is_running = 1;
    s.range_valid = 1;
    s.ultrasonic_enabled = s.servo_pwm_status = 1;
    s.forward_range_status = RANGE_VALID;
    s.front_distance_cm = s.forward_sample_cm = 80;
    s.line_state = LINE_ON_TRACK;
    s.base_speed_dcms = 40;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 0);
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 20);
    assert(n.request.mode == MOTION_SPEED);
    s.front_distance_cm = s.forward_sample_cm = 24;
    s.range_timestamp_ms = 40;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 40);
    assert(n.state == NAV_OBSTACLE_STOP && n.request.mode == MOTION_STOP);
    unsigned stop_sequence = n.request.sequence;
    s.motion_sequence = stop_sequence;
    s.motion_busy = 1;
    for (unsigned now = 60; now < 200; now += 20)
    {
        navigation_core_step(&n, &s, ACT_LINE_FOLLOW, now);
        assert(n.state == NAV_OBSTACLE_STOP && !s.scan_request_sequence);
    }
    s.motor_stopped = 1;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 200);
    assert(n.state == NAV_OBSTACLE_STOP && !s.scan_request_sequence);
    s.motion_busy = 0;
    s.motion_sequence = stop_sequence - 1U;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 220);
    assert(n.state == NAV_OBSTACLE_STOP && !s.scan_request_sequence);
    s.motion_sequence = stop_sequence;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 240);
    assert(n.state == NAV_SCAN && s.scan_request_sequence == 1);
    for (unsigned now = 260; now < 500; now += 20)
    {
        navigation_core_step(&n, &s, ACT_LINE_FOLLOW, now);
        assert(n.state == NAV_SCAN && s.scan_request_sequence == 1);
    }
    s.profile_ready = 1;
    s.profile_sequence = 1;
    s.scan_progress = 10;
    s.scan_targeted = 1;
    s.profile_valid = 1; /* Even this cannot authorize a sparse-map bypass. */
    s.left_clearance_cm = s.right_clearance_cm = 200;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 500);
    assert(n.state == NAV_DISARMED && !s.is_running && s.safety_stop);
    assert(n.request.mode == MOTION_STOP);
    for (unsigned now = 520; now < 2500; now += 20)
    {
        navigation_core_step(&n, &s, ACT_LINE_FOLLOW, now);
        assert(!s.is_running && n.request.mode == MOTION_STOP && s.scan_request_sequence == 1);
    }
    navigation_core_init(&n);
    s = (RobotState){0};
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 0);
    assert(!s.scan_request_sequence); /* Operator stop/disarmed boot is not an obstacle. */
    s.is_running = 1;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 0);
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 20);
    assert(n.state == NAV_FAULT && !s.scan_request_sequence); /* Invalid range is not a scan trigger. */
}
static void test_profile(void)
{
    uint8_t rays[15] = {0};
    for (unsigned trial = 0; trial < 401; ++trial)
    {
        for (unsigned i = 0; i < 13; ++i)
        {
            assert(obstacle_distance_set(rays, i, (trial + i) % 401U));
        }
        for (unsigned i = 0; i < 13; ++i)
        {
            assert(obstacle_distance_get(rays, i) == (trial + i) % 401U);
        }
        assert(!(rays[14] & 0xe0U));
    }
    assert(!obstacle_distance_set(rays, 13, 1));
    assert(!obstacle_distance_set(rays, 0, 401));
    /* Reserved packed values must not masquerade as observed background. */
    memset(rays, 0xff, sizeof(rays));
    assert(obstacle_distance_get(rays, 0) == 0);
    assert(!obstacle_profile_analyze(rays).valid);
    memset(rays, 0, sizeof(rays));
    for (unsigned i = 0; i < 13; ++i)
    {
        assert(obstacle_distance_set(rays, i, i >= 4 && i <= 8 ? 20 : 100));
    }
    ObstacleProfile p = obstacle_profile_analyze(rays);
    assert(p.valid && p.closest_cm == 20 && p.closest_angle == 90);
    assert(!p.width_valid && !p.boundary_open && p.apparent_width_cm > 0);
    assert(p.left_clearance_cm == 64 && p.right_clearance_cm == 64);
    /* A wall hit 31 cm away at 40 degrees from forward leaves only 19 cm
     * laterally. The old raw-range comparison would approve this narrow gap. */
    assert(obstacle_distance_set(rays, 10, 31)); /* left ray at 130 degrees */
    assert(obstacle_distance_set(rays, 2, 31));  /* right ray at 50 degrees */
    p = obstacle_profile_analyze(rays);
    assert(p.valid && p.closest_cm == 20);
    assert(p.left_clearance_cm == 19 && p.right_clearance_cm == 19);
    NavigationCore n;
    navigation_core_init(&n);
    n.state = NAV_SCAN;
    RobotState s = {0};
    s.is_running = 1;
    s.profile_ready = 1;
    s.profile_sequence = 1;
    s.profile_valid = p.valid;
    s.left_clearance_cm = p.left_clearance_cm;
    s.right_clearance_cm = p.right_clearance_cm;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 0);
    assert(n.state == NAV_FAULT && !s.is_running && s.safety_stop && n.request.mode == MOTION_STOP);
    assert(obstacle_distance_set(rays, 0, 0));
    p = obstacle_profile_analyze(rays);
    assert(p.right_clearance_cm == 0);
    /* A wide flat face at40cm has longer edge slant ranges. The oldclosest+6
     * radial rule split it, under-reporting the observed acoustic span. */
    const unsigned flat[13] = {120, 120, 52, 46, 43, 41, 40, 41, 43, 46, 52, 120, 120};
    for (unsigned i = 0; i < 13; ++i)
    {
        assert(obstacle_distance_set(rays, i, flat[i]));
    }
    p = obstacle_profile_analyze(rays);
    assert(p.apparent_width_available && !p.boundary_open && !p.width_valid);
    assert(p.apparent_width_cm >= 66 && p.apparent_width_cm <= 68);
    /* Thirteen valid equal ranges still cannot establish physical edges. */
    for (unsigned i = 0; i < 13; ++i)
    {
        assert(obstacle_distance_set(rays, i, 40));
    }
    p = obstacle_profile_analyze(rays);
    assert(p.boundary_open && !p.apparent_width_available && !p.width_valid);
    /* Equal-distance objects: the nearest central ray wins, even when a side
     * object occupies more samples. Desktop grouping must make the same choice. */
    for (unsigned i = 0; i < 13; ++i)
    {
        assert(obstacle_distance_set(rays, i, i <= 2U || i == 6U ? 30U : 150U));
    }
    p = obstacle_profile_analyze(rays);
    assert(p.closest_angle == 90U && !p.apparent_width_available);
    memset(rays, 0, sizeof(rays));
    p = obstacle_profile_analyze(rays);
    assert(!p.valid && !p.width_valid);
}
static bool feed_symbol(BarcodeDecoder *d, unsigned pattern, char *out)
{
    bool result = barcode_decoder_segment(d, 1200, true, out);
    assert(!result);
    for (unsigned i = 0; i < 9; ++i)
    {
        unsigned width = (pattern & (1U << (8U - i))) ? 3000U : 1000U;
        width += (i % 3U) * 50U;
        bool produced = barcode_decoder_segment(d, width, (i & 1U) != 0, out);
        if (i < 8)
        {
            assert(!produced);
        }
        result = produced;
    }
    return result;
}
static void test_barcode(void)
{
    BarcodeDecoder d;
    char out = 0;
    barcode_decoder_reset(&d);
    assert(!feed_symbol(&d, 0x109, &out)); /* unframed A cannot command motion */
    barcode_decoder_reset(&d);
    assert(!feed_symbol(&d, 0x094, &out));
    assert(!feed_symbol(&d, 0x109, &out));
    assert(feed_symbol(&d, 0x094, &out) && out == 'A');
    assert(!feed_symbol(&d, 0x094, &out));
    assert(!feed_symbol(&d, 0x000, &out));
    assert(!feed_symbol(&d, 0x094, &out));
    barcode_decoder_reset(&d);
    assert(!barcode_decoder_segment(&d, 0, true, &out));
    assert(!barcode_decoder_segment(&d, 200001, false, &out));
    assert(!d.collecting);
}
static void test_legacy_full_map_scenario(void)
{
    NavigationCore n;
    navigation_core_init(&n);
    MotionPlan p = {0};
    RobotState s = {0};
    s.is_running = 1;
    s.range_valid = 1;
    s.ultrasonic_enabled = s.servo_pwm_status = 1;
    s.forward_range_status = RANGE_VALID;
    s.front_distance_cm = s.forward_sample_cm = 100;
    s.line_state = LINE_ON_TRACK;
    s.encoder_valid = 1;
    s.encoder_calibrated = 1;
    s.motor_stopped = 1;
    s.base_speed_dcms = 150;
    int64_t left_um = 0, right_um = 0;
    unsigned visited = 0;
    bool obstacle = false, profile = false, done = false;
    unsigned turns = 0, distances = 0;
    uint16_t last_seq = 0;
    for (uint32_t now = 0; now < 30000U; now += 20U)
    {
        s.range_timestamp_ms = s.forward_acquisition_ms = now;
        if (!obstacle && now >= 400U)
        {
            s.front_distance_cm = s.forward_sample_cm = 20;
            obstacle = true;
        }
        if (n.state == NAV_SCAN && !profile)
        {
            /* Historical full-map planner coverage only. The current real
             * perception task marks mission results targeted and never takes
             * this detour branch; test_obstacle_coarse_hold covers that guard. */
            s.scan_targeted = 0;
            s.scan_progress = 18;
            s.profile_ready = 1;
            s.profile_valid = 1;
            s.profile_sequence++;
            s.left_clearance_cm = 100;
            s.right_clearance_cm = 50;
            s.front_distance_cm = s.forward_sample_cm = 100;
            profile = true;
        }
        if (n.state == NAV_BYPASS || n.state == NAV_RECOVERY)
        {
            s.line_state = LINE_LOST;
        }
        if (n.state == NAV_RECOVERY && n.stage >= 2)
        {
            s.line_state = LINE_ON_TRACK;
        }
        navigation_core_step(&n, &s, ACT_LINE_FOLLOW, now);
        visited |= 1U << n.state;
        if (last_seq != n.request.sequence)
        {
            last_seq = n.request.sequence;
            if (n.request.mode == MOTION_TURN)
            {
                ++turns;
            }
            if (n.request.mode == MOTION_DISTANCE)
            {
                ++distances;
            }
        }
        int16_t l = 0, r = 0;
        motion_plan_update(&p, &n.request, s.left_distance_mm, s.right_distance_mm, now,
                           s.is_running && !s.safety_stop, 145, &l, &r);
        s.motion_sequence = p.sequence;
        s.motion_busy = p.active;
        s.motion_failed = p.failed;
        s.motor_stopped = !l && !r;
        left_um += (int64_t)l * 20;
        right_um += (int64_t)r * 20;
        s.left_distance_mm = (int32_t)(left_um / 1000);
        s.right_distance_mm = (int32_t)(right_um / 1000);
        assert(!s.wifi_connected && !s.mqtt_connected); /* no network condition in navigation */
        assert(s.is_running && !s.safety_stop && !p.failed);
        if (profile && (visited & (1U << NAV_BYPASS)) && n.state == NAV_FOLLOW)
        {
            done = true;
            break;
        }
    }
    assert(done && turns >= 5 && distances >= 4);
    assert((visited & (1U << NAV_OBSTACLE_STOP)) && (visited & (1U << NAV_SCAN)) &&
           (visited & (1U << NAV_BYPASS)) && (visited & (1U << NAV_RECOVERY)));
    s.range_valid = 0;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 31000);
    assert(n.state == NAV_FAULT && !s.is_running && s.safety_stop && n.request.mode == MOTION_STOP);
    navigation_core_init(&n);
    memset(&s, 0, sizeof(s));
    s.is_running = 1;
    s.range_valid = 1;
    s.ultrasonic_enabled = s.servo_pwm_status = 1;
    s.forward_range_status = RANGE_VALID;
    s.front_distance_cm = s.forward_sample_cm = 100;
    s.line_state = LINE_ON_TRACK;
    s.base_speed_dcms = 100;
    s.range_timestamp_ms = 0;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 0);
    s.barcode_sequence = 1;
    navigation_core_step(&n, &s, ACT_TURN_LEFT, 0);
    assert(n.state == NAV_BARCODE && n.request.angle_ddeg == 900);
}
static void test_no_echo_follow(void)
{
    NavigationCore n;
    navigation_core_init(&n);
    RobotState s = {0};
    s.is_running = s.ultrasonic_enabled = s.servo_pwm_status = 1;
    s.line_state = LINE_ON_TRACK;
    s.base_speed_dcms = 100;
    s.forward_range_status = RANGE_NO_ECHO;
    for (uint32_t now = 0; now <= 1000; now += 20)
    {
        s.forward_acquisition_ms = now;
        navigation_core_step(&n, &s, ACT_LINE_FOLLOW, now);
        assert(n.state == NAV_FOLLOW && s.is_running);
        if (now) assert(n.request.mode == MOTION_SPEED);
    }
    /* Stale no echo stops the mission. */
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 1301);
    assert(n.state == NAV_FAULT && n.request.mode == MOTION_STOP);

    navigation_core_init(&n);
    s.is_running = 1;
    s.safety_stop = 0;
    s.forward_acquisition_ms = 2000;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 2000);
    s.forward_range_status = RANGE_VALID;
    s.forward_sample_cm = 25;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 2020);
    assert(n.state == NAV_OBSTACLE_STOP && n.request.mode == MOTION_STOP);
    s.forward_range_status = RANGE_NO_ECHO;
    s.forward_sample_cm = 0;
    s.forward_acquisition_ms = 2040;
    s.motor_stopped = 1;
    s.motion_sequence = n.request.sequence;
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 2040);
    assert(n.state == NAV_SCAN && s.scan_request_sequence == 1);
    navigation_core_step(&n, &s, ACT_LINE_FOLLOW, 2060);
    assert(n.state == NAV_SCAN && n.request.mode == MOTION_STOP);
}

int main(void)
{
    test_no_echo_follow();
    test_motion();
    test_obstacle_coarse_hold();
    test_profile();
    test_barcode();
    test_legacy_full_map_scenario();
    puts("Integrated navigation: encoder distance/turn/watchdog, packed13-ray profile, framed "
         "Code39, autonomous stop-scan-bypass-sweep-reacquisition, invalid-range safe hold passed "
         "(simulated). ");
}
