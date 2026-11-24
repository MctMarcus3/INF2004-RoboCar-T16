/* FR20 / section 6.4 synthetic regressions, not physical accuracy claims. */
#include "imu_monitor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static imu_monitor_t m;
static imu_monitor_config_t c;
static imu_sample_t s;

static void tick(int pitch, int roll, int travel, bool fresh_odometry)
{
    double p = pitch * 3.141592653589793 / 18000.0;
    double r = roll * 3.141592653589793 / 18000.0;
    s.ax_mg = (int)lround(-1000 * sin(p));
    s.ay_mg = (int)lround(1000 * sin(r) * cos(p));
    s.az_mg = (int)lround(1000 * cos(r) * cos(p));
    s.timestamp_us += 10000;
    if (fresh_odometry) {
        s.odometry.timestamp_us = s.timestamp_us;
        s.odometry.left_count += (uint32_t)travel;
        s.odometry.right_count += (uint32_t)travel;
    } else assert(travel == 0);
    assert(imu_monitor_update(&m, &c, &s));
}
static void step(int pitch, int roll, int travel)
{
    tick(pitch, roll, travel, true);
}
static void samples(int count, int pitch, int roll, int travel)
{
    for (int i = 0; i < count; i++) step(pitch, roll, travel);
}
static void init(void)
{
    memset(&s, 0, sizeof s);
    imu_monitor_init(&m);
    c = imu_monitor_default_config();
    assert(c.climb_pitch_cd == 300 && c.descend_pitch_cd == 300);
    assert(c.level_pitch_cd == 200);
    c.use_encoder_height = 1;
    c.maximum_hump_duration_ms = 15000;
    c.tilt_alpha_milli = 0; /* Filtered noise is checked separately. */
    s.valid = 1;
    s.mx_mgauss = 400;
    s.odometry.valid = 1;
    s.odometry.left_counts_per_metre = s.odometry.right_counts_per_metre = 1000;
    samples(60, 0, 0, 0);
    assert(m.terrain_ready);
}
static void start_climb(void)
{
    samples(20, 1000, 0, 2);
    assert(m.hump_sequence_active && !m.hump_descent_seen);
    assert(m.hump_state == IMU_HUMP_CLIMBING);
    assert(m.motion_event == IMU_EVENT_CLIMBING_HUMP);
}
static void complete_50mm_hump(void)
{
    step(3000, 0, 0);
    samples(20, 3000, 0, 5); /* 100 mm at 30 degrees -> 50 mm. */
    assert(m.hump_sequence_active && m.peak_hump_height_um >= 49900);
    step(-3000, 0, 0);
    samples(20, -3000, 0, 5);
    assert(m.hump_descent_seen && m.hump_state == IMU_HUMP_DESCENDING);
    samples(120, 0, 0, 0);
    assert(m.hump_completed && m.last_height_valid && m.maximum_height_valid);
    assert(m.last_completed_hump_height_mm >= 49 && m.last_completed_hump_height_mm <= 50);
}
static void test_entry_and_noise(void)
{
    init();
    c.tilt_alpha_milli = imu_monitor_default_config().tilt_alpha_milli;
    for (int moving = 0; moving < 2; moving++)
        for (int i = 0; i < 500; i++)
            step((i & 1) ? 100 : -100, (i & 2) ? 100 : -100, moving);
    assert(!m.hump_sequence_active && m.hump_result.sequence == 0);
    assert(!m.maximum_height_valid);

    init();
    samples(100, 280, 280, 2); /* Below both 3-degree entry thresholds. */
    assert(!m.hump_sequence_active);
    samples(100, 350, 0, 0); /* Tilt without travel cannot start. */
    assert(!m.hump_sequence_active && m.hump_result.sequence == 0);
    step(0, 0, 0);
    samples(5, 350, 0, 3); /* Only 40 ms from the first observation. */
    assert(!m.hump_sequence_active);
    step(0, 0, 0); /* Reset persistence. */
    samples(5, 350, 0, 3);
    assert(!m.hump_sequence_active);
    step(350, 0, 3); /* Now 50 ms and at least 10 mm. */
    assert(m.hump_sequence_active);

    init();
    samples(6, 350, 0, 1); /* Time met, only 5 mm since first observation. */
    assert(!m.hump_sequence_active);
    samples(5, 350, 0, 1);
    assert(m.hump_sequence_active);
    init();
    samples(20, -1000, 0, 2); /* Descending alone is not a new hump. */
    samples(150, 0, 0, 0);
    assert(m.completed_hump_count == 0 && m.hump_result.incomplete_count == 0);
}
static void test_descent_persistence_and_motion(void)
{
    init();
    start_climb();
    samples(20, -280, 0, 2);
    assert(!m.hump_descent_seen);
    for (int repeat = 0; repeat < 3; repeat++) {
        samples(5, -350, 0, 2);
        assert(!m.hump_descent_seen); /* Separate short dips cannot accumulate. */
        step(-250, 0, 2);
    }
    samples(20, -350, 0, 0); /* Stopped nose-down: cannot confirm descent. */
    assert(!m.hump_descent_seen);
    step(-350, 0, -1); /* Reverse resets pending descent. */
    samples(5, -350, 0, 2);
    assert(!m.hump_descent_seen);
    step(-350, 0, 2);
    assert(m.hump_descent_seen && m.hump_state == IMU_HUMP_DESCENDING);
    assert(m.motion_event == IMU_EVENT_DESCENDING_HUMP);
    step(500, 0, 0); /* Remember descent through a bounce. */
    assert(m.hump_descent_seen && m.hump_state == IMU_HUMP_DESCENDING);
    samples(120, 0, 0, 0);
    assert(m.completed_hump_count == 1 && m.hump_result.incomplete_count == 0);

    init();
    start_climb();
    /* Motion feedback can be slower than 100 Hz. Repeated snapshots preserve
     * tilt persistence, but cannot fabricate forward movement. */
    for (int i = 0; i < 6; i++) tick(-350, 0, 0, false);
    assert(!m.hump_descent_seen && m.hump_sequence_active);
    step(-350, 0, 5);
    assert(m.hump_descent_seen);
}
static void test_incomplete_and_history(void)
{
    init();
    for (unsigned pass = 1; pass <= 3; pass++) {
        start_climb();
        assert(m.peak_hump_height_um > 0 && !m.maximum_height_valid);
        samples(119, 0, 0, 0);
        assert(m.hump_sequence_active);
        step(0, 0, 0);
        assert(!m.hump_sequence_active && !m.hump_completed);
        assert(m.hump_state == IMU_HUMP_IDLE);
        assert(m.hump_result.kind == HUMP_RESULT_INCOMPLETE);
        assert(m.hump_result.reason == HUMP_REASON_LEVEL);
        assert(m.hump_result.incomplete_count == pass && m.hump_result.sequence == pass);
        assert(m.motion_event == IMU_EVENT_HUMP_INCOMPLETE);
        assert(m.completed_hump_count == 0 && !m.height_valid);
        assert(m.current_hump_height_um == 0 && m.peak_hump_height_um == 0);
        assert(!m.last_height_valid && !m.maximum_height_valid);
        samples(60, 0, 0, 0);
        assert(m.hump_result.sequence == pass); /* Count once. */
    }
    complete_50mm_hump();
    unsigned saved = m.maximum_hump_height_mm;
    samples(60, 0, 0, 0);
    step(3000, 0, 0);
    samples(40, 3000, 0, 5); /* Larger provisional 100 mm peak. */
    assert(m.peak_hump_height_um >= 99900);
    assert(m.maximum_hump_height_mm == saved && m.last_completed_hump_height_mm == saved);
    samples(120, 0, 0, 0); /* No descent: cannot overwrite completed history. */
    assert(m.completed_hump_count == 1 && m.hump_result.incomplete_count == 4);
    assert(m.maximum_hump_height_mm == saved && m.last_completed_hump_height_mm == saved);
    assert(m.maximum_height_valid && m.last_height_valid);
}
static void test_crest_return_and_rearming(void)
{
    init();
    for (unsigned pass = 0; pass < 3; pass++) {
        step(3000, 0, 0);
        samples(20, 3000, 0, 5);
        assert(m.hump_sequence_active && m.height_valid);
        assert(m.maximum_height_valid == (pass != 0));
        samples(300, 3000, 0, 0); /* Pause preserves the provisional peak. */
        samples(100, 0, 0, 0); /* Brief crest stays in the same event. */
        assert(m.hump_sequence_active && m.hump_state == IMU_HUMP_CLIMBING);
        step(250, 0, 0); /* Outside level, below entry: reset the level timer. */
        samples(100, 0, 0, 0);
        assert(m.hump_sequence_active && m.completed_hump_count == pass);
        samples(10, -350, 0, 2);
        assert(m.hump_descent_seen);
        samples(119, 0, 0, 0);
        assert(m.hump_sequence_active && m.hump_state == IMU_HUMP_DESCENDING);
        step(0, 0, 0);
        assert(m.hump_completed && !m.hump_sequence_active);
        assert(m.completed_hump_count == pass + 1 && m.hump_result.sequence == pass + 1);
        assert(m.hump_result.incomplete_count == 0 && m.hump_result.kind == HUMP_RESULT_COMPLETED);
        assert(m.maximum_hump_height_mm >= 49 && m.maximum_hump_height_mm <= 50);
        samples(49, 0, 0, 0);
        assert(!m.terrain_ready && m.completed_hump_count == pass + 1);
        step(0, 0, 0);
        assert(m.terrain_ready);
    }
}
static void test_completed_peak_history_and_offset(void)
{
    init();
    complete_50mm_hump();
    unsigned first = m.maximum_hump_height_mm;
    samples(60, 0, 0, 0);
    step(3000, 0, 0);
    samples(10, 3000, 0, 5);
    step(-3000, 0, 0);
    samples(10, -3000, 0, 5);
    samples(120, 0, 0, 0);
    assert(m.last_completed_hump_height_mm >= 24 && m.last_completed_hump_height_mm <= 25);
    assert(m.maximum_hump_height_mm == first);
    samples(60, 0, 0, 0);
    step(3000, 0, 0);
    samples(40, 3000, 0, 5);
    step(-3000, 0, 0);
    samples(40, -3000, 0, 5);
    samples(120, 0, 0, 0);
    assert(m.maximum_hump_height_mm >= 99 && m.maximum_hump_height_mm <= 100);
    assert(m.last_completed_hump_height_mm == m.maximum_hump_height_mm);
    assert(m.completed_hump_count == 3);

    init();
    m.terrain_ready = 0;
    samples(60, 150, 100, 0); /* Valid, nonzero flat reference. */
    samples(20, 500, 100, 2);
    assert(m.hump_sequence_active);
    samples(10, -200, 100, 2); /* -3.5 degrees relative to reference. */
    assert(m.hump_descent_seen);
    samples(120, 250, 100, 0); /* Inside relative level band, absolute pitch >2. */
    assert(m.hump_completed && !m.hump_sequence_active);
    assert(m.hump_state == IMU_HUMP_IDLE);
}
static void test_either_roll_direction(void)
{
    for (int side = -1; side <= 1; side += 2) {
        init();
        samples(20, 0, side * 350, 2);
        assert(m.hump_sequence_active && m.hump_state == IMU_HUMP_CLIMBING);
        assert(m.motion_event == IMU_EVENT_CLIMBING_HUMP);
        samples(200, 0, side * 350, 0); /* Flat pitch alone cannot finish. */
        assert(m.hump_sequence_active);
        samples(120, 0, 0, 0);
        assert(m.completed_hump_count == 0 && m.hump_result.incomplete_count == 1);
        assert(m.hump_result.reason == HUMP_REASON_LEVEL && !m.maximum_height_valid);

        init();
        samples(20, 100, side * 350, 2);
        assert(m.hump_sequence_active);
        /* The pitch may reverse while the one-wheel roll is STILL high.
         * That is ambiguous: do not label descent until the roll returns
         * towards level with fresh forward travel after its peak. */
        samples(10, -350, side * 350, 2);
        assert(!m.hump_descent_seen && m.hump_state == IMU_HUMP_CLIMBING);
        samples(10, -350, side * 30, 2);
        assert(m.hump_descent_seen && m.hump_state == IMU_HUMP_DESCENDING);
        samples(150, 0, side * 350, 0);
        assert(m.hump_sequence_active && m.completed_hump_count == 0);
        samples(120, 0, 0, 0);
        assert(m.completed_hump_count == 1 && m.hump_result.incomplete_count == 0);
    }
}
static void test_faults_keep_completed_maximum(void)
{
    for (int fault = 0; fault < 4; fault++) {
        init();
        complete_50mm_hump();
        unsigned saved = m.maximum_hump_height_mm;
        samples(60, 0, 0, 0);
        step(3000, 0, 0);
        samples(40, 3000, 0, 5);
        assert(m.peak_hump_height_um >= 99900 && m.maximum_hump_height_mm == saved);
        switch (fault) {
        case 0: s.odometry.valid = 0; step(3000, 0, 0); break;
        case 1: s.odometry.discontinuities++; step(3000, 0, 0); break;
        case 2: samples(8, 3000, 0, -2); break;
        case 3: samples(1500, 3000, 0, 0); break;
        }
        assert(!m.hump_sequence_active && !m.height_valid && !m.hump_completed);
        assert(m.hump_result.kind == HUMP_RESULT_INCOMPLETE);
        assert(m.hump_result.incomplete_count == 1 && m.hump_result.sequence == 2);
        assert(m.maximum_height_valid && m.maximum_hump_height_mm == saved);
        assert(m.last_height_valid && m.last_completed_hump_height_mm == saved);
        if (fault == 3) assert(m.hump_result.reason == HUMP_REASON_TIMEOUT);
        if (fault == 2) assert(m.hump_result.reason == HUMP_REASON_RESTART);
        s.odometry.valid = 1;
        samples(200, 3000, 0, 2);
        assert(m.hump_result.incomplete_count == 1); /* Cannot rearm while tilted. */
    }
}
static void test_timeout_storage_boundary(void)
{
    /* Exercise the public maximum, not only the selected 15-second setting.
     * Healthy odometry keeps a stopped climb valid until its duration limit. */
    init();
    c.maximum_hump_duration_ms = UINT16_MAX;
    start_climb();
    while (m.hump_elapsed_us < UINT32_C(65530000)) step(1000, 0, 0);
    assert(m.hump_sequence_active && m.hump_elapsed_us == UINT32_C(65530000));
    step(1000, 0, 0); /* Cross 65535 ms without wrapping the narrowed field. */
    assert(!m.hump_sequence_active && m.hump_elapsed_us == 0);
    assert(m.hump_result.reason == HUMP_REASON_TIMEOUT);
    assert(m.hump_result.incomplete_count == 1 && !m.maximum_height_valid);
    samples(20, 1000, 0, 0);
    assert(m.hump_result.incomplete_count == 1);

    /* One maximum-size update at the timeout boundary. */
    init();
    c.maximum_hump_duration_ms = UINT16_MAX;
    start_climb();
    m.hump_elapsed_us = UINT32_C(65534000);
    s.timestamp_us += 40000U; /* step adds the remaining 10000 us. */
    step(1000, 0, 0);
    assert(!m.hump_sequence_active && m.hump_result.reason == HUMP_REASON_TIMEOUT);
    assert(m.hump_elapsed_us == 0 && m.hump_result.incomplete_count == 1);
}
/* Published state and hump events describe only the detector's confirmed
 * crossing. A tilt reading from ordinary movement (braking, accelerating, a
 * slope, a pending entry or the samples after an abort) reports IDLE; the raw
 * angle stays available in pitch_cd. Detection, height and history are the
 * existing ones; only the reported state outside a crossing is checked. */
static void expect_idle_without_crossing(void)
{
    assert(!m.hump_sequence_active && m.hump_state == IMU_HUMP_IDLE);
    assert(m.motion_event != IMU_EVENT_CLIMBING_HUMP &&
           m.motion_event != IMU_EVENT_DESCENDING_HUMP);
}
static void test_reported_state_requires_confirmed_crossing(void)
{
    init();
    /* Nose-down reading while moving forward (as braking reads): past the
     * descent threshold, never an entry, so never DESCENDING. */
    for (int i = 0; i < 30; i++) {
        step(-500, 0, 2);
        assert(m.pitch_cd <= -(int)c.descend_pitch_cd);
        expect_idle_without_crossing();
    }
    /* Nose-up reading without encoder travel (as accelerating in place or a
     * lifted nose reads): past the climb threshold, not a crossing. */
    for (int i = 0; i < 30; i++) {
        step(500, 0, 0);
        assert(m.pitch_cd >= (int)c.climb_pitch_cd);
        expect_idle_without_crossing();
    }
    /* A pending entry (under 50 ms) is still IDLE; confirmation on the
     * existing 50 ms / 10 mm gate reports CLIMBING. */
    step(0, 0, 0);
    for (int i = 0; i < 5; i++) {
        step(500, 0, 3);
        expect_idle_without_crossing();
    }
    step(500, 0, 3);
    assert(m.hump_sequence_active && m.hump_state == IMU_HUMP_CLIMBING);
    assert(m.motion_event == IMU_EVENT_CLIMBING_HUMP);
    /* During a confirmed crossing the hump event keeps precedence over a
     * simultaneous turn on the deployed path. */
    s.my_mgauss = -100;
    step(500, 0, 3);
    assert(abs(m.turn_ddps) >= (int)c.turn_threshold_ddps);
    assert(m.hump_state == IMU_HUMP_CLIMBING && m.motion_event == IMU_EVENT_CLIMBING_HUMP);
    s.my_mgauss = 0;
    samples(20, 3000, 0, 5);
    assert(m.hump_sequence_active && m.hump_state == IMU_HUMP_CLIMBING);
    step(-3000, 0, 0);
    samples(20, -3000, 0, 5);
    assert(m.hump_descent_seen && m.hump_state == IMU_HUMP_DESCENDING);
    assert(m.motion_event == IMU_EVENT_DESCENDING_HUMP);
    samples(119, 0, 0, 0);
    assert(m.hump_sequence_active && m.hump_state == IMU_HUMP_DESCENDING);
    step(0, 0, 0); /* 1.2 s level after the descent completes it. */
    assert(m.hump_completed && m.hump_result.kind == HUMP_RESULT_COMPLETED);
    assert(m.completed_hump_count == 1 && m.hump_result.incomplete_count == 0);
    expect_idle_without_crossing();
    assert(m.last_height_valid && m.maximum_height_valid);
    assert(m.last_completed_hump_height_mm >= 50 && m.last_completed_hump_height_mm <= 53);
    assert(m.maximum_hump_height_mm == m.last_completed_hump_height_mm);
    unsigned saved = m.maximum_hump_height_mm;
    /* Braking after the crossing: IDLE, history unchanged. */
    for (int i = 0; i < 30; i++) {
        step(-500, 0, 2);
        expect_idle_without_crossing();
    }
    assert(m.maximum_hump_height_mm == saved && m.last_completed_hump_height_mm == saved);

    /* One invalid right-encoder sample aborts an active crossing (existing
     * rule); the tilted samples that follow are IDLE, not a stale CLIMBING,
     * and the completed history is preserved. */
    init();
    complete_50mm_hump();
    saved = m.maximum_hump_height_mm;
    samples(60, 0, 0, 0);
    start_climb();
    s.odometry.valid = 0;
    step(1000, 0, 2);
    s.odometry.valid = 1;
    assert(m.hump_result.kind == HUMP_RESULT_INCOMPLETE);
    assert(m.hump_result.reason == HUMP_REASON_SENSOR_GAP);
    assert(m.motion_event == IMU_EVENT_HUMP_INCOMPLETE);
    assert(!m.hump_sequence_active && m.hump_state == IMU_HUMP_IDLE && !m.height_valid);
    for (int i = 0; i < 10; i++) {
        step(1000, 0, 2);
        expect_idle_without_crossing();
    }
    assert(m.completed_hump_count == 1 && m.hump_result.incomplete_count == 1);
    assert(m.maximum_height_valid && m.maximum_hump_height_mm == saved);
    assert(m.last_height_valid && m.last_completed_hump_height_mm == saved);
}
int main(void)
{
    test_entry_and_noise();
    test_descent_persistence_and_motion();
    test_incomplete_and_history();
    test_crest_return_and_rearming();
    test_completed_peak_history_and_offset();
    test_either_roll_direction();
    test_faults_keep_completed_maximum();
    test_timeout_storage_boundary();
    test_reported_state_requires_confirmed_crossing();
    puts("PASS FR20-TERRAIN: 3-degree entry/descent, time/travel gates, repeated encoder "
         "snapshots, three completions/cancellations, both roll directions, crest/rearm, "
         "completed-only maximum and fault preservation; CLIMBING/DESCENDING reported only "
         "for a confirmed crossing (synthetic).");
    return 0;
}
