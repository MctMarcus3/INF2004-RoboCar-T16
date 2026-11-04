/* Deterministic 10 ms regression for one-wheel ramp pause (synthetic geometry).
 * Does not claim to reproduce encoder or chassis behavior from the sparse
 * hardware serial log. No firmware diagnostics or other buddies modified. */
#include "imu_monitor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static imu_monitor_t m;
static imu_monitor_config_t cfg;
static uint64_t now;
static int travelled_mm;

static void tick(int pitch_cd, int roll_cd, int forward_mm)
{
    const double radians_per_cd = 3.14159265358979323846 / 18000.0;
    double pitch = pitch_cd * radians_per_cd;
    double roll = roll_cd * radians_per_cd;
    imu_sample_t s;
    memset(&s, 0, sizeof(s));
    now += 10000U;
    travelled_mm += forward_mm;
    s.ax_mg = (int)lround(-1000.0 * sin(pitch));
    s.ay_mg = (int)lround(1000.0 * cos(pitch) * sin(roll));
    s.az_mg = (int)lround(1000.0 * cos(pitch) * cos(roll));
    s.mx_mgauss = 400;
    s.my_mgauss = 0;
    s.mz_mgauss = 0;
    s.timestamp_us = now;
    s.valid = 1U;
    s.odometry.valid = true;
    s.odometry.timestamp_us = now;
    s.odometry.left_count = s.odometry.right_count = (uint32_t)travelled_mm;
    s.odometry.left_counts_per_metre = 1000U;
    s.odometry.right_counts_per_metre = 1000U;
    assert(imu_monitor_update(&m, &cfg, &s));
}

static void repeat(int pitch_cd, int roll_cd, int mm, unsigned count)
{
    for (unsigned i = 0; i < count; i++) tick(pitch_cd, roll_cd, mm);
}

static void test_rising_side_pause(int roll_sign)
{
    imu_monitor_init(&m);
    cfg = imu_monitor_default_config();
    cfg.use_encoder_height = 1U;
    cfg.maximum_hump_duration_ms = 15000U;
    now = 0;
    travelled_mm = 0;

    repeat(0, 0, 0, 65); /* flat calibration of terrain baseline */
    repeat(-630, 520 * roll_sign, 2, 15); /* enter from negative pitch */
    assert(m.hump_sequence_active);
    assert(m.hump_state == IMU_HUMP_CLIMBING);
    repeat(-320, 500 * roll_sign, 1, 10); /* approach half-way pose */
    assert(m.hump_state == IMU_HUMP_CLIMBING);
    repeat(-320, 500 * roll_sign, 0, 200); /* 2-second motionless pause */
    assert(m.hump_sequence_active);
    assert(!m.hump_descent_seen);
    assert(m.hump_state == IMU_HUMP_CLIMBING);
    assert(m.completed_hump_count == 0);

    repeat(-200, 140 * roll_sign, 2, 20); /* roll returns towards level */
    assert(m.hump_descent_seen);
    assert(m.hump_state == IMU_HUMP_DESCENDING);
    repeat(-560, -120 * roll_sign, 2, 20);
    repeat(0, 0, 0, 140); /* flat for >1.2 s; one completion */
    assert(!m.hump_sequence_active);
    assert(m.hump_state == IMU_HUMP_IDLE);
    assert(m.completed_hump_count == 1);
    assert(m.hump_result.kind == HUMP_RESULT_COMPLETED);
    assert(m.hump_result.incomplete_count == 0);
    /* Negative pitch throughout cannot prove a positive height. No false
     * 0 mm height claim should be marked valid after a crossing. */
    assert(!m.last_height_valid);
    assert(!m.maximum_height_valid);
}


/* The recorded halfway pose has about 3 degrees of roll, close to the
 * threshold. A short dip below 3 degrees must not discard a candidate that
 * already crossed the threshold. This test is SYNTHETIC: no encoder counts
 * were printed in the physical serial log. */
static void test_entry_hysteresis_and_pre_entry_pause(int roll_sign)
{
    imu_monitor_init(&m);
    cfg = imu_monitor_default_config();
    cfg.use_encoder_height = 1U;
    cfg.maximum_hump_duration_ms = 15000U;
    now = 0;
    travelled_mm = 0;

    repeat(0, 0, 0, 70);
    repeat(-170, 270 * roll_sign, 0, 20);
    /* Momentarily exceed the configured 3-degree roll threshold with
     * insufficient forward distance to activate a crossing. */
    repeat(-170, 390 * roll_sign, 1, 6);
    assert(!m.hump_sequence_active);
    /* Briefly relax to ~2.75 degrees, still outside the level threshold.
     * Valid continued travel should confirm the same candidate, not reset
     * and lose the first few millimetres. */
    repeat(-170, 275 * roll_sign, 1, 12);
    assert(m.hump_sequence_active);
    assert(m.hump_state == IMU_HUMP_CLIMBING);
    repeat(-170, 310 * roll_sign, 0, 200); /* 2-second pause */
    assert(m.hump_sequence_active && !m.hump_descent_seen);
    assert(m.hump_state == IMU_HUMP_CLIMBING);

    repeat(100, 550 * roll_sign, 2, 20);
    repeat(220, 150 * roll_sign, 2, 20);
    assert(m.hump_descent_seen);
    repeat(0, 0, 0, 140);
    assert(m.completed_hump_count == 1);
}

static void test_tilt_without_forward_travel(void)
{
    imu_monitor_init(&m);
    cfg = imu_monitor_default_config();
    cfg.use_encoder_height = 1U;
    cfg.maximum_hump_duration_ms = 15000U;
    now = 0;
    travelled_mm = 0;
    repeat(0, 0, 0, 70);
    repeat(-170, 390, 0, 30);
    repeat(-170, 275, 0, 220);
    assert(!m.hump_sequence_active);
    assert(m.completed_hump_count == 0);
    repeat(0, 0, 0, 40);
    assert(!m.hump_sequence_active);
}

/* Sparse angles from the actual Nov 4 serial capture, expanded into
 * synthetic 10-ms intervals. No encoder travel was printed on the hardware;
 * the forward-mm values below are TEST ASSUMPTIONS, not measured data.
 * This checks that a stable ~3.5-degree rising-side roll and even a brief
 * pitch reversal do not become DESCENDING before a later ~5.5-degree peak. */
static void test_recorded_shape_with_late_roll_crest(int roll_sign)
{
    imu_monitor_init(&m);
    cfg = imu_monitor_default_config();
    cfg.use_encoder_height = 1U;
    cfg.maximum_hump_duration_ms = 15000U;
    now = 0;
    travelled_mm = 0;
    repeat(0, 0, 0, 70);

    repeat(306, 88 * roll_sign, 0, 50);  /* sample 531 */
    repeat(450, 3 * roll_sign, 0, 50);   /* sample 581 */
    /* The serial log prints once per ~500 ms: one unprinted qualifying
     * roll excursion is assumed to obtain the observed active state. */
    repeat(-211, 350 * roll_sign, 1, 20);
    repeat(-211, 134 * roll_sign, 1, 30);/* sample 631, encoder travel resumes */
    assert(m.hump_sequence_active);
    assert(m.hump_state == IMU_HUMP_CLIMBING);
    repeat(-354, 80 * roll_sign, 1, 50); /* sample 681, pitching down while rising */
    repeat(-256, 348 * roll_sign, 1, 50);/* sample 732: false descent in hardware */
    assert(!m.hump_descent_seen);
    repeat(-202, 350 * roll_sign, 0, 50);
    repeat(-200, 348 * roll_sign, 0, 50);
    repeat(-183, 387 * roll_sign, 0, 50);
    repeat(-196, 337 * roll_sign, 0, 50);
    repeat(-168, 375 * roll_sign, 0, 50);/* 2.5 s approximate held-sideways pose */
    assert(m.hump_sequence_active && !m.hump_descent_seen);
    assert(m.hump_state == IMU_HUMP_CLIMBING);

    repeat(-40, 378 * roll_sign, 1, 50);
    repeat(-421, 470 * roll_sign, 1, 50);
    repeat(-338, 549 * roll_sign, 1, 50);
    repeat(-229, 550 * roll_sign, 1, 50);
    assert(!m.hump_descent_seen); /* Later roll peak: still climbing. */
    repeat(-277, 193 * roll_sign, 1, 50);
    repeat(157, 424 * roll_sign, 1, 50); /* Brief roll bounce */
    repeat(221, 12 * roll_sign, 1, 50);
    assert(m.hump_descent_seen && m.hump_state == IMU_HUMP_DESCENDING);
    repeat(0, 0, 0, 140);
    assert(m.completed_hump_count == 1);
    assert(m.hump_result.incomplete_count == 0);
}

int main(void)
{
    test_rising_side_pause(1);  /* one-wheel hump, first tilt polarity */
    test_rising_side_pause(-1); /* mirrored wheel-side roll */
    test_entry_hysteresis_and_pre_entry_pause(1);
    test_entry_hysteresis_and_pre_entry_pause(-1);
    test_tilt_without_forward_travel();
    test_recorded_shape_with_late_roll_crest(1);
    test_recorded_shape_with_late_roll_crest(-1);
    puts("PASS Buddy4 one-wheel pause: delayed descent past rising-side pause, recorded tilt-shape regression, both roll signs, no stationary false entry");
    return 0;
}
