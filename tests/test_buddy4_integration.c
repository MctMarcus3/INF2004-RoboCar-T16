#include "buddy4_utk.h"
#include "buddy4_data.h"
#include "robot_state.h"
#include "encoder.h"
#include "robot_hardware.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static uint64_t now;
static int pitch;
static int roll; /* centidegrees; 0 in every pitch scenario */
static int distance;
static bool encoder_ok = true;
static bool preempt_motion;
static unsigned raw_bad_edges;
static unsigned raw_right_bad_edges;
uint64_t buddy4_time_us(void) { return now; }
void encoder_read(EncoderReading *out) {
    memset(out,0,sizeof(*out));
    /* distance is in mm; the encoder reports counts at the configured scale. */
    out->left_count=out->right_count=
        (uint32_t)((int64_t)distance*ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE/1000);
    out->left_invalid=raw_bad_edges;
    out->right_invalid=raw_right_bad_edges;
}
ER tk_dly_tsk(RELTIM ms) { now += (uint64_t)ms * 1000; return E_OK; }
bool lsm303dlhc_init(lsm303dlhc_t *d, const UB *name) {
    (void)name; d->initialized = true; return true;
}
void lsm303dlhc_close(lsm303dlhc_t *d) { d->initialized = false; }
/* Startup-calibration scripts (test_startup_calibration only): sensor-frame
 * sample per 1-based read; returning false is a failed I2C read. */
static bool (*script)(unsigned read, lsm303dlhc_sample_t *s);
static unsigned script_reads;
bool lsm303dlhc_read(lsm303dlhc_t *d, lsm303dlhc_sample_t *s) {
    assert(d->initialized);
    memset(s,0,sizeof(*s));
    if (script) {
        s->az_mg = 1000; s->my_mgauss = 400; s->valid = 1; s->timestamp_us = now;
        return script(++script_reads, s);
    }
    double angle = pitch * 3.141592653589793 / 18000;
    double side = roll * 3.141592653589793 / 18000;
    /* Mounted 90 degrees: vehicle pitch -> sensor y, vehicle roll -> -sensor x. */
    s->ay_mg = (int)lround(-1000*sin(angle));
    s->ax_mg = (int)lround(-1000*cos(angle)*sin(side));
    s->az_mg = (int)lround(1000*cos(angle)*cos(side));
    s->my_mgauss = 400; s->valid = 1; s->timestamp_us = now;
    if (preempt_motion) {
        robot_state_lock();
        robot_state_get()->odometry_timestamp_us = now + 1000;
        robot_state_unlock();
    }
    return true;
}
static void tick(buddy4_t *b, int p, int travel) {
    now += 10000; pitch = p; distance += travel;
    robot_state_lock();
    RobotState *s = robot_state_get();
    s->encoder_valid = encoder_ok; s->encoder_calibrated = 1;
    s->odometry_timestamp_us = now;
    s->left_distance_mm = s->right_distance_mm = distance;
    robot_state_unlock();
    assert(buddy4_update(b));
}
/* Roll-led crossings through buddy4_init()/buddy4_update(): the official
 * roll-led height is KINc's, configured by BUDDY4_KINC_IMU_HEIGHT_MM, and the
 * monitor's values reach the report unchanged. A double-precision reference
 * of KINc (exact 1 - exp(-dt/tau) gain, tau = sqrt(z/g)) on the monitor's
 * roll gives an independent expected height. Synthetic gravity-only input. */
static double ref1, ref2, ref_peak;
static void roll_tick(buddy4_t *b, int r, int travel) {
    bool was_init = b->monitor.initialized, was_active = b->monitor.hump_sequence_active;
    int32_t base = b->monitor.terrain_base_roll_cd;
    roll = r;
    tick(b, 0, travel);
    const imu_monitor_t *m = &b->monitor;
    const buddy4_report_t *rep = &b->report;
    double x = m->roll_cd;
    if (!was_init) { ref1 = ref2 = x; }
    else {
        double a = 1.0 - exp(-0.010 / sqrt(BUDDY4_KINC_IMU_HEIGHT_MM / 9806.65));
        ref1 += a * (x - ref1); ref2 += a * (ref1 - ref2);
    }
    if (m->hump_sequence_active) {
        if (!was_active || fabs(ref2 - base) > fabs(ref_peak)) ref_peak = ref2 - base;
    }
    /* Report == monitor on every sample (live, peak, last, maximum, flags). */
    assert(rep->height_valid == m->height_valid);
    assert(rep->current_height_mm == m->current_hump_height_um / 1000);
    assert(rep->current_peak_height_mm == (m->peak_hump_height_um + 500U) / 1000U);
    assert(rep->last_height_valid == m->last_height_valid &&
           rep->last_height_mm == m->last_completed_hump_height_mm);
    assert(rep->maximum_height_valid == m->maximum_height_valid &&
           rep->maximum_height_mm == m->maximum_hump_height_mm);
    assert(rep->hump_active == m->hump_sequence_active);
    assert(rep->hump_result.sequence == m->hump_result.sequence);
    if (m->hump_sequence_active && m->terrain_rise_axis_roll && m->height_valid) {
        /* Live peak is KINc's window peak x wheel spacing. */
        double expect = 111.0 * sin(abs(m->kinc.peak_cd) / 100.0 * 3.141592653589793 / 180.0);
        assert(fabs(rep->current_peak_height_mm - expect) <= 1.0);
    }
}
static unsigned roll_crossing(buddy4_t *b, int r, unsigned completions) {
    for (int i = 0; i < 100; i++) roll_tick(b, 0, 2);
    for (int i = 0; i < 60; i++) {
        roll_tick(b, r, 2);
        if (i == 30) {
            assert(b->monitor.hump_sequence_active && b->monitor.terrain_rise_axis_roll);
            assert(b->report.height_valid && b->report.current_peak_height_mm > 0);
        }
    }
    for (int i = 0; i < 160; i++) roll_tick(b, 0, 2);
    const imu_kinc_result_t *k = &b->monitor.kinc.last;
    assert(b->report.completed_hump_count == completions);
    assert(b->report.hump_result.kind == HUMP_RESULT_COMPLETED);
    assert(k->sequence == b->report.hump_result.sequence);
    assert(k->status == IMU_KINC_VALID && k->imu_height_mm == BUDDY4_KINC_IMU_HEIGHT_MM);
    assert((k->peak_cd > 0) == (r > 0) && k->entry_sign == (r > 0 ? 1 : -1));
    assert(b->report.last_height_valid);
    assert(b->report.last_height_mm == (k->height_um + 500U) / 1000U);
    unsigned expect = (unsigned)lround(111.0 * sin(fabs(ref_peak) / 100.0 * 3.141592653589793 / 180.0));
    assert(b->report.last_height_mm + 1U >= expect && b->report.last_height_mm <= expect + 1U);
    /* Bounded by the static tilt: 111 mm x sin(|r|). */
    assert(b->report.last_height_mm > 0U &&
           b->report.last_height_mm <= (unsigned)lround(111.0 * sin(abs(r) / 100.0 * 3.141592653589793 / 180.0)) + 1U);
    return b->report.last_height_mm;
}
static void test_roll_led_propagation(void) {
    buddy4_t b;
    roll = 0; pitch = 0; encoder_ok = true; preempt_motion = false;
    assert(buddy4_init(&b));
    assert(b.config.kinc_imu_height_mm == BUDDY4_KINC_IMU_HEIGHT_MM);
    assert(b.config.roll_track_width_mm == 111U);
    assert(buddy4_calibrate_stationary(&b,200,10)); /* production tilt filter kept */
    unsigned left = roll_crossing(&b, 700, 1);
    assert(b.report.maximum_height_valid && b.report.maximum_height_mm == left);
    unsigned right = roll_crossing(&b, -700, 2);
    assert(right + 1U >= left && right <= left + 1U); /* mirror image */
    assert(b.report.maximum_height_mm == (left > right ? left : right));
    unsigned small = roll_crossing(&b, 400, 3);
    assert(small < left && b.report.maximum_height_mm == (left > right ? left : right));
    assert(b.report.hump_result.incomplete_count == 0);
    printf("Buddy4 integration: roll-led KINc (z=%u mm) through buddy4_update -> report: "
           "+7 deg %u mm, -7 deg %u mm, +4 deg %u mm, max %u mm\n",
           (unsigned)BUDDY4_KINC_IMU_HEIGHT_MM, left, right, small, b.report.maximum_height_mm);
}

/* Startup calibration (buddy4_calibrate_stationary) against scripted sensor
 * behaviour at power-on. Sensor y is vehicle x (90 degree mounting). A still
 * car carries a +20 mg vehicle-x offset, so the committed bias shows exactly
 * which samples were averaged. Synthetic; no hardware timing is claimed. */
#define CAL_BUDGET (BUDDY4_STARTUP_CAL_BUDGET_MS / IMU_PERIOD_MS)
static unsigned disturbed_until;
static int script_value;
static bool still(unsigned r, lsm303dlhc_sample_t *s) { (void)r; s->ay_mg = 20; return true; }
/* Accelerometer not converting yet (reads zero), then a hand on the car. */
static bool early_handling(unsigned r, lsm303dlhc_sample_t *s) {
    if (r <= 30U) { s->az_mg = 0; return true; }
    if (r <= 80U) { s->ay_mg = (r & 1U) ? 400 : -400; return true; }
    return still(r, s);
}
/* Servo-centring style vibration inside the +/-153 mg pose band, then still. */
static bool early_vibration(unsigned r, lsm303dlhc_sample_t *s) {
    if (r <= 60U) { s->ay_mg = 20 + ((r & 1U) ? 100 : -100); return true; }
    return still(r, s);
}
static bool single_bump(unsigned r, lsm303dlhc_sample_t *s) {
    if (r == 151U) { s->ay_mg = 500; return true; }
    return still(r, s);
}
static bool vibration_forever(unsigned r, lsm303dlhc_sample_t *s) {
    s->ay_mg = 20 + ((r & 1U) ? 100 : -100); return true;
}
static bool handling_forever(unsigned r, lsm303dlhc_sample_t *s) {
    s->ay_mg = (r & 1U) ? 400 : -400; return true;
}
static bool disturbed_then_still(unsigned r, lsm303dlhc_sample_t *s) {
    if (r <= disturbed_until) { s->ay_mg = 400; return true; }
    return still(r, s);
}
static bool transient_read_failure(unsigned r, lsm303dlhc_sample_t *s) {
    return (r < 100U || r > 102U) && still(r, s);
}
static bool read_fails_from_50(unsigned r, lsm303dlhc_sample_t *s) { return r < 50U && still(r, s); }
static bool alternate_read_failure(unsigned r, lsm303dlhc_sample_t *s) { return !(r & 1U) && still(r, s); }
static bool constant_tilt(unsigned r, lsm303dlhc_sample_t *s) { (void)r; s->ay_mg = script_value; return true; }
static bool constant_z(unsigned r, lsm303dlhc_sample_t *s) { (void)r; s->az_mg = script_value; return true; }
static bool noise(unsigned r, lsm303dlhc_sample_t *s) {
    s->ay_mg = (r & 1U) ? script_value : -script_value; return true;
}
static bool startup(buddy4_t *b, bool (*fn)(unsigned, lsm303dlhc_sample_t *), uint32_t period) {
    assert(buddy4_init(b));
    script = fn; script_reads = 0;
    bool ok = buddy4_calibrate_stationary(b, BUDDY4_CALIBRATION_SAMPLES, period);
    script = NULL;
    assert(ok == b->calibrated);
    if (!ok) /* nothing from a rejected search reaches the monitor */
        assert(!b->monitor.accel_bias_x_mg && !b->monitor.accel_bias_y_mg && !b->monitor.accel_bias_z_mg);
    return ok;
}
static void rejected(const buddy4_t *b, unsigned read, unsigned pose, unsigned spread) {
    assert(b->startup_cal_rejected.read == read && b->startup_cal_rejected.pose == pose &&
           b->startup_cal_rejected.spread == spread);
}
static void test_startup_calibration(void) {
    buddy4_t b;
    /* 1. Still from the first read: one window, 200 reads, as before. */
    assert(startup(&b, still, IMU_PERIOD_MS));
    assert(script_reads == 200U && b.startup_cal_attempts == 1U && b.startup_cal_reason == 0U);
    assert(b.startup_cal_accepted == 200U);
    rejected(&b, 0, 0, 0);
    assert(b.monitor.accel_bias_x_mg == 20 && !b.monitor.accel_bias_y_mg && !b.monitor.accel_bias_z_mg);
    /* 2. Not converting, then handled, then still: 80 rejected reads, and the
     *    zero/tilted samples never reach the bias. (Old: both attempts were
     *    used by reads 1 and 2, then IMU_CAL_ERROR.) */
    assert(startup(&b, early_handling, IMU_PERIOD_MS));
    assert(script_reads == 80U + 200U && b.startup_cal_attempts == 81U);
    rejected(&b, 0, 80, 0);
    assert(b.monitor.accel_bias_x_mg == 20 && !b.monitor.accel_bias_z_mg);
    /*    Vibration that stays inside the pose band: the spread check discards
     *    the whole first window; the bias comes from the clean second one. */
    assert(startup(&b, early_vibration, IMU_PERIOD_MS));
    assert(script_reads == 400U && b.startup_cal_attempts == 2U);
    rejected(&b, 0, 0, 1);
    assert(b.monitor.accel_bias_x_mg == 20);
    /* 8. First window rejected by a bump, valid second window. */
    assert(startup(&b, single_bump, IMU_PERIOD_MS));
    assert(script_reads == 151U + 200U && b.startup_cal_attempts == 2U);
    rejected(&b, 0, 1, 0);
    assert(b.monitor.accel_bias_x_mg == 20);
    /* 3. Never settles: bounded, the genuine reason reported, nothing applied. */
    assert(!startup(&b, vibration_forever, IMU_PERIOD_MS));
    assert(script_reads == CAL_BUDGET && b.startup_cal_reason == 4U && b.startup_cal_accepted == 200U);
    rejected(&b, 0, 0, CAL_BUDGET / 200U);
    assert(!startup(&b, handling_forever, IMU_PERIOD_MS));
    assert(script_reads == CAL_BUDGET && b.startup_cal_reason == 3U);
    rejected(&b, 0, CAL_BUDGET, 0);
    /*    Budget edge: a disturbance of budget-200 reads leaves exactly one
     *    window; one read longer and startup fails (no indefinite search). */
    disturbed_until = CAL_BUDGET - 200U;
    assert(startup(&b, disturbed_then_still, IMU_PERIOD_MS) && script_reads == CAL_BUDGET);
    disturbed_until = CAL_BUDGET - 199U;
    assert(!startup(&b, disturbed_then_still, IMU_PERIOD_MS) && script_reads == CAL_BUDGET);
    assert(b.startup_cal_reason == 3U && b.startup_cal_accepted == 199U);
    /* 4. Transient read failure (three reads): window restarts, then passes. */
    assert(startup(&b, transient_read_failure, IMU_PERIOD_MS));
    assert(script_reads == 102U + 200U && b.startup_cal_attempts == 4U);
    rejected(&b, 3, 0, 0);
    assert(b.monitor.accel_bias_x_mg == 20);
    /* 5. Persistent read failure: reported after IMU_READ_FAILURE_LIMIT
     *    consecutive failures, without waiting for the budget. */
    assert(!startup(&b, read_fails_from_50, IMU_PERIOD_MS));
    assert(script_reads == 49U + IMU_READ_FAILURE_LIMIT && b.startup_cal_reason == 2U);
    rejected(&b, IMU_READ_FAILURE_LIMIT, 0, 0);
    /*    Every other read failing never completes a window: bounded failure. */
    assert(!startup(&b, alternate_read_failure, IMU_PERIOD_MS));
    assert(script_reads == CAL_BUDGET && b.startup_cal_reason == 2U);
    /* 6. Tilted pose, and the unchanged per-sample limits (+/-153 mg). */
    script_value = 300;
    assert(!startup(&b, constant_tilt, IMU_PERIOD_MS));
    assert(script_reads == CAL_BUDGET && b.startup_cal_reason == 3U && b.startup_cal_ax_mg == 300);
    script_value = 153;
    assert(startup(&b, constant_tilt, IMU_PERIOD_MS) && script_reads == 200U);
    assert(b.monitor.accel_bias_x_mg == 153);
    script_value = 154;
    assert(!startup(&b, constant_tilt, IMU_PERIOD_MS) && b.startup_cal_reason == 3U);
    script_value = 847;
    assert(startup(&b, constant_z, IMU_PERIOD_MS) && b.monitor.accel_bias_z_mg == -153);
    script_value = 846;
    assert(!startup(&b, constant_z, IMU_PERIOD_MS) && b.startup_cal_reason == 3U);
    /* 7. Noise: unchanged 400 mg^2 (20 mg RMS) spread limit. */
    script_value = 20;
    assert(startup(&b, noise, IMU_PERIOD_MS) && script_reads == 200U);
    script_value = 21;
    assert(!startup(&b, noise, IMU_PERIOD_MS) && b.startup_cal_reason == 4U);
    rejected(&b, 0, 0, CAL_BUDGET / 200U);
    /* A long sample period never leaves less than one full window. */
    assert(startup(&b, still, 100U) && script_reads == 200U);
    printf("Buddy4 startup calibration: still, settle-after-zero/handling/vibration/bump, "
           "never-settling, %u-read budget edge, transient and persistent read failure, tilt, "
           "+/-153 mg and 20 mg RMS limits passed (synthetic).\n", (unsigned)CAL_BUDGET);
}

/* Startup read-failure policy and the budget/counter boundaries. A failed
 * read here is lsm303dlhc_read() returning false: an I2C transfer error, or
 * a magnetometer value outside -2048..2047. A sensor that is not converting
 * yet reads zero (a pose rejection, case 2 above), not a failed read. */
#define I2C_TIMEOUT_US 1000000U /* DEVCNF_I2C0_TMO: a stuck transfer blocks 1 s */
static unsigned fail_first;
static bool fail_first_then_still(unsigned r, lsm303dlhc_sample_t *s) {
    return r > fail_first && still(r, s);
}
/* Nine failed reads, one zero (not converting) read, nine more, then still. */
static bool failures_split_by_zero(unsigned r, lsm303dlhc_sample_t *s) {
    if (r == 10U) { s->az_mg = 0; return true; }
    return r > 19U && still(r, s);
}
static bool every_read_times_out(unsigned r, lsm303dlhc_sample_t *s) {
    (void)r; (void)s; now += I2C_TIMEOUT_US; return false;
}
/* Marginal bus: nine transfers time out, the tenth succeeds, repeatedly. */
static bool intermittent_timeouts(unsigned r, lsm303dlhc_sample_t *s) {
    if (r % 10U) { now += I2C_TIMEOUT_US; return false; }
    return still(r, s);
}
static uint64_t timed_startup(buddy4_t *b, bool (*fn)(unsigned, lsm303dlhc_sample_t *),
                              uint32_t period, bool *ok) {
    uint64_t start = now;
    *ok = startup(b, fn, period);
    return now - start;
}
static void test_startup_read_failure_policy(void) {
    buddy4_t b;
    bool ok;
    /* A. Ten consecutive failed reads, then valid stationary readings: the
     *    search ends at the tenth failure (100 ms of sampling), reports READ,
     *    and the stationary samples that follow are never read or applied. */
    fail_first = IMU_READ_FAILURE_LIMIT;
    uint64_t t = timed_startup(&b, fail_first_then_still, IMU_PERIOD_MS, &ok);
    assert(!ok && script_reads == IMU_READ_FAILURE_LIMIT);
    assert(t == (uint64_t)IMU_READ_FAILURE_LIMIT * IMU_PERIOD_MS * 1000U);
    assert(b.startup_cal_reason == 2U && b.startup_cal_accepted == 0U);
    assert(b.startup_cal_attempts == IMU_READ_FAILURE_LIMIT);
    rejected(&b, IMU_READ_FAILURE_LIMIT, 0, 0);
    /*    One fewer failure: the first full window after them is accepted. */
    fail_first = IMU_READ_FAILURE_LIMIT - 1U;
    assert(startup(&b, fail_first_then_still, IMU_PERIOD_MS));
    assert(script_reads == IMU_READ_FAILURE_LIMIT - 1U + 200U);
    assert(b.startup_cal_attempts == IMU_READ_FAILURE_LIMIT && b.monitor.accel_bias_x_mg == 20);
    rejected(&b, IMU_READ_FAILURE_LIMIT - 1U, 0, 0);
    /*    The limit counts consecutive failures only: a successful read that is
     *    rejected for pose (zero) restarts the count, as at run time. */
    assert(startup(&b, failures_split_by_zero, IMU_PERIOD_MS) && script_reads == 19U + 200U);
    rejected(&b, 18U, 1U, 0);
    /* B. Every transfer blocks for the I2C timeout: the consecutive limit ends
     *    the search after ten reads (about 10 s), before any time limit. */
    t = timed_startup(&b, every_read_times_out, IMU_PERIOD_MS, &ok);
    assert(!ok && script_reads == IMU_READ_FAILURE_LIMIT && b.startup_cal_reason == 2U);
    assert(t == (uint64_t)IMU_READ_FAILURE_LIMIT * (I2C_TIMEOUT_US + IMU_PERIOD_MS * 1000U));
    /* C. Budget boundary: a car that never settles uses exactly the 10 s
     *    sampling budget (1000 reads at 10 ms), never more. */
    t = timed_startup(&b, handling_forever, IMU_PERIOD_MS, &ok);
    assert(!ok && script_reads == CAL_BUDGET && t == BUDDY4_STARTUP_CAL_BUDGET_MS * 1000ULL);
    /*    Last-read rejections: the final rejection is counted and ends the
     *    search without opening another window (attempts == rejections). */
    assert(b.startup_cal_attempts == CAL_BUDGET);
    assert(!startup(&b, vibration_forever, IMU_PERIOD_MS));
    assert(b.startup_cal_attempts == CAL_BUDGET / 200U && b.startup_cal_accepted == 200U);
    /*    Budget spent mid-window: the last rejection's reason is kept and the
     *    partial window is reported (attempts == rejections + 1). */
    disturbed_until = CAL_BUDGET - 199U;
    assert(!startup(&b, disturbed_then_still, IMU_PERIOD_MS));
    assert(b.startup_cal_attempts == CAL_BUDGET - 198U && b.startup_cal_accepted == 199U);
    rejected(&b, 0, CAL_BUDGET - 199U, 0);
    /* D. Counter saturation is reachable only with a shorter sample period
     *    (1 ms: a 10000-read budget). Counters stop at 1023 and never spill
     *    into a neighbouring field; at 10 ms the total is at most 1000. */
    assert(!startup(&b, handling_forever, 1U) && script_reads == 10000U);
    assert(b.startup_cal_attempts == 10000U);
    rejected(&b, 0, 1023U, 0);
    assert(!startup(&b, alternate_read_failure, 1U) && script_reads == 10000U);
    assert(b.startup_cal_attempts == 5001U && b.startup_cal_reason == 2U);
    rejected(&b, 1023U, 0, 0);
    /* E. Wall-time boundary: blocked transfers that never reach ten in a row.
     *    The 1000-period budget alone would allow 900 one-second timeouts
     *    (about 15 min, while the dashboard cannot intervene). The time limit
     *    (twice the 10 s sampling budget) ends the search with TIMEOUT. */
    t = timed_startup(&b, intermittent_timeouts, IMU_PERIOD_MS, &ok);
    printf("  intermittent 1 s timeouts: %u reads, %llu ms, reason %u\n", script_reads,
           (unsigned long long)(t / 1000U), (unsigned)b.startup_cal_reason);
    assert(!ok && b.startup_cal_reason == 5U);
    assert(t >= 2ULL * BUDDY4_STARTUP_CAL_BUDGET_MS * 1000U);
    assert(t < 2ULL * BUDDY4_STARTUP_CAL_BUDGET_MS * 1000U + I2C_TIMEOUT_US + IMU_PERIOD_MS * 1000U);
    /*    Reads 1-22 (20 failed); before read 23, 20.22 s have passed. */
    assert(script_reads == 22U && b.startup_cal_attempts == 21U && b.startup_cal_accepted == 0U);
    rejected(&b, 20U, 0, 0);
    /*    A 150 ms period (one window = 30 s) keeps its one-window guarantee:
     *    the limit scales with the window budget, not a fixed 20 s. */
    assert(startup(&b, still, 150U) && script_reads == 200U);
    printf("Buddy4 startup read-failure policy: 10 consecutive failures end the search "
           "(stationary samples after them unused), 9 do not, a valid read restarts the count, "
           "all-timeout bus ends after 10 reads; 10 s budget edge, last-read and mid-window "
           "endings, 1023 counter saturation and the 20 s wall-time limit passed (synthetic).\n");
}
int main(void) {
    buddy4_t b;
    assert(robot_state_init());
    assert(buddy4_init(&b));
    assert(b.config.use_encoder_height);
    assert(buddy4_calibrate_stationary(&b,200,10));
    b.config.tilt_alpha_milli = 0; /* exact synthetic geometry, filter tested elsewhere */
    for(int i=0;i<60;i++) tick(&b,0,0);
    tick(&b,3000,0);
    preempt_motion = true;
    for(int i=0;i<20;i++) tick(&b,3000,5);
    assert(!b.report.maximum_height_valid && !b.report.last_height_valid);
    assert(b.report.completed_hump_count == 0);
    assert(b.report.height_valid && b.report.current_height_mm >= 49 && b.report.current_height_mm <= 50);
    assert(b.report.hump_active);
    preempt_motion = false;
    /* After a long climb, 10ms level must not abort at a level crest. */
    for(int i=0;i<40;i++) tick(&b,3000,0);
    tick(&b,0,0);
    assert(b.monitor.hump_sequence_active && b.report.hump_result.incomplete_count == 0);
    assert(b.report.hump_active && b.report.hump_state == IMU_HUMP_CLIMBING);
    tick(&b,-3000,0);
    for(int i=0;i<20;i++) tick(&b,-3000,5);
    assert(b.monitor.hump_descent_seen && b.report.hump_state == IMU_HUMP_DESCENDING);
    assert(!b.report.maximum_height_valid); /* Still provisional until flat. */
    for(int i=0;i<120;i++) tick(&b,0,0);
    assert(b.report.completed_hump_count == 1 && b.report.last_height_valid);
    assert(!b.report.hump_active);
    assert(b.report.last_height_mm >=49 && b.report.last_height_mm <= 50);
    assert(b.report.maximum_height_valid);
    unsigned max = b.report.maximum_height_mm;
    for(int i=0;i<60;i++) tick(&b,0,0);
    /* No encoders: tilt remains available, but no new traversal is claimed. */
    encoder_ok = false;
    tick(&b,3000,0); tick(&b,-3000,0); tick(&b,0,0);
    assert(b.report.completed_hump_count == 1 && b.report.last_height_valid);
    assert(b.report.maximum_height_mm == max);
    encoder_ok = true;
    for(int i=0;i<60;i++) tick(&b,0,0);
    tick(&b,3000,0);
    for(int i=0;i<60;i++) tick(&b,0,0);
    assert(b.report.hump_result.incomplete_count == 0); /* No travel. */
    tick(&b,3000,0);
    for(int i=0;i<10;i++) tick(&b,3000,2);
    for(int i=0;i<450;i++) tick(&b,3000,0);
    assert(b.monitor.hump_sequence_active); /* 4.5s pause retains crossing. */
    robot_state_lock(); robot_state_get()->left_encoder_invalid++; raw_bad_edges++; robot_state_unlock();
    tick(&b,3000,0);
    /* Right-encoder-only odometry: a LEFT bad edge (the known faulty encoder)
     * no longer cancels the crossing; a RIGHT bad edge does. */
    assert(b.monitor.hump_sequence_active && b.report.hump_active &&
           b.report.hump_result.incomplete_count == 0);
    raw_right_bad_edges++;
    tick(&b,3000,0);
    assert(!b.report.height_valid && !b.monitor.hump_sequence_active);
    assert(!b.report.hump_active);
    assert(b.report.hump_result.incomplete_count == 1);
    for(int i=0;i<50;i++) tick(&b,3000,0);
    assert(b.report.hump_result.incomplete_count == 1);
    assert(b.report.maximum_height_mm == max && b.report.maximum_height_valid);
    puts("Buddy4 integration: real calibration/update/odometry path, crest, nonzero height, encoder loss, persistent cancellation, slow climb and bad-edge recovery passed.");
    test_roll_led_propagation();
    test_startup_calibration();
    test_startup_read_failure_policy();
    return 0;
}
