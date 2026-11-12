#include "buddy4_utk.h"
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
bool lsm303dlhc_read(lsm303dlhc_t *d, lsm303dlhc_sample_t *s) {
    assert(d->initialized);
    memset(s,0,sizeof(*s));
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
    return 0;
}
