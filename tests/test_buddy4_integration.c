#include "buddy4_utk.h"
#include "robot_state.h"
#include "encoder.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static uint64_t now;
static int pitch;
static int distance;
static bool encoder_ok = true;
static bool preempt_motion;
static unsigned raw_bad_edges;
uint64_t buddy4_time_us(void) { return now; }
void encoder_read(EncoderReading *out) {
    memset(out,0,sizeof(*out));out->left_count=out->right_count=(uint32_t)distance;
    out->left_invalid=raw_bad_edges;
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
    s->ay_mg = (int)lround(-1000*sin(angle));
    s->az_mg = (int)lround(1000*cos(angle));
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
    assert(!b.report.height_valid && !b.monitor.hump_sequence_active);
    assert(!b.report.hump_active);
    assert(b.report.hump_result.incomplete_count == 1);
    for(int i=0;i<50;i++) tick(&b,3000,0);
    assert(b.report.hump_result.incomplete_count == 1);
    assert(b.report.maximum_height_mm == max && b.report.maximum_height_valid);
    puts("Buddy4 integration: real calibration/update/odometry path, crest, nonzero height, encoder loss, persistent cancellation, slow climb and bad-edge recovery passed.");
    return 0;
}
