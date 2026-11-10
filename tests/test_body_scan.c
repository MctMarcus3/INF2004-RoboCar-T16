/* Real controller, typed acquisition and motion/PID commit interlocks with
 * synthetic time/encoder/echo/actuator sinks. Never operates hardware. */
#include "body_scan.h"
#include "robot_scan.h"
#include "robot_readiness.h"
#include "robot_diagnostics.h"
#include "task_motion.h"
#include "motion_feedback.h"
#include "ultrasonic.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static RobotState state;
static buddy4_snapshot_t imu;
static uint32_t now;
static MotionRequest request;
static unsigned logged, begins, echo_index, injection, delay_count, clock_calls;
static unsigned model_left_step;
static int echoes[5], output_left, output_right;
static bool feedback_valid = true;
static BodyScanRay last_ray;
static jmp_buf done;
RobotState *robot_state_get(void) { return &state; }
void robot_state_lock(void) {}
void robot_state_unlock(void) {}
uint64_t buddy4_time_us(void)
{
    if (++clock_calls == 4 && injection == 6) robot_body_scan_stop_locked(&state, BODY_LOCAL_STOP);
    return (uint64_t)now * 1000U;
}
static void fresh(void)
{
    state.motion_timestamp_ms = state.navigation_timestamp_ms = state.range_timestamp_ms = now;
    imu.timestamp_us = (uint64_t)now * 1000U;
}
static void baseline(uint32_t stamp)
{
    memset(&state, 0, sizeof(state)); memset(&imu, 0, sizeof(imu));
    now = stamp;
    state.application_ready = state.encoder_valid = state.encoder_calibrated = 1;
    state.wifi_connected = state.mqtt_connected = state.ultrasonic_enabled = 1;
    state.range_valid = state.motor_stopped = 1;
    state.front_distance_cm = 100; state.scan_angle_deg = 90; state.servo_pwm_status = 1;
    state.safety_stop = 1; state.nav_state = NAV_BODY_SCAN;
    state.left_kp_gain = state.right_kp_gain = 1000; /* real startup defaults */
    state.left_ki_gain = state.right_ki_gain = 2000;
    imu.flags = IMU_VALID | IMU_CALIBRATED; imu.heading_cd = 35900;
    fresh(); logged = begins = echo_index = injection = delay_count = 0;
    feedback_valid = true;
    clock_calls = 0;
    model_left_step = 1;
    assert(!robot_body_scan_blockers(&state, &imu, now));
    assert(!robot_scan_request_locked(&state));
    assert(!robot_servo_hold_request_locked(&state, 30, now));
    robot_auto_scan_configure_locked(&state, true, 2, now);
    assert(!state.auto_scan_enabled);
}
static void tick(void)
{
    now += 20U; fresh();
    robot_body_scan_step_locked(&state, &imu, now, &request);
    assert(abs(request.left_dcms) <= BODY_SPEED_DCMS && abs(request.right_dcms) <= BODY_SPEED_DCMS);
}
static void reach_capture(void)
{
    for (unsigned n = 0; n < 2000U; ++n)
    {
        tick();
        if (state.body_scan_phase == BODY_ACQUIRE) return;
        assert(state.body_scan_phase != BODY_ABORTED);
        state.left_distance_mm += request.left_dcms < 0 ? -(int)model_left_step : request.left_dcms > 0 ? (int)model_left_step : 0;
        state.right_distance_mm += request.right_dcms < 0 ? -1 : request.right_dcms > 0 ? 1 : 0;
    }
    assert(false);
}
static void cycle(unsigned left_step)
{
    baseline(UINT32_MAX - 3000U); /* full run crosses wrapping millisecond time */
    model_left_step = left_step;
    assert(robot_body_scan_start_locked(&state, &imu, now));
    assert(!state.width_valid && !state.profile_ready);
    for (unsigned i = 0; i < BODY_RAYS; ++i)
    {
        reach_capture();
        uint32_t epoch;
        assert(robot_body_scan_capture_locked(&state, now, &epoch));
        BodyScanRay ray;
        unsigned cm = i < 2U || i + 2U >= BODY_RAYS ? 401U : 100U;
        assert(robot_body_scan_submit_locked(&state, now, epoch, cm, cm == 401 ? 0 : 3, cm == 401 ? 5 : 3, &ray));
        assert(ray.index == i && ray.target_ddeg == -BODY_SPAN_DDEG + (int)i * BODY_STEP_DDEG);
        assert(!robot_body_scan_motion_permitted(&state, now)); /* logging freezes motion */
        robot_body_scan_logged_locked(&state, now, epoch, cm, true);
    }
    for (unsigned i = 0; i < 1000U && state.body_scan_phase != BODY_DONE; ++i)
    {
        tick();
        assert(state.body_scan_phase != BODY_ABORTED);
        state.left_distance_mm += request.left_dcms < 0 ? -(int)model_left_step : request.left_dcms > 0 ? (int)model_left_step : 0;
        state.right_distance_mm += request.right_dcms < 0 ? -1 : request.right_dcms > 0 ? 1 : 0;
    }
    assert(state.body_scan_phase == BODY_DONE && !state.is_running && state.safety_stop);
    assert(abs(state.left_distance_mm) <= 1 && abs(state.right_distance_mm) <= 1);
    assert(!state.width_valid && !state.apparent_width_available);
    state.range_valid = 1;
    assert(!robot_body_scan_start_locked(&state, &imu, now)); /* no unattended repeat */
}
static void faults(void)
{
    for (unsigned which = 0; which < 11U; ++which)
    {
        baseline(1000); assert(robot_body_scan_start_locked(&state, &imu, now));
        if (which == 0) state.wifi_connected = 0;
        if (which == 1) state.encoder_valid = 0;
        if (which == 2) state.ultrasonic_enabled = 0;
        if (which == 3) ++state.control_epoch;
        if (which == 4) state.left_distance_mm = 40;
        if (which == 5) imu.flags = 0;
        if (which == 6) state.motion_failed = 1;
        if (which == 7) now += BODY_LIMIT_MS;
        if (which == 8) state.servo_pwm_status = 2;
        if (which == 9) now += 1501U; /* no encoder progress */
        if (which == 10) { now += 101U; imu.timestamp_us = (uint64_t)now * 1000U; }
        if (which != 10) fresh();
        robot_body_scan_step_locked(&state, &imu, now, &request);
        assert(state.body_scan_phase == BODY_ABORTED && !state.is_running);
        assert(!request.left_dcms && !request.right_dcms);
        assert(!robot_body_scan_motion_permitted(&state, now));
    }
    baseline(1000); state.front_distance_cm = 39;
    assert(!robot_body_scan_start_locked(&state, &imu, now));
    state.front_distance_cm = 40;
    assert(robot_body_scan_start_locked(&state, &imu, now));
    reach_capture();
    uint32_t epoch; BodyScanRay ray;
    assert(robot_body_scan_capture_locked(&state, now, &epoch));
    state.left_distance_mm += 3;
    assert(!robot_body_scan_submit_locked(&state, now, epoch, 100, 3, 3, &ray));
    assert(state.body_scan_phase == BODY_ABORTED);
    baseline(1000); assert(robot_body_scan_start_locked(&state, &imu, now)); reach_capture();
    assert(robot_body_scan_capture_locked(&state, now, &epoch));
    robot_body_scan_stop_locked(&state, BODY_LOCAL_STOP);
    assert(!robot_body_scan_submit_locked(&state, now, epoch, 100, 3, 3, &ray));
}
static void coupled_turn(void)
{
    /* Reproduce the floor problem: one wheel reaches its nominal individual
     * arc first. It must remain commanded while the other catches up. */
    baseline(1000); assert(robot_body_scan_start_locked(&state,&imu,now));
    state.left_distance_mm=12; state.right_distance_mm=-8;
    tick();
    assert(request.left_dcms==BODY_SPEED_DCMS && request.right_dcms==-BODY_SPEED_DCMS);
    robot_body_scan_stop_locked(&state,BODY_LOCAL_STOP);
#if ROBOT_BODY_SCAN == 1
    for (unsigned dead=0; dead<2; ++dead)
    {
        baseline(1000); assert(robot_body_scan_start_locked(&state,&imu,now));
        for (unsigned n=0; n<200; ++n)
        {
            tick();
            if (state.body_scan_phase==BODY_ACQUIRE || state.body_scan_phase==BODY_ABORTED) break;
            if (request.mode==MOTION_SPEED)
            {
                assert(request.left_dcms && request.right_dcms &&
                       request.left_dcms==-request.right_dcms);
                state.left_distance_mm += dead ? 1 : 3;
                if (!dead) --state.right_distance_mm;
            }
        }
        if (dead) assert(state.body_scan_phase==BODY_ABORTED && state.body_scan_reason==BODY_STALL);
        else assert(state.body_scan_phase==BODY_ACQUIRE); /* 3:1 wheel response */
        robot_body_scan_stop_locked(&state,BODY_LOCAL_STOP);
    }
#endif
}
void ultrasonic_cancel(void) {}
bool ultrasonic_begin(uint32_t us) { (void)us; ++begins; return true; }
bool ultrasonic_poll(uint32_t us, INT *cm)
{ (void)us; assert(echo_index < 5U); *cm = echoes[echo_index++]; return true; }
bool robot_diagnostics_body_ray(uint32_t stamp, const BodyScanRay *ray)
{ (void)stamp; ++logged; last_ray = *ray; return injection != 1; }
static void acquisition(void)
{
    const int cases[][5] = {{100, 102, 101, -1, -1}, {-2,-2,-2,-2,-2}, {-2,-2,-1,-2,-2}};
    for (unsigned i = 0; i < 4U; ++i)
    {
        baseline(1000); assert(robot_body_scan_start_locked(&state, &imu, now)); reach_capture();
        memcpy(echoes, cases[i % 3U], sizeof(echoes));
        injection = i == 3U ? 1 : 0;
        for (unsigned j = 0; j < 250U && !logged; ++j)
        {
            now += 2; fresh();
            robot_body_scan_step_locked(&state, &imu, now, &request);
            assert(robot_body_scan_perception((uint64_t)now * 1000U));
        }
        assert(logged == 1 && begins == (i % 3U == 0 ? 3U : 5U));
        assert(last_ray.packed_cm == (i % 3U == 0 ? 101U : i == 1U ? 401U : 0U));
        if (i >= 2U) assert(state.body_scan_phase == BODY_ABORTED);
        robot_body_scan_stop_locked(&state, BODY_LOCAL_STOP);
        assert(!robot_body_scan_perception((uint64_t)now * 1000U));
    }
}
void robot_motion_read(MotionRequest *out)
{
    fresh(); robot_body_scan_step_locked(&state, &imu, now, &request); *out = request;
    if (injection == 7) out->left_dcms = 100;
    if (injection == 8) out->mode = MOTION_DISTANCE;
}
void motion_feedback_init(MotionFeedback *f, uint64_t us) { memset(f,0,sizeof(*f)); f->sample_us=us; f->valid=1; }
void motion_feedback_update(MotionFeedback *f, uint64_t us) { f->sample_us=us; f->valid=feedback_valid; }
void motor_set_speed(INT left, INT right)
{
    assert(abs(left) <= BODY_PWM_PERCENT && abs(right) <= BODY_PWM_PERCENT); output_left=left; output_right=right;
}
ER tk_dly_tsk(RELTIM ms)
{
    (void)ms;
    if (++delay_count == 1)
    {
        if (injection >= 6 && injection <= 8)
        { assert(!output_left && !output_right); longjmp(done, 1); }
        assert(output_left > 0 && output_right < 0); /* right turn */
        assert(output_left >= 20 && output_right <= -20); /* no weak 4 percent start */
        if (injection == 2) robot_body_scan_stop_locked(&state, BODY_LOCAL_STOP);
        if (injection == 3) now += BODY_LIMIT_MS;
        if (injection == 4) feedback_valid=false;
        if (injection == 5) state.encoder_valid=0;
        if (injection == 9)
        {
            assert(output_left == BODY_PWM_PERCENT && output_right == -BODY_PWM_PERCENT);
            robot_body_scan_stop_locked(&state, BODY_LOCAL_STOP);
        }
    }
    else { assert(!output_left && !output_right); longjmp(done, 1); }
    return E_OK;
}
static void actuator(void)
{
    for (volatile unsigned i = 2; i <= 9U; ++i)
    {
        baseline(1000); assert(robot_body_scan_start_locked(&state, &imu, now)); injection=i;
        if (i == 9) state.left_kp_gain=state.right_kp_gain=14000; /* force saturation */
        if (!setjmp(done)) robocar_motion_task(0, NULL);
    }
}
int main(void)
{
    cycle(1);
#if ROBOT_BODY_SCAN == 1
    cycle(3); /* complete five-ray cycle and return with 3:1 wheel response */
#endif
    faults(); coupled_turn(); acquisition(); actuator();
    puts("Body scan: complete bounded cycle, wrap, faults, typed echoes, STOP and real actuator gates passed");
    return 0;
}
