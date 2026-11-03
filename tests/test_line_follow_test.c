/* Real local-start/readiness, navigation, button polling, motion/PID and wire
 * encoder; synthetic clock, encoder feedback, GPIO and actuator sink only.
 * Does not connect to or operate a robot. */
#include "line_follow_test.h"
#include "robot_navigation.h"
#include "robot_readiness.h"
#include "robot_shared.h"
#include "robot_protocol.h"
#include "navigation_logic.h"
#include "motion_feedback.h"
#include "task_motion.h"
#include "offline_test.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static uint64_t clock_us;
static unsigned mode, step, scenario, clock_calls;
static int left_output, right_output;
static bool imu_ok = true, feedback_ok = true;
static NavigationCore core;
static jmp_buf finished;
void ultrasonic_set_enabled(bool enabled) { (void)enabled; }
bool ultrasonic_begin(uint32_t now) { (void)now; assert(false); return false; }
uint32_t barcode_dropped_edges(void) { assert(false); return 0; }
BOOL barcode_poll(char *value) { (void)value; assert(false); return FALSE; }
void line_sensor_read(UB *left, UB *right) { (void)left; (void)right; assert(false); }
uint64_t buddy4_time_us(void)
{
    if (mode == 4 && ++clock_calls == 4) clock_us += UINT64_C(5000000);
    return clock_us;
}
bool robot_shared_read_imu(uint64_t now, buddy4_snapshot_t *out, uint8_t *faults)
{
    memset(out, 0, sizeof(*out));
    out->timestamp_us = now;
    out->flags = imu_ok ? IMU_VALID | IMU_CALIBRATED : 0;
    *faults = 0;
    return imu_ok;
}
UW sonar_test_in(uintptr_t address)
{
    assert(address == UINT32_C(0xd0000004));
    UW pins = UINT32_MAX;
    /* GP20 held across startup, then released, pressed again, and GP21 stop. */
    if (step < 6 || (step >= 12 && step < 20) || step >= 35)
        pins &= ~(UINT32_C(1) << ROBOT_LOCAL_START_PIN);
    if (step >= 24 && step < 31)
        pins &= ~(UINT32_C(1) << ROBOT_LOCAL_STOP_PIN);
    return pins;
}
void sonar_test_out(uintptr_t address, UW value) { (void)address; (void)value; }
static void refresh(void)
{
    RobotState *s = robot_state_get();
    s->line_timestamp_ms = s->motion_timestamp_ms = s->navigation_timestamp_ms = (uint32_t)(clock_us / 1000U);
}
static void baseline(uint32_t now)
{
    assert(robot_state_init());
    clock_us = (uint64_t)now * 1000U;
    RobotState *s = robot_state_get();
    s->application_ready = s->encoder_valid = s->encoder_calibrated = s->motor_stopped = 1;
    s->line_state = LINE_ON_TRACK;
    s->range_valid = s->ultrasonic_enabled = s->wifi_connected = s->mqtt_connected = 0;
    s->servo_pwm_status = 4; /* Test has no sonar/servo dependency. */
    s->left_kp_gain = s->right_kp_gain = 14000;
    s->left_ki_gain = s->right_ki_gain = 2000;
    refresh();
    imu_ok = feedback_ok = true;
    navigation_core_init(&core);
    step = 0;
}
static void navigate(void)
{
    RobotState s = *robot_state_get();
    navigation_core_step(&core, &s, ACT_UTURN_RIGHT, (uint32_t)(clock_us / 1000U));
    robot_state_lock();
    assert(robot_navigation_commit_locked(&s, &core.request, (uint32_t)(clock_us / 1000U)));
    robot_state_unlock();
}
void motion_feedback_init(MotionFeedback *f, uint64_t now)
{
    memset(f, 0, sizeof(*f)); f->sample_us = now; f->valid = 1;
}
void motion_feedback_update(MotionFeedback *f, uint64_t now)
{
    f->valid = feedback_ok;
    f->sample_us = now;
}
void motor_set_speed(INT left, INT right)
{
    assert(left >= 0 && left <= 25 && right >= 0 && right <= 25);
    left_output = left; right_output = right;
}
ER tk_dly_tsk(RELTIM delay)
{
    RobotState *s = robot_state_get();
    ++step;
    if (mode == 1) /* Real debounced button loop. */
    {
        if (step <= 15) assert(!s->is_running); /* held at boot cannot start */
        if (step == 20) assert(s->is_running && s->nav_state == NAV_LINE_TEST_RUN);
        if (step == 31) assert(!s->is_running && s->nav_state == NAV_LINE_TEST_DONE);
        if (step == 45)
        {
            assert(!s->is_running && s->nav_state == NAV_LINE_TEST_DONE);
            longjmp(finished, 1); /* another GP20 cannot restart */
        }
    }
    else if (mode == 2)
    {
        if (step == 1)
        {
            assert(left_output > 0 && right_output > 0);
            assert(s->left_target_dcms == 40 && s->right_target_dcms == 40);
            if (scenario == 0) clock_us += UINT64_C(5000000);
            if (scenario == 1) s->line_state = LINE_LOST;
            if (scenario == 2) robot_local_mission_stop();
            if (scenario == 3) feedback_ok = false;
            if (scenario == 4) clock_us += UINT64_C(101000);
        }
        else
        {
            assert(!left_output && !right_output);
            assert(!s->is_running && s->nav_state == NAV_LINE_TEST_DONE);
            assert(!s->left_target_dcms && !s->right_target_dcms);
            longjmp(finished, 1);
        }
    }
    else if (mode == 3)
    {
        assert(!s->is_running && s->nav_state == NAV_LINE_TEST_DONE);
        longjmp(finished, 1);
    }
    else if (mode == 4 || mode == 5)
    {
        assert(!s->is_running && s->nav_state == NAV_LINE_TEST_DONE);
        assert(s->offline_stop_reason == OFFLINE_STOP_TIME);
        if (mode == 4) assert(!left_output && !right_output);
        longjmp(finished, 1);
    }
    clock_us += (uint64_t)delay * 1000U;
    if (!(mode == 2 && scenario == 4)) refresh();
    if (mode == 2 && scenario != 4) navigate();
    return E_OK;
}
static void policy(void)
{
    baseline(1000);
    RobotState *s = robot_state_get();
    assert(s->nav_state == NAV_LINE_TEST_READY && s->safety_stop);
    robot_local_mission_stop(); /* idle GP21 does not consume the test */
    assert(s->offline_phase == OFFLINE_WAIT);
    s->line_state = LINE_LOST;
    robot_local_mission_start(); assert(!s->is_running);
    s->line_state = LINE_ON_TRACK;
    imu_ok = false; robot_local_mission_start(); assert(!s->is_running);
    imu_ok = true;
    s->encoder_valid = 0; robot_local_mission_start(); assert(!s->is_running);
    s->encoder_valid = 1;
    robot_local_mission_start();
    assert(s->is_running && s->nav_state == NAV_LINE_TEST_RUN);
    const unsigned lines[] = {LINE_ON_TRACK, LINE_LEFT, LINE_RIGHT, LINE_JUNCTION};
    for (unsigned i = 0; i < 4; ++i)
    {
        s->line_state = lines[i];
        navigate();
        assert(core.request.mode == MOTION_SPEED);
        assert(core.request.left_dcms > 0 && core.request.left_dcms <= 50);
        assert(core.request.right_dcms > 0 && core.request.right_dcms <= 50);
        if (lines[i] == LINE_LEFT) assert(core.request.left_dcms < core.request.right_dcms);
        if (lines[i] == LINE_RIGHT) assert(core.request.left_dcms > core.request.right_dcms);
    }
    clock_us = UINT64_C(5999000); refresh();
    assert(robot_line_test_permitted(s, 5999));
    assert(!robot_line_test_permitted(s, 6000));
    s->line_state = LINE_LOST;
    navigate(); assert(!s->is_running && core.request.mode == MOTION_STOP);
    robot_local_mission_start(); assert(!s->is_running);
    baseline(UINT32_MAX - 2000U);
    robot_local_mission_start(); s = robot_state_get();
    clock_us = (uint64_t)(uint32_t)(UINT32_MAX - 2000U + 4999U) * 1000U;
    refresh(); assert(robot_line_test_permitted(s, (uint32_t)(clock_us / 1000U)));
    ++clock_us; /* explicit modular boundary below */
    assert(robot_line_test_expired((uint32_t)(UINT32_MAX - 2000U + 5000U)));
}
static void packets(void)
{
    baseline(1000);
    buddy4_snapshot_t imu = {0};
    uint8_t packet[ROBOT_FULL_BYTES];
    RobotState *s = robot_state_get();
    for (unsigned state = 12; state <= 14; ++state)
    {
        s->nav_state = state;
        s->is_running = state == 13;
        assert(robot_full_encode(s, &imu, 8, 0x12345678, (uint16_t)state, 1000, 200, packet));
        printf("LINE_PACKET ");
        for (unsigned i = 0; i < sizeof(packet); ++i) printf("%02x", packet[i]);
        puts("");
    }
    s->nav_state = 15;
    assert(!robot_full_encode(s, &imu, 8, 0x12345678, 1, 1000, 200, packet));
}
int main(int argc, char **argv)
{
    if (argc > 1 && !strcmp(argv[1], "--telemetry")) { packets(); return 0; }
    policy();
    mode = 1; baseline(1000);
    if (!setjmp(finished)) safety_task(0, NULL);
    for (scenario = 0; scenario < 5; ++scenario)
    {
        mode = 2; baseline(1000); robot_local_mission_start(); navigate();
        if (!setjmp(finished)) robocar_motion_task(0, NULL);
    }
    mode = 3; baseline(1000); robot_local_mission_start(); imu_ok = false;
    if (!setjmp(finished)) safety_task(0, NULL);
    mode = 4; baseline(1000); robot_local_mission_start(); navigate();
    clock_calls = 0;
    if (!setjmp(finished)) robocar_motion_task(0, NULL);
    mode = 5; baseline(1000); robot_local_mission_start();
    clock_us += UINT64_C(5000000); refresh();
    if (!setjmp(finished)) safety_task(0, NULL);
    puts("Line test: local-only start, held-boot release, GP21 stop, one run/boot, five-second wrap-safe deadline, line loss, stale acquisition, IMU/encoder gates, real navigation->PID output cap and no sonar/network dependency passed (synthetic hardware).");
}
