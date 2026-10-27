#include "task_perception.h"
#include "robot_scan.h"
#include "robot_readiness.h"
#include "robot_shared.h"
#include "servo.h"
#include "ultrasonic.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
static uint64_t clock_us;
static unsigned scenario, polls, delays;
static int angle;
static jmp_buf finished;
uint64_t buddy4_time_us(void)
{
    return clock_us;
}
void servo_init(void)
{
}
void servo_set_angle(INT value)
{
    angle = value - ROBOT_SERVO_OFFSET_DEG;
}
void ultrasonic_init(void)
{
}
uint32_t ultrasonic_authorization_generation(void)
{
    return 1;
}
void ultrasonic_cancel(void)
{
}
bool robot_ultrasonic_begin(uint32_t now)
{
    (void)now;
    return true;
}
bool ultrasonic_poll(uint32_t now, INT *cm)
{
    (void)now;
    ++polls;
    *cm = scenario == 2 || (scenario == 1 && angle == 30) ? -1
          : angle >= 80 && angle <= 100                   ? 80
                                                          : 200;
    if (scenario == 4)
    {
        *cm = 80; /* wall/fixed sensor: edges cannot be resolved */
    }
    if (scenario == 3 && polls == 5)
    {
        robot_state_lock();
        RobotState *s = robot_state_get();
        ++s->control_epoch;
        s->diagnostic_scan = 0; /* local stop while an acquisition is completing */
        robot_state_unlock();
    }
    if (scenario == 5 && polls == 5)
    {
        robot_state_lock();
        RobotState *s = robot_state_get();
        ++s->control_epoch;
        ++s->scan_request_sequence; /* newer stopped request supersedes old acquisition */
        s->scan_status = SCAN_QUEUED;
        robot_state_unlock();
    }
    return true;
}
bool robot_shared_update_fault(uint8_t owned, bool active)
{
    (void)owned;
    (void)active;
    return true;
}
ER tk_dly_tsk(RELTIM ms)
{
    clock_us += (uint64_t)ms * 1000U;
    assert(++delays < 20000U);
    RobotState *s = robot_state_get();
    if ((!s->diagnostic_scan && s->profile_ready) || s->scan_status == SCAN_ABORTED)
    {
        longjmp(finished, 1);
    }
    return E_OK;
}
static void readiness(void)
{
    RobotState s = {0};
    buddy4_snapshot_t imu = {0};
    unsigned all = robot_start_blockers(&s, &imu, 1000);
    assert(all & BLOCK_SONAR_GATE);
    assert(all & BLOCK_IMU);
    s.application_ready = s.wifi_connected = s.mqtt_connected = s.encoder_valid =
        s.encoder_calibrated = s.ultrasonic_enabled = s.range_valid = s.motor_stopped = 1;
    s.front_distance_cm = 80;
    s.range_timestamp_ms = s.line_timestamp_ms = s.motion_timestamp_ms = s.navigation_timestamp_ms =
        1000;
    imu.flags = IMU_VALID | IMU_CALIBRATED;
    imu.timestamp_us = 1000000;
    assert(robot_start_blockers(&s, &imu, 1000) == BLOCK_ASSESSMENT);
    s.diagnostic_scan = 1;
    assert(robot_start_blockers(&s, &imu, 1000) == (BLOCK_ASSESSMENT | BLOCK_SCAN));
    s.diagnostic_scan = 0;
    s.front_distance_cm = 25;
    assert(robot_start_blockers(&s, &imu, 1000) & BLOCK_CLEARANCE);
}
int main(void)
{
    assert(robot_state_init());
    readiness();
    RobotState *s = robot_state_get();
    assert(!robot_scan_request_locked(s) && s->scan_status == SCAN_DISABLED);
    for (scenario = 0; scenario < 6; ++scenario)
    {
        *s = (RobotState){0};
        s->application_ready = s->ultrasonic_enabled = s->motor_stopped = 1;
        s->is_running = 1;
        assert(!robot_scan_request_locked(s));
        s->is_running = 0;
        s->manual_override = 1;
        assert(!robot_scan_request_locked(s));
        s->manual_override = 0;
        assert(robot_scan_request_locked(s));
        assert(!robot_scan_request_locked(s)); /* never restart a scan in progress */
        clock_us = 1000000;
        polls = delays = 0;
        if (!setjmp(finished))
        {
            perception_task(0, NULL);
        }
        assert(!s->is_running && !s->manual_override && !s->diagnostic_scan);
        assert(angle == 90);
        assert(!s->width_valid); /* no physical calibration claimed */
        if (scenario < 2 || scenario == 5)
        {
            assert(s->profile_ready && s->closest_distance_cm == 80);
            assert(s->scan_valid_rays == (scenario == 1 ? 12U : 13U));
            assert(s->scan_status == (scenario == 1 ? SCAN_PARTIAL : SCAN_COMPLETE));
            assert(s->profile_valid == (scenario != 1));
            assert(s->apparent_width_available && s->apparent_width_cm > 0);
        }
        else if (scenario == 2)
        {
            assert(s->profile_ready && !s->profile_valid && s->scan_status == SCAN_NO_RETURNS);
        }
        else if (scenario == 3)
        {
            assert(!s->profile_ready && s->scan_status == SCAN_ABORTED);
        }
        else
        {
            assert(s->profile_ready && s->scan_valid_rays == 13 && !s->apparent_width_available &&
                   !s->profile_valid && s->scan_status == SCAN_PARTIAL);
        }
    }
    puts("Diagnostic scan: real acquisition task, complete/partial/no-echo/canceled scans, center "
         "return, stopped-only ownership and readiness masks passed (sensor I/O simulated).");
}
