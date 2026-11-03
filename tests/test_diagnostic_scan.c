#include "task_perception.h"
#include "robot_scan.h"
#include "robot_readiness.h"
#include "robot_shared.h"
#include "servo.h"
#include "ultrasonic.h"
#include "obstacle_profile.h"
#include "robot_diagnostics.h"
#include "robot_protocol.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
static uint64_t clock_us;
static unsigned scenario, polls, delays;
static unsigned readback_calls, last_readback_pulse;
static unsigned trace[10], trace_count, completed_at;
static bool mission;
static NavigationCore mission_core;
static int angle;
static jmp_buf finished;
void robot_diagnostics_sonar_raw(uint32_t now, unsigned a, unsigned phase, int cm, unsigned attempt)
{
    (void)now; (void)a; (void)phase; (void)cm; (void)attempt;
}
void robot_diagnostics_sonar_ray(uint32_t now, unsigned a, unsigned phase, unsigned cm,
                                unsigned count, unsigned attempts)
{
    (void)now; (void)phase; (void)cm; (void)count; (void)attempts;
    if (scenario == 13 && a == 30U)
    {
        /* Local stop after the filtered sample but before the next servo write. */
        RobotState *s = robot_state_get();
        s->is_running = 0;
        s->safety_stop = 1;
        s->auto_scan_enabled = 0;
        ++s->control_epoch;
    }
}
uint64_t buddy4_time_us(void)
{
    return clock_us;
}
void servo_init(void)
{
}
void servo_set_angle(INT value)
{
    if (mission && value - ROBOT_SERVO_OFFSET_DEG != angle)
    {
        assert(trace_count < 10U);
        trace[trace_count++] = (unsigned)(value - ROBOT_SERVO_OFFSET_DEG);
        assert(robot_state_get()->motor_stopped && !robot_state_get()->motion_busy);
    }
    angle = value - ROBOT_SERVO_OFFSET_DEG;
}
unsigned servo_read_pwm_status(INT value, unsigned *pulse)
{
    if (!readback_calls) assert(value == 90 + ROBOT_SERVO_OFFSET_DEG);
    ++readback_calls;
    *pulse = 1000U + (unsigned)value * 1000U / 180U;
    last_readback_pulse = *pulse;
    return scenario == 6 || ((scenario == 7 || scenario == 12) && value == 60 + ROBOT_SERVO_OFFSET_DEG) ? 3U : 1U;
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
    *cm = scenario == 2 || scenario == 10 || (scenario == 1 && angle == 30) ||
          (scenario == 9 && angle == 60) ? -1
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
    if (scenario == 11 && polls == 5)
    {
        RobotState *s = robot_state_get();
        s->is_running = 0;
        s->safety_stop = 1;
        s->auto_scan_enabled = 0;
        ++s->control_epoch;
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
    assert(s->servo_pwm_status == (scenario == 6 || ((scenario == 7 || scenario == 12) && angle == 60) ? 3U : 1U));
    assert(s->servo_pulse_us == last_readback_pulse);
    if (s->scan_angle_deg != (unsigned)angle)
        fprintf(stderr, "ANGLE_MISMATCH scenario=%u delays=%u requested=%u actual_stub=%d pulse=%u last_readback=%u\n",
                scenario, delays, s->scan_angle_deg, angle, s->servo_pulse_us, last_readback_pulse);
    assert(s->scan_angle_deg == (unsigned)angle);
    assert(s->servo_pulse_us == 1000U +
        (unsigned)(angle + ROBOT_SERVO_OFFSET_DEG) * 1000U / 180U);
    if (mission && s->profile_ready)
    {
        if (!completed_at)
        {
            completed_at = (unsigned)(clock_us / 1000U);
            navigation_core_step(&mission_core, s, ACT_LINE_FOLLOW, completed_at);
            assert(!s->is_running && s->safety_stop && mission_core.request.mode == MOTION_STOP);
        }
        assert(s->motor_stopped && !s->is_running && !s->manual_override);
        if (clock_us / 1000U - completed_at < 2000U) return E_OK;
    }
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
    for (scenario = 0; scenario < 8; ++scenario)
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
        polls = delays = readback_calls = 0;
        if (!setjmp(finished))
        {
            perception_task(0, NULL);
        }
        assert(!s->is_running && !s->manual_override && !s->diagnostic_scan);
        assert(angle == 90);
        assert(!s->width_valid); /* no physical calibration claimed */
        assert(s->scan_pwm_fault == (scenario >= 6U));
        if (s->profile_ready)
        {
            assert(s->scan_progress == 18 && s->scan_duration_ms > 0);
            assert(s->scan_duration_ms == s->profile_timestamp_ms - s->scan_started_ms);
            assert(!s->scan_elapsed_ms);
        }
        printf("MODEL_SCAN scenario=%u duration_ms=%u progress=%u elapsed_ms=%u "
               "pwm_status=%u scan_pwm_fault=%u profile_valid=%u width_available=%u\n",
               scenario, s->scan_duration_ms, s->scan_progress, s->scan_elapsed_ms,
               s->servo_pwm_status, s->scan_pwm_fault, s->profile_valid, s->apparent_width_available);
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
        else if (scenario == 6)
        {
            /* All 13 raw rays may be valid while a known PWM fault makes their
             * commanded-angle geometry unsafe for width or navigation. */
            assert(s->profile_ready && s->scan_valid_rays == 13 && s->closest_distance_cm == 80);
            assert(s->servo_pwm_status == 3 && !s->profile_valid && !s->apparent_width_available);
            assert(s->scan_status == SCAN_PARTIAL);
        }
        else if (scenario == 7)
        {
            /* A recovered final PWM register observation cannot validate rays
             * acquired earlier while their requested-angle output was faulty. */
            assert(s->profile_ready && s->scan_valid_rays == 13 && s->closest_distance_cm == 80);
            assert(s->servo_pwm_status == 1 && s->scan_pwm_fault);
            assert(!s->profile_valid && !s->apparent_width_available && s->scan_status == SCAN_PARTIAL);
        }
        else
        {
            assert(s->profile_ready && s->scan_valid_rays == 13 && !s->apparent_width_available &&
                   !s->profile_valid && s->scan_status == SCAN_PARTIAL);
        }
    }
    for (scenario = 8; scenario <= 13; ++scenario)
    {
        *s = (RobotState){0};
        s->application_ready = s->ultrasonic_enabled = s->motor_stopped = s->is_running = 1;
        s->nav_state = NAV_SCAN;
        s->scan_request_sequence = 1;
        s->auto_scan_enabled = 1; /* Mission completion must not launch more sweeps. */
        navigation_core_init(&mission_core);
        mission_core.state = NAV_SCAN;
        mission = true;
        trace_count = completed_at = 0;
        angle = -1;
        clock_us = 1000000;
        polls = delays = readback_calls = 0;
        if (!setjmp(finished)) perception_task(0, NULL);
        assert(angle == 90 && !s->is_running && s->motor_stopped && !s->auto_scan_enabled);
        if (scenario == 11 || scenario == 13)
        {
            assert(s->scan_status == SCAN_ABORTED && !s->profile_ready);
            if (scenario == 13)
                assert(trace_count == 3 && trace[0] == 90 && trace[1] == 30 && trace[2] == 90);
            continue;
        }
        const unsigned expected[] = {90, 30, 60, 90, 120, 150, 90};
        assert(trace_count == sizeof(expected) / sizeof(expected[0]));
        for (unsigned i = 0; i < trace_count; ++i) assert(trace[i] == expected[i]);
        assert(s->scan_progress == 5 && s->profile_ready && s->profile_sequence == 1);
        assert(!s->profile_valid && !s->width_valid && !s->apparent_width_available);
        assert(!s->apparent_width_cm && !s->left_clearance_cm && !s->right_clearance_cm);
        for (unsigned i = 0; i < 13; ++i)
            if (i % 3U) assert(!obstacle_distance_get(s->scan_distances, i));
        assert(s->scan_valid_rays == (scenario == 10 ? 0U : scenario == 9 ? 4U : 5U));
        assert(s->scan_status == (scenario == 10 ? SCAN_NO_RETURNS :
                                  scenario == 9 || scenario == 12 ? SCAN_PARTIAL : SCAN_COMPLETE));
        assert(s->scan_pwm_fault == (scenario == 12));
        printf("MODEL_COARSE scenario=%u duration_ms=%u rays=%u, exact five angles, center return, two-second stopped hold\n",
               scenario, s->scan_duration_ms, s->scan_valid_rays);
        if (scenario <= 10)
        {
            buddy4_snapshot_t imu = {0};
            uint8_t packet[ROBOT_FULL_BYTES];
            assert(robot_full_encode(s, &imu, 0, 0x12345678, (uint16_t)scenario,
                                     (uint32_t)(clock_us / 1000U), 200, packet));
            printf("COARSE_PACKET ");
            for (unsigned i = 0; i < sizeof(packet); ++i) printf("%02x", packet[i]);
            puts("");
        }
    }
    puts("Diagnostic scan: real acquisition task, complete/partial/no-echo/canceled scans, center "
         "return, coherent angle/readback, persistent/transient PWM fault rejection, stopped-only ownership "
         "and readiness masks passed (sensor I/O simulated).");
}
