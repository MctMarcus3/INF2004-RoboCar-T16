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
#ifndef TEST_STOPPED_SETTLE_MS
#define TEST_STOPPED_SETTLE_MS 0
#endif
const uint16_t servo_stopped_settle_ms = TEST_STOPPED_SETTLE_MS;
static uint64_t clock_us;
static uint32_t servo_written_ms;
static unsigned scenario, polls, delays;
static unsigned readback_calls, last_readback_pulse;
static unsigned trace[24], trace_count, completed_at;
static unsigned angle_polls[5], angle_raw[5], angle_filtered[5];
static unsigned angle_median[5], angle_valid[5], angle_attempts[5];
static unsigned fine_polls[5], fine_median[5], fine_counts[5], fine_tries[5];
static bool mission;
static NavigationCore mission_core;
static int angle;
static jmp_buf finished;
static unsigned coarse_cm(unsigned i)
{
    if (scenario >= 26U) return i == 2U ? 40U : 150U;
    if (scenario == 25U) return 23U; /* Equal coarse medians select forward. */
    if (scenario >= 17U && scenario <= 19U)
        return i == (scenario == 17U ? 1U : scenario == 18U ? 3U : 4U) ? 22U : 100U+i;
    return 22U+i*11U;
}
static unsigned expected_fine(unsigned i)
{
    if (scenario >= 29U && (i == 0U || i == 4U)) return 0;
    if (scenario == 20U || (scenario == 27U && i == 0U)) return 0;
    if (scenario >= 26U) return i == 0U || i == 4U ? 150U : 40U;
    return 29U+i;
}
void robot_diagnostics_sonar_raw(uint32_t now, unsigned a, unsigned phase, int cm, unsigned attempt)
{
    (void)now; (void)cm;
    if (scenario >= 14U && phase == 1U)
    {
        assert(a >= 30U && a <= 150U && a % 30U == 0U);
        unsigned i = a / 30U - 1U;
        assert(!angle_filtered[i]);
        assert(attempt == ++angle_raw[i] && attempt == angle_polls[i]);
    }
}
void robot_diagnostics_sonar_ray(uint32_t now, unsigned a, unsigned phase, unsigned cm,
                                unsigned count, unsigned attempts)
{
    (void)now;
    if (scenario >= 14U && phase == 1U)
    {
        unsigned i = a / 30U - 1U;
        assert(i < 5U && !angle_filtered[i]++);
        assert(attempts == angle_polls[i] && attempts == angle_raw[i]);
        angle_median[i] = cm;
        angle_valid[i] = count;
        angle_attempts[i] = attempts;
    }
    if (scenario >= 14U && phase == 2U)
    {
        unsigned start = robot_state_get()->fine_start_offset + 29U;
        unsigned i = (a-start)/5U;
        assert(i < 5U && a == start+5U*i);
        fine_median[i] = cm;
        fine_counts[i] = count;
        fine_tries[i] = attempts;
    }
    if ((scenario == 13 && a == 30U) || (scenario == 23 && phase == 1U && a == 150U) ||
        (scenario == 24 && phase == 2U))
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
        if (scenario >= 14U && angle >= 30 && angle <= 150 &&
            robot_state_get()->scan_status == SCAN_ACQUIRING &&
            robot_state_get()->scan_progress <= 5U && robot_state_get()->scan_progress &&
            robot_state_get()->scan_phase == 1U)
            assert(angle_filtered[(unsigned)angle / 30U - 1U] == 1U);
        assert(trace_count < 24U);
        trace[trace_count++] = (unsigned)(value - ROBOT_SERVO_OFFSET_DEG);
        assert(robot_state_get()->motor_stopped && !robot_state_get()->motion_busy);
    }
    angle = value - ROBOT_SERVO_OFFSET_DEG;
    servo_written_ms = (uint32_t)(clock_us/1000U);
}
unsigned servo_read_pwm_status(INT value, unsigned *pulse)
{
    if (!readback_calls) assert(value == 90 + ROBOT_SERVO_OFFSET_DEG);
    ++readback_calls;
    *pulse = 1000U + (unsigned)value * 1000U / 180U;
    last_readback_pulse = *pulse;
    return scenario == 6 || ((scenario == 7 || scenario == 12) && value == 60 + ROBOT_SERVO_OFFSET_DEG) ||
        (scenario == 28U && robot_state_get()->profile_ready && value == 90 + ROBOT_SERVO_OFFSET_DEG) ? 3U : 1U;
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
    RobotState *s = robot_state_get();
    if (s->diagnostic_scan && s->scan_phase)
        assert(clock_us/1000U-servo_written_ms >= servo_stopped_settle_ms);
    return true;
}
bool ultrasonic_begin(uint32_t now) { return robot_ultrasonic_begin(now); }
bool ultrasonic_poll(uint32_t now, INT *cm)
{
    (void)now;
    if (scenario == 35U)
        assert(clock_us >= 1000000U + 1000U * (servo_stopped_settle_ms > 500U ? servo_stopped_settle_ms : 500U));
    ++polls;
    *cm = scenario == 2 || scenario == 10 || (scenario == 1 && angle == 30) ||
          (scenario == 9 && angle == 60) ? -1
          : angle >= 80 && angle <= 100                   ? 80
                                                          : 200;
    if (scenario == 4)
    {
        *cm = 80; /* wall/fixed sensor: edges cannot be resolved */
    }
    if (scenario >= 14U && robot_state_get()->scan_phase == 1U)
    {
        assert(angle >= 30 && angle <= 150 && angle % 30 == 0);
        unsigned i = (unsigned)angle / 30U - 1U;
        unsigned attempt = angle_polls[i]++;
        int expected = (int)coarse_cm(i);
        /* Deliberately distinct readings: a large outlier must not become an
         * average, first/last return, or contaminate the next angle's median. */
        const unsigned order[6][3] = {
            {0, 1, 2}, {0, 2, 1}, {1, 0, 2},
            {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
        const int values[3] = {expected - 1, expected, 350};
        if (scenario >= 29U && i != 2U)
        {
            assert(attempt < 5U);
            *cm = scenario == 30U && i == 1U ? -1 : ULTRASONIC_NO_RETURN;
        }
        else if (scenario == 15U)
        {
            /* Three valid returns, with two intervening invalid echoes. */
            const int retry[5] = {-1, 350, -1, expected, expected - 1};
            assert(attempt < 5U);
            *cm = retry[attempt];
        }
        else if (scenario == 16U && i == 2U)
        {
            /* Two valid returns are insufficient, even if both look sensible. */
            const int missing[5] = {expected, -1, expected - 1, -1, -1};
            assert(attempt < 5U);
            *cm = missing[attempt];
        }
        else
        {
            assert(attempt < 3U);
            *cm = values[order[(i + (scenario == 16U ? 1U : 0U)) % 6U][attempt]];
        }
    }
    if (scenario >= 14U && robot_state_get()->scan_phase == 2U &&
        robot_state_get()->scan_status == SCAN_ACQUIRING)
    {
        unsigned start = robot_state_get()->fine_start_offset + 29U;
        assert((unsigned)angle >= start && (unsigned)angle <= start+20U);
        unsigned i = ((unsigned)angle-start)/5U;
        unsigned attempt = fine_polls[i]++;
        int expected = (int)expected_fine(i);
        if (!expected)
        {
            assert(attempt < 5U);
            *cm = scenario >= 29U ? ULTRASONIC_NO_RETURN : -1;
        }
        else if (scenario == 22U)
        {
            const int values[5] = {-1, expected, -1, 350, expected-1};
            assert(attempt < 5U);
            *cm = values[attempt];
        }
        else
        {
            const int values[3] = {350, expected-1, expected};
            assert(attempt < 3U);
            *cm = values[attempt];
        }
        if (scenario == 21U && i == 0 && attempt == 1)
        {
            RobotState *s = robot_state_get();
            s->is_running = 0;
            s->safety_stop = 1;
            s->auto_scan_enabled = 0;
            ++s->control_epoch;
        }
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
    assert(s->servo_pwm_status == (scenario == 6 || ((scenario == 7 || scenario == 12) && angle == 60) ||
        (scenario == 28U && s->profile_ready && angle == 90) ? 3U : 1U));
    assert(s->servo_pulse_us == last_readback_pulse);
    if (s->scan_angle_deg != (unsigned)angle)
        fprintf(stderr, "ANGLE_MISMATCH scenario=%u delays=%u requested=%u actual_stub=%d pulse=%u last_readback=%u\n",
                scenario, delays, s->scan_angle_deg, angle, s->servo_pulse_us, last_readback_pulse);
    assert(s->scan_angle_deg == (unsigned)angle);
    assert(s->servo_pulse_us == 1000U +
        (unsigned)(angle + ROBOT_SERVO_OFFSET_DEG) * 1000U / 180U);
    if (scenario >= 31U)
    {
        assert(!s->is_running && !s->manual_override && s->motor_stopped &&
               !s->range_valid && !s->profile_ready && !s->profile_valid && !s->apparent_width_available);
        if (!s->servo_hold_active)
        {
            assert(angle == 90 && (scenario == 35U ? polls >= 3U : !polls));
            longjmp(finished, 1);
        }
        assert(angle == (int)s->servo_hold_angle && (scenario == 35U || !polls));
        if (scenario == 35U && polls >= 3U) s->servo_hold_deadline_ms = (uint32_t)(clock_us/1000U);
        if (delays == 3U)
        {
            if (scenario == 31U) s->servo_hold_deadline_ms = (uint32_t)(clock_us/1000U); /* explicit release */
            if (scenario == 32U) { ++s->control_epoch; s->diagnostic_scan = 0; } /* local STOP */
            if (scenario == 33U) clock_us += 45000000U; /* connection lost: lease expires */
            if (scenario == 34U) s->ultrasonic_enabled = 0;
        }
        return E_OK;
    }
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
    for (unsigned blocked = 0; blocked < 9U; ++blocked)
    {
        RobotState trial = {0};
        trial.application_ready = trial.ultrasonic_enabled = trial.motor_stopped = 1;
        if (blocked == 0U) trial.is_running = 1;
        if (blocked == 1U) trial.manual_override = 1;
        if (blocked == 2U) trial.motor_stopped = 0;
        if (blocked == 3U) trial.motion_busy = 1;
        if (blocked == 4U) trial.imu_calibrating = 1;
        if (blocked == 5U) trial.auto_scan_enabled = 1;
        if (blocked == 6U) trial.diagnostic_scan = 1;
        if (blocked == 7U) trial.application_ready = 0;
        if (blocked == 8U) trial.ultrasonic_enabled = 0;
        assert(!robot_servo_hold_request_locked(&trial, 30U, 1000U));
        assert(!trial.servo_hold_active);
    }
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
            /* The superseding request in scenario 5 alternates to the left
             * transition (100..110); the first requests refine 70..80. */
            assert(s->fine_start_offset == (scenario == 5U ? 95U : 65U) - 29U);
            assert(s->closest_angle_deg == 90U);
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
    for (scenario = 8; scenario <= 30; ++scenario)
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
        for (unsigned i = 0; i < 5; ++i)
        {
            angle_polls[i] = angle_raw[i] = angle_filtered[i] =
                angle_median[i] = angle_valid[i] = angle_attempts[i] = 0;
            fine_polls[i] = fine_median[i] = fine_counts[i] = fine_tries[i] = 0;
        }
        angle = -1;
        clock_us = 1000000;
        polls = delays = readback_calls = 0;
        if (!setjmp(finished)) perception_task(0, NULL);
        assert(angle == 90 && !s->is_running && s->motor_stopped && !s->auto_scan_enabled);
        if (scenario == 11 || scenario == 13 || scenario == 21 || scenario == 23 || scenario == 24)
        {
            assert(s->scan_status == SCAN_ABORTED && !s->profile_ready);
            if (scenario == 13)
                assert(trace_count == 3 && trace[0] == 90 && trace[1] == 30 && trace[2] == 90);
            if (scenario == 21) assert(trace_count == 8 && fine_polls[0] == 2 && !fine_polls[1]);
            if (scenario == 23) assert(trace_count == 7 && !s->fine_start_offset && !fine_polls[0]);
            if (scenario == 24) assert(trace_count == 8 && fine_polls[0] == 3 && !fine_polls[1]);
            continue;
        }
        bool fine = scenario != 10U && scenario != 12U;
        unsigned start = scenario >= 14U ? 30U : 80U;
        if (scenario == 17U) start = 50;
        if (scenario == 18U) start = 110;
        if (scenario == 19U) start = 130;
        if (scenario == 25U) start = 80;
        if (scenario >= 26U) start = 80;
        const unsigned expected[] = {90, 30, 60, 90, 120, 150,
                                    fine ? start : 90, start+5, start+10, start+15, start+20, 90};
        assert(trace_count == (fine ? 12U : 7U));
        for (unsigned i = 0; i < trace_count; ++i) assert(trace[i] == expected[i]);
        assert(s->scan_progress == (fine ? 10U : 5U) && s->profile_ready && s->profile_sequence == 1);
        assert(s->scan_targeted && s->fine_start_offset == (fine ? start-29U : 0U));
        assert(!s->profile_valid && !s->width_valid);
        assert(!s->left_clearance_cm && !s->right_clearance_cm);
        if (scenario >= 29U)
        {
            assert(s->apparent_width_available == (scenario == 29U));
            assert(s->scan_status == SCAN_PARTIAL && s->scan_valid_rays == 1U);
            assert(obstacle_is_no_return(s->scan_distances,0));
            assert(obstacle_is_no_return(s->scan_distances,3) == (scenario == 29U));
            for (unsigned i = 0; i < 5U; ++i)
            {
                assert(angle_polls[i] == (i == 2U ? 3U : 5U));
                assert(fine_polls[i] == (i == 0U || i == 4U ? 5U : 3U));
            }
            buddy4_snapshot_t imu = {0};
            uint8_t packet[ROBOT_FULL_BYTES];
            assert(robot_full_encode(s,&imu,0,0x12345678,(uint16_t)scenario,
                                     (uint32_t)(clock_us/1000U),200,packet));
            printf("OPEN_SPACE_PACKET ");
            for (unsigned i = 0; i < sizeof(packet); ++i) printf("%02x",packet[i]);
            putchar('\n');
            continue;
        }
        if (scenario == 26U) assert(s->apparent_width_available && s->apparent_width_cm >= 10U && s->apparent_width_cm <= 11U);
        if (scenario == 27U) assert(!s->apparent_width_available);
        if (scenario == 28U) assert(!s->apparent_width_available && s->scan_pwm_fault && s->servo_pwm_status == 3U);
        for (unsigned i = 0; i < 13; ++i)
            if (i % 3U) assert(!obstacle_distance_get(s->scan_distances, i));
        assert(s->scan_valid_rays == (scenario == 10 ? 0U :
                                      scenario == 9 || scenario == 16 ? 4U : 5U));
        assert(s->scan_status == (scenario == 10 ? SCAN_NO_RETURNS :
                                  scenario == 9 || scenario == 12 || scenario == 16 || scenario == 20 || scenario == 27 || scenario == 28 ? SCAN_PARTIAL : SCAN_COMPLETE));
        assert(s->scan_pwm_fault == (scenario == 12 || scenario == 28));
        if (scenario >= 14U)
        {
            for (unsigned i = 0; i < 5; ++i)
            {
                bool missing = scenario == 16U && i == 2U;
                unsigned expected = missing ? 0U : coarse_cm(i);
                unsigned attempts = scenario == 15U || missing ? 5U : 3U;
                assert(angle_filtered[i] == 1U && angle_valid[i] == (missing ? 2U : 3U));
                assert(angle_median[i] == expected && angle_attempts[i] == attempts);
                assert(angle_polls[i] == attempts && angle_raw[i] == attempts);
                assert(obstacle_distance_get(s->scan_distances, i * 3U) == expected);
                assert(fine_counts[i] == (!expected_fine(i) ? 0U : 3U));
                assert(fine_polls[i] == (!expected_fine(i) || scenario == 22U ? 5U : 3U));
                assert(fine_tries[i] == fine_polls[i]);
                assert(fine_median[i] == expected_fine(i));
            }
            assert(s->closest_angle_deg == (scenario >= 26U ? 90U : start));
            assert(s->closest_distance_cm == (scenario >= 26U ? 40U : scenario == 20U ? 22U : 29U));
            printf("MEDIAN_COARSE scenario=%u: all five angles keep three readings independent, "
                   "reject outliers, bound invalid-echo retries and publish only a three-valid-reading median\n",
                   scenario);
        }
        printf("MODEL_COARSE scenario=%u duration_ms=%u rays=%u, exact five angles, center return, two-second stopped hold\n",
               scenario, s->scan_duration_ms, s->scan_valid_rays);
        if (scenario <= 10 || (scenario >= 14 && scenario <= 16) || scenario >= 26)
        {
            buddy4_snapshot_t imu = {0};
            uint8_t packet[ROBOT_FULL_BYTES];
            assert(robot_full_encode(s, &imu, 0, 0x12345678, (uint16_t)scenario,
                                     (uint32_t)(clock_us / 1000U), 200, packet));
            printf(scenario >= 26 ? "PROFILE_PACKET " : scenario >= 14 ? "MEDIAN_PACKET " : "COARSE_PACKET ");
            for (unsigned i = 0; i < sizeof(packet); ++i) printf("%02x", packet[i]);
            puts("");
        }
    }
    mission = false;
    for (scenario = 31; scenario <= 35; ++scenario)
    {
        *s = (RobotState){0};
        s->application_ready = s->ultrasonic_enabled = s->motor_stopped = 1;
        assert(!robot_servo_hold_request_locked(s, 0, 1000));
        assert(!robot_servo_hold_request_locked(s, 180, 1000));
        assert(robot_servo_hold_request_locked(s, 30, 1000));
        assert(!robot_scan_request_locked(s));
        assert(!robot_scan_owned(s, s->scan_request_sequence));
        assert(robot_servo_hold_request_locked(s, 150, 1000));
        assert(robot_servo_hold_owned(s, 1001));
        clock_us = 1000000;
        polls = delays = readback_calls = 0;
        if (!setjmp(finished)) perception_task(0, NULL);
        assert(!s->servo_hold_active && !s->diagnostic_scan && angle == 90);
    }
    puts("USB servo hold: stopped-only gating, renew, release, local STOP, sensor revoke, lease expiry and settled raw echoes without forward validity passed.");
    puts("Diagnostic scan: real acquisition task, complete/partial/no-echo/canceled scans, center "
         "return, coherent angle/readback, persistent/transient PWM fault rejection, stopped-only ownership "
         "and readiness masks passed; per-angle three-reading medians, all six input orders, "
         "outliers, missing-echo retries and insufficient-sample rejection passed (sensor I/O simulated).");
}
