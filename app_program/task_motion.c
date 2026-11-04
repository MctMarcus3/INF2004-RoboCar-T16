#include "task_motion.h"
#include "robot_navigation.h"
#include "robot_state.h"
#include "robot_hardware.h"
#include "buddy4_runtime.h"
#include "motion_feedback.h"
#include "motion_plan.h"
#include "motor.h"
#include "PID.h"
#include "manual_test.h"
#include "robot_time.h"
#include "robot_range_policy.h"
#include "line_follow_test.h"
#include <stdlib.h>
static int pwm_round(int milli)
{
    return milli >= 0 ? (milli + 500) / 1000 : -((-milli + 500) / 1000);
}
void robocar_motion_task(INT code, void *arg)
{
    (void)code;
    (void)arg;
    PIDController left_pid, right_pid;
    pid_reset(&left_pid);
    pid_reset(&right_pid);
    MotionFeedback feedback;
    motion_feedback_init(&feedback, buddy4_time_us());
    MotionPlan plan = {0};
    uint64_t previous = buddy4_time_us(), next_release = previous;
    uint32_t stopped_since = 0;
    struct
    {
        signed int left : 11;
        signed int right : 11;
    } targets = {0};
    for (;;)
    {
        uint64_t now = buddy4_time_us();
        uint32_t ms = (uint32_t)(now / 1000U);
        motion_feedback_update(&feedback, now);
        robot_state_lock();
        RobotState s = *robot_state_get();
        bool manual = robot_manual_permitted_locked(&s, ms);
        robot_state_unlock();
        MotionRequest request;
        robot_motion_read(&request);
#if ROBOT_LINE_FOLLOW_TEST
        bool permitted = robot_line_test_permitted(&s, ms) && feedback.valid && !feedback.stalled &&
                         (request.mode == MOTION_SPEED || request.mode == MOTION_STOP);
#else
        bool permitted = (s.is_running || manual) && !s.safety_stop && !s.imu_calibrating && feedback.valid &&
                         !feedback.stalled && robot_range_motion_permitted(&s, ms, request.mode, manual) &&
                         robot_sample_age_ms(ms, s.navigation_timestamp_ms) <= 100U;
#endif
        int16_t lt = 0, rt = 0;
        motion_plan_update(&plan, &request, s.left_distance_mm, s.right_distance_mm, ms, permitted,
                           ROBOT_TRACK_WIDTH_MM, &lt, &rt);
        uint64_t elapsed = now - previous;
        previous = now;
        if (!elapsed || elapsed > 100000U)
        {
            elapsed = 20000U;
            pid_reset(&left_pid);
            pid_reset(&right_pid);
        }
        if ((lt < 0) != (targets.left < 0) || !lt)
        {
            pid_reset(&left_pid);
        }
        if ((rt < 0) != (targets.right < 0) || !rt)
        {
            pid_reset(&right_pid);
        }
        targets.left = lt;
        targets.right = rt;
        int limit = ROBOT_LINE_FOLLOW_TEST ? ROBOT_LINE_TEST_PWM_PERCENT * 1000 :
                    manual ? 25000 : 55000;
#if ROBOT_LINE_FOLLOW_TEST
        /* Independent hard target cap, even for a corrupted/new request. */
        lt = lt < 0 ? 0 : lt > 50 ? 50 : lt;
        rt = rt < 0 ? 0 : rt > 50 ? 50 : rt;
#endif
        PIDConfig lc = {s.left_kp_gain, s.left_ki_gain, s.left_kd_gain, -limit, limit};
        PIDConfig rc = {s.right_kp_gain, s.right_ki_gain, s.right_kd_gain, -limit, limit};
        int left = lt ? pwm_round(pid_update(&left_pid, &lc, (lt - s.left_speed_dcms) * 100,
                                             (uint32_t)elapsed))
                      : 0;
        int right = rt ? pwm_round(pid_update(&right_pid, &rc, (rt - s.right_speed_dcms) * 100,
                                              (uint32_t)elapsed))
                       : 0;
        if (!permitted)
        {
            left = right = 0;
            pid_reset(&left_pid);
            pid_reset(&right_pid);
        }
        robot_state_lock();
        RobotState *out = robot_state_get();
        /* Close the snapshot-to-actuator race with local stop/revoke and the
         * disarmed flash-save interlock. Only bounded MMIO runs under lock. */
#if ROBOT_LINE_FOLLOW_TEST
        uint32_t commit_ms = (uint32_t)(buddy4_time_us() / 1000U);
        if (!robot_line_test_permitted(out, commit_ms) || !feedback.valid || feedback.stalled ||
            (request.mode != MOTION_SPEED && request.mode != MOTION_STOP))
        {
            if (out->is_running)
                robot_line_test_stop_locked(out, robot_line_test_expired(commit_ms) ?
                    OFFLINE_STOP_TIME : feedback.stalled ? OFFLINE_STOP_STALL : OFFLINE_STOP_ACTION);
            left = right = lt = rt = 0;
        }
#else
        if ((!out->is_running && !robot_manual_permitted_locked(out, ms)) || out->safety_stop ||
            !out->ultrasonic_enabled || out->servo_pwm_status >= 2U || out->imu_calibrating ||
            !robot_range_motion_permitted(out, (uint32_t)(buddy4_time_us() / 1000U),
                                          request.mode, manual))
        {
            left = right = lt = rt = 0;
        }
#endif
        motor_set_speed(left, right);
        bool stationary = feedback.valid && abs(feedback.left_dcms) <= 2 &&
                          abs(feedback.right_dcms) <= 2 && !left && !right;
        if (!stationary)
        {
            stopped_since = 0;
        }
        else if (!stopped_since)
        {
            stopped_since = ms;
        }
        out->left_target_dcms = lt;
        out->right_target_dcms = rt;
        out->motion_busy = plan.active;
        out->motion_failed = plan.failed || feedback.stalled;
        out->motion_sequence = plan.sequence;
        out->motion_timestamp_ms = ms;
        out->left_pwm = left;
        out->right_pwm = right;
        out->motor_stopped = stationary && (uint32_t)(ms - stopped_since) >= 150U;
        robot_state_unlock();
        uint64_t finished = buddy4_time_us(), execution = finished - now;
        next_release += 20000U; /* fixed 20ms / 50Hz release, not delay-after-work */
        uint32_t misses = 0;
        if (finished > next_release)
        {
            uint64_t skipped = (finished - next_release) / 20000U + 1U;
            misses = skipped > UINT32_MAX ? UINT32_MAX : (uint32_t)skipped;
            next_release += skipped * 20000U;
        }
        robot_state_lock();
        out = robot_state_get();
        if (execution > out->motion_max_execution_us)
        {
            out->motion_max_execution_us =
                execution > UINT32_MAX ? UINT32_MAX : (uint32_t)execution;
        }
        out->motion_deadline_misses = UINT32_MAX - out->motion_deadline_misses < misses
                                          ? UINT32_MAX
                                          : out->motion_deadline_misses + misses;
        robot_state_unlock();
        if (next_release > finished)
        {
            (void)tk_dly_tsk((RELTIM)((next_release - finished + 999U) / 1000U));
        }
    }
}
