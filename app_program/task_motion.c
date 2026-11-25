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
#include "line_follow_test.h"
#include "body_scan.h"
#include "width_sweep.h"
#if ROBOT_WIDTH_PROBE
#include "width_probe.h"
#endif
#if ROBOT_OBSTACLE_BYPASS
#include "obstacle_bypass.h"
#endif
#if ROBOT_ADAPTIVE_BYPASS
#include "avoid_logic.h"
#endif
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
#if !ROBOT_BODY_SCAN
        bool manual = robot_manual_permitted_locked(&s, ms);
#endif
#if ROBOT_WIDTH_SWEEP
        /* Autonomous bench width sweep: its own epoch, health and speed gate. */
        bool sweep = width_sweep_motion_permitted_locked(&s, ms, 0, 0);
#else
        bool sweep = false;
#endif
        (void)sweep; /* unused by the line/body test controllers */
        /* A bypass guard is set: slow-move duty caps and start assist apply. */
        bool avoid_active = ROBOT_ADAPTIVE_BYPASS && s.is_running && s.avoid_guard != 0U;
        (void)avoid_active;
        robot_state_unlock();
        MotionRequest request;
        robot_motion_read(&request);
#if ROBOT_LINE_FOLLOW_TEST
        bool permitted = robot_line_test_permitted(&s, ms) && feedback.valid && !feedback.stalled &&
                         (request.mode == MOTION_SPEED || request.mode == MOTION_STOP);
#elif ROBOT_BODY_SCAN
        /* The body controller's epoch/deadline/pose origins are mutex-owned,
         * so unlike pure snapshot gates this helper also runs under that lock. */
        robot_state_lock();
        bool permitted = robot_body_scan_motion_permitted(robot_state_get(), ms) && feedback.valid && !feedback.stalled &&
            (request.mode == MOTION_SPEED || request.mode == MOTION_STOP) &&
            abs(request.left_dcms) <= BODY_SPEED_DCMS && abs(request.right_dcms) <= BODY_SPEED_DCMS;
        robot_state_unlock();
#else
#if ROBOT_ADAPTIVE_BYPASS
        /* Adaptive bypass (avoid_logic.h): while a guard is set the navigation
         * task names the only kind of motion allowed. Standing looks permit
         * none; turns on the spot and the short reverse do not need a forward
         * range (the car may be turned toward the obstacle it is passing);
         * legs are bounded steps with their own fresh-range rule. */
        bool avoid = feedback.valid && !feedback.stalled && avoid_motion_permitted(&s, ms, &request);
        bool mission_gate = s.avoid_guard == AVG_NONE;
#else
        bool avoid = false, mission_gate = true;
#endif
#if ROBOT_WIDTH_PROBE
        /* Width probe (width_probe.c): on-the-spot turns and short forward
         * side-steps only, at probe speed, while navigation is fresh. Turns
         * do not need a forward range: the car may face the obstacle. */
        if (s.width_probe_active)
        {
            mission_gate = false;
            avoid = s.is_running && !s.safety_stop && !s.imu_calibrating && feedback.valid && !feedback.stalled &&
                    robot_sample_age_ms(ms, s.navigation_timestamp_ms) <= 100U &&
                    width_probe_motion_ok(&s, &request, ms);
        }
#endif
#if ROBOT_OBSTACLE_BYPASS
        /* Obstacle bypass (obstacle_bypass.c): on-the-spot turns and bounded
         * forward legs at probe speed. Each leg starts only after a standing
         * reading showed room for it; while it runs the sonar must stay fresh
         * and above 10 cm (the car passes 12 cm from the box side). */
        if (s.bypass_active)
        {
            mission_gate = false;
            avoid = s.is_running && !s.safety_stop && !s.imu_calibrating && feedback.valid && !feedback.stalled &&
                    robot_sample_age_ms(ms, s.navigation_timestamp_ms) <= 100U &&
                    obstacle_bypass_motion_ok(&s, &request, ms);
        }
#endif
        bool permitted = (sweep && feedback.valid && !feedback.stalled &&
                          abs(request.left_dcms) <= SWEEP_MOVE_DCMS && abs(request.right_dcms) <= SWEEP_MOVE_DCMS &&
                          (request.mode != MOTION_DISTANCE || request.speed_dcms <= SWEEP_MOVE_DCMS) &&
                          (request.mode != MOTION_TURN || request.speed_dcms <= SWEEP_MOVE_DCMS)) ||
                         avoid ||
                         (!s.safety_stop && !s.imu_calibrating && feedback.valid && !feedback.stalled &&
                         (manual || (mission_gate && s.is_running && s.ultrasonic_enabled && s.servo_pwm_status < 2U && s.range_valid &&
                         robot_sample_age_ms(ms, s.range_timestamp_ms) <= 300U &&
                         s.front_distance_cm > (request.mode == MOTION_TURN ? 15U : 25U) &&
                         robot_sample_age_ms(ms, s.navigation_timestamp_ms) <= 100U)));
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
#if ROBOT_BODY_SCAN
        int limit = body_scan_profile[4] * 1000;
#else
        int manual_limit = lt == rt ? MANUAL_STRAIGHT_PWM_LIMIT_PERCENT : MANUAL_TURN_PWM_LIMIT_PERCENT;
        /* Bypass manoeuvres use the slow-move duty caps the width sweep
         * proved on the floor, not the line-following cap. */
        int limit = ROBOT_LINE_FOLLOW_TEST ? ROBOT_LINE_TEST_PWM_PERCENT * 1000 :
                    manual || sweep || avoid_active ? manual_limit * 1000 : 55000;
#endif
#if ROBOT_LINE_FOLLOW_TEST
        /* Independent hard target cap, even for a corrupted/new request. */
        lt = lt < 0 ? 0 : lt > 50 ? 50 : lt;
        rt = rt < 0 ? 0 : rt > 50 ? 50 : rt;
#endif
        PIDConfig lc = {s.left_kp_gain, s.left_ki_gain, s.left_kd_gain, -limit, limit};
        PIDConfig rc = {s.right_kp_gain, s.right_ki_gain, s.right_kd_gain, -limit, limit};
#if ROBOT_BODY_SCAN
        /* The default kp=1 starts a stopped 4 cm/s target at only 4 percent
         * duty, which may be below the motors' startup requirement. Start near the
         * existing cap instead of waiting for integral buildup. This changes
         * neither the selected hard PWM cap nor any watchdog/pose/STOP gate. */
        if (lc.kp < body_scan_profile[7]) lc.kp = body_scan_profile[7];
        if (rc.kp < body_scan_profile[7]) rc.kp = body_scan_profile[7];
#elif ROBOT_MQTT_MANUAL_TEST || ROBOT_WIDTH_SWEEP || ROBOT_ADAPTIVE_BYPASS
        /* A stopped wheel can need more duty than the normal low-speed PID
         * initially produces. Assist only a permitted, nearly stopped wheel.
         * Encoder motion restores its normal gains, and the existing duty
         * cap, stall detection and final output interlock still apply. */
        if ((manual || sweep || avoid_active) && lt && abs(s.left_speed_dcms) <= 2 && lc.kp < MANUAL_START_KP)
            lc.kp = MANUAL_START_KP;
        if ((manual || sweep || avoid_active) && rt && abs(s.right_speed_dcms) <= 2 && rc.kp < MANUAL_START_KP)
            rc.kp = MANUAL_START_KP;
#endif
        int left = lt ? pwm_round(pid_update(&left_pid, &lc, (lt - s.left_speed_dcms) * 100,
                                             (uint32_t)elapsed))
                      : 0;
        int right = rt ? pwm_round(pid_update(&right_pid, &rc, (rt - s.right_speed_dcms) * 100,
                                              (uint32_t)elapsed))
                       : 0;
                       int max_pwm = limit / 1000;
        if (lt > 0)
        {
            left += 12;
            if (left < 0) left = 0;
            if (left > max_pwm) left = max_pwm;
        }
        else if (lt < 0)
        {
            left -= 12;
            if (left > 0) left = 0;
            if (left < -max_pwm) left = -max_pwm;
        }
        if (rt > 0)
        {
            right += 15;
            if (right < 0) right = 0;
            if (right > max_pwm) right = max_pwm;
        }
        else if (rt < 0)
        {
            right -= 15;
            if (right > 0) right = 0;
            if (right < -max_pwm) right = -max_pwm;
        }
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
#elif ROBOT_BODY_SCAN
        uint32_t commit_ms = (uint32_t)(buddy4_time_us() / 1000U);
        if (!robot_body_scan_motion_permitted(out, commit_ms) || !feedback.valid || feedback.stalled ||
            (request.mode != MOTION_SPEED && request.mode != MOTION_STOP) ||
            abs(request.left_dcms) > BODY_SPEED_DCMS || abs(request.right_dcms) > BODY_SPEED_DCMS)
            left = right = lt = rt = 0;
#else
#if ROBOT_MQTT_MANUAL_TEST
        ms = (uint32_t)(buddy4_time_us() / 1000U);
#endif
#if ROBOT_WIDTH_SWEEP
        bool sweep_commit = sweep && width_sweep_motion_permitted_locked(out, ms, lt, rt) &&
                            out->control_epoch == s.control_epoch;
#else
        bool sweep_commit = false;
#endif
        if (sweep_commit)
        {
            /* Sweep-owned output: gates rechecked under the commit lock above. */
        }
        else if ((!out->is_running && !robot_manual_targets_permitted_locked(out, ms, lt, rt)) || out->safety_stop ||
            !out->ultrasonic_enabled || out->servo_pwm_status >= 2U || out->imu_calibrating ||
            (manual && out->control_epoch != s.control_epoch))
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
