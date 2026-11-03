#include "motion_feedback.h"
#include "robot_state.h"
#include "robot_shared.h"
#include "robot_hardware.h"
#include "motor.h"
#include <string.h>
#include <stdlib.h>
#include <tm/tmonitor.h>
void motion_feedback_init(MotionFeedback *feedback, uint64_t now)
{
    memset(feedback, 0, sizeof(*feedback));
    encoder_read(&feedback->previous);
    feedback->sample_us = now;
}
void motion_feedback_update(MotionFeedback *feedback, uint64_t now)
{
    EncoderReading current;
    encoder_read(&current);
    bool calibrated =
        ROBOT_ENCODER_LEFT_COUNTS_PER_METRE != 0U && ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE != 0U;
    uint64_t elapsed = now - feedback->sample_us;
    if (elapsed >= 50000U)
    {
        int16_t left = 0, right = 0;
        /* Invalid-transition totals saturate rather than wrap. Tolerated
         * samples use approximate speed from counted legal transitions;
         * invalid transitions cannot reveal the missing movement. */
        bool counters_ok = current.left_invalid != UINT16_MAX &&
                           current.right_invalid != UINT16_MAX &&
                           current.left_invalid >= feedback->previous.left_invalid &&
                           current.right_invalid >= feedback->previous.right_invalid;
        unsigned left_bad =
            counters_ok ? (unsigned)current.left_invalid - feedback->previous.left_invalid : 0U;
        unsigned right_bad =
            counters_ok ? (unsigned)current.right_invalid - feedback->previous.right_invalid : 0U;
        if (!left_bad)
        {
            feedback->left_bad_samples = 0;
        }
        else if (feedback->left_bad_samples < ROBOT_ENCODER_BAD_SAMPLE_LIMIT)
        {
            feedback->left_bad_samples++;
        }
        if (!right_bad)
        {
            feedback->right_bad_samples = 0;
        }
        else if (feedback->right_bad_samples < ROBOT_ENCODER_BAD_SAMPLE_LIMIT)
        {
            feedback->right_bad_samples++;
        }
        bool valid = elapsed <= 250000U && counters_ok &&
                     left_bad <= ROBOT_ENCODER_BAD_TRANSITIONS_PER_SAMPLE &&
                     right_bad <= ROBOT_ENCODER_BAD_TRANSITIONS_PER_SAMPLE &&
                     feedback->left_bad_samples < ROBOT_ENCODER_BAD_SAMPLE_LIMIT &&
                     feedback->right_bad_samples < ROBOT_ENCODER_BAD_SAMPLE_LIMIT;
        if (valid)
        {
            valid =
                encoder_speed_dcms(current.left_count, feedback->previous.left_count,
                                   ROBOT_ENCODER_LEFT_COUNTS_PER_METRE, (uint32_t)elapsed, &left) &&
                encoder_speed_dcms(current.right_count, feedback->previous.right_count,
                                   ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE, (uint32_t)elapsed, &right);
        }
        feedback->valid = valid;
        feedback->left_dcms = valid ? left : 0;
        feedback->right_dcms = valid ? right : 0;
        if (valid)
        {
            int64_t lf = feedback->left_fraction, rf = feedback->right_fraction;
            feedback->left_mm = encoder_integrate_mm(
                feedback->left_mm,
                encoder_count_delta(current.left_count, feedback->previous.left_count),
                ROBOT_ENCODER_LEFT_COUNTS_PER_METRE, &lf);
            feedback->right_mm = encoder_integrate_mm(
                feedback->right_mm,
                encoder_count_delta(current.right_count, feedback->previous.right_count),
                ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE, &rf);
            feedback->left_fraction = lf;
            feedback->right_fraction = rf;
        }
        feedback->previous = current;
        feedback->sample_us = now;
        (void)robot_shared_update_fault(FAULT_ENCODER, calibrated && !valid);
    }
    int8_t left_pwm, right_pwm;
    motor_get_command(&left_pwm, &right_pwm);
    robot_state_lock();
    RobotState *st = robot_state_get();
    if (!st->is_running && !st->manual_override)
    {
        feedback->stalled = 0;
    }
    bool active = st->is_running || st->manual_override;
    int stall_duty = st->manual_override || ROBOT_LINE_FOLLOW_TEST ? 20 : 30;
    int stall_target = ROBOT_LINE_FOLLOW_TEST ? 20 : 50;
    bool left_stuck = active && calibrated && feedback->valid && abs(st->left_target_dcms) >= stall_target &&
                      abs(left_pwm) >= stall_duty && abs(feedback->left_dcms) <= 2;
    bool right_stuck = active && calibrated && feedback->valid &&
                       abs(st->right_target_dcms) >= stall_target && abs(right_pwm) >= stall_duty &&
                       abs(feedback->right_dcms) <= 2;
    if (!left_stuck)
    {
        feedback->left_stall_since_us = 0;
    }
    else if (!feedback->left_stall_since_us)
    {
        feedback->left_stall_since_us = now;
    }
    else if (now - feedback->left_stall_since_us >= 1000000U)
    {
        feedback->stalled = 1;
    }
    if (!right_stuck)
    {
        feedback->right_stall_since_us = 0;
    }
    else if (!feedback->right_stall_since_us)
    {
        feedback->right_stall_since_us = now;
    }
    else if (now - feedback->right_stall_since_us >= 1000000U)
    {
        feedback->stalled = 1;
    }
    st->left_encoder_count = current.left_count;
    st->right_encoder_count = current.right_count;
    st->left_encoder_invalid = current.left_invalid;
    st->right_encoder_invalid = current.right_invalid;
    st->left_distance_mm = feedback->left_mm;
    st->right_distance_mm = feedback->right_mm;
    st->odometry_timestamp_us = feedback->sample_us;
    st->left_speed_dcms = feedback->left_dcms;
    st->right_speed_dcms = feedback->right_dcms;
    st->encoder_calibrated = calibrated;
    st->encoder_valid = feedback->valid;
    st->left_pwm = left_pwm;
    st->right_pwm = right_pwm;
    robot_state_unlock();
    (void)robot_shared_update_fault(FAULT_MOTOR_STALL, feedback->stalled);
    feedback->diagnostic_us = now;
}
