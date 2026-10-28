#include "motion_feedback.h"
#include "offline_test.h"
#include "robot_state.h"
#include "robot_shared.h"
#include "robot_hardware.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* The make target supplies 1000 counts/metre, so five counts per 50 ms
 * represent 10.0 cm/s. These tests exercise the default noise policy. */
_Static_assert(ROBOT_ENCODER_LEFT_COUNTS_PER_METRE == 1000U &&
                   ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE == 1000U,
               "Motion feedback tests need the Makefile's test calibration");
_Static_assert(ROBOT_ENCODER_BAD_TRANSITIONS_PER_SAMPLE == 2U &&
                   ROBOT_ENCODER_BAD_SAMPLE_LIMIT == 3U,
               "Motion feedback tests cover the default 2-edge/3-sample policy");

static EncoderReading reading;
static int8_t duty_left, duty_right;
static uint64_t now_us;
void encoder_read(EncoderReading *out)
{
    *out = reading;
}
void motor_get_command(int8_t *left, int8_t *right)
{
    *left = duty_left;
    *right = duty_right;
}
int tm_printf(UB *format, ...)
{
    (void)format;
    return 0;
}

static uint8_t fault_mask(void)
{
    buddy4_snapshot_t imu;
    uint8_t faults;
    assert(robot_shared_read_imu(now_us, &imu, &faults));
    return faults;
}
static void reset_feedback(MotionFeedback *feedback)
{
    assert(robot_state_init());
    memset(&reading, 0, sizeof(reading));
    duty_left = duty_right = 0;
    now_us = 0;
    assert(robot_shared_update_fault(FAULT_ENCODER | FAULT_MOTOR_STALL, false));
    motion_feedback_init(feedback, now_us);
}
static void sample(MotionFeedback *feedback, int32_t left, int32_t right, unsigned left_bad,
                   unsigned right_bad, uint64_t elapsed)
{
    /* Counts intentionally wrap in reverse; invalid-transition totals do not. */
    reading.left_count += (uint32_t)left;
    reading.right_count += (uint32_t)right;
    assert((unsigned)reading.left_invalid + left_bad <= UINT16_MAX);
    assert((unsigned)reading.right_invalid + right_bad <= UINT16_MAX);
    reading.left_invalid = (uint16_t)(reading.left_invalid + left_bad);
    reading.right_invalid = (uint16_t)(reading.right_invalid + right_bad);
    now_us += elapsed;
    motion_feedback_update(feedback, now_us);
}
static void expect_valid(bool valid)
{
    const RobotState *state = robot_state_get();
    assert(state->encoder_calibrated);
    assert((bool)state->encoder_valid == valid);
    assert(((fault_mask() & FAULT_ENCODER) != 0U) == !valid);
    if (!valid)
    {
        assert(state->left_speed_dcms == 0);
        assert(state->right_speed_dcms == 0);
    }
}

static void test_tolerated_edges_use_fresh_speed(void)
{
    MotionFeedback feedback;
    reset_feedback(&feedback);
    sample(&feedback, 5, 10, 1, 0, 50000);
    expect_valid(true);
    assert(robot_state_get()->left_speed_dcms == 100);
    assert(robot_state_get()->right_speed_dcms == 200);
    assert(feedback.left_bad_samples == 1 && feedback.right_bad_samples == 0);

    sample(&feedback, 10, 5, 0, 2, 50000);
    expect_valid(true);
    assert(robot_state_get()->left_speed_dcms == 200);
    assert(robot_state_get()->right_speed_dcms == 100);
    assert(feedback.left_bad_samples == 0 && feedback.right_bad_samples == 1);
    assert(robot_state_get()->left_encoder_invalid == 1);
    assert(robot_state_get()->right_encoder_invalid == 2);

    /* Lifetime BAD totals can be large: unchanged totals are a clean sample. */
    reset_feedback(&feedback);
    reading.left_invalid = 12345;
    reading.right_invalid = 54321;
    motion_feedback_init(&feedback, now_us);
    sample(&feedback, 5, 10, 0, 0, 50000);
    expect_valid(true);
    sample(&feedback, 10, 5, 2, 1, 50000);
    expect_valid(true);
    assert(robot_state_get()->left_speed_dcms == 200);
    assert(robot_state_get()->right_speed_dcms == 100);
}

static void test_bursts_and_consecutive_samples(void)
{
    MotionFeedback feedback;
    for (unsigned wheel = 0; wheel < 2; ++wheel)
    {
        reset_feedback(&feedback);
        sample(&feedback, 5, 5, wheel == 0 ? 3 : 0, wheel == 1 ? 3 : 0, 50000);
        expect_valid(false);
        sample(&feedback, 5, 5, 0, 0, 50000);
        expect_valid(true);
        assert(robot_state_get()->left_speed_dcms == 100);
        assert(robot_state_get()->right_speed_dcms == 100);

        reset_feedback(&feedback);
        for (unsigned streak = 1; streak <= 4; ++streak)
        {
            sample(&feedback, 5, 5, wheel == 0 ? 1 : 0, wheel == 1 ? 1 : 0, 50000);
            expect_valid(streak < 3);
            unsigned expected = streak < 3 ? streak : 3;
            assert(feedback.left_bad_samples == (wheel == 0 ? expected : 0));
            assert(feedback.right_bad_samples == (wheel == 1 ? expected : 0));
        }
        /* The fourth affected sample must not wrap the two-bit counter. */
        sample(&feedback, 5, 5, 0, 0, 50000);
        expect_valid(true);
        assert(feedback.left_bad_samples == 0 && feedback.right_bad_samples == 0);
        sample(&feedback, 5, 5, wheel == 0 ? 1 : 0, wheel == 1 ? 1 : 0, 50000);
        expect_valid(true);
    }

    reset_feedback(&feedback);
    for (unsigned index = 0; index < 12; ++index)
    {
        unsigned left_bad = index % 2 == 0;
        unsigned right_bad = index % 2 != 0;
        sample(&feedback, 5, 5, left_bad, right_bad, 50000);
        expect_valid(true);
        assert(feedback.left_bad_samples == left_bad);
        assert(feedback.right_bad_samples == right_bad);
    }
}

static void test_timing_and_speed_guards(void)
{
    MotionFeedback feedback;
    reset_feedback(&feedback);
    sample(&feedback, 5, 10, 0, 0, 49999);
    assert(!feedback.valid); /* No speed sample until 50 ms has elapsed. */
    assert(robot_state_get()->odometry_timestamp_us == 0);
    sample(&feedback, 0, 0, 0, 0, 1);
    expect_valid(true);
    assert(robot_state_get()->left_speed_dcms == 100);
    assert(robot_state_get()->right_speed_dcms == 200);
    assert(robot_state_get()->odometry_timestamp_us == now_us);
    sample(&feedback, 0, 0, 0, 0, 20000);
    assert(robot_state_get()->odometry_timestamp_us == now_us - 20000U);
    assert(robot_state_get()->left_distance_mm == 5);
    assert(robot_state_get()->right_distance_mm == 10);
    reset_feedback(&feedback);
    sample(&feedback, 5, 10, 0, 0, 50000);
    sample(&feedback, 5, 10, 0, 0, 250000);
    expect_valid(true);
    assert(robot_state_get()->left_speed_dcms == 20);
    assert(robot_state_get()->right_speed_dcms == 40);
    sample(&feedback, 5, 10, 0, 0, 250001);
    expect_valid(false);
    sample(&feedback, 5, 10, 0, 0, 50000);
    expect_valid(true);

    reset_feedback(&feedback);
    sample(&feedback, 50, -50, 0, 0, 50000);
    expect_valid(true);
    assert(robot_state_get()->left_speed_dcms == 1000);
    assert(robot_state_get()->right_speed_dcms == -1000);
    for (unsigned wheel = 0; wheel < 2; ++wheel)
    {
        for (int direction = -1; direction <= 1; direction += 2)
        {
            reset_feedback(&feedback);
            sample(&feedback, wheel == 0 ? direction * 51 : 0, wheel == 1 ? direction * 51 : 0, 0,
                   0, 50000);
            expect_valid(false); /* Beyond +/-100.0 cm/s still rejects immediately. */
            sample(&feedback, 5, 5, 0, 0, 50000);
            expect_valid(true);
        }
    }
    int16_t speed = 123;
    assert(!encoder_speed_dcms(5, 0, 0, 50000, &speed));
    assert(speed == 0); /* Missing calibration still cannot produce speed. */
}

static void test_counter_integrity(void)
{
    MotionFeedback feedback;
    for (unsigned wheel = 0; wheel < 2; ++wheel)
    {
        reset_feedback(&feedback);
        reading.left_invalid = reading.right_invalid = 10;
        motion_feedback_init(&feedback, now_us);
        if (wheel == 0)
        {
            reading.left_invalid = 9;
        }
        else
        {
            reading.right_invalid = 9;
        }
        sample(&feedback, 5, 5, 0, 0, 50000);
        expect_valid(false); /* Saturating counters cannot legitimately regress. */
        sample(&feedback, 5, 5, 0, 0, 50000);
        expect_valid(true);

        reset_feedback(&feedback);
        if (wheel == 0)
        {
            reading.left_invalid = UINT16_MAX;
        }
        else
        {
            reading.right_invalid = UINT16_MAX;
        }
        sample(&feedback, 5, 5, 0, 0, 50000);
        expect_valid(false);
        sample(&feedback, 5, 5, 0, 0, 50000);
        expect_valid(false); /* An unchanged saturated total remains invalid. */
    }
}

static void test_stall_with_tolerated_glitches(void)
{
    MotionFeedback feedback;
    for (unsigned wheel = 0; wheel < 2; ++wheel)
    {
        reset_feedback(&feedback);
        RobotState *state = robot_state_get();
        state->is_running = 1;
        state->current_action = ACT_LINE_FOLLOW;
        state->left_target_dcms = state->right_target_dcms = 150;
        duty_left = duty_right = 40;
        for (unsigned index = 0; index <= 20; ++index)
        {
            unsigned glitch = index % 3 == 0;
            sample(&feedback, wheel == 0 ? 0 : 5, wheel == 1 ? 0 : 5, wheel == 0 ? glitch : 0,
                   wheel == 1 ? glitch : 0, 50000);
            expect_valid(true);
            assert((bool)feedback.stalled == (index == 20));
        }
        assert(fault_mask() & FAULT_MOTOR_STALL);
        state->is_running = 0;
        duty_left = duty_right = 0;
        sample(&feedback, 0, 0, 0, 0, 50000);
        assert(!feedback.stalled);
        assert(!(fault_mask() & FAULT_MOTOR_STALL));
    }
}

static void update_offline(OfflineTest *test)
{
    RobotState *state = robot_state_get();
    OfflineStopReason inhibit = state->encoder_calibrated && state->encoder_valid
                                    ? OFFLINE_STOP_NONE
                                    : OFFLINE_STOP_ENCODER;
    offline_test_update(test, (uint32_t)(now_us / 1000U), inhibit, state);
}
static void test_offline_fault_does_not_restart(void)
{
    MotionFeedback feedback;
    for (unsigned repeated = 0; repeated < 2; ++repeated)
    {
        reset_feedback(&feedback);
        OfflineTest test = {0};
        sample(&feedback, 5, 5, 0, 0, 50000);
        update_offline(&test);
        assert(test.phase == OFFLINE_DELAY);
        for (unsigned index = 0; index < ROBOT_OFFLINE_START_DELAY_MS / 50U; ++index)
        {
            sample(&feedback, 5, 5, 0, 0, 50000);
            update_offline(&test);
        }
        assert(test.phase == OFFLINE_RUN && robot_state_get()->is_running);
        sample(&feedback, 5, 5, 0, 1, 50000);
        update_offline(&test);
        expect_valid(true);
        assert(test.phase == OFFLINE_RUN && robot_state_get()->is_running);
        if (repeated)
        {
            sample(&feedback, 5, 5, 0, 1, 50000);
            update_offline(&test);
            assert(test.phase == OFFLINE_RUN && robot_state_get()->is_running);
            sample(&feedback, 5, 5, 0, 1, 50000);
        }
        else
        {
            sample(&feedback, 5, 5, 0, 3, 50000);
        }
        update_offline(&test);
        expect_valid(false);
        assert(test.phase == OFFLINE_DONE);
        assert(!robot_state_get()->is_running);
        assert(robot_state_get()->current_action == ACT_STOP);
        assert(robot_state_get()->offline_stop_reason == OFFLINE_STOP_ENCODER);

        sample(&feedback, 5, 5, 0, 0, 50000);
        update_offline(&test);
        expect_valid(true);
        assert(test.phase == OFFLINE_DONE && !robot_state_get()->is_running);
        assert(robot_state_get()->offline_stop_reason == OFFLINE_STOP_ENCODER);
        /* Recovery does not re-arm, including after another complete delay. */
        for (unsigned index = 0; index <= ROBOT_OFFLINE_START_DELAY_MS / 50U; ++index)
        {
            sample(&feedback, 5, 5, 0, 0, 50000);
            update_offline(&test);
        }
        assert(test.phase == OFFLINE_DONE && !robot_state_get()->is_running);
    }
}

static void test_manual_stall_at_capped_duty(void)
{
    for (unsigned wheel = 0; wheel < 2; ++wheel)
    {
        MotionFeedback feedback;
        reset_feedback(&feedback);
        RobotState *state = robot_state_get();
        state->manual_override = 1;
        state->left_target_dcms = state->right_target_dcms = -50;
        duty_left = duty_right = -25;
        for (unsigned index = 0; index <= 20; ++index)
        {
            sample(&feedback, wheel == 0 ? 0 : -5, wheel == 1 ? 0 : -5, 0, 0, 50000);
        }
        assert(feedback.stalled && (fault_mask() & FAULT_MOTOR_STALL));
        state->manual_override = 0;
        sample(&feedback, 0, 0, 0, 0, 50000);
        assert(!feedback.stalled && !(fault_mask() & FAULT_MOTOR_STALL));
    }
}

int main(void)
{
    assert(robot_shared_init());
    test_tolerated_edges_use_fresh_speed();
    test_bursts_and_consecutive_samples();
    test_timing_and_speed_guards();
    test_counter_integrity();
    test_stall_with_tolerated_glitches();
    test_manual_stall_at_capped_duty();
    test_offline_fault_does_not_restart();
    puts("Motion feedback: bounded noise tolerance, independent streaks, hard guards, stall and "
         "offline stop/recovery passed.");
    return 0;
}
