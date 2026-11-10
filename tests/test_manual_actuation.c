/* Actual binary manual parser -> navigation request -> motion task -> PID ->
 * actuator call, with only clock/encoder feedback/MMIO supplied by host models.
 * This proves software propagation and safe zero output, not physical driving. */
#include "manual_test.h"
#include "task_motion.h"
#include "motion_feedback.h"
#include "robot_navigation.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t clock_us;
static unsigned step, scenario;
static uint16_t sender_sequence;
static int output_left, output_right;
static jmp_buf finished;
static const uint32_t session = UINT32_C(0x12345678);
static void put(uint8_t *p, unsigned start, unsigned count, uint32_t value)
{
    for (unsigned bit = 0; bit < count; ++bit)
    {
        if (value & (UINT32_C(1) << bit))
        {
            p[(start + bit) / 8U] |= (uint8_t)(1U << ((start + bit) % 8U));
        }
    }
}
static void command(unsigned operation)
{
    uint8_t p[11] = {0};
    put(p, 0, 2, 3);
    put(p, 2, 3, operation);
    put(p, 5, 32, session);
    put(p, 37, 16, sender_sequence++);
    put(p, 53, 32, (uint32_t)(clock_us / 1000U));
    assert(robot_manual_receive_checked(p, sizeof(p), session, (uint32_t)(clock_us / 1000U), true) ==
           MANUAL_RESULT_ACCEPTED);
}
uint64_t buddy4_time_us(void)
{
    return clock_us;
}
void motion_feedback_init(MotionFeedback *feedback, uint64_t now)
{
    memset(feedback, 0, sizeof(*feedback));
    feedback->sample_us = now;
    feedback->valid = 1;
}
void motion_feedback_update(MotionFeedback *feedback, uint64_t now)
{
    feedback->valid = 1;
    feedback->stalled = 0;
    feedback->sample_us = now;
    RobotState *s = robot_state_get();
    s->encoder_valid = s->encoder_calibrated = 1;
    int speed = scenario == 4U && step == 2U ? 90 : 0;
    s->left_speed_dcms = feedback->left_dcms = speed;
    s->right_speed_dcms = feedback->right_dcms = speed;
    s->range_timestamp_ms = s->navigation_timestamp_ms = (uint32_t)(now / 1000U);
}
void robot_motion_read(MotionRequest *out)
{
    robot_state_lock();
    RobotState *s = robot_state_get();
    robot_manual_request_locked(s, (uint32_t)(clock_us / 1000U), out);
    robot_state_unlock();
}
void motor_set_speed(INT left, INT right)
{
    assert(abs(left) <= 35 && abs(right) <= 35);
    output_left = left;
    output_right = right;
}
static void zero(void)
{
    const RobotState *s = robot_state_get();
    assert(!output_left && !output_right && !s->left_target_dcms && !s->right_target_dcms);
}
static void direction(int left, int right)
{
    const RobotState *s = robot_state_get();
    assert(s->nav_state == MANUAL_DRIVING);
    int target = left == right ? 100 : 60;
    int limit = left == right ? 35 : 30;
    assert(s->left_target_dcms == target * left && s->right_target_dcms == target * right);
    assert(output_left * left == limit && output_right * right == limit);
}
ER tk_dly_tsk(RELTIM delay_ms)
{
    RobotState *s = robot_state_get();
    assert(++step < 80U);
    if (scenario == 0U)
    {
        switch (step)
        {
        case 1:
            zero();
            assert(s->nav_state == MANUAL_ARMED);
            break;
        case 2:
            direction(1, 1);
            break;
        case 3:
            zero();
            break;
        case 4:
            direction(-1, -1);
            break;
        case 5:
            direction(1, -1);
            break;
        case 6:
            direction(-1, 1);
            break;
        default:
            zero();
            break;
        }
        if (step >= 17U)
        {
            assert(!s->manual_override && s->safety_stop && s->motor_stopped);
            longjmp(finished, 1);
        }
        clock_us += (uint64_t)delay_ms * 1000U;
        const unsigned next[] = {MANUAL_FORWARD, MANUAL_HOLD,  MANUAL_BACKWARD,
                                 MANUAL_LEFT,    MANUAL_RIGHT, MANUAL_STOP};
        if (step <= 6U)
        {
            command(next[step - 1U]);
        }
    }
    else
    {
        if (step == 1U)
        {
            zero();
            clock_us += (uint64_t)delay_ms * 1000U;
            command(MANUAL_FORWARD);
        }
        else if (step == 2U)
        {
            direction(1, 1);
            clock_us += scenario == 1U ? UINT64_C(500000) : (uint64_t)delay_ms * 1000U;
            if (scenario == 2U)
            {
                s->mqtt_connected = 0;
            }
            if (scenario == 3U)
            {
                s->range_valid = 0;
            }
            if (scenario == 5U) s->front_distance_cm = 15;
            if (scenario == 6U) s->manual_local_stop_held = 1;
        }
        else if (scenario == 4U && step == 3U)
        {
            assert(s->left_target_dcms == 100 && s->right_target_dcms == 100);
            assert(output_left > 0 && output_left < 4 && output_right > 0 && output_right < 4);
            clock_us += (uint64_t)delay_ms * 1000U;
            command(MANUAL_HOLD);
        }
        else
        {
            zero();
            if (scenario != 4U) assert(!s->manual_override && s->safety_stop);
            longjmp(finished, 1);
        }
    }
    return E_OK;
}
static void run(unsigned choice)
{
    assert(robot_state_init());
    RobotState *s = robot_state_get();
    scenario = choice;
    step = sender_sequence = 0;
    clock_us = UINT64_C(1000000) + choice * UINT64_C(2000000);
    s->application_ready = s->wifi_connected = s->mqtt_connected = 1;
    s->encoder_valid = s->encoder_calibrated = s->ultrasonic_enabled = s->range_valid = 1;
    s->front_distance_cm = 20;
    s->range_timestamp_ms = s->navigation_timestamp_ms = s->motion_timestamp_ms =
        s->line_timestamp_ms = (uint32_t)(clock_us / 1000U);
    assert(!s->manual_override && s->safety_stop);
    command(MANUAL_ARM);
    if (!setjmp(finished))
    {
        robocar_motion_task(0, NULL);
    }
}
int main(void)
{
    for (unsigned choice = 0; choice < 7U; ++choice)
    {
        run(choice);
    }
    puts("Manual actuator pipeline: binary ARM/all directions/HOLD/STOP, signed wheel targets, "
         "capped breakaway duty and normal gains after rotation, stopped acknowledgement, lease/network/range-loss zero output "
         "passed (time/feedback/MMIO simulated; no robot).");
    return 0;
}
