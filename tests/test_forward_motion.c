/* Real autonomous motion task/PID with simulated clock, feedback and motors. */
#include "task_motion.h"
#include "motion_feedback.h"
#include "robot_navigation.h"
#include "robot_range_policy.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

static jmp_buf finished;
static unsigned scenario;
static int left_output, right_output;
uint64_t buddy4_time_us(void) { return UINT64_C(1000000); }
void motion_feedback_init(MotionFeedback *f, uint64_t now)
{
    memset(f, 0, sizeof(*f));
    f->sample_us = now;
    f->valid = 1;
}
void motion_feedback_update(MotionFeedback *f, uint64_t now)
{
    f->sample_us = now;
    f->valid = 1;
    f->stalled = 0;
}
void robot_motion_read(MotionRequest *out)
{
    *out = (MotionRequest){0};
    out->mode = MOTION_SPEED;
    out->sequence = 1;
    out->left_dcms = out->right_dcms = 100;
    /* Inject a close echo after the motion task has copied its snapshot. */
    if (scenario == 6)
    {
        RobotState *s = robot_state_get();
        s->forward_range_status = RANGE_VALID;
        s->forward_sample_cm = 25;
    }
}
void motor_set_speed(INT left, INT right)
{
    left_output = left;
    right_output = right;
}
ER tk_dly_tsk(RELTIM delay_ms)
{
    (void)delay_ms;
    if (scenario <= 1)
        assert(left_output > 0 && right_output > 0);
    else
        assert(left_output == 0 && right_output == 0);
    longjmp(finished, 1);
    return E_OK;
}
int main(void)
{
    for (scenario = 0; scenario < 8; ++scenario)
    {
        assert(robot_state_init());
        RobotState *s = robot_state_get();
        s->is_running = s->ultrasonic_enabled = s->servo_pwm_status = 1;
        s->safety_stop = 0;
        s->nav_state = NAV_FOLLOW;
        s->navigation_timestamp_ms = s->forward_acquisition_ms = 1000;
        s->forward_range_status = RANGE_NO_ECHO;
        s->left_kp_gain = s->right_kp_gain = 1000;
        if (scenario == 1 || scenario == 2)
        {
            s->forward_range_status = RANGE_VALID;
            s->forward_sample_cm = scenario == 1 ? 26 : 25;
        }
        if (scenario == 3) s->forward_acquisition_ms = 699;
        if (scenario == 4) s->forward_range_status = RANGE_BAD_ECHO;
        if (scenario == 5) s->scan_phase = 1;
        if (scenario == 7) s->forward_obstacle_latched = 1;
        left_output = right_output = -999;
        if (!setjmp(finished)) robocar_motion_task(0, NULL);
    }
    puts("Autonomous motor task: fresh no echo/clear drive; close/stale/bad/scanning/latched obstacle and live close-echo race produce zero PWM (simulated).");
    return 0;
}
