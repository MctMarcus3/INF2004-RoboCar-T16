#include "line_follow_test.h"
#if ROBOT_LINE_FOLLOW_TEST
#include "navigation_logic.h"
#include "offline_test.h"
#include "robot_time.h"
#include <stdatomic.h>
/* Full wrapping millisecond clock; atomic because the motion task checks the
 * deadline again immediately before its locked actuator write. All state and
 * phase changes use RobotState's mutex. Existing two-bit offline_phase is used
 * only by this mutually exclusive profile: WAIT, RUN, DONE. */
static atomic_uint started_ms;
_Static_assert(sizeof(atomic_uint) == sizeof(uint32_t), "Line-test clock must be 32 bits");
_Static_assert(ROBOT_LINE_TEST_RUN_MS > 0 && ROBOT_LINE_TEST_RUN_MS <= 5000U,
               "Line test must stop within five seconds");
_Static_assert(ROBOT_LINE_TEST_SPEED_DCMS > 0 && ROBOT_LINE_TEST_SPEED_DCMS <= 50,
               "Line test target must not exceed 5 cm/s");
_Static_assert(ROBOT_LINE_TEST_PWM_PERCENT > 0 && ROBOT_LINE_TEST_PWM_PERCENT <= 25,
               "Line test PWM must not exceed 25 percent");
bool robot_line_test_expired(uint32_t now)
{
    return (uint32_t)(now - atomic_load(&started_ms)) >= ROBOT_LINE_TEST_RUN_MS;
}
bool robot_line_test_start_locked(RobotState *s, uint32_t now)
{
    if (s->offline_phase != OFFLINE_WAIT) return false;
    atomic_store(&started_ms, now);
    s->offline_phase = OFFLINE_RUN;
    s->offline_stop_reason = OFFLINE_STOP_NONE;
    ++s->control_epoch;
    s->is_running = 1;
    s->manual_override = 0;
    s->safety_stop = 0;
    s->motion_failed = 0;
    s->nav_state = NAV_LINE_TEST_RUN;
    s->current_action = ACT_LINE_FOLLOW;
    return true;
}
void robot_line_test_stop_locked(RobotState *s, OfflineStopReason reason)
{
    if (s->offline_phase == OFFLINE_RUN)
    {
        ++s->control_epoch;
        s->offline_phase = OFFLINE_DONE;
        s->offline_stop_reason = reason;
    }
    s->is_running = s->manual_override = 0;
    s->safety_stop = 1;
    s->current_action = ACT_STOP;
    s->nav_state = s->offline_phase == OFFLINE_DONE ? NAV_LINE_TEST_DONE : NAV_LINE_TEST_READY;
}
bool robot_line_test_permitted(const RobotState *s, uint32_t now)
{
    return s->offline_phase == OFFLINE_RUN && s->is_running && !s->manual_override &&
           !s->safety_stop && !s->imu_calibrating && s->application_ready &&
           s->encoder_valid && s->encoder_calibrated && !s->motion_failed &&
           robot_sample_age_ms(now, s->line_timestamp_ms) <= 100U &&
           robot_sample_age_ms(now, s->navigation_timestamp_ms) <= 100U &&
           (s->line_state == LINE_ON_TRACK || s->line_state == LINE_LEFT ||
            s->line_state == LINE_RIGHT || s->line_state == LINE_JUNCTION) &&
           !robot_line_test_expired(now);
}
#endif
