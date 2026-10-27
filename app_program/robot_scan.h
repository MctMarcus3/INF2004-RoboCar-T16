#ifndef ROBOT_SCAN_H
#define ROBOT_SCAN_H
#include "robot_state.h"
#include "navigation_logic.h"
enum
{
    SCAN_IDLE,
    SCAN_QUEUED,
    SCAN_ACQUIRING,
    SCAN_COMPLETE,
    SCAN_PARTIAL,
    SCAN_NO_RETURNS,
    SCAN_DISABLED,
    SCAN_ABORTED
};
/* Caller owns RobotState mutex. Diagnostic scan cannot acquire motor ownership. */
static inline bool robot_scan_request_locked(RobotState *s)
{
    if (!s->ultrasonic_enabled)
    {
        s->scan_status = SCAN_DISABLED;
        return false;
    }
    if (!s->application_ready || s->is_running || s->manual_override || !s->motor_stopped ||
        s->motion_busy || s->diagnostic_scan)
    {
        return false;
    }
    ++s->control_epoch;
    ++s->scan_request_sequence;
    s->diagnostic_scan = 1;
    s->scan_status = SCAN_QUEUED;
    s->profile_ready = s->profile_valid = s->apparent_width_available = 0;
    s->scan_valid_rays = 0;
    return true;
}
static inline bool robot_scan_owned(const RobotState *s, uint16_t sequence)
{
    return s->ultrasonic_enabled && s->motor_stopped && !s->motion_busy &&
           s->scan_request_sequence == sequence &&
           ((s->diagnostic_scan && !s->is_running && !s->manual_override) ||
            (s->is_running && s->nav_state == NAV_SCAN));
}
#endif
