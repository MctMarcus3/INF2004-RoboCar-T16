#ifndef ROBOT_SCAN_H
#define ROBOT_SCAN_H
#include "robot_state.h"
#include "navigation_logic.h"
#include "robot_time.h"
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
    if (!s->application_ready || s->imu_calibrating || s->is_running || s->manual_override || !s->motor_stopped ||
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
    s->scan_progress = 0;
    s->scan_targeted = 0;
    s->fine_start_offset = 0;
    for (unsigned i = 0; i < sizeof(s->fine_distances); ++i) s->fine_distances[i] = 0;
    return true;
}
enum { AUTO_SCAN_OFF, AUTO_SCAN_WAITING, AUTO_SCAN_SCANNING, AUTO_SCAN_MANUAL,
       AUTO_SCAN_MISSION, AUTO_SCAN_MOVING, AUTO_SCAN_NOT_READY, AUTO_SCAN_CALIBRATION };
/* Caller owns RobotState. Configuration changes never interrupt an owned scan,
 * arm motors or grant local permission. Start-to-start minimum interval. */
static inline void robot_auto_scan_configure_locked(RobotState *s, bool enabled,
                                                     unsigned offset, uint32_t now)
{
    s->auto_scan_enabled = enabled;
    s->auto_scan_period_offset = offset <= 118U ? offset : 2U;
    s->auto_scan_next_ms = now;
    s->auto_scan_state = enabled ? AUTO_SCAN_WAITING : AUTO_SCAN_OFF;
}
static inline bool robot_auto_scan_step_locked(RobotState *s, uint32_t now)
{
    unsigned reason = !s->auto_scan_enabled ? AUTO_SCAN_OFF
        : s->imu_calibrating ? AUTO_SCAN_CALIBRATION
        : s->manual_override ? AUTO_SCAN_MANUAL
        : s->is_running ? AUTO_SCAN_MISSION
        : !s->motor_stopped || s->motion_busy ? AUTO_SCAN_MOVING
        : s->diagnostic_scan ? AUTO_SCAN_SCANNING
        : !s->application_ready || !s->ultrasonic_enabled || s->servo_pwm_status >= 2U ? AUTO_SCAN_NOT_READY
        : AUTO_SCAN_WAITING;
    s->auto_scan_state = reason;
    if (reason != AUTO_SCAN_WAITING || (int32_t)(now - s->auto_scan_next_ms) < 0)
        return false;
    /* Recenter and obtain a new forward median between sweeps. Invalid echoes
     * do not permanently suppress stationary diagnostic scans; after 1 second
     * of forward acquisition an invalid forward value may remain explicit. */
    if (s->scan_phase || (s->profile_timestamp_ms &&
        robot_sample_age_ms(now, s->profile_timestamp_ms) < 600U)) return false;
    if (!robot_scan_request_locked(s)) return false;
    s->auto_scan_next_ms = now + 1000U + 500U * s->auto_scan_period_offset;
    s->auto_scan_state = AUTO_SCAN_SCANNING;
    return true;
}
static inline bool robot_scan_owned(const RobotState *s, uint16_t sequence)
{
    return s->ultrasonic_enabled && !s->imu_calibrating && s->motor_stopped && !s->motion_busy &&
           s->scan_request_sequence == sequence &&
           ((s->diagnostic_scan && !s->is_running && !s->manual_override) ||
            (s->is_running && s->nav_state == NAV_SCAN));
}
#endif
