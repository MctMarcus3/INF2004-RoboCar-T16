#include "manual_test.h"
#if ROBOT_MQTT_MANUAL_TEST
#include "navigation_logic.h"
#include "robot_time.h"
#include <string.h>
/* Full-range wrapping timing/sequence counters; only one mutex-protected owner.
 * MQTT selects a fixed bench direction; wheel speeds are set here. */
static struct
{
    uint32_t deadline_ms, stopped_ms, arm_issued_ms;
    uint16_t last_sequence, request_sequence;
    unsigned int received : 1;
    unsigned int armed : 1;
    unsigned int stopped : 1;
    unsigned int direction : 3;
    unsigned int blocked_result : 4;
} control;
static uint32_t bits(const uint8_t *p, unsigned start, unsigned count)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < count; ++i)
    {
        value |= ((uint32_t)(p[(start + i) / 8] >> ((start + i) % 8)) & 1U) << i;
    }
    return value;
}
static RobotManualStop health_fault(const RobotState *s, uint32_t now)
{
    if (s->manual_local_stop_held) return MANUAL_STOP_GP21;
    if (!s->wifi_connected) return MANUAL_STOP_WIFI;
    if (!s->mqtt_connected) return MANUAL_STOP_BROKER;
    if (!s->encoder_valid || !s->encoder_calibrated) return MANUAL_STOP_ENCODER;
    if (!s->ultrasonic_enabled) return MANUAL_STOP_SONAR_DISABLED;
    if (s->motion_failed) return MANUAL_STOP_MOTION;
    if (s->servo_hold_active || s->diagnostic_scan) return MANUAL_STOP_SCAN;
    if (s->servo_pwm_status > 1U) return MANUAL_STOP_SERVO;
    if (s->imu_calibrating) return MANUAL_STOP_IMU;
    if (robot_sample_age_ms(now, s->motion_timestamp_ms) > 100U ||
        robot_sample_age_ms(now, s->navigation_timestamp_ms) > 100U)
        return MANUAL_STOP_TASK_STALE;
    return s->application_ready ? MANUAL_STOP_NONE : MANUAL_STOP_INTERLOCK;
}
static RobotManualStop movement_fault(const RobotState *s, uint32_t now, unsigned direction)
{
    if (direction <= MANUAL_HOLD) return MANUAL_STOP_NONE;
    if (s->scan_phase) return MANUAL_STOP_SCAN;
    if (!s->range_valid) return MANUAL_STOP_RANGE_INVALID;
    if (s->range_provisional && (direction != control.direction ||
        (direction != MANUAL_LEFT && direction != MANUAL_RIGHT)))
        return MANUAL_STOP_RANGE_INVALID;
    if (robot_sample_age_ms(now, s->range_timestamp_ms) >
        (s->range_provisional ? MANUAL_PROVISIONAL_RANGE_MS : 300U))
        return MANUAL_STOP_RANGE_STALE;
    if (direction != MANUAL_BACKWARD && s->front_distance_cm <= MANUAL_CLOSE_STOP_CM)
        return MANUAL_STOP_CLOSE;
    return MANUAL_STOP_NONE;
}
static RobotManualResult fault_result(RobotManualStop reason)
{
    switch (reason)
    {
        case MANUAL_STOP_NONE: return MANUAL_RESULT_ACCEPTED;
        case MANUAL_STOP_GP21: return MANUAL_RESULT_LOCAL_STOP;
        case MANUAL_STOP_WIFI: return MANUAL_RESULT_WIFI_LOST;
        case MANUAL_STOP_BROKER: return MANUAL_RESULT_BROKER_LOST;
        case MANUAL_STOP_WATCHDOG: return MANUAL_RESULT_PERMISSION_EXPIRED;
        case MANUAL_STOP_CLOSE: return MANUAL_RESULT_CLOSE_RANGE;
        default: return MANUAL_RESULT_SENSOR_UNHEALTHY;
    }
}
static RobotManualResult reject(RobotManualResult result, const uint8_t *p, size_t size)
{
    if (p && size == MANUAL_COMMAND_BYTES)
    {
        robot_state_lock();
        RobotState *s = robot_state_get();
        s->manual_result = result;
        s->manual_result_sequence = (uint16_t)bits(p, 37, 16);
        s->manual_result_valid = 1;
        robot_state_unlock();
    }
    return result;
}
void robot_manual_stop_locked(RobotState *s, uint32_t now)
{
    ++s->control_epoch;
    control.armed = control.received = 0;
    control.stopped = 1;
    control.stopped_ms = now;
    control.direction = MANUAL_HOLD;
    control.blocked_result = MANUAL_RESULT_ACCEPTED;
    s->is_running = s->manual_override = 0;
    s->safety_stop = 1;
    s->nav_state = NAV_DISARMED;
    s->current_action = ACT_STOP;
}
void robot_manual_fault_stop_locked(RobotState *s, uint32_t now, RobotManualStop reason)
{
    if (control.armed)
    {
        s->manual_stop_reason = reason;
        s->manual_stop_ms = now;
        s->manual_result_valid = 1;
        s->manual_result_sequence = control.last_sequence;
        s->manual_result = fault_result(reason);
    }
    robot_manual_stop_locked(s, now);
}
void robot_manual_safety_stop_locked(RobotState *s, uint32_t now)
{
    RobotManualStop reason = health_fault(s, now);
    robot_manual_fault_stop_locked(s, now, reason ? reason : MANUAL_STOP_INTERLOCK);
}
void robot_manual_enable_locked(RobotState *s, uint32_t now)
{
    robot_manual_stop_locked(s, now);
    /* A new physical permission must not reuse a previous window/session's
     * sequence-zero ACK before its new ARM reaches this parser. */
    s->manual_result_valid = 0;
    if (!s->motor_stopped || health_fault(s, now))
    {
        return;
    }
    s->manual_override = 1;
    s->safety_stop = 0;
    s->nav_state = MANUAL_READY;
    control.deadline_ms = now + 15000U; /* local permission expires without ARM */
}
bool robot_manual_permitted_locked(const RobotState *s, uint32_t now)
{
    return s->manual_override && !s->is_running && !s->safety_stop && control.armed &&
           (int32_t)(control.deadline_ms - now) > 0 && !health_fault(s, now) &&
           !movement_fault(s, now, control.direction);
}
static void manual_targets(unsigned direction, int *left, int *right)
{
    if (direction <= MANUAL_HOLD)
        *left = *right = 0;
    else if (direction == MANUAL_LEFT || direction == MANUAL_RIGHT)
    {
        *left = direction == MANUAL_LEFT ? MANUAL_TURN_SPEED_DCMS : -MANUAL_TURN_SPEED_DCMS;
        *right = -*left;
    }
    else
        *left = *right = direction == MANUAL_BACKWARD ? -MANUAL_STRAIGHT_SPEED_DCMS : MANUAL_STRAIGHT_SPEED_DCMS;
}
bool robot_manual_targets_permitted_locked(const RobotState *s, uint32_t now, int left, int right)
{
    int requested_left, requested_right;
    manual_targets(control.direction, &requested_left, &requested_right);
    return robot_manual_permitted_locked(s, now) && left == requested_left && right == requested_right;
}
RobotManualResult robot_manual_receive_checked(const uint8_t *p, size_t size, uint32_t session,
                                              uint32_t now, bool imu_ready)
{
    if (!p || size != MANUAL_COMMAND_BYTES || (p[10] & 0xe0U) || bits(p, 0, 2) != 3U ||
        bits(p, 2, 3) > MANUAL_RIGHT)
    {
        return reject(MANUAL_RESULT_MALFORMED, p, size);
    }
    if (!session || bits(p, 5, 32) != session)
    {
        return reject(MANUAL_RESULT_WRONG_SESSION, p, size);
    }
    unsigned direction = bits(p, 2, 3);
    uint32_t issued = bits(p, 53, 32);
    int32_t age = (int32_t)(now - issued);
    if (age < -(int32_t)MANUAL_CLOCK_SKEW_MS ||
        age >= (int32_t)(direction == MANUAL_STOP ? 601U : MANUAL_LEASE_MS))
    {
        return reject(MANUAL_RESULT_STALE_COMMAND, p, size);
    }
    uint16_t sequence = (uint16_t)bits(p, 37, 16);
    robot_state_lock();
    RobotState *s = robot_state_get();
    uint16_t delta = (uint16_t)(sequence - control.last_sequence);
    RobotManualResult result = MANUAL_RESULT_ACCEPTED;
    if (s->is_running)
    {
        result = MANUAL_RESULT_NO_PERMISSION;
    }
    else if (!s->manual_override)
    {
        if (direction != MANUAL_ARM)
            result = direction == MANUAL_STOP ? MANUAL_RESULT_ACCEPTED : MANUAL_RESULT_ARM_REQUIRED;
        else if (!imu_ready || health_fault(s, now) || robot_sample_age_ms(now, s->line_timestamp_ms) > 100U)
            result = imu_ready ? MANUAL_RESULT_SENSOR_UNHEALTHY : MANUAL_RESULT_NO_PERMISSION;
        else if (s->nav_state != NAV_DISARMED || !s->motor_stopped || s->motion_busy)
            result = MANUAL_RESULT_ROBOT_MOVING;
        else if (control.stopped &&
                 (uint32_t)(now - control.stopped_ms) < MANUAL_LEASE_MS + MANUAL_CLOCK_SKEW_MS)
            result = MANUAL_RESULT_SAFETY_HOLD;
        else
        {
            ++s->control_epoch;
            s->manual_override = 1;
            s->safety_stop = 0;
        }
    }
    else if (control.received && (!delta || delta >= 32768U))
    {
        result = MANUAL_RESULT_REPLAY;
    }
    else if (direction != MANUAL_STOP)
    {
        if (s->safety_stop)
        {
            result = MANUAL_RESULT_SAFETY_HOLD;
        }
        else if (health_fault(s, now))
        {
            result = MANUAL_RESULT_SENSOR_UNHEALTHY;
        }
        else if ((int32_t)(control.deadline_ms - now) <= 0)
        {
            result = MANUAL_RESULT_PERMISSION_EXPIRED;
        }
        else if (!control.armed && direction != MANUAL_ARM)
        {
            result = MANUAL_RESULT_ARM_REQUIRED;
        }
        else if (!control.armed && !s->motor_stopped)
        {
            result = MANUAL_RESULT_ROBOT_MOVING;
        }
        else if (control.armed && direction != MANUAL_ARM && (int32_t)(issued - control.arm_issued_ms) < 0)
        {
            result = MANUAL_RESULT_STALE_COMMAND;
        }
        else
        {
            RobotManualStop reason = movement_fault(s, now, direction);
            result = direction > MANUAL_HOLD && control.blocked_result ?
                (RobotManualResult)control.blocked_result : fault_result(reason);
            /* A live motion stop requires explicit re-arming. An unsafe
             * request made from rest leaves the existing zero target. */
            if (result != MANUAL_RESULT_ACCEPTED && control.direction > MANUAL_HOLD)
                robot_manual_fault_stop_locked(s, now, reason ? reason : MANUAL_STOP_INTERLOCK);
            else if (result != MANUAL_RESULT_ACCEPTED)
                control.blocked_result = result; /* require a zero command before another attempt */
        }
    }
    if (result == MANUAL_RESULT_ACCEPTED)
    {
        control.last_sequence = sequence;
        control.received = 1;
        if (direction == MANUAL_STOP)
        {
            robot_manual_stop_locked(s, now);
        }
        else
        {
            control.armed = 1;
            if (direction == MANUAL_ARM)
            {
                control.arm_issued_ms = issued;
                s->manual_stop_reason = MANUAL_STOP_NONE;
            }
            if (direction <= MANUAL_HOLD) control.blocked_result = MANUAL_RESULT_ACCEPTED;
            control.direction = direction == MANUAL_ARM ? MANUAL_HOLD : direction;
            /* A slightly ahead sender clock cannot extend the watchdog. */
            control.deadline_ms = (age < 0 ? now : issued) + MANUAL_LEASE_MS;
        }
    }
    /* A queued movement retry cannot erase the reason the robot disarmed. */
    if (result != MANUAL_RESULT_ARM_REQUIRED || s->manual_override || !s->manual_result_valid)
    {
        s->manual_result = result;
        s->manual_result_sequence = sequence;
        s->manual_result_valid = 1;
    }
    robot_state_unlock();
    return result;
}
RobotManualResult robot_manual_receive_result(const uint8_t *p, size_t size, uint32_t session,
                                              uint32_t now)
{
    return robot_manual_receive_checked(p, size, session, now, false);
}
bool robot_manual_receive(const uint8_t *p, size_t size, uint32_t session, uint32_t now)
{
    return robot_manual_receive_result(p, size, session, now) == MANUAL_RESULT_ACCEPTED;
}
void robot_manual_request_locked(RobotState *s, uint32_t now, MotionRequest *out)
{
    memset(out, 0, sizeof(*out));
    out->sequence = ++control.request_sequence;
    if (health_fault(s, now) || s->safety_stop)
    {
        robot_manual_safety_stop_locked(s, now);
        return;
    }
    if ((int32_t)(control.deadline_ms - now) <= 0)
    {
        robot_manual_fault_stop_locked(s, now, MANUAL_STOP_WATCHDOG);
        return;
    }
    RobotManualStop movement = movement_fault(s, now, control.direction);
    if (movement)
    {
        robot_manual_fault_stop_locked(s, now, movement);
        return;
    }
    s->nav_state = control.armed ? MANUAL_ARMED : MANUAL_READY;
    s->current_action = ACT_STOP;
    if (!control.armed || control.direction <= MANUAL_HOLD)
    {
        return;
    }
    s->nav_state = MANUAL_DRIVING;
    out->mode = MOTION_SPEED;
    int left, right;
    manual_targets(control.direction, &left, &right);
    out->left_dcms = left;
    out->right_dcms = right;
}
#endif
