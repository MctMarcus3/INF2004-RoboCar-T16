#include "manual_test.h"
#if ROBOT_MQTT_MANUAL_TEST
#include "navigation_logic.h"
#include "robot_time.h"
#include <string.h>
/* Full-range wrapping timing/sequence counters; only one mutex-protected owner.
 * Speeds are fixed +/-50 deci-cm/s = +/-5 cm/s, not arbitrary PWM from MQTT. */
static struct
{
    uint32_t deadline_ms;
    uint16_t last_sequence, request_sequence;
    unsigned int received : 1;
    unsigned int armed : 1;
    unsigned int direction : 3;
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
static bool healthy(const RobotState *s, uint32_t now)
{
    return s->application_ready && s->wifi_connected && s->mqtt_connected && s->encoder_valid &&
           s->encoder_calibrated && s->ultrasonic_enabled && s->range_valid &&
           s->front_distance_cm > 25U && !s->motion_failed && !s->diagnostic_scan &&
           s->servo_pwm_status <= 1U &&
           !s->imu_calibrating && robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U &&
           robot_sample_age_ms(now, s->motion_timestamp_ms) <= 100U &&
           robot_sample_age_ms(now, s->navigation_timestamp_ms) <= 100U;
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
void robot_manual_stop_locked(RobotState *s)
{
    ++s->control_epoch;
    control.armed = control.received = 0;
    control.direction = MANUAL_HOLD;
    s->is_running = s->manual_override = 0;
    s->safety_stop = 1;
    s->nav_state = NAV_DISARMED;
    s->current_action = ACT_STOP;
}
void robot_manual_enable_locked(RobotState *s, uint32_t now)
{
    robot_manual_stop_locked(s);
    /* A new physical permission must not reuse a previous window/session's
     * sequence-zero ACK before its new ARM reaches this parser. */
    s->manual_result_valid = 0;
    if (!s->motor_stopped || !healthy(s, now))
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
           (int32_t)(control.deadline_ms - now) > 0 && healthy(s, now);
}
RobotManualResult robot_manual_receive_result(const uint8_t *p, size_t size, uint32_t session,
                                              uint32_t now)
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
    if ((uint32_t)(now - bits(p, 53, 32)) > 600U)
    {
        return reject(MANUAL_RESULT_STALE_COMMAND, p, size);
    }
    unsigned direction = bits(p, 2, 3);
    uint32_t issued = bits(p, 53, 32);
    uint16_t sequence = (uint16_t)bits(p, 37, 16);
    robot_state_lock();
    RobotState *s = robot_state_get();
    uint16_t delta = (uint16_t)(sequence - control.last_sequence);
    RobotManualResult result = MANUAL_RESULT_ACCEPTED;
    if (!s->manual_override || s->is_running)
    {
        result = MANUAL_RESULT_NO_PERMISSION;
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
        else if (!healthy(s, now))
        {
            result = MANUAL_RESULT_SENSOR_UNHEALTHY;
        }
        else if ((uint32_t)(now - issued) >= MANUAL_LEASE_MS)
        {
            result = MANUAL_RESULT_STALE_COMMAND;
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
    }
    if (result == MANUAL_RESULT_ACCEPTED)
    {
        control.last_sequence = sequence;
        control.received = 1;
        if (direction == MANUAL_STOP)
        {
            robot_manual_stop_locked(s);
        }
        else
        {
            control.armed = 1;
            control.direction = direction == MANUAL_ARM ? MANUAL_HOLD : direction;
            control.deadline_ms = issued + MANUAL_LEASE_MS;
        }
    }
    s->manual_result = result;
    s->manual_result_sequence = sequence;
    s->manual_result_valid = 1;
    robot_state_unlock();
    return result;
}
bool robot_manual_receive(const uint8_t *p, size_t size, uint32_t session, uint32_t now)
{
    return robot_manual_receive_result(p, size, session, now) == MANUAL_RESULT_ACCEPTED;
}
void robot_manual_request_locked(RobotState *s, uint32_t now, MotionRequest *out)
{
    memset(out, 0, sizeof(*out));
    out->sequence = ++control.request_sequence;
    if ((int32_t)(control.deadline_ms - now) <= 0 || !healthy(s, now) || s->safety_stop)
    {
        robot_manual_stop_locked(s);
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
    out->left_dcms =
        control.direction == MANUAL_BACKWARD || control.direction == MANUAL_LEFT ? -50 : 50;
    out->right_dcms =
        control.direction == MANUAL_BACKWARD || control.direction == MANUAL_RIGHT ? -50 : 50;
}
#endif
