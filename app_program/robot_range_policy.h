#ifndef ROBOT_RANGE_POLICY_H
#define ROBOT_RANGE_POLICY_H

#include "robot_state.h"
#include "robot_time.h"
#include "ultrasonic.h"
#include "navigation_logic.h"

typedef enum
{
    FORWARD_UNKNOWN = 0,
    FORWARD_CLEAR,
    FORWARD_OBSTACLE,
    FORWARD_NO_ECHO
} ForwardRangeDecision;

static inline ForwardRangeDecision robot_forward_range_decision(
    const RobotState *s, uint32_t now_ms)
{
    /* Only use current forward measurements with working servo PWM. */
    if (!s->ultrasonic_enabled ||
        s->scan_phase != 0U ||
        s->servo_pwm_status != 1U)
    {
        return FORWARD_UNKNOWN;
    }

    /* A close echo observed during a mission survives subsequent no echoes. */
    if (s->is_running && s->forward_obstacle_latched)
    {
        return FORWARD_OBSTACLE;
    }
    if (robot_sample_age_ms(now_ms, s->forward_acquisition_ms) > 300U)
    {
        return FORWARD_UNKNOWN;
    }

    switch (s->forward_range_status)
    {
    case RANGE_VALID:
        if (s->forward_sample_cm == 0U ||
            s->forward_sample_cm > 400U)
        {
            return FORWARD_UNKNOWN;
        }
        return s->forward_sample_cm <= 25U
                   ? FORWARD_OBSTACLE
                   : FORWARD_CLEAR;

    case RANGE_NO_ECHO:
        return FORWARD_NO_ECHO;

    case RANGE_BAD_ECHO:
    case RANGE_UNAVAILABLE:
    default:
        return FORWARD_UNKNOWN;
    }
}

/* Only line following/startup uses no-echo permission. Manoeuvres stay strict. */
static inline bool robot_forward_follow_context(const RobotState *s)
{
    return !s->manual_override &&
           (s->nav_state == NAV_DISARMED || s->nav_state == NAV_READY ||
            s->nav_state == NAV_FOLLOW);
}

static inline bool robot_forward_follow_permitted(const RobotState *s, uint32_t now_ms)
{
    ForwardRangeDecision decision = robot_forward_range_decision(s, now_ms);
    return decision == FORWARD_CLEAR || decision == FORWARD_NO_ECHO;
}

/* Shared by the initial motor check and its live, mutex-protected recheck. */
static inline bool robot_range_motion_permitted(const RobotState *s, uint32_t now_ms,
                                               unsigned mode, bool manual)
{
    if (!manual && s->is_running && s->nav_state == NAV_FOLLOW && mode == MOTION_SPEED)
    {
        return robot_forward_follow_permitted(s, now_ms);
    }
    return s->ultrasonic_enabled && s->servo_pwm_status < 2U && s->range_valid &&
           robot_sample_age_ms(now_ms, s->range_timestamp_ms) <= 300U &&
           s->front_distance_cm > (mode == MOTION_TURN ? 15U : 25U);
}

#endif
