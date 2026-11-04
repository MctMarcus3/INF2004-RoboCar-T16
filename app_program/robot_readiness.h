#ifndef ROBOT_READINESS_H
#define ROBOT_READINESS_H
#include "robot_state.h"
#include "buddy4_data.h"
#include "manual_test.h"
#include "robot_time.h"
#include "line_follow_test.h"
#include "navigation_logic.h"
#include "robot_range_policy.h"
/* Each independent arming prerequisite occupies one bit. This diagnostic mask
 * reports facts; receiving it never grants local permission or moves motors. */
enum
{
    BLOCK_ASSESSMENT = 1U << 0,
    BLOCK_APPLICATION = 1U << 1,
    BLOCK_NETWORK = 1U << 2,
    BLOCK_IMU = 1U << 3,
    BLOCK_IMPACT = 1U << 4,
    BLOCK_ENCODER = 1U << 5,
    BLOCK_SONAR_GATE = 1U << 6,
    BLOCK_RANGE = 1U << 7,
    BLOCK_CLEARANCE = 1U << 8,
    BLOCK_MOVING = 1U << 9,
    BLOCK_CONTROL = 1U << 10,
    BLOCK_LINE = 1U << 11,
    BLOCK_MOTION = 1U << 12,
    BLOCK_SCAN = 1U << 13
};
static inline unsigned robot_start_blockers(const RobotState *s, const buddy4_snapshot_t *imu,
                                            uint32_t now)
{
    unsigned flags = ROBOT_MQTT_MANUAL_TEST ? 0U : BLOCK_ASSESSMENT;
    if (!s->application_ready)
    {
        flags |= BLOCK_APPLICATION;
    }
    if (!s->wifi_connected || !s->mqtt_connected)
    {
        flags |= BLOCK_NETWORK;
    }
    if (s->imu_calibrating || !(imu->flags & IMU_VALID) || !(imu->flags & IMU_CALIBRATED) ||
        robot_sample_age_ms(now, (uint32_t)(imu->timestamp_us / 1000U)) > 100U)
    {
        flags |= BLOCK_IMU;
    }
    if (imu->state & (1U << 5))
    {
        flags |= BLOCK_IMPACT;
    }
    if (!s->encoder_valid || !s->encoder_calibrated)
    {
        flags |= BLOCK_ENCODER;
    }
#if !ROBOT_LINE_FOLLOW_TEST
    if (!s->ultrasonic_enabled || s->servo_pwm_status >= 2U)
    {
        flags |= BLOCK_SONAR_GATE;
    }
#if ROBOT_MQTT_MANUAL_TEST
    if (!s->range_valid || robot_sample_age_ms(now, s->range_timestamp_ms) > 300U)
    {
        flags |= BLOCK_RANGE;
    }
    if (s->range_valid && s->front_distance_cm <= 25U)
    {
        flags |= BLOCK_CLEARANCE;
    }
#else
    ForwardRangeDecision range = robot_forward_range_decision(s, now);
    if (range == FORWARD_UNKNOWN) flags |= BLOCK_RANGE;
    if (range == FORWARD_OBSTACLE) flags |= BLOCK_CLEARANCE;
#endif
#endif
    if (!s->motor_stopped || s->motion_busy || s->is_running)
    {
        flags |= BLOCK_MOVING;
    }
    if (robot_sample_age_ms(now, s->motion_timestamp_ms) > 100U ||
        robot_sample_age_ms(now, s->navigation_timestamp_ms) > 100U)
    {
        flags |= BLOCK_CONTROL;
    }
    if (robot_sample_age_ms(now, s->line_timestamp_ms) > 100U
#if ROBOT_LINE_FOLLOW_TEST
        || s->line_state == LINE_LOST || s->line_state == LINE_UNKNOWN
#endif
    )
    {
        flags |= BLOCK_LINE;
    }
    if (s->motion_failed
#if ROBOT_LINE_FOLLOW_TEST
        || s->nav_state == NAV_LINE_TEST_DONE
#endif
    )
    {
        flags |= BLOCK_MOTION;
    }
    if (s->diagnostic_scan)
    {
        flags |= BLOCK_SCAN;
    }
    return flags;
}
#endif
