#ifndef ROBOT_MANUAL_TEST_H
#define ROBOT_MANUAL_TEST_H
#include "robot_state.h"
#include "motion_plan.h"
#include <stddef.h>
#ifndef ROBOT_MQTT_MANUAL_TEST
#define ROBOT_MQTT_MANUAL_TEST 0
#endif
#define MANUAL_COMMAND_BYTES 11U
#define MANUAL_READY 9U
#define MANUAL_ARMED 10U
#define MANUAL_DRIVING 11U
#define MANUAL_LEASE_MS 500U
#define MANUAL_CLOCK_SKEW_MS 20U
#define MANUAL_STRAIGHT_SPEED_DCMS 100
#define MANUAL_TURN_SPEED_DCMS 60
#define MANUAL_STRAIGHT_PWM_LIMIT_PERCENT 35
#define MANUAL_TURN_PWM_LIMIT_PERCENT 30
#define MANUAL_CLOSE_STOP_CM 15U
#define MANUAL_PROVISIONAL_RANGE_MS 200U
#define MANUAL_START_KP 5000 /* 5 percent duty per cm/s of error at rest */
enum
{
    MANUAL_STOP,
    MANUAL_ARM,
    MANUAL_HOLD,
    MANUAL_FORWARD,
    MANUAL_BACKWARD,
    MANUAL_LEFT,
    MANUAL_RIGHT
};
/* Four bits cover command results and robot-side stops. Rejections never renew the lease. */
typedef enum
{
    MANUAL_RESULT_ACCEPTED,
    MANUAL_RESULT_MALFORMED,
    MANUAL_RESULT_WRONG_SESSION,
    MANUAL_RESULT_STALE_COMMAND,
    MANUAL_RESULT_NO_PERMISSION,
    MANUAL_RESULT_REPLAY,
    MANUAL_RESULT_SAFETY_HOLD,
    MANUAL_RESULT_SENSOR_UNHEALTHY,
    MANUAL_RESULT_PERMISSION_EXPIRED,
    MANUAL_RESULT_ARM_REQUIRED,
    MANUAL_RESULT_ROBOT_MOVING,
    MANUAL_RESULT_ASSESSMENT,
    MANUAL_RESULT_WIFI_LOST,
    MANUAL_RESULT_BROKER_LOST,
    MANUAL_RESULT_LOCAL_STOP,
    MANUAL_RESULT_CLOSE_RANGE
} RobotManualResult;
typedef enum
{
    MANUAL_STOP_NONE, MANUAL_STOP_GP21, MANUAL_STOP_WIFI, MANUAL_STOP_BROKER,
    MANUAL_STOP_WATCHDOG, MANUAL_STOP_RANGE_INVALID, MANUAL_STOP_RANGE_STALE,
    MANUAL_STOP_CLOSE, MANUAL_STOP_SCAN, MANUAL_STOP_MOTION, MANUAL_STOP_ENCODER,
    MANUAL_STOP_TASK_STALE, MANUAL_STOP_IMU, MANUAL_STOP_SONAR_DISABLED,
    MANUAL_STOP_SERVO, MANUAL_STOP_INTERLOCK
} RobotManualStop;
/* Every _locked function requires the RobotState mutex. No motor/SDK I/O here. */
#if ROBOT_MQTT_MANUAL_TEST
void robot_manual_enable_locked(RobotState *s, uint32_t now_ms);
void robot_manual_stop_locked(RobotState *s, uint32_t now_ms);
void robot_manual_safety_stop_locked(RobotState *s, uint32_t now_ms);
void robot_manual_fault_stop_locked(RobotState *s, uint32_t now_ms, RobotManualStop reason);
bool robot_manual_permitted_locked(const RobotState *s, uint32_t now_ms);
bool robot_manual_targets_permitted_locked(const RobotState *s, uint32_t now_ms, int left, int right);
void robot_manual_request_locked(RobotState *s, uint32_t now_ms, MotionRequest *out);
bool robot_manual_receive(const uint8_t *payload, size_t size, uint32_t session, uint32_t now_ms);
RobotManualResult robot_manual_receive_result(const uint8_t *payload, size_t size, uint32_t session,
                                              uint32_t now_ms);
RobotManualResult robot_manual_receive_checked(const uint8_t *payload, size_t size, uint32_t session,
                                              uint32_t now_ms, bool imu_ready);
#else
static inline void robot_manual_enable_locked(RobotState *s, uint32_t now)
{
    (void)s;
    (void)now;
}
static inline void robot_manual_stop_locked(RobotState *s, uint32_t now)
{
    (void)s;
    (void)now;
}
static inline void robot_manual_safety_stop_locked(RobotState *s, uint32_t now)
{
    robot_manual_stop_locked(s, now);
}
static inline void robot_manual_fault_stop_locked(RobotState *s, uint32_t now, RobotManualStop reason)
{
    (void)reason;
    robot_manual_safety_stop_locked(s, now);
}
static inline bool robot_manual_permitted_locked(const RobotState *s, uint32_t now)
{
    (void)s;
    (void)now;
    return false;
}
static inline bool robot_manual_targets_permitted_locked(const RobotState *s, uint32_t now, int left, int right)
{
    (void)s;
    (void)now;
    (void)left;
    (void)right;
    return false;
}
static inline void robot_manual_request_locked(RobotState *s, uint32_t now, MotionRequest *out)
{
    (void)s;
    (void)now;
    (void)out;
}
static inline bool robot_manual_receive(const uint8_t *p, size_t size, uint32_t session,
                                        uint32_t now)
{
    (void)p;
    (void)size;
    (void)session;
    (void)now;
    return false;
}
static inline RobotManualResult robot_manual_receive_result(const uint8_t *p, size_t size,
                                                            uint32_t session, uint32_t now)
{
    (void)p;
    (void)size;
    (void)session;
    (void)now;
    return MANUAL_RESULT_ASSESSMENT;
}
#endif
#endif
