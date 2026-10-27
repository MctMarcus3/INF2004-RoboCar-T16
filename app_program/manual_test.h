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
/* Every _locked function requires the RobotState mutex. No motor/SDK I/O here. */
#if ROBOT_MQTT_MANUAL_TEST
void robot_manual_enable_locked(RobotState *s, uint32_t now_ms);
void robot_manual_stop_locked(RobotState *s);
bool robot_manual_permitted_locked(const RobotState *s, uint32_t now_ms);
void robot_manual_request_locked(RobotState *s, uint32_t now_ms, MotionRequest *out);
bool robot_manual_receive(const uint8_t *payload, size_t size, uint32_t session, uint32_t now_ms);
#else
static inline void robot_manual_enable_locked(RobotState *s, uint32_t now)
{
    (void)s;
    (void)now;
}
static inline void robot_manual_stop_locked(RobotState *s)
{
    (void)s;
}
static inline bool robot_manual_permitted_locked(const RobotState *s, uint32_t now)
{
    (void)s;
    (void)now;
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
#endif
#endif
