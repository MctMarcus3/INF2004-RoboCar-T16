#ifndef ROBOCAR_MOTION_PLAN_H
#define ROBOCAR_MOTION_PLAN_H
#include <stdbool.h>
#include <stdint.h>
enum
{
    MOTION_STOP,
    MOTION_SPEED,
    MOTION_DISTANCE,
    MOTION_TURN
};
typedef struct
{
    uint16_t sequence;
    unsigned int mode : 2;
    signed int left_dcms : 11;
    signed int right_dcms : 11;
    signed int distance_mm : 17;  /* +/-60000 */
    signed int angle_ddeg : 13;   /* +/-3600 */
    unsigned int speed_dcms : 10; /* 1..1000 */
} MotionRequest;
typedef struct
{
    int32_t left_start_mm, right_start_mm;
    uint32_t started_ms;
    uint32_t blocked_since_ms;
    uint16_t sequence;
    unsigned int active : 1;
    unsigned int failed : 1;
    unsigned int paused : 1;
} MotionPlan;
/* Positive turn angle is left (left wheel backwards, right forwards).
 * Fixed track width is a calibration parameter, not an accuracy claim. */
bool motion_request_valid(const MotionRequest *request);
void motion_plan_update(MotionPlan *plan, const MotionRequest *request, int32_t left_mm,
                        int32_t right_mm, uint32_t now_ms, bool permitted, uint16_t track_width_mm,
                        int16_t *left_dcms, int16_t *right_dcms);
#endif
