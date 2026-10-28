#ifndef ROBOT_NAVIGATION_H
#define ROBOT_NAVIGATION_H
#include "buddy4_kernel.h"
#include "motion_plan.h"
#include "robot_state.h"
#include <stdbool.h>
void robot_hardware_confirm(bool confirmed);
/* Called once after shared-state initialization. The configured robot's sonar
 * is enabled at boot; measurements and all movement remain unarmed/invalid. */
void robot_ultrasonic_startup(void);
bool robot_ultrasonic_begin(uint32_t now_us);
void robot_local_mission_start(void);
void robot_local_mission_stop(void);
void navigation_task(INT code, void *arg);
void safety_task(INT code, void *arg);
void line_barcode_task(INT code, void *arg);
void robot_motion_read(MotionRequest *out);
bool robot_navigation_commit_locked(const RobotState *snapshot, const MotionRequest *request,
                                    uint32_t now);
#endif
