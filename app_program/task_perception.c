#include "task_perception.h"
#include "robot_state.h"
#include "servo.h"
#include "ultrasonic.h"
#include "buddy4_kernel.h"
#include "robot_shared.h"

#define OBSTACLE_DISTANCE_THRESHOLD_CM 15

void perception_task(INT stacd, void *exinf) {
  (void)stacd;
  (void)exinf;

#if ROBOT_ULTRASONIC_ENABLED
  ultrasonic_init();
#endif
  servo_init();

  while (1) {
    INT dist = -1;
#if ROBOT_ULTRASONIC_ENABLED
    dist = ultrasonic_read_cm();
#endif

    (void)robot_shared_update_fault(FAULT_NO_ECHO, ROBOT_ULTRASONIC_ENABLED && dist <= 0);
    robot_state_lock();
    RobotState *st = robot_state_get();
    if (dist > 0) {
      st->front_distance_cm = dist;
      st->obstacle_detected = (dist < OBSTACLE_DISTANCE_THRESHOLD_CM);
    } else {
      st->front_distance_cm = 0;
      st->obstacle_detected = FALSE;
    }

    robot_state_unlock();

    tk_dly_tsk(50); /* 20 Hz cycle */
  }
}
