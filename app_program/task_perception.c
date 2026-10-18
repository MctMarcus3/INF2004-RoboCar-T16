#include "task_perception.h"
#include "imu.h"
#include "robot_state.h"
#include "servo.h"
#include "ultrasonic.h"
#include <tk/tkernel.h>

#define OBSTACLE_DISTANCE_THRESHOLD_CM 15

void perception_task(INT stacd, void *exinf) {
  (void)stacd;
  (void)exinf;

  ultrasonic_init();
  servo_init();
  imu_init();

  while (1) {
    INT dist = ultrasonic_read_cm();
    INT pitch = 0, roll = 0;
    imu_read_angles(&pitch, &roll);

    RobotState *st = robot_state_get();
    if (dist > 0) {
      st->front_distance_cm = dist;
      st->obstacle_detected = (dist < OBSTACLE_DISTANCE_THRESHOLD_CM);
    } else {
      st->front_distance_cm = -1;
      st->obstacle_detected = FALSE;
    }

    st->imu_pitch = pitch;
    st->imu_roll = roll;

    tk_dly_tsk(50); /* 20 Hz cycle */
  }
}
