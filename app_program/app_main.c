#include <tk/tkernel.h>
#include <tm/tmonitor.h>

#include "robot_state.h"
#include "task_display.h"
#include "task_motion.h"
#include "task_perception.h"
#include "task_telemetry.h"

EXPORT INT usermain(void) {
  /* 1. Initialize global state variables */
  robot_state_init();

  /* 2. Motion Controller Task (Priority 8, 1 KB Stack) */
  T_CTSK c_motion = {.tskatr = TA_HLNG | TA_RNG3,
                     .task = robocar_motion_task,
                     .itskpri = 8,
                     .stksz = 1024};
  ID t_motion = tk_cre_tsk(&c_motion);
  if (t_motion > 0)
    tk_sta_tsk(t_motion, 0);

  /* 3. Perception Task: Ultrasonic, IMU, Servos (Priority 9, 1 KB Stack) */
  T_CTSK c_percep = {.tskatr = TA_HLNG | TA_RNG3,
                     .task = perception_task,
                     .itskpri = 9,
                     .stksz = 1024};
  ID t_percep = tk_cre_tsk(&c_percep);
  if (t_percep > 0)
    tk_sta_tsk(t_percep, 0);

  /* 4. Display Task: 1.3" OLED (Priority 10, 2 KB Stack) */
  T_CTSK c_disp = {.tskatr = TA_HLNG | TA_RNG3,
                   .task = display_task,
                   .itskpri = 10,
                   .stksz = 2048};
  ID t_disp = tk_cre_tsk(&c_disp);
  if (t_disp > 0)
    tk_sta_tsk(t_disp, 0);

  /* 5. Telemetry & MQTT Task (Priority 11, 2 KB Stack) */
  T_CTSK c_telem = {.tskatr = TA_HLNG | TA_RNG3,
                    .task = telemetry_mqtt_task,
                    .itskpri = 11,
                    .stksz = 2048};
  ID t_telem = tk_cre_tsk(&c_telem);
  if (t_telem > 0)
    tk_sta_tsk(t_telem, 0);

  /* Yield usermain to the scheduler */
  while (1) {
    tk_dly_tsk(1000);
  }

  return 0;
}
