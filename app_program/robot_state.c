#include "robot_state.h"

static RobotState g_state;
static ID state_mutex;

BOOL robot_state_init(void) {
  T_CMTX spec = {0};
  spec.mtxatr = TA_INHERIT;
  state_mutex = tk_cre_mtx(&spec);
  if (state_mutex <= 0) return FALSE;
  g_state.is_running = FALSE;
  g_state.manual_override = FALSE;
  g_state.wifi_connected = FALSE;
  g_state.mqtt_connected = FALSE;
  g_state.ip_addr[0] = '\0';

  g_state.current_action = ACT_STOP;
  g_state.last_barcode[0] = 'N';
  g_state.last_barcode[1] = 'O';
  g_state.last_barcode[2] = 'N';
  g_state.last_barcode[3] = 'E';
  g_state.last_barcode[4] = '\0';
  g_state.line_left = 0;
  g_state.line_right = 0;

  g_state.front_distance_cm = 999;
  g_state.obstacle_detected = FALSE;
  g_state.height_mm = 0;
  g_state.imu_pitch = 0;
  g_state.imu_roll = 0;

  g_state.base_speed = 32;
  g_state.kp_gain = 14;
  g_state.kd_gain = 10;
  return TRUE;
}

/* Task context only. Never hold this lock across I/O or delays. */
void robot_state_lock(void) { (void)tk_loc_mtx(state_mutex, TMO_FEVR); }
void robot_state_unlock(void) { (void)tk_unl_mtx(state_mutex); }
RobotState *robot_state_get(void) { return &g_state; }
