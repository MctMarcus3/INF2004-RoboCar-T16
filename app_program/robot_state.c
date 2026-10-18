#include "robot_state.h"

static RobotState g_state;

void robot_state_init(void) {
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
}

/* Stubs kept for API compatibility: 32-bit aligned reads/writes are atomic in
 * ARMv6-M */
void robot_state_lock(void) {}
void robot_state_unlock(void) {}

RobotState *robot_state_get(void) { return &g_state; }
