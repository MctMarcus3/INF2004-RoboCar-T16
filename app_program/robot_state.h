#ifndef APP_PROGRAM_ROBOT_STATE_H_
#define APP_PROGRAM_ROBOT_STATE_H_

#include "robot_actions.h"
#include "buddy4_kernel.h"

typedef enum {
  WIFI_PHASE_SCANNING = 0, /* Searching for SSID / beacon */
  WIFI_PHASE_JOINING,      /* Associating & WPA 4-way handshake */
  WIFI_PHASE_WAIT_DHCP,    /* Associated with AP! Waiting for router DHCP IP */
  WIFI_PHASE_CONNECTED,    /* IP received and link fully up */
  WIFI_PHASE_NO_SSID,      /* SSID not found (wrong channel or out of range) */
  WIFI_PHASE_BAD_AUTH,     /* Password rejected */
  WIFI_PHASE_FAILED        /* Association timeout / hardware failure */
} WifiPhase;

typedef struct {
  /* System & Link */
  volatile BOOL is_running;
  volatile BOOL manual_override;
  volatile BOOL wifi_connected;
  volatile BOOL mqtt_connected;
  volatile WifiPhase wifi_phase;
  volatile UW wifi_elapsed_sec;
  char ip_addr[16];

  /* Navigation & Line */
  volatile RobotAction current_action;
  char last_barcode[8];
  volatile UB line_left;
  volatile UB line_right;

  /* Sensors & Perception */
  volatile INT front_distance_cm;
  volatile BOOL obstacle_detected;
  volatile INT height_mm;
  volatile INT imu_pitch;
  volatile INT imu_roll;

  /* Motor Parameters */
  INT base_speed;
  INT kp_gain;
  INT kd_gain;
} RobotState;

BOOL robot_state_init(void);
void robot_state_lock(void);
void robot_state_unlock(void);
RobotState *robot_state_get(void);

#endif /* APP_PROGRAM_ROBOT_STATE_H_ */
