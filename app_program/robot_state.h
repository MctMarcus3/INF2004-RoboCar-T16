#ifndef APP_PROGRAM_ROBOT_STATE_H_
#define APP_PROGRAM_ROBOT_STATE_H_

#include "robot_actions.h"
#include "buddy4_kernel.h"
#include <stdint.h>
#include "robot_values.h"

typedef enum {
  WIFI_PHASE_SCANNING = 0, /* Searching for SSID / beacon */
  WIFI_PHASE_JOINING,      /* Associating & WPA 4-way handshake */
  WIFI_PHASE_WAIT_DHCP,    /* Associated with AP! Waiting for router DHCP IP */
  WIFI_PHASE_CONNECTED,    /* IP received and link fully up */
  WIFI_PHASE_NO_SSID,      /* SSID not found (wrong channel or out of range) */
  WIFI_PHASE_BAD_AUTH,     /* Password rejected */
  WIFI_PHASE_FAILED        /* Association timeout / hardware failure */
} WifiPhase;

typedef enum {
  OFFLINE_STOP_NONE, OFFLINE_STOP_TIME, OFFLINE_STOP_ENCODER,
  OFFLINE_STOP_STALL, OFFLINE_STOP_OBSTACLE, OFFLINE_STOP_IMU, OFFLINE_STOP_ACTION
} OfflineStopReason;

typedef struct {
  /* System & Link */
  unsigned int is_running : 1;
  unsigned int manual_override : 1;
  unsigned int wifi_connected : 1;
  unsigned int mqtt_connected : 1;
  WifiPhase wifi_phase : 3;
  unsigned int wifi_elapsed_sec : 23; /* 32-bit ms timer / 1000 */
  uint32_t ip_addr; /* IPv4 in network numeric order, zero means unavailable */

  /* Navigation & Line */
  RobotAction current_action : 3;
  unsigned int last_barcode : 6;
  unsigned int line_left : 1;
  unsigned int line_right : 1;

  /* Sensors & Perception */
  unsigned int front_distance_cm : 9; /* 0 invalid, 1..400 cm */
  unsigned int obstacle_detected : 1;
  unsigned int encoder_calibrated : 1;
  unsigned int encoder_valid : 1;
  unsigned int offline_phase : 2; /* wait, delay, run, done */
  OfflineStopReason offline_stop_reason : 3;
  unsigned int offline_delay_seconds : 3; /* 0..7, saturating display */
  unsigned int offline_delay_resets : 4; /* 0..15, saturating */
  OfflineStopReason offline_delay_reset_reason : 3;
  signed int left_speed_dcms : 11; /* +/-1000, 0.1 cm/s */
  signed int right_speed_dcms : 11;
  signed int left_target_dcms : 11;
  signed int right_target_dcms : 11;
  signed int left_pwm : 8; /* -100..100; sign is direction */
  signed int right_pwm : 8;
  uint32_t left_encoder_count, right_encoder_count; /* modulo 2^32 */
  uint16_t left_encoder_invalid, right_encoder_invalid; /* saturating */

  /* Motor Parameters */
  unsigned int base_speed_dcms : 10; /* 0..1000, 0.1 cm/s */
  /* Gains use 0.001 units and seconds: 14000 means 14.000. */
  uint16_t kp_gain, ki_gain, kd_gain;
  uint16_t left_kp_gain, left_ki_gain, left_kd_gain;
  uint16_t right_kp_gain, right_ki_gain, right_kd_gain;
} RobotState;

BOOL robot_state_init(void);
void robot_state_lock(void);
void robot_state_unlock(void);
RobotState *robot_state_get(void);

#endif /* APP_PROGRAM_ROBOT_STATE_H_ */
