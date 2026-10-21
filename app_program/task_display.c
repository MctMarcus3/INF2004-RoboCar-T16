#include "buddy4_kernel.h"
#include <tm/tmonitor.h>

#include "robot_actions.h"
#include "robot_state.h"
#include "sh1106.h"
#include "task_display.h"
#include "wifi_credentials.h"
#include "buddy4_runtime.h"
#include "robot_shared.h"
#ifndef WIFI_SSID
#define WIFI_SSID UTK_WIFI_SSID
#endif

void display_task(INT stacd, void *exinf) {
  (void)stacd;
  (void)exinf;

  tk_dly_tsk(500);
  sh1106_init();

  char buf[64];
  char ssid_label[13];
  unsigned ssid_i = 0;
  while (ssid_i < 12U && WIFI_SSID[ssid_i]) {
    ssid_label[ssid_i] = WIFI_SSID[ssid_i];
    ssid_i++;
  }
  ssid_label[ssid_i] = '\0';
  UW ticks = 0;
  const char spinner[] = {'|', '/', '-', '\\'};

  while (1) {
    RobotState local;
    robot_state_lock();
    local = *robot_state_get();
    robot_state_unlock();
    RobotState *st = &local;
    buddy4_snapshot_t imu_data;
    uint8_t imu_faults;
    BOOL imu_ok = robot_shared_read_imu(buddy4_time_us(), &imu_data, &imu_faults) &&
                  (imu_data.flags & IMU_VALID) && !(imu_data.flags & IMU_STALE);

    sh1106_clear();

    /* Line 0: Top Status & Heartbeat */
    sh1106_cursor(0, 0);
    switch (st->wifi_phase) {
    case WIFI_PHASE_SCANNING:
      sh1106_print("WIFI: SCANNING");
      break;
    case WIFI_PHASE_JOINING:
      sh1106_print("WIFI: JOINING AP");
      break;
    case WIFI_PHASE_WAIT_DHCP:
      sh1106_print("WIFI: DHCP WAIT");
      break;
    case WIFI_PHASE_NO_SSID:
      sh1106_print("ERR : NO SSID!");
      break;
    case WIFI_PHASE_BAD_AUTH:
      sh1106_print("ERR : BAD PASSWORD");
      break;
    case WIFI_PHASE_FAILED:
      sh1106_print("ERR : LINK FAILED");
      break;
    case WIFI_PHASE_CONNECTED:
    default:
      if (!st->mqtt_connected) {
        sh1106_print("TASK: WAIT_MQTT");
      } else if (st->obstacle_detected) {
        sh1106_print("TASK: OBSTACLE!");
      } else if (!st->is_running && !st->manual_override) {
        sh1106_print("TASK: STANDBY");
      } else {
        tm_sprintf((UB *)buf, (UB *)"TASK: %s%s",
                   robot_action_to_string(st->current_action),
                   st->manual_override ? "*" : "");
        sh1106_print(buf);
      }
      break;
    }

    /* Top-Right Heartbeat Spinner */
    char hb[2] = {spinner[ticks % 4], '\0'};
    sh1106_cursor(0, 20);
    sh1106_print(hb);

    /* Line 1: Wi-Fi Target / IP with live elapsed timer */
    sh1106_cursor(1, 0);
    if (st->wifi_connected && st->ip_addr[0] != '\0') {
      tm_sprintf((UB *)buf, (UB *)"IP  : %s", st->ip_addr);
    } else {
      tm_sprintf((UB *)buf, (UB *)"SSID: %s (%lus)", ssid_label,
                 (UW)st->wifi_elapsed_sec);
    }
    sh1106_print(buf);

    /* Line 2: Link Diagnostics */
    sh1106_cursor(2, 0);
    if (!st->wifi_connected) {
      if (st->wifi_phase == WIFI_PHASE_WAIT_DHCP) {
        sh1106_print("LINK: AP OK -> GET IP");
      } else if (st->wifi_phase == WIFI_PHASE_JOINING) {
        sh1106_print("LINK: WPA HANDSHAKE");
      } else if (st->wifi_phase == WIFI_PHASE_NO_SSID) {
        sh1106_print("HINT: CHECK 2.4G CH");
      } else {
        sh1106_print("LINK: CONNECTING...");
      }
    } else {
      sh1106_print(st->mqtt_connected ? "MQTT: CONNECTED"
                                      : "MQTT: CONNECTING...");
    }

    /* Line 3: Ultrasonic & Height Sensors */
    sh1106_cursor(3, 0);
    if (st->front_distance_cm > 0) {
      tm_sprintf((UB *)buf, (UB *)"US: %dcm", st->front_distance_cm);
    } else {
      tm_sprintf((UB *)buf, (UB *)"US: --");
    }
    sh1106_print(buf);

    /* Line 4: Barcode & IR Line Sensors */
    sh1106_cursor(4, 0);
    tm_sprintf((UB *)buf, (UB *)"CODE: [%s] L:%d R:%d", st->last_barcode,
               st->line_left, st->line_right);
    sh1106_print(buf);

    /* Line 5: System Operational State */
    sh1106_cursor(5, 0);
    tm_sprintf((UB *)buf, (UB *)"RUN : %s",
               st->is_running ? "ARMED" : "STOPPED");
    sh1106_print(buf);

    /* Line 6: Real IMU data; height remains experimental. */
    sh1106_cursor(6, 0);
    if (imu_ok) {
      tm_sprintf((UB *)buf, (UB *)"P:%d R:%d H*:%d", imu_data.pitch_cd / 100,
                 imu_data.roll_cd / 100, imu_data.current_height_mm);
    } else {
      tm_sprintf((UB *)buf, (UB *)"IMU: UNAVAILABLE");
    }
    ticks++;
    sh1106_print(buf);

    sh1106_update();
    tk_dly_tsk(200);
  }
}
