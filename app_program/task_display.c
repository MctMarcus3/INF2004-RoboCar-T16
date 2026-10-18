#include "robot_state.h"
#include "st7567.h"
#include <tk/tkernel.h>
#include <tm/tmonitor.h>

void display_task(INT stacd, void *exinf) {
  tk_dly_tsk(500);
  tm_printf((UB *)"[DEBUG] Initializing ST7567 display...\n");
  st7567_init();
  tm_printf((UB *)"[DEBUG] ST7567 init complete!\n");
  char buf[32];

  while (1) {
    robot_state_lock();
    RobotState *st = robot_state_get();
    BOOL run = st->is_running;
    BOOL obs = st->obstacle_detected;
    INT dist = st->front_distance_cm;
    INT h = st->height_mm;
    INT kp = st->kp_gain, kd = st->kd_gain, spd = st->base_speed;
    BOOL wifi_ok = st->wifi_connected;
    BOOL mqtt_ok = st->mqtt_connected;
    char ip[16];
    for (int i = 0; i < 16; i++) {
      ip[i] = st->ip_addr[i];
    }
    robot_state_unlock();

    st7567_clear();

    /* Line 0: Startup Status & Task Phase */
    st7567_cursor(0, 0);
    if (!wifi_ok) {
      st7567_print("TASK: WAIT_WIFI");
    } else if (!mqtt_ok) {
      st7567_print("TASK: WAIT_MQTT");
    } else if (obs) {
      st7567_print("TASK: OBSTACLE!");
    } else if (!run) {
      st7567_print("TASK: STANDBY");
    } else {
      st7567_print("TASK: LINE_FOLLOW");
    }

    /* Line 1: Real-time Wi-Fi IP */
    st7567_cursor(1, 0);
    if (wifi_ok && ip[0] != '\0') {
      tm_sprintf((UB *)buf, (UB *)"WIFI: %s", ip);
    } else {
      tm_sprintf((UB *)buf, (UB *)"WIFI: CONNECTING...");
    }
    st7567_print(buf);

    /* Line 2: Ultrasonic Distance & Chassis Clearance */
    st7567_cursor(2, 0);
    if (dist > 0) {
      tm_sprintf((UB *)buf, (UB *)"US:%dcm H:%dmm", dist, h);
    } else {
      tm_sprintf((UB *)buf, (UB *)"US:-- H:%dmm", h);
    }
    st7567_print(buf);

    /* Line 3: Active PD Parameters */
    st7567_cursor(3, 0);
    tm_sprintf((UB *)buf, (UB *)"P:%d D:%d S:%d", kp, kd, spd);
    st7567_print(buf);

    st7567_update();
    tk_dly_tsk(200);
  }
}
