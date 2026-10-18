#include <tk/tkernel.h>
#include <tm/tmonitor.h>

#include "barcode.h"
#include "line_sensor.h"
#include "motor.h"
#include "robot_actions.h"
#include "robot_state.h"
#include "task_motion.h"

#define RP_TIMER_RAWL 0x40054028
#define SWAP_LINE_SENSORS 0

#define MAX_SPEED 55
#define MIN_SPEED -20

#define TIME_TURN_90 420
#define TIME_UTURN_180 880
#define TIME_STRAIGHT 350

static inline UW get_time_ms(void) { return in_w(RP_TIMER_RAWL) / 1000; }

static inline INT clamp_speed(INT val) {
  if (val > MAX_SPEED)
    return MAX_SPEED;
  if (val < MIN_SPEED)
    return MIN_SPEED;
  return val;
}

void robocar_motion_task(INT stacd, void *exinf) {
  (void)stacd;
  (void)exinf;

  motor_init();
  line_sensor_init();
  barcode_init();
  robot_actions_init();
  motor_stop();

  INT last_error = 0;
  UW action_start_time = 0;

  while (1) {
    RobotState *st = robot_state_get();
    BOOL armed = st->is_running;
    BOOL manual = st->manual_override;
    BOOL net_ok = st->wifi_connected && st->mqtt_connected;
    BOOL blocked = st->obstacle_detected;
    RobotAction action = st->current_action;

    /* Safety gate: Stop motors if disarmed, offline, or obstacle detected */
    if (!net_ok || (!armed && !manual) || blocked) {
      motor_stop();
      tk_dly_tsk(20);
      continue;
    }

    UW now = get_time_ms();

    /* Barcode polling during autonomous line following */
    char code_char;
    if (action == ACT_LINE_FOLLOW && barcode_poll(&code_char)) {
      tm_printf((UB *)"[BARCODE] Read: %c\n", code_char);
      st->last_barcode[0] = code_char;
      st->last_barcode[1] = '\0';
      RobotAction mapped = robot_actions_get_for_code(code_char);
      if (mapped != ACT_LINE_FOLLOW) {
        st->current_action = mapped;
        action = mapped;
        action_start_time = now;
      }
    }

    switch (action) {
    case ACT_STOP:
      motor_stop();
      break;

    case ACT_STRAIGHT:
      motor_set_speed(38, 38);
      if (now - action_start_time >= TIME_STRAIGHT) {
        st->current_action = st->is_running ? ACT_LINE_FOLLOW : ACT_STOP;
        st->manual_override = FALSE;
        last_error = 0;
      }
      break;

    case ACT_TURN_LEFT:
      motor_set_speed(-45, 45);
      if (now - action_start_time >= TIME_TURN_90) {
        st->current_action = st->is_running ? ACT_LINE_FOLLOW : ACT_STOP;
        st->manual_override = FALSE;
        last_error = 0;
      }
      break;

    case ACT_TURN_RIGHT:
      motor_set_speed(45, -45);
      if (now - action_start_time >= TIME_TURN_90) {
        st->current_action = st->is_running ? ACT_LINE_FOLLOW : ACT_STOP;
        st->manual_override = FALSE;
        last_error = 0;
      }
      break;

    case ACT_UTURN_LEFT:
    case ACT_UTURN_RIGHT:
      motor_set_speed(-45, 45);
      if (now - action_start_time >= TIME_UTURN_180) {
        st->current_action = st->is_running ? ACT_LINE_FOLLOW : ACT_STOP;
        st->manual_override = FALSE;
        last_error = 0;
      }
      break;

    case ACT_LINE_FOLLOW:
    default: {
      UB raw_l = 0, raw_r = 0;
      line_sensor_read(&raw_l, &raw_r);

      UB cur_left = SWAP_LINE_SENSORS ? raw_r : raw_l;
      UB cur_right = SWAP_LINE_SENSORS ? raw_l : raw_r;
      st->line_left = cur_left;
      st->line_right = cur_right;

      INT error = 0;
      if (cur_left == 1 && cur_right == 1) {
        error = 0;
      } else if (cur_left == 0 && cur_right == 1) {
        error = 1;
      } else if (cur_left == 1 && cur_right == 0) {
        error = -1;
      } else {
        error = (last_error >= 0) ? 2 : -2;
      }

      INT p_term = st->kp_gain * error;
      INT d_term = st->kd_gain * (error - last_error);
      INT steer = p_term + d_term;
      last_error = error;

      INT left_target = st->base_speed - steer;
      INT right_target = st->base_speed + steer;

      motor_set_speed(clamp_speed(left_target), clamp_speed(right_target));
    } break;
    }

    tk_dly_tsk(15);
  }
}
