#include "buddy4_kernel.h"
#include <tm/tmonitor.h>

#include "PID.h"
#include "barcode.h"
#include "buddy4_runtime.h"
#include "robot_shared.h"
#include "line_sensor.h"
#include "motor.h"
#include "robot_actions.h"
#include "robot_state.h"
#include "task_motion.h"
#include "motion_feedback.h"
#include "robot_hardware.h"
#include "offline_test.h"

#define RP_TIMER_RAWL 0x40054028
#define SWAP_LINE_SENSORS 0

#define MAX_SPEED 55
#define MIN_SPEED -20
#define MOTION_PERIOD_MS 15
#define PID_MAX_INTERVAL_US 250000U

#define TIME_TURN_90 420
#define TIME_UTURN_180 880
#define TIME_STRAIGHT 350

static inline UW get_time_ms(void) { return (UW)(buddy4_time_us() / 1000U); }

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

  PIDController line_pid;
  pid_reset(&line_pid);
  PIDController left_pid, right_pid;
  pid_reset(&left_pid);
  pid_reset(&right_pid);
  MotionFeedback feedback;
  motion_feedback_init(&feedback, buddy4_time_us());
  struct { signed int last_error : 3; unsigned int pid_active : 1;
           unsigned int startup_calibrated : 1; RobotAction previous_action : 3; } history = {0};
  history.previous_action = ACT_STOP;
  uint64_t last_pid_time_us = 0;
  UW action_start_time = 0;
#if ROBOT_OFFLINE_TEST
  OfflineTest offline = {0};
#endif

  while (1) {
    motion_feedback_update(&feedback, buddy4_time_us());
    RobotState local;
    robot_state_lock();
    local = *robot_state_get();
    robot_state_unlock();
    RobotState *st = &local;
    BOOL blocked = st->obstacle_detected;

    /* Online operation requires the broker; offline tests retain sensor gates. */
#if ROBOT_WHEEL_SPEED_TEST
    history.startup_calibrated = TRUE; /* This bench test does not use the IMU. */
#else
    buddy4_snapshot_t imu_data;
    uint8_t imu_faults;
    BOOL imu_ready = robot_shared_read_imu(buddy4_time_us(), &imu_data, &imu_faults) &&
                     (imu_data.flags & IMU_VALID) && (imu_data.flags & IMU_CALIBRATED) &&
                     !(imu_data.flags & IMU_STALE);
    if (imu_ready) history.startup_calibrated = TRUE;
#endif
#if ROBOT_OFFLINE_TEST
    unsigned previous_phase = offline.phase;
    OfflineStopReason inhibit = feedback.stalled ? OFFLINE_STOP_STALL :
        blocked ? OFFLINE_STOP_OBSTACLE :
        (!st->encoder_calibrated || !st->encoder_valid) ? OFFLINE_STOP_ENCODER :
        !history.startup_calibrated ? OFFLINE_STOP_IMU : OFFLINE_STOP_NONE;
    offline_test_update(&offline, get_time_ms(), inhibit, st);
    robot_state_lock();
    robot_state_get()->is_running = st->is_running;
    robot_state_get()->manual_override = st->manual_override;
    robot_state_get()->current_action = st->current_action;
    robot_state_get()->offline_phase = st->offline_phase;
    robot_state_get()->offline_stop_reason = st->offline_stop_reason;
    robot_state_get()->offline_delay_seconds = st->offline_delay_seconds;
    robot_state_get()->offline_delay_resets = st->offline_delay_resets;
    robot_state_get()->offline_delay_reset_reason = st->offline_delay_reset_reason;
    robot_state_unlock();
    if (previous_phase != offline.phase)
      tm_printf((UB *)"[OFFLINE] phase=%u stop=%u resets=%u reset_reason=%u (time1 enc2 stall3 obstacle4 imu5 action6)\n",
          offline.phase, st->offline_stop_reason, st->offline_delay_resets,
          st->offline_delay_reset_reason);
    BOOL net_ok = TRUE;
#else
    BOOL net_ok = st->wifi_connected && st->mqtt_connected;
#endif
    BOOL armed = st->is_running;
    BOOL manual = st->manual_override;
    RobotAction action = st->current_action;
    if (!history.startup_calibrated || !net_ok || (!armed && !manual) || blocked ||
        !st->encoder_calibrated || !st->encoder_valid || feedback.stalled) {
      motor_stop();
      pid_reset(&line_pid);
      pid_reset(&left_pid);
      pid_reset(&right_pid);
      history.pid_active = FALSE;
      robot_state_lock();
      robot_state_get()->left_target_dcms = 0;
      robot_state_get()->right_target_dcms = 0;
      robot_state_unlock();
      tk_dly_tsk(20);
      continue;
    }

    UW now = get_time_ms();
    if (action != history.previous_action) {
      action_start_time = now;
      history.previous_action = action;
    }

    /* Barcode polling during autonomous line following */
    char code_char;
    if (!ROBOT_WHEEL_SPEED_TEST && action == ACT_LINE_FOLLOW && barcode_poll(&code_char)) {
      tm_printf((UB *)"[BARCODE] Read: %c\n", code_char);
      robot_state_lock();
      robot_state_get()->last_barcode = robot_barcode_id(code_char);
      robot_state_unlock();
      robot_state_lock();
      RobotAction mapped = robot_actions_get_for_code(code_char);
      robot_state_unlock();
      if (mapped != ACT_LINE_FOLLOW) {
        robot_state_lock();
        if (robot_state_get()->current_action == action &&
            !robot_state_get()->manual_override && robot_state_get()->is_running)
          robot_state_get()->current_action = mapped;
        mapped = robot_state_get()->current_action;
        robot_state_unlock();
        action = mapped;
        action_start_time = now;
      }
    }

    if (action != ACT_LINE_FOLLOW) {
      pid_reset(&line_pid);
      pid_reset(&left_pid);
      pid_reset(&right_pid);
      history.pid_active = FALSE;
      robot_state_lock();
      robot_state_get()->left_target_dcms = 0;
      robot_state_get()->right_target_dcms = 0;
      robot_state_unlock();
    }

    switch (action) {
    case ACT_STOP:
      motor_stop();
      break;

    case ACT_STRAIGHT:
      motor_set_speed(38, 38);
      if (now - action_start_time >= TIME_STRAIGHT) {
        robot_state_lock();
        if (robot_state_get()->current_action == action) {
          robot_state_get()->current_action = robot_state_get()->is_running ? ACT_LINE_FOLLOW : ACT_STOP;
          robot_state_get()->manual_override = FALSE;
        }
        robot_state_unlock();
        pid_reset(&line_pid);
        history.last_error = 0;
      }
      break;

    case ACT_TURN_LEFT:
      motor_set_speed(-45, 45);
      if (now - action_start_time >= TIME_TURN_90) {
        robot_state_lock();
        if (robot_state_get()->current_action == action) {
          robot_state_get()->current_action = robot_state_get()->is_running ? ACT_LINE_FOLLOW : ACT_STOP;
          robot_state_get()->manual_override = FALSE;
        }
        robot_state_unlock();
        pid_reset(&line_pid);
        history.last_error = 0;
      }
      break;

    case ACT_TURN_RIGHT:
      motor_set_speed(45, -45);
      if (now - action_start_time >= TIME_TURN_90) {
        robot_state_lock();
        if (robot_state_get()->current_action == action) {
          robot_state_get()->current_action = robot_state_get()->is_running ? ACT_LINE_FOLLOW : ACT_STOP;
          robot_state_get()->manual_override = FALSE;
        }
        robot_state_unlock();
        pid_reset(&line_pid);
        history.last_error = 0;
      }
      break;

    case ACT_UTURN_LEFT:
    case ACT_UTURN_RIGHT:
      motor_set_speed(action == ACT_UTURN_LEFT ? -45 : 45,
                      action == ACT_UTURN_LEFT ? 45 : -45);
      if (now - action_start_time >= TIME_UTURN_180) {
        robot_state_lock();
        if (robot_state_get()->current_action == action) {
          robot_state_get()->current_action = robot_state_get()->is_running ? ACT_LINE_FOLLOW : ACT_STOP;
          robot_state_get()->manual_override = FALSE;
        }
        robot_state_unlock();
        pid_reset(&line_pid);
        history.last_error = 0;
      }
      break;

    case ACT_LINE_FOLLOW:
    default: {
      UB raw_l = 0, raw_r = 0;
      line_sensor_read(&raw_l, &raw_r);

      UB cur_left = SWAP_LINE_SENSORS ? raw_r : raw_l;
      UB cur_right = SWAP_LINE_SENSORS ? raw_l : raw_r;
      robot_state_lock();
      robot_state_get()->line_left = cur_left;
      robot_state_get()->line_right = cur_right;
      robot_state_unlock();

      INT error = 0;
      if (cur_left == 1 && cur_right == 1) {
        error = 0;
      } else if (cur_left == 0 && cur_right == 1) {
        error = 1;
      } else if (cur_left == 1 && cur_right == 0) {
        error = -1;
      } else {
        error = (history.last_error >= 0) ? 2 : -2;
      }

#if ROBOT_WHEEL_SPEED_TEST
      error = 0; /* Keep both targets equal; use the same wheel PIDs below. */
#endif
      history.last_error = error;

      uint64_t pid_now_us = buddy4_time_us();
      uint64_t elapsed = history.pid_active ? pid_now_us - last_pid_time_us : MOTION_PERIOD_MS * 1000U;
      if (!elapsed || elapsed > PID_MAX_INTERVAL_US) {
        pid_reset(&line_pid);
        pid_reset(&left_pid);
        pid_reset(&right_pid);
        elapsed = MOTION_PERIOD_MS * 1000U;
      }
      last_pid_time_us = pid_now_us;
      history.pid_active = TRUE;

      INT base = st->base_speed_dcms > 1000U ? 1000 : st->base_speed_dcms;
      INT headroom = (1000 - base) * 100; /* milli-cm/s */
      PIDConfig config = {st->kp_gain, st->ki_gain, st->kd_gain,
                          -headroom, headroom};
      INT correction = pid_update(&line_pid, &config, error * 1000, (uint32_t)elapsed);
      INT steer = correction >= 0 ? (correction + 50) / 100 : -((-correction + 50) / 100);

      INT left_target = base - steer;
      INT right_target = base + steer;
      PIDConfig left_config = {st->left_kp_gain, st->left_ki_gain, st->left_kd_gain, MIN_SPEED*1000, MAX_SPEED*1000};
      PIDConfig right_config = {st->right_kp_gain, st->right_ki_gain, st->right_kd_gain, MIN_SPEED*1000, MAX_SPEED*1000};
      INT left_output = 0, right_output = 0;
      if (left_target) left_output = pid_update(&left_pid, &left_config,
          (left_target - st->left_speed_dcms) * 100, (uint32_t)elapsed);
      else pid_reset(&left_pid);
      if (right_target) right_output = pid_update(&right_pid, &right_config,
          (right_target - st->right_speed_dcms) * 100, (uint32_t)elapsed);
      else pid_reset(&right_pid);
      INT left_pwm = left_output >= 0 ? (left_output + 500) / 1000 : -((-left_output + 500) / 1000);
      INT right_pwm = right_output >= 0 ? (right_output + 500) / 1000 : -((-right_output + 500) / 1000);
      motor_set_speed(clamp_speed(left_pwm), clamp_speed(right_pwm));
      robot_state_lock();
      robot_state_get()->left_target_dcms = left_target;
      robot_state_get()->right_target_dcms = right_target;
      robot_state_unlock();
    } break;
    }

    tk_dly_tsk(MOTION_PERIOD_MS);
  }
}
