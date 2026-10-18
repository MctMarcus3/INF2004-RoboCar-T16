#include <tk/tkernel.h>
#include "robot_state.h"
#include "motor.h"
#include "line_sensor.h"
#include "barcode.h"

static inline INT clamp_speed(INT val) {
    if (val > 55) return 55;
    if (val < -20) return -20;
    return val;
}

void motion_task(INT stacd, void *exinf) {
    motor_init();
    line_sensor_init();
    barcode_init();
    motor_stop();

    /* --- STAGE 1: NETWORK INTERLOCK GATE --- */
    /* Hold motors locked until both Wi-Fi and MQTT are fully established */
    while (1) {
        robot_state_lock();
        RobotState *st = robot_state_get();
        BOOL net_ready = (st->wifi_connected && st->mqtt_connected);
        robot_state_unlock();

        if (net_ready) {
            break;
        }
        motor_stop();
        tk_dly_tsk(50);
    }

    /* --- STAGE 2: COMMAND-TO-RUN GATE --- */
    /* Stay stationary in STANDBY until CMD:START / CMD:RUN is received */
    while (1) {
        robot_state_lock();
        RobotState *st = robot_state_get();
        BOOL start_ready = st->is_running && st->wifi_connected && st->mqtt_connected;
        robot_state_unlock();

        if (start_ready) {
            break;
        }
        motor_stop();
        tk_dly_tsk(50);
    }

    INT last_error = 0;

    while (1) {
        robot_state_lock();
        RobotState *st = robot_state_get();
        BOOL run = st->is_running;
        BOOL manual = st->manual_override;
        BOOL obstacle = st->obstacle_detected;
        BOOL net_ok = (st->wifi_connected && st->mqtt_connected);
        INT kp = st->kp_gain;
        INT kd = st->kd_gain;
        INT base = st->base_speed;
        robot_state_unlock();

        /* Safety Interlock 1: Network drop while driving -> Immediate halt */
        if (!net_ok) {
            motor_stop();
            tk_dly_tsk(50);
            continue;
        }

        /* Safety Interlock 2: Emergency obstacle detection */
        if (obstacle) {
            motor_stop();
            tk_dly_tsk(20);
            continue;
        }

        /* Disarmed / Standby check */
        if (!run && !manual) {
            motor_stop();
            tk_dly_tsk(20);
            continue;
        }

        /* Read IR line sensors */
        UB l = 0, r = 0;
        line_sensor_read(&l, &r);

        robot_state_lock();
        st->line_left = l;
        st->line_right = r;
        robot_state_unlock();

        INT error = 0;
        if (l == 1 && r == 1)      error = 0;
        else if (l == 0 && r == 1) error = 1;  /* Drifted right -> Steer left */
        else if (l == 1 && r == 0) error = -1; /* Drifted left -> Steer right */
        else error = (last_error >= 0) ? 2 : -2;

        INT steer = (kp * error) + (kd * (error - last_error));
        last_error = error;

        motor_set_speed(clamp_speed(base - steer), clamp_speed(base + steer));
        tk_dly_tsk(15);
    }
}
