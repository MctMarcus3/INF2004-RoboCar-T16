#include <tk/tkernel.h>
#include <tm/tmonitor.h>

#include "st7567.h"
#include "motor.h"
#include "line_sensor.h"
#include "barcode.h"
#include "robot_actions.h"
#include "mqtt_client.h"
#include "wifi_credentials.h"
#include "PID.h"

#define RP_TIMER_RAWL 0x40054028

#define SWAP_LINE_SENSORS   0  

/* --- PD Controller Parameters --- */
#define BASE_SPEED          20      /* Base cruising speed (PWM 0-100) */
#define MAX_SPEED           55      /* Maximum motor clamp             */
#define MIN_SPEED          -20      /* Minimum motor clamp             */

static inline UW get_time_ms(void) {
    return in_w(RP_TIMER_RAWL) / 1000;
}

static INT str_cmp(const char *s1, const char *s2) {
    while (*s1 && (*s1 == *s2)) { s1++; s2++; }
    return (UB)*s1 - (UB)*s2;
}

static INT str_ncmp(const char *s1, const char *s2, UW n) {
    while (n && *s1 && (*s1 == *s2)) { s1++; s2++; n--; }
    if (n == 0) return 0;
    return (UB)*s1 - (UB)*s2;
}

/* Operational States */
static volatile BOOL is_running = FALSE;     /* Gated until CMD:START / CMD:RUN */
static RobotAction current_action = ACT_STOP;
static UW action_start_time = 0;
static char last_barcode[8] = "NONE";
static UB cur_left = 0, cur_right = 0;
static BOOL manual_override = FALSE;

/* PD State Tracking */
static INT last_error = 0;

#define TIME_TURN_90    420
#define TIME_UTURN_180  880
#define TIME_STRAIGHT   350

static void on_mqtt_command(const char *topic, const char *payload) {
    tm_printf((UB*)"[MQTT] Inbound on '%s': %s\n", topic, payload);

    if (str_ncmp(payload, "CMD:", 4) == 0) {
        const char *cmd = payload + 4;

        /* Start / Arm Commands */
        if (str_cmp(cmd, "START") == 0 || str_cmp(cmd, "RUN") == 0 || str_cmp(cmd, "RESUME") == 0) {
            is_running = TRUE;
            manual_override = FALSE;
            current_action = ACT_LINE_FOLLOW;
            last_error = 0;
            tm_printf((UB*)"[ROBOT] Armed: Starting autonomous line following!\n");
        } 
        /* Emergency Stop / Standby */
        else if (str_cmp(cmd, "STOP") == 0) {
            is_running = FALSE;
            manual_override = FALSE;
            current_action = ACT_STOP;
            motor_stop();
            tm_printf((UB*)"[ROBOT] Disarmed: Returning to STANDBY.\n");
        } 
        /* Directional Override Pulses */
        else if (str_cmp(cmd, "STRAIGHT") == 0) {
            current_action = ACT_STRAIGHT;
            action_start_time = get_time_ms();
            manual_override = TRUE;
        } else if (str_cmp(cmd, "LEFT") == 0) {
            current_action = ACT_TURN_LEFT;
            action_start_time = get_time_ms();
            manual_override = TRUE;
        } else if (str_cmp(cmd, "RIGHT") == 0) {
            current_action = ACT_TURN_RIGHT;
            action_start_time = get_time_ms();
            manual_override = TRUE;
        } else if (str_cmp(cmd, "UTURN_L") == 0) {
            current_action = ACT_UTURN_LEFT;
            action_start_time = get_time_ms();
            manual_override = TRUE;
        } else if (str_cmp(cmd, "UTURN_R") == 0) {
            current_action = ACT_UTURN_RIGHT;
            action_start_time = get_time_ms();
            manual_override = TRUE;
        }
    } else if (str_ncmp(payload, "MAP:", 4) == 0) {
        char code = payload[4];
        const char *act_str = payload + 6;
        RobotAction a = ACT_LINE_FOLLOW;

        if (str_cmp(act_str, "STRAIGHT") == 0)    a = ACT_STRAIGHT;
        else if (str_cmp(act_str, "LEFT") == 0)    a = ACT_TURN_LEFT;
        else if (str_cmp(act_str, "RIGHT") == 0)   a = ACT_TURN_RIGHT;
        else if (str_cmp(act_str, "UTURN_L") == 0) a = ACT_UTURN_LEFT;
        else if (str_cmp(act_str, "UTURN_R") == 0) a = ACT_UTURN_RIGHT;
        else if (str_cmp(act_str, "STOP") == 0)    a = ACT_STOP;

        robot_actions_set_mapping(code, a);
        tm_printf((UB*)"[CONFIG] Mapped '%c' -> %s\n", code, robot_action_to_string(a));
    }
}

static inline BOOL network_ready(void) {
    return (wifi_is_connected() && mqtt_get_status() == MQTT_ST_CONNECTED);
}

// /* MQTT is disabled: keep the existing motion gates without a network check. */
// static inline BOOL network_ready(void) {
//     return TRUE;
// }

static inline INT clamp_speed(INT val) {
    if (val > MAX_SPEED) return MAX_SPEED;
    if (val < MIN_SPEED) return MIN_SPEED;
    return val;
}

/* TASK 1: Line Following, Barcode Polling & Motion */
void robocar_task(INT stacd, void *exinf) {
    PID_Controller steering_pid;
    BOOL pid_ready = FALSE;
    UW previous_sample_us = 0;

    BOOL line_lost = FALSE;

    const UW lost_timeout_us = 750000;
    const UW max_pid_gap_us = 100000;

    float steer_limit = (float)(MAX_SPEED - BASE_SPEED);
    float lower_margin = (float)(BASE_SPEED - MIN_SPEED);

    if (lower_margin < steer_limit) {
        steer_limit = lower_margin;
    }
    if (steer_limit < 0.0f) {
        steer_limit = 0.0f;
    }

    (void)stacd;
    (void)exinf;


    pid_init(&steering_pid, 8.0f, 0.0f, 0.0f, -steer_limit, steer_limit);
    motor_init();
    line_sensor_init();
    barcode_init();
    robot_actions_init();

    motor_stop();

    /* --- 1. NETWORK INTERLOCK GATE --- */
    while (!network_ready()) {
        motor_stop();
        tk_dly_tsk(50);
    }

    /* --- 2. COMMAND-TO-RUN GATE --- */
    /* Stay stationary until the broker dispatches CMD:START / CMD:RUN */
    while (!is_running) {
        motor_stop();
        tk_dly_tsk(50);
    }

    last_error = 0;

    while (1) {
        /* Safety interlock: if network drops while driving, halt immediately */
        if (!network_ready()) {
            motor_stop();
            pid_reset(&steering_pid);
            pid_ready = FALSE;
            line_lost = FALSE;
            last_error = 0;
            tk_dly_tsk(50);
            continue;
        }

        /* If disarmed via CMD:STOP, stay parked until next CMD:START */
        if (!is_running && !manual_override) {
            motor_stop();
            pid_reset(&steering_pid);
            pid_ready = FALSE;
            line_lost = FALSE;
            last_error = 0;
            tk_dly_tsk(20);
            continue;
        }

        UW now = get_time_ms();

        /* Barcode detection active during autonomous line following */
        char code_char;
        if (current_action == ACT_LINE_FOLLOW && barcode_poll(&code_char)) {
            last_barcode[0] = code_char;
            last_barcode[1] = '\0';
            tm_printf((UB*)"[BARCODE] Read: %c\n", code_char);

            RobotAction mapped = robot_actions_get_for_code(code_char);
            if (mapped != ACT_LINE_FOLLOW) {
                current_action = mapped;
                action_start_time = now;
            }
        }

        if (current_action != ACT_LINE_FOLLOW) {
            pid_reset(&steering_pid);
            pid_ready = FALSE;
            line_lost = FALSE;
            last_error = 0;
        }

        switch (current_action) {
            case ACT_STOP:
                motor_stop();
                break;

            case ACT_STRAIGHT:
                motor_set_speed(38, 38);
                if (now - action_start_time >= TIME_STRAIGHT) {
                    current_action = is_running ? ACT_LINE_FOLLOW : ACT_STOP;
                    manual_override = FALSE;
                    last_error = 0;
                }
                break;

            case ACT_TURN_LEFT:
                motor_set_speed(-45, 45);
                if (now - action_start_time >= TIME_TURN_90) {
                    current_action = is_running ? ACT_LINE_FOLLOW : ACT_STOP;
                    manual_override = FALSE;
                    last_error = 0;
                }
                break;

            case ACT_TURN_RIGHT:
                motor_set_speed(45, -45);
                if (now - action_start_time >= TIME_TURN_90) {
                    current_action = is_running ? ACT_LINE_FOLLOW : ACT_STOP;
                    manual_override = FALSE;
                    last_error = 0;
                }
                break;

            case ACT_UTURN_LEFT:
                motor_set_speed(-45, 45);
                if (now - action_start_time >= TIME_UTURN_180) {
                    current_action = is_running ? ACT_LINE_FOLLOW : ACT_STOP;
                    manual_override = FALSE;
                    last_error = 0;
                }
                break;

            case ACT_UTURN_RIGHT:
                motor_set_speed(45, -45);
                if (now - action_start_time >= TIME_UTURN_180) {
                    current_action = is_running ? ACT_LINE_FOLLOW : ACT_STOP;
                    manual_override = FALSE;
                    last_error = 0;
                }
                break;

            case ACT_LINE_FOLLOW:
            default:
                {
                    UB raw_l = 0, raw_r = 0;
                    line_sensor_read(&raw_l, &raw_r);

#if SWAP_LINE_SENSORS
                    cur_left  = raw_r;
                    cur_right = raw_l;
#else
                    cur_left  = raw_l;
                    cur_right = raw_r;
#endif

                    INT error = 0;

                    if (cur_left == 1 && cur_right == 1) {
                        error = 0;  /* Centered */
                    } else if (cur_left == 0 && cur_right == 1) {
                        error = 1;  /* Left fell off -> Steer left */
                    } else if (cur_left == 1 && cur_right == 0) {
                        error = -1; /* Right fell off -> Steer right */
                    } else {
                        /* Both off line -> amplify last known side */
                        error = (last_error >= 0) ? 2 : -2;
                    }

                    // /* PD correction calculation */
                    // INT p_term = KP_GAIN * error;
                    // INT d_term = KD_GAIN * (error - last_error);
                    // INT steer  = p_term + d_term;

                    // last_error = error;

                    // /* Differential wheel speeds */
                    // INT left_target  = BASE_SPEED - steer;
                    // INT right_target = BASE_SPEED + steer;
                    UW sample_us = in_w(RP_TIMER_RAWL);
                    UW elapsed_us = (UW)(sample_us - previous_sample_us);

                    float dt = 0.015f;

                    if (!pid_ready || elapsed_us == 0 || elapsed_us > max_pid_gap_us){
                        pid_reset(&steering_pid);
                        steering_pid.p_error = (float)error;
                        pid_ready = TRUE;
                    } else {
                        dt = (float)elapsed_us * 0.000001f;
                    }
                    previous_sample_us = sample_us;

                    float saved_integral = steering_pid.integral;

                    float correction = pid_update(&steering_pid, 0.0f, -(float)error, dt);
                    
                    if (steering_pid.ki == 0.0f ||
                    (correction >= steering_pid.output_max && error > 0) ||
                    (correction <= steering_pid.output_min && error < 0)) {
                        steering_pid.integral = saved_integral;
                    }
                    INT steer = (INT)correction;
                    last_error = error;
                    INT left_target  = BASE_SPEED - steer;
                    INT right_target = BASE_SPEED + steer;
                    motor_set_speed(clamp_speed(left_target), clamp_speed(right_target));
                }
                break;
        }

        tk_dly_tsk(15);
    }
}

/* TASK 2: 4-Line Status UI (ST7567 LCD on GP14 & GP15) */
void display_task(INT stacd, void *exinf) {
    tk_dly_tsk(500);
    st7567_init();

    char buf[32];
    char ip_buf[20];

    while (1) {
        st7567_clear();

        /* Line 0: Task / Standby Status */
        st7567_cursor(0, 0);
        if (!wifi_is_connected()) {
            st7567_print("TASK: WAIT_WIFI");
        } else if (mqtt_get_status() != MQTT_ST_CONNECTED) {
            st7567_print("TASK: WAIT_MQTT");
        } else if (!is_running && !manual_override) {
            st7567_print("TASK: STANDBY");
        } else {
            tm_sprintf((UB*)buf, (UB*)"TASK: %s%s", 
                       robot_action_to_string(current_action),
                       manual_override ? "*" : "");
            st7567_print(buf);
        }

        /* Line 1: Wi-Fi Link & DHCP IP */
        st7567_cursor(1, 0);
// #if 0 /* Network display disabled with MQTT. */
        if (wifi_is_connected()) {
            wifi_get_ip_str(ip_buf);
            tm_sprintf((UB*)buf, (UB*)"WIFI: %s", ip_buf);
        } else {
            tm_sprintf((UB*)buf, (UB*)"WIFI: CONNECTING...");
        }
        st7567_print(buf);
// #endif
        // st7567_print("WIFI: DISABLED");

        /* Line 2: MQTT Broker Connection Status */
        st7567_cursor(2, 0);
// #if 0 /* MQTT display disabled. */
        MqttStatus mst = mqtt_get_status();
        if (mst == MQTT_ST_CONNECTED) {
            st7567_print("MQTT: CONNECTED");
        } else if (mst == MQTT_ST_CONNECTING) {
            st7567_print("MQTT: CONNECTING...");
        } else {
            st7567_print("MQTT: OFFLINE");
        }
// #endif
        // st7567_print("MQTT: DISABLED");

        /* Line 3: Barcode Reading & IR Sensors */
        st7567_cursor(3, 0);
        tm_sprintf((UB*)buf, (UB*)"CODE: [%s] L:%d R:%d", last_barcode, cur_left, cur_right);
        st7567_print(buf);

        st7567_update();
        tk_dly_tsk(200);
    }
}

/* TASK 3: MQTT Telemetry & Auto-Recovery */
// #if 0 /* MQTT task disabled; retain the code for later use. */
void telemetry_mqtt_task(INT stacd, void *exinf) {
    tk_dly_tsk(2000);

    mqtt_init(MQTT_BROKER_IP, MQTT_BROKER_PORT, "RoboCarPicoW");
    mqtt_set_callback(on_mqtt_command);

    char telem[128];
    while (1) {
        if (wifi_is_connected()) {
            MqttStatus st = mqtt_get_status();
            if (st != MQTT_ST_CONNECTED) {
                mqtt_connect();
            } else {
                const char *act_label = (!is_running && !manual_override) ? "STANDBY" : robot_action_to_string(current_action);
                tm_sprintf((UB*)telem, (UB*)"{\"act\":\"%s\",\"code\":\"%s\",\"l\":%d,\"r\":%d}",
                           act_label, last_barcode, cur_left, cur_right);
                mqtt_publish("robocar/telemetry", telem);
            }
        }
        tk_dly_tsk(500);
    }
}
// #endif

EXPORT INT usermain(void) {
    T_CTSK c_robocar = { .tskatr = TA_HLNG | TA_RNG3, .task = robocar_task, .itskpri = 9, .stksz = 1024 };
    ID t_robocar = tk_cre_tsk(&c_robocar);
    if (t_robocar > 0) tk_sta_tsk(t_robocar, 0);

    T_CTSK c_disp = { .tskatr = TA_HLNG | TA_RNG3, .task = display_task, .itskpri = 10, .stksz = 1024 };
    ID t_disp = tk_cre_tsk(&c_disp);
    if (t_disp > 0) tk_sta_tsk(t_disp, 0);

    T_CTSK c_telem = { .tskatr = TA_HLNG | TA_RNG3, .task = telemetry_mqtt_task, .itskpri = 11, .stksz = 2048 };
    ID t_telem = tk_cre_tsk(&c_telem);
    if (t_telem > 0) tk_sta_tsk(t_telem, 0);

    while (1) tk_dly_tsk(1000);
    return 0;
}
