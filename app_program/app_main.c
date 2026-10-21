#include <tk/tkernel.h>
#include <tm/tmonitor.h>

#include "st7567.h"
#include "motor.h"
#include "line_sensor.h"
#include "barcode.h"
#include "robot_actions.h"
#include "mqtt_client.h"
#include "wifi_credentials.h"
#include "buddy4_runtime.h"
#include "buddy4_codec.h"
#include "mqtt_broker.h"

#define RP_TIMER_RAWL 0x40054028

#define SWAP_LINE_SENSORS   0

/* --- PD Controller Parameters --- */
#define BASE_SPEED          32
#define KP_GAIN             14
#define KD_GAIN             10
#define MAX_SPEED           55
#define MIN_SPEED          -20

static inline UW get_time_ms(void) {
    return in_w(RP_TIMER_RAWL) / 1000;
}

static INT str_cmp(const char *s1, const char *s2) {
    while (*s1 && (*s1 == *s2)) {
        s1++;
        s2++;
    }

    return (UB)*s1 - (UB)*s2;
}

static INT str_ncmp(const char *s1, const char *s2, UW n) {
    while (n && *s1 && (*s1 == *s2)) {
        s1++;
        s2++;
        n--;
    }

    if (n == 0) {
        return 0;
    }

    return (UB)*s1 - (UB)*s2;
}

/* Operational States */
static volatile BOOL is_running = FALSE;
static RobotAction current_action = ACT_STOP;
static UW action_start_time = 0;
static char last_barcode[8] = "NONE";
static UB cur_left = 0;
static UB cur_right = 0;
static BOOL manual_override = FALSE;

/* PD State Tracking */
static INT last_error = 0;

#define TIME_TURN_90    420
#define TIME_UTURN_180  880
#define TIME_STRAIGHT   350

static void on_mqtt_command(const char *topic, const char *payload) {
    tm_printf((UB *)"[MQTT] Inbound on '%s': %s\n",
              topic,
              payload);

    if (str_ncmp(payload, "CMD:", 4) == 0) {
        const char *cmd = payload + 4;

        if (str_cmp(cmd, "START") == 0 ||
            str_cmp(cmd, "RUN") == 0 ||
            str_cmp(cmd, "RESUME") == 0) {
            is_running = TRUE;
            manual_override = FALSE;
            current_action = ACT_LINE_FOLLOW;
            last_error = 0;

            tm_printf((UB *)
                      "[ROBOT] Armed: Starting autonomous line following!\n");
        } else if (str_cmp(cmd, "STOP") == 0) {
            is_running = FALSE;
            manual_override = FALSE;
            current_action = ACT_STOP;
            motor_stop();

            tm_printf((UB *)
                      "[ROBOT] Disarmed: Returning to STANDBY.\n");
        } else if (str_cmp(cmd, "STRAIGHT") == 0) {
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
        RobotAction action = ACT_LINE_FOLLOW;

        if (str_cmp(act_str, "STRAIGHT") == 0) {
            action = ACT_STRAIGHT;
        } else if (str_cmp(act_str, "LEFT") == 0) {
            action = ACT_TURN_LEFT;
        } else if (str_cmp(act_str, "RIGHT") == 0) {
            action = ACT_TURN_RIGHT;
        } else if (str_cmp(act_str, "UTURN_L") == 0) {
            action = ACT_UTURN_LEFT;
        } else if (str_cmp(act_str, "UTURN_R") == 0) {
            action = ACT_UTURN_RIGHT;
        } else if (str_cmp(act_str, "STOP") == 0) {
            action = ACT_STOP;
        }

        robot_actions_set_mapping(code, action);

        tm_printf((UB *)"[CONFIG] Mapped '%c' -> %s\n",
                  code,
                  robot_action_to_string(action));
    }
}

static inline BOOL network_ready(void) {
    return wifi_is_connected() &&
           mqtt_get_status() == MQTT_ST_CONNECTED;
}

static inline INT clamp_speed(INT value) {
    if (value > MAX_SPEED) {
        return MAX_SPEED;
    }

    if (value < MIN_SPEED) {
        return MIN_SPEED;
    }

    return value;
}

/*
 * TASK 1:
 * Line following, barcode polling and motor control.
 */
void robocar_task(INT stacd, void *exinf) {
    (void)stacd;
    (void)exinf;

    /* usermain stops the motors before starting IMU calibration. */
    line_sensor_init();
    barcode_init();
    robot_actions_init();

    motor_stop();

    /* This replaces the earlier ungated IMU startup: do not move during
     * known-level stationary calibration. Keep the existing network/run gates. */
    while (!buddy4_startup_ready()) {
        motor_stop();
        tk_dly_tsk(20);
    }

    /* Wait for Wi-Fi and MQTT. */
    while (!network_ready()) {
        motor_stop();
        tk_dly_tsk(50);
    }

    /* Wait for CMD:START, CMD:RUN or CMD:RESUME. */
    while (!is_running) {
        motor_stop();
        tk_dly_tsk(50);
    }

    last_error = 0;

    while (1) {
        UW now;
        char code_char;

        if (!network_ready()) {
            motor_stop();
            tk_dly_tsk(50);
            continue;
        }

        if (!is_running && !manual_override) {
            motor_stop();
            tk_dly_tsk(20);
            continue;
        }

        now = get_time_ms();

        if (current_action == ACT_LINE_FOLLOW &&
            barcode_poll(&code_char)) {
            RobotAction mapped;

            last_barcode[0] = code_char;
            last_barcode[1] = '\0';

            tm_printf((UB *)"[BARCODE] Read: %c\n",
                      code_char);

            mapped = robot_actions_get_for_code(code_char);

            if (mapped != ACT_LINE_FOLLOW) {
                current_action = mapped;
                action_start_time = now;
            }
        }

        switch (current_action) {
            case ACT_STOP:
                motor_stop();
                break;

            case ACT_STRAIGHT:
                motor_set_speed(38, 38);

                if (now - action_start_time >= TIME_STRAIGHT) {
                    current_action =
                        is_running ? ACT_LINE_FOLLOW : ACT_STOP;
                    manual_override = FALSE;
                    last_error = 0;
                }
                break;

            case ACT_TURN_LEFT:
                motor_set_speed(-45, 45);

                if (now - action_start_time >= TIME_TURN_90) {
                    current_action =
                        is_running ? ACT_LINE_FOLLOW : ACT_STOP;
                    manual_override = FALSE;
                    last_error = 0;
                }
                break;

            case ACT_TURN_RIGHT:
                motor_set_speed(45, -45);

                if (now - action_start_time >= TIME_TURN_90) {
                    current_action =
                        is_running ? ACT_LINE_FOLLOW : ACT_STOP;
                    manual_override = FALSE;
                    last_error = 0;
                }
                break;

            case ACT_UTURN_LEFT:
                motor_set_speed(-45, 45);

                if (now - action_start_time >= TIME_UTURN_180) {
                    current_action =
                        is_running ? ACT_LINE_FOLLOW : ACT_STOP;
                    manual_override = FALSE;
                    last_error = 0;
                }
                break;

            case ACT_UTURN_RIGHT:
                motor_set_speed(45, -45);

                if (now - action_start_time >= TIME_UTURN_180) {
                    current_action =
                        is_running ? ACT_LINE_FOLLOW : ACT_STOP;
                    manual_override = FALSE;
                    last_error = 0;
                }
                break;

            case ACT_LINE_FOLLOW:
            default: {
                UB raw_left = 0;
                UB raw_right = 0;
                INT error;
                INT proportional;
                INT derivative;
                INT steer;
                INT left_target;
                INT right_target;

                line_sensor_read(&raw_left, &raw_right);

#if SWAP_LINE_SENSORS
                cur_left = raw_right;
                cur_right = raw_left;
#else
                cur_left = raw_left;
                cur_right = raw_right;
#endif

                if (cur_left == 1 && cur_right == 1) {
                    error = 0;
                } else if (cur_left == 0 && cur_right == 1) {
                    error = 1;
                } else if (cur_left == 1 && cur_right == 0) {
                    error = -1;
                } else {
                    error = (last_error >= 0) ? 2 : -2;
                }

                proportional = KP_GAIN * error;
                derivative = KD_GAIN * (error - last_error);
                steer = proportional + derivative;

                last_error = error;

                left_target = BASE_SPEED - steer;
                right_target = BASE_SPEED + steer;

                motor_set_speed(clamp_speed(left_target),
                                clamp_speed(right_target));
                break;
            }
        }

        tk_dly_tsk(15);
    }
}

/*
 * TASK 2:
 * Four-line ST7567 LCD status display on GP14 and GP15.
 */
void display_task(INT stacd, void *exinf) {
    char buffer[32];
    char ip_buffer[20];

    (void)stacd;
    (void)exinf;

    tk_dly_tsk(500);
    st7567_init();

    while (1) {
        MqttStatus mqtt_status;

        st7567_clear();

        st7567_cursor(0, 0);

        if (!wifi_is_connected()) {
            st7567_print("TASK: WAIT_WIFI");
        } else if (mqtt_get_status() != MQTT_ST_CONNECTED) {
            st7567_print("TASK: WAIT_MQTT");
        } else if (!is_running && !manual_override) {
            st7567_print("TASK: STANDBY");
        } else {
            tm_sprintf((UB *)buffer,
                       (UB *)"TASK: %s%s",
                       robot_action_to_string(current_action),
                       manual_override ? "*" : "");

            st7567_print(buffer);
        }

        st7567_cursor(1, 0);

        if (wifi_is_connected()) {
            wifi_get_ip_str(ip_buffer);

            tm_sprintf((UB *)buffer,
                       (UB *)"WIFI: %s",
                       ip_buffer);
        } else {
            tm_sprintf((UB *)buffer,
                       (UB *)"WIFI: CONNECTING...");
        }

        st7567_print(buffer);

        st7567_cursor(2, 0);

        mqtt_status = mqtt_get_status();

        if (mqtt_status == MQTT_ST_CONNECTED) {
            st7567_print("MQTT: CONNECTED");
        } else if (mqtt_status == MQTT_ST_CONNECTING) {
            st7567_print("MQTT: CONNECTING...");
        } else {
            st7567_print("MQTT: OFFLINE");
        }

        st7567_cursor(3, 0);

        tm_sprintf((UB *)buffer,
                   (UB *)"CODE: [%s] L:%d R:%d",
                   last_barcode,
                   cur_left,
                   cur_right);

        st7567_print(buffer);
        st7567_update();

        tk_dly_tsk(200);
    }
}

/*
 * TASK 3:
 * MQTT telemetry and connection recovery.
 */
void telemetry_mqtt_task(INT stacd, void *exinf) {
    char telemetry[128];

    (void)stacd;
    (void)exinf;

    tk_dly_tsk(2000);

    mqtt_init(MQTT_BROKER_IP,
              MQTT_BROKER_PORT,
              "RoboCarPicoW");

    mqtt_set_callback(on_mqtt_command);

    while (1) {
        if (wifi_is_connected()) {
            MqttStatus status = mqtt_get_status();

            if (status != MQTT_ST_CONNECTED) {
                mqtt_connect();
            } else {
                const char *action_label;

                action_label =
                    (!is_running && !manual_override)
                        ? "STANDBY"
                        : robot_action_to_string(current_action);

                tm_sprintf(
                    (UB *)telemetry,
                    (UB *)
                    "{\"act\":\"%s\",\"code\":\"%s\","
                    "\"l\":%d,\"r\":%d}",
                    action_label,
                    last_barcode,
                    cur_left,
                    cur_right);

                mqtt_publish("robocar/telemetry",
                             telemetry);
                {
                    buddy4_snapshot_t snapshot;
                    uint8_t faults, frame[BUDDY4_WIRE_SIZE];
                    uint64_t now = buddy4_time_us();
                    if (robot_shared_read_imu(now, &snapshot, &faults) &&
                        buddy4_encode(&snapshot, faults, now, frame, sizeof(frame))) {
                        (void)mqtt_publish_binary("robocar/imu", frame, sizeof(frame));
                    }
                }
            }
        }

        tk_dly_tsk(500);
    }
}

EXPORT INT usermain(void) {
    /* Shared storage exists before any producer/consumer starts. */
    motor_init();
    motor_stop();
    if (!robot_shared_init()) {
        tm_printf((UB *)"[IMU] shared mutex creation failed; motors remain stopped.\n");
        for (;;) tk_dly_tsk(1000);
    }

    T_CTSK robocar_config = {
        .tskatr = TA_HLNG | TA_RNG3,
        .task = robocar_task,
        .itskpri = 9,
        .stksz = 1024
    };

    ID robocar_id = tk_cre_tsk(&robocar_config);

    if (robocar_id > 0) {
        tk_sta_tsk(robocar_id, 0);
    }

    T_CTSK display_config = {
        .tskatr = TA_HLNG | TA_RNG3,
        .task = display_task,
        .itskpri = 10,
        .stksz = 1024
    };

    ID display_id = tk_cre_tsk(&display_config);

    if (display_id > 0) {
        tk_sta_tsk(display_id, 0);
    }

    T_CTSK telemetry_config = {
        .tskatr = TA_HLNG | TA_RNG3,
        .task = telemetry_mqtt_task,
        .itskpri = 11,
        .stksz = 2048
    };

    ID telemetry_id =
        tk_cre_tsk(&telemetry_config);

    if (telemetry_id > 0) {
        tk_sta_tsk(telemetry_id, 0);
    }

    T_CTSK imu_config = {
#if TK_SUPPORT_SMP
        .tskatr =
            TA_HLNG | TA_RNG3 | TA_ASSPRC,
        .assprc = TP_PRC1,
#else
        .tskatr = TA_HLNG | TA_RNG3,
#endif
        .task = buddy4_task,
        .itskpri = BUDDY4_TASK_PRIORITY,
        .stksz = 4096
    };

    ID imu_id = tk_cre_tsk(&imu_config);

    if (imu_id <= 0 || tk_sta_tsk(imu_id, 0) < E_OK) {
        tm_printf((UB *)"[IMU] task start failed; startup motion gate stays closed.\n");
    }

    T_CTSK diagnostic_config = {
        .tskatr = TA_HLNG | TA_RNG3,
        .task = buddy4_diagnostics_task,
        .itskpri = 14,
        .stksz = 2048
    };
    ID diagnostic_id = tk_cre_tsk(&diagnostic_config);
    if (diagnostic_id > 0) (void)tk_sta_tsk(diagnostic_id, 0);

    while (1) {
        tk_dly_tsk(1000);
    }

    return 0;
}
