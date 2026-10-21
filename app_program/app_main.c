#include <tk/tkernel.h>
#include <tm/tmonitor.h>

#include "st7567.h"
#include "motor.h"
#include "line_sensor.h"
#include "barcode.h"
#include "robot_actions.h"
#include "mqtt_client.h"
#include "wifi_credentials.h"
#include "buddy4_utk.h"

#define RP_TIMER_RAWL 0x40054028

#define SWAP_LINE_SENSORS   0

/* --- Buddy 4 IMU Parameters --- */
#define IMU_SAMPLE_PERIOD_MS       10U
#define IMU_PRINT_PERIOD_SAMPLES   10U
#define IMU_TASK_STACK_SIZE        4096U

typedef struct {
    const UB *sign;
    UINT whole;
    UINT fraction;
} fixed_value_t;

static buddy4_t buddy4;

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

    motor_init();
    line_sensor_init();
    barcode_init();
    robot_actions_init();

    motor_stop();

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
            }
        }

        tk_dly_tsk(500);
    }
}

/*
 * Convert a float into separate whole and fractional values.
 * This is needed because tm_printf does not support %f.
 */
static fixed_value_t fixed_value(float value, UINT scale) {
    fixed_value_t converted;
    long scaled;
    unsigned long magnitude;

    scaled =
        (long)((value * (float)scale) +
               ((value >= 0.0F) ? 0.5F : -0.5F));

    if (scaled < 0) {
        converted.sign = (const UB *)"-";
        magnitude = (unsigned long)(-scaled);
    } else {
        converted.sign = (const UB *)"";
        magnitude = (unsigned long)scaled;
    }

    converted.whole = (UINT)(magnitude / scale);
    converted.fraction = (UINT)(magnitude % scale);

    return converted;
}

static void print_imu_report(
    const buddy4_report_t *report
) {
    fixed_value_t pitch =
        fixed_value(report->pitch_deg, 100U);

    fixed_value_t roll =
        fixed_value(report->roll_deg, 100U);

    fixed_value_t heading =
        fixed_value(report->heading_deg, 100U);

    fixed_value_t turn =
        fixed_value(report->turn_rate_dps, 100U);

    fixed_value_t acceleration =
        fixed_value(report->acceleration_magnitude_g,
                    100U);

    fixed_value_t current =
        fixed_value(report->current_hump_height_m,
                    1000U);

    fixed_value_t last =
        fixed_value(report->last_hump_height_m,
                    1000U);

    fixed_value_t maximum =
        fixed_value(report->maximum_hump_height_m,
                    1000U);

    tm_printf(
        (UB *)
        "pitch=%s%u.%02u "
        "roll=%s%u.%02u "
        "heading=%s%u.%02u "
        "turn=%s%u.%02u "
        "acc=%s%u.%02ug "
        "state=%s "
        "event=%s "
        "collision=%s "
        "current=%s%u.%03um "
        "last=%s%u.%03um "
        "max=%s%u.%03um\n",

        pitch.sign,
        pitch.whole,
        pitch.fraction,

        roll.sign,
        roll.whole,
        roll.fraction,

        heading.sign,
        heading.whole,
        heading.fraction,

        turn.sign,
        turn.whole,
        turn.fraction,

        acceleration.sign,
        acceleration.whole,
        acceleration.fraction,

        (UB *)imu_hump_state_name(report->hump_state),
        (UB *)imu_motion_event_name(report->motion_event),

        report->collision_detected
            ? (UB *)"yes"
            : (UB *)"no",

        current.sign,
        current.whole,
        current.fraction,

        last.sign,
        last.whole,
        last.fraction,

        maximum.sign,
        maximum.whole,
        maximum.fraction);
}

/*
 * TASK 4:
 * Buddy 4 LSM303DLHC IMU.
 *
 * I2C0:
 * SDA = GP4
 * SCL = GP5
 */
static void buddy4_imu_task(INT stacd, void *exinf) {
    const buddy4_report_t *report;
    UW print_counter = 0U;

    (void)stacd;
    (void)exinf;

    /*
     * Give the USB serial console and the other system
     * components time to start.
     */
    tk_dly_tsk(1000);

    tm_printf((UB *)"\n=== Buddy 4 IMU ===\n");

    tm_printf((UB *)"I2C0: SDA=GP%u, SCL=GP%u\n",
              BUDDY4_DEFAULT_SDA_PIN,
              BUDDY4_DEFAULT_SCL_PIN);

    if (!buddy4_init(&buddy4)) {
        tm_printf(
            (UB *)
            "ERROR: LSM303DLHC not detected; "
            "check power and GP4/GP5.\n");

        while (1) {
            tk_dly_tsk(1000);
        }
    }

    tm_printf(
        (UB *)
        "Keep the vehicle still and level "
        "for calibration...\n");

    if (!buddy4_calibrate_stationary(
            &buddy4,
            BUDDY4_CALIBRATION_SAMPLES,
            IMU_SAMPLE_PERIOD_MS)) {
        tm_printf((UB *)
                  "ERROR: IMU calibration failed\n");

        while (1) {
            tk_dly_tsk(1000);
        }
    }

    tm_printf((UB *)"Calibration complete\n");

    while (1) {
        if (!buddy4_update(&buddy4)) {
            tm_printf(
                (UB *)
                "WARN: IMU sensor read/update failed\n");

            tk_dly_tsk(IMU_SAMPLE_PERIOD_MS);
            continue;
        }

        report = buddy4_get_report(&buddy4);
        print_counter++;

        if (report != NULL &&
            print_counter >= IMU_PRINT_PERIOD_SAMPLES) {
            print_counter = 0U;
            print_imu_report(report);
        }

        if (report != NULL &&
            report->hump_completed) {
            fixed_value_t height =
                fixed_value(
                    report->last_hump_height_m,
                    1000U);

            fixed_value_t highest =
                fixed_value(
                    report->maximum_hump_height_m,
                    1000U);

            tm_printf(
                (UB *)
                "HUMP_COMPLETE: "
                "number=%u "
                "height=%s%u.%03um "
                "highest=%s%u.%03um\n",

                (UINT)report->completed_hump_count,

                height.sign,
                height.whole,
                height.fraction,

                highest.sign,
                highest.whole,
                highest.fraction);
        }

        tk_dly_tsk(IMU_SAMPLE_PERIOD_MS);
    }
}

EXPORT INT usermain(void) {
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
        .task = buddy4_imu_task,
        .itskpri = 8,
        .stksz = IMU_TASK_STACK_SIZE
    };

    ID imu_id = tk_cre_tsk(&imu_config);

    if (imu_id > 0) {
        tk_sta_tsk(imu_id, 0);
    }

    while (1) {
        tk_dly_tsk(1000);
    }

    return 0;
}