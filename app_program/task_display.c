#include "robot_hardware.h"
#if !BUDDY1
#include "buddy4_kernel.h"
#include <tm/tmonitor.h>

#include "robot_actions.h"
#include "robot_state.h"
#include "sh1106.h"
#include "task_display.h"
#include "robot_hardware.h"
#if !ROBOT_OFFLINE_TEST
#include "wifi_credentials.h"
#endif
#include "buddy4_runtime.h"
#include "robot_shared.h"
#include "encoder.h"
#include "offline_test.h"
#if ROBOT_WHEEL_SPEED_TEST
#define TEST_MODE_PREFIX "SPEED:"
#else
#define TEST_MODE_PREFIX "OFFLINE:"
#endif
#if !ROBOT_OFFLINE_TEST
#ifndef WIFI_SSID
#define WIFI_SSID UTK_WIFI_SSID
#endif
#endif

void display_task(INT stacd, void *exinf)
{
    (void)stacd;
    (void)exinf;

    tk_dly_tsk(500);
    sh1106_init();

    char buf[64];
#if !ROBOT_OFFLINE_TEST
    char ssid_label[13];
    unsigned ssid_i = 0;
    while (ssid_i < 12U && WIFI_SSID[ssid_i])
    {
        ssid_label[ssid_i] = WIFI_SSID[ssid_i];
        ssid_i++;
    }
    ssid_label[ssid_i] = '\0';
#endif
    struct
    {
        unsigned char phase : 2;
    } animation = {0};
    const char spinner[] = {'|', '/', '-', '\\'};

    while (1)
    {
        RobotState local;
        robot_state_lock();
        local = *robot_state_get();
        robot_state_unlock();
        RobotState *st = &local;
#if !ROBOT_WHEEL_SPEED_TEST
        buddy4_snapshot_t imu_data;
        uint8_t imu_faults;
        BOOL imu_ok = robot_shared_read_imu(buddy4_time_us(), &imu_data, &imu_faults) &&
                      (imu_data.flags & IMU_VALID) && !(imu_data.flags & IMU_STALE);
#endif

        sh1106_clear();

        /* Line 0: Top Status & Heartbeat */
        sh1106_cursor(0, 0);
#if ROBOT_OFFLINE_TEST
        switch (st->offline_phase)
        {
        case OFFLINE_DELAY:
            sh1106_print(TEST_MODE_PREFIX " START DELAY");
            break;
        case OFFLINE_RUN:
            sh1106_print(TEST_MODE_PREFIX " RUNNING");
            break;
        case OFFLINE_DONE:
            sh1106_print(TEST_MODE_PREFIX " TEST DONE");
            break;
        default:
            sh1106_print(TEST_MODE_PREFIX " WAIT SENSOR");
            break;
        }
#else
        switch (st->wifi_phase)
        {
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
            if (!st->mqtt_connected)
            {
                sh1106_print("TASK: WAIT_MQTT");
            }
            else if (st->obstacle_detected)
            {
                sh1106_print("TASK: OBSTACLE!");
            }
            else if (!st->is_running && !st->manual_override)
            {
                sh1106_print("TASK: STANDBY");
            }
            else
            {
                tm_sprintf((UB *)buf, (UB *)"TASK: %s%s",
                           robot_action_to_string(st->current_action),
                           st->manual_override ? "*" : "");
                sh1106_print(buf);
            }
            break;
        }
#endif

        /* Top-Right Heartbeat Spinner */
        char hb[2] = {spinner[animation.phase], '\0'};
        sh1106_cursor(0, 20);
        sh1106_print(hb);

        /* Line 1: Wi-Fi Target / IP with live elapsed timer */
        sh1106_cursor(1, 0);
#if ROBOT_OFFLINE_TEST
        tm_sprintf((UB *)buf, (UB *)"D:%us U:%lus R:%u%s", st->offline_delay_seconds,
                   (UW)((buddy4_time_us() / 1000000U) % 1000U), st->offline_delay_resets,
                   st->offline_delay_resets == 15U ? "+" : "");
        sh1106_print(buf);
#else
        if (st->wifi_connected && st->ip_addr != 0)
        {
            tm_sprintf((UB *)buf, (UB *)"IP  : %u.%u.%u.%u", st->ip_addr >> 24U,
                       (st->ip_addr >> 16U) & 255U, (st->ip_addr >> 8U) & 255U, st->ip_addr & 255U);
        }
        else
        {
            tm_sprintf((UB *)buf, (UB *)"SSID: %s (%lus)", ssid_label, (UW)st->wifi_elapsed_sec);
        }
        sh1106_print(buf);
#endif

        /* Line 2: Link Diagnostics */
        sh1106_cursor(2, 0);
#if ROBOT_OFFLINE_TEST
        if (st->offline_phase == OFFLINE_DONE)
        {
            switch (st->offline_stop_reason)
            {
            case OFFLINE_STOP_TIME:
                sh1106_print("STOP: TIME LIMIT");
                break;
            case OFFLINE_STOP_ENCODER:
                sh1106_print("STOP: ENCODER DATA");
                break;
            case OFFLINE_STOP_STALL:
                sh1106_print("STOP: MOTOR STALL");
                break;
            case OFFLINE_STOP_OBSTACLE:
                sh1106_print("STOP: OBSTACLE");
                break;
            case OFFLINE_STOP_IMU:
                sh1106_print("STOP: IMU");
                break;
            case OFFLINE_STOP_ACTION:
                sh1106_print("STOP: BARCODE/CMD");
                break;
            default:
                sh1106_print("STOP: TEST DONE");
                break;
            }
        }
#if !ROBOT_WHEEL_SPEED_TEST
        else if (!imu_ok || !(imu_data.flags & IMU_CALIBRATED))
        {
            sh1106_print("WAIT: IMU CAL");
        }
#endif
        else if (!st->encoder_calibrated || !st->encoder_valid)
        {
            sh1106_print("WAIT: ENCODERS");
        }
        else if (st->obstacle_detected)
        {
            sh1106_print("STOP: OBSTACLE");
        }
        else if (st->offline_phase == OFFLINE_DELAY && st->offline_delay_resets != 0)
        {
            switch (st->offline_delay_reset_reason)
            {
            case OFFLINE_STOP_ENCODER:
                sh1106_print("RESTARTED: ENC DATA");
                break;
            case OFFLINE_STOP_STALL:
                sh1106_print("RESTARTED: STALL");
                break;
            case OFFLINE_STOP_OBSTACLE:
                sh1106_print("RESTARTED: OBSTACLE");
                break;
            case OFFLINE_STOP_IMU:
                sh1106_print("RESTARTED: IMU");
                break;
            default:
                sh1106_print("RESTARTED: INPUT");
                break;
            }
        }
        else
        {
            sh1106_print(ROBOT_WHEEL_SPEED_TEST ? "ENCODERS READY" : "ENC + IMU READY");
        }
#else
        if (!st->wifi_connected)
        {
            if (st->wifi_phase == WIFI_PHASE_WAIT_DHCP)
            {
                sh1106_print("LINK: AP OK -> GET IP");
            }
            else if (st->wifi_phase == WIFI_PHASE_JOINING)
            {
                sh1106_print("LINK: WPA HANDSHAKE");
            }
            else if (st->wifi_phase == WIFI_PHASE_NO_SSID)
            {
                sh1106_print("HINT: CHECK 2.4G CH");
            }
            else
            {
                sh1106_print("LINK: CONNECTING...");
            }
        }
        else
        {
            sh1106_print(st->mqtt_connected ? "MQTT: CONNECTED" : "MQTT: CONNECTING...");
        }
#endif

        /* Line 3: Ultrasonic & Height Sensors */
        sh1106_cursor(3, 0);
#if ROBOT_OFFLINE_TEST
        tm_sprintf((UB *)buf, (UB *)"PWM L:%d R:%d", (INT)st->left_pwm, (INT)st->right_pwm);
        sh1106_print(buf);
#else
        if (st->front_distance_cm > 0)
        {
            tm_sprintf((UB *)buf, (UB *)"US: %dcm", st->front_distance_cm);
        }
        else
        {
            tm_sprintf((UB *)buf, (UB *)"US: --");
        }
        sh1106_print(buf);
#endif

        /* Line 4: Barcode & IR Line Sensors */
        sh1106_cursor(4, 0);
#if ROBOT_WHEEL_SPEED_TEST
        tm_sprintf((UB *)buf, (UB *)"TGT %d.%d/%d.%d cm/s", (INT)st->left_target_dcms / 10,
                   (INT)st->left_target_dcms % 10, (INT)st->right_target_dcms / 10,
                   (INT)st->right_target_dcms % 10);
#else
        tm_sprintf((UB *)buf, (UB *)"CODE: [%c] L:%d R:%d", robot_barcode_char(st->last_barcode),
                   st->line_left, st->line_right);
#endif
        sh1106_print(buf);

        /* Line 5: System Operational State */
        sh1106_cursor(5, 0);
        tm_sprintf((UB *)buf, (UB *)"ENC %lu/%lu", (UW)st->left_encoder_count,
                   (UW)st->right_encoder_count);
        sh1106_print(buf);

        /* Line 6: Real IMU data; height remains experimental. */
        sh1106_cursor(6, 0);
#if ROBOT_WHEEL_SPEED_TEST
        tm_sprintf((UB *)buf, (UB *)"BAD L:%u R:%u", st->left_encoder_invalid,
                   st->right_encoder_invalid);
#else
        if (imu_ok)
        {
            tm_sprintf((UB *)buf, (UB *)"P:%d R:%d H*:%d", imu_data.pitch_cd / 100,
                       imu_data.roll_cd / 100, imu_data.current_height_mm);
        }
        else
        {
            tm_sprintf((UB *)buf, (UB *)"IMU: UNAVAILABLE");
        }
#endif
        animation.phase++;
        sh1106_print(buf);

        sh1106_cursor(7, 0);
        if (!st->encoder_calibrated)
        {
            unsigned levels = encoder_gpio_levels();
            tm_sprintf((UB *)buf, (UB *)"CAL AB L:%u%u R:%u%u", (levels >> 1U) & 1U, levels & 1U,
                       (levels >> 3U) & 1U, (levels >> 2U) & 1U);
            sh1106_print(buf);
        }
        else if (!st->encoder_valid)
        {
            sh1106_print("ENC: NO SPEED DATA");
        }
        else
        {
            INT left = st->left_speed_dcms < 0 ? -st->left_speed_dcms : st->left_speed_dcms;
            INT right = st->right_speed_dcms < 0 ? -st->right_speed_dcms : st->right_speed_dcms;
            tm_sprintf((UB *)buf, (UB *)"cm/s %s%d.%d/%s%d.%d", st->left_speed_dcms < 0 ? "-" : "",
                       left / 10, left % 10, st->right_speed_dcms < 0 ? "-" : "", right / 10,
                       right % 10);
            sh1106_print(buf);
        }

        sh1106_update();
        tk_dly_tsk(200);
    }
}
#else
#include "buddy4_kernel.h"
#include <tm/tmonitor.h>
#include "buddy4_runtime.h"
#include "robot_shared.h"
#include "robot_state.h"
#include "sh1106.h"
#include "task_display.h"

void display_task(INT code, void *argument)
{
    (void)code;
    (void)argument;
    (void)tk_dly_tsk(500);
    sh1106_init();
    for (;;)
    {
        RobotState state;
        buddy4_snapshot_t imu;
        uint8_t faults = 0U;
        robot_state_lock();
        state = *robot_state_get();
        robot_state_unlock();
        bool imu_available = robot_shared_read_imu(buddy4_time_us(), &imu, &faults);
        char text[40];
        sh1106_clear();
        sh1106_cursor(0, 0);
        tm_sprintf((UB *)text, (UB *)"%s NAV:%u",
                   state.manual_override ? "MANUAL"
                   : state.is_running    ? "ARMED"
                                         : "DISARMED",
                   state.nav_state);
        sh1106_print(text);
        sh1106_cursor(1, 0);
#if ROBOT_LINE_FOLLOW_TEST
        sh1106_print("LINE TEST 5s NO AVOID");
#else
        sh1106_print(state.ultrasonic_enabled ? "SONAR ENABLED" : "SONAR DISABLED");
#endif
        sh1106_cursor(2, 0);
        tm_sprintf((UB *)text, (UB *)"WIFI:%s MQTT:%s", state.wifi_connected ? "UP" : "DOWN",
                   state.mqtt_connected ? "UP" : "DOWN");
        sh1106_print(text);
        sh1106_cursor(3, 0);
        tm_sprintf((UB *)text, (UB *)"IR:%u/%u CODE:%c F:%02x", state.line_left, state.line_right,
                   robot_barcode_char((uint8_t)state.last_barcode), faults);
        sh1106_print(text);
        sh1106_cursor(4, 0);
        if (state.encoder_valid)
        {
            int left = state.left_speed_dcms, right = state.right_speed_dcms;
            unsigned lm = (unsigned)(left < 0 ? -left : left);
            unsigned rm = (unsigned)(right < 0 ? -right : right);
            tm_sprintf((UB *)text, (UB *)"cm/s %s%u.%u/%s%u.%u", left < 0 ? "-" : "", lm / 10U,
                       lm % 10U, right < 0 ? "-" : "", rm / 10U, rm % 10U);
            sh1106_print(text);
        }
        else
        {
            sh1106_print("ENCODER NOT READY");
        }
        sh1106_cursor(5, 0);
        if (state.range_valid)
        {
            tm_sprintf((UB *)text, (UB *)"RANGE:%ucm SCAN:%u", state.front_distance_cm,
                       state.scan_phase);
            sh1106_print(text);
        }
        else
        {
            sh1106_print("RANGE UNKNOWN");
        }
        sh1106_cursor(6, 0);
        if (imu_available && (imu.flags & IMU_VALID) && imu.height_valid)
        {
            tm_sprintf((UB *)text, (UB *)"HUMP MAX:%umm EXP", imu.maximum_height_mm);
            sh1106_print(text);
        }
        else
        {
            sh1106_print("IMU / HEIGHT WAIT");
        }
        sh1106_cursor(7, 0);
#if ROBOT_LINE_FOLLOW_TEST
        sh1106_print("LOCAL GP20/GP21 ONLY");
#elif ROBOT_MQTT_MANUAL_TEST
        sh1106_print("GP20 ENABLE GP21 STOP");
#else
        sh1106_print("GP20 START GP21 STOP");
#endif
        sh1106_update();
        (void)tk_dly_tsk(200);
    }
}
#endif
