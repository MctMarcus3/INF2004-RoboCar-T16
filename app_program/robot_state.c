#include "robot_state.h"
#include <string.h>
#include "line_follow_test.h"
#include "body_scan.h"

static RobotState g_state;
static ID state_mutex;

BOOL robot_state_init(void)
{
    T_CMTX spec = {0};
    spec.mtxatr = TA_INHERIT;
    state_mutex = tk_cre_mtx(&spec);
    if (state_mutex <= 0)
    {
        return FALSE;
    }
    memset(&g_state, 0, sizeof(g_state));
    g_state.is_running = FALSE;
    g_state.manual_override = FALSE;
    g_state.wifi_connected = FALSE;
    g_state.mqtt_connected = FALSE;
    g_state.ip_addr = 0;

    g_state.current_action = ACT_STOP;
    g_state.last_barcode = ROBOT_BARCODE_NONE;
    g_state.line_left = 0;
    g_state.line_right = 0;

    g_state.front_distance_cm = 0;
    g_state.obstacle_detected = FALSE;
    g_state.safety_stop = TRUE;
    g_state.motor_stopped = TRUE;
#if ROBOT_LINE_FOLLOW_TEST
    g_state.nav_state = NAV_LINE_TEST_READY;
#elif ROBOT_BODY_SCAN
    g_state.nav_state = NAV_BODY_SCAN;
#endif
    g_state.auto_scan_period_offset = 2; /* 2000 ms; explicit opt-in, off after reboot */

    g_state.base_speed_dcms = 150; /* 15.0 cm/s; hardware tuning required */
    g_state.kp_gain = 14000;
    g_state.ki_gain = 0;
    g_state.kd_gain = 150;
    g_state.left_kp_gain = g_state.right_kp_gain = 2200;
    g_state.left_ki_gain = g_state.right_ki_gain = 1200;
    g_state.left_kd_gain = g_state.right_kd_gain = 0;
    return TRUE;
}

/* Task context only. Normal callers release before blocking I/O or delays.
 * Bounded actuator register writes recheck stop/arming under this mutex.
 * Explicit disarmed flash saves interlock arming while both cores are parked. */
void robot_state_lock(void)
{
    (void)tk_loc_mtx(state_mutex, TMO_FEVR);
}
void robot_state_unlock(void)
{
    (void)tk_unl_mtx(state_mutex);
}
RobotState *robot_state_get(void)
{
    return &g_state;
}
