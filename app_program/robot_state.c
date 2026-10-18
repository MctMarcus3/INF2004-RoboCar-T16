#include "robot_state.h"

static RobotState g_state;
static ID g_state_mtx = 0;

void robot_state_init(void) {
    T_CMTX cmtx = { .mtxatr = TA_TFIFO };
    g_state_mtx = tk_cre_mtx(&cmtx);

    g_state.is_running         = FALSE;
    g_state.manual_override    = FALSE;
    g_state.current_action     = ACT_STOP;
    g_state.base_speed         = 32;
    g_state.kp_gain            = 14;
    g_state.kd_gain            = 10;
    g_state.line_left          = 0;
    g_state.line_right         = 0;
    g_state.last_barcode[0]    = 'N';
    g_state.last_barcode[1]    = 'O';
    g_state.last_barcode[2]    = 'N';
    g_state.last_barcode[3]    = 'E';
    g_state.last_barcode[4]    = '\0';
    g_state.servo_angle        = 0;
    g_state.front_distance_cm  = -1;
    g_state.obstacle_detected  = FALSE;
    g_state.height_mm          = 25;  /* Calibrated resting chassis clearance */
    g_state.pitch_deg          = 0;
    g_state.wifi_connected     = FALSE;
    g_state.mqtt_connected     = FALSE;
}

void robot_state_lock(void)   { if (g_state_mtx > 0) tk_loc_mtx(g_state_mtx, TMO_FEVR); }
void robot_state_unlock(void) { if (g_state_mtx > 0) tk_unl_mtx(g_state_mtx); }
RobotState* robot_state_get(void) { return &g_state; }
