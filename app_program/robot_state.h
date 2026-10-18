#ifndef ROBOT_STATE_H_
#define ROBOT_STATE_H_

#include <tk/tkernel.h>
#include "robot_actions.h"

typedef struct {
    /* Motion Control */
    BOOL        is_running;
    BOOL        manual_override;
    RobotAction current_action;
    INT         base_speed;
    INT         kp_gain;
    INT         kd_gain;
    
    /* Sensors */
    UB          line_left;
    UB          line_right;
    char        last_barcode[8];
    
    /* Perception (Ultrasonic & Servo) */
    INT         servo_angle;       /* -60 to +60 deg */
    INT         front_distance_cm; /* -1 if disconnected/timeout */
    BOOL        obstacle_detected;
    
    /* Perception (IMU) */
    INT         height_mm;         /* Estimated chassis clearance */
    INT         pitch_deg;         /* Ground inclination */
    
    /* Network */
    BOOL        wifi_connected;
    BOOL        mqtt_connected;
    char        ip_addr[16];
} RobotState;

void robot_state_init(void);
void robot_state_lock(void);
void robot_state_unlock(void);
RobotState* robot_state_get(void);

#endif /* ROBOT_STATE_H_ */
