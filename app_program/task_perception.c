#include <tk/tkernel.h>
#include "robot_state.h"
#include "servo.h"
#include "ultrasonic.h"
#include "imu.h"

void perception_task(INT stacd, void *exinf) {
    servo_init();
    ultrasonic_init();
    imu_init();

    /* Hold servo steady at 0 deg (center) on boot */
    servo_set_angle(0);

    const INT scan_angles[] = {0, 35, 0, -35};
    INT scan_idx = 0;

    while (1) {
        robot_state_lock();
        RobotState *st = robot_state_get();
        BOOL running = st->is_running;
        robot_state_unlock();

        /* --- STANDBY / PARKED GATE --- */
        if (!running) {
            /* Keep servo parked facing forward */
            servo_set_angle(0);

            /* Take resting forward measurements without panning */
            INT dist = ultrasonic_ping_cm();
            INT height = 0, pitch = 0;
            imu_read_profile(&height, &pitch);

            robot_state_lock();
            st = robot_state_get();
            st->servo_angle = 0;
            st->front_distance_cm = dist;
            st->height_mm = height;
            st->pitch_deg = pitch;
            st->obstacle_detected = (dist > 0 && dist < 15);
            robot_state_unlock();

            /* Rest loop rate while parked */
            tk_dly_tsk(100);
            continue;
        }

        /* --- ACTIVE RUNNING SWEEP --- */
        INT angle = scan_angles[scan_idx];
        servo_set_angle(angle);
        tk_dly_tsk(80); /* Wait for physical servo transit & mechanical settling */

        INT dist = ultrasonic_ping_cm();
        INT height = 0, pitch = 0;
        imu_read_profile(&height, &pitch);

        robot_state_lock();
        st = robot_state_get();
        st->servo_angle = angle;
        st->front_distance_cm = dist;
        st->height_mm = height;
        st->pitch_deg = pitch;

        /* Obstacle trigger: obstacle directly ahead within 15 cm */
        if (dist > 0 && dist < 15 && angle == 0) {
            st->obstacle_detected = TRUE;
        } else {
            st->obstacle_detected = FALSE;
        }
        robot_state_unlock();

        scan_idx = (scan_idx + 1) % 4;
        tk_dly_tsk(40);
    }
}
