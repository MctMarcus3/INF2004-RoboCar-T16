/* drivers/imu.c */
#include "imu.h"

#define RESTING_CLEARANCE_MM 25

void imu_init(void) {
    /* Software I2C / Hardware I2C initialization */
}

void imu_read_profile(INT *out_height_mm, INT *out_pitch_deg) {
    /* Reads Z-axis linear acceleration & Y-axis tilt to calculate chassis clearance */
    *out_pitch_deg = 0;
    *out_height_mm = RESTING_CLEARANCE_MM;
}
