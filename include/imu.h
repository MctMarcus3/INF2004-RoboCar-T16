#ifndef IMU_H
#define IMU_H

#include <stdbool.h>

typedef struct
{
    float accel_x;
    float accel_y;
    float accel_z;

    float mag_x;
    float mag_y;
    float mag_z;
} imu_data_t;

bool imu_init(void);

bool imu_read(imu_data_t *data);

#endif