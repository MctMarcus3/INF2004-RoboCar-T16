#ifndef BUDDY4_ODOMETRY_H
#define BUDDY4_ODOMETRY_H
#include "imu_odometry.h"
#include <stdbool.h>

/* Owned exclusively by the IMU task. Encoder fault policy remains with motion. */
typedef struct {
    uint16_t left_invalid;
    uint16_t right_invalid;
    uint32_t discontinuities;
    bool initialized : 1;
} buddy4_odometry_tracker_t;

void buddy4_read_odometry(buddy4_odometry_tracker_t *tracker, imu_odometry_t *out);
#endif
