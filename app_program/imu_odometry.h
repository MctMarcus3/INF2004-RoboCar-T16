#ifndef IMU_ODOMETRY_H
#define IMU_ODOMETRY_H
#include <stdint.h>
/* Coherent motion-owner snapshot. Counts wrap modulo 2^32; forward positive. */
typedef struct {
    uint64_t timestamp_us;
    uint32_t left_count, right_count;
    uint32_t discontinuities; /* shared publisher increments on invalid intervals */
    uint32_t left_counts_per_metre, right_counts_per_metre;
    unsigned int valid : 1;
} imu_odometry_t;
#endif
