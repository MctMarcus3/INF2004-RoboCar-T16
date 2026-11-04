#ifndef HUMP_HEIGHT_H
#define HUMP_HEIGHT_H
#include "imu_odometry.h"
#include <stdbool.h>
#define HEIGHT_ODOMETRY_MAX_AGE_US 100000U
/* Candidate physical guard: 2 m/s, plus two counts of quantization per wheel. */
typedef struct {
    imu_odometry_t previous;
    signed int previous_pitch_cd : 15;
    signed int height_um : 21;
    unsigned int peak_um : 20;
    signed int travel_um : 29; /* +/-268 m guard */
    unsigned int reverse_um : 14; /* saturates at 15000 um */
    unsigned int valid : 1;
} hump_height_t;
void hump_height_begin(hump_height_t *h, const imu_odometry_t *o, uint64_t now, int pitch);
void hump_height_step(hump_height_t *h, const imu_odometry_t *o, uint64_t now, int pitch, unsigned limit_mm);
#endif
