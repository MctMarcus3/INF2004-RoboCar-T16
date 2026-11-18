#ifndef B4_OVERTURN_MONITOR_H
#define B4_OVERTURN_MONITOR_H
/* Overturn guard adapter: builds the guard input from the sample that
 * imu_monitor_update() has just ACCEPTED, using the monitor's own bias and
 * corrected magnitude (imu_monitor.c lines 619-626 and 677). Read-only: both
 * pointers are const, so the monitor cannot be changed through this path. */
#include "b4_overturn.h"
#include "imu_monitor.h"

static inline b4_overturn_input_t b4_overturn_input_from_monitor(const imu_monitor_t *m,
                                                                 const imu_sample_t *s)
{
    b4_overturn_input_t in;
    in.ax_mg = (int32_t)s->ax_mg - m->accel_bias_x_mg;
    in.ay_mg = (int32_t)s->ay_mg - m->accel_bias_y_mg;
    in.az_mg = (int32_t)s->az_mg - m->accel_bias_z_mg;
    in.magnitude_mg = m->acceleration_mg;
    in.timestamp_us = s->timestamp_us;
    in.valid = s->valid != 0U;
    return in;
}
#endif
