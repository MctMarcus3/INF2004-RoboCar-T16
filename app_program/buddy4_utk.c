#include "buddy4_utk.h"
#include <math.h>
#include <string.h>

static void convert_sample(const lsm303dlhc_sample_t *sensor_sample,
                           imu_sample_t *monitor_sample)
{
    /* Sensor is mounted 90 degrees relative to the vehicle. */
    monitor_sample->ax_mps2 = sensor_sample->ay_mps2;
    monitor_sample->ay_mps2 = -sensor_sample->ax_mps2;
    monitor_sample->az_mps2 = sensor_sample->az_mps2;

    monitor_sample->mx_gauss = sensor_sample->my_gauss;
    monitor_sample->my_gauss = -sensor_sample->mx_gauss;
    monitor_sample->mz_gauss = sensor_sample->mz_gauss;
    monitor_sample->timestamp_us = sensor_sample->timestamp_us;
}

static void update_report(buddy4_t *buddy, uint64_t timestamp_us)
{
    buddy->report.roll_deg = buddy->monitor.roll_deg;
    buddy->report.pitch_deg = buddy->monitor.pitch_deg;
    buddy->report.heading_deg = buddy->monitor.heading_deg;
    buddy->report.turn_rate_dps = buddy->monitor.turn_rate_dps;
    buddy->report.acceleration_magnitude_g =
        buddy->monitor.acceleration_magnitude_g;
    buddy->report.current_hump_height_m =
        buddy->monitor.current_hump_height_m;
    buddy->report.last_hump_height_m =
        buddy->monitor.last_completed_hump_height_m;
    buddy->report.maximum_hump_height_m =
        buddy->monitor.maximum_hump_height_m;
    buddy->report.completed_hump_count =
        buddy->monitor.completed_hump_count;
    buddy->report.hump_state = buddy->monitor.hump_state;
    buddy->report.motion_event = buddy->monitor.motion_event;
    buddy->report.collision_detected = buddy->monitor.collision_detected;
    buddy->report.hump_completed = buddy->monitor.hump_completed;
    buddy->report.timestamp_us = timestamp_us;
}

bool buddy4_init(buddy4_t *buddy)
{
    if (buddy == NULL)
    {
        return false;
    }

    memset(&buddy->report, 0, sizeof(buddy->report));
    imu_monitor_init(&buddy->monitor);
    buddy->config = imu_monitor_default_config();
    buddy->initialized = false;
    buddy->calibrated = false;

    if (!lsm303dlhc_init(&buddy->sensor, BUDDY4_I2C_DEVICE_NAME))
    {
        return false;
    }

    buddy->initialized = true;
    return true;
}

bool buddy4_calibrate_stationary(buddy4_t *buddy,
                                 uint32_t sample_count,
                                 uint32_t sample_period_ms)
{
    imu_accel_calibration_t calibration;
    lsm303dlhc_sample_t sensor_sample;
    imu_sample_t monitor_sample;
    uint32_t index;
    double sums[3] = {0.0, 0.0, 0.0};
    double squares[3] = {0.0, 0.0, 0.0};

    if ((buddy == NULL) || (!buddy->initialized) || (sample_count < 100U))
    {
        return false;
    }

    imu_accel_calibration_begin(&calibration);
    for (index = 0U; index < sample_count; index++)
    {
        if (!lsm303dlhc_read(&buddy->sensor, &sensor_sample))
        {
            return false;
        }

        convert_sample(&sensor_sample, &monitor_sample);
        /* Known level pose: preserve gravity on Z. Reject obvious motion,
         * inversion or tilted startup instead of calibrating it away.
         * Candidate bounds, not a proof that the car is stationary. */
        if (!isfinite(monitor_sample.ax_mps2) || !isfinite(monitor_sample.ay_mps2) ||
            !isfinite(monitor_sample.az_mps2) ||
            fabsf(monitor_sample.ax_mps2) > 1.5F ||
            fabsf(monitor_sample.ay_mps2) > 1.5F ||
            fabsf(monitor_sample.az_mps2 - 9.80665F) > 1.5F) return false;
        {
            const float v[3] = {monitor_sample.ax_mps2, monitor_sample.ay_mps2,
                                monitor_sample.az_mps2};
            unsigned axis;
            for (axis = 0; axis < 3; axis++) {
                sums[axis] += v[axis];
                squares[axis] += (double)v[axis] * v[axis];
            }
        }
        if (!imu_accel_calibration_add(&calibration, &monitor_sample))
        {
            return false;
        }
        (void)tk_dly_tsk((TMO)sample_period_ms);
    }

    {
        unsigned axis;
        for (axis = 0; axis < 3; axis++) {
            double mean = sums[axis] / sample_count;
            double variance = squares[axis] / sample_count - mean * mean;
            if (variance > 0.04) return false; /* stddev <= 0.2 m/s^2 */
        }
    }
    buddy->calibrated =
        imu_accel_calibration_finish(&buddy->monitor, &calibration);
    return buddy->calibrated;
}

bool buddy4_update(buddy4_t *buddy)
{
    lsm303dlhc_sample_t sensor_sample;
    imu_sample_t monitor_sample;

    if ((buddy == NULL) || (!buddy->initialized) || (!buddy->calibrated))
    {
        return false;
    }

    if (!lsm303dlhc_read(&buddy->sensor, &sensor_sample))
    {
        return false;
    }

    convert_sample(&sensor_sample, &monitor_sample);
    if (!imu_monitor_update(&buddy->monitor,
                            &buddy->config,
                            &monitor_sample))
    {
        return false;
    }

    update_report(buddy, sensor_sample.timestamp_us);
    return true;
}

const buddy4_report_t *buddy4_get_report(const buddy4_t *buddy)
{
    if ((buddy == NULL) || (!buddy->initialized) || (!buddy->calibrated) ||
        (!buddy->monitor.initialized))
    {
        return NULL;
    }
    return &buddy->report;
}
