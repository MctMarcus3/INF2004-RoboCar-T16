#include "buddy4_utk.h"
#include <stdlib.h>
#include <string.h>

static void convert_sample(const lsm303dlhc_sample_t *sensor_sample, imu_sample_t *monitor_sample)
{
    /* Sensor is mounted 90 degrees relative to the vehicle. */
    monitor_sample->ax_mg = sensor_sample->ay_mg;
    monitor_sample->ay_mg = -sensor_sample->ax_mg;
    monitor_sample->az_mg = sensor_sample->az_mg;

    monitor_sample->mx_mgauss = sensor_sample->my_mgauss;
    monitor_sample->my_mgauss = -sensor_sample->mx_mgauss;
    monitor_sample->mz_mgauss = sensor_sample->mz_mgauss;
    monitor_sample->timestamp_us = sensor_sample->timestamp_us;
    monitor_sample->valid = sensor_sample->valid;
}

static void update_report(buddy4_t *buddy, uint64_t timestamp_us)
{
    buddy->report.roll_cd = buddy->monitor.roll_cd;
    buddy->report.pitch_cd = buddy->monitor.pitch_cd;
    buddy->report.heading_cd = buddy->monitor.heading_cd;
    buddy->report.turn_ddps = buddy->monitor.turn_ddps;
    buddy->report.acceleration_mg = buddy->monitor.acceleration_mg;
    buddy->report.current_height_mm = buddy->monitor.current_hump_height_um / 1000;
    buddy->report.last_height_mm = buddy->monitor.last_completed_hump_height_mm;
    buddy->report.maximum_height_mm = buddy->monitor.maximum_hump_height_mm;
    buddy->report.completed_hump_count = buddy->monitor.completed_hump_count;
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

bool buddy4_calibrate_stationary(buddy4_t *buddy, uint32_t sample_count, uint32_t sample_period_ms)
{
    imu_accel_calibration_t calibration;
    uint32_t index;

    if ((buddy == NULL) || (!buddy->initialized) || (sample_count < 100U) ||
        (sample_count > UINT16_MAX))
    {
        return false;
    }

    imu_accel_calibration_begin(&calibration);
    for (index = 0U; index < sample_count; index++)
    {
        if (!buddy4_calibration_collect(buddy, &calibration, NULL))
        {
            return false;
        }
        (void)tk_dly_tsk((TMO)sample_period_ms);
    }

    return buddy4_calibration_commit(buddy, &calibration);
}

bool buddy4_calibration_collect(buddy4_t *buddy, imu_accel_calibration_t *candidate,
                                uint8_t *reason)
{
    lsm303dlhc_sample_t sensor_sample;
    imu_sample_t monitor_sample;
    if (reason)
    {
        *reason = 2U;
    }
    if (!buddy || !buddy->initialized || !candidate ||
        !lsm303dlhc_read(&buddy->sensor, &sensor_sample))
    {
        return false;
    }
    convert_sample(&sensor_sample, &monitor_sample);
    /* Known-level, stationary one-pose calibration. Candidate bounds do not
     * independently prove a stationary chassis; runtime also checks odometry. */
    if (reason)
    {
        *reason = 3U;
    }
    if (!monitor_sample.valid || abs(monitor_sample.ax_mg) > 153 ||
        abs(monitor_sample.ay_mg) > 153 || abs(monitor_sample.az_mg - 1000) > 153 ||
        !imu_accel_calibration_add(candidate, &monitor_sample))
    {
        return false;
    }
    if (reason)
    {
        *reason = 0U;
    }
    return true;
}

bool buddy4_calibration_commit(buddy4_t *buddy, const imu_accel_calibration_t *candidate)
{
    if (!buddy || !buddy->initialized || !candidate || candidate->sample_count < 100U)
    {
        return false;
    }
    {
        /* Stationary spread <=20 mg (~0.196 m/s^2), per axis. */
        uint64_t n = candidate->sample_count;
        const int32_t sums[3] = {candidate->sum_ax, candidate->sum_ay, candidate->sum_az};
        const uint64_t squares[3] = {candidate->square_ax, candidate->square_ay,
                                     candidate->square_az};
        if (llabs(sums[0]) > (int64_t)153 * (int64_t)n ||
            llabs(sums[1]) > (int64_t)153 * (int64_t)n || sums[2] < (int64_t)847 * (int64_t)n ||
            sums[2] > (int64_t)1153 * (int64_t)n)
        {
            return false;
        }
        for (unsigned axis = 0; axis < 3; ++axis)
        {
            uint64_t mean_square = (uint64_t)((int64_t)sums[axis] * sums[axis]);
            if (squares[axis] * n < mean_square ||
                squares[axis] * n - mean_square > UINT64_C(400) * n * n)
            {
                return false;
            }
        }
    }
    imu_monitor_t proposed = buddy->monitor;
    if (!imu_accel_calibration_finish(&proposed, candidate))
    {
        return false;
    }
    buddy->monitor = proposed;
    buddy->calibrated = true;
    return true;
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
    if (!imu_monitor_update(&buddy->monitor, &buddy->config, &monitor_sample))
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
