#include "buddy4.h"

#include <stddef.h>

#include "pico/time.h"

static void convert_sample(const lsm303dlhc_sample_t *sensor_sample,
                           imu_sample_t *monitor_sample)
{
    /*
     * The sensor is mounted 90 degrees relative to the vehicle.
     *
     * Vehicle coordinate system:
     * +X = forward
     * +Y = left
     * +Z = up
     *
     * Sensor Y currently points in the vehicle's forward direction.
     */
    monitor_sample->ax_mps2 = sensor_sample->ay_mps2;
    monitor_sample->ay_mps2 = -sensor_sample->ax_mps2;
    monitor_sample->az_mps2 = sensor_sample->az_mps2;

    /*
     * Apply the same rotation to the magnetometer axes so heading
     * remains consistent with the vehicle coordinate system.
     */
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

bool buddy4_init(buddy4_t *buddy,
                 i2c_inst_t *i2c,
                 uint8_t sda_pin,
                 uint8_t scl_pin)
{
    if ((buddy == NULL) || (i2c == NULL))
    {
        return false;
    }

    imu_monitor_init(&buddy->monitor);
    buddy->config = imu_monitor_default_config();
    buddy->initialized = false;
    buddy->calibrated = false;

    if (!lsm303dlhc_init(&buddy->sensor,
                         i2c,
                         sda_pin,
                         scl_pin,
                         BUDDY4_DEFAULT_I2C_BAUD_HZ))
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
        if (!imu_accel_calibration_add(&calibration, &monitor_sample))
        {
            return false;
        }
        sleep_ms(sample_period_ms);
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
    if ((buddy == NULL) || (!buddy->initialized))
    {
        return NULL;
    }
    return &buddy->report;
}
