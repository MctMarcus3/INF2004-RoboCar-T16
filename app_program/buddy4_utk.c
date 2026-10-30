#include "buddy4_utk.h"
#include <stdlib.h>
#include <string.h>
#include "buddy4_odometry.h"
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST && !defined(BUDDY4_HOST_TEST)
#include "encoder.h"
#include "robot_hardware.h"
#include "buddy4_runtime.h"
/* The integrated robot's odometry remains owned by the motion task.
 * In isolated IMU test mode only, read the same existing encoder ISR counts.
 * Never publish fabricated processed wheel distances into RobotState. */
static void test_read_raw_encoder(buddy4_odometry_tracker_t *tracker,
                                  imu_odometry_t *out)
{
    EncoderReading r;
    memset(out, 0, sizeof(*out));
    uint64_t stamp = buddy4_time_us(); /* Snapshot before I2C acquisition. */
    encoder_read(&r);                   /* Coherent left/right ISR snapshot. */
    out->timestamp_us = stamp;
    out->left_count = r.left_count;
    out->right_count = r.right_count;
    out->left_counts_per_metre = ROBOT_ENCODER_LEFT_COUNTS_PER_METRE;
    out->right_counts_per_metre = ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE;
    out->valid = ROBOT_ENCODERS_ENABLED && out->left_counts_per_metre &&
                 out->right_counts_per_metre && r.left_invalid != UINT16_MAX &&
                 r.right_invalid != UINT16_MAX &&
                 (!tracker->initialized ||
                  (r.left_invalid == tracker->left_invalid &&
                   r.right_invalid == tracker->right_invalid));
    if (!out->valid && tracker->discontinuities != UINT32_MAX)
        ++tracker->discontinuities;
    out->discontinuities = tracker->discontinuities;
    tracker->left_invalid = r.left_invalid;
    tracker->right_invalid = r.right_invalid;
    tracker->initialized = true;
}
#endif

static void convert_sample(const lsm303dlhc_sample_t *sensor_sample,
                           imu_sample_t *monitor_sample)
{
    memset(monitor_sample,0,sizeof(*monitor_sample));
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
    buddy->report.completed_hump_count =
        buddy->monitor.completed_hump_count;
    buddy->report.height_valid=buddy->monitor.height_valid;
    buddy->report.last_height_valid=buddy->monitor.last_height_valid;
    buddy->report.maximum_height_valid=buddy->monitor.maximum_height_valid;
    buddy->report.current_peak_height_mm=(buddy->monitor.peak_hump_height_um+500U)/1000U;
    buddy->report.hump_result = buddy->monitor.hump_result;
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
    buddy->config.use_encoder_height = 1;
    buddy->config.maximum_hump_duration_ms = 15000; /* Candidate traversal guard. */
    memset(&buddy->odometry_tracker, 0, sizeof(buddy->odometry_tracker));
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST && !defined(BUDDY4_HOST_TEST)
    memset(&buddy->test_encoder_tracker, 0, sizeof(buddy->test_encoder_tracker));
#endif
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

    if ((buddy == NULL) || (!buddy->initialized) || (sample_count < 100U) || (sample_count > UINT16_MAX))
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
        if (!monitor_sample.valid || abs(monitor_sample.ax_mg) > 153 ||
            abs(monitor_sample.ay_mg) > 153 || abs(monitor_sample.az_mg - 1000) > 153)
            return false;
        if (!imu_accel_calibration_add(&calibration, &monitor_sample))
        {
            return false;
        }
        (void)tk_dly_tsk((TMO)sample_period_ms);
    }

    {
        /* Stationary spread <=20 mg (~0.196 m/s^2), per axis. */
        uint64_t n = calibration.sample_count;
        const int32_t sums[3] = {calibration.sum_ax, calibration.sum_ay, calibration.sum_az};
        const uint64_t squares[3] = {calibration.square_ax, calibration.square_ay, calibration.square_az};
        for (unsigned axis = 0; axis < 3; ++axis) {
            uint64_t mean_square = (uint64_t)((int64_t)sums[axis] * sums[axis]);
            if (squares[axis]*n - mean_square > UINT64_C(400)*n*n) return false;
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

    /* Snapshot odometry before I2C acquisition so a motion-task preemption
     * cannot pair this sensor timestamp with future odometry. */
    imu_odometry_t odometry;
    buddy4_read_odometry(&buddy->odometry_tracker, &odometry);
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST && !defined(BUDDY4_HOST_TEST)
    /* Keep raw diagnostic odometry separate from the legacy monitor's
     * experimental height path. No change to the normal robot data owner. */
    imu_odometry_t test_encoder_odometry;
    test_read_raw_encoder(&buddy->test_encoder_tracker, &test_encoder_odometry);
#endif
    if (!lsm303dlhc_read(&buddy->sensor, &sensor_sample))
    {
        return false;
    }

    convert_sample(&sensor_sample, &monitor_sample);
    monitor_sample.odometry = odometry;
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
    /* This is the same coherent odometry snapshot used for the IMU sample,
     * not a second encoder read. Only the Buddy 4 task accesses this field. */
#if !defined(BUDDY4_HOST_TEST)
    buddy->candidate_sample_odometry = test_encoder_odometry;
#else
    buddy->candidate_sample_odometry = odometry;
#endif
#endif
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
