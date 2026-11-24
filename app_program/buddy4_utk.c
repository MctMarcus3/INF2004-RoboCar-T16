#include "buddy4_utk.h"
#include "b4_overturn_monitor.h"
#include <stdlib.h>
#include <string.h>
#include "buddy4_odometry.h"
#include "buddy4_data.h"
#include "buddy4_runtime.h" /* buddy4_time_us(), BUDDY4_CAL_REASON_TIMEOUT */
#include "robot_hardware.h"
/* The startup search must leave room for a rejected window plus a full one. */
_Static_assert(BUDDY4_STARTUP_CAL_BUDGET_MS / IMU_PERIOD_MS >= 2U * BUDDY4_CALIBRATION_SAMPLES &&
               BUDDY4_STARTUP_CAL_BUDGET_MS / IMU_PERIOD_MS <= UINT16_MAX,
               "BUDDY4_STARTUP_CAL_BUDGET_MS must allow two 200-sample windows at IMU_PERIOD_MS");
/* Outside this range every roll-led height would be unavailable. */
_Static_assert(BUDDY4_KINC_IMU_HEIGHT_MM >= IMU_KINC_MIN_HEIGHT_MM &&
               BUDDY4_KINC_IMU_HEIGHT_MM <= IMU_KINC_MAX_HEIGHT_MM,
               "BUDDY4_KINC_IMU_HEIGHT_MM must be the IMU height above the floor, 10..300 mm");
_Static_assert(BUDDY4_ROLL_TRACK_WIDTH_MM >= 1U && BUDDY4_ROLL_TRACK_WIDTH_MM <= IMU_ROLL_TRACK_MAX_MM,
               "BUDDY4_ROLL_TRACK_WIDTH_MM must be the wheel-centre spacing, 1..400 mm");
/* The ranges b4_overturn_config_valid() accepts. */
_Static_assert(BUDDY4_OVERTURN_ENTER_TILT_CD >= 1U && BUDDY4_OVERTURN_ENTER_TILT_CD <= 17999U &&
               BUDDY4_OVERTURN_CLEAR_TILT_CD >= 1U &&
               BUDDY4_OVERTURN_CLEAR_TILT_CD < BUDDY4_OVERTURN_ENTER_TILT_CD &&
               BUDDY4_OVERTURN_BAND_MG >= 1U && BUDDY4_OVERTURN_BAND_MG <= 750U &&
               BUDDY4_OVERTURN_MAX_GAP_MS >= 1U && BUDDY4_OVERTURN_ENTER_HOLD_MS <= 65535U &&
               BUDDY4_OVERTURN_CLEAR_HOLD_MS <= 65535U,
               "BUDDY4_OVERTURN_* settings outside the overturn guard's accepted ranges");
static const b4_overturn_config_t overturn_config = {
    .enter_tilt_cd = BUDDY4_OVERTURN_ENTER_TILT_CD,
    .clear_tilt_cd = BUDDY4_OVERTURN_CLEAR_TILT_CD,
    .enter_hold_ms = BUDDY4_OVERTURN_ENTER_HOLD_MS,
    .clear_hold_ms = BUDDY4_OVERTURN_CLEAR_HOLD_MS,
    .quasi_static_mg = BUDDY4_OVERTURN_BAND_MG,
    .max_gap_ms = BUDDY4_OVERTURN_MAX_GAP_MS,
};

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
    buddy->report.overturn_active = buddy->overturn.unsafe;
    buddy->report.hump_completed = buddy->monitor.hump_completed;
    buddy->report.hump_active = buddy->monitor.hump_sequence_active;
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
    /* EXPERIMENTAL: chassis track width is provisional in robot_hardware.h.
     * Measure actual wheel-centre spacing before evaluating accuracy. */
    imu_monitor_config_set_roll_track_width_mm(&buddy->config, BUDDY4_ROLL_TRACK_WIDTH_MM);
    buddy->config.maximum_hump_duration_ms = 15000; /* Candidate traversal guard. */
    /* Roll-led hump height (KINc); see buddy4_utk.h. */
    imu_monitor_config_set_kinc_imu_height_mm(&buddy->config, BUDDY4_KINC_IMU_HEIGHT_MM);
    memset(&buddy->odometry_tracker, 0, sizeof(buddy->odometry_tracker));
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
    memset(&buddy->test_encoder_tracker, 0, sizeof(buddy->test_encoder_tracker));
#endif
    buddy->initialized = false;
    buddy->calibrated = false;
    buddy->init_attempts = 0;
    buddy->startup_cal_attempts = 0;
    buddy->startup_cal_reason = 0;
    buddy->startup_cal_accepted = 0;
    memset(&buddy->startup_cal_rejected, 0, sizeof(buddy->startup_cal_rejected));
    buddy->startup_cal_ax_mg = 0;
    buddy->startup_cal_ay_mg = 0;
    buddy->startup_cal_az_mg = 0;
    /* Starts as "not confirmed upright" (unsafe). Settings are checked at
     * build time, so a rejection here is not expected; it fails start-up. */
    if (!b4_overturn_init(&buddy->overturn, &overturn_config))
    {
        return false;
    }

    /* Only at boot, before the periodic IMU release handler is created.
     * Every failed driver attempt closes its I2C handle before retrying. */
    for (unsigned attempt = 0; attempt < BUDDY4_INIT_MAX_ATTEMPTS; ++attempt)
    {
        buddy->init_attempts = (uint8_t)(attempt + 1U);
        if (lsm303dlhc_init(&buddy->sensor, BUDDY4_I2C_DEVICE_NAME))
        {
            buddy->initialized = true;
            return true;
        }
        if (attempt + 1U < BUDDY4_INIT_MAX_ATTEMPTS)
            (void)tk_dly_tsk(50);
    }
    return false;
}

static void count_startup_rejection(buddy4_t *buddy, uint8_t reason)
{
    if (reason == 2U && buddy->startup_cal_rejected.read < 1023U)
        ++buddy->startup_cal_rejected.read;
    else if (reason == 3U && buddy->startup_cal_rejected.pose < 1023U)
        ++buddy->startup_cal_rejected.pose;
    else if (reason == 4U && buddy->startup_cal_rejected.spread < 1023U)
        ++buddy->startup_cal_rejected.spread;
}

bool buddy4_calibrate_stationary(buddy4_t *buddy, uint32_t sample_count, uint32_t sample_period_ms)
{
    imu_accel_calibration_t calibration;

    if ((buddy == NULL) || (!buddy->initialized) || (sample_count < 100U) ||
        (sample_count > UINT16_MAX))
    {
        return false;
    }

    /* Bounded settling search (startup only, before the cyclic starts). The
     * first window opens about 10 ms after the accelerometer is configured,
     * while the car may still be handled and the servo centred. A rejected
     * window is discarded in full, never the failing sample alone, and a new
     * window starts at the next sample period; previously two windows 100 ms
     * apart could both be rejected within about 0.1 s of boot. Acceptance is
     * unchanged: 200 consecutive valid, level samples, then the mean and
     * spread checks. A persistent read failure (IMU_READ_FAILURE_LIMIT
     * consecutive failed reads, as at run time) ends the search at once. */
    uint32_t period_ms = sample_period_ms ? sample_period_ms : 1U;
    uint32_t budget = BUDDY4_STARTUP_CAL_BUDGET_MS / period_ms;
    if (budget < sample_count)
        budget = sample_count; /* Always room for one complete window. */
    /* A failed transfer can block for the I2C driver timeout (1 s), so a
     * period is not always 10 ms. Failures that never reach ten in a row
     * would otherwise stretch the budget to minutes, while dashboard
     * requests are still refused. Twice the nominal sampling time is never
     * reached by a healthy search; ten consecutive timeouts end it first. */
    const uint64_t time_limit_us = 2ULL * budget * period_ms * 1000ULL;
    const uint64_t started_us = buddy4_time_us();
    unsigned failed_reads = 0U;
    buddy->startup_cal_attempts = 1U;
    buddy->startup_cal_reason = 0;
    buddy->startup_cal_accepted = 0;
    memset(&buddy->startup_cal_rejected, 0, sizeof(buddy->startup_cal_rejected));
    imu_accel_calibration_begin(&calibration);
    for (uint32_t period = 0U; period < budget; ++period)
    {
        if (buddy4_time_us() - started_us >= time_limit_us)
        {
            buddy->startup_cal_reason = (uint8_t)BUDDY4_CAL_REASON_TIMEOUT;
            break;
        }
        uint8_t reason = 0;
        bool collected = buddy4_calibration_collect(buddy, &calibration, &reason);
        (void)tk_dly_tsk((TMO)sample_period_ms); /* One sample period per read. */
        if (collected)
        {
            failed_reads = 0U;
            if (calibration.sample_count < sample_count)
                continue;
            buddy->startup_cal_accepted = calibration.sample_count;
            if (buddy4_calibration_commit(buddy, &calibration))
            {
                buddy->startup_cal_reason = 0;
                return true;
            }
            reason = 4U; /* Spread / final calibration validation. */
        }
        else
        {
            failed_reads = reason == 2U ? failed_reads + 1U : 0U;
        }
        buddy->startup_cal_reason = reason;
        count_startup_rejection(buddy, reason);
        if (failed_reads >= IMU_READ_FAILURE_LIMIT || period + 1U == budget)
            break;
        imu_accel_calibration_begin(&calibration); /* Discard the whole window. */
        if (buddy->startup_cal_attempts < UINT16_MAX)
            ++buddy->startup_cal_attempts;
    }
    buddy->startup_cal_accepted = calibration.sample_count;
    return false;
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
    buddy->startup_cal_ax_mg = (int16_t)monitor_sample.ax_mg;
    buddy->startup_cal_ay_mg = (int16_t)monitor_sample.ay_mg;
    buddy->startup_cal_az_mg = (int16_t)monitor_sample.az_mg;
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

    /* Snapshot odometry before I2C acquisition so a sensor timestamp is never
     * paired with future odometry. Both builds use the right-encoder reader. */
    imu_odometry_t odometry;
    buddy4_read_odometry(&buddy->odometry_tracker, &odometry);
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
    /* Standalone test build: same reader, its own tracker (reported by
     * buddy4_runtime.c as the "encoder path"). */
    imu_odometry_t test_encoder_odometry;
    buddy4_read_odometry(&buddy->test_encoder_tracker, &test_encoder_odometry);
#endif
    if (!lsm303dlhc_read(&buddy->sensor, &sensor_sample))
    {
        return false;
    }

    convert_sample(&sensor_sample, &monitor_sample);
    monitor_sample.odometry = odometry;
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
    monitor_sample.odometry = test_encoder_odometry;
#endif

    if (!imu_monitor_update(&buddy->monitor,
                            &buddy->config,
                            &monitor_sample))
    {
        return false;
    }
    /* Overturn guard: reads the accepted sample and the monitor's bias and
     * magnitude only. A sample it rejects leaves its state unchanged. */
    const b4_overturn_input_t overturn_input =
        b4_overturn_input_from_monitor(&buddy->monitor, &monitor_sample);
    (void)b4_overturn_update(&buddy->overturn, &overturn_input);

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
