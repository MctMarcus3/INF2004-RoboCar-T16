#include "imu_monitor.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define STANDARD_GRAVITY_MPS2 (9.80665F)
#define RAD_TO_DEG             (57.2957795131F)
#define DEG_TO_RAD             (0.01745329252F)
#define MIN_CALIBRATION_SAMPLES (100U)

static float clamp_value(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

static float wrap_heading_deg(float heading)
{
    while (heading < 0.0F)
    {
        heading += 360.0F;
    }
    while (heading >= 360.0F)
    {
        heading -= 360.0F;
    }
    return heading;
}

static float heading_difference_deg(float current, float previous)
{
    float difference = current - previous;

    if (difference > 180.0F)
    {
        difference -= 360.0F;
    }
    else if (difference < -180.0F)
    {
        difference += 360.0F;
    }
    return difference;
}

static float blend_heading(float previous, float current, float alpha)
{
    float difference = heading_difference_deg(current, previous);
    return wrap_heading_deg(previous + ((1.0F - alpha) * difference));
}

static void reset_hump_measurement(imu_monitor_t *monitor)
{
    monitor->hump_sequence_active = false;
    monitor->hump_descent_seen = false;

    monitor->hump_elapsed_s = 0.0F;
    monitor->hump_level_wait_s = 0.0F;

    monitor->vertical_velocity_mps = 0.0F;
    monitor->current_hump_height_m = 0.0F;
    monitor->peak_hump_height_m = 0.0F;
}

static void update_hump_state(imu_monitor_t *monitor,
                              const imu_monitor_config_t *config,
                              float dt_s)
{
    imu_hump_state_t previous_state;
    imu_hump_state_t new_state;
    float new_velocity;

    monitor->hump_completed = false;

    previous_state = monitor->hump_state;
    new_state = previous_state;

    /*
     * Displayed terrain state follows the current filtered pitch.
     *
     * >= +4 degrees: climbing
     * <= -4 degrees: descending
     * -2 to +2 degrees: idle
     *
     * Between 2 and 4 degrees, retain the previous state to provide
     * hysteresis and prevent state flickering.
     */
    if (monitor->pitch_deg >= config->climb_pitch_deg)
    {
        new_state = IMU_HUMP_CLIMBING;
    }
    else if (monitor->pitch_deg <= -config->descend_pitch_deg)
    {
        new_state = IMU_HUMP_DESCENDING;
    }
    else if (fabsf(monitor->pitch_deg) <= config->level_pitch_deg)
    {
        new_state = IMU_HUMP_IDLE;
    }
    else
    {
        /* Keep the previous state inside the hysteresis region. */
    }

    monitor->hump_state = new_state;

    /*
     * Entering CLIMBING starts a new possible hump measurement.
     */
    if ((new_state == IMU_HUMP_CLIMBING) &&
        (previous_state != IMU_HUMP_CLIMBING))
    {
        reset_hump_measurement(monitor);

        monitor->hump_sequence_active = true;
        monitor->previous_vertical_acceleration_mps2 =
            monitor->vertical_acceleration_mps2;
    }

    /*
     * DESCENDING may be displayed directly even if no climb happened,
     * but it only contributes to a completed hump when a climb already
     * started the sequence.
     */
    if ((new_state == IMU_HUMP_DESCENDING) &&
        monitor->hump_sequence_active)
    {
        monitor->hump_descent_seen = true;
        monitor->hump_level_wait_s = 0.0F;
    }

    if (!monitor->hump_sequence_active)
    {
        monitor->vertical_velocity_mps = 0.0F;
        monitor->current_hump_height_m = 0.0F;
        monitor->peak_hump_height_m = 0.0F;
        return;
    }

    monitor->hump_elapsed_s += dt_s;

    /*
     * Cancel a malformed sequence that takes too long.
     */
    if (monitor->hump_elapsed_s >=
        config->maximum_hump_duration_s)
    {
        reset_hump_measurement(monitor);
        return;
    }

    /*
     * Experimental height integration.
     */
    new_velocity =
        monitor->vertical_velocity_mps +
        (0.5F *
         (monitor->previous_vertical_acceleration_mps2 +
          monitor->vertical_acceleration_mps2) *
         dt_s);

    monitor->current_hump_height_m +=
        0.5F *
        (monitor->vertical_velocity_mps + new_velocity) *
        dt_s;

    monitor->vertical_velocity_mps = new_velocity;
    monitor->previous_vertical_acceleration_mps2 =
        monitor->vertical_acceleration_mps2;

    if (monitor->current_hump_height_m >
        monitor->peak_hump_height_m)
    {
        monitor->peak_hump_height_m =
            monitor->current_hump_height_m;
    }

    /*
     * Reject an obviously impossible estimate.
     */
    if (fabsf(monitor->current_hump_height_m) >
        config->maximum_hump_height_limit_m)
    {
        reset_hump_measurement(monitor);
        return;
    }

    /*
     * The vehicle is currently level.
     */
    if (new_state == IMU_HUMP_IDLE)
    {
        if (monitor->hump_descent_seen)
        {
            /*
             * Valid sequence:
             * climbing -> descending -> idle
             */
            monitor->last_completed_hump_height_m =
                fmaxf(0.0F, monitor->peak_hump_height_m);

            monitor->completed_hump_count++;
            monitor->hump_completed = true;

            if (monitor->last_completed_hump_height_m >
                monitor->maximum_hump_height_m)
            {
                monitor->maximum_hump_height_m =
                    monitor->last_completed_hump_height_m;
            }

            reset_hump_measurement(monitor);
        }
        else
        {
            /*
             * The car became level after climbing, but we have not
             * observed the descent yet. Allow a short period for a
             * level hump crest.
             */
            monitor->hump_level_wait_s += dt_s;

            if (monitor->hump_level_wait_s >=
                config->hump_level_abort_s)
            {
                /*
                 * Sequence was only:
                 * climbing -> idle
                 *
                 * Cancel it without recording a completed hump.
                 */
                reset_hump_measurement(monitor);
            }
        }
    }
    else
    {
        monitor->hump_level_wait_s = 0.0F;
    }
}

static void classify_motion(imu_monitor_t *monitor,
                            const imu_monitor_config_t *config)
{
    if (monitor->collision_detected)
    {
        monitor->motion_event = IMU_EVENT_SUDDEN_IMPACT;
    }
    else if (monitor->hump_state == IMU_HUMP_CLIMBING)
    {
        monitor->motion_event = IMU_EVENT_CLIMBING_HUMP;
    }
    else if (monitor->hump_state == IMU_HUMP_DESCENDING)
    {
        monitor->motion_event = IMU_EVENT_DESCENDING_HUMP;
    }
    else if (fabsf(monitor->turn_rate_dps) >=
             config->turn_rate_threshold_dps)
    {
        monitor->motion_event = IMU_EVENT_TURNING;
    }

    else if ((fabsf(monitor->pitch_deg) <=
          config->acceleration_level_pitch_deg) &&
         (fabsf(monitor->roll_deg) <=
          config->acceleration_level_roll_deg) &&
         (fabsf(monitor->forward_acceleration_mps2) >=
          config->acceleration_threshold_mps2))
    {
        /*
        * Only use X acceleration when the sensor is approximately level.
        * Otherwise gravity projected onto X could look like acceleration.
        */
        monitor->motion_event = IMU_EVENT_ACCELERATING;
    }
    else if ((fabsf(monitor->vertical_acceleration_mps2) <=
            config->stationary_threshold_mps2) &&
            (fabsf(monitor->turn_rate_dps) <
            config->turn_rate_threshold_dps))
    {
        monitor->motion_event = IMU_EVENT_STATIONARY;
    }
    else
    {
        monitor->motion_event = IMU_EVENT_MOVING;
    }
}

imu_monitor_config_t imu_monitor_default_config(void)
{
    imu_monitor_config_t config;

    config.tilt_filter_alpha = 0.70F;
    config.heading_filter_alpha = 0.80F;
    config.climb_pitch_deg = 4.0F;
    config.descend_pitch_deg = 4.0F;
    config.level_pitch_deg = 2.0F;
    config.turn_rate_threshold_dps = 25.0F;
    config.impact_threshold_g = 1.5F;
    config.acceleration_threshold_mps2 = 0.8F;
    config.stationary_threshold_mps2 = 0.25F;
    config.collision_hold_s = 0.30F;

    /*
    * Allow up to 0.5 seconds at a level crest while waiting
    * for the downward side of the hump.
    */
    config.hump_level_abort_s = 0.5F;

    /*
    * Cancel any incomplete hump after three seconds.
    */
    config.maximum_hump_duration_s = 3.0F;

    /*
    * Reject impossible car-hump estimates above one metre.
    */
    config.maximum_hump_height_limit_m = 1.0F;

    /* Only classify X-axis acceleration while approximately level. */
    config.acceleration_level_pitch_deg = 3.0F;
    config.acceleration_level_roll_deg = 5.0F;

    config.maximum_dt_s = 0.05F;

    return config;
}

void imu_monitor_init(imu_monitor_t *monitor)
{
    if (monitor != NULL)
    {
        (void)memset(monitor, 0, sizeof(*monitor));
        monitor->hump_state = IMU_HUMP_IDLE;
        monitor->motion_event = IMU_EVENT_STATIONARY;
    }
}

void imu_accel_calibration_begin(imu_accel_calibration_t *calibration)
{
    if (calibration != NULL)
    {
        (void)memset(calibration, 0, sizeof(*calibration));
    }
}

bool imu_accel_calibration_add(imu_accel_calibration_t *calibration,
                               const imu_sample_t *sample)
{
    if ((calibration == NULL) || (sample == NULL))
    {
        return false;
    }

    calibration->sum_ax += sample->ax_mps2;
    calibration->sum_ay += sample->ay_mps2;
    calibration->sum_az += sample->az_mps2;
    calibration->sample_count++;
    return true;
}

bool imu_accel_calibration_finish(imu_monitor_t *monitor,
                                  const imu_accel_calibration_t *calibration)
{
    float sample_count;

    if ((monitor == NULL) || (calibration == NULL) ||
        (calibration->sample_count < MIN_CALIBRATION_SAMPLES))
    {
        return false;
    }

    sample_count = (float)calibration->sample_count;
    monitor->accel_bias_x_mps2 = (float)(calibration->sum_ax / sample_count);
    monitor->accel_bias_y_mps2 = (float)(calibration->sum_ay / sample_count);
    monitor->accel_bias_z_mps2 =
        (float)(calibration->sum_az / sample_count) - STANDARD_GRAVITY_MPS2;

    return true;
}

void imu_monitor_set_magnetometer_offsets(imu_monitor_t *monitor,
                                          float x_offset_gauss,
                                          float y_offset_gauss,
                                          float z_offset_gauss)
{
    if (monitor != NULL)
    {
        monitor->mag_offset_x_gauss = x_offset_gauss;
        monitor->mag_offset_y_gauss = y_offset_gauss;
        monitor->mag_offset_z_gauss = z_offset_gauss;
    }
}

bool imu_monitor_update(imu_monitor_t *monitor,
                        const imu_monitor_config_t *config,
                        const imu_sample_t *sample)
{
    float ax;
    float ay;
    float az;
    float mx;
    float my;
    float mz;
    float roll_rad;
    float pitch_rad;
    float raw_roll_deg;
    float raw_pitch_deg;
    float horizontal_x;
    float horizontal_y;
    float raw_heading_deg;
    float acceleration_magnitude;
    float dt_s;
    float previous_heading;

    if ((monitor == NULL) || (config == NULL) || (sample == NULL))
    {
        return false;
    }

    if (!isfinite(sample->ax_mps2) || !isfinite(sample->ay_mps2) ||
        !isfinite(sample->az_mps2) || !isfinite(sample->mx_gauss) ||
        !isfinite(sample->my_gauss) || !isfinite(sample->mz_gauss)) return false;

    ax = sample->ax_mps2 - monitor->accel_bias_x_mps2;
    ay = sample->ay_mps2 - monitor->accel_bias_y_mps2;
    az = sample->az_mps2 - monitor->accel_bias_z_mps2;
    mx = sample->mx_gauss - monitor->mag_offset_x_gauss;
    my = sample->my_gauss - monitor->mag_offset_y_gauss;
    mz = sample->mz_gauss - monitor->mag_offset_z_gauss;

    raw_roll_deg = atan2f(ay, az) * RAD_TO_DEG;
    raw_pitch_deg = atan2f(-ax, sqrtf((ay * ay) + (az * az))) * RAD_TO_DEG;

    if (!monitor->initialized)
    {
        monitor->roll_deg = raw_roll_deg;
        monitor->pitch_deg = raw_pitch_deg;
    }
    else
    {
        monitor->roll_deg =
            (config->tilt_filter_alpha * monitor->roll_deg) +
            ((1.0F - config->tilt_filter_alpha) * raw_roll_deg);
        monitor->pitch_deg =
            (config->tilt_filter_alpha * monitor->pitch_deg) +
            ((1.0F - config->tilt_filter_alpha) * raw_pitch_deg);
    }

    roll_rad = monitor->roll_deg * DEG_TO_RAD;
    pitch_rad = monitor->pitch_deg * DEG_TO_RAD;

    horizontal_x = (mx * cosf(pitch_rad)) + (mz * sinf(pitch_rad));
    horizontal_y = (mx * sinf(roll_rad) * sinf(pitch_rad)) +
                   (my * cosf(roll_rad)) -
                   (mz * sinf(roll_rad) * cosf(pitch_rad));
    raw_heading_deg = wrap_heading_deg(atan2f(-horizontal_y,
                                             horizontal_x) * RAD_TO_DEG);

    acceleration_magnitude = sqrtf((ax * ax) + (ay * ay) + (az * az));
    monitor->acceleration_magnitude_g =
        acceleration_magnitude / STANDARD_GRAVITY_MPS2;
    /*
     * With no gyroscope, gravity and vehicle acceleration cannot be fully
     * separated from the accelerometer alone. X is still the most useful
     * forward-acceleration indicator when the chassis is approximately level.
     */
    monitor->forward_acceleration_mps2 = ax;
    monitor->vertical_acceleration_mps2 =
        acceleration_magnitude - STANDARD_GRAVITY_MPS2;
    /*
    * Keep a detected collision active for 300 ms so that the
    * serial reporter and vehicle controller cannot miss it.
    */
    if (monitor->acceleration_magnitude_g >= config->impact_threshold_g)
    {
        monitor->collision_hold_until_us =
            sample->timestamp_us +
            (uint64_t)(config->collision_hold_s * 1000000.0F);
    }

    monitor->collision_detected =
        (monitor->collision_hold_until_us != 0U) &&
        (sample->timestamp_us < monitor->collision_hold_until_us);

    if (!monitor->initialized)
    {
        monitor->heading_deg = raw_heading_deg;
        monitor->previous_heading_deg = raw_heading_deg;
        monitor->previous_timestamp_us = sample->timestamp_us;
        monitor->previous_vertical_acceleration_mps2 =
            monitor->vertical_acceleration_mps2;
        monitor->turn_rate_dps = 0.0F;
        monitor->initialized = true;
        classify_motion(monitor, config);
        return true;
    }

    if (sample->timestamp_us <= monitor->previous_timestamp_us)
    {
        return false;
    }

    dt_s = (float)(sample->timestamp_us - monitor->previous_timestamp_us) /
           1000000.0F;
    dt_s = clamp_value(dt_s, 0.0001F, config->maximum_dt_s);

    previous_heading = monitor->heading_deg;
    monitor->heading_deg = blend_heading(monitor->heading_deg,
                                         raw_heading_deg,
                                         config->heading_filter_alpha);
    monitor->turn_rate_dps = heading_difference_deg(monitor->heading_deg,
                                                    previous_heading) / dt_s;
    monitor->turn_rate_dps = clamp_value(monitor->turn_rate_dps,
                                         -720.0F,
                                         720.0F);

    update_hump_state(monitor, config, dt_s);
    classify_motion(monitor, config);

    monitor->previous_heading_deg = monitor->heading_deg;
    monitor->previous_timestamp_us = sample->timestamp_us;
    return true;
}

const char *imu_motion_event_name(imu_motion_event_t event)
{
    switch (event)
    {
        case IMU_EVENT_STATIONARY:
            return "stationary";
        case IMU_EVENT_MOVING:
            return "moving";
        case IMU_EVENT_ACCELERATING:
            return "accelerating";
        case IMU_EVENT_TURNING:
            return "turning";
        case IMU_EVENT_CLIMBING_HUMP:
            return "climbing_hump";
        case IMU_EVENT_DESCENDING_HUMP:
            return "descending_hump";
        case IMU_EVENT_SUDDEN_IMPACT:
            return "sudden_impact";
        default:
            return "unknown";
    }
}

const char *imu_hump_state_name(imu_hump_state_t state)
{
    switch (state)
    {
        case IMU_HUMP_IDLE:
            return "idle";
        case IMU_HUMP_CLIMBING:
            return "climbing";
        case IMU_HUMP_DESCENDING:
            return "descending";
        default:
            return "unknown";
    }
}
