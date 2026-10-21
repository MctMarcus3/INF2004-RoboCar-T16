#ifndef IMU_MONITOR_H
#define IMU_MONITOR_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    float ax_mps2;
    float ay_mps2;
    float az_mps2;
    float mx_gauss;
    float my_gauss;
    float mz_gauss;
    uint64_t timestamp_us;
} imu_sample_t;

typedef enum
{
    IMU_HUMP_IDLE = 0,
    IMU_HUMP_CLIMBING,
    IMU_HUMP_DESCENDING
} imu_hump_state_t;

typedef enum
{
    IMU_EVENT_STATIONARY = 0,
    IMU_EVENT_MOVING,
    IMU_EVENT_ACCELERATING,
    IMU_EVENT_TURNING,
    IMU_EVENT_CLIMBING_HUMP,
    IMU_EVENT_DESCENDING_HUMP,
    IMU_EVENT_SUDDEN_IMPACT
} imu_motion_event_t;

typedef struct
{
    float tilt_filter_alpha;
    float heading_filter_alpha;
    float climb_pitch_deg;
    float descend_pitch_deg;
    float level_pitch_deg;
    float turn_rate_threshold_dps;
    float impact_threshold_g;
    float acceleration_threshold_mps2;
    float stationary_threshold_mps2;
    float collision_hold_s;

    float hump_level_abort_s;
    float maximum_hump_duration_s;
    float maximum_hump_height_limit_m;

    float acceleration_level_pitch_deg;
    float acceleration_level_roll_deg;
    float maximum_dt_s;
} imu_monitor_config_t;

typedef struct
{
    double sum_ax;
    double sum_ay;
    double sum_az;
    uint32_t sample_count;
} imu_accel_calibration_t;

typedef struct
{
    float accel_bias_x_mps2;
    float accel_bias_y_mps2;
    float accel_bias_z_mps2;
    float mag_offset_x_gauss;
    float mag_offset_y_gauss;
    float mag_offset_z_gauss;

    float roll_deg;
    float pitch_deg;
    float heading_deg;
    float turn_rate_dps;
    float acceleration_magnitude_g;
    float forward_acceleration_mps2;
    float vertical_acceleration_mps2;

    imu_hump_state_t hump_state : 2;
    imu_motion_event_t motion_event : 3;
    bool collision_detected : 1;
    bool hump_completed : 1;
    bool initialized : 1;

    float vertical_velocity_mps;
    float current_hump_height_m;
    float peak_hump_height_m;
    float last_completed_hump_height_m;
    float maximum_hump_height_m;
    uint32_t completed_hump_count;

    uint64_t previous_timestamp_us;
    uint64_t collision_hold_until_us;
    float previous_heading_deg;
    float previous_vertical_acceleration_mps2;

    float hump_elapsed_s;
    float hump_level_wait_s;
    bool hump_sequence_active : 1;
    bool hump_descent_seen : 1;
} imu_monitor_t;

imu_monitor_config_t imu_monitor_default_config(void);
void imu_monitor_init(imu_monitor_t *monitor);

void imu_accel_calibration_begin(imu_accel_calibration_t *calibration);
bool imu_accel_calibration_add(imu_accel_calibration_t *calibration,
                               const imu_sample_t *sample);
bool imu_accel_calibration_finish(imu_monitor_t *monitor,
                                  const imu_accel_calibration_t *calibration);

void imu_monitor_set_magnetometer_offsets(imu_monitor_t *monitor,
                                          float x_offset_gauss,
                                          float y_offset_gauss,
                                          float z_offset_gauss);

bool imu_monitor_update(imu_monitor_t *monitor,
                        const imu_monitor_config_t *config,
                        const imu_sample_t *sample);

const char *imu_motion_event_name(imu_motion_event_t event);
const char *imu_hump_state_name(imu_hump_state_t state);

#endif
