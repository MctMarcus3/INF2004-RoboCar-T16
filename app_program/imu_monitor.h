#ifndef IMU_MONITOR_H
#define IMU_MONITOR_H
#include <stdbool.h>
#include <stdint.h>
#include "hump_result.h"
#include "hump_height.h"
/* Acceleration: mg (+/-4.096 g sensor range). Magnetic field: milli-gauss.
 * Angles: centidegrees. Every producer must set valid after a complete read. */
typedef struct {
    imu_odometry_t odometry;
    uint64_t timestamp_us;
    signed int ax_mg : 14; /* +/-4096: rotation can negate -4096 */
    signed int ay_mg : 14;
    signed int az_mg : 14;
    signed int mx_mgauss : 17;
    signed int my_mgauss : 17;
    signed int mz_mgauss : 17;
    unsigned int valid : 1;
} imu_sample_t;
typedef enum { IMU_HUMP_IDLE, IMU_HUMP_CLIMBING, IMU_HUMP_DESCENDING } imu_hump_state_t;
typedef enum {
    IMU_EVENT_STATIONARY, IMU_EVENT_MOVING, IMU_EVENT_ACCELERATING,
    IMU_EVENT_TURNING, IMU_EVENT_CLIMBING_HUMP,
    IMU_EVENT_DESCENDING_HUMP, IMU_EVENT_SUDDEN_IMPACT,
    IMU_EVENT_HUMP_INCOMPLETE
} imu_motion_event_t;
typedef struct {
    unsigned int tilt_alpha_milli : 10; /* 0..1000 */
    unsigned int heading_alpha_milli : 10;
    unsigned int climb_pitch_cd : 14; /* 0..9000 */
    unsigned int descend_pitch_cd : 14;
    unsigned int level_pitch_cd : 14;
    unsigned int turn_threshold_ddps : 13; /* 0..7200 */
    unsigned int impact_threshold_mg : 14; /* 0..14188 */
    unsigned int acceleration_threshold_mg : 13; /* 0..8191 */
    unsigned int stationary_threshold_mg : 14; /* 0..14188 */
    uint16_t collision_hold_ms;
    unsigned int hump_level_abort_ms : 12; /* 0..4095 */
    uint16_t maximum_hump_duration_ms;
    unsigned int use_encoder_height : 1;
    unsigned int maximum_hump_height_mm : 10; /* 0..1000 */
    unsigned int acceleration_level_pitch_cd : 14;
    unsigned int acceleration_level_roll_cd : 15; /* 0..18000 */
    uint16_t maximum_dt_us; /* 100..50000 */
} imu_monitor_config_t;
typedef struct {
    signed int sum_ax : 29;
    signed int sum_ay : 29;
    signed int sum_az : 29;
    uint64_t square_ax : 40;
    uint64_t square_ay : 40;
    uint64_t square_az : 40;
    uint16_t sample_count; /* 0..65535, rejects additional samples */
} imu_accel_calibration_t;
typedef struct {
    signed int accel_bias_x_mg : 14;
    signed int accel_bias_y_mg : 14;
    signed int accel_bias_z_mg : 14;
    signed int mag_offset_x_mgauss : 17;
    signed int mag_offset_y_mgauss : 17;
    signed int mag_offset_z_mgauss : 17;
    signed int roll_cd : 16; /* +/-18000 */
    signed int pitch_cd : 15; /* +/-9000 */
    unsigned int heading_cd : 16; /* 0..35999 */
    signed int turn_ddps : 14; /* +/-7200 */
    unsigned int acceleration_mg : 14; /* corrected norm, 0..14188 */
    signed int forward_acceleration_mg : 14; /* +/-8191 */
    signed int vertical_acceleration_mg : 15; /* -1000..13188 */
    imu_hump_state_t hump_state : 2;
    imu_motion_event_t motion_event : 3;
    unsigned int collision_detected : 1;
    unsigned int hump_completed : 1;
    unsigned int initialized : 1;
    unsigned int hump_sequence_active : 1;
    unsigned int hump_descent_seen : 1;
    signed int vertical_velocity_um_s : 30; /* bounded +/-500000000 */
    signed int current_hump_height_um : 21; /* bounded +/-1000000 */
    unsigned int peak_hump_height_um : 20; /* 0..1000000 */
    unsigned int last_completed_hump_height_mm : 10;
    unsigned int maximum_hump_height_mm : 10;
    hump_height_t distance_height;
    unsigned int height_valid : 1;
    unsigned int last_height_valid : 1;
    unsigned int maximum_height_valid : 1;
    hump_result_t hump_result;
    uint32_t completed_hump_count; /* saturates at UINT32_MAX */
    uint64_t previous_timestamp_us;
    uint64_t collision_hold_until_us;
    signed int previous_vertical_acceleration_mg : 15;
    unsigned int terrain_ready : 1;
    unsigned int terrain_entry_us : 16; /* entry/descent: 0 idle, 1 + elapsed us; cap 50001 */
    signed int terrain_base_pitch_cd : 15;
    signed int terrain_base_roll_cd : 16;
    /* Entry tilt polarity and the largest tilt magnitude during this crossing.
     * Both axes matter: a single-wheel hump can roll while pitch remains
     * negative throughout the ascent. These are provisional phase cues, not
     * a direct physical measurement of the obstacle profile. */
    signed int terrain_rise_axis_cd : 16;
    signed int terrain_rise_pitch_cd : 15;
    unsigned int terrain_rise_axis_roll : 1;
    unsigned int terrain_peak_abs_cd : 15; /* peak on selected rise axis, centidegrees */
    signed int terrain_peak_travel_um : 29; /* forward encoder position of that peak */
    /* Max configured timeout 65535000 us + one bounded 50000-us update.
     * 26 bits hold 0..67108863; widened arithmetic is checked before storing. */
    unsigned int hump_elapsed_us : 26;
    unsigned int hump_level_wait_us : 22;
} imu_monitor_t;
imu_monitor_config_t imu_monitor_default_config(void);
void imu_monitor_init(imu_monitor_t *monitor);
void imu_accel_calibration_begin(imu_accel_calibration_t *calibration);
bool imu_accel_calibration_add(imu_accel_calibration_t *calibration, const imu_sample_t *sample);
bool imu_accel_calibration_finish(imu_monitor_t *monitor, const imu_accel_calibration_t *calibration);
void imu_monitor_set_magnetometer_offsets(imu_monitor_t *monitor, int32_t x, int32_t y, int32_t z);
bool imu_monitor_update(imu_monitor_t *monitor, const imu_monitor_config_t *config, const imu_sample_t *sample);
const char *imu_motion_event_name(imu_motion_event_t event);
void imu_monitor_abort_hump(imu_monitor_t *monitor, hump_result_reason_t reason);
const char *imu_hump_reason_name(unsigned reason);
const char *imu_hump_state_name(imu_hump_state_t state);
#endif
