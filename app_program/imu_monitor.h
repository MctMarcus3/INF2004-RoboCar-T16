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
    unsigned int pickup_excess_mg : 14; /* |a| - 1000 mg that counts as lifting; 0 = off */
    unsigned int acceleration_threshold_mg : 13; /* 0..8191 */
    unsigned int stationary_threshold_mg : 14; /* 0..14188 */
    uint16_t collision_hold_ms;
    unsigned int hump_level_abort_ms : 12; /* 0..4095 */
    uint16_t maximum_hump_duration_ms;
    unsigned int use_encoder_height : 1;
    unsigned int maximum_hump_height_mm : 10; /* 0..1000 */
    /* Geometry input for a lateral, one-sided hump. 0 disables roll-based
     * height; uses physical wheel-centre spacing, NOT a magic threshold.
     * 0..IMU_ROLL_TRACK_MAX_MM is accepted; above it imu_monitor_update()
     * rejects every sample. Store via imu_monitor_config_set_roll_track_width_mm(). */
    unsigned int roll_track_width_mm : 9;
    unsigned int acceleration_level_pitch_cd : 14;
    unsigned int acceleration_level_roll_cd : 15; /* 0..18000 */
    uint16_t maximum_dt_us; /* 100..50000 */
    /* Roll-led hump height (KINc): height of the IMU chip above the floor, mm,
     * with the car level. Sets the KINc time constant tau = sqrt(z/g). 0, or a
     * value outside IMU_KINC_MIN/MAX_HEIGHT_MM, makes every roll-led height
     * unavailable. It never rejects a sample and never changes detection.
     * Store via imu_monitor_config_set_kinc_imu_height_mm(). */
    unsigned int kinc_imu_height_mm : 9;
    /* Pickup stop: the excess must hold on every sample for this long. The
     * stop indication then lasts collision_hold_ms (state bit 5). */
    uint16_t pickup_persist_ms;
} imu_monitor_config_t;
#define IMU_KINC_MIN_HEIGHT_MM 10U
#define IMU_KINC_MAX_HEIGHT_MM 300U
/* Largest wheel spacing imu_monitor_update() accepts (the 400U limit in
 * imu_monitor.c; a host test checks 400 accepted and 401 rejected). */
#define IMU_ROLL_TRACK_MAX_MM 400U
/* The two 9-bit configuration fields hold 0..511. Both valid ranges end below
 * 511, so a stored 511 is always out of range. */
#define IMU_CONFIG_9BIT_MAX 511U
_Static_assert(IMU_ROLL_TRACK_MAX_MM < IMU_CONFIG_9BIT_MAX &&
               IMU_KINC_MAX_HEIGHT_MM < IMU_CONFIG_9BIT_MAX,
               "each 9-bit configuration field needs an out-of-range code");
/* Validation before narrowing. A value too large for the 9-bit field is stored
 * as 511, which keeps the outcome the 16-bit field gave: wheel spacing > 400
 * still rejects every sample and an IMU height outside 10..300 still disables
 * KINc. A direct assignment would wrap instead (522 -> 10, 600 -> 88). */
static inline void imu_monitor_config_set_roll_track_width_mm(imu_monitor_config_t *c, uint32_t mm)
{
    c->roll_track_width_mm = mm > IMU_CONFIG_9BIT_MAX ? IMU_CONFIG_9BIT_MAX : mm;
}
static inline void imu_monitor_config_set_kinc_imu_height_mm(imu_monitor_config_t *c, uint32_t mm)
{
    c->kinc_imu_height_mm = mm > IMU_CONFIG_9BIT_MAX ? IMU_CONFIG_9BIT_MAX : mm;
}
/* Why a roll-led height is (un)available. Values are stable (console only). */
typedef enum {
    IMU_KINC_NONE,          /* no roll-led crossing has completed yet */
    IMU_KINC_DISABLED,      /* IMU height not configured (or out of range) */
    IMU_KINC_VALID,
    IMU_KINC_INVALID_GAP,   /* a sample interval > maximum_dt_us inside the crossing */
    IMU_KINC_INVALID_RANGE, /* zero/over-limit height, no wheel spacing, or roll > 45 deg */
    IMU_KINC_NOT_TRACKED,   /* IMU height set or changed after the crossing began */
    IMU_KINC_INVALID_SIGN   /* KINc peak on the opposite side to the detected entry */
} imu_kinc_status_t;
_Static_assert(IMU_KINC_INVALID_SIGN <= 7, "imu_kinc_result_t.status is 3 bits");
/* One completed roll-led crossing (console diagnostics; the reported height
 * itself is last_completed_hump_height_mm / last_height_valid). */
typedef struct {
    uint32_t sequence;          /* hump_result.sequence of this completion */
    unsigned int height_um : 19; /* KINc height before mm rounding; 0 unless VALID;
                                  * <= 282843 (400 mm x sin 45 deg) */
    uint32_t duration_ms;       /* activation .. completing sample */
    unsigned int peak_ms : 23;  /* activation .. KINc peak sample; peak_us / 1000 <= 4294967 */
    uint32_t max_dt_us;         /* largest sample interval inside the crossing */
    uint16_t samples;           /* samples in the crossing (saturates) */
    unsigned int imu_height_mm : 9; /* configured IMU height at completion (9-bit field copy) */
    int16_t peak_cd;            /* signed KINc roll above baseline at its peak */
    signed int entry_sign : 2;  /* detected roll-entry side: -1 or +1 (0 unknown) */
    unsigned int status : 3;    /* imu_kinc_status_t, 0..6 */
} imu_kinc_result_t;
/* KINc state. The two-stage low-pass of the tilt-filtered roll (tau =
 * sqrt(z/g) per stage) runs on every valid sample, so it is settled when a
 * crossing begins; it restarts at the current roll, so there is no warm-up.
 * The window covers exactly the samples the detector holds a crossing active
 * (activation .. last active sample; not the completing sample). */
typedef struct {
    /* centidegrees x 256, wrapped to +/-18000 x 256 = +/-4608000 (24-bit signed) */
    signed int stage1_q8 : 24, stage2_q8 : 24;
    unsigned int tau_us : 18;      /* for filter_height_mm: 0, or 31932..174904 us (z 10..300) */
    uint64_t window_start_us;
    uint32_t peak_us, max_dt_us;   /* peak offset from window start; largest interval */
    int16_t peak_cd;               /* signed KINc roll above baseline, largest magnitude */
    unsigned int filter_height_mm : 9; /* 0: filter stopped; else 10..300 */
    uint16_t samples;
    signed int entry_sign : 2;     /* detected roll-entry side: -1, +1, 0 unknown */
    unsigned int step_z_changed : 1; /* this sample (re)started the filter for a new z */
    unsigned int window_tracked : 1; /* filter ran at one z since activation */
    unsigned int window_gap : 1;   /* an interval > maximum_dt_us inside the window */
    imu_kinc_result_t last;
} imu_kinc_t;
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
    /* Roll-led height estimator (KINc). Written only by its own code; never
     * read by the detector (entry, descent, completion or abort). */
    imu_kinc_t kinc;
    /* Pickup stop: start of the current run of samples at or above the excess. */
    uint64_t pickup_since_us;
    unsigned int pickup_candidate : 1;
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
