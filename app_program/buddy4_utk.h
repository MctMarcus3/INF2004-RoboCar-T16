#ifndef BUDDY4_UTK_H
#define BUDDY4_UTK_H

#include <stdbool.h>
#include <stdint.h>
#include "hump_result.h"
#include "buddy4_odometry.h"

#include "imu_monitor.h"
#include "lsm303dlhc_utk.h"
#include "b4_overturn.h"

#define BUDDY4_I2C_DEVICE_NAME      ((const UB *)"iica")
#define BUDDY4_DEFAULT_SDA_PIN       (4U)
#define BUDDY4_DEFAULT_SCL_PIN       (5U)
#define BUDDY4_CALIBRATION_SAMPLES   (200U)
/* Roll-led hump height (KINc): height of the LSM303 chip above the floor, in
 * mm, with the car on level ground. 135 is an APPROXIMATE measurement; use a
 * measured value. It sets KINc's time constant, so an error here shifts every
 * roll-led height. Must be within 10..300 (checked at build time). */
#ifndef BUDDY4_KINC_IMU_HEIGHT_MM
#define BUDDY4_KINC_IMU_HEIGHT_MM    (135U)
#endif
/* EXPERIMENTAL wheel-centre spacing for roll-led heights, mm. Provisional:
 * measure on the chassis. Must be within 1..400 (checked at build time). */
#define BUDDY4_ROLL_TRACK_WIDTH_MM   (111U)
/* Overturn guard (b4_overturn.c), settings used on the bench on 2026-11-15.
 * Overturned: tilt from upright beyond 45 deg for 250 ms. Cleared: below 30 deg
 * for 500 ms. Only samples with |a| within 1 g +/- 200 mg are used; after a gap
 * of more than 100 ms between valid samples the robot must again be seen
 * upright for 500 ms. Until then, and from start-up, it counts as not upright.
 * buddy4_runtime.c sets snapshot state bit 5 for pickup OR overturn. */
#define BUDDY4_OVERTURN_ENTER_TILT_CD   (4500U)
#define BUDDY4_OVERTURN_CLEAR_TILT_CD   (3000U)
#define BUDDY4_OVERTURN_ENTER_HOLD_MS   (250U)
#define BUDDY4_OVERTURN_CLEAR_HOLD_MS   (500U)
#define BUDDY4_OVERTURN_BAND_MG         (200U)
#define BUDDY4_OVERTURN_MAX_GAP_MS      (100U)
/* Startup-only; completed before the 10 ms acquisition cyclic starts. */
#define BUDDY4_INIT_MAX_ATTEMPTS         (3U)
#define BUDDY4_STARTUP_CAL_MAX_ATTEMPTS  (2U)

typedef struct
{
    signed int roll_cd : 16;
    signed int pitch_cd : 15;
    unsigned int heading_cd : 16;
    signed int turn_ddps : 14;
    unsigned int acceleration_mg : 14;
    signed int current_height_mm : 11;
    unsigned int last_height_mm : 10;
    unsigned int maximum_height_mm : 10;
    unsigned int height_valid : 1;
    unsigned int last_height_valid : 1;
    unsigned int maximum_height_valid : 1;
    unsigned int current_peak_height_mm : 10;
    hump_result_t hump_result;
    uint32_t completed_hump_count;
    imu_hump_state_t hump_state : 2;
    imu_motion_event_t motion_event : 3;
    bool collision_detected : 1;
    bool overturn_active : 1; /* not upright: overturned, or not yet confirmed upright */
    bool hump_completed : 1;
    bool hump_active : 1; /* Crossing latch, separate from pitch state. */
    uint64_t timestamp_us;
} buddy4_report_t;

typedef struct
{
    lsm303dlhc_t sensor;
    imu_monitor_t monitor;
    imu_monitor_config_t config;
    buddy4_report_t report;
    b4_overturn_t overturn; /* fed every sample the monitor accepts */
    buddy4_odometry_tracker_t odometry_tracker;
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
    buddy4_odometry_tracker_t test_encoder_tracker;
#endif
    bool initialized : 1;
    bool calibrated : 1;
    /* Failure details retained for the non-realtime diagnostics task. */
    uint8_t init_attempts;
    uint8_t startup_cal_attempts;
    uint8_t startup_cal_reason; /* 2=read, 3=not level/invalid, 4=spread. */
    uint16_t startup_cal_accepted;
    int16_t startup_cal_ax_mg;
    int16_t startup_cal_ay_mg;
    int16_t startup_cal_az_mg;
} buddy4_t;

bool buddy4_init(buddy4_t *buddy);
bool buddy4_calibrate_stationary(buddy4_t *buddy,
                                 uint32_t sample_count,
                                 uint32_t sample_period_ms);
bool buddy4_calibration_collect(buddy4_t *buddy, imu_accel_calibration_t *candidate,
                                uint8_t *reason);
/* Validate candidate spread and commit only on success; failure retains the
 * complete previous monitor/calibration. This is RAM-only until reboot. */
bool buddy4_calibration_commit(buddy4_t *buddy, const imu_accel_calibration_t *candidate);
bool buddy4_update(buddy4_t *buddy);
/* Owner-task only: pointer is mutable storage, not a shared snapshot.
 * Other tasks must use robot_shared_read_imu(). */
const buddy4_report_t *buddy4_get_report(const buddy4_t *buddy);

#endif
