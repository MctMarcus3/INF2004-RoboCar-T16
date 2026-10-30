#ifndef BUDDY4_UTK_H
#define BUDDY4_UTK_H

#include <stdbool.h>
#include <stdint.h>
#include "hump_result.h"
#include "buddy4_odometry.h"

#include "imu_monitor.h"
#include "lsm303dlhc_utk.h"

#define BUDDY4_I2C_DEVICE_NAME      ((const UB *)"iica")
#define BUDDY4_DEFAULT_SDA_PIN       (4U)
#define BUDDY4_DEFAULT_SCL_PIN       (5U)
#define BUDDY4_CALIBRATION_SAMPLES   (200U)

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
    bool hump_completed : 1;
    uint64_t timestamp_us;
} buddy4_report_t;

typedef struct
{
    lsm303dlhc_t sensor;
    imu_monitor_t monitor;
    imu_monitor_config_t config;
    buddy4_report_t report;
    buddy4_odometry_tracker_t odometry_tracker;
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
    /* Private, owner-task-only sample pairing for IMU-only candidate diagnosis. */
    imu_odometry_t candidate_sample_odometry;
#if !defined(BUDDY4_HOST_TEST)
    buddy4_odometry_tracker_t test_encoder_tracker;
#endif
#endif
    bool initialized : 1;
    bool calibrated : 1;
} buddy4_t;

bool buddy4_init(buddy4_t *buddy);
bool buddy4_calibrate_stationary(buddy4_t *buddy,
                                 uint32_t sample_count,
                                 uint32_t sample_period_ms);
bool buddy4_update(buddy4_t *buddy);
/* Owner-task only: pointer is mutable storage, not a shared snapshot.
 * Other tasks must use robot_shared_read_imu(). */
const buddy4_report_t *buddy4_get_report(const buddy4_t *buddy);

#endif
