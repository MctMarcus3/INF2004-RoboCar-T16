#ifndef BUDDY4_UTK_H
#define BUDDY4_UTK_H

#include <stdbool.h>
#include <stdint.h>

#include "imu_monitor.h"
#include "lsm303dlhc_utk.h"

#define BUDDY4_I2C_DEVICE_NAME ((const UB *)"iica")
#define BUDDY4_DEFAULT_SDA_PIN (4U)
#define BUDDY4_DEFAULT_SCL_PIN (5U)
#define BUDDY4_CALIBRATION_SAMPLES (200U)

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
    bool initialized : 1;
    bool calibrated : 1;
} buddy4_t;

bool buddy4_init(buddy4_t *buddy);
bool buddy4_calibrate_stationary(buddy4_t *buddy, uint32_t sample_count, uint32_t sample_period_ms);
/* IMU owner-task only. Collect one candidate sample without sleeping. Reason:
 * 0 success, 2 sensor read, 3 level-pose rejection. Existing bias is untouched. */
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
