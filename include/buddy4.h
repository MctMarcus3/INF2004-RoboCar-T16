#ifndef BUDDY4_H
#define BUDDY4_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/i2c.h"
#include "imu_monitor.h"
#include "lsm303dlhc.h"

#define BUDDY4_DEFAULT_SDA_PIN       (4U)
#define BUDDY4_DEFAULT_SCL_PIN       (5U)
#define BUDDY4_DEFAULT_I2C_BAUD_HZ   (400000U)
#define BUDDY4_CALIBRATION_SAMPLES   (200U)

typedef struct
{
    float roll_deg;
    float pitch_deg;
    float heading_deg;
    float turn_rate_dps;
    float acceleration_magnitude_g;
    float current_hump_height_m;
    float last_hump_height_m;
    float maximum_hump_height_m;
    uint32_t completed_hump_count;
    imu_hump_state_t hump_state;
    imu_motion_event_t motion_event;
    bool collision_detected;
    bool hump_completed;
    uint64_t timestamp_us;
} buddy4_report_t;

typedef struct
{
    lsm303dlhc_t sensor;
    imu_monitor_t monitor;
    imu_monitor_config_t config;
    buddy4_report_t report;
    bool initialized;
    bool calibrated;
} buddy4_t;

bool buddy4_init(buddy4_t *buddy,
                 i2c_inst_t *i2c,
                 uint8_t sda_pin,
                 uint8_t scl_pin);

bool buddy4_calibrate_stationary(buddy4_t *buddy,
                                 uint32_t sample_count,
                                 uint32_t sample_period_ms);

bool buddy4_update(buddy4_t *buddy);

const buddy4_report_t *buddy4_get_report(const buddy4_t *buddy);

#endif
