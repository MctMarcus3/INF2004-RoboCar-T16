#ifndef LSM303DLHC_H
#define LSM303DLHC_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware/i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LSM303DLHC_ACCEL_ADDRESS (0x19U)
#define LSM303DLHC_MAG_ADDRESS   (0x1EU)

typedef struct
{
    float ax_mps2;
    float ay_mps2;
    float az_mps2;
    float mx_gauss;
    float my_gauss;
    float mz_gauss;
    uint64_t timestamp_us;
} lsm303dlhc_sample_t;

typedef struct
{
    i2c_inst_t *i2c;
    uint8_t sda_pin;
    uint8_t scl_pin;
    uint32_t baudrate_hz;
    bool initialized;
} lsm303dlhc_t;

bool lsm303dlhc_init(lsm303dlhc_t *device,
                     i2c_inst_t *i2c,
                     uint8_t sda_pin,
                     uint8_t scl_pin,
                     uint32_t baudrate_hz);

bool lsm303dlhc_read(lsm303dlhc_t *device,
                     lsm303dlhc_sample_t *sample);

bool lsm303dlhc_read_accelerometer(lsm303dlhc_t *device,
                                   float *ax_mps2,
                                   float *ay_mps2,
                                   float *az_mps2);

bool lsm303dlhc_read_magnetometer(lsm303dlhc_t *device,
                                  float *mx_gauss,
                                  float *my_gauss,
                                  float *mz_gauss);

#ifdef __cplusplus
}
#endif

#endif
