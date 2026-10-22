#ifndef LSM303DLHC_UTK_H
#define LSM303DLHC_UTK_H

#include <stdbool.h>
#include <stdint.h>

#include "buddy4_kernel.h"

#define LSM303DLHC_ACCEL_ADDRESS (0x19U)
#define LSM303DLHC_MAG_ADDRESS   (0x1EU)

#include "imu_monitor.h"
typedef imu_sample_t lsm303dlhc_sample_t;

typedef struct
{
    ID i2c_device_id;
    bool initialized : 1;
} lsm303dlhc_t;

bool lsm303dlhc_init(lsm303dlhc_t *device, const UB *i2c_device_name);
void lsm303dlhc_close(lsm303dlhc_t *device);
bool lsm303dlhc_read(lsm303dlhc_t *device, lsm303dlhc_sample_t *sample);
bool lsm303dlhc_read_accelerometer(lsm303dlhc_t *device,
                                   int16_t *ax_mg,
                                   int16_t *ay_mg,
                                   int16_t *az_mg);
bool lsm303dlhc_read_magnetometer(lsm303dlhc_t *device,
                                  int32_t *mx_mgauss,
                                  int32_t *my_mgauss,
                                  int32_t *mz_mgauss);

#endif
