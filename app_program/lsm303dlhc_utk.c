#include "lsm303dlhc_utk.h"

#include <tk/device.h>
#include <tm/tmonitor.h>

#define CTRL_REG1_A             (0x20U)
#define CTRL_REG4_A             (0x23U)
#define OUT_X_L_A               (0x28U)

#define CRA_REG_M               (0x00U)
#define CRB_REG_M               (0x01U)
#define MR_REG_M                (0x02U)
#define OUT_X_H_M               (0x03U)
#define IRA_REG_M               (0x0AU)

#define ACCEL_AUTO_INC          (0x80U)
#define ACCEL_CTRL1_100HZ_XYZ   (0x57U)
#define ACCEL_CTRL4_BDU_HR_4G   (0x98U)
#define MAG_CRA_75HZ            (0x18U)
#define MAG_CRB_1P3G            (0x20U)
#define MAG_CONTINUOUS          (0x00U)

#define STANDARD_GRAVITY_MPS2   (9.80665F)
#define ACCEL_4G_HR_G_PER_LSB   (0.002F)
#define MAG_XY_LSB_PER_GAUSS    (1100.0F)
#define MAG_Z_LSB_PER_GAUSS     (980.0F)

/* RP2040 free-running 1 MHz timer registers. */
#define RP2040_TIMERAWH (*(volatile const uint32_t *)0x40054024U)
#define RP2040_TIMERAWL (*(volatile const uint32_t *)0x40054028U)

static uint64_t monotonic_time_us(void)
{
    uint32_t high_before;
    uint32_t low;
    uint32_t high_after;

    do
    {
        high_before = RP2040_TIMERAWH;
        low = RP2040_TIMERAWL;
        high_after = RP2040_TIMERAWH;
    } while (high_before != high_after);

    return ((uint64_t)high_before << 32U) | (uint64_t)low;
}

static bool write_register(lsm303dlhc_t *device,
                           uint8_t address,
                           uint8_t reg,
                           uint8_t value)
{
    ER result = i2c_write_reg(device->i2c_device_id,
                              (UW)address,
                              (UW)reg,
                              (UB)value);
    if (result < E_OK) {
        tm_printf((UB *)"[IMU I2C] write addr=0x%02x reg=0x%02x error=%d\n",
                  (unsigned)address, (unsigned)reg, (int)result);
    }
    return result >= E_OK;
}

static bool read_registers(lsm303dlhc_t *device,
                           uint8_t address,
                           uint8_t first_reg,
                           uint8_t *buffer,
                           SZ length)
{
    T_I2C_EXEC transaction;
    UB register_address = (UB)first_reg;
    SZ actual_size = 0;
    ER result;

    if ((buffer == NULL) || (length == 0U))
    {
        return false;
    }

    transaction.sadr = (UW)address;
    transaction.snd_size = 1;
    transaction.snd_data = &register_address;
    transaction.rcv_size = (SZ)length;
    transaction.rcv_data = (UB *)buffer;

    result = tk_swri_dev(device->i2c_device_id,
                         TDN_I2C_EXEC,
                         &transaction,
                         (SZ)sizeof(transaction),
                         &actual_size);

    if (result < E_OK || actual_size != (SZ)sizeof(transaction)) {
        tm_printf((UB *)"[IMU I2C] read addr=0x%02x reg=0x%02x error=%d size=%d expected=%d\n",
                  (unsigned)address, (unsigned)first_reg, (int)result,
                  (int)actual_size, (int)sizeof(transaction));
    }
    return (result >= E_OK) &&
           (actual_size == (SZ)sizeof(transaction));
}

static bool close_failed_initialization(lsm303dlhc_t *device)
{
    (void)tk_cls_dev(device->i2c_device_id, 0U);
    device->i2c_device_id = 0;
    device->initialized = false;
    return false;
}

bool lsm303dlhc_init(lsm303dlhc_t *device, const UB *i2c_device_name)
{
    uint8_t identification[3];

    if ((device == NULL) || (i2c_device_name == NULL))
    {
        return false;
    }

    device->initialized = false;
    device->i2c_device_id = tk_opn_dev(i2c_device_name,
                                       TD_UPDATE | TD_EXCL);
    if (device->i2c_device_id < E_OK)
    {
        tm_printf((UB *)"[IMU I2C] open iica error=%d\n", (int)device->i2c_device_id);
        return false;
    }

    if (!read_registers(device,
                        LSM303DLHC_MAG_ADDRESS,
                        IRA_REG_M,
                        identification,
                        (SZ)sizeof(identification)))
    {
        return close_failed_initialization(device);
    }

    tm_printf((UB *)"[IMU I2C] identity=%02x %02x %02x (expected 48 34 33)\n",
              (unsigned)identification[0], (unsigned)identification[1],
              (unsigned)identification[2]);

    if ((identification[0] != (uint8_t)'H') ||
        (identification[1] != (uint8_t)'4') ||
        (identification[2] != (uint8_t)'3'))
    {
        return close_failed_initialization(device);
    }

    if (!write_register(device,
                        LSM303DLHC_ACCEL_ADDRESS,
                        CTRL_REG1_A,
                        ACCEL_CTRL1_100HZ_XYZ) ||
        !write_register(device,
                        LSM303DLHC_ACCEL_ADDRESS,
                        CTRL_REG4_A,
                        ACCEL_CTRL4_BDU_HR_4G) ||
        !write_register(device,
                        LSM303DLHC_MAG_ADDRESS,
                        CRA_REG_M,
                        MAG_CRA_75HZ) ||
        !write_register(device,
                        LSM303DLHC_MAG_ADDRESS,
                        CRB_REG_M,
                        MAG_CRB_1P3G) ||
        !write_register(device,
                        LSM303DLHC_MAG_ADDRESS,
                        MR_REG_M,
                        MAG_CONTINUOUS))
    {
        return close_failed_initialization(device);
    }

    (void)tk_dly_tsk(10);
    device->initialized = true;
    return true;
}

bool lsm303dlhc_read_accelerometer(lsm303dlhc_t *device,
                                   float *ax_mps2,
                                   float *ay_mps2,
                                   float *az_mps2)
{
    uint8_t data[6];
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;

    if ((device == NULL) || (!device->initialized) ||
        (ax_mps2 == NULL) || (ay_mps2 == NULL) || (az_mps2 == NULL))
    {
        return false;
    }

    if (!read_registers(device,
                        LSM303DLHC_ACCEL_ADDRESS,
                        (uint8_t)(OUT_X_L_A | ACCEL_AUTO_INC),
                        data,
                        (SZ)sizeof(data)))
    {
        return false;
    }

    raw_x = (int16_t)(((uint16_t)data[1] << 8U) | data[0]);
    raw_y = (int16_t)(((uint16_t)data[3] << 8U) | data[2]);
    raw_z = (int16_t)(((uint16_t)data[5] << 8U) | data[4]);

    raw_x = (int16_t)(raw_x >> 4);
    raw_y = (int16_t)(raw_y >> 4);
    raw_z = (int16_t)(raw_z >> 4);

    *ax_mps2 = (float)raw_x * ACCEL_4G_HR_G_PER_LSB * STANDARD_GRAVITY_MPS2;
    *ay_mps2 = (float)raw_y * ACCEL_4G_HR_G_PER_LSB * STANDARD_GRAVITY_MPS2;
    *az_mps2 = (float)raw_z * ACCEL_4G_HR_G_PER_LSB * STANDARD_GRAVITY_MPS2;
    return true;
}

bool lsm303dlhc_read_magnetometer(lsm303dlhc_t *device,
                                  float *mx_gauss,
                                  float *my_gauss,
                                  float *mz_gauss)
{
    uint8_t data[6];
    int16_t raw_x;
    int16_t raw_y;
    int16_t raw_z;

    if ((device == NULL) || (!device->initialized) ||
        (mx_gauss == NULL) || (my_gauss == NULL) || (mz_gauss == NULL))
    {
        return false;
    }

    if (!read_registers(device,
                        LSM303DLHC_MAG_ADDRESS,
                        OUT_X_H_M,
                        data,
                        (SZ)sizeof(data)))
    {
        return false;
    }

    raw_x = (int16_t)(((uint16_t)data[0] << 8U) | data[1]);
    raw_z = (int16_t)(((uint16_t)data[2] << 8U) | data[3]);
    raw_y = (int16_t)(((uint16_t)data[4] << 8U) | data[5]);

    *mx_gauss = (float)raw_x / MAG_XY_LSB_PER_GAUSS;
    *my_gauss = (float)raw_y / MAG_XY_LSB_PER_GAUSS;
    *mz_gauss = (float)raw_z / MAG_Z_LSB_PER_GAUSS;
    return true;
}

bool lsm303dlhc_read(lsm303dlhc_t *device,
                     lsm303dlhc_sample_t *sample)
{
    if ((device == NULL) || (sample == NULL))
    {
        return false;
    }

    if (!lsm303dlhc_read_accelerometer(device,
                                       &sample->ax_mps2,
                                       &sample->ay_mps2,
                                       &sample->az_mps2) ||
        !lsm303dlhc_read_magnetometer(device,
                                      &sample->mx_gauss,
                                      &sample->my_gauss,
                                      &sample->mz_gauss))
    {
        return false;
    }

    sample->timestamp_us = monotonic_time_us();
    return true;
}

void lsm303dlhc_close(lsm303dlhc_t *device)
{
    if (device != NULL && device->initialized) (void)tk_cls_dev(device->i2c_device_id, 0U);
    if (device != NULL) { device->initialized = false; device->i2c_device_id = 0; }
}
