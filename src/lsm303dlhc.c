#include "lsm303dlhc.h"

#include <stddef.h>

#include "hardware/gpio.h"
#include "pico/time.h"

#define CTRL_REG1_A      (0x20U)
#define CTRL_REG4_A      (0x23U)
#define OUT_X_L_A        (0x28U)

#define CRA_REG_M        (0x00U)
#define CRB_REG_M        (0x01U)
#define MR_REG_M         (0x02U)
#define OUT_X_H_M        (0x03U)
#define IRA_REG_M        (0x0AU)

#define ACCEL_AUTO_INC   (0x80U)
#define ACCEL_CTRL1_100HZ_XYZ (0x57U)
#define ACCEL_CTRL4_BDU_HR_2G (0x88U)
#define MAG_CRA_75HZ     (0x18U)
#define MAG_CRB_1P3G     (0x20U)
#define MAG_CONTINUOUS   (0x00U)

#define STANDARD_GRAVITY_MPS2 (9.80665F)
#define ACCEL_2G_HR_G_PER_LSB (0.001F)
#define MAG_XY_LSB_PER_GAUSS  (1100.0F)
#define MAG_Z_LSB_PER_GAUSS   (980.0F)

static bool write_register(lsm303dlhc_t *device,
                           uint8_t address,
                           uint8_t reg,
                           uint8_t value)
{
    uint8_t buffer[2];
    int written;

    buffer[0] = reg;
    buffer[1] = value;
    written = i2c_write_blocking(device->i2c, address, buffer, 2U, false);

    return (written == 2);
}

static bool read_registers(lsm303dlhc_t *device,
                           uint8_t address,
                           uint8_t first_reg,
                           uint8_t *buffer,
                           size_t length)
{
    int written;
    int read;

    written = i2c_write_blocking(device->i2c,
                                 address,
                                 &first_reg,
                                 1U,
                                 true);
    if (written != 1)
    {
        return false;
    }

    read = i2c_read_blocking(device->i2c,
                             address,
                             buffer,
                             length,
                             false);

    return (read == (int)length);
}

bool lsm303dlhc_init(lsm303dlhc_t *device,
                     i2c_inst_t *i2c,
                     uint8_t sda_pin,
                     uint8_t scl_pin,
                     uint32_t baudrate_hz)
{
    uint8_t identification[3];

    if ((device == NULL) || (i2c == NULL))
    {
        return false;
    }

    device->i2c = i2c;
    device->sda_pin = sda_pin;
    device->scl_pin = scl_pin;
    device->baudrate_hz = baudrate_hz;
    device->initialized = false;

    (void)i2c_init(device->i2c, device->baudrate_hz);
    gpio_set_function(device->sda_pin, GPIO_FUNC_I2C);
    gpio_set_function(device->scl_pin, GPIO_FUNC_I2C);
    gpio_pull_up(device->sda_pin);
    gpio_pull_up(device->scl_pin);

    if (!read_registers(device,
                        LSM303DLHC_MAG_ADDRESS,
                        IRA_REG_M,
                        identification,
                        sizeof(identification)))
    {
        return false;
    }

    if ((identification[0] != (uint8_t)'H') ||
        (identification[1] != (uint8_t)'4') ||
        (identification[2] != (uint8_t)'3'))
    {
        return false;
    }

    if (!write_register(device,
                        LSM303DLHC_ACCEL_ADDRESS,
                        CTRL_REG1_A,
                        ACCEL_CTRL1_100HZ_XYZ))
    {
        return false;
    }

    if (!write_register(device,
                        LSM303DLHC_ACCEL_ADDRESS,
                        CTRL_REG4_A,
                        ACCEL_CTRL4_BDU_HR_2G))
    {
        return false;
    }

    if (!write_register(device,
                        LSM303DLHC_MAG_ADDRESS,
                        CRA_REG_M,
                        MAG_CRA_75HZ))
    {
        return false;
    }

    if (!write_register(device,
                        LSM303DLHC_MAG_ADDRESS,
                        CRB_REG_M,
                        MAG_CRB_1P3G))
    {
        return false;
    }

    if (!write_register(device,
                        LSM303DLHC_MAG_ADDRESS,
                        MR_REG_M,
                        MAG_CONTINUOUS))
    {
        return false;
    }

    sleep_ms(10U);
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
                        sizeof(data)))
    {
        return false;
    }

    raw_x = (int16_t)(((uint16_t)data[1] << 8U) | data[0]);
    raw_y = (int16_t)(((uint16_t)data[3] << 8U) | data[2]);
    raw_z = (int16_t)(((uint16_t)data[5] << 8U) | data[4]);

    raw_x = (int16_t)(raw_x >> 4);
    raw_y = (int16_t)(raw_y >> 4);
    raw_z = (int16_t)(raw_z >> 4);

    *ax_mps2 = (float)raw_x * ACCEL_2G_HR_G_PER_LSB * STANDARD_GRAVITY_MPS2;
    *ay_mps2 = (float)raw_y * ACCEL_2G_HR_G_PER_LSB * STANDARD_GRAVITY_MPS2;
    *az_mps2 = (float)raw_z * ACCEL_2G_HR_G_PER_LSB * STANDARD_GRAVITY_MPS2;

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
                        sizeof(data)))
    {
        return false;
    }

    /* The magnetometer register order is X, Z, Y and is big-endian. */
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
                                       &sample->az_mps2))
    {
        return false;
    }

    if (!lsm303dlhc_read_magnetometer(device,
                                      &sample->mx_gauss,
                                      &sample->my_gauss,
                                      &sample->mz_gauss))
    {
        return false;
    }

    sample->timestamp_us = to_us_since_boot(get_absolute_time());
    return true;
}
