#include "imu.h"

#include <stdint.h>
#include <stddef.h>

#include "hardware/i2c.h"
#include "pico/stdlib.h"


//I2C configuration
#define IMU_I2C_PORT       i2c0
#define IMU_SDA_PIN        0
#define IMU_SCL_PIN        1
#define IMU_I2C_SPEED      100000

//Addresses
#define ACCEL_ADDR_1 0x19
#define ACCEL_ADDR_2 0x18
#define MAG_ADDR 0x1E

//AACEL Registers
#define CTRL_REG1_A 0x20
#define CTRL_REG4_A 0x23

#define OUT_X_L_A 0x28

//MAG Registers
#define CRA_REG_M 0x00
#define CRB_REG_M 0x01
#define MR_REG_M 0x02

#define OUT_X_H_M 0x03

static uint8_t accel_address = ACCEL_ADDR_1;

//Check whether an I2C device exists
static bool i2c_device_present(uint8_t address)
{
    uint8_t dummy = 0;

    int result = i2c_write_blocking(
        IMU_I2C_PORT,
        address,
        &dummy,
        1,
        false
    );

    return result >= 0;
}

//Write One Register
static bool write_register(uint8_t device_address,
                           uint8_t register_address,
                           uint8_t value)
{
    uint8_t buffer[2];

    buffer[0] = register_address;
    buffer[1] = value;

    int result = i2c_write_blocking(
        IMU_I2C_PORT,
        device_address,
        buffer,
        2,
        false
    );

    return result == 2;
}

//Read Register
static bool read_registers(uint8_t device_address,
                           uint8_t register_address,
                           uint8_t *buffer,
                           size_t length)
{
    int result;

    result = i2c_write_blocking(
        IMU_I2C_PORT,
        device_address,
        &register_address,
        1,
        true
    );

    if (result != 1)
    {
        return false;
    }

    result = i2c_read_blocking(
        IMU_I2C_PORT,
        device_address,
        buffer,
        length,
        false
    );

    return result == (int)length;
}

//Initialise IMU
bool imu_init(void)
{
    /*
     * Initialise I2C.
     */
    i2c_init(IMU_I2C_PORT, IMU_I2C_SPEED);

    /*
     * Configure SDA and SCL pins for I2C.
     */
    gpio_set_function(IMU_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(IMU_SCL_PIN, GPIO_FUNC_I2C);

    /*
     * Enable internal pull-ups.
     *
     * Many GY-511 modules already have pull-up resistors,
     * but enabling Pico pull-ups is useful during testing.
     */
    gpio_pull_up(IMU_SDA_PIN);
    gpio_pull_up(IMU_SCL_PIN);


    /*
     * --------------------------------------------------------
     * Detect accelerometer address
     * --------------------------------------------------------
     */

    if (i2c_device_present(ACCEL_ADDR_1))
    {
        accel_address = ACCEL_ADDR_1;
    }
    else if (i2c_device_present(ACCEL_ADDR_2))
    {
        accel_address = ACCEL_ADDR_2;
    }
    else
    {
        return false;
    }


    /*
     * Check magnetometer.
     */
    if (!i2c_device_present(MAG_ADDR))
    {
        return false;
    }


    /*
     * --------------------------------------------------------
     * Configure accelerometer
     * --------------------------------------------------------
     *
     * CTRL_REG1_A = 0x57
     *
     * 0101 0111
     *
     * ODR = 100 Hz
     * normal mode
     * X enabled
     * Y enabled
     * Z enabled
     */

    if (!write_register(accel_address,
                        CTRL_REG1_A,
                        0x57))
    {
        return false;
    }


    /*
     * CTRL_REG4_A = 0x88
     *
     * BDU = 1
     * ±2 g full scale
     * High-resolution mode enabled
     *
     * In ±2 g high-resolution mode,
     * sensitivity is approximately 1 mg/LSB.
     */

    if (!write_register(accel_address,
                        CTRL_REG4_A,
                        0x88))
    {
        return false;
    }

    sleep_ms(10);
    
    return true;
}

static bool read_accelerometer(imu_data_t *data)
{
    uint8_t buffer[6];

    /*
     * Bit 7 enables register auto-increment for
     * accelerometer multi-byte reads.
     */

    uint8_t start_register = OUT_X_L_A | 0x80;

    if (!read_registers(
            accel_address,
            start_register,
            buffer,
            6))
    {
        return false;
    }


    /*
     * Accelerometer output is little-endian:
     *
     * X_L, X_H
     * Y_L, Y_H
     * Z_L, Z_H
     */

    int16_t raw_x =
        (int16_t)((buffer[1] << 8) | buffer[0]);

    int16_t raw_y =
        (int16_t)((buffer[3] << 8) | buffer[2]);

    int16_t raw_z =
        (int16_t)((buffer[5] << 8) | buffer[4]);


    /*
     * LSM303DLHC acceleration is left-aligned.
     *
     * High-resolution mode gives 12 useful bits,
     * so shift right by 4.
     */

    raw_x >>= 4;
    raw_y >>= 4;
    raw_z >>= 4;


    /*
     * ±2 g high-resolution sensitivity:
     *
     * 1 mg / LSB
     *
     * 1000 mg = 1 g
     */

    data->accel_x =
        (float)raw_x * 0.001f;

    data->accel_y =
        (float)raw_y * 0.001f;

    data->accel_z =
        (float)raw_z * 0.001f;


    return true;
}


/*
 * ------------------------------------------------------------
 * Read magnetometer
 * ------------------------------------------------------------
 */

static bool read_magnetometer(imu_data_t *data)
{
    uint8_t buffer[6];

    if (!read_registers(
            MAG_ADDR,
            OUT_X_H_M,
            buffer,
            6))
    {
        return false;
    }


    /*
     * Magnetometer register order is unusual:
     *
     * X high
     * X low
     * Z high
     * Z low
     * Y high
     * Y low
     */

    int16_t raw_x =
        (int16_t)((buffer[0] << 8) | buffer[1]);

    int16_t raw_z =
        (int16_t)((buffer[2] << 8) | buffer[3]);

    int16_t raw_y =
        (int16_t)((buffer[4] << 8) | buffer[5]);


    /*
     * ±1.3 gauss mode:
     *
     * X/Y sensitivity = 1100 LSB/gauss
     * Z sensitivity   = 980 LSB/gauss
     */

    data->mag_x =
        (float)raw_x / 1100.0f;

    data->mag_y =
        (float)raw_y / 1100.0f;

    data->mag_z =
        (float)raw_z / 980.0f;


    return true;
}


/*
 * ------------------------------------------------------------
 * Public read function
 * ------------------------------------------------------------
 */

bool imu_read(imu_data_t *data)
{
    if (data == NULL)
    {
        return false;
    }

    if (!read_accelerometer(data))
    {
        return false;
    }

    if (!read_magnetometer(data))
    {
        return false;
    }

    return true;
}
