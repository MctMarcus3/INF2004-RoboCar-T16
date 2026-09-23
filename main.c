// #include <stdio.h>

// #include "pico/stdlib.h"

// #include "pid.h"
// #include "ultrasonic.h"
// #include "imu.h"

// // int main(void)
// // {
// //     stdio_init_all();
    
// //     sleep_ms(2000);

// //     pid_t pid;

// //     pid_init(&pid,
// //              1.0f,
// //              0.1f,
// //              0.0f,
// //              -1.0f,
// //              1.0f);

// //     // float target = 0.30f;
// //     // float measured = 0.0f;

// //     ultrasonic_init();

// //     printf("Starting IMU...\n");

// //     if(!imu_init()){
// //         printf("IMU Failed\n");

// //         while (true)
// //         {
// //             sleep_ms(1000);
// //         }
        
// //     }
// //     printf("IMU initialized successfully!\n");
// //     imu_data_t data;
// //     while (true)
// //     {
// //         // float output =
// //         //     pid_update(&pid,
// //         //                target,
// //         //                measured,
// //         //                0.02f);

// //         // measured += output * 0.01f;

// //         // printf(
// //         //     "Target: %.3f  Measured: %.3f  PID: %.3f\n",
// //         //     target,
// //         //     measured,
// //         //     output);

// //         // sleep_ms(2000.);
        
// //         /*-------Ultrasonic Testing-------*/
// //         // float distance_cm;

// //         // distance_cm = ultrasonic_get_distance_cm();

// //         // if (distance_cm < 0.0f)
// //         // {
// //         //     printf("No echo detected\n");
// //         // }
// //         // else
// //         // {
// //         //     printf("Distance: %.2f cm\n", distance_cm);
// //         // }

// //         // sleep_ms(500);

// //         /*-------IMU Testing-------*/
// //         if (imu_read(&data))
// //         {
// //             printf(
// //                 "ACC: X=%.3f Y=%.3f Z=%.3f | "
// //                 "MAG: X=%.3f Y=%.3f Z=%.3f\n",
// //                 data.accel_x,
// //                 data.accel_y,
// //                 data.accel_z,
// //                 data.mag_x,
// //                 data.mag_y,
// //                 data.mag_z
// //             );
// //         }
// //         else
// //         {
// //             printf("IMU read failed\n");
// //         }

// //         sleep_ms(200);
// //     }

// //     return 0;    
// // }

#include <stdio.h>

#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define I2C_PORT i2c0
#define SDA_PIN  4
#define SCL_PIN  5

int main(void)
{
    stdio_init_all();
    sleep_ms(2000);

    i2c_init(I2C_PORT, 100000);

    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);

    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);

    printf("Starting I2C scan...\n");

    while (true)
    {
        bool found_any = false;

        for (int address = 1; address < 127; address++)
        {
            uint8_t dummy;
            int result;

            result = i2c_read_blocking(
                I2C_PORT,
                address,
                &dummy,
                1,
                false
            );

            if (result >= 0)
            {
                printf("Found device at 0x%02X\n", address);
                found_any = true;
            }
        }

        if (!found_any)
        {
            printf("No I2C devices found\n");
        }

        printf("Scan finished\n\n");

        sleep_ms(3000);
    }
}