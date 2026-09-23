#include <stdio.h>

#include "pico/stdlib.h"
#include "motor.h"

int main(void)
{
    stdio_init_all();

    sleep_ms(1500);

    motor_init();

    printf("Motor test starting\n");

    while (true)
    {
        printf("Left forward\n");

        motor_set_left(0.35F);
        motor_set_right(0.0F);

        sleep_ms(2000);

        motor_stop();
        sleep_ms(1000);


        printf("Left reverse\n");

        motor_set_left(-0.35F);

        sleep_ms(2000);

        motor_stop();
        sleep_ms(1000);


        printf("Right forward\n");

        motor_set_right(0.35F);

        sleep_ms(2000);

        motor_stop();
        sleep_ms(1000);


        printf("Right reverse\n");

        motor_set_right(-0.35F);

        sleep_ms(2000);

        motor_stop();
        sleep_ms(2000);
    }

    return 0;
}