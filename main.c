#include <stdio.h>

#include "pico/stdlib.h"

#include "encoder.h"
#include "pid.h"
#include "ultrasonic.h"
#include "imu.h"

#define UPDATE_PERIOD_MS 20U
int main(void)
{
    //intialize 
    stdio_init_all();
    
    sleep_ms(2000);

    pid_t pid;

    pid_init(&pid,
             1.0f,
             0.1f,
             0.0f,
             -1.0f,
             1.0f);

    // float target = 0.30f;
    // float measured = 0.0f;

    ultrasonic_init();
    encoder_init();
    printf("Encoder test starting.....\n");
    while (true)
    {
        encoder_update(0.020F);

        printf(
            "L count=%ld  R count=%ld | "
            "L dist=%.3f m  R dist=%.3f m | "
            "L speed=%.3f m/s  R speed=%.3f m/s\n",
            (long)encoder_get_left_count(),
            (long)encoder_get_right_count(),
            encoder_get_left_distance(),
            encoder_get_right_distance(),
            encoder_get_left_speed(),
            encoder_get_right_speed()
        );

        sleep_ms(UPDATE_PERIOD_MS);
    }
    return 0;    
}

