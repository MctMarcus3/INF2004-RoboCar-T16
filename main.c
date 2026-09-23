#include <stdio.h>

#include "pico/stdlib.h"

#include "pid.h"

int main(void)
{
    stdio_init_all();

    pid_t pid;

    pid_init(&pid,
             1.0f,
             0.1f,
             0.0f,
             -1.0f,
             1.0f);

    float target = 0.30f;
    float measured = 0.0f;

    while (true)
    {
        float output =
            pid_update(&pid,
                       target,
                       measured,
                       0.02f);

        /*
         * Fake motor behaviour.
         * We are pretending that PID output
         * makes the motor speed increase.
         */
        measured += output * 0.01f;

        printf(
            "Target: %.3f  Measured: %.3f  PID: %.3f\n",
            target,
            measured,
            output);

        sleep_ms(2000);
    }
}