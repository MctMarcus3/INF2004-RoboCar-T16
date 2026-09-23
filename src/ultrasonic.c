#include <stdint.h>

#include "ultrasonic.h"

#include "pico/stdlib.h"

#define TRIG_PIN 1
#define ECHO_PIN 0

#define ECHO_TIMEOUT_US 30000

void ultrasonic_init(void)
{
    gpio_init(TRIG_PIN);
    gpio_set_dir(TRIG_PIN, GPIO_OUT);

    gpio_init(ECHO_PIN);
    gpio_set_dir(ECHO_PIN, GPIO_IN);

    gpio_put(TRIG_PIN, 0);
}

float ultrasonic_get_distance_cm(void)
{
    uint64_t start_time;
    uint64_t end_time;
    uint64_t timeout_time;
    uint64_t echo_duration;

    /* Make sure trigger starts LOW */
    gpio_put(TRIG_PIN, 0);
    sleep_us(2);

    /* Send 10 us trigger pulse */
    gpio_put(TRIG_PIN, 1);
    sleep_us(10);
    gpio_put(TRIG_PIN, 0);

    /*
     * Wait for ECHO to become HIGH.
     * Timeout prevents the program from hanging forever.
     */
    timeout_time = time_us_64() + ECHO_TIMEOUT_US;

    while (gpio_get(ECHO_PIN) == 0)
    {
        if (time_us_64() > timeout_time)
        {
            return -1.0f;
        }
    }

    start_time = time_us_64();

    /*
     * Wait for ECHO to become LOW again.
     */
    timeout_time = start_time + ECHO_TIMEOUT_US;

    while (gpio_get(ECHO_PIN) == 1)
    {
        if (time_us_64() > timeout_time)
        {
            return -1.0f;
        }
    }

    end_time = time_us_64();

    echo_duration = end_time - start_time;

    /*
     * HC-SR04 style conversion:
     *
     * distance (cm) ≈ echo duration (us) / 58
     */
    return (float)echo_duration / 58.0f;
}