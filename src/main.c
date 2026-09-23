#include <stdio.h>

#include "buddy4.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"

#define SAMPLE_PERIOD_MS (10U)
#define PRINT_PERIOD_SAMPLES (10U)

int main(void)
{
    static buddy4_t buddy;
    const buddy4_report_t *report;
    uint32_t print_counter = 0U;

    stdio_init_all();
    sleep_ms(1500U);

    printf("Buddy 4 LSM303DLHC starting\n");
    printf("I2C0: SDA=GP%u, SCL=GP%u\n",
           BUDDY4_DEFAULT_SDA_PIN,
           BUDDY4_DEFAULT_SCL_PIN);

    if (!buddy4_init(&buddy,
                     i2c0,
                     BUDDY4_DEFAULT_SDA_PIN,
                     BUDDY4_DEFAULT_SCL_PIN))
    {
        printf("ERROR: LSM303DLHC not detected. Check power, SDA and SCL.\n");
        while (true)
        {
            sleep_ms(1000U);
        }
    }

    printf("Keep the vehicle still and level for calibration...\n");
    if (!buddy4_calibrate_stationary(&buddy,
                                     BUDDY4_CALIBRATION_SAMPLES,
                                     SAMPLE_PERIOD_MS))
    {
        printf("ERROR: calibration failed\n");
        while (true)
        {
            sleep_ms(1000U);
        }
    }
    printf("Calibration complete\n");

    while (true)
    {
        if (!buddy4_update(&buddy))
        {
            printf("WARN: sensor read/update failed\n");
            sleep_ms(SAMPLE_PERIOD_MS);
            continue;
        }

        report = buddy4_get_report(&buddy);
        print_counter++;

        if ((report != NULL) && (print_counter >= PRINT_PERIOD_SAMPLES))
        {
            print_counter = 0U;
            printf("pitch=%7.2f roll=%7.2f heading=%7.2f "
                   "turn=%7.2f acc=%5.2fg state=%s event=%s "
                   "current=%6.3fm last=%6.3fm max=%6.3fm\n",
                   report->pitch_deg,
                   report->roll_deg,
                   report->heading_deg,
                   report->turn_rate_dps,
                   report->acceleration_magnitude_g,
                   imu_hump_state_name(report->hump_state),
                   imu_motion_event_name(report->motion_event),
                   report->current_hump_height_m,
                   report->last_hump_height_m,
                   report->maximum_hump_height_m);
        }

        if ((report != NULL) && report->hump_completed)
        {
            printf("HUMP_COMPLETE: number=%lu height=%.3fm highest=%.3fm\n",
                   (unsigned long)report->completed_hump_count,
                   report->last_hump_height_m,
                   report->maximum_hump_height_m);
        }

        sleep_ms(SAMPLE_PERIOD_MS);
    }
}
