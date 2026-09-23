/*
 * micro T-Kernel integration template.
 *
 * This file is intentionally not part of the standalone Pico CMake target.
 * Add it to the team's RTOS build after confirming the exact micro T-Kernel
 * port and include paths. The sensor and processing modules need no changes.
 */

#include <stdio.h>

#include <tk/tkernel.h>

#include "buddy4.h"
#include "hardware/i2c.h"

#define BUDDY4_TASK_PRIORITY   (10)
#define BUDDY4_TASK_STACK_SIZE (2048)
#define BUDDY4_TASK_PERIOD_MS  (10)

static buddy4_t g_buddy4;

static void buddy4_task(INT start_code, void *extended_information)
{
    const buddy4_report_t *report;

    (void)start_code;
    (void)extended_information;

    if (!buddy4_init(&g_buddy4,
                     i2c0,
                     BUDDY4_DEFAULT_SDA_PIN,
                     BUDDY4_DEFAULT_SCL_PIN))
    {
        printf("Buddy 4 sensor initialization failed\n");
        tk_ext_tsk();
    }

    if (!buddy4_calibrate_stationary(&g_buddy4,
                                     BUDDY4_CALIBRATION_SAMPLES,
                                     BUDDY4_TASK_PERIOD_MS))
    {
        printf("Buddy 4 calibration failed\n");
        tk_ext_tsk();
    }

    for (;;)
    {
        if (buddy4_update(&g_buddy4))
        {
            report = buddy4_get_report(&g_buddy4);

            /*
             * Send/copy *report to the central vehicle controller here.
             * Prefer an RTOS message queue or protected shared structure.
             */
            (void)report;
        }

        (void)tk_dly_tsk(BUDDY4_TASK_PERIOD_MS);
    }
}

ID buddy4_create_task(void)
{
    T_CTSK task_configuration =
    {
        .tskatr = TA_HLNG | TA_RNG0,
        .task = buddy4_task,
        .itskpri = BUDDY4_TASK_PRIORITY,
        .stksz = BUDDY4_TASK_STACK_SIZE
    };
    ID task_id;

    task_id = tk_cre_tsk(&task_configuration);
    if (task_id >= E_OK)
    {
        if (tk_sta_tsk(task_id, 0) < E_OK)
        {
            return E_SYS;
        }
    }

    return task_id;
}
