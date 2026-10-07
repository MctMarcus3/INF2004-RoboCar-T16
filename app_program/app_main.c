/*
 * Buddy 4 LSM303DLHC application for micro T-Kernel 3.0 on RP2040.
 *
 * The sensor task is pinned to processor 1 in an SMP build. This gives the
 * kernel I2C0 driver and its interrupt handler one clear hardware owner while
 * leaving processor 2 available for the other RoboCar tasks.
 */

#include <tk/tkernel.h>
#include <tm/tmonitor.h>

#include "buddy4_utk.h"
#include "demo_tasks.h"
#include "usb_console_compat.h"
#include "PID.h"

#define SAMPLE_PERIOD_MS       (10U)
#define PRINT_PERIOD_SAMPLES   (10U)
#define TASK_STACK_SIZE        (4096U)

typedef struct
{
    const UB *sign;
    UINT whole;
    UINT fraction;
} fixed_value_t;

LOCAL buddy4_t buddy;

static fixed_value_t fixed_value(float value, UINT scale)
{
    fixed_value_t converted;
    long scaled;
    unsigned long magnitude;

    scaled = (long)((value * (float)scale) +
                    ((value >= 0.0F) ? 0.5F : -0.5F));
    if (scaled < 0)
    {
        converted.sign = (const UB *)"-";
        magnitude = (unsigned long)(-scaled);
    }
    else
    {
        converted.sign = (const UB *)"";
        magnitude = (unsigned long)scaled;
    }

    converted.whole = (UINT)(magnitude / scale);
    converted.fraction = (UINT)(magnitude % scale);
    return converted;
}

static void print_report(const buddy4_report_t *report)
{
    fixed_value_t pitch = fixed_value(report->pitch_deg, 100U);
    fixed_value_t roll = fixed_value(report->roll_deg, 100U);
    fixed_value_t heading = fixed_value(report->heading_deg, 100U);
    fixed_value_t turn = fixed_value(report->turn_rate_dps, 100U);
    fixed_value_t acceleration =
        fixed_value(report->acceleration_magnitude_g, 100U);
    fixed_value_t current =
        fixed_value(report->current_hump_height_m, 1000U);
    fixed_value_t last = fixed_value(report->last_hump_height_m, 1000U);
    fixed_value_t maximum =
        fixed_value(report->maximum_hump_height_m, 1000U);

    /* tm_printf intentionally has no floating-point formatter. */
    tm_printf((UB *)
              "pitch=%s%u.%02u roll=%s%u.%02u heading=%s%u.%02u "
              "turn=%s%u.%02u acc=%s%u.%02ug state=%s event=%s "
              "current=%s%u.%03um last=%s%u.%03um max=%s%u.%03um\n",
              pitch.sign, pitch.whole, pitch.fraction,
              roll.sign, roll.whole, roll.fraction,
              heading.sign, heading.whole, heading.fraction,
              turn.sign, turn.whole, turn.fraction,
              acceleration.sign, acceleration.whole, acceleration.fraction,
              (UB *)imu_hump_state_name(report->hump_state),
              (UB *)imu_motion_event_name(report->motion_event),
              current.sign, current.whole, current.fraction,
              last.sign, last.whole, last.fraction,
              maximum.sign, maximum.whole, maximum.fraction);
}

LOCAL void buddy4_task(INT stacd, void *exinf)
{
    const buddy4_report_t *report;
    UW print_counter = 0U;
    INT index;

    (void)stacd;
    (void)exinf;

    /* Wait for USB-CDC enumeration; UART builds pass immediately. */
    for (index = 0; index < 200 && tm_usb_state() < 2; index++)
    {
        (void)tk_dly_tsk(100);
    }
    (void)tk_dly_tsk(500);

    tm_printf((UB *)"\n=== Buddy 4 / micro T-Kernel 3.0 ===\n");
#if TK_SUPPORT_SMP
    tm_printf((UB *)"SMP build: sensor task pinned to processor 1\n");
#else
    tm_printf((UB *)"single-core build\n");
#endif
    tm_printf((UB *)"I2C0: SDA=GP%u, SCL=GP%u\n",
              BUDDY4_DEFAULT_SDA_PIN,
              BUDDY4_DEFAULT_SCL_PIN);

    if (!buddy4_init(&buddy))
    {
        tm_printf((UB *)
                  "ERROR: LSM303DLHC not detected; check power and GP4/GP5.\n");
        while (1)
        {
            (void)tk_dly_tsk(1000);
        }
    }

    tm_printf((UB *)"Keep the vehicle still and level for calibration...\n");
    if (!buddy4_calibrate_stationary(&buddy,
                                     BUDDY4_CALIBRATION_SAMPLES,
                                     SAMPLE_PERIOD_MS))
    {
        tm_printf((UB *)"ERROR: IMU calibration failed\n");
        while (1)
        {
            (void)tk_dly_tsk(1000);
        }
    }
    tm_printf((UB *)"Calibration complete\n");

    while (1)
    {
        if (!buddy4_update(&buddy))
        {
            tm_printf((UB *)"WARN: sensor read/update failed\n");
            (void)tk_dly_tsk(SAMPLE_PERIOD_MS);
            continue;
        }

        report = buddy4_get_report(&buddy);
        print_counter++;
        if ((report != NULL) &&
            (print_counter >= PRINT_PERIOD_SAMPLES))
        {
            print_counter = 0U;
            print_report(report);
        }

        if ((report != NULL) && report->hump_completed)
        {
            fixed_value_t height =
                fixed_value(report->last_hump_height_m, 1000U);
            fixed_value_t highest =
                fixed_value(report->maximum_hump_height_m, 1000U);

            tm_printf((UB *)
                      "HUMP_COMPLETE: number=%u height=%s%u.%03um "
                      "highest=%s%u.%03um\n",
                      (UINT)report->completed_hump_count,
                      height.sign, height.whole, height.fraction,
                      highest.sign, highest.whole, highest.fraction);
        }

        (void)tk_dly_tsk(SAMPLE_PERIOD_MS);
    }
}

LOCAL T_CTSK buddy4_task_config = {
    .itskpri = 5,
    .stksz = TASK_STACK_SIZE,
    .task = buddy4_task,
#if TK_SUPPORT_SMP
    .tskatr = TA_HLNG | TA_RNG3 | TA_ASSPRC,
    .assprc = TP_PRC1,
#else
    .tskatr = TA_HLNG | TA_RNG3,
#endif
};

LOCAL PID_Controller left_pid;
LOCAL PID_Controller right_pid;

// LOCAL T_CTSK blink_task_config = {
//     .itskpri = 10,
//     .stksz = TASK_STACK_SIZE,
//     .task = blink_task,
//     .tskatr = TA_HLNG | TA_RNG3,
// };

LOCAL void motor_pid_task(INT stacd, void *exinf)
{
    float target_left;
    float target_right;

    float actual_left;
    float actual_right;

    float left_output;
    float right_output;

    const float dt = 0.01f;   /* 10 ms = 100 Hz */

    (void)stacd;
    (void)exinf;

    pid_init(
        &left_pid,
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        100.0f
    );

    pid_init(
        &right_pid,
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        100.0f
    );

    target_left  = 50.0f;
    target_right = 50.0f;

    while (1) {

        /*
         * Get speed measured from encoders
         */
        actual_left =
            encoder_get_left_speed();

        actual_right =
            encoder_get_right_speed();

        /*
         * PID
         */
        left_output =
            pid_update(
                &left_pid,
                target_left,
                actual_left,
                dt
            );
        
        right_output = 
            pid_update(
                &right_pid,
                target_right,
                actual_right,
                dt
            )
        /*
         * Apply PWM
         */
        motor_set_left_pwm(left_output);
        motor_set_right_pwm(right_output);

        /*
         * 10 ms control loop
         */
        tk_dly_tsk(10);
    }
}

LOCAL BOOL start_task(const UB *name, T_CTSK *config)
{
    ID task_id = tk_cre_tsk(config);

    if (task_id <= E_OK)
    {
        tm_printf((UB *)"[init] tk_cre_tsk(%s) failed, er=%d\n",
                  (UB *)name,
                  task_id);
        return FALSE;
    }

    if (tk_sta_tsk(task_id, 0) < E_OK)
    {
        tm_printf((UB *)"[init] tk_sta_tsk(%s) failed\n", (UB *)name);
        return FALSE;
    }
    return TRUE;
}

EXPORT INT usermain(void)
{
    // if (!start_task((const UB *)"blink", &blink_task_config))
    // {
    //     return 1;
    // }
    if (!start_task((const UB *)"buddy4", &buddy4_task_config))
    {
        return 1;
    }

    (void)tk_slp_tsk(TMO_FEVR);
    return 0;
}
