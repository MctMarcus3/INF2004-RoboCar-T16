#include "buddy4_kernel.h"
#include <tm/tmonitor.h>
#include "robot_state.h"
#include "robot_shared.h"
#include "buddy4_runtime.h"
#include "motor.h"
#include "encoder.h"
#include "barcode.h"
#include "line_sensor.h"
#include "robot_navigation.h"
#include "task_display.h"
#include "task_motion.h"
#include "task_perception.h"
#include "task_telemetry.h"
#include "robot_hardware.h"
#include "config_store.h"
#include "buddy1.h"
#include "robot_diagnostics.h"
#if ROBOT_BUDDY5_ULTRASONIC_TEST
#include "../tools/legacy_buddy5_bench.c"
#endif
static BOOL start_task(void (*entry)(INT, void *), INT priority, SZ stack, BOOL core0)
{
    T_CTSK spec = {0};
    spec.tskatr = TA_HLNG | TA_RNG3;
    spec.task = entry;
    spec.itskpri = priority;
    spec.stksz = stack;
#if TK_SUPPORT_SMP
    spec.tskatr |= TA_ASSPRC;
    spec.assprc = core0 ? TP_PRC1 : 2U;
#else
    (void)core0;
#endif
    ID task = tk_cre_tsk(&spec);
    return task > 0 && tk_sta_tsk(task, 0) >= E_OK;
}
EXPORT INT usermain(void)
{
#if ROBOT_BUDDY4_IMU_TEST
    motor_init();
    motor_stop();
    if (!robot_state_init() || !robot_shared_init()) return -1;
    /* Read encoder IRQs while pushing by hand; never start any drive task. */
    if (!encoder_init()) {
        motor_stop();
        tm_printf((UB *)"[B4 TEST] Encoder capture unavailable; motors stopped.\n");
        return -1;
    }
    tm_printf((UB *)"[B4 TEST] Encoder capture active; push by hand, motors disabled.\n");
    if (!start_task(buddy4_task, BUDDY4_TASK_PRIORITY, 4096, FALSE) ||
        !start_task(buddy4_diagnostics_task, 14, 2048, FALSE)) return -1;
    for (;;) {
        motor_stop();
        (void)tk_dly_tsk(1000);
    }
#elif ROBOT_BUDDY5_ULTRASONIC_TEST
    extern INT buddy5_bench_main(void);
    return buddy5_bench_main();
#else
    motor_init();
    motor_stop();
    if (!robot_state_init() || !robot_shared_init() || !config_store_init() || !buddy1_init())
    {
        tm_printf((UB *)"[BOOT] Shared/config initialization failed; motors stopped\n");
        return -1;
    }
    robot_ultrasonic_startup();
    (void)robot_diagnostics_init(); /* Optional debug queue must never prevent autonomy. */
    robot_actions_init();
    line_sensor_init();
    barcode_init();
    if (!encoder_init())
    {
        tm_printf((UB *)"[BOOT] GPIO capture initialization failed\n");
        return -1;
    }
    if (!start_task(safety_task, 4, 2048, FALSE) ||
        !start_task(robocar_motion_task, 6, 3072, FALSE) ||
        !start_task(line_barcode_task, 7, 2048, FALSE) ||
        !start_task(buddy4_task, BUDDY4_TASK_PRIORITY, 4096, FALSE) ||
        !start_task(navigation_task, 9, 3072, FALSE) ||
        !start_task(perception_task, 10, 3072, FALSE) ||
        !start_task(telemetry_mqtt_task, 11, 4096, TRUE) ||
        !start_task(display_task, 12, 2048, FALSE)
#if !BUDDY1
        || !start_task(buddy4_diagnostics_task, 14, 2048, FALSE)
#endif
    )
    {
        for (;;)
        {
            motor_stop();
            (void)tk_dly_tsk(10);
        }
    }
    robot_state_lock();
    robot_state_get()->application_ready = 1;
    robot_state_unlock();
#if ROBOT_LINE_FOLLOW_TEST
    tm_printf((UB *)"[BOOT] LINE TEST: DISARMED, NO OBSTACLE PROTECTION. Release then press GP20; "
                    "one run per boot, 5s maximum, 4cm/s target, PWM <=25%%. GP21 stops.\n");
#else
    tm_printf((UB *)"[BOOT] Integrated firmware DISARMED. GP20=start, GP21=stop. Sonar uses the "
                    "configured wiring; fresh valid sensors are required before arming.\n");
#endif
    for (;;)
    {
        (void)tk_dly_tsk(1000);
    }
#endif
}
