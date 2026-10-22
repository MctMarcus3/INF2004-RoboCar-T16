#include "buddy4_kernel.h"
#include <tm/tmonitor.h>
#include "robot_state.h"
#include "robot_shared.h"
#include "buddy4_runtime.h"
#include "motor.h"
#include "encoder.h"
#include "task_display.h"
#include "task_motion.h"
#include "task_perception.h"
#include "task_telemetry.h"
#include "robot_hardware.h"

static BOOL start_task(void (*entry)(INT, void *), INT priority, SZ stack, BOOL imu_owner) {
    T_CTSK spec = {0};
    spec.tskatr = TA_HLNG | TA_RNG3;
    spec.task = entry;
    spec.itskpri = priority;
    spec.stksz = stack;
#if TK_SUPPORT_SMP
    if (imu_owner) {
        spec.tskatr |= TA_ASSPRC;
        spec.assprc = TP_PRC1;
    }
#else
    (void)imu_owner;
#endif
    ID task = tk_cre_tsk(&spec);
    return task > 0 && tk_sta_tsk(task, 0) >= E_OK;
}
EXPORT INT usermain(void) {
    motor_init();
    motor_stop();
    if (!robot_state_init() || !robot_shared_init() || !encoder_init()) {
        tm_printf((UB *)"[BOOT] Shared-state initialization failed; motors stopped\n");
        return -1;
    }
    /* Initialize every shared object before starting any consumers. */
    if (
#if !ROBOT_WHEEL_SPEED_TEST
        !start_task(buddy4_task, BUDDY4_TASK_PRIORITY, 4096, TRUE) ||
        !start_task(buddy4_diagnostics_task, 14, 2048, FALSE) ||
#endif
        !start_task(robocar_motion_task, 8, 2048, FALSE) ||
#if !ROBOT_WHEEL_SPEED_TEST
        !start_task(perception_task, 9, 2048, FALSE) ||
#endif
        !start_task(display_task, 10, 2048, FALSE)
#if !ROBOT_OFFLINE_TEST
        || !start_task(telemetry_mqtt_task, 11, 4096, FALSE)
#endif
        ) {
        tm_printf((UB *)"[BOOT] Task creation failed; reboot required\n");
        for (;;) { motor_stop(); (void)tk_dly_tsk(10); }
    }
    for (;;) (void)tk_dly_tsk(1000);
    return 0;
}
