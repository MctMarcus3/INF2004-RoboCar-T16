#ifndef BUDDY4_RUNTIME_H
#define BUDDY4_RUNTIME_H
#include "buddy4_kernel.h"
#include "robot_shared.h"
#ifndef BUDDY4_TASK_PRIORITY
#define BUDDY4_TASK_PRIORITY 8 /* retain existing local priority; measure deadlines */
#endif
uint64_t buddy4_time_us(void);
void buddy4_task(INT stacd, void *exinf);
void buddy4_diagnostics_task(INT stacd, void *exinf);
/* Startup calibration gate only; runtime IMU faults do not command motors. */
bool buddy4_startup_ready(void);
#endif
