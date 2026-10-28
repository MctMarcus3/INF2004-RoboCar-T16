#ifndef BUDDY4_RUNTIME_H
#define BUDDY4_RUNTIME_H
#include "buddy4_kernel.h"
#include "robot_shared.h"
#include "robot_state.h"
#ifndef BUDDY4_TASK_PRIORITY
#define BUDDY4_TASK_PRIORITY 8 /* retain existing local priority; measure deadlines */
#endif
uint64_t buddy4_time_us(void);
void buddy4_task(INT stacd, void *exinf);
void buddy4_diagnostics_task(INT stacd, void *exinf);
/* Startup calibration gate only; runtime IMU faults do not command motors. */
bool buddy4_startup_ready(void);
enum
{
    BUDDY4_CAL_IDLE,
    BUDDY4_CAL_QUEUED,
    BUDDY4_CAL_ACQUIRING,
    BUDDY4_CAL_SUCCEEDED,
    BUDDY4_CAL_FAILED,
    BUDDY4_CAL_CANCELED
};
enum
{
    BUDDY4_CAL_REASON_NONE,
    BUDDY4_CAL_REASON_UNSAFE,
    BUDDY4_CAL_REASON_READ,
    BUDDY4_CAL_REASON_POSE,
    BUDDY4_CAL_REASON_SPREAD,
    BUDDY4_CAL_REASON_TIMEOUT,
    BUDDY4_CAL_REASON_NOT_READY,
    BUDDY4_CAL_REASON_BUSY
};
typedef struct
{
    unsigned int status : 3; /* idle/queued/acquiring/succeeded/failed/canceled */
    unsigned int reason : 3;
    unsigned int progress : 8; /* accepted candidate samples, 0..200 */
    unsigned int retained_previous : 1;
    uint16_t sequence;
    signed int bias_x_mg : 9; /* known-level accepted bias, -153..153 mg */
    signed int bias_y_mg : 9;
    signed int bias_z_mg : 9;
} Buddy4CalibrationStatus;
/* Caller owns RobotState mutex. Queues work only; no sensor I/O or sleeping.
 * Active calibration immediately interlocks arming and stopped scans. */
bool buddy4_calibration_request_locked(RobotState *state, uint32_t now_ms);
/* Coherent copy for diagnostics/GUI; biases/results are RAM-only until reboot. */
void buddy4_calibration_read(Buddy4CalibrationStatus *out);
#endif
