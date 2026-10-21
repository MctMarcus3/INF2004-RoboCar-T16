#include "imu.h"
#include "buddy4_runtime.h"
#include "robot_shared.h"
void imu_init(void) { /* Sensor owner is buddy4_task, started by usermain. */ }
BOOL imu_try_read_angles(INT *pitch, INT *roll) {
    buddy4_snapshot_t s;
    uint8_t faults;
    if (!robot_shared_read_imu(buddy4_time_us(), &s, &faults) ||
        !(s.flags & IMU_VALID) || (s.flags & IMU_STALE)) return FALSE;
    if (pitch) *pitch = s.pitch_cd / 100;
    if (roll) *roll = s.roll_cd / 100;
    return TRUE;
}
void imu_read_angles(INT *pitch, INT *roll) {
    /* Legacy signature cannot express validity: use imu_try_read_angles instead. */
    if (pitch) *pitch = 0;
    if (roll) *roll = 0;
    (void)imu_try_read_angles(pitch, roll);
}
