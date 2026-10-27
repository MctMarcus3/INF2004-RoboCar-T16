#ifndef ROBOT_SHARED_H
#define ROBOT_SHARED_H
#include "buddy4_data.h"
#include "imu_odometry.h"
bool robot_shared_publish_odometry(const imu_odometry_t *sample);
bool robot_shared_read_odometry(imu_odometry_t *sample);
/* Call init once from usermain before starting any application tasks.
 * TASK CONTEXT ONLY: never call from ISR or network callback context.
 * The kernel priority-inheritance mutex protects tasks on both SMP cores.
 * No sensor I/O, network, delay or logging is performed while it is held. */
bool robot_shared_init(void);
bool robot_shared_publish_imu(const buddy4_snapshot_t *snapshot);
bool robot_shared_read_imu(uint64_t now_us, buddy4_snapshot_t *out,
                           uint8_t *system_faults);
/* Other owners may update only their assigned bits; IMU bit 2 is reserved.
 * ISR producers must defer to a task. Never access private storage directly. */
bool robot_shared_update_fault(uint8_t owned_bits, bool active);
#endif
