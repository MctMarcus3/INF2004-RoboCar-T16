#ifndef APP_PROGRAM_IMU_H_
#define APP_PROGRAM_IMU_H_

#include "buddy4_kernel.h"

void imu_init(void);
BOOL imu_try_read_angles(INT *pitch, INT *roll);
void imu_read_angles(INT *pitch, INT *roll);

#endif /* APP_PROGRAM_IMU_H_ */
