#ifndef APP_PROGRAM_IMU_H_
#define APP_PROGRAM_IMU_H_

#include <tk/tkernel.h>

void imu_init(void);
void imu_read_angles(INT *pitch, INT *roll);

#endif /* APP_PROGRAM_IMU_H_ */
