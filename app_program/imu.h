/* drivers/imu.h */
#ifndef IMU_H_
#define IMU_H_
#include <tk/tkernel.h>

void imu_init(void);
void imu_read_profile(INT *out_height_mm, INT *out_pitch_deg);

#endif
