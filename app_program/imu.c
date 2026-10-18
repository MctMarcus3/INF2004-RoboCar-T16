#include "imu.h"

void imu_init(void) { /* Initialized in hardware setup if installed */ }

void imu_read_angles(INT *pitch, INT *roll) {
  if (pitch)
    *pitch = 0;
  if (roll)
    *roll = 0;
}
