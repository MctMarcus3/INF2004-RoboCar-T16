/* drivers/servo.h */
#ifndef SERVO_H_
#define SERVO_H_
#include <tk/tkernel.h>

void servo_init(void);
void servo_set_angle(INT angle_deg); /* -60 (right) to +60 (left), 0 = center */

#endif
