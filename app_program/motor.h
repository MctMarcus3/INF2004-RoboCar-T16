#ifndef MOTOR_H_
#define MOTOR_H_

#include "buddy4_kernel.h"

void motor_init(void);
/* Speed range: -100 (Full Reverse) to +100 (Full Forward). 0 = Active Brake */
void motor_set_speed(INT left_speed, INT right_speed);
void motor_stop(void);

#endif /* MOTOR_H_ */
