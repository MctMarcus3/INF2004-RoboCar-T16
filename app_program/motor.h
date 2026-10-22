#ifndef MOTOR_H_
#define MOTOR_H_

#include "buddy4_kernel.h"
#include <stdint.h>

void motor_init(void);
/* Speed range: -100 (Full Reverse) to +100 (Full Forward). 0 = Active Brake */
void motor_set_speed(INT left_speed, INT right_speed);
void motor_stop(void);
/* Signed duty-percent commands, not encoder measurements. */
void motor_get_command(int8_t *left, int8_t *right);

#endif /* MOTOR_H_ */
