#ifndef MOTOR_H
#define MOTOR_H

void motor_init(void);

void motor_set_left(float command);
void motor_set_right(float command);

void motor_stop(void);

#endif