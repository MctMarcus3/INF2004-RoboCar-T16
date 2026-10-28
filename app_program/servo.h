#ifndef APP_PROGRAM_SERVO_H_
#define APP_PROGRAM_SERVO_H_

#include "buddy4_kernel.h"

#define SERVO_PIN                                                              \
  12 /* Servo Port 1 (GP12). Does NOT collide with GP14/15 OLED */

void servo_init(void);
void servo_set_pulse_us(INT pulse_us);
void servo_set_angle(INT angle_deg);
/* 1 OK registers; 2 mux; 3 PWM configuration; 4 compare; 5 output disabled. */
unsigned servo_read_pwm_status(INT commanded_angle, unsigned *pulse_us);

#endif /* APP_PROGRAM_SERVO_H_ */
