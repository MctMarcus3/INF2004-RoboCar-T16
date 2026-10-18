#ifndef APP_PROGRAM_ULTRASONIC_H_
#define APP_PROGRAM_ULTRASONIC_H_

#include <tk/tkernel.h>

/* Default Robo Pico ultrasonic header pins */
#define ULTRASONIC_TRIG_PIN 16
#define ULTRASONIC_ECHO_PIN 17

void ultrasonic_init(void);
INT ultrasonic_read_cm(void);

#endif /* APP_PROGRAM_ULTRASONIC_H_ */
