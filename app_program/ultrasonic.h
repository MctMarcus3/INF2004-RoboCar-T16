#ifndef APP_PROGRAM_ULTRASONIC_H_
#define APP_PROGRAM_ULTRASONIC_H_

#include "buddy4_kernel.h"

#include "robot_hardware.h"
#include "line_sensor.h"
#define ULTRASONIC_TRIG_PIN ROBOT_ULTRASONIC_TRIG_PIN
#define ULTRASONIC_ECHO_PIN ROBOT_ULTRASONIC_ECHO_PIN
#if ROBOT_ULTRASONIC_ENABLED && \
    ((ULTRASONIC_TRIG_PIN == LINE_PIN_LEFT) || \
     (ULTRASONIC_TRIG_PIN == LINE_PIN_RIGHT) || \
     (ULTRASONIC_ECHO_PIN == LINE_PIN_LEFT) || \
     (ULTRASONIC_ECHO_PIN == LINE_PIN_RIGHT))
#error "Ultrasonic GPIO conflicts with an IR line sensor"
#endif

void ultrasonic_init(void);
INT ultrasonic_read_cm(void);

#endif /* APP_PROGRAM_ULTRASONIC_H_ */
