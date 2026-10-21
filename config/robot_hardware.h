#ifndef ROBOT_HARDWARE_H
#define ROBOT_HARDWARE_H
/* Gavin's right IR sensor remains on GP16.
 * Marcus's original ultrasonic TRIG=16 conflicts with that input.
 * Leave disabled until TRIG is physically rewired to GP18 (ECHO stays GP17),
 * then set ROBOT_ULTRASONIC_ENABLED to 1 and rebuild. */
#ifndef ROBOT_ULTRASONIC_ENABLED
#define ROBOT_ULTRASONIC_ENABLED 0
#endif
#define ROBOT_ULTRASONIC_TRIG_PIN 18
#define ROBOT_ULTRASONIC_ECHO_PIN 17
#endif
