#ifndef APP_PROGRAM_ULTRASONIC_H_
#define APP_PROGRAM_ULTRASONIC_H_

#include "buddy4_kernel.h"
#include <stdbool.h>
#include <stdint.h>

#include "robot_hardware.h"
#include "line_sensor.h"
#define ULTRASONIC_TRIG_PIN ROBOT_ULTRASONIC_TRIG_PIN
#define ULTRASONIC_ECHO_PIN ROBOT_ULTRASONIC_ECHO_PIN
#if ROBOT_ULTRASONIC_ENABLED &&                                                                    \
    ((ULTRASONIC_TRIG_PIN == LINE_PIN_LEFT) || (ULTRASONIC_TRIG_PIN == LINE_PIN_RIGHT) ||          \
     (ULTRASONIC_ECHO_PIN == LINE_PIN_LEFT) || (ULTRASONIC_ECHO_PIN == LINE_PIN_RIGHT))
#error "Ultrasonic GPIO conflicts with an IR line sensor"
#endif

void ultrasonic_init(void);
INT ultrasonic_read_cm(void);
/* Task context: startup/session enable via robot_hardware_confirm, under the
 * RobotState mutex. Not a measurement of physical wiring or voltage. */
void ultrasonic_set_enabled(bool enabled);
/* Changes on every enable/disable, including a quick revoke/re-enable. */
uint32_t ultrasonic_authorization_generation(void);
/* Single perception owner; cancel without changing electrical authorization. */
void ultrasonic_cancel(void);
bool ultrasonic_begin(uint32_t now_us);
/* Repeated no-rise timeouts or completed out-of-range pulses are tentative
 * evidence only. A disconnected ECHO can look identical
 * to no rise. Neither establishes navigable free space. */
#define ULTRASONIC_NO_RETURN (-2)
#define ULTRASONIC_ECHO_DEADLINE_US 90000U
enum { ECHO_MEASURED=1, ECHO_NO_RISE, ECHO_OUT_OF_RANGE, ECHO_NO_FALL,
       ECHO_BAD_PULSE, ECHO_CANCELED };
typedef struct {
    uint32_t pulse_us, elapsed_us, timestamp_us;
    unsigned int status : 3;
} UltrasonicObservation;
/* Bounded coherent snapshot for USB diagnosis, never a clearance decision. */
bool ultrasonic_last_observation(UltrasonicObservation *out);
/* false = pending; true = complete: positive cm, -1 fault, -2 no return. */
bool ultrasonic_poll(uint32_t now_us, INT *distance_cm);
void ultrasonic_echo_edge(uint32_t now_us, bool high);

#endif /* APP_PROGRAM_ULTRASONIC_H_ */
