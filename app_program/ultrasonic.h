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

typedef enum {
    RANGE_UNAVAILABLE = 0, /* Disabled, canceled, or no completed result */
    RANGE_VALID,           /* Usable distance measurement */
    RANGE_NO_ECHO,         /* No rising edge, or completed sensor no-return pulse */
    RANGE_BAD_ECHO         /* Malformed, incomplete, or out-of-range pulse */
} RangeStatus;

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
bool ultrasonic_poll_result(uint32_t now_us,
                            INT *distance_cm,
                            RangeStatus *status);
/* false = pending; true = complete, distance -1 = invalid/timeout. */
bool ultrasonic_poll(uint32_t now_us, INT *distance_cm);
void ultrasonic_echo_edge(uint32_t now_us, bool high);

#endif /* APP_PROGRAM_ULTRASONIC_H_ */
