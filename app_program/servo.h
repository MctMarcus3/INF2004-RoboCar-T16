#ifndef APP_PROGRAM_SERVO_H_
#define APP_PROGRAM_SERVO_H_

#include "buddy4_kernel.h"
#include <stdint.h>

typedef struct
{
  uint16_t profile_id; /* 0 legacy; 1 wide trial; 2 restricted legacy-span rollback */
  uint16_t origin_angle_deg, origin_pulse_us;
  uint16_t span_us, span_deg;
  uint16_t minimum_us, maximum_us;
} ServoPulseProfile;
_Static_assert(sizeof(ServoPulseProfile) == 14U, "Stable linked servo profile descriptor");
extern const ServoPulseProfile servo_pulse_profile;
/* 0 retains legacy movement-dependent waits; diagnostic profiles use 1 s.
 * This only lengthens stopped diagnostics, never mission acquisition. */
extern const uint16_t servo_stopped_settle_ms;

#define SERVO_PIN                                                              \
  12 /* Servo Port 1 (GP12). Does NOT collide with GP14/15 OLED */

void servo_init(void);
void servo_set_pulse_us(INT pulse_us);
void servo_set_angle(INT angle_deg);
/* 1 OK registers; 2 mux; 3 PWM configuration; 4 compare; 5 output disabled. */
unsigned servo_read_pwm_status(INT commanded_angle, unsigned *pulse_us);

#endif /* APP_PROGRAM_SERVO_H_ */
