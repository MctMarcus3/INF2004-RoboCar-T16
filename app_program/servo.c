#include "servo.h"
#include "buddy4_kernel.h"
#include "robot_hardware.h"

/* Also referenced by the USB report so the descriptor survives link-time
 * garbage collection and can be verified from the actual ELF/UF2. */
#if ROBOT_SERVO_RESTRICTED_TRIAL
const ServoPulseProfile servo_pulse_profile = {
  2, 0, 1000, 1000, 180, 1111, 1777
};
#elif ROBOT_SERVO_WIDE_TRIAL
const ServoPulseProfile servo_pulse_profile = {
  1, 90 + ROBOT_SERVO_OFFSET_DEG, 1444, 1000, 90, 750, 2150
};
#else
const ServoPulseProfile servo_pulse_profile = {0, 0, 1000, 1000, 180, 500, 2500};
#endif
const uint16_t servo_stopped_settle_ms =
  (ROBOT_SERVO_WIDE_TRIAL || ROBOT_SERVO_RESTRICTED_TRIAL) ? 1000U : 0U;

static unsigned bounded_pulse(INT pulse) {
  if (pulse < (INT)servo_pulse_profile.minimum_us) pulse = servo_pulse_profile.minimum_us;
  if (pulse > (INT)servo_pulse_profile.maximum_us) pulse = servo_pulse_profile.maximum_us;
  return (unsigned)pulse;
}

#define RESETS_BASE 0x4000C000
#define PWM_BASE 0x40050000
#define PWM_CH_CSR(ch) (PWM_BASE + ((ch) * 0x14) + 0x00)
#define PWM_CH_DIV(ch) (PWM_BASE + ((ch) * 0x14) + 0x04)
#define PWM_CH_CTR(ch) (PWM_BASE + ((ch) * 0x14) + 0x08)
#define PWM_CH_CC(ch) (PWM_BASE + ((ch) * 0x14) + 0x0C)
#define PWM_CH_TOP(ch) (PWM_BASE + ((ch) * 0x14) + 0x10)

#define IO_BANK0_BASE 0x40014000
#define SERVO_GPIO_CTRL(x) (IO_BANK0_BASE + 0x04 + ((x) * 8))
static unsigned pulse_for_angle(INT angle) {
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  return bounded_pulse((INT)servo_pulse_profile.origin_pulse_us +
    (angle - (INT)servo_pulse_profile.origin_angle_deg) * (INT)servo_pulse_profile.span_us /
    (INT)servo_pulse_profile.span_deg);
}

void servo_init(void) {
  /* Release PWM block from RP2040 reset */
  out_w(RESETS_BASE, in_w(RESETS_BASE) & ~(1U << 14));
  while ((in_w(RESETS_BASE + 0x8) & (1U << 14)) == 0)
    ;

  /* Map GP12 to PWM Slice 6, Channel A */
  out_w(SERVO_GPIO_CTRL(SERVO_PIN), 4); /* Function 4 = PWM */

  /* Clock = 125 MHz. 125 MHz / 125 = 1 MHz (1 tick = 1 µs) */
  out_w(PWM_CH_CSR(6), 0);
  out_w(PWM_CH_DIV(6), 125U << 4);
  out_w(PWM_CH_TOP(6), 20000U - 1U); /* 20 ms period (50 Hz) */
  out_w(PWM_CH_CTR(6), 0);
  out_w(PWM_CH_CC(6),
    (ROBOT_SERVO_WIDE_TRIAL || ROBOT_SERVO_RESTRICTED_TRIAL) ? 1444U : 1500U);
  out_w(PWM_CH_CSR(6), 1);
}

void servo_set_pulse_us(INT pulse_us) {
  out_w(PWM_CH_CC(6), bounded_pulse(pulse_us) & 0xFFFFU);
}

void servo_set_angle(INT angle_deg) {
  servo_set_pulse_us((INT)pulse_for_angle(angle_deg));
}

unsigned servo_read_pwm_status(INT commanded_angle, unsigned *pulse_us) {
  unsigned pulse = in_w(PWM_CH_CC(6)) & 0xffffU;
  if (pulse_us) *pulse_us = pulse <= 2500U ? pulse : 0U;
  if ((in_w(SERVO_GPIO_CTRL(SERVO_PIN)) & 31U) != 4U) return 2;
  if ((in_w(PWM_CH_CSR(6)) & 0x3fU) != 1U ||
      in_w(PWM_CH_DIV(6)) != (125U << 4) || in_w(PWM_CH_TOP(6)) != 19999U) return 3;
  if (pulse != pulse_for_angle(commanded_angle)) return 4;
  if (in_w(0x4001c004U + 4U * SERVO_PIN) & (1U << 7)) return 5;
  return 1; /* Correct register image only: not voltage/pulse/shaft feedback. */
}
