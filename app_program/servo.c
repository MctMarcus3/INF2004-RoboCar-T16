#include "servo.h"
#include "buddy4_kernel.h"

#define RESETS_BASE 0x4000C000
#define PWM_BASE 0x40050000
#define PWM_CH_CSR(ch) (*(volatile UW *)(PWM_BASE + ((ch) * 0x14) + 0x00))
#define PWM_CH_DIV(ch) (*(volatile UW *)(PWM_BASE + ((ch) * 0x14) + 0x04))
#define PWM_CH_CTR(ch) (*(volatile UW *)(PWM_BASE + ((ch) * 0x14) + 0x08))
#define PWM_CH_CC(ch) (*(volatile UW *)(PWM_BASE + ((ch) * 0x14) + 0x0C))
#define PWM_CH_TOP(ch) (*(volatile UW *)(PWM_BASE + ((ch) * 0x14) + 0x10))

#define IO_BANK0_BASE 0x40014000
#define SERVO_GPIO_CTRL(x) (*(volatile UW *)(IO_BANK0_BASE + 0x04 + ((x) * 8)))

void servo_init(void) {
  /* Release PWM block from RP2040 reset */
  *(volatile UW *)(RESETS_BASE + 0x0) &= ~(1 << 14);
  while ((*(volatile UW *)(RESETS_BASE + 0x8) & (1 << 14)) == 0)
    ;

  /* Map GP12 to PWM Slice 6, Channel A */
  SERVO_GPIO_CTRL(SERVO_PIN) = 4; /* Function 4 = PWM */

  /* Clock = 125 MHz. 125 MHz / 125 = 1 MHz (1 tick = 1 µs) */
  PWM_CH_DIV(6) = (125 << 4);
  PWM_CH_TOP(6) = 20000 - 1;      /* 20 ms period (50 Hz) */
  PWM_CH_CC(6) = (1500 & 0xFFFF); /* Center position: 1.5 ms */
  PWM_CH_CSR(6) = 1;              /* Enable PWM Slice 6 */
}

void servo_set_pulse_us(INT pulse_us) {
  if (pulse_us < 500)
    pulse_us = 500;
  if (pulse_us > 2500)
    pulse_us = 2500;
  PWM_CH_CC(6) = (pulse_us & 0xFFFF);
}

void servo_set_angle(INT angle_deg) {
  if (angle_deg < 0)
    angle_deg = 0;
  if (angle_deg > 180)
    angle_deg = 180;
  INT pulse = 1000 + (angle_deg * 1000 / 180);
  servo_set_pulse_us(pulse);
}
