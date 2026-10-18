#include "servo.h"

/* RP2040 RESETS block */
#define RESETS_BASE 0x4000c000
#define RESETS_CLR                                                             \
  (*(volatile UW *)(RESETS_BASE + 0x3000)) /* Atomic bit-clear alias */
#define RESETS_DONE (*(volatile UW *)(RESETS_BASE + 0x0008))
#define RESET_PWM_BIT (1 << 14)

/* PWM Slice 6 Registers */
#define PWM_BASE 0x40050000
#define PWM_CH6_CSR (*(volatile UW *)(PWM_BASE + 0x78))
#define PWM_CH6_DIV (*(volatile UW *)(PWM_BASE + 0x7C))
#define PWM_CH6_CTR (*(volatile UW *)(PWM_BASE + 0x80))
#define PWM_CH6_CC (*(volatile UW *)(PWM_BASE + 0x84))
#define PWM_CH6_TOP (*(volatile UW *)(PWM_BASE + 0x88))

/* GPIO Registers */
#define GPIO_BASE 0x40014000
#define GPIO12_CTRL (*(volatile UW *)(GPIO_BASE + 0x64))

void servo_init(void) {
  /* 1. Take PWM subsystem out of hardware reset */
  RESETS_CLR = RESET_PWM_BIT;
  while (!(RESETS_DONE & RESET_PWM_BIT)) {
    __asm volatile("nop");
  }

  /* 2. Assign GP12 to PWM (Function 4) */
  GPIO12_CTRL = 4;

  /* 3. Configure 50Hz PWM: 125MHz / 125 = 1MHz, period = 20,000us */
  PWM_CH6_DIV = (125 << 4);
  PWM_CH6_TOP = 19999;
  PWM_CH6_CC = 1500; /* 1.5ms Center pulse */
  PWM_CH6_CSR = 1;   /* Enable PWM slice */
}

void servo_set_angle(INT angle_deg) {
  if (angle_deg < -60)
    angle_deg = -60;
  if (angle_deg > 60)
    angle_deg = 60;

  UW pulse_us = 1500 + ((angle_deg * 500) / 60);
  PWM_CH6_CC = pulse_us;
}
