/* drivers/ultrasonic.c */
#include "ultrasonic.h"

#define SIO_BASE 0xd0000000
#define GPIO_IN (*(volatile UW *)(SIO_BASE + 0x004))
#define GPIO_OUT_SET (*(volatile UW *)(SIO_BASE + 0x014))
#define GPIO_OUT_CLR (*(volatile UW *)(SIO_BASE + 0x018))
#define GPIO_OE_SET (*(volatile UW *)(SIO_BASE + 0x024))
#define GPIO_BASE 0x40014000
#define GPIO6_CTRL (*(volatile UW *)(GPIO_BASE + 0x34))
#define GPIO13_CTRL (*(volatile UW *)(GPIO_BASE + 0x6C))
#define TIMER_RAWL (*(volatile UW *)0x40054028)

#define TRIG_PIN 13
#define ECHO_PIN 6

void ultrasonic_init(void) {
  GPIO13_CTRL = 5; /* SIO */
  GPIO6_CTRL = 5;  /* SIO */
  GPIO_OE_SET = (1 << TRIG_PIN);
  GPIO_OUT_CLR = (1 << TRIG_PIN);
}

static inline void delay_us(UW us) {
  UW start = TIMER_RAWL;
  while ((TIMER_RAWL - start) < us)
    ;
}

INT ultrasonic_ping_cm(void) {
  /* Send 10 µs trigger pulse */
  GPIO_OUT_SET = (1 << TRIG_PIN);
  delay_us(10);
  GPIO_OUT_CLR = (1 << TRIG_PIN);

  /* Wait for Echo to go HIGH (max 10 ms timeout) */
  UW start_wait = TIMER_RAWL;
  while (!(GPIO_IN & (1 << ECHO_PIN))) {
    if ((TIMER_RAWL - start_wait) > 10000)
      return -1; /* Disconnected */
  }

  /* Measure HIGH duration */
  UW echo_start = TIMER_RAWL;
  while (GPIO_IN & (1 << ECHO_PIN)) {
    if ((TIMER_RAWL - echo_start) > 25000)
      return -1; /* Out of range */
  }
  UW duration = TIMER_RAWL - echo_start;

  /* Speed of sound calculation (duration_us / 58 = cm) */
  INT cm = (INT)(duration / 58);
  return (cm > 0 && cm < 400) ? cm : -1;
}
