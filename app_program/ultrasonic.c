#include "ultrasonic.h"
#include "buddy4_kernel.h"

#define SIO_BASE 0xD0000000
#define SIO_GPIO_IN (*(volatile UW *)(SIO_BASE + 0x04))
#define SIO_GPIO_OUT_SET (*(volatile UW *)(SIO_BASE + 0x14))
#define SIO_GPIO_OUT_CLR (*(volatile UW *)(SIO_BASE + 0x18))
#define SIO_GPIO_OE_SET (*(volatile UW *)(SIO_BASE + 0x24))
#define SIO_GPIO_OE_CLR (*(volatile UW *)(SIO_BASE + 0x28))

#define US_PADS_BANK0_BASE 0x4001C000
#define US_PAD_GPIO(x) (*(volatile UW *)(US_PADS_BANK0_BASE + 0x04 + ((x) * 4)))

#define US_IO_BANK0_BASE 0x40014000
#define US_GPIO_CTRL(x) (*(volatile UW *)(US_IO_BANK0_BASE + 0x04 + ((x) * 8)))

#define RP_TIMER_RAWL 0x40054028

static inline UW get_timer_us(void) { return in_w(RP_TIMER_RAWL); }

void ultrasonic_init(void) {
  /* TRIG: GPIO Mode 5 (SIO), output */
  US_GPIO_CTRL(ULTRASONIC_TRIG_PIN) = 5;
  US_PAD_GPIO(ULTRASONIC_TRIG_PIN) = 0x00;
  SIO_GPIO_OE_SET = (1 << ULTRASONIC_TRIG_PIN);
  SIO_GPIO_OUT_CLR = (1 << ULTRASONIC_TRIG_PIN);

  /* ECHO: GPIO Mode 5 (SIO), input */
  US_GPIO_CTRL(ULTRASONIC_ECHO_PIN) = 5;
  US_PAD_GPIO(ULTRASONIC_ECHO_PIN) = 0x40; /* Input enabled */
  SIO_GPIO_OE_CLR = (1 << ULTRASONIC_ECHO_PIN);
}

INT ultrasonic_read_cm(void) {
  /* 10 µs Trigger Pulse */
  SIO_GPIO_OUT_SET = (1 << ULTRASONIC_TRIG_PIN);
  UW t0 = get_timer_us();
  while ((get_timer_us() - t0) < 12)
    ;
  SIO_GPIO_OUT_CLR = (1 << ULTRASONIC_TRIG_PIN);

  /* Wait for ECHO line to go HIGH (timeout 25 ms) */
  UW t_start = get_timer_us();
  while (!(SIO_GPIO_IN & (1 << ULTRASONIC_ECHO_PIN))) {
    if ((get_timer_us() - t_start) > 25000)
      return -1;
  }

  /* Measure HIGH pulse duration (timeout 30 ms) */
  UW echo_start = get_timer_us();
  while (SIO_GPIO_IN & (1 << ULTRASONIC_ECHO_PIN)) {
    if ((get_timer_us() - echo_start) > 30000)
      return -1;
  }
  UW echo_end = get_timer_us();

  UW pulse_us = echo_end - echo_start;
  INT dist_cm = (INT)(pulse_us / 58);

  return (dist_cm > 400 || dist_cm <= 0) ? -1 : dist_cm;
}
