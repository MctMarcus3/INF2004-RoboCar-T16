#include "buddy4_kernel.h"
#include "line_sensor.h"

#define RP_IO_BANK0_BASE    0x40014000
#define RP_GPIO2_CTRL       (RP_IO_BANK0_BASE + (8 * 2) + 4)
#define RP_GPIO16_CTRL      (RP_IO_BANK0_BASE + (8 * 16) + 4)

#define RP_PADS_BANK0_BASE  0x4001C000
#define RP_PAD_GPIO2        (RP_PADS_BANK0_BASE + 4 + (4 * 2))
#define RP_PAD_GPIO16       (RP_PADS_BANK0_BASE + 4 + (4 * 16))

#define RP_SIO_BASE         0xD0000000
#define RP_SIO_GPIO_IN      (RP_SIO_BASE + 0x04)
#define RP_SIO_GPIO_OE_CLR  (RP_SIO_BASE + 0x28)

void line_sensor_init(void) {
    /* Function 5 (SIO input) */
    out_w(RP_GPIO2_CTRL, 5);
    out_w(RP_GPIO16_CTRL, 5);

    /* Input enable + Schmitt trigger */
    out_w(RP_PAD_GPIO2, (1 << 6) | (1 << 1));
    out_w(RP_PAD_GPIO16, (1 << 6) | (1 << 1));

    /* Set as inputs */
    out_w(RP_SIO_GPIO_OE_CLR, (1 << LINE_PIN_LEFT) | (1 << LINE_PIN_RIGHT));
}

void line_sensor_read(UB *left_black, UB *right_black) {
    UW val = in_w(RP_SIO_GPIO_IN);

    /* Most digital IR sensors output LOW (0) over reflective white surfaces, HIGH (1) over black line */
    *left_black  = (val & (1 << LINE_PIN_LEFT)) ? 1 : 0;
    *right_black = (val & (1 << LINE_PIN_RIGHT)) ? 1 : 0;
}
