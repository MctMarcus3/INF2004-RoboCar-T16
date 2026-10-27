#include "buddy4_kernel.h"
#include "line_sensor.h"
#include <stdint.h>
#define IO_BASE UINT32_C(0x40014000)
#define PADS_BASE UINT32_C(0x4001c000)
void line_sensor_init(void)
{
    const unsigned pins[2] = {LINE_PIN_LEFT, LINE_PIN_RIGHT};
    for (unsigned i = 0; i < 2; ++i)
    {
        out_w(IO_BASE + 8U * pins[i] + 4U, 5U);
        out_w(PADS_BASE + 4U + 4U * pins[i], 0x42U);
        out_w(UINT32_C(0xd0000028), UINT32_C(1) << pins[i]);
    }
}
void line_sensor_read(UB *left, UB *right)
{
    uint32_t pins = in_w(UINT32_C(0xd0000004));
    *left = (UB)((((pins >> LINE_PIN_LEFT) & 1U) != 0U) == (ROBOT_LINE_BLACK_HIGH != 0));
    *right = (UB)((((pins >> LINE_PIN_RIGHT) & 1U) != 0U) == (ROBOT_LINE_BLACK_HIGH != 0));
}
