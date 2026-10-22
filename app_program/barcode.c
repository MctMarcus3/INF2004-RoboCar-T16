#include "buddy4_kernel.h"
#include "barcode.h"
#include "robot_values.h"

#define RP_IO_BANK0_GPIO7_CTRL  (0x40014000 + (8 * 7) + 4)
#define RP_PAD_GPIO7            (0x4001C000 + 4 + (4 * 7))
#define RP_SIO_BASE             0xD0000000
#define RP_SIO_GPIO_IN          (RP_SIO_BASE + 0x04)
#define RP_SIO_GPIO_OE_CLR      (RP_SIO_BASE + 0x28)
#define RP_TIMER_RAWL           0x40054028

typedef struct {
    unsigned short symbol : 6;
    unsigned short pattern : 9;
} Code39Entry;

static const Code39Entry c39_table[] = {
    {0, 0x034}, {1, 0x121}, {2, 0x061}, {3, 0x160},
    {4, 0x031}, {5, 0x130}, {6, 0x070}, {7, 0x025},
    {8, 0x124}, {9, 0x064}, {10, 0x109}, {11, 0x049},
    {12, 0x148}, {13, 0x019}, {14, 0x118}, {15, 0x058},
    {16, 0x00D}, {17, 0x10C}, {18, 0x04C}, {19, 0x01C},
    {20, 0x103}, {21, 0x043}, {22, 0x142}, {23, 0x013},
    {24, 0x112}, {25, 0x052}, {26, 0x007}, {27, 0x106},
    {28, 0x046}, {29, 0x016}, {30, 0x181}, {31, 0x0C1},
    {32, 0x1C0}, {33, 0x091}, {34, 0x190}, {35, 0x0D0},
    {36, 0x085}, {37, 0x094}, {38, 0x0C4}
};

/* Nine 18-bit pulse widths = 162 meaningful bits, rounded to 21 bytes. */
static uint8_t pulse_widths[21];
static void pulse_set(unsigned index, uint32_t value) {
    unsigned at=index*18U, byte=at/8U, shift=at%8U;
    uint32_t word=pulse_widths[byte]|((uint32_t)pulse_widths[byte+1U]<<8U)|((uint32_t)pulse_widths[byte+2U]<<16U);
    word=(word&~(UINT32_C(0x3ffff)<<shift))|(value<<shift);
    pulse_widths[byte]=(uint8_t)word; pulse_widths[byte+1U]=(uint8_t)(word>>8U); pulse_widths[byte+2U]=(uint8_t)(word>>16U);
}
static uint32_t pulse_get(unsigned index) {
    unsigned at=index*18U, byte=at/8U, shift=at%8U;
    uint32_t word=pulse_widths[byte]|((uint32_t)pulse_widths[byte+1U]<<8U)|((uint32_t)pulse_widths[byte+2U]<<16U);
    return (word>>shift)&UINT32_C(0x3ffff);
}
static struct { unsigned int index : 4; unsigned int previous : 1; } barcode_state;
#define pulse_idx barcode_state.index
#define prev_state barcode_state.previous
static UW prev_time = 0;
static UW last_decode_time = 0;

void barcode_init(void) {
    out_w(RP_IO_BANK0_GPIO7_CTRL, 5);
    out_w(RP_PAD_GPIO7, (1 << 6) | (1 << 3) | (1 << 1));
    out_w(RP_SIO_GPIO_OE_CLR, (1 << BARCODE_PIN));

    pulse_idx = 0;
    prev_state = (in_w(RP_SIO_GPIO_IN) & (1 << BARCODE_PIN)) ? 1 : 0;
    prev_time = in_w(RP_TIMER_RAWL);
    last_decode_time = 0;
}

BOOL barcode_poll(char *out_char) {
    UW now = in_w(RP_TIMER_RAWL);

    if ((now - last_decode_time) < 1500000) {
        return FALSE;
    }

    UB cur_state = (in_w(RP_SIO_GPIO_IN) & (1 << BARCODE_PIN)) ? 1 : 0;
    if (cur_state != prev_state) {
        UW width = now - prev_time;
        prev_time = now;
        prev_state = cur_state;

        if (width > 500 && width < 200000) {
            pulse_set(pulse_idx++,width);

            if (pulse_idx >= 9) {
                pulse_idx = 0;

                UW sum = 0;
                for (int i = 0; i < 9; i++) sum += pulse_get((unsigned)i);
                UW threshold = sum / 9;

                UW pattern = 0;
                INT wide_count = 0;
                for (int i = 0; i < 9; i++) {
                    if (pulse_get((unsigned)i) > threshold) {
                        pattern |= (1 << (8 - i));
                        wide_count++;
                    }
                }

                if (wide_count == 3) {
                    for (unsigned i = 0; i < sizeof(c39_table)/sizeof(c39_table[0]); i++) {
                        if (c39_table[i].pattern == pattern) {
                            *out_char = robot_barcode_char(c39_table[i].symbol);
                            last_decode_time = now;
                            return TRUE;
                        }
                    }
                }
            }
        } else if (width >= 200000) {
            pulse_idx = 0;
        }
    }
    return FALSE;
}
