#include "buddy4_kernel.h"
#include "barcode.h"

#define RP_IO_BANK0_GPIO7_CTRL  (0x40014000 + (8 * 7) + 4)
#define RP_PAD_GPIO7            (0x4001C000 + 4 + (4 * 7))
#define RP_SIO_BASE             0xD0000000
#define RP_SIO_GPIO_IN          (RP_SIO_BASE + 0x04)
#define RP_SIO_GPIO_OE_CLR      (RP_SIO_BASE + 0x28)
#define RP_TIMER_RAWL           0x40054028

typedef struct {
    char ch;
    UW pattern;
} Code39Entry;

static const Code39Entry c39_table[] = {
    {'0', 0x034}, {'1', 0x121}, {'2', 0x061}, {'3', 0x160},
    {'4', 0x031}, {'5', 0x130}, {'6', 0x070}, {'7', 0x025},
    {'8', 0x124}, {'9', 0x064}, {'A', 0x109}, {'B', 0x049},
    {'C', 0x148}, {'D', 0x019}, {'E', 0x118}, {'F', 0x058},
    {'G', 0x00D}, {'H', 0x10C}, {'I', 0x04C}, {'J', 0x01C},
    {'K', 0x103}, {'L', 0x043}, {'M', 0x142}, {'N', 0x013},
    {'O', 0x112}, {'P', 0x052}, {'Q', 0x007}, {'R', 0x106},
    {'S', 0x046}, {'T', 0x016}, {'U', 0x181}, {'V', 0x0C1},
    {'W', 0x1C0}, {'X', 0x091}, {'Y', 0x190}, {'Z', 0x0D0},
    {'-', 0x085}, {'*', 0x094}, {' ', 0x0C4}
};

static UW pulse_widths[9];
static INT pulse_idx = 0;
static UB prev_state = 0;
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
            pulse_widths[pulse_idx++] = width;

            if (pulse_idx >= 9) {
                pulse_idx = 0;

                UW sum = 0;
                for (int i = 0; i < 9; i++) sum += pulse_widths[i];
                UW threshold = sum / 9;

                UW pattern = 0;
                INT wide_count = 0;
                for (int i = 0; i < 9; i++) {
                    if (pulse_widths[i] > threshold) {
                        pattern |= (1 << (8 - i));
                        wide_count++;
                    }
                }

                if (wide_count == 3) {
                    for (int i = 0; i < sizeof(c39_table)/sizeof(c39_table[0]); i++) {
                        if (c39_table[i].pattern == pattern) {
                            *out_char = c39_table[i].ch;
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
