#include "barcode_decode.h"
#include "robot_values.h"
#include <string.h>
static const uint16_t team_patterns[39] = {
    0x034, 0x121, 0x061, 0x160, 0x031, 0x130, 0x070, 0x025, 0x124, 0x064, 0x109, 0x049, 0x148,
    0x019, 0x118, 0x058, 0x00d, 0x10c, 0x04c, 0x01c, 0x103, 0x043, 0x142, 0x013, 0x112, 0x052,
    0x007, 0x106, 0x046, 0x016, 0x181, 0x0c1, 0x1c0, 0x091, 0x190, 0x0d0, 0x085, 0x094, 0x0c4};
void barcode_decoder_reset(BarcodeDecoder *d)
{
    memset(d, 0, sizeof(*d));
}
static uint32_t width_get(const uint8_t *p, unsigned index)
{
    uint32_t value = 0;
    for (unsigned bit = 0; bit < 18U; ++bit)
    {
        unsigned at = index * 18U + bit;
        if (p[at / 8U] & (1U << (at % 8U)))
        {
            value |= 1U << bit;
        }
    }
    return value;
}
static void width_set(uint8_t *p, unsigned index, uint32_t value)
{
    for (unsigned bit = 0; bit < 18U; ++bit)
    {
        unsigned at = index * 18U + bit;
        uint8_t mask = (uint8_t)(1U << (at % 8U));
        p[at / 8U] = (uint8_t)((p[at / 8U] & ~mask) | ((value & (1U << bit)) ? mask : 0));
    }
}
static int symbol(const uint8_t *w)
{
    uint32_t minimum = width_get(w, 0), maximum = minimum;
    for (unsigned i = 1; i < 9; ++i)
    {
        uint32_t value = width_get(w, i);
        if (value < minimum)
        {
            minimum = value;
        }
        if (value > maximum)
        {
            maximum = value;
        }
    }
    if (!minimum || (uint64_t)maximum * 2U < (uint64_t)minimum * 3U ||
        maximum > (uint64_t)minimum * 5U)
    {
        return -1;
    }
    uint32_t threshold = minimum + (maximum - minimum) / 2U;
    unsigned pattern = 0, wide = 0;
    for (unsigned i = 0; i < 9; ++i)
    {
        if (width_get(w, i) > threshold)
        {
            pattern |= 1U << (8U - i);
            ++wide;
        }
    }
    if (wide != 3)
    {
        return -1;
    }
    for (unsigned i = 0; i < 39; ++i)
    {
        if (team_patterns[i] == pattern)
        {
            return (int)i;
        }
    }
    return -1;
}
bool barcode_decoder_segment(BarcodeDecoder *d, uint32_t width, bool black_after, char *out)
{
    if (!d || !out)
    {
        return false;
    }
    if (!d->collecting)
    {
        if (black_after)
        {
            d->collecting = 1;
            d->index = 0;
        }
        return false;
    }
    if (!width || width > 200000U)
    {
        barcode_decoder_reset(d);
        return false;
    }
    width_set(d->widths, d->index++, width);
    if (d->index < 9)
    {
        return false;
    }
    d->collecting = 0;
    d->index = 0;
    int code = symbol(d->widths);
    if (code < 0)
    {
        d->framed = 0;
        d->has_data = 0;
        return false;
    }
    if (code == 37)
    {
        if (d->framed && d->has_data)
        {
            *out = robot_barcode_char((uint8_t)d->data);
            d->framed = 0;
            d->has_data = 0;
            return true;
        }
        d->framed = 1;
        d->has_data = 0;
    }
    else if (d->framed && !d->has_data)
    {
        d->data = (unsigned)code;
        d->has_data = 1;
    }
    else
    {
        d->framed = 0;
        d->has_data = 0;
    }
    return false;
}
