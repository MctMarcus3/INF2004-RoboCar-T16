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

static int symbol(const uint8_t *w, uint32_t *narrow_out, uint32_t *total_out)
{
    uint32_t norm[9];
    uint32_t sorted[9];
    uint32_t total = 0;

    /* Boost white spaces (odd indices) by 1.25x to offset IR black-bar hysteresis */
    for (unsigned i = 0; i < 9U; ++i)
    {
        uint32_t raw = width_get(w, i);
        total += raw;
        norm[i] = (i & 1U) ? (raw + (raw >> 2U)) : raw;
        sorted[i] = norm[i];
    }

    /* Sort ascending so sorted[0..5] are the 6 narrow and sorted[6..8] are the 3 wide */
    for (unsigned i = 1U; i < 9U; ++i)
    {
        uint32_t key = sorted[i];
        unsigned j = i;
        while (j > 0U && sorted[j - 1U] > key)
        {
            sorted[j] = sorted[j - 1U];
            --j;
        }
        sorted[j] = key;
    }

    /* Require >= 1.25x separation between narrow/wide and <= 9x ratio for thick barcodes */
    if (sorted[0] == 0U || (uint64_t)sorted[6] * 4U < (uint64_t)sorted[5] * 5U ||
        sorted[8] > (uint64_t)sorted[0] * 9U)
    {
        return -1;
    }

    uint32_t threshold = sorted[5] + (sorted[6] - sorted[5]) / 2U;
    unsigned pattern = 0, wide = 0;
    for (unsigned i = 0; i < 9U; ++i)
    {
        if (norm[i] > threshold)
        {
            pattern |= 1U << (8U - i);
            ++wide;
        }
    }
    if (wide != 3U)
    {
        return -1;
    }
    for (unsigned i = 0; i < 39U; ++i)
    {
        if (team_patterns[i] == pattern)
        {
            *narrow_out = sorted[2]; /* Median narrow element width */
            *total_out = total;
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
            /* 'width' is the inter-character white gap that just ended.
             * Reject if the gap is wider than 3.5x a narrow bar (separate floor lines). */
            if (d->framed && d->ref_narrow > 0U &&
                (width == 0U || width > d->ref_narrow * 3U + (d->ref_narrow >> 1U)))
            {
                d->framed = 0;
                d->has_data = 0;
                d->ref_narrow = 0;
                d->ref_total = 0;
            }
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
    uint32_t char_narrow = 0, char_total = 0;
    int code = symbol(d->widths, &char_narrow, &char_total);
    if (code < 0)
    {
        d->framed = 0;
        d->has_data = 0;
        d->ref_narrow = 0;
        d->ref_total = 0;
        return false;
    }
    if (code == 37)
    {
        if (d->framed && d->has_data)
        {
            /* Verify trailing '*' matches the scale of the leading '*' */
            if (char_total * 2U >= d->ref_total && char_total <= d->ref_total * 2U)
            {
                *out = robot_barcode_char((uint8_t)d->data);
                barcode_decoder_reset(d);
                return true;
            }
        }
        d->framed = 1;
        d->has_data = 0;
        d->ref_narrow = char_narrow;
        d->ref_total = char_total;
    }
    else if (d->framed && !d->has_data)
    {
        /* Verify data character matches the scale of the leading '*' */
        if (char_total * 2U >= d->ref_total && char_total <= d->ref_total * 2U)
        {
            d->data = (unsigned)code;
            d->has_data = 1;
        }
        else
        {
            d->framed = 0;
            d->has_data = 0;
            d->ref_narrow = 0;
            d->ref_total = 0;
        }
    }
    else
    {
        d->framed = 0;
        d->has_data = 0;
        d->ref_narrow = 0;
        d->ref_total = 0;
    }
    return false;
}