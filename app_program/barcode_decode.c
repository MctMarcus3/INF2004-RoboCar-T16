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

/* Shift the 9-element window left by 2 elements (1 black bar + 1 white space)
 * so unframed scanning slides across stray line marks onto the leading '*' */
static void shift_window_by_two(uint8_t *w)
{
    for (unsigned i = 0; i < 7U; ++i)
    {
        width_set(w, i, width_get(w, i + 2U));
    }
}

static int symbol(const uint8_t *w, uint32_t *narrow_out, uint32_t *total_out)
{
    uint32_t norm[9];
    uint32_t sorted[9];
    uint32_t total = 0;

    /* Slight boost to white spaces (odd indices) to compensate for IR sensor hysteresis */
    for (unsigned i = 0; i < 9U; ++i)
    {
        uint32_t raw = width_get(w, i);
        total += raw;
        norm[i] = (i & 1U) ? (raw + (raw >> 3U)) : raw;
        sorted[i] = norm[i];
    }

    /* Sort ascending: sorted[0..5] = 6 narrow elements, sorted[6..8] = 3 wide elements */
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

    /* Self-calibrating scale check: works for any barcode size as long as
     * wide elements are >= 1.3x narrow elements and max/min ratio <= 9x */
    if (sorted[0] == 0U || (uint64_t)sorted[6] * 10U < (uint64_t)sorted[5] * 13U ||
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
            *narrow_out = sorted[2]; /* Median narrow width for inter-char gap bounds */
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
            /* 'width' is the inter-character white space that just ended.
             * Reject if gap > 4.5x the leading '*' narrow bar (separate floor lines). */
            if (d->framed && d->ref_narrow > 0U &&
                (width == 0U || width > d->ref_narrow * 4U + (d->ref_narrow >> 1U)))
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

    uint32_t char_narrow = 0, char_total = 0;
    int code = symbol(d->widths, &char_narrow, &char_total);
    if (code < 0)
    {
        if (!d->framed)
        {
            /* Slide by 1 bar + 1 space so a stray black line edge before '*'
             * does not discard the first 7 elements of the start delimiter. */
            shift_window_by_two(d->widths);
            d->collecting = 1;
            d->index = 7;
        }
        else
        {
            d->collecting = 0;
            d->index = 0;
            d->framed = 0;
            d->has_data = 0;
            d->ref_narrow = 0;
            d->ref_total = 0;
        }
        return false;
    }

    d->collecting = 0;
    d->index = 0;

    if (code == 37) /* '*' start/stop delimiter */
    {
        if (d->framed && d->has_data)
        {
            /* Confirm trailing '*' matches the unknown barcode's leading '*' scale */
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
        /* Confirm data symbol matches the unknown barcode's leading '*' scale */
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
