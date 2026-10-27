#include "barcode.h"
#include "barcode_decode.h"
#include "encoder.h"
#include <stdatomic.h>
/* Single producer GPIO IRQ, one consumer Line/Barcode task. Full-range
 * encoder totals/timestamps retain required hardware widths; level is one bit.
 * Release/acquire indices publish complete records across either SMP core. */
typedef struct
{
    uint32_t timestamp_us, left_count, right_count;
    unsigned char level : 1;
} BarcodeEdge;
#define EDGE_CAPACITY 32U
static BarcodeEdge edges[EDGE_CAPACITY];
static atomic_uchar write_index, read_index;
static atomic_uint dropped;
static BarcodeDecoder decoder;
static BarcodeEdge previous;
static uint32_t previous_dropped;
static struct
{
    unsigned int initialized : 1;
} history;
void barcode_init(void)
{
    atomic_store(&write_index, 0);
    atomic_store(&read_index, 0);
    atomic_store(&dropped, 0);
    barcode_decoder_reset(&decoder);
    history.initialized = 0;
    previous_dropped = 0;
#ifndef BARCODE_HOST_TEST
    out_w(UINT32_C(0x40014000) + 8U * BARCODE_PIN + 4U, 5U);
    out_w(UINT32_C(0x4001c000) + 4U + 4U * BARCODE_PIN, 0x42U);
    out_w(UINT32_C(0xd0000028), 1U << BARCODE_PIN);
#endif
}
void barcode_capture_edge(uint32_t now, bool level, uint32_t left, uint32_t right)
{
    unsigned at = atomic_load_explicit(&write_index, memory_order_relaxed);
    unsigned next = (at + 1U) & (EDGE_CAPACITY - 1U);
    if (next == atomic_load_explicit(&read_index, memory_order_acquire))
    {
        unsigned lost = atomic_load_explicit(&dropped, memory_order_relaxed);
        if (lost != UINT32_MAX)
        {
            atomic_store_explicit(&dropped, lost + 1U, memory_order_relaxed);
        }
        return;
    }
    edges[at].timestamp_us = now;
    edges[at].left_count = left;
    edges[at].right_count = right;
    edges[at].level = (unsigned char)level;
    atomic_store_explicit(&write_index, (unsigned char)next, memory_order_release);
}
uint32_t barcode_dropped_edges(void)
{
    return atomic_load(&dropped);
}
BOOL barcode_poll(char *out)
{
    uint32_t lost = atomic_load(&dropped);
    if (lost != previous_dropped)
    {
        previous_dropped = lost;
        barcode_decoder_reset(&decoder);
        history.initialized = 0;
        atomic_store(&read_index, atomic_load(&write_index));
        return FALSE;
    }
    for (unsigned budget = 0; budget < EDGE_CAPACITY; ++budget)
    {
        unsigned at = atomic_load_explicit(&read_index, memory_order_relaxed);
        if (at == atomic_load_explicit(&write_index, memory_order_acquire))
        {
            break;
        }
        BarcodeEdge edge = edges[at];
        atomic_store_explicit(&read_index, (unsigned char)((at + 1U) & (EDGE_CAPACITY - 1U)),
                              memory_order_release);
        uint32_t elapsed = edge.timestamp_us - previous.timestamp_us;
        if (!history.initialized || elapsed > 250000U)
        {
            barcode_decoder_reset(&decoder);
            history.initialized = 1;
            previous = edge;
            if (edge.level)
            {
                decoder.collecting = 1;
                decoder.index = 0;
            }
            continue;
        }
        uint32_t width = elapsed;
        if (ROBOT_ENCODER_LEFT_COUNTS_PER_METRE && ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE)
        {
            int64_t dl = encoder_count_delta(edge.left_count, previous.left_count);
            int64_t dr = encoder_count_delta(edge.right_count, previous.right_count);
            if (dl < 0 || dr < 0 || dl + dr == 0)
            {
                barcode_decoder_reset(&decoder);
                previous = edge;
                continue;
            }
            int64_t spatial = (dl * 1000000 / ROBOT_ENCODER_LEFT_COUNTS_PER_METRE +
                               dr * 1000000 / ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE) /
                              2;
            if (spatial <= 0 || spatial > 200000)
            {
                barcode_decoder_reset(&decoder);
                previous = edge;
                continue;
            }
            width = (uint32_t)spatial; /* micrometres normalise bar widths at varying speed */
        }
        previous = edge;
        if (elapsed < 100U)
        {
            barcode_decoder_reset(&decoder);
            continue;
        }
        if (barcode_decoder_segment(&decoder, width, edge.level != 0U, out))
        {
            return TRUE;
        }
    }
    return FALSE;
}
