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
#define BARCODE_GLITCH_US 1500U
#define BARCODE_TIMEOUT_US 1500000U

static BarcodeEdge edges[EDGE_CAPACITY];
static atomic_uchar write_index, read_index;
static atomic_uint dropped;
static BarcodeDecoder decoder;
static BarcodeEdge confirmed_edge;
static BarcodeEdge pending_edge;
static uint32_t previous_dropped;
static atomic_bool barcode_active;
static atomic_bool barcode_confident;

static struct
{
    unsigned int initialized : 1;
    unsigned int has_pending : 1;
    unsigned int confirmed_black : 1;
    unsigned int pending_black : 1;
} history;

void barcode_init(void)
{
    atomic_store(&write_index, 0);
    atomic_store(&read_index, 0);
    atomic_store(&dropped, 0);
    atomic_store(&barcode_active, false);
    atomic_store(&barcode_confident, false);
    barcode_decoder_reset(&decoder);
    history.initialized = 0;
    history.has_pending = 0;
    previous_dropped = 0;
#ifndef BARCODE_HOST_TEST
    out_w(UINT32_C(0x40014000) + 8U * BARCODE_PIN + 4U, 5U);
    out_w(UINT32_C(0x4001c000) + 4U + 4U * BARCODE_PIN, 0x42U);
    out_w(UINT32_C(0xd0000028), 1U << BARCODE_PIN);
#endif
}

bool barcode_is_active(void)
{
    return atomic_load_explicit(&barcode_active, memory_order_relaxed);
}

void barcode_reset(void)
{
    barcode_decoder_reset(&decoder);
    history.initialized = 0;
    history.has_pending = 0;
    atomic_store_explicit(&barcode_active, false, memory_order_relaxed);
    atomic_store(&read_index, atomic_load(&write_index));
}

void barcode_set_confident(bool confident)
{
    bool prev = atomic_load_explicit(&barcode_confident, memory_order_relaxed);
    atomic_store_explicit(&barcode_confident, confident, memory_order_relaxed);
    if (!confident && prev)
    {
        barcode_reset();
    }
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
    if (!atomic_load_explicit(&barcode_confident, memory_order_relaxed))
    {
        barcode_decoder_reset(&decoder);
        history.initialized = 0;
        history.has_pending = 0;
        atomic_store_explicit(&barcode_active, false, memory_order_relaxed);
        atomic_store(&read_index, atomic_load(&write_index));
        return FALSE;
    }
    uint32_t lost = atomic_load(&dropped);
    if (lost != previous_dropped)
    {
        previous_dropped = lost;
        barcode_decoder_reset(&decoder);
        history.initialized = 0;
        history.has_pending = 0;
        atomic_store_explicit(&barcode_active, false, memory_order_relaxed);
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
        bool black_after = (edge.level != 0U) == (ROBOT_LINE_BLACK_HIGH != 0);

        if (!history.initialized)
        {
            barcode_decoder_reset(&decoder);
            history.initialized = 1;
            history.has_pending = 0;
            confirmed_edge = edge;
            history.confirmed_black = black_after ? 1U : 0U;
            if (black_after)
            {
                decoder.collecting = 1;
                decoder.index = 0;
            }
            continue;
        }

        if (!history.has_pending)
        {
            if ((black_after ? 1U : 0U) == history.confirmed_black)
            {
                continue;
            }
            pending_edge = edge;
            history.pending_black = black_after ? 1U : 0U;
            history.has_pending = 1;
            continue;
        }

        /* Check whether the pending transition held for at least BARCODE_GLITCH_US */
        uint32_t pending_hold = edge.timestamp_us - pending_edge.timestamp_us;
        if (pending_hold < BARCODE_GLITCH_US)
        {
            /* Comparator bounce: absorb glitch and remain in confirmed state */
            history.has_pending = 0;
            continue;
        }

        /* Commit the confirmed segment [confirmed_edge -> pending_edge] */
        uint32_t elapsed = pending_edge.timestamp_us - confirmed_edge.timestamp_us;
        bool seg_black_after = history.pending_black != 0U;
        confirmed_edge = pending_edge;
        history.confirmed_black = history.pending_black;

        if ((black_after ? 1U : 0U) != history.confirmed_black)
        {
            pending_edge = edge;
            history.pending_black = black_after ? 1U : 0U;
            history.has_pending = 1;
        }
        else
        {
            history.has_pending = 0;
        }

        if (elapsed > BARCODE_TIMEOUT_US)
        {
            barcode_decoder_reset(&decoder);
            if (seg_black_after)
            {
                decoder.collecting = 1;
                decoder.index = 0;
            }
            continue;
        }

        /* 8 us resolution fits up to 1.6 s per bar inside the 18-bit width field */
        uint32_t width = elapsed >> 3U;
        if (width == 0U)
        {
            width = 1U;
        }
        if (barcode_decoder_segment(&decoder, width, seg_black_after, out))
        {
            history.has_pending = 0;
            atomic_store_explicit(&barcode_active, false, memory_order_relaxed);
            return TRUE;
        }
    }
    atomic_store_explicit(&barcode_active, decoder.collecting != 0U || decoder.framed != 0U,
                          memory_order_relaxed);
    return FALSE;
}