#include "barcode.h"
#include "barcode_decode.h"
#include "encoder.h"
#include "robot_hardware.h"
#include <stdatomic.h>

/* Single producer GPIO IRQ, one consumer Line/Barcode task.
 * Release/acquire indices publish complete records across either SMP core. */
typedef struct
{
    uint32_t timestamp_us, left_count, right_count;
    unsigned char level : 1;
} BarcodeEdge;

#define EDGE_CAPACITY 128U
#define BARCODE_GLITCH_US 400U
#define BARCODE_TIMEOUT_US 4000000U
#define BARCODE_MAX_ELEMENT_UM 180000U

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

static uint32_t segment_width_units(const BarcodeEdge *from, const BarcodeEdge *to, uint32_t elapsed_us)
{
    int64_t dl_counts = encoder_count_delta(to->left_count, from->left_count);
    int64_t dr_counts = encoder_count_delta(to->right_count, from->right_count);

    int64_t dl_um = (ROBOT_ENCODER_LEFT_COUNTS_PER_METRE > 0U)
                        ? (dl_counts * 1000000) / (int64_t)ROBOT_ENCODER_LEFT_COUNTS_PER_METRE
                        : 0;
    int64_t dr_um = (ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE > 0U)
                        ? (dr_counts * 1000000) / (int64_t)ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE
                        : 0;

    int64_t dist_um = 0;
    if (dl_um > 0 && dr_um > 0)
    {
        /* Guard against noisy left-encoder bursts while preserving turn-averaged travel */
        if (dl_um > dr_um * 3 + 5000)
        {
            dist_um = dr_um;
        }
        else if (dr_um > dl_um * 3 + 5000)
        {
            dist_um = dl_um;
        }
        else
        {
            dist_um = (dl_um + dr_um) / 2;
        }
    }
    else if (dr_um > 0)
    {
        dist_um = dr_um;
    }
    else if (dl_um > 0)
    {
        dist_um = dl_um;
    }

    if (dist_um > 0)
    {
        return dist_um > BARCODE_MAX_ELEMENT_UM ? BARCODE_MAX_ELEMENT_UM : (uint32_t)dist_um;
    }

    /* Fallback to elapsed time (8 us units) if wheels are stationary during bench spin */
    uint32_t time_units = elapsed_us >> 3U;
    return time_units == 0U ? 1U : time_units;
}

void barcode_init(void)
{
    atomic_store(&write_index, 0);
    atomic_store(&read_index, 0);
    atomic_store(&dropped, 0);
    atomic_store(&barcode_active, false);
    atomic_store(&barcode_confident, true);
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
    /* Do not discard an in-progress barcode frame just because line sensors wobble
     * while crossing barcode stripes on the track; only update the flag. */
    atomic_store_explicit(&barcode_confident, confident, memory_order_relaxed);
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
            history.has_pending = 0;
            continue;
        }

        /* Commit the confirmed segment [confirmed_edge -> pending_edge] */
        uint32_t elapsed = pending_edge.timestamp_us - confirmed_edge.timestamp_us;
        uint32_t width = segment_width_units(&confirmed_edge, &pending_edge, elapsed);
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

        if (barcode_decoder_segment(&decoder, width, seg_black_after, out))
        {
            history.has_pending = 0;
            atomic_store_explicit(&barcode_active, false, memory_order_relaxed);
            return TRUE;
        }
    }

    /* Hold line-follow steady once a leading '*' has been framed or >= 5 bars collected */
    bool active = decoder.framed != 0U || (decoder.collecting != 0U && decoder.index >= 5U);
    atomic_store_explicit(&barcode_active, active, memory_order_relaxed);
    return FALSE;
}
