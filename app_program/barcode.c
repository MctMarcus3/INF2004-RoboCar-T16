#include "barcode.h"
#include "barcode_decode.h"
#include "encoder.h"
#include "robot_hardware.h"
#include <stdatomic.h>
#ifndef BARCODE_HOST_TEST
#include "robot_actions.h"
#include <tm/tmonitor.h>
#endif

/* Single producer GPIO IRQ, one consumer Line/Barcode task.
 * Release/acquire indices publish complete records across either SMP core. */
typedef struct
{
    uint32_t timestamp_us, left_count, right_count;
    unsigned char level : 1;
} BarcodeEdge;

#define EDGE_CAPACITY 128U
#define BARCODE_GLITCH_US 3000U
#define BARCODE_TIMEOUT_US 6000000U
#define BARCODE_MAX_ELEMENT_UM 250000U
#define BARCODE_MIN_GUESS_SEGS 11U
#define BARCODE_GUESS_WHITE_MM 45000U   /* 45 mm > widest A4 Landscape white space (~25 mm) */
#define BARCODE_GUESS_WHITE_US 1100000U /* 1.1 s quiet on white before finalizing guess */
#define BARCODE_GUESS_BLACK_US 1400000U /* 1.4 s quiet if stopped on black */

static BarcodeEdge edges[EDGE_CAPACITY];
static atomic_uchar write_index, read_index;
static atomic_uint dropped;
static BarcodeDecoder decoder;
static BarcodeGuessInfo guess_info;
static BarcodeEdge confirmed_edge;
static BarcodeEdge pending_edge;
static uint32_t previous_dropped;
static uint32_t burst_edges;
static uint32_t last_edge_us;
static atomic_bool barcode_confident;

static struct
{
    unsigned int initialized : 1;
    unsigned int has_pending : 1;
    unsigned int confirmed_black : 1;
    unsigned int pending_black : 1;
} history;

static uint64_t active_symbol_mask(void)
{
#ifndef BARCODE_HOST_TEST
    return robot_actions_mapped_mask();
#else
    return UINT64_MAX;
#endif
}

#ifndef BARCODE_HOST_TEST
static void log_barcode_scores(const char *kind, const BarcodeGuessInfo *info, uint8_t segs)
{
    tm_printf((UB *)"[BARCODE] %s='%c' (%u%%) mode=%u rev=%u segs=%u |",
              kind, info->best_char, (unsigned)(info->best_score / 10U),
              (unsigned)info->mode, (unsigned)info->reversed, (unsigned)segs);
    for (unsigned i = 0; i < info->candidate_count; ++i)
    {
        char ch = info->candidate_chars[i];
        if (ch == ' ')
        {
            tm_printf((UB *)" SP=%u%%", (unsigned)(info->candidate_scores[i] / 10U));
        }
        else
        {
            tm_printf((UB *)" %c=%u%%", ch, (unsigned)(info->candidate_scores[i] / 10U));
        }
    }
    tm_printf((UB *)"\n");
}
#endif

static uint32_t segment_width_units(const BarcodeEdge *from, const BarcodeEdge *to,
                                    uint32_t elapsed_us)
{
    int64_t dl_counts = encoder_count_delta(to->left_count, from->left_count);
    int64_t dr_counts = encoder_count_delta(to->right_count, from->right_count);

    int64_t dl_um = (ROBOT_ENCODER_LEFT_COUNTS_PER_METRE > 0U)
                        ? (dl_counts * 1000000) / (int64_t)ROBOT_ENCODER_LEFT_COUNTS_PER_METRE
                        : 0;
    int64_t dr_um = (ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE > 0U)
                        ? (dr_counts * 1000000) / (int64_t)ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE
                        : 0;

    if (dl_um < 0)
    {
        dl_um = -dl_um;
    }
    if (dr_um < 0)
    {
        dr_um = -dr_um;
    }

    /* Physical speed sanity cap: 100 cm/s = 1 um/us (plus 500 um quantization slack) */
    int64_t max_plausible = (int64_t)elapsed_us + 500;
    bool dl_ok = dl_um > 0 && dl_um <= max_plausible;
    bool dr_ok = dr_um > 0 && dr_um <= max_plausible;

    /* GP7 is mounted on the right side (right encoder has 0 invalid transitions):
     * prefer right-wheel travel directly; average only when both wheels agree closely. */
    int64_t dist_um = 0;
    if (dr_ok)
    {
        if (dl_ok && dl_um * 3 >= dr_um * 2 && dr_um * 3 >= dl_um * 2)
        {
            dist_um = (dr_um * 2 + dl_um) / 3;
        }
        else
        {
            dist_um = dr_um;
        }
    }
    else if (dl_ok)
    {
        dist_um = dl_um;
    }

    if (dist_um > 0)
    {
        return dist_um > BARCODE_MAX_ELEMENT_UM ? BARCODE_MAX_ELEMENT_UM : (uint32_t)dist_um;
    }

    /* Fallback to elapsed time (16 us units) if both encoders are stationary */
    uint32_t time_units = elapsed_us >> 4U;
    return time_units == 0U ? 1U : time_units;
}

static bool commit_segment(const BarcodeEdge *from, const BarcodeEdge *to,
                           bool seg_black_after, char *out)
{
    uint32_t elapsed = to->timestamp_us - from->timestamp_us;
    if (elapsed > BARCODE_TIMEOUT_US)
    {
        barcode_decoder_reset(&decoder);
        return false;
    }
    uint32_t width = segment_width_units(from, to, elapsed);
    uint8_t prev_count = barcode_decoder_count(&decoder);
    if (barcode_decoder_segment(&decoder, width, seg_black_after, active_symbol_mask(),
                                out, &guess_info))
    {
#ifndef BARCODE_HOST_TEST
        log_barcode_scores("exact", &guess_info, (uint8_t)(prev_count + 1U));
#else
        (void)prev_count;
#endif
        return true;
    }
    return false;
}

void barcode_init(void)
{
    atomic_store(&write_index, 0);
    atomic_store(&read_index, 0);
    atomic_store(&dropped, 0);
    atomic_store(&barcode_confident, true);
    barcode_decoder_reset(&decoder);
    history.initialized = 0;
    history.has_pending = 0;
    previous_dropped = 0;
    burst_edges = 0;
    last_edge_us = 0;
#ifndef BARCODE_HOST_TEST
    out_w(UINT32_C(0x40014000) + 8U * BARCODE_PIN + 4U, 5U);
    out_w(UINT32_C(0x4001c000) + 4U + 4U * BARCODE_PIN, 0x42U);
    out_w(UINT32_C(0xd0000028), 1U << BARCODE_PIN);
#endif
}

bool barcode_is_active(void)
{
    return false;
}

void barcode_reset(void)
{
    barcode_decoder_reset(&decoder);
    history.initialized = 0;
    history.has_pending = 0;
    burst_edges = 0;
    atomic_store(&read_index, atomic_load(&write_index));
}

void barcode_set_confident(bool confident)
{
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
        burst_edges = 0;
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
        ++burst_edges;
        last_edge_us = edge.timestamp_us;

        bool black_after = (edge.level != 0U) == (ROBOT_LINE_BLACK_HIGH != 0);
        unsigned edge_black = black_after ? 1U : 0U;

        if (!history.initialized)
        {
            barcode_decoder_reset(&decoder);
            history.initialized = 1;
            history.has_pending = 0;
            confirmed_edge = edge;
            history.confirmed_black = edge_black;
            continue;
        }

        if (!history.has_pending)
        {
            if (edge_black == history.confirmed_black)
            {
                continue;
            }
            pending_edge = edge;
            history.pending_black = edge_black;
            history.has_pending = 1;
            continue;
        }

        uint32_t pending_hold = edge.timestamp_us - pending_edge.timestamp_us;
        if (pending_hold < BARCODE_GLITCH_US)
        {
            if (edge_black == history.confirmed_black)
            {
                history.has_pending = 0;
            }
            continue;
        }

        BarcodeEdge seg_from = confirmed_edge;
        BarcodeEdge seg_to = pending_edge;
        bool seg_black_after = history.pending_black != 0U;
        confirmed_edge = pending_edge;
        history.confirmed_black = history.pending_black;

        if (edge_black != history.confirmed_black)
        {
            pending_edge = edge;
            history.pending_black = edge_black;
            history.has_pending = 1;
        }
        else
        {
            history.has_pending = 0;
        }

        if (commit_segment(&seg_from, &seg_to, seg_black_after, out))
        {
            history.has_pending = 0;
            burst_edges = 0;
            return TRUE;
        }
    }

#ifndef BARCODE_HOST_TEST
    uint32_t now_us = in_w(UINT32_C(0x40054028));
    bool queue_empty = atomic_load_explicit(&read_index, memory_order_relaxed) ==
                       atomic_load_explicit(&write_index, memory_order_acquire);

    /* Flush debounced pending_edge onto the trailing quiet zone so bar 9 commits */
    if (queue_empty && history.initialized && history.has_pending &&
        (uint32_t)(now_us - pending_edge.timestamp_us) >= BARCODE_GLITCH_US)
    {
        BarcodeEdge seg_from = confirmed_edge;
        BarcodeEdge seg_to = pending_edge;
        bool seg_black_after = history.pending_black != 0U;
        confirmed_edge = pending_edge;
        history.confirmed_black = history.pending_black;
        history.has_pending = 0;

        if (commit_segment(&seg_from, &seg_to, seg_black_after, out))
        {
            burst_edges = 0;
            return TRUE;
        }
    }

    /* End-of-barcode informed guess: triggers once sensor exits onto white quiet zone
     * (>= 45 mm wheel travel on white or >= 1.1 s quiet) and always accepts the best match. */
    if (queue_empty && history.initialized && !history.has_pending &&
        barcode_decoder_count(&decoder) >= BARCODE_MIN_GUESS_SEGS)
    {
        uint32_t quiet_us = now_us - last_edge_us;
        bool ready = false;

        if (!history.confirmed_black)
        {
            EncoderReading enc;
            encoder_read(&enc);
            BarcodeEdge now_edge = {now_us, enc.left_count, enc.right_count, 0U};
            uint32_t white_um = segment_width_units(&confirmed_edge, &now_edge, quiet_us);
            ready = (white_um >= BARCODE_GUESS_WHITE_MM) || (quiet_us >= BARCODE_GUESS_WHITE_US);
        }
        else
        {
            ready = (quiet_us >= BARCODE_GUESS_BLACK_US);
        }

        if (ready)
        {
            uint8_t seg_count = barcode_decoder_count(&decoder);
            if (barcode_decoder_guess(&decoder, active_symbol_mask(), out, &guess_info))
            {
                bool ambiguous = guess_info.best_score < 720U ||
                                 (guess_info.candidate_count >= 2U &&
                                  guess_info.best_score < guess_info.candidate_scores[1] + 30U);
                log_barcode_scores(ambiguous ? "guess(ambig)" : "guess", &guess_info, seg_count);
                burst_edges = 0;
                return TRUE;
            }
            barcode_decoder_reset(&decoder);
            burst_edges = 0;
        }
    }
#endif

    return FALSE;
}