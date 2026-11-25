#include "barcode_decode.h"
#include <string.h>

/* Full 44-symbol Code 39 wide/narrow bitmasks (indices 0..43 match robot_values.c) */
static const uint16_t team_patterns[ROBOT_BARCODE_SYMBOL_COUNT] = {
    0x034, 0x121, 0x061, 0x160, 0x031, 0x130, 0x070, 0x025, 0x124, 0x064, /* 0-9 */
    0x109, 0x049, 0x148, 0x019, 0x118, 0x058, 0x00d, 0x10c, 0x04c, 0x01c, /* A-J */
    0x103, 0x043, 0x142, 0x013, 0x112, 0x052, 0x007, 0x106, 0x046, 0x016, /* K-T */
    0x181, 0x0c1, 0x1c0, 0x091, 0x190, 0x0d0,                             /* U-Z */
    0x085, 0x094, 0x0c4,                                                  /* - * SP */
    0x184, 0x0a8, 0x0a2, 0x08a, 0x02a                                     /* . $ / + % */
};

#define CODE39_START_FWD 0x094U /* '*' forward */
#define CODE39_START_REV 0x052U /* '*' reversed */
#define BARCODE_MIN_GUESS_SEGS 11U
#define BARCODE_MIN_GUESS_SPAN_UM 40000ULL
#define BARCODE_STRAY_GAP_UM 45000U

void barcode_decoder_reset(BarcodeDecoder *d)
{
    memset(d, 0, sizeof(*d));
}

uint8_t barcode_decoder_count(const BarcodeDecoder *d)
{
    return d ? d->count : 0U;
}

uint32_t barcode_decoder_width_from_end(const BarcodeDecoder *d, uint8_t offset_from_end)
{
    if (!d || offset_from_end >= d->count)
    {
        return 0U;
    }
    return d->widths[d->count - 1U - offset_from_end];
}

static void sort_u32(uint32_t *a, unsigned n)
{
    for (unsigned i = 1U; i < n; ++i)
    {
        uint32_t key = a[i];
        unsigned j = i;
        while (j > 0U && a[j - 1U] > key)
        {
            a[j] = a[j - 1U];
            --j;
        }
        a[j] = key;
    }
}

static unsigned reverse9(unsigned p)
{
    unsigned r = 0;
    for (unsigned i = 0; i < 9U; ++i)
    {
        if (p & (1U << i))
        {
            r |= 1U << (8U - i);
        }
    }
    return r;
}

static int match_pattern(unsigned pattern)
{
    for (unsigned i = 0; i < ROBOT_BARCODE_SYMBOL_COUNT; ++i)
    {
        if (team_patterns[i] == pattern)
        {
            return (int)i;
        }
    }
    return -1;
}

static unsigned popcount32(uint32_t x)
{
    x = x - ((x >> 1U) & UINT32_C(0x55555555));
    x = (x & UINT32_C(0x33333333)) + ((x >> 2U) & UINT32_C(0x33333333));
    return (unsigned)((((x + (x >> 4U)) & UINT32_C(0x0f0f0f0f)) * UINT32_C(0x01010101)) >> 24U);
}

static bool symbol_allowed(uint64_t allowed_mask, unsigned id)
{
    return id < ROBOT_BARCODE_SYMBOL_COUNT && id != 37U &&
           ((allowed_mask & (UINT64_C(1) << id)) != 0ULL);
}

/* ==================== Spatial Scoring (used by Guess + Exact Log) ==================== */

typedef struct
{
    uint8_t nb, wb, nw, ww;
} BiasProfile;

static const BiasProfile bias_profiles[3] = {
    {10U, 26U, 10U, 26U}, /* nominal 2.6:1 */
    {14U, 34U, 6U, 24U},  /* moderate IR black widening */
    {16U, 36U, 4U, 20U},  /* heavy IR black widening */
};

static void set_bit_range(uint32_t bits[4], unsigned start_bit, unsigned end_bit)
{
    if (end_bit > 128U)
    {
        end_bit = 128U;
    }
    for (unsigned b = start_bit; b < end_bit; ++b)
    {
        bits[b >> 5U] |= UINT32_C(1) << (b & 31U);
    }
}

static void render_patterns_128(const unsigned *pats, unsigned num_chars,
                                const BiasProfile *bp, int shift_bits, uint32_t out_bits[4])
{
    uint8_t elem[29];
    unsigned n_elems = num_chars * 10U - 1U;
    unsigned total = 0;

    for (unsigned c = 0; c < num_chars; ++c)
    {
        unsigned pat = pats[c];
        for (unsigned j = 0; j < 9U; ++j)
        {
            bool wide = ((pat >> (8U - j)) & 1U) != 0U;
            uint8_t w = (j & 1U) ? (wide ? bp->ww : bp->nw) : (wide ? bp->wb : bp->nb);
            elem[c * 10U + j] = w;
            total += w;
        }
        if (c + 1U < num_chars)
        {
            elem[c * 10U + 9U] = bp->nw;
            total += bp->nw;
        }
    }

    out_bits[0] = out_bits[1] = out_bits[2] = out_bits[3] = 0U;
    unsigned pos = 0;
    for (unsigned i = 0; i < n_elems; ++i)
    {
        unsigned next_pos = pos + elem[i];
        if ((i & 1U) == 0U)
        {
            int sb = (int)((pos * 128U + total / 2U) / total) + shift_bits;
            int eb = (int)((next_pos * 128U + total / 2U) / total) + shift_bits;
            if (eb > 0 && sb < 128)
            {
                set_bit_range(out_bits, sb < 0 ? 0U : (unsigned)sb, eb > 128 ? 128U : (unsigned)eb);
            }
        }
        pos = next_pos;
    }
}

static uint16_t balanced_score_128(const uint32_t obs[4], unsigned obs_1, const uint32_t tmpl[4])
{
    unsigned obs_0 = 128U - obs_1;
    unsigned tp = 0, tn = 0;
    for (unsigned i = 0; i < 4U; ++i)
    {
        tp += popcount32(obs[i] & tmpl[i]);
        tn += popcount32((~obs[i]) & (~tmpl[i]));
    }
    if (obs_1 == 0U || obs_0 == 0U)
    {
        return (uint16_t)(((tp + tn) * 1000U) / 128U);
    }
    return (uint16_t)((tp * 500U) / obs_1 + (tn * 500U) / obs_0);
}

static uint16_t score_candidate(const uint32_t obs[4], unsigned obs_1,
                                const unsigned *pats, unsigned num_chars,
                                bool allow_shift)
{
    uint16_t best = 0;
    const int shifts[3] = {0, -2, 2};
    unsigned n_shifts = allow_shift ? 3U : 1U;

    for (unsigned p = 0; p < 3U; ++p)
    {
        for (unsigned s = 0; s < n_shifts; ++s)
        {
            uint32_t tmpl[4];
            render_patterns_128(pats, num_chars, &bias_profiles[p], shifts[s], tmpl);
            uint16_t sc = balanced_score_128(obs, obs_1, tmpl);
            if (sc > best)
            {
                best = sc;
            }
        }
    }
    return best;
}

static void sort_candidates_desc(BarcodeGuessInfo *info)
{
    for (unsigned i = 1U; i < info->candidate_count; ++i)
    {
        char ch = info->candidate_chars[i];
        uint16_t sc = info->candidate_scores[i];
        unsigned j = i;
        while (j > 0U && info->candidate_scores[j - 1U] < sc)
        {
            info->candidate_chars[j] = info->candidate_chars[j - 1U];
            info->candidate_scores[j] = info->candidate_scores[j - 1U];
            --j;
        }
        info->candidate_chars[j] = ch;
        info->candidate_scores[j] = sc;
    }
}

static bool score_window_against_mask(const uint32_t *w, unsigned segs, uint64_t allowed_mask,
                                      int exact_id, bool exact_rev, BarcodeGuessInfo *info)
{
    if (!info || segs < BARCODE_MIN_GUESS_SEGS || allowed_mask == 0ULL)
    {
        return false;
    }

    uint64_t total_um = 0;
    for (unsigned i = 0; i < segs; ++i)
    {
        total_um += w[i];
    }
    if (total_um < BARCODE_MIN_GUESS_SPAN_UM && exact_id < 0)
    {
        return false;
    }

    uint32_t obs[4] = {0U, 0U, 0U, 0U};
    if (total_um > 0ULL)
    {
        uint64_t acc = 0;
        for (unsigned i = 0; i < segs; ++i)
        {
            uint64_t next_acc = acc + w[i];
            if ((i & 1U) == 0U)
            {
                unsigned sb = (unsigned)((acc * 128ULL + total_um / 2ULL) / total_um);
                unsigned eb = (unsigned)((next_acc * 128ULL + total_um / 2ULL) / total_um);
                set_bit_range(obs, sb, eb);
            }
            acc = next_acc;
        }
    }

    unsigned obs_1 = popcount32(obs[0]) + popcount32(obs[1]) +
                     popcount32(obs[2]) + popcount32(obs[3]);

    memset(info, 0, sizeof(*info));
    int best_id = -1;
    uint16_t best_score = 0;
    uint8_t best_mode = 0, best_rev = 0;

    for (unsigned id = 0; id < ROBOT_BARCODE_SYMBOL_COUNT; ++id)
    {
        if (!symbol_allowed(allowed_mask, id))
        {
            continue;
        }

        unsigned fwd_pat = team_patterns[id];
        unsigned rev_pat = reverse9(fwd_pat);
        uint16_t sym_best = 0;
        uint8_t sym_mode = 0;
        uint8_t sym_rev = 0;

        if ((int)id == exact_id)
        {
            sym_best = 1000U;
            sym_mode = 3U;
            sym_rev = exact_rev ? 1U : 0U;
        }
        else
        {
            /* Full *X* frame (forward & reversed) */
            unsigned full_fwd[3] = {CODE39_START_FWD, fwd_pat, CODE39_START_FWD};
            uint16_t sc = score_candidate(obs, obs_1, full_fwd, 3U, true);
            if (sc > sym_best)
            {
                sym_best = sc;
                sym_mode = 0U;
                sym_rev = 0U;
            }

            unsigned full_rev[3] = {CODE39_START_REV, rev_pat, CODE39_START_REV};
            sc = score_candidate(obs, obs_1, full_rev, 3U, true);
            if (sc > sym_best)
            {
                sym_best = sc;
                sym_mode = 0U;
                sym_rev = 1U;
            }

            /* Clipped *X / X* fallback (with 50-pt penalty) if one '*' was missed */
            if (exact_id < 0 && segs <= 21U)
            {
                unsigned part[4][2] = {
                    {CODE39_START_FWD, fwd_pat},
                    {fwd_pat, CODE39_START_FWD},
                    {CODE39_START_REV, rev_pat},
                    {rev_pat, CODE39_START_REV},
                };
                for (unsigned k = 0; k < 4U; ++k)
                {
                    sc = score_candidate(obs, obs_1, part[k], 2U, false);
                    sc = sc > 50U ? (uint16_t)(sc - 50U) : 0U;
                    if (sc > sym_best)
                    {
                        sym_best = sc;
                        sym_mode = 1U;
                        sym_rev = (uint8_t)(k >= 2U ? 1U : 0U);
                    }
                }
            }
        }

        if (info->candidate_count < ROBOT_BARCODE_SYMBOL_COUNT)
        {
            info->candidate_chars[info->candidate_count] = robot_barcode_char((uint8_t)id);
            info->candidate_scores[info->candidate_count] = sym_best;
            ++info->candidate_count;
        }

        if ((int)id == exact_id || (exact_id < 0 && (best_id < 0 || sym_best > best_score)))
        {
            best_id = (int)id;
            best_score = sym_best;
            best_mode = sym_mode;
            best_rev = sym_rev;
        }
    }

    if (best_id < 0)
    {
        return false;
    }

    sort_candidates_desc(info);
    info->best_char = robot_barcode_char((uint8_t)best_id);
    info->best_score = best_score;
    info->mode = best_mode;
    info->reversed = best_rev;
    return true;
}

/* ==================== Stage 1: Exact Code 39 Decode ==================== */

static bool decode_9(const uint32_t *w, unsigned *pattern_out, uint32_t *total_out)
{
    uint32_t sb[5], ss[4], all[9];
    uint32_t total = 0;

    for (unsigned i = 0; i < 9U; ++i)
    {
        uint32_t v = w[i];
        if (v == 0U || v > 250000U)
        {
            return false;
        }
        total += v;
        all[i] = v;
        if ((i & 1U) == 0U)
        {
            sb[i >> 1U] = v;
        }
        else
        {
            ss[i >> 1U] = v;
        }
    }

    sort_u32(sb, 5U);
    sort_u32(ss, 4U);

    if ((uint64_t)sb[3] * 10U >= (uint64_t)sb[2] * 12U &&
        (uint64_t)ss[3] * 10U >= (uint64_t)ss[2] * 12U &&
        sb[4] <= (uint64_t)sb[0] * 12U && ss[3] <= (uint64_t)ss[0] * 12U)
    {
        uint32_t bar_thr = sb[2] + (sb[3] - sb[2]) / 2U;
        uint32_t spc_thr = ss[2] + (ss[3] - ss[2]) / 2U;
        unsigned pattern = 0, wb = 0, ws = 0;
        for (unsigned i = 0; i < 9U; ++i)
        {
            if ((i & 1U) == 0U)
            {
                if (w[i] > bar_thr)
                {
                    pattern |= 1U << (8U - i);
                    ++wb;
                }
            }
            else if (w[i] > spc_thr)
            {
                pattern |= 1U << (8U - i);
                ++ws;
            }
        }
        if (wb == 2U && ws == 1U &&
            (match_pattern(pattern) >= 0 || match_pattern(reverse9(pattern)) >= 0))
        {
            *pattern_out = pattern;
            *total_out = total;
            return true;
        }
    }

    if ((uint64_t)sb[4] * 10U <= (uint64_t)sb[0] * 24U &&
        (uint64_t)ss[1] * 10U >= (uint64_t)ss[0] * 12U &&
        ss[3] <= (uint64_t)ss[0] * 12U)
    {
        uint32_t spc_thr = ss[0] + (ss[1] - ss[0]) / 2U;
        unsigned pattern = 0, ws = 0;
        for (unsigned i = 1U; i < 9U; i += 2U)
        {
            if (w[i] > spc_thr)
            {
                pattern |= 1U << (8U - i);
                ++ws;
            }
        }
        if (ws == 3U &&
            (match_pattern(pattern) >= 0 || match_pattern(reverse9(pattern)) >= 0))
        {
            *pattern_out = pattern;
            *total_out = total;
            return true;
        }
    }

    sort_u32(all, 9U);
    if ((uint64_t)all[6] * 10U >= (uint64_t)all[5] * 12U && all[8] <= (uint64_t)all[0] * 12U)
    {
        uint32_t thr = all[5] + (all[6] - all[5]) / 2U;
        unsigned pattern = 0, wide = 0;
        for (unsigned i = 0; i < 9U; ++i)
        {
            if (w[i] > thr)
            {
                pattern |= 1U << (8U - i);
                ++wide;
            }
        }
        if (wide == 3U &&
            (match_pattern(pattern) >= 0 || match_pattern(reverse9(pattern)) >= 0))
        {
            *pattern_out = pattern;
            *total_out = total;
            return true;
        }
    }

    return false;
}

static bool scales_agree(uint32_t a, uint32_t b)
{
    return (uint64_t)a * 5U >= (uint64_t)b * 2U && (uint64_t)b * 5U >= (uint64_t)a * 2U;
}

static bool try_decode_29(const uint32_t *w, uint64_t allowed_mask, int *id_out, bool *rev_out)
{
    unsigned p0 = 0, p1 = 0, p2 = 0;
    uint32_t t0 = 0, t1 = 0, t2 = 0;

    if (!decode_9(&w[0], &p0, &t0) || !decode_9(&w[20], &p2, &t2))
    {
        return false;
    }
    bool fwd = (p0 == CODE39_START_FWD && p2 == CODE39_START_FWD);
    bool rev = (p0 == CODE39_START_REV && p2 == CODE39_START_REV);
    if (!fwd && !rev)
    {
        return false;
    }
    if (!decode_9(&w[10], &p1, &t1))
    {
        return false;
    }
    if (!scales_agree(t0, t1) || !scales_agree(t1, t2) || !scales_agree(t0, t2))
    {
        return false;
    }
    uint32_t max_gap = t0 > t2 ? t0 : t2;
    if (w[9] == 0U || w[19] == 0U || w[9] > max_gap || w[19] > max_gap)
    {
        return false;
    }

    int code = match_pattern(rev ? reverse9(p1) : p1);
    if (code < 0 || !symbol_allowed(allowed_mask, (unsigned)code))
    {
        return false;
    }
    *id_out = code;
    *rev_out = rev;
    return true;
}

static bool try_decode_39_mod43(const uint32_t *w, uint64_t allowed_mask, int *id_out, bool *rev_out)
{
    unsigned p0 = 0, p1 = 0, p2 = 0, p3 = 0;
    uint32_t t0 = 0, t1 = 0, t2 = 0, t3 = 0;

    if (!decode_9(&w[0], &p0, &t0) || !decode_9(&w[30], &p3, &t3))
    {
        return false;
    }
    bool fwd = (p0 == CODE39_START_FWD && p3 == CODE39_START_FWD);
    bool rev = (p0 == CODE39_START_REV && p3 == CODE39_START_REV);
    if (!fwd && !rev)
    {
        return false;
    }
    if (!decode_9(&w[10], &p1, &t1) || !decode_9(&w[20], &p2, &t2))
    {
        return false;
    }
    if (!scales_agree(t0, t1) || !scales_agree(t1, t2) || !scales_agree(t2, t3))
    {
        return false;
    }
    int c1 = match_pattern(rev ? reverse9(p1) : p1);
    int c2 = match_pattern(rev ? reverse9(p2) : p2);
    if (c1 < 0 || c1 != c2 || !symbol_allowed(allowed_mask, (unsigned)c1))
    {
        return false;
    }
    *id_out = c1;
    *rev_out = rev;
    return true;
}

bool barcode_decoder_segment(BarcodeDecoder *d, uint32_t width, bool black_after,
                             uint64_t allowed_mask, char *out, BarcodeGuessInfo *info)
{
    if (!d || !out || width == 0U)
    {
        return false;
    }

    uint8_t seg_is_black = black_after ? 0U : 1U;

    if (d->count == 0U)
    {
        if (!seg_is_black)
        {
            return false;
        }
        d->widths[0] = width;
        d->last_is_black = 1U;
        d->count = 1U;
        return false;
    }

    if (seg_is_black == d->last_is_black)
    {
        uint32_t merged = d->widths[d->count - 1U] + width;
        d->widths[d->count - 1U] = merged > 250000U ? 250000U : merged;
    }
    else
    {
        if (d->count >= BARCODE_WINDOW_MAX)
        {
            memmove(&d->widths[0], &d->widths[2],
                    (BARCODE_WINDOW_MAX - 2U) * sizeof(d->widths[0]));
            d->count = BARCODE_WINDOW_MAX - 2U;
        }
        d->widths[d->count++] = width;
        d->last_is_black = seg_is_black;
    }

    if (!seg_is_black || allowed_mask == 0ULL)
    {
        return false;
    }

    int code = -1;
    bool rev = false;
    if (d->count >= 29U && try_decode_29(&d->widths[d->count - 29U], allowed_mask, &code, &rev))
    {
        if (info)
        {
            (void)score_window_against_mask(&d->widths[d->count - 29U], 29U, allowed_mask,
                                            code, rev, info);
        }
        *out = robot_barcode_char((uint8_t)code);
        barcode_decoder_reset(d);
        return true;
    }
    if (d->count >= 39U && try_decode_39_mod43(&d->widths[d->count - 39U], allowed_mask, &code, &rev))
    {
        if (info)
        {
            (void)score_window_against_mask(&d->widths[d->count - 39U], 39U, allowed_mask,
                                            code, rev, info);
        }
        *out = robot_barcode_char((uint8_t)code);
        barcode_decoder_reset(d);
        return true;
    }
    return false;
}

bool barcode_decoder_guess(BarcodeDecoder *d, uint64_t allowed_mask,
                           char *out, BarcodeGuessInfo *info)
{
    if (!d || !out || !info || d->count < BARCODE_MIN_GUESS_SEGS || allowed_mask == 0ULL)
    {
        return false;
    }

    /* Trim trailing white quiet zone so the waveform starts and ends on black bars */
    unsigned end = d->count;
    if ((end & 1U) == 0U)
    {
        --end;
    }
    if (end < BARCODE_MIN_GUESS_SEGS)
    {
        return false;
    }

    /* Trim off any stray earlier floor mark separated by a large white gap (> 45 mm) */
    unsigned start = 0;
    for (unsigned i = end - 2U; i >= 1U; i -= 2U)
    {
        if (d->widths[i] > BARCODE_STRAY_GAP_UM && (end - (i + 1U)) >= BARCODE_MIN_GUESS_SEGS)
        {
            start = i + 1U;
            break;
        }
        if (i < 2U)
        {
            break;
        }
    }

    unsigned segs = end - start;
    if (!score_window_against_mask(&d->widths[start], segs, allowed_mask, -1, false, info))
    {
        return false;
    }

    /* Confirmed barcode scan: always accept the best-scoring mapped symbol, even if ambiguous */
    *out = info->best_char;
    barcode_decoder_reset(d);
    return true;
}