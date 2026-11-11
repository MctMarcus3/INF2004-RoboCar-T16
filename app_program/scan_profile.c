#include "scan_profile.h"
#include "bypass_config.h"
#include "fixed_math.h"
#include <string.h>

enum
{
    CLS_NONE,    /* not sampled */
    CLS_UNKNOWN, /* sampled, no usable evidence */
    CLS_FACE,    /* same range as the nearest return: the obstacle's mirror echo */
    CLS_EDGE,    /* a little longer: corner echo or jitter, still the obstacle */
    CLS_BACK,    /* clearly farther: another surface */
    CLS_QUIET    /* clean no-returns */
};

static unsigned index_of(unsigned deg)
{
    return (deg - SCAN_BEARING_MIN_DEG) / 5U;
}
static unsigned deg_of(unsigned index)
{
    return SCAN_BEARING_MIN_DEG + 5U * index;
}
static bool has_echo(const ScanBatch *b)
{
    return b->sampled && (b->quality == SCAN_Q_ECHO || b->quality == SCAN_Q_ECHO_LOW);
}
static bool is_obstacle(const ScanBatch *b)
{
    return has_echo(b) && b->median_cm <= AVOID_OBSTACLE_MAX_CM;
}
ScanBatch scan_batch(const uint16_t *raw, unsigned count)
{
    ScanBatch out = {0};
    unsigned sorted[5], faults = 0;
    if (!raw) return out;
    if (count > 5U) count = 5U;
    out.sampled = 1;
    out.pings = count;
    for (unsigned i = 0; i < count; ++i)
    {
        unsigned cm = raw[i];
        if (cm == SCAN_RAW_NO_RETURN) ++out.no_return;
        else if (!cm || cm > 400U) ++faults;
        else
        {
            unsigned at = out.valid;
            while (at && sorted[at - 1U] > cm)
            {
                sorted[at] = sorted[at - 1U];
                --at;
            }
            sorted[at] = cm;
            ++out.valid;
        }
    }
    if (out.valid)
    {
        out.min_cm = sorted[0];
        out.max_cm = sorted[out.valid - 1U];
        out.median_cm = out.valid % 2U ? sorted[out.valid / 2U]
                                       : (sorted[out.valid / 2U - 1U] + sorted[out.valid / 2U]) / 2U;
    }
    if (count >= 5U && out.no_return == count) out.quality = SCAN_Q_NO_RETURN;
    else if (out.valid >= 3U)
    {
        unsigned tolerance = out.median_cm * 8U / 100U;
        if (tolerance < 3U) tolerance = 3U;
        out.quality = (unsigned)(out.max_cm - out.min_cm) <= tolerance && !out.no_return && !faults
                          ? SCAN_Q_ECHO : SCAN_Q_ECHO_LOW;
    }
    else
    {
        out.quality = SCAN_Q_UNKNOWN;
        out.median_cm = 0; /* one or two echoes are not a measurement */
    }
    return out;
}
unsigned scan_peek_classify(const uint16_t *raw, unsigned count, unsigned limit_cm, unsigned *nearest_cm)
{
    unsigned near = 0, far = 0, quiet = 0, faults = 0, nearest = 0;
    if (!raw) count = 0;
    for (unsigned i = 0; i < count && i < 5U; ++i)
    {
        unsigned cm = raw[i];
        if (cm == SCAN_RAW_NO_RETURN) ++quiet;
        else if (!cm || cm > 400U) ++faults;
        else
        {
            if (!nearest || cm < nearest) nearest = cm;
            if (cm <= limit_cm) ++near;
            else ++far;
        }
    }
    if (nearest_cm) *nearest_cm = nearest;
    if (near >= 2U) return PEEK_BLOCKED;
    if (count >= 5U && !near && faults <= 1U && far + quiet >= 4U) return PEEK_CLEAR;
    return PEEK_UNKNOWN;
}
void scan_store(ScanBatch set[SCAN_BEARING_COUNT], unsigned bearing_deg, ScanBatch batch)
{
    static const uint8_t rank[4] = {0, 1, 2, 2}; /* unknown < low < echo = confirmed no-return */
    if (bearing_deg < SCAN_BEARING_MIN_DEG || bearing_deg > SCAN_BEARING_MAX_DEG || bearing_deg % 5U) return;
    ScanBatch *slot = &set[index_of(bearing_deg)];
    batch.sampled = 1;
    if (slot->sampled)
    {
        if (rank[batch.quality] < rank[slot->quality]) batch = *slot;
        batch.retried = 1;
    }
    *slot = batch;
}
/* Nearest obstacle return over the given step (10 = grid only, 5 = all). */
static unsigned nearest_cm(const ScanBatch *set, unsigned step, bool *confident)
{
    unsigned best = 0, best_low = 0;
    for (unsigned deg = SCAN_BEARING_MIN_DEG; deg <= SCAN_BEARING_MAX_DEG; deg += step)
    {
        const ScanBatch *b = &set[index_of(deg)];
        if (!is_obstacle(b)) continue;
        if (b->quality == SCAN_Q_ECHO && (!best || b->median_cm < best)) best = b->median_cm;
        if (!best_low || b->median_cm < best_low) best_low = b->median_cm;
    }
    if (confident) *confident = best != 0;
    return best ? best : best_low;
}
static unsigned classify(const ScanBatch *b, unsigned nearest)
{
    if (!b->sampled) return CLS_NONE;
    if (b->quality == SCAN_Q_NO_RETURN) return CLS_QUIET;
    if (!has_echo(b) || !nearest) return CLS_UNKNOWN;
    unsigned tolerance = nearest * 15U / 100U;
    if (tolerance < AVOID_SAME_FACE_CM) tolerance = AVOID_SAME_FACE_CM;
    unsigned jump = tolerance + 2U > AVOID_BACKGROUND_JUMP_CM ? tolerance + 2U : AVOID_BACKGROUND_JUMP_CM;
    if (b->median_cm <= nearest + tolerance) return CLS_FACE;
    return b->median_cm < nearest + jump ? CLS_EDGE : CLS_BACK;
}
static bool on_obstacle(unsigned cls)
{
    return cls == CLS_FACE || cls == CLS_EDGE;
}
/* Seed bearing: nearest return, the one closest to forward on a tie. */
static unsigned seed_deg(const ScanBatch *set, unsigned step, unsigned nearest)
{
    unsigned best = 0, best_off = 255;
    for (unsigned deg = SCAN_BEARING_MIN_DEG; deg <= SCAN_BEARING_MAX_DEG; deg += step)
    {
        const ScanBatch *b = &set[index_of(deg)];
        unsigned off = deg > 90U ? deg - 90U : 90U - deg;
        if (is_obstacle(b) && b->median_cm <= nearest + 1U && off < best_off)
        {
            best = deg;
            best_off = off;
        }
    }
    return best;
}
/* Extent of the obstacle echo around the seed over sampled bearings. */
static void echo_span(const ScanBatch *set, unsigned step, unsigned nearest, unsigned seed, unsigned *lo, unsigned *hi)
{
    *lo = *hi = seed;
    for (unsigned deg = seed; deg >= SCAN_BEARING_MIN_DEG + step; deg -= step)
    {
        unsigned cls = classify(&set[index_of(deg - step)], nearest);
        if (cls == CLS_NONE) continue;
        if (!on_obstacle(cls)) break;
        *lo = deg - step;
    }
    for (unsigned deg = seed; deg + step <= SCAN_BEARING_MAX_DEG; deg += step)
    {
        unsigned cls = classify(&set[index_of(deg + step)], nearest);
        if (cls == CLS_NONE) continue;
        if (!on_obstacle(cls)) break;
        *hi = deg + step;
    }
}
unsigned scan_next_bearing(const ScanBatch set[SCAN_BEARING_COUNT], bool *fine)
{
    if (fine) *fine = false;
    for (unsigned deg = 30U; deg <= 150U; deg += 30U)
        if (!set[index_of(deg)].sampled) return deg;
    if (fine) *fine = true;
    bool found = false;
    for (unsigned deg = 30U; deg <= 150U; deg += 30U)
        found = found || is_obstacle(&set[index_of(deg)]);
    if (found)
    {
        /* Fill the 10 degree grid next to the echo, sweeping back from the left. */
        for (unsigned deg = 140U; deg >= 40U; deg -= 10U)
        {
            if (deg % 30U == 0U || set[index_of(deg)].sampled) continue;
            unsigned below = deg / 30U * 30U;
            if (is_obstacle(&set[index_of(below)]) || is_obstacle(&set[index_of(below + 30U)])) return deg;
        }
        unsigned nearest = nearest_cm(set, 10U, NULL);
        unsigned seed = seed_deg(set, 10U, nearest), lo, hi;
        if (seed)
        {
            echo_span(set, 10U, nearest, seed, &lo, &hi);
            unsigned wanted[4] = {lo > 30U ? lo - 5U : 0U, seed > 30U ? seed - 5U : 0U,
                                  seed < 150U ? seed + 5U : 0U, hi < 150U ? hi + 5U : 0U};
            for (unsigned i = 0; i < 4U; ++i)
                if (wanted[i] && !set[index_of(wanted[i])].sampled) return wanted[i];
        }
    }
    for (unsigned i = 0; i < SCAN_BEARING_COUNT; ++i)
        if (set[i].sampled && set[i].quality == SCAN_Q_UNKNOWN && !set[i].retried) return deg_of(i);
    return 0;
}
int32_t scan_head_physical_cd(unsigned commanded_deg)
{
    if (commanded_deg >= 90U)
        return (int32_t)(commanded_deg - 90U) * AVOID_HEAD_LEFT_PHYS_DEG * 100 / (AVOID_HEAD_LEFT_CMD_DEG - 90);
    return -(int32_t)(90U - commanded_deg) * AVOID_HEAD_RIGHT_PHYS_DEG * 100 / (90 - AVOID_HEAD_RIGHT_CMD_DEG);
}
/* Evidence beyond one end of the echo. step is -5 (right) or +5 (left). */
static unsigned side_evidence(const ScanBatch *set, unsigned nearest, unsigned end, int step, unsigned *cm,
                              unsigned *dropout_deg)
{
    unsigned samples = 0, far = 0, blocked = 0;
    bool unknown = false;
    *cm = 0;
    *dropout_deg = 0;
    if (end == (step < 0 ? SCAN_BEARING_MIN_DEG : SCAN_BEARING_MAX_DEG)) return SCAN_SIDE_FACE_TO_LIMIT;
    for (int deg = (int)end + step; deg >= (int)SCAN_BEARING_MIN_DEG && deg <= (int)SCAN_BEARING_MAX_DEG; deg += step)
    {
        const ScanBatch *b = &set[index_of((unsigned)deg)];
        unsigned cls = classify(b, nearest);
        if (cls == CLS_NONE) continue;
        if (!samples) *dropout_deg = (unsigned)deg;
        ++samples;
        if (cls == CLS_UNKNOWN) unknown = true;
        else if (cls != CLS_QUIET)
        {
            /* Any echo past the drop-out is a separate reflector. */
            if (b->median_cm <= AVOID_SIDE_BLOCK_CM)
            {
                if (!blocked || b->median_cm < blocked) blocked = b->median_cm;
            }
            else if (!far || b->median_cm < far) far = b->median_cm;
        }
    }
    if (blocked)
    {
        *cm = blocked;
        return SCAN_SIDE_BLOCKED;
    }
    if (!samples || unknown) return SCAN_SIDE_UNOBSERVED;
    *cm = far;
    return far ? SCAN_SIDE_FAR : SCAN_SIDE_QUIET;
}
ScanProfile scan_profile_build(const ScanBatch set[SCAN_BEARING_COUNT])
{
    ScanProfile out = {0};
    bool confident = false;
    unsigned nearest = nearest_cm(set, 5U, &confident);
    if (!nearest) return out; /* nothing in the forward sector: sides stay unobserved */
    unsigned seed = seed_deg(set, 5U, nearest), lo, hi;
    if (!seed) return out;
    echo_span(set, 5U, nearest, seed, &lo, &hi);
    out.valid = 1;
    out.closest_cm = nearest;
    out.span_lo_deg = lo;
    out.span_hi_deg = hi;
    /* Middle of the nearest returns inside the echo, on the 5 degree grid. */
    unsigned first = 0, last = 0, agreeing = 0;
    for (unsigned deg = lo; deg <= hi; deg += 5U)
    {
        const ScanBatch *b = &set[index_of(deg)];
        if (!is_obstacle(b)) continue;
        if (b->median_cm <= nearest + 1U)
        {
            if (!first) first = deg;
            last = deg;
        }
        if (b->quality == SCAN_Q_ECHO && classify(b, nearest) == CLS_FACE) ++agreeing;
    }
    out.closest_deg = first ? (first + last) / 10U * 5U : seed;
    unsigned left_cm, right_cm, left_drop, right_drop;
    out.right = side_evidence(set, nearest, lo, -5, &right_cm, &right_drop);
    out.left = side_evidence(set, nearest, hi, 5, &left_cm, &left_drop);
    out.right_cm = right_cm;
    out.left_cm = left_cm;
    bool sides_seen = out.left != SCAN_SIDE_UNOBSERVED && out.right != SCAN_SIDE_UNOBSERVED;
    out.confidence = confident && agreeing >= 3U && sides_seen ? 3U : confident && agreeing >= 2U ? 2U : 1U;
    /* Width upper bound only when neither drop-out can be the beam itself. */
    int32_t limit_cd = (AVOID_BEAM_HALF_DEG + AVOID_BEAM_MARGIN_DEG) * 100;
    bool dropouts_seen = out.left >= SCAN_SIDE_QUIET && out.right >= SCAN_SIDE_QUIET; /* quiet, far or blocked */
    if (out.confidence >= 2U && dropouts_seen && left_drop && right_drop &&
        scan_head_physical_cd(left_drop) >= limit_cd && -scan_head_physical_cd(right_drop) >= limit_cd)
    {
        int32_t sine, cosine;
        int64_t reach = 0;
        fx_sincos_q15(scan_head_physical_cd(left_drop), &sine, &cosine);
        if (cosine > 0) reach += (int64_t)sine * 32768 / cosine;
        fx_sincos_q15(-scan_head_physical_cd(right_drop), &sine, &cosine);
        if (cosine > 0) reach += (int64_t)sine * 32768 / cosine;
        int64_t width = (int64_t)nearest * 10 * reach / 32768;
        if (width > 0 && width <= 8000)
        {
            out.width_state = SCAN_WIDTH_UPPER_BOUND;
            out.width_max_mm = (uint16_t)width;
        }
    }
    return out;
}
