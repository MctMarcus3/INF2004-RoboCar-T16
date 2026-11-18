#include "obstacle_profile.h"
#include "fixed_math.h"
#include <string.h>
static int32_t face_x(int32_t depth_q15, unsigned angle_cd);
bool obstacle_distance_set(uint8_t p[OBSTACLE_PACKED_BYTES], unsigned index, unsigned cm)
{
    if (!p || index >= OBSTACLE_SCAN_COUNT || cm > 400)
    {
        return false;
    }
    for (unsigned bit = 0; bit < 9; ++bit)
    {
        unsigned at = index * 9U + bit;
        uint8_t mask = (uint8_t)(1U << (at % 8U));
        p[at / 8U] = (uint8_t)((p[at / 8U] & ~mask) | ((cm & (1U << bit)) ? mask : 0));
    }
    return true;
}
unsigned obstacle_distance_get(const uint8_t p[OBSTACLE_PACKED_BYTES], unsigned index)
{
    unsigned cm = 0;
    if (!p || index >= OBSTACLE_SCAN_COUNT)
    {
        return 0;
    }
    for (unsigned bit = 0; bit < 9; ++bit)
    {
        unsigned at = index * 9U + bit;
        if (p[at / 8U] & (1U << (at % 8U)))
        {
            cm |= 1U << bit;
        }
    }
    /* The packed field has 9 bits, but 401..511 are not distances.
     * Reject malformed shared/profile input instead of projecting a phantom
     * farther return that could falsely close an obstacle boundary. */
    return cm <= 400U ? cm : 0U;
}
bool obstacle_is_no_return(const uint8_t p[OBSTACLE_PACKED_BYTES], unsigned index)
{
    if (!p || index >= OBSTACLE_SCAN_COUNT) return false;
    unsigned value = 0;
    for (unsigned bit = 0; bit < 9U; ++bit)
        value |= ((unsigned)(p[(index*9U+bit)/8U] >> ((index*9U+bit)%8U)) & 1U) << bit;
    return value == OBSTACLE_NO_RETURN;
}
bool obstacle_no_return_set(uint8_t p[OBSTACLE_PACKED_BYTES], unsigned index)
{
    if (!obstacle_distance_set(p,index,0)) return false;
    for (unsigned bit = 0; bit < 9U; ++bit)
        if ((OBSTACLE_NO_RETURN >> bit) & 1U)
            p[(index*9U+bit)/8U] |= (uint8_t)(1U << ((index*9U+bit)%8U));
    return true;
}
static int32_t projection(const uint8_t *p, unsigned index, bool forward)
{
    int32_t sine, cosine;
    fx_sincos_q15((int32_t)((30U + 10U * index) * 100U), &sine, &cosine);
    return (int32_t)obstacle_distance_get(p, index) * (forward ? sine : cosine);
}
static int32_t depth_tolerance(int32_t a, int32_t b)
{
    int32_t relative = (a < b ? a : b) * 15 / 100;
    return relative > 6 * 32768 ? relative : 6 * 32768;
}
static bool same_surface(const uint8_t *p, unsigned a, unsigned b)
{
    if (!obstacle_distance_get(p, a) || !obstacle_distance_get(p, b))
    {
        return false;
    }
    int32_t da = projection(p, a, true), db = projection(p, b, true);
    int32_t difference = da > db ? da - db : db - da;
    return difference <= depth_tolerance(da, db);
}
static bool exterior_observed(const uint8_t *p, unsigned edge, unsigned exterior)
{
    if (!obstacle_distance_get(p, exterior))
    {
        return false;
    }
    int32_t a = projection(p, edge, true), b = projection(p, exterior, true);
    return b - a > depth_tolerance(a, a);
}
static unsigned nearest_index(const uint8_t *p)
{
    unsigned best = OBSTACLE_SCAN_COUNT, nearest = 0;
    for (unsigned i = 0; i < OBSTACLE_SCAN_COUNT; ++i)
    {
        unsigned cm = obstacle_distance_get(p, i);
        unsigned delta = i > 6U ? i - 6U : 6U - i;
        unsigned previous = best > 6U ? best - 6U : 6U - best;
        if (cm && (!nearest || cm < nearest || (cm == nearest && delta < previous)))
        {
            nearest = cm;
            best = i;
        }
    }
    return best;
}
static void surface_span(const uint8_t *p, unsigned seed, unsigned *lo, unsigned *hi)
{
    *lo = *hi = seed;
    while (*lo && same_surface(p, *lo, *lo - 1U)) --*lo;
    while (*hi + 1U < OBSTACLE_SCAN_COUNT && same_surface(p, *hi, *hi + 1U)) ++*hi;
}
static unsigned edge_gaps(const uint8_t *p, unsigned lo, unsigned hi)
{
    unsigned mask = 0;
    if (lo >= 2U && !obstacle_distance_get(p, lo - 1U) &&
        !obstacle_is_no_return(p, lo - 1U) && exterior_observed(p, lo, lo - 2U))
        mask |= 1U << (lo - 1U);
    if (hi + 2U < OBSTACLE_SCAN_COUNT && !obstacle_distance_get(p, hi + 1U) &&
        !obstacle_is_no_return(p, hi + 1U) && exterior_observed(p, hi, hi + 2U))
        mask |= 1U << (hi + 1U);
    return mask;
}
unsigned obstacle_edge_retry_mask(const uint8_t p[OBSTACLE_PACKED_BYTES], bool bench)
{
    unsigned best = nearest_index(p), lo, hi;
    if (best == OBSTACLE_SCAN_COUNT) return 0;
    surface_span(p, best, &lo, &hi);
    unsigned mask = edge_gaps(p, lo, hi);
    if (bench)
    {
        const int edge[2] = {(int)lo, (int)hi};
        for (int side = 0; side < 2; ++side)
        {
            int step = side ? 1 : -1;
            int miss = edge[side] + step, beyond = miss + step, second = beyond + step;
            if (beyond < 0 || beyond >= (int)OBSTACLE_SCAN_COUNT ||
                obstacle_distance_get(p, miss) || obstacle_is_no_return(p, miss)) continue;
            if (same_surface(p, edge[side], beyond) ||
                (second >= 0 && second < (int)OBSTACLE_SCAN_COUNT &&
                 obstacle_is_no_return(p, beyond) && obstacle_is_no_return(p, second)))
                mask |= 1U << miss;
        }
    }
    return mask;
}
unsigned obstacle_refinement_center(const uint8_t p[OBSTACLE_PACKED_BYTES], bool prefer_left)
{
    unsigned best = nearest_index(p), lo, hi;
    if (best == OBSTACLE_SCAN_COUNT) return 0;
    surface_span(p, best, &lo, &hi);
    /* Refine an unresolved slot first when farther background was measured. */
    unsigned gaps = edge_gaps(p, lo, hi);
    bool right_gap = lo && (gaps & (1U << (lo - 1U)));
    bool left_gap = (gaps & (1U << (hi + 1U))) != 0U;
    if (left_gap && (prefer_left || !right_gap)) return 40U + hi * 10U;
    if (right_gap) return 20U + lo * 10U;
    bool right = lo && (obstacle_is_no_return(p, lo - 1U) || exterior_observed(p, lo, lo - 1U));
    bool left = hi + 1U < OBSTACLE_SCAN_COUNT &&
        (obstacle_is_no_return(p, hi + 1U) || exterior_observed(p, hi, hi + 1U));
    if (left && (prefer_left || !right)) return 35U + hi * 10U;
    return right ? 25U + lo * 10U : 0U;
}
ObstacleProfile obstacle_profile_analyze(const uint8_t p[OBSTACLE_PACKED_BYTES])
{
    ObstacleProfile out = {0};
    unsigned best = nearest_index(p);
    if (best == OBSTACLE_SCAN_COUNT)
    {
        return out;
    }
    out.valid = 1;
    out.closest_cm = obstacle_distance_get(p, best);
    out.closest_angle = 30U + 10U * best;
    /* A side ray is a slant range, not lateral free space. Project it onto the
     * lateral axis before comparing with the robot's width. Round down and take
     * the minimum; an unknown ray makes that side unavailable (zero). */
    unsigned left = 400, right = 400;
    for (unsigned i = 0; i < 3; ++i)
    {
        unsigned r = obstacle_distance_get(p, i), l = obstacle_distance_get(p, 12U - i);
        int32_t sine, cosine;
        fx_sincos_q15((int32_t)((60U - 10U * i) * 100U), &sine, &cosine);
        r = r ? (unsigned)((uint64_t)r * (uint32_t)sine / 32768U) : 400U;
        l = l ? (unsigned)((uint64_t)l * (uint32_t)sine / 32768U) : 400U;
        if (r < right)
        {
            right = r;
        }
        if (l < left)
        {
            left = l;
        }
    }
    out.left_clearance_cm = left;
    out.right_clearance_cm = right;
    unsigned lo, hi;
    /* Slant range rises toward the edges of a flat face. Group by projected
     * forward-depth continuity, with bounded noise tolerance, not radius. */
    surface_span(p, best, &lo, &hi);
    out.boundary_open = lo == 0 || hi == OBSTACLE_SCAN_COUNT - 1U ||
                        !exterior_observed(p, lo, lo - 1U) || !exterior_observed(p, hi, hi + 1U);
    bool right_inferred = lo >= 2U && obstacle_is_no_return(p,lo-1U) && obstacle_is_no_return(p,lo-2U);
    bool left_inferred = hi+2U < OBSTACLE_SCAN_COUNT && obstacle_is_no_return(p,hi+1U) && obstacle_is_no_return(p,hi+2U);
    bool right_edge = lo && (exterior_observed(p,lo,lo-1U) || right_inferred);
    bool left_edge = hi+1U < OBSTACLE_SCAN_COUNT && (exterior_observed(p,hi,hi+1U) || left_inferred);
    out.width_inferred = right_inferred || left_inferred;
    out.apparent_width_available = right_edge && left_edge && hi > lo;
    if (out.width_inferred) out.left_clearance_cm = out.right_clearance_cm = 0;
    /* Sampled lateral span, deliberately NOT physical width: acoustic beam
     * spread and 10-degree angular resolution still require calibration. */
    int32_t minimum = projection(p, lo, false), maximum = minimum;
    for (unsigned i = lo + 1U; i <= hi; ++i)
    {
        int32_t lateral = projection(p, i, false);
        if (lateral < minimum)
        {
            minimum = lateral;
        }
        if (lateral > maximum)
        {
            maximum = lateral;
        }
    }
    unsigned width = (unsigned)((maximum - minimum + 16384) / 32768);
    if (out.apparent_width_available && out.width_inferred)
    {
        int32_t depths[OBSTACLE_SCAN_COUNT];
        unsigned used = 0;
        for (unsigned i = lo; i <= hi; ++i)
        {
            int32_t depth = projection(p,i,true);
            unsigned at = used;
            while (at && depths[at-1U] > depth) { depths[at] = depths[at-1U]; --at; }
            depths[at] = depth;
            ++used;
        }
        int32_t depth = used%2U ? depths[used/2U] : (depths[used/2U-1U]+depths[used/2U])/2;
        int32_t candidate = face_x(depth,(50U+20U*lo)*50U) - face_x(depth,(70U+20U*hi)*50U);
        if (candidate <= 0 || candidate < maximum-minimum) out.apparent_width_available = 0;
        else width = (unsigned)((candidate+16384)/32768);
    }
    out.apparent_width_cm = width > 800U ? 800U : width;
    out.width_valid = 0; /* requires calibration or multi-position validation */
    return out;
}

/* Transient samples pack the 7-bit angle offset and 9-bit range or marker. */
static unsigned sample_angle(uint16_t sample) { return 30U + (sample & 127U); }
static unsigned sample_cm(uint16_t sample) { return (sample >> 7U) <= 400U ? sample >> 7U : 0U; }
static bool sample_no_return(uint16_t sample) { return (sample >> 7U) == OBSTACLE_NO_RETURN; }
static int32_t sample_projection(uint16_t sample, bool forward)
{
    int32_t sine, cosine;
    fx_sincos_q15((int32_t)(sample_angle(sample) * 100U), &sine, &cosine);
    return (int32_t)sample_cm(sample) * (forward ? sine : cosine);
}
static unsigned fine_cm(const uint8_t *p, unsigned index)
{
    unsigned cm = 0;
    for (unsigned bit = 0; bit < 9U; ++bit)
        cm |= ((unsigned)(p[(index * 9U + bit) / 8U] >> ((index * 9U + bit) % 8U)) & 1U) << bit;
    return cm; /* Caller distinguishes distance, typed no-return and invalid. */
}
unsigned obstacle_next_edge_probe(const uint8_t *grid, const uint8_t *extra, unsigned sampled,
                                  bool prefer_left)
{
    unsigned grid_seed = nearest_index(grid);
    if (grid_seed == OBSTACLE_SCAN_COUNT)
    {
        /* With no coarse target, make one check on each side of forward. */
        const unsigned right = 4U, left = 7U; /* 75 and 105 degrees */
        unsigned first = prefer_left ? left : right, second = prefer_left ? right : left;
        if (!(sampled & (1U << first))) return 35U + 10U*first;
        if (!(sampled & (1U << second))) return 35U + 10U*second;
        return 0;
    }
    unsigned grid_lo, grid_hi;
    surface_span(grid, grid_seed, &grid_lo, &grid_hi);
    uint16_t ordered[25];
    unsigned count = 0, seed = 0;
    for (unsigned i = 0; i < OBSTACLE_SCAN_COUNT; ++i)
    {
        if (i == grid_seed) seed = count;
        ordered[count++] = (uint16_t)((fine_cm(grid, i) << 7U) | (10U*i));
        if (i < OBSTACLE_EDGE_PROBE_COUNT && (sampled & (1U << i)))
        {
            unsigned cm = fine_cm(extra, i);
            /* Keep ambiguous probes visited, but use any wider grid evidence. */
            if (cm) ordered[count++] = (uint16_t)((cm << 7U) | (10U*i + 5U));
        }
    }
    int step = prefer_left ? 1 : -1;
    for (unsigned side = 0; side < 2U; ++side, step = -step)
    {
        int inner = (int)seed, outer = inner + step;
        while (outer >= 0 && outer < (int)count)
        {
            int neighbour = outer, beyond = outer + step;
            /* A hit just past one ambiguous observation can guide the next
             * probe. The width estimator still requires exterior evidence. */
            if (!sample_cm(ordered[outer]) && !sample_no_return(ordered[outer]) &&
                beyond >= 0 && beyond < (int)count)
            {
                int gap_deg = (int)sample_angle(ordered[beyond]) - (int)sample_angle(ordered[inner]);
                if (gap_deg >= -15 && gap_deg <= 15) neighbour = beyond;
            }
            if (!sample_cm(ordered[neighbour])) break;
            int32_t a = sample_projection(ordered[inner], true), b = sample_projection(ordered[neighbour], true);
            int32_t gap = a > b ? a - b : b - a;
            if (gap > depth_tolerance(a, b)) break;
            inner = neighbour;
            outer = inner + step;
        }
        bool at_limit = outer < 0 || outer >= (int)count;
        if (at_limit || (step < 0 ? grid_lo == 0U : grid_hi + 1U == OBSTACLE_SCAN_COUNT))
        {
            /* Look just inside the travel limit even if the coarse foreground
             * fills the sweep on this side. The endpoint is still evidence. */
            unsigned near = step < 0 ? 0U : OBSTACLE_EDGE_PROBE_COUNT - 1U;
            unsigned next = (unsigned)((int)near - step);
            if (!(sampled & (1U << near))) return 35U + 10U*near;
            if (!(sampled & (1U << next))) return 35U + 10U*next;
            if (at_limit) continue;
        }
        int32_t depth = sample_projection(ordered[inner], true);
        int farther = outer + step;
        bool supported = sample_projection(ordered[outer], true) - depth > depth_tolerance(depth, depth);
        if (sample_no_return(ordered[outer]) && farther >= 0 && farther < (int)count)
        {
            /* One clean midpoint can sit inside an existing measured bracket. */
            supported = sample_no_return(ordered[farther]) ||
                (sample_angle(ordered[outer]) % 10U &&
                 sample_projection(ordered[farther], true) - depth > depth_tolerance(depth, depth));
        }
        int hit_slot = (int)((sample_angle(ordered[inner]) - 30U)/5U);
        /* Tighten even a supported coarse edge. When a grid slot is unknown,
         * look for the first actual exterior observation beyond it. */
        for (int i = outer; i >= 0 && i < (int)count; i += step)
        {
            if (!sample_cm(ordered[i]) && !sample_no_return(ordered[i])) continue;
            if (!sample_no_return(ordered[i]) &&
                sample_projection(ordered[i], true) - depth <= depth_tolerance(depth, depth))
                break;
            int end = (int)((sample_angle(ordered[i]) - 30U)/5U);
            int best = -1, best_delta = 25;
            for (int slot = hit_slot + step; slot != end; slot += step)
            {
                int delta = 2 * slot - hit_slot - end;
                if (delta < 0) delta = -delta;
                if ((slot & 1) && !(sampled & (1U << (slot/2))) && delta < best_delta)
                {
                    best = slot;
                    best_delta = delta;
                }
            }
            if (best >= 0) return 30U + 5U*(unsigned)best;
            break;
        }
        if (supported) continue;
        for (int slot = hit_slot + step;
             slot > 0 && slot < 24; slot += step)
            if ((slot & 1) && !(sampled & (1U << (slot/2)))) return 30U + 5U*(unsigned)slot;
    }
    return 0;
}
static int32_t face_x(int32_t depth_q15, unsigned angle_cd)
{
    int32_t sine, cosine;
    fx_sincos_q15((int32_t)angle_cd, &sine, &cosine);
    return sine ? (int32_t)((int64_t)depth_q15 * cosine / sine) : 0;
}
static bool grid_gap(uint16_t a, uint16_t b)
{
    return (sample_angle(a) / 10U + 1U) * 10U < sample_angle(b);
}
ObstacleProfile obstacle_targeted_profile(const uint8_t coarse[OBSTACLE_PACKED_BYTES],
                                         const uint8_t fine[6], unsigned start, bool refined)
{
    ObstacleProfile out = {0};
    if (!coarse || !fine) return out;
    /* Keep the coarse seed stable when the supplementary rays are added. */
    uint8_t initial[OBSTACLE_PACKED_BYTES] = {0};
    for (unsigned i = 0; i < OBSTACLE_SCAN_COUNT; i += 3U)
        (void)obstacle_distance_set(initial, i, obstacle_distance_get(coarse, i));
    ObstacleProfile before = obstacle_profile_analyze(initial);
    out.closest_cm = before.closest_cm;
    out.closest_angle = before.closest_angle;
    out.valid = before.valid;
    out.boundary_open = 1;
    if (start < 30U || start > 130U || (fine[5] & 0xe0U)) return out;
    uint16_t samples[OBSTACLE_SCAN_COUNT + 5U];
    unsigned count = 0;
    for (unsigned i = 0; i < OBSTACLE_SCAN_COUNT; i += refined ? 1U : 3U)
        samples[count++] = (uint16_t)(((obstacle_is_no_return(coarse, i) ? OBSTACLE_NO_RETURN :
                                      obstacle_distance_get(coarse, i)) << 7U) | (i * 10U));
    unsigned center = before.valid ? before.closest_angle : start + 10U;
    unsigned nearest = 0, nearest_angle = center, valid_fine = 0;
    for (unsigned i = 0; i < 5U; ++i)
    {
        unsigned cm = fine_cm(fine, i), angle = start + i * 5U;
        unsigned delta = angle > center ? angle - center : center - angle;
        unsigned previous_delta = nearest_angle > center ? nearest_angle - center : center - nearest_angle;
        if (cm && cm <= 400U)
        {
            ++valid_fine;
            if (!nearest || cm < nearest || (cm == nearest && delta < previous_delta))
            {
                nearest = cm;
                nearest_angle = angle;
            }
        }
        unsigned at = 0;
        while (at < count && sample_angle(samples[at]) < angle) ++at;
        if (at == count || sample_angle(samples[at]) != angle)
        {
            for (unsigned j = count; j > at; --j) samples[j] = samples[j-1U];
            ++count;
        }
        samples[at] = (uint16_t)((cm << 7U) | (angle - 30U));
    }
    if (!nearest) return out; /* Coarse fallback location, no claimed width. */
    out.closest_cm = nearest;
    out.closest_angle = nearest_angle;
    out.valid = 1;
    if (valid_fine < 2U) return out;
    unsigned seed = 0;
    while (seed < count && sample_angle(samples[seed]) != nearest_angle) ++seed;
    if (seed == count) return out;
    int32_t reference = sample_projection(samples[seed], true);
    int32_t tolerance = depth_tolerance(reference, reference);
    unsigned lo = seed, hi = seed;
    while (lo && sample_cm(samples[lo-1U]))
    {
        int32_t difference = sample_projection(samples[lo-1U], true) - reference;
        if (difference < -tolerance || difference > tolerance) break;
        --lo;
    }
    while (hi + 1U < count && sample_cm(samples[hi+1U]))
    {
        int32_t difference = sample_projection(samples[hi+1U], true) - reference;
        if (difference < -tolerance || difference > tolerance) break;
        ++hi;
    }
    if (lo == hi || lo == 0 || hi + 1U == count) return out;
    unsigned group_fine = 0;
    for (unsigned i = 0; i < 5U; ++i)
        if (fine_cm(fine, i) && fine_cm(fine,i) <= 400U && start+i*5U >= sample_angle(samples[lo]) &&
            start+i*5U <= sample_angle(samples[hi])) ++group_fine;
    if (group_fine < 2U) return out;
    int32_t right_depth = sample_projection(samples[lo], true);
    int32_t left_depth = sample_projection(samples[hi], true);
    bool right_inferred = lo >= 2U && sample_no_return(samples[lo-1U]) && sample_no_return(samples[lo-2U]);
    bool left_inferred = hi+2U < count && sample_no_return(samples[hi+1U]) && sample_no_return(samples[hi+2U]);
    bool right_edge = right_inferred || (sample_cm(samples[lo-1U]) &&
        sample_projection(samples[lo-1U],true)-right_depth > depth_tolerance(right_depth,right_depth));
    bool left_edge = left_inferred || (sample_cm(samples[hi+1U]) &&
        sample_projection(samples[hi+1U],true)-left_depth > depth_tolerance(left_depth,left_depth));
    if (!right_edge || !left_edge)
    {
        /* An unknown immediately adjacent to the foreground stays unknown.
         * Probe only if an unsampled grid angle can supply missing evidence. */
        bool right_gap = grid_gap(samples[lo-1U], samples[lo]) ||
            (lo >= 2U && sample_no_return(samples[lo-1U]) && grid_gap(samples[lo-2U], samples[lo-1U]));
        bool left_gap = grid_gap(samples[hi], samples[hi+1U]) ||
            (hi+2U < count && sample_no_return(samples[hi+1U]) && grid_gap(samples[hi+1U], samples[hi+2U]));
        out.refine_edges = !refined && (right_edge || right_gap) && (left_edge || left_gap);
        return out;
    }
    int32_t depths[OBSTACLE_SCAN_COUNT + 5U], minimum = INT32_MAX, maximum = INT32_MIN;
    unsigned used = 0;
    for (unsigned i = lo; i <= hi; ++i)
    {
        int32_t depth = sample_projection(samples[i], true);
        unsigned at = used;
        while (at && depths[at-1U] > depth) { depths[at] = depths[at-1U]; --at; }
        depths[at] = depth;
        ++used;
        int32_t x = sample_projection(samples[i], false);
        if (x < minimum) minimum = x;
        if (x > maximum) maximum = x;
    }
    int32_t depth = used % 2U ? depths[used/2U] : (depths[used/2U-1U] + depths[used/2U])/2;
    unsigned right_mid_cd = (sample_angle(samples[lo-1U]) + sample_angle(samples[lo])) * 50U;
    unsigned left_mid_cd = (sample_angle(samples[hi]) + sample_angle(samples[hi+1U])) * 50U;
    int32_t width_q15 = face_x(depth, right_mid_cd) - face_x(depth, left_mid_cd);
    int32_t outer_q15 = face_x(depth, sample_angle(samples[lo-1U])*100U) - face_x(depth, sample_angle(samples[hi+1U])*100U);
    if (width_q15 < maximum - minimum || width_q15 > outer_q15 || width_q15 <= 0) return out;
    unsigned width = (unsigned)((width_q15 + 16384) / 32768);
    if (!width || width > 800U) return out;
    out.apparent_width_cm = width;
    out.apparent_width_available = 1;
    out.width_inferred = right_inferred || left_inferred;
    out.boundary_open = out.width_inferred; /* No-return estimates never validate navigation. */
    /* Side clearance/profile navigation validity and physical width remain
     * unavailable: this is one stopped acoustic group, not a full free-space map. */
    return out;
}
