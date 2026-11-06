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
bool obstacle_is_no_return(const uint8_t *p, unsigned index)
{
    if (!p || index >= OBSTACLE_SCAN_COUNT) return false;
    unsigned value = 0;
    for (unsigned bit = 0; bit < 9U; ++bit)
        value |= ((unsigned)(p[(index*9U+bit)/8U] >> ((index*9U+bit)%8U)) & 1U) << bit;
    return value == OBSTACLE_NO_RETURN;
}
bool obstacle_no_return_set(uint8_t *p, unsigned index)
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
unsigned obstacle_refinement_center(const uint8_t p[OBSTACLE_PACKED_BYTES], bool prefer_left)
{
    if (!p) return 0;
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
    if (best == OBSTACLE_SCAN_COUNT) return 0;
    unsigned lo = best, hi = best;
    while (lo && same_surface(p, lo, lo - 1U)) --lo;
    while (hi + 1U < OBSTACLE_SCAN_COUNT && same_surface(p, hi, hi + 1U)) ++hi;
    bool right = lo && (obstacle_is_no_return(p, lo - 1U) || exterior_observed(p, lo, lo - 1U));
    bool left = hi + 1U < OBSTACLE_SCAN_COUNT &&
        (obstacle_is_no_return(p, hi + 1U) || exterior_observed(p, hi, hi + 1U));
    if (left && (prefer_left || !right)) return 35U + hi * 10U;
    return right ? 25U + lo * 10U : 0U;
}
ObstacleProfile obstacle_profile_analyze(const uint8_t p[OBSTACLE_PACKED_BYTES])
{
    ObstacleProfile out = {0};
    unsigned best = OBSTACLE_SCAN_COUNT;
    for (unsigned i = 0; i < OBSTACLE_SCAN_COUNT; ++i)
    {
        unsigned cm = obstacle_distance_get(p, i);
        unsigned center_distance = i > 6U ? i - 6U : 6U - i;
        unsigned best_distance = best > 6U ? best - 6U : 6U - best;
        if (cm && (!out.closest_cm || cm < out.closest_cm ||
                   (cm == out.closest_cm && center_distance < best_distance)))
        {
            out.closest_cm = cm;
            best = i;
        }
    }
    if (best == OBSTACLE_SCAN_COUNT)
    {
        return out;
    }
    out.valid = 1;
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
        r = (unsigned)((uint64_t)r * (uint32_t)sine / 32768U);
        l = (unsigned)((uint64_t)l * (uint32_t)sine / 32768U);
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
    unsigned lo = best, hi = best;
    /* Slant range rises toward the edges of a flat face. Group by projected
     * forward-depth continuity, with bounded noise tolerance, not radius. */
    while (lo && same_surface(p, lo, lo - 1U))
    {
        --lo;
    }
    while (hi + 1U < OBSTACLE_SCAN_COUNT && same_surface(p, hi, hi + 1U))
    {
        ++hi;
    }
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

/* Ten transient observations at most: angle offset 0..120 in 7 bits and
 * range 0..400 in 9 bits. This is arithmetic workspace, not retained state. */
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
static int32_t face_x(int32_t depth_q15, unsigned angle_cd)
{
    int32_t sine, cosine;
    fx_sincos_q15((int32_t)angle_cd, &sine, &cosine);
    return sine ? (int32_t)((int64_t)depth_q15 * cosine / sine) : 0;
}
ObstacleProfile obstacle_targeted_profile(const uint8_t coarse[OBSTACLE_PACKED_BYTES],
                                         const uint8_t fine[6], unsigned start)
{
    ObstacleProfile out = {0};
    if (!coarse || !fine) return out;
    ObstacleProfile before = obstacle_profile_analyze(coarse);
    out.closest_cm = before.closest_cm;
    out.closest_angle = before.closest_angle;
    out.valid = before.valid;
    out.boundary_open = 1;
    if (start < 30U || start > 130U || (fine[5] & 0xe0U)) return out;
    uint16_t samples[10];
    unsigned count = 5U;
    for (unsigned i = 0; i < 5U; ++i)
        samples[i] = (uint16_t)(((obstacle_is_no_return(coarse,i*3U) ? OBSTACLE_NO_RETURN :
                                obstacle_distance_get(coarse,i*3U)) << 7U) | (i*30U));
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
    if (!right_edge || !left_edge) return out;
    int32_t depths[10], minimum = INT32_MAX, maximum = INT32_MIN;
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
