#include "obstacle_profile.h"
#include "fixed_math.h"
#include <string.h>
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
    /* The packed field has 9 bits, but 401..511 are reserved, not distances.
     * Reject malformed shared/profile input instead of projecting a phantom
     * farther return that could falsely close an obstacle boundary. */
    return cm <= 400U ? cm : 0U;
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
    out.apparent_width_available = !out.boundary_open && hi > lo;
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
    out.apparent_width_cm = width > 800U ? 800U : width;
    out.width_valid = 0; /* requires calibration or multi-position validation */
    return out;
}
