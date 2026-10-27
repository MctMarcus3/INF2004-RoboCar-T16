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
    return cm;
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
    while (lo && obstacle_distance_get(p, lo - 1U) &&
           obstacle_distance_get(p, lo - 1U) <= out.closest_cm + 6U)
    {
        --lo;
    }
    while (hi + 1U < OBSTACLE_SCAN_COUNT && obstacle_distance_get(p, hi + 1U) &&
           obstacle_distance_get(p, hi + 1U) <= out.closest_cm + 6U)
    {
        ++hi;
    }
    out.boundary_open = lo == 0 || hi == OBSTACLE_SCAN_COUNT - 1U ||
                        !obstacle_distance_get(p, lo - 1U) || !obstacle_distance_get(p, hi + 1U);
    out.apparent_width_available = !out.boundary_open && hi > lo;
    /* Apparent chord, deliberately NOT physical width: acoustic beam spread
     * already made the 7 cm test face appear wider than the 19 cm face. */
    int32_t sine, cosine;
    fx_sincos_q15((int32_t)((hi - lo) * 500U), &sine, &cosine);
    unsigned width = (unsigned)(((int64_t)2 * out.closest_cm * sine + 16384) / 32768);
    out.apparent_width_cm = width > 800U ? 800U : width;
    out.width_valid = 0; /* requires calibration or multi-position validation */
    return out;
}
