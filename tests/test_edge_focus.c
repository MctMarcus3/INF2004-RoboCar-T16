#include "obstacle_profile.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void load(uint8_t *packed, const unsigned *values, unsigned mask)
{
    memset(packed, 0, OBSTACLE_PACKED_BYTES);
    for (unsigned i = 0; i < OBSTACLE_SCAN_COUNT; ++i)
    {
        assert(obstacle_distance_set(packed, i, values[i]));
        if (mask & (1U << i)) assert(obstacle_no_return_set(packed, i));
    }
}
int main(void)
{
    uint8_t p[OBSTACLE_PACKED_BYTES];
    /* Recorded restricted scans: both transitions are 90..100, while the
     * nearest-return windows were 120..140 and 50..70 respectively. */
    const unsigned right[] = {0,0,0,0,0,0,0,50,49,48,47,47,48};
    const unsigned left[] = {46,46,46,46,47,48,49,0,0,0,0,88,89};
    load(p, right, 127U);
    assert(obstacle_refinement_center(p, false) == 95U);
    assert(obstacle_refinement_center(p, true) == 95U);
    assert(!obstacle_profile_analyze(p).apparent_width_available);
    load(p, left, 896U);
    assert(obstacle_refinement_center(p, false) == 95U);
    assert(obstacle_refinement_center(p, true) == 95U);
    assert(!obstacle_profile_analyze(p).apparent_width_available);
    const unsigned bounded[] = {150,150,150,150,50,50,50,50,50,150,150,150,150};
    load(p, bounded, 0);
    assert(obstacle_refinement_center(p, false) == 65U);
    assert(obstacle_refinement_center(p, true) == 115U);
    const unsigned uniform[] = {52,51,51,51,50,50,50,50,50,51,51,51,52};
    load(p, uniform, 0);
    assert(!obstacle_refinement_center(p, false));
    assert(!obstacle_refinement_center(p, true));
    load(p, right, 0); /* Invalid/fault zeros do not become sampling hints. */
    assert(!obstacle_refinement_center(p, false));
    memset(p, 0, sizeof(p));
    assert(!obstacle_refinement_center(p, false));
    assert(!obstacle_refinement_center(NULL, false));
    puts("Edge focus: recorded right/left transitions, preferred bounded edge, no invented edges from uniform/fault/empty profiles passed.");
}
