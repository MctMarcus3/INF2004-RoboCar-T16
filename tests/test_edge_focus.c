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
    unsigned gaps[OBSTACLE_SCAN_COUNT];
    memcpy(gaps, bounded, sizeof(gaps));
    gaps[3] = 0; /* 60° missed, with foreground at 70° and measured background at 50°. */
    load(p, gaps, 0);
    assert(obstacle_refinement_center(p, true) == 60U);
    assert(!obstacle_profile_analyze(p).apparent_width_available);
    gaps[9] = 0;
    load(p, gaps, 0);
    assert(obstacle_refinement_center(p, false) == 60U);
    assert(obstacle_refinement_center(p, true) == 120U);
    gaps[2] = 0; /* Two missed bearings cannot supply a narrow retry hint. */
    load(p, gaps, 0);
    assert(obstacle_refinement_center(p, false) == 120U);
    const unsigned uniform[] = {52,51,51,51,50,50,50,50,50,51,51,51,52};
    load(p, uniform, 0);
    assert(!obstacle_refinement_center(p, false));
    assert(!obstacle_refinement_center(p, true));
    load(p, right, 0); /* Invalid/fault zeros do not become sampling hints. */
    assert(!obstacle_refinement_center(p, false));
    memset(p, 0, sizeof(p));
    assert(!obstacle_refinement_center(p, false));
    assert(!obstacle_refinement_center(NULL, false));
    /* Two unresolved edges after the fine window. Search outward on each
     * side, and stop as soon as both have a real measured transition. */
    unsigned scene[] = {200,200,200,200,0,81,80,81,0,200,200,200,200};
    uint8_t extra[OBSTACLE_PACKED_BYTES] = {0};
    load(p, scene, 0);
    assert(obstacle_next_edge_probe(p, extra, 0, false) == 75U);
    assert(obstacle_next_edge_probe(p, extra, 0, true) == 105U);
    assert(obstacle_distance_set(extra, 4, 200));
    assert(obstacle_next_edge_probe(p, extra, 1U << 4, true) == 105U);
    assert(obstacle_distance_set(extra, 7, 200));
    assert(!obstacle_next_edge_probe(p, extra, (1U << 4) | (1U << 7), false));
    memset(extra, 0, sizeof(extra));
    assert(!obstacle_next_edge_probe(p, extra, 4095U, false)); /* exhausted, no fake boundary */
    load(p, bounded, 0);
    assert(obstacle_next_edge_probe(p, extra, 0, false) == 65U);
    assert(obstacle_next_edge_probe(p, extra, 1U << 3, true) == 115U);
    assert(!obstacle_next_edge_probe(p, extra, (1U << 3) | (1U << 8), false));
    const unsigned open_face[] = {0,0,0,0,0,21,20,21,0,0,0,0,0};
    load(p, open_face, (1U << 1) | (1U << 11));
    assert(obstacle_next_edge_probe(p, extra, 0, false) == 65U);
    assert(obstacle_distance_set(extra, 3, 22U)); /* measured hit at the next bracket midpoint */
    assert(obstacle_next_edge_probe(p, extra, 1U << 3, false) == 55U);

    /* Nearby returns fill one end of the sweep. Probe inside that limit
     * even if the first result would break up the coarse foreground group. */
    const unsigned at_right_limit[] = {12,12,12,12,12,12,12,12,12,12,12,84,84};
    memset(extra, 0, sizeof(extra));
    load(p, at_right_limit, 0);
    assert(obstacle_next_edge_probe(p, extra, 0, false) == 35U);
    assert(obstacle_distance_set(extra, 0, 84U));
    assert(obstacle_next_edge_probe(p, extra, 1U << 0, true) == 135U);
    assert(obstacle_distance_set(extra, 10, 84U));
    assert(obstacle_next_edge_probe(p, extra, (1U << 0) | (1U << 10), false) == 45U);
    const unsigned at_both_limits[] = {12,12,12,12,12,12,12,12,12,12,12,12,12};
    load(p, at_both_limits, 0);
    assert(obstacle_next_edge_probe(p, extra, 0, true) == 145U);
    assert(obstacle_next_edge_probe(p, extra, 1U << 11, true) == 135U);
    memset(p, 0, sizeof(p));
    assert(obstacle_next_edge_probe(p, extra, 0, false) == 75U);
    assert(obstacle_next_edge_probe(p, extra, 1U << 4, true) == 105U);
    assert(!obstacle_next_edge_probe(p, extra, (1U << 4) | (1U << 7), false));
    puts("Edge focus: recorded right/left transitions, preferred bounded edge, no invented edges from uniform/fault/empty profiles passed.");
}
