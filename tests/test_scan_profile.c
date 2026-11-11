/* Stopped-scan statistics, sequencing and profile (scan_profile.c).
 * Built twice: with the head travel estimated for this car (width can never
 * be resolved), and as test_scan_profile_wide with a hypothetical head that
 * reaches 60 degrees each way, to exercise the width upper bound. */
#include "scan_profile.h"
#include "bypass_config.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NR SCAN_RAW_NO_RETURN
static ScanBatch five(unsigned a, unsigned b, unsigned c, unsigned d, unsigned e)
{
    const uint16_t raw[5] = {(uint16_t)a, (uint16_t)b, (uint16_t)c, (uint16_t)d, (uint16_t)e};
    return scan_batch(raw, 5);
}
static unsigned peek(unsigned a, unsigned b, unsigned c, unsigned d, unsigned e, unsigned limit)
{
    const uint16_t raw[5] = {(uint16_t)a, (uint16_t)b, (uint16_t)c, (uint16_t)d, (uint16_t)e};
    return scan_peek_classify(raw, 5, limit, NULL);
}
/* World for the sequencing tests: one batch per commanded bearing. */
typedef ScanBatch (*World)(unsigned deg, unsigned visit);
static unsigned order[64], visits[SCAN_BEARING_COUNT];
static unsigned run_scan(World world, ScanBatch set[SCAN_BEARING_COUNT])
{
    unsigned count = 0, deg;
    bool fine, saw_fine = false;
    memset(set, 0, sizeof(ScanBatch) * SCAN_BEARING_COUNT);
    memset(visits, 0, sizeof(visits));
    while ((deg = scan_next_bearing(set, &fine)) != 0U)
    {
        assert(count < 64U); /* the sequence always ends */
        assert(deg >= 30U && deg <= 150U && deg % 5U == 0U);
        assert(fine || !saw_fine); /* coarse first, then fine */
        saw_fine = saw_fine || fine;
        assert(fine == !(count < 5U));
        unsigned index = (deg - 30U) / 5U;
        assert(visits[index] < 2U); /* at most one retry per bearing */
        scan_store(set, deg, world(deg, visits[index]++));
        order[count++] = deg;
    }
    return count;
}
static bool sampled(const ScanBatch *set, unsigned deg)
{
    return set[(deg - 30U) / 5U].sampled;
}
static ScanBatch nothing(unsigned deg, unsigned visit)
{
    (void)deg;
    (void)visit;
    return five(NR, NR, NR, NR, NR);
}
/* A flat box face 22 cm ahead: its mirror echo is heard from commanded 60 to
 * 130 whatever the box width; quiet beyond. */
static ScanBatch box(unsigned deg, unsigned visit)
{
    (void)visit;
    return deg >= 60U && deg <= 130U ? five(22, 22, 23, 22, 22) : five(NR, NR, NR, NR, NR);
}
/* Same echo, but everything left of it returns faults (unobserved). */
static ScanBatch box_left_faulty(unsigned deg, unsigned visit)
{
    (void)visit;
    return deg > 130U ? five(0, 0, NR, 0, 0) : box(deg, 0);
}
/* Same echo plus a second object 35 cm away on the left. */
static ScanBatch box_and_neighbour(unsigned deg, unsigned visit)
{
    (void)visit;
    return deg >= 145U ? five(35, 35, 36, 35, 35) : deg >= 60U && deg <= 120U ? five(22, 22, 22, 22, 22)
                                                                              : five(NR, NR, NR, NR, NR);
}
/* The echo fills the whole sweep (a wall, or simply the beam). */
static ScanBatch wall(unsigned deg, unsigned visit)
{
    (void)deg;
    (void)visit;
    return five(30, 30, 31, 30, 30);
}
/* Unstable: the first batch at 90 is garbage, the retry is good. */
static ScanBatch flaky(unsigned deg, unsigned visit)
{
    if (deg == 90U && !visit) return five(0, 22, NR, 0, 0);
    return box(deg, visit);
}
/* Far background beyond the echo on the right, quiet on the left. */
static ScanBatch box_with_background(unsigned deg, unsigned visit)
{
    (void)visit;
    return deg < 60U ? five(120, 121, 120, 120, 119) : box(deg, 0);
}
/* Only low-confidence echoes. */
static ScanBatch weak(unsigned deg, unsigned visit)
{
    (void)visit;
    return deg >= 80U && deg <= 100U ? five(25, NR, 26, NR, 25) : five(NR, NR, NR, NR, NR);
}

int main(void)
{
    ScanBatch b, set[SCAN_BEARING_COUNT];
    ScanProfile p;
    unsigned nearest = 0;
    /* ---- one settled batch ---- */
    b = five(22, 23, 22, 22, 21);
    assert(b.quality == SCAN_Q_ECHO && b.median_cm == 22U && b.min_cm == 21U && b.max_cm == 23U && b.valid == 5U);
    b = five(22, NR, 22, NR, 23); /* echoes mixed with misses: usable, not confident */
    assert(b.quality == SCAN_Q_ECHO_LOW && b.median_cm == 22U && b.no_return == 2U);
    b = five(22, 40, 23, 61, 22); /* echoes that disagree */
    assert(b.quality == SCAN_Q_ECHO_LOW && b.median_cm == 23U);
    b = five(NR, NR, NR, NR, NR);
    assert(b.quality == SCAN_Q_NO_RETURN && !b.median_cm && b.no_return == 5U);
    b = five(NR, NR, 0, NR, NR); /* one malformed pulse: not a confirmed no-return */
    assert(b.quality == SCAN_Q_UNKNOWN);
    b = five(22, NR, NR, 23, NR); /* two echoes are not a measurement */
    assert(b.quality == SCAN_Q_UNKNOWN && !b.median_cm);
    b = five(0, 0, 0, 0, 0);
    assert(b.quality == SCAN_Q_UNKNOWN && !b.valid);
    {
        const uint16_t early[3] = {30, 31, 30}, quiet[3] = {NR, NR, NR};
        b = scan_batch(early, 3); /* early end after three agreeing echoes */
        assert(b.quality == SCAN_Q_ECHO && b.median_cm == 30U && b.pings == 3U);
        b = scan_batch(quiet, 3); /* three quiet pings are not a full batch */
        assert(b.quality == SCAN_Q_UNKNOWN);
    }
    /* ---- a look along a lane ---- */
    assert(peek(12, 12, 13, 12, 12, 30) == PEEK_BLOCKED);
    assert(peek(12, NR, 12, 12, 12, 30) == PEEK_BLOCKED);  /* one missing echo in front of an obstacle */
    assert(peek(12, NR, NR, 13, NR, 30) == PEEK_BLOCKED);  /* two echoes inside the lane are enough */
    assert(peek(12, NR, NR, NR, NR, 30) == PEEK_UNKNOWN);  /* a single echo is not dismissed as noise */
    assert(peek(NR, NR, NR, NR, NR, 30) == PEEK_CLEAR);
    assert(peek(NR, 0, NR, NR, NR, 30) == PEEK_CLEAR);     /* one fault among four clean no-returns */
    assert(peek(NR, 0, NR, 0, NR, 30) == PEEK_UNKNOWN);    /* two faults: not enough evidence */
    assert(peek(180, 181, NR, 180, 180, 30) == PEEK_CLEAR); /* far wall beyond the lane */
    assert(peek(31, 31, 31, 31, 31, 30) == PEEK_CLEAR && peek(30, 30, 31, 31, 31, 30) == PEEK_BLOCKED);
    {
        const uint16_t three[3] = {NR, NR, NR}, raw[5] = {40, NR, 25, 0, 90};
        assert(scan_peek_classify(three, 3, 30, NULL) == PEEK_UNKNOWN); /* a short batch never proves clearance */
        assert(scan_peek_classify(NULL, 5, 30, NULL) == PEEK_UNKNOWN);
        (void)scan_peek_classify(raw, 5, 30, &nearest);
        assert(nearest == 25U);
    }
    /* ---- head angle label ---- */
    assert(scan_head_physical_cd(90) == 0);
    assert(scan_head_physical_cd(150) == AVOID_HEAD_LEFT_PHYS_DEG * 100);
    assert(scan_head_physical_cd(30) == -AVOID_HEAD_RIGHT_PHYS_DEG * 100);
    assert(scan_head_physical_cd(120) == AVOID_HEAD_LEFT_PHYS_DEG * 50);
    /* ---- sequencing ---- */
    unsigned count = run_scan(nothing, set);
    assert(count == 5U && order[0] == 30U && order[1] == 60U && order[2] == 90U && order[3] == 120U && order[4] == 150U);
    p = scan_profile_build(set);
    assert(!p.valid && !p.confidence && p.left == SCAN_SIDE_UNOBSERVED && p.right == SCAN_SIDE_UNOBSERVED);
    count = run_scan(box, set);
    /* Coarse, then the whole 10 degree grid next to the echo, then 5 degree
     * points at the nearest return and at both drop-outs. */
    for (unsigned deg = 30U; deg <= 150U; deg += 10U) assert(sampled(set, deg));
    assert(sampled(set, 85) && sampled(set, 95) && sampled(set, 55) && sampled(set, 135));
    assert(!sampled(set, 35) && !sampled(set, 75) && !sampled(set, 145));
    assert(count == 17U);
    p = scan_profile_build(set);
    assert(p.valid && p.closest_cm == 22U && p.closest_deg >= 90U && p.closest_deg <= 100U);
    assert(p.span_lo_deg == 60U && p.span_hi_deg == 130U);
    assert(p.left == SCAN_SIDE_QUIET && p.right == SCAN_SIDE_QUIET && p.confidence == 3U);
#ifndef WIDE_HEAD
    /* On this car both drop-outs lie inside the beam (19 / 28 degrees of head
     * travel against a 22 degree beam): the width stays unresolved, for any box. */
    assert(p.width_state == SCAN_WIDTH_UNRESOLVED && !p.width_max_mm);
#else
    /* Hypothetical head reaching 60 degrees: drop-outs at commanded 55 and
     * 135 are 35 and 45 degrees out, beyond the 15 + 5 degree beam limit, so
     * width <= 220 x (tan 45 + tan 35) = 374 mm. An upper bound, not a width. */
    assert(p.width_state == SCAN_WIDTH_UPPER_BOUND && abs((int)p.width_max_mm - 374) <= 6);
#endif
    /* One side unobserved (faults): explicit, never treated as clear. */
    (void)run_scan(box_left_faulty, set);
    p = scan_profile_build(set);
    assert(p.valid && p.left == SCAN_SIDE_UNOBSERVED && p.right == SCAN_SIDE_QUIET);
    assert(p.confidence == 2U && p.width_state == SCAN_WIDTH_UNRESOLVED);
    for (unsigned deg = 135U; deg <= 150U; deg += 5U)
        if (sampled(set, deg)) assert(set[(deg - 30U) / 5U].retried); /* each unknown bearing got one retry */
    /* A second object close on the left. */
    (void)run_scan(box_and_neighbour, set);
    p = scan_profile_build(set);
    assert(p.valid && p.left == SCAN_SIDE_BLOCKED && p.left_cm == 35U && p.right == SCAN_SIDE_QUIET);
    /* Echo to both travel limits: nothing is known about either side. */
    (void)run_scan(wall, set);
    p = scan_profile_build(set);
    assert(p.valid && p.closest_cm == 30U && p.left == SCAN_SIDE_FACE_TO_LIMIT && p.right == SCAN_SIDE_FACE_TO_LIMIT);
    assert(p.width_state == SCAN_WIDTH_UNRESOLVED && p.span_lo_deg == 30U && p.span_hi_deg == 150U);
    /* A garbage batch is retried once and the better batch kept. */
    (void)run_scan(flaky, set);
    assert(set[(90U - 30U) / 5U].retried && set[(90U - 30U) / 5U].quality == SCAN_Q_ECHO);
    p = scan_profile_build(set);
    assert(p.valid && p.closest_cm == 22U);
    /* Far background on one side is measured free space along that bearing. */
    (void)run_scan(box_with_background, set);
    p = scan_profile_build(set);
    assert(p.right == SCAN_SIDE_FAR && p.right_cm >= 119U && p.left == SCAN_SIDE_QUIET);
    /* Only weak echoes: an obstacle is reported, with low confidence. */
    (void)run_scan(weak, set);
    p = scan_profile_build(set);
    assert(p.valid && p.closest_cm == 25U && p.confidence == 1U);
    /* scan_store ignores bearings that are not on the grid. */
    memset(set, 0, sizeof(set));
    scan_store(set, 29, five(20, 20, 20, 20, 20));
    scan_store(set, 151, five(20, 20, 20, 20, 20));
    scan_store(set, 92, five(20, 20, 20, 20, 20));
    for (unsigned i = 0; i < SCAN_BEARING_COUNT; ++i) assert(!set[i].sampled);
#ifndef WIDE_HEAD
    puts("Scan profile: batch confidence, lane looks (an isolated miss is never clearance), coarse-then-fine "
         "sequencing with one retry, side evidence, and width unresolved on this head passed.");
#else
    puts("Scan profile (hypothetical 60 degree head): width upper bound from drop-outs outside the beam passed.");
#endif
    return 0;
}
