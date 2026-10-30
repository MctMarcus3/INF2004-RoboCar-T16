/* V6 regressions: synthetic 10 ms encoder + IMU samples.
 * This does not claim ground-truth hump detection from sparse serial logs. */
#include "buddy4_hump_candidate.h"
#include <assert.h>
#include <stdio.h>

static b4_cross_tracker_t t;
static b4_cross_config_t cfg;
static imu_odometry_t o;
static uint64_t now;
static void reset(void)
{
    b4_cross_init(&t);
    cfg = b4_cross_default_config();
    o = (imu_odometry_t){0};
    o.valid = 1;
    o.left_counts_per_metre = o.right_counts_per_metre = 1000;
    now = 0;
}
static void tick(int pitch, int roll, int dl, int dr)
{
    now += 10000;
    o.timestamp_us = now;
    o.left_count += (uint32_t)dl;
    o.right_count += (uint32_t)dr;
    b4_cross_step(&t, &cfg, pitch, roll, 0, 0, now, true, &o);
}
static void n(int pitch, int roll, int dl, int dr, int count)
{
    for (int i = 0; i < count; ++i) tick(pitch, roll, dl, dr);
}
static void flat(void) { n(0, 0, 0, 0, 160); }

static void backtrack_splits_reposition(void)
{
    reset();
    /* First crossing ends after stop. */
    n(1200, 0, 1, 1, 35); flat();
    assert(t.travel_candidates == 1);
    /* During hand-reset the wheels turn backwards while the chassis tips.
       V5 could hold tracking and merge the following new push. */
    n(0, 1200, -1, -1, 24);
    assert(t.unconfirmed_candidates == 1 && t.reverse_aborts == 1);
    assert(t.last_path_reason == B4_HUMP_PATH_REPOSITIONING);
    assert(t.phase == B4_CROSS_REPOSITIONING);
    n(0, 1200, 0, 0, 100);
    assert(t.phase == B4_CROSS_REPOSITIONING); /* Held incline does not rearm. */
    flat();
    assert(t.phase == B4_CROSS_IDLE);
    n(-1100, 0, 1, 1, 30); flat();
    assert(t.travel_candidates == 2 && t.event_sequence == 3);
}
static void backtrack_inside_active_crossing(void)
{
    reset();
    n(1200, 0, 1, 1, 30);
    /* A small reverse adjustment is not enough to split an event. */
    n(1200, 0, -1, -1, 8);
    assert(t.phase == B4_CROSS_TRACKING && t.event_sequence == 0);
    n(1200, 0, -1, -1, 9);
    assert(t.unconfirmed_candidates == 1 && t.reverse_aborts == 1);
    flat();
    assert(t.phase == B4_CROSS_IDLE);
}
static void brief_encoder_gap_recovers_without_fake_confirmation(void)
{
    reset();
    n(0, 1200, 1, 1, 22);
    o.discontinuities++;
    o.valid = 0;
    tick(0, 1000, 0, 0);
    o.valid = 1;
    n(0, -1200, 1, 1, 35);
    flat();
    assert(t.unconfirmed_candidates == 1 && t.travel_candidates == 0);
    assert(t.last_path_reason == B4_HUMP_PATH_DISCONTINUITY);
    assert(t.last_gap_intervals == 1 && t.last_recoveries == 1);
    /* Valid increments before and after the fault still count, but unknown
       travel during the bad sample must not be interpolated or confirmed. */
    assert(t.last_forward_um >= 45000);
    n(0, 1200, 1, 1, 35); flat();
    assert(t.travel_candidates == 1 && t.last_gap_intervals == 0);
}
static void no_reposition_on_stationary_pause_or_single_wheel_roll(void)
{
    reset();
    n(0, 1000, 1, 1, 30);
    n(0, 1000, 0, 0, 200);
    assert(t.phase == B4_CROSS_TRACKING && t.reverse_aborts == 0);
    n(0, -1000, 1, 1, 20); flat();
    assert(t.travel_candidates == 1);
    reset();
    n(0, 1000, 1, 0, 35); flat();
    assert(t.travel_candidates == 1);
}
static void fault_does_not_create_reverse_evidence(void)
{
    reset();
    n(1200, 0, 1, 1, 25);
    o.valid = 0;
    tick(1200, 0, -500, -500); /* Invalid movement must be ignored. */
    o.valid = 1;
    n(1200, 0, 1, 1, 30);
    flat();
    assert(t.reverse_aborts == 0 && t.unconfirmed_candidates == 1);
    assert(t.last_path_reason == B4_HUMP_PATH_NO_ODOMETRY);
    assert(t.last_gap_intervals == 1 && t.last_recoveries == 1);
}
int main(void)
{
    backtrack_splits_reposition();
    backtrack_inside_active_crossing();
    brief_encoder_gap_recovers_without_fake_confirmation();
    no_reposition_on_stationary_pause_or_single_wheel_roll();
    fault_does_not_create_reverse_evidence();
    puts("PASS Buddy4 V6: reposition/rearm, small reverse, fault recovery, no false confirmation, pauses, one-sided motion");
    return 0;
}
