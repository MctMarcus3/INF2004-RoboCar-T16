/* V5 Buddy 4 motion-grouping observer: deterministic synthetic 10ms inputs.
 * These are NOT full 100Hz replays of the sparse hardware serial logs. */
#include "buddy4_hump_candidate.h"
#include <assert.h>
#include <stdio.h>

static b4_cross_tracker_t t;
static b4_cross_config_t c;
static imu_odometry_t o;
static uint64_t now;

static void begin(void)
{
    b4_cross_init(&t);
    c = b4_cross_default_config();
    o = (imu_odometry_t){0};
    o.valid = 1;
    o.left_counts_per_metre = o.right_counts_per_metre = 1000;
    now = 0;
}

static void tick(int pitch, int roll, int mm)
{
    now += 10000;
    o.timestamp_us = now;
    o.left_count += mm;
    o.right_count += mm;
    b4_cross_step(&t, &c, pitch, roll, 0, 0, now, true, &o);
}

static void run(int pitch, int roll, int count, int mm)
{
    for (int i = 0; i < count; ++i) tick(pitch, roll, mm);
}
static void finish_on_flat(void) { run(0, 0, 130, 0); }

static void front_rear_one_crossing(void)
{
    begin();
    run(0, 0, 20, 1);
    run(0, 1200, 12, 1); /* Right wheel, first axle. */
    run(0, 0, 25, 1); /* A short near-level crest while rolling. */
    run(0, 1100, 12, 1); /* Same obstacle, second axle. */
    run(0, 0, 20, 1);
    finish_on_flat();
    assert(t.travel_candidates == 1 && t.unconfirmed_candidates == 0);
    assert(t.event_sequence == 1 && t.last_tilt_rises == 2);
    assert(t.last_forward_um >= 30000 && t.phase == B4_CROSS_IDLE);
    assert(t.last_path_reason == B4_HUMP_PATH_NONE);
}

static void other_side_and_full_width(void)
{
    begin();
    run(0, -1500, 15, 1);
    finish_on_flat();
    assert(t.travel_candidates == 1);
    run(0, 0, 30, 0);
    run(1500, 0, 15, 1);
    finish_on_flat();
    assert(t.travel_candidates == 2);
}

static void lifting_after_rolling(void)
{
    begin();
    run(0, 0, 20, 1); /* Only pre-event rolling: not eligible to confirm. */
    run(0, 1400, 20, 0); /* Tilt the chassis, wheels stay still. */
    finish_on_flat();
    assert(t.travel_candidates == 0 && t.unconfirmed_candidates == 1);
    assert(t.last_forward_um == 0);
    assert(t.last_path_reason == B4_HUMP_PATH_TOO_LITTLE_TRAVEL);
}

static void pause_mid_hump(void)
{
    begin();
    run(1000, 0, 20, 1);
    run(1000, 0, 300, 0); /* 3 sec pause, still on the incline. */
    assert(t.phase == B4_CROSS_TRACKING && t.event_sequence == 0);
    run(-1000, 0, 25, 1);
    finish_on_flat();
    assert(t.travel_candidates == 1 && t.event_sequence == 1);
    assert(t.last_duration_us >= 3000000);
}

static void pause_near_level_briefly(void)
{
    begin();
    run(1100, 0, 15, 1);
    run(0, 0, 90, 0); /* 0.9 s level pause between axle contacts. */
    assert(t.event_sequence == 0 && t.phase == B4_CROSS_TRACKING);
    run(0, -1100, 15, 1);
    finish_on_flat();
    assert(t.travel_candidates == 1 && t.last_tilt_rises == 2);
}

static void timeout_without_false_completion(void)
{
    begin();
    run(0, 1200, 12, 1);
    run(0, 1200, 2020, 0); /* Held tilt for >20 seconds. */
    assert(t.timeouts == 1 && t.travel_candidates == 0);
    assert(t.phase == B4_CROSS_IDLE);
    run(0, 0, 150, 0);
    run(1200, 0, 20, 1); finish_on_flat();
    assert(t.travel_candidates == 1);
}

static void two_separate_passes(void)
{
    begin();
    run(1100, 0, 16, 1); finish_on_flat();
    run(1000, 0, 16, 1); finish_on_flat();
    assert(t.travel_candidates == 2 && t.event_sequence == 2);
}

static void encoder_discontinuity(void)
{
    begin();
    run(0, 1200, 12, 1);
    o.discontinuities++;
    o.valid = 0;
    tick(0, 1400, 0);
    o.valid = 1;
    run(0, -1200, 12, 1);
    finish_on_flat();
    assert(t.travel_candidates == 0 && t.unconfirmed_candidates == 1);
    assert(t.last_path_reason == B4_HUMP_PATH_DISCONTINUITY);
}

static void missing_odometry(void)
{
    begin();
    o.valid = 0;
    run(0, 1400, 20, 1);
    finish_on_flat();
    assert(t.travel_candidates == 0 && t.unconfirmed_candidates == 1);
    assert(t.last_path_reason == B4_HUMP_PATH_NO_ODOMETRY);
}

static void reverse_only(void)
{
    begin();
    run(0, -1200, 20, -1); finish_on_flat();
    assert(t.travel_candidates == 0 && t.unconfirmed_candidates == 1);
    assert(t.last_forward_um < 0);
}

static void delayed_imu_release(void)
{
    begin();
    run(1500, 0, 12, 1);
    now += 100000; /* Explicit unacceptable IMU sampling gap. */
    tick(1300, 0, 0);
    assert(t.travel_candidates == 0 && t.unconfirmed_candidates == 1);
}

static void count_wrap(void)
{
    begin();
    o.left_count = o.right_count = UINT32_MAX - 10U;
    run(1200, 0, 25, 1); finish_on_flat();
    assert(t.travel_candidates == 1 && t.last_forward_um >= 10000);
}

static void no_tilt(void)
{
    begin();
    run(0, 0, 150, 1); finish_on_flat();
    assert(t.event_sequence == 0);
}

/* Limitation check: no wheelbase geometry means two distinct obstacles
 * without a pause are not distinguishable from two axle contacts. */
static void adjacent_obstacles_are_ambiguous(void)
{
    begin();
    run(1200, 0, 20, 1); run(0, 0, 10, 1);
    run(1200, 0, 20, 1); finish_on_flat();
    assert(t.travel_candidates == 1 && t.last_tilt_rises == 2);
}

int main(void)
{
    front_rear_one_crossing();
    other_side_and_full_width();
    lifting_after_rolling();
    pause_mid_hump();
    pause_near_level_briefly();
    timeout_without_false_completion();
    two_separate_passes();
    encoder_discontinuity();
    missing_odometry();
    reverse_only();
    delayed_imu_release();
    count_wrap();
    no_tilt();
    adjacent_obstacles_are_ambiguous();
    puts("PASS Buddy4 V5 motion-aware shadow: axle grouping, lift, pause, separate passes, odometry errors, wrap; close obstacles remain ambiguous");
    return 0;
}
