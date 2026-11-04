/* Buddy 4 isolated one-wheel-hump prototype, synthetic inputs ONLY. */
#include "buddy4_hump_candidate.h"
#include <assert.h>
#include <stdio.h>

static uint64_t time_us;
static imu_odometry_t o;
static b4_hump_candidate_t d;
static b4_hump_candidate_config_t cfg;

static void init(bool valid_odometry)
{
    time_us = 0;
    o = (imu_odometry_t){0};
    o.valid = valid_odometry;
    o.left_counts_per_metre = o.right_counts_per_metre = 1000;
    cfg = b4_hump_candidate_default_config();
    b4_hump_candidate_init(&d);
}

static b4_hump_outcome_t tick(int pitch, int roll, int mm)
{
    time_us += 10000;
    o.timestamp_us = time_us;
    o.left_count += mm;
    o.right_count += mm;
    b4_hump_candidate_step(&d, &cfg, pitch, roll, time_us, true, &o);
    return d.outcome;
}

static void run(int pitch, int roll, int repeats, int advance_mm)
{
    for (int i = 0; i < repeats; ++i) tick(pitch, roll, advance_mm);
}

static void ready(void) { run(0, 0, 25, 0); assert(d.phase == B4_HUMP_READY); }

static void left_or_right(int sign)
{
    init(true); ready();
    run(100, sign * 1200, 6, 1); /* Tilt mostly in roll. */
    assert(d.phase == B4_HUMP_CANDIDATE);
    run(200, sign * 2000, 18, 1);
    run(0, 0, 16, 0); /* No need for roll sign reversal. */
    assert(d.completed_candidates == 1 && d.tilt_only_candidates == 0);
    assert(d.episode_sequence == 1 && d.last_outcome == B4_HUMP_TRAVERSAL_CANDIDATE);
    assert(d.last_path_reason == B4_HUMP_PATH_NONE);
    assert(d.last_forward_um >= INT64_C(10000));
    assert(d.outcome == B4_HUMP_NO_RESULT || d.outcome == B4_HUMP_TRAVERSAL_CANDIDATE);
    run(0, 0, 40, 0);
    assert(d.completed_candidates == 1);
}

static void hand_tilt(void)
{
    init(false); ready();
    for (int i=0;i<10;i++) {
        run(200, i%2 ? 4000 : -4000, 7, 0);
        run(0, 0, 20, 0);
    }
    assert(d.completed_candidates == 0 && d.timed_out_candidates == 0);
    assert(d.tilt_only_candidates > 0);
    assert(d.last_path_reason == B4_HUMP_PATH_NO_ODOMETRY);
}

static void still_and_held(void)
{
    init(true); ready();
    run(0, 2000, 100, 0);
    assert(d.completed_candidates == 0);
    run(0, 0, 20, 0);
    assert(d.completed_candidates == 0 && d.tilt_only_candidates == 1);
    assert(d.last_path_reason == B4_HUMP_PATH_TOO_LITTLE_TRAVEL);
    assert(d.last_forward_um == 0);
}

static void full_width(void)
{
    init(true); ready();
    run(1200, 0, 20, 1);
    run(0, 0, 16, 0);
    assert(d.completed_candidates == 1);
}

static void interrupted_encoder(void)
{
    init(true); ready();
    run(0, 1300, 12, 1);
    o.discontinuities++;
    run(0, -1300, 10, 1);
    run(0, 0, 16, 0);
    assert(d.completed_candidates == 0 && d.tilt_only_candidates == 1);
    assert(d.last_path_reason == B4_HUMP_PATH_DISCONTINUITY);
}

/* Encoder movement just before a lift must not validate the lift. */
static void move_then_lift(void)
{
    init(true); ready();
    run(0, 0, 20, 1); /* Forward while level; no tilt episode. */
    run(0, 1400, 12, 0); /* Hand-lift with stationary wheels. */
    run(0, 0, 20, 0);
    assert(d.completed_candidates == 0 && d.tilt_only_candidates == 1);
    assert(d.last_forward_um == 0);
    assert(d.last_path_reason == B4_HUMP_PATH_TOO_LITTLE_TRAVEL);
}

static void reverse_does_not_confirm(void)
{
    init(true); ready();
    run(0, 1400, 20, -1);
    run(0, 0, 20, 0);
    assert(d.completed_candidates == 0 && d.tilt_only_candidates == 1);
    assert(d.last_forward_um < 0);
    assert(d.last_path_reason == B4_HUMP_PATH_TOO_LITTLE_TRAVEL);
}

static void invalid_encoder_during_episode(void)
{
    init(true); ready();
    run(1000, 0, 12, 1);
    o.valid = false;
    run(1000, 0, 2, 0);
    o.valid = true;
    run(0, 0, 20, 1);
    assert(d.completed_candidates == 0 && d.tilt_only_candidates == 1);
    assert(d.last_path_reason == B4_HUMP_PATH_NO_ODOMETRY);
}

static void brief_jitter(void)
{
    init(true); ready();
    run(200, 500, 3, 2);
    run(0, 0, 20, 0);
    assert(d.completed_candidates == 0 && d.tilt_only_candidates == 0);
}

static void repeat_with_crest(void)
{
    init(true); ready();
    run(100, 1200, 12, 1);
    run(100, 100, 7, 1);  /* A brief level-like crest. */
    run(100, 1300, 12, 1);
    run(0, 0, 16, 0);
    assert(d.completed_candidates == 1);
}

/* Regression based on the observed two-pass failure: the body returned
 * to a small but nonzero pose (+2.5 deg pitch, -2.5 deg roll). The old
 * strict +/-2 deg gate never ended the candidate, then stayed WAIT_LEVEL.
 * Synthetic 10 ms trace: NOT a replay of every physical IMU sample. */
static void residual_bank_two_passes(void)
{
    init(false); ready();
    run(700, 0, 30, 0);       /* First rise. */
    run(250, -250, 30, 0);   /* Nearly level but outside old +/-2 deg gate. */
    assert(d.tilt_only_candidates == 1);
    assert(d.timed_out_candidates == 0);
    run(250, -250, 180, 0); /* Rest pose changed slightly. */
    assert(d.phase == B4_HUMP_READY);
    assert(d.offset_rearms == 1);
    assert(d.baseline_pitch_cd == 250 && d.baseline_roll_cd == -250);
    run(950, 700, 30, 0);   /* Second rise, both pitch and roll change. */
    run(250, -250, 30, 0);
    assert(d.tilt_only_candidates == 2);
    assert(d.timed_out_candidates == 0);
    assert(d.completed_candidates == 0); /* No valid odometry. */
}

/* A long held tilt must not fabricate a completed hump. Following a
 * timeout, a quiet tilted pose can become the reference for the next
 * separate excursion, without touching the original IMU calibration. */
static void timeout_recovers_from_tilted_pose(void)
{
    init(false); ready();
    run(0, 1400, 1520, 0);  /* >15 seconds without returning close to level. */
    assert(d.timed_out_candidates == 1);
    assert(d.tilt_only_candidates == 0);
    assert(d.phase == B4_HUMP_WAIT_LEVEL);
    run(0, 1400, 180, 0);
    assert(d.phase == B4_HUMP_READY);
    assert(d.offset_rearms == 1);
    run(0, 1400, 100, 0);   /* Holding still does not create events. */
    assert(d.tilt_only_candidates == 0 && d.timed_out_candidates == 1);
    run(0, 2500, 20, 0);
    run(0, 1400, 30, 0);
    assert(d.tilt_only_candidates == 1);
    assert(d.timed_out_candidates == 1);
}

static void off_level_start_rebases_before_detection(void)
{
    init(false);
    run(450, -450, 175, 0);
    assert(d.phase == B4_HUMP_READY);
    assert(d.baseline_pitch_cd == 450 && d.baseline_roll_cd == -450);
    run(450, -450, 100, 0);
    assert(d.tilt_only_candidates == 0);
    run(450, -1500, 20, 0);
    run(450, -450, 25, 0);
    assert(d.tilt_only_candidates == 1);
}

static void crest_should_not_close_early(void)
{
    init(true); ready();
    run(0, 450, 10, 1);
    run(0, 340, 25, 1); /* Within return gate, but not 25% below peak. */
    assert(d.phase == B4_HUMP_CANDIDATE);
    assert(d.completed_candidates == 0);
    run(0, 1100, 10, 1);
    run(0, 0, 25, 0);
    assert(d.completed_candidates == 1);
}

int main(void)
{
    left_or_right(1);
    left_or_right(-1);
    hand_tilt();
    still_and_held();
    full_width();
    interrupted_encoder();
    move_then_lift();
    reverse_does_not_confirm();
    invalid_encoder_during_episode();
    brief_jitter();
    repeat_with_crest();
    residual_bank_two_passes();
    timeout_recovers_from_tilted_pose();
    off_level_start_rebases_before_detection();
    crest_should_not_close_early();
    puts("PASS Buddy 4 one-wheel candidate: both sides, full-width, offset two-pass recovery, timeout recovery, held-tilt, crest, odometry safety");
    return 0;
}
