/* IMU-only experiment: build nothing into the normal RoboCar image. */
#if defined(BUDDY4_HISTORICAL_DETECTOR_TEST) && BUDDY4_HISTORICAL_DETECTOR_TEST
#include "buddy4_hump_candidate.h"
#include "hump_height.h" /* Reuse the established odometry freshness window. */
#include <limits.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>

static bool fresh(const imu_odometry_t *o, uint64_t now)
{
    return o && o->valid && o->left_counts_per_metre && o->right_counts_per_metre &&
           o->timestamp_us <= now &&
           now - o->timestamp_us <= HEIGHT_ODOMETRY_MAX_AGE_US;
}

/* Counts wrap modulo 2^32; result is a signed delta. */
static int64_t count_delta(uint32_t now, uint32_t prev)
{
    uint32_t d = now - prev;
    return d <= INT32_MAX ? (int64_t)d : (int64_t)d - INT64_C(4294967296);
}

static void reset_to_wait(b4_hump_candidate_t *d)
{
    d->phase = B4_HUMP_WAIT_LEVEL;
    d->entry_us = d->ready_us = d->settle_us = 0;
    d->quiet_anchor_valid = false;
    d->candidate_started_us = 0;
    d->forward_um = 0;
    d->path_usable = false;
    d->path_reason = B4_HUMP_PATH_NONE;
    d->odometry_initialized = false;
}

static void finish(b4_hump_candidate_t *d, b4_hump_outcome_t outcome,
                   uint64_t now, uint32_t min_forward_mm)
{
    d->outcome = outcome;
    if (d->episode_sequence != UINT32_MAX) ++d->episode_sequence;
    d->last_outcome = outcome;
    d->last_forward_um = d->forward_um;
    d->last_duration_us = now >= d->candidate_started_us ?
                          now - d->candidate_started_us : 0;
    d->last_peak_abs_pitch_cd = d->peak_abs_pitch_cd;
    d->last_peak_abs_roll_cd = d->peak_abs_roll_cd;
    d->last_path_reason = d->path_reason;
    if (outcome == B4_HUMP_TILT_ONLY && d->path_usable &&
        d->forward_um < INT64_C(1000) * min_forward_mm) {
        d->last_path_reason = B4_HUMP_PATH_TOO_LITTLE_TRAVEL;
    }
    if (outcome == B4_HUMP_TRAVERSAL_CANDIDATE) {
        if (d->completed_candidates != UINT32_MAX) ++d->completed_candidates;
    } else if (outcome == B4_HUMP_TILT_ONLY) {
        if (d->tilt_only_candidates != UINT32_MAX) ++d->tilt_only_candidates;
    } else if (outcome == B4_HUMP_TIMEOUT) {
        if (d->timed_out_candidates != UINT32_MAX) ++d->timed_out_candidates;
    }
    reset_to_wait(d);
}

static uint32_t safe_add(uint32_t old, uint32_t dt, uint32_t limit)
{
    if (old >= limit || dt >= limit - old) return limit;
    return old + dt;
}

static void observe_odometry(b4_hump_candidate_t *d, const imu_odometry_t *o,
                             uint64_t now)
{
    if (!d->path_usable) return; /* Retain the first failure reason. */
    if (!fresh(o, now) || !d->odometry_initialized) {
        d->path_usable = false;
        d->path_reason = B4_HUMP_PATH_NO_ODOMETRY;
        return;
    }
    const imu_odometry_t *p = &d->previous_odometry;
    if (o->discontinuities != p->discontinuities) {
        d->path_usable = false;
        d->path_reason = B4_HUMP_PATH_DISCONTINUITY;
        return;
    }
    if (o->left_counts_per_metre != p->left_counts_per_metre ||
        o->right_counts_per_metre != p->right_counts_per_metre) {
        d->path_usable = false;
        d->path_reason = B4_HUMP_PATH_SCALE_CHANGE;
        return;
    }
    if (o->timestamp_us < p->timestamp_us) {
        d->path_usable = false;
        d->path_reason = B4_HUMP_PATH_TIMESTAMP;
        return;
    }
    int64_t dl = count_delta(o->left_count, p->left_count);
    int64_t dr = count_delta(o->right_count, p->right_count);
    if (o->timestamp_us == p->timestamp_us) {
        if (dl || dr) {
            d->path_usable = false;
            d->path_reason = B4_HUMP_PATH_TIMESTAMP;
        }
        return;
    }
    uint64_t dt = o->timestamp_us - p->timestamp_us;
    if (dt > HEIGHT_ODOMETRY_MAX_AGE_US) {
        d->path_usable = false;
        d->path_reason = B4_HUMP_PATH_TIMESTAMP;
        return;
    }
    /* Same candidate 2 m/s + 2-count bound as hump_height.c. */
    int64_t left_max = (int64_t)(2 * dt * o->left_counts_per_metre / 1000000 + 2);
    int64_t right_max = (int64_t)(2 * dt * o->right_counts_per_metre / 1000000 + 2);
    if (dl < -left_max || dl > left_max || dr < -right_max || dr > right_max) {
        d->path_usable = false;
        d->path_reason = B4_HUMP_PATH_IMPLAUSIBLE_DELTA;
        return;
    }
    int64_t step_um = (dl * INT64_C(1000000) / o->left_counts_per_metre +
                       dr * INT64_C(1000000) / o->right_counts_per_metre) / 2;
    /* Reverse travel must not masquerade as forward obstacle crossing. */
    d->forward_um += step_um;
    d->previous_odometry = *o;
}

b4_hump_candidate_config_t b4_hump_candidate_default_config(void)
{
    /* Prototype tuning values. All require validation on the real chassis. */
    return (b4_hump_candidate_config_t){
        .entry_cd = 400, .level_cd = 200,
        .return_cd = 350, .quiet_cd = 75,
        .entry_hold_us = 50000, .level_hold_us = 150000,
        .ready_hold_us = 200000, .offset_hold_us = 1500000,
        .max_duration_us = 15000000,
        .min_forward_mm = 10
    };
}

void b4_hump_candidate_init(b4_hump_candidate_t *d)
{
    if (d) memset(d, 0, sizeof(*d));
}

void b4_hump_candidate_step(b4_hump_candidate_t *d,
                            const b4_hump_candidate_config_t *c,
                            int pitch_cd, int roll_cd,
                            uint64_t now, bool imu_valid,
                            const imu_odometry_t *o)
{
    if (!d || !c) return;
    d->outcome = B4_HUMP_NO_RESULT;
    if (!imu_valid || (d->last_timestamp_us && now <= d->last_timestamp_us) ||
        c->entry_cd <= c->level_cd || c->entry_cd > 9000 ||
        c->level_cd > 9000 || c->return_cd >= c->entry_cd ||
        c->return_cd < c->level_cd || !c->quiet_cd ||
        c->quiet_cd > c->level_cd || !c->ready_hold_us ||
        !c->offset_hold_us || !c->max_duration_us ||
        pitch_cd < -9000 || pitch_cd > 9000 ||
        roll_cd < -18000 || roll_cd > 18000) {
        if (d->phase == B4_HUMP_CANDIDATE || d->phase == B4_HUMP_SETTLING)
            finish(d, B4_HUMP_TILT_ONLY, now, c->min_forward_mm);
        else reset_to_wait(d);
        return;
    }
    uint32_t dt = 0;
    if (d->last_timestamp_us) {
        uint64_t difference = now - d->last_timestamp_us;
        dt = difference <= 50000 ? (uint32_t)difference : 0;
        if (!dt) reset_to_wait(d); /* Do not bridge unknown IMU time gaps. */
    }
    d->last_timestamp_us = now;
    /* A stable reference is established only in WAIT_LEVEL, never during an
     * active candidate. This allows rearming on slightly banked ground after
     * a timeout without discarding the legitimate roll signal. */
    if (d->phase == B4_HUMP_WAIT_LEVEL) {
        if (!d->quiet_anchor_valid ||
            abs(pitch_cd - d->quiet_anchor_pitch_cd) > (int)c->quiet_cd ||
            abs(roll_cd - d->quiet_anchor_roll_cd) > (int)c->quiet_cd) {
            d->quiet_anchor_pitch_cd = pitch_cd;
            d->quiet_anchor_roll_cd = roll_cd;
            d->quiet_anchor_valid = true;
            d->ready_us = 0;
        } else {
            uint32_t limit = c->ready_hold_us > c->offset_hold_us ?
                             c->ready_hold_us : c->offset_hold_us;
            d->ready_us = safe_add(d->ready_us, dt, limit);
        }
        bool close_to_reference = d->baseline_initialized &&
            abs(d->quiet_anchor_pitch_cd - d->baseline_pitch_cd) <= (int)c->level_cd &&
            abs(d->quiet_anchor_roll_cd - d->baseline_roll_cd) <= (int)c->level_cd;
        /* Do not shorten the initial calibration when no baseline exists. */
        bool first_near_level = !d->baseline_initialized &&
            abs(d->quiet_anchor_pitch_cd) <= (int)c->level_cd &&
            abs(d->quiet_anchor_roll_cd) <= (int)c->level_cd;
        uint32_t required = (close_to_reference || first_near_level) ?
                            c->ready_hold_us : c->offset_hold_us;
        if (d->ready_us >= required) {
            if (d->baseline_initialized && !close_to_reference &&
                d->offset_rearms != UINT32_MAX) ++d->offset_rearms;
            d->baseline_pitch_cd = d->quiet_anchor_pitch_cd;
            d->baseline_roll_cd = d->quiet_anchor_roll_cd;
            d->baseline_initialized = true;
            d->phase = B4_HUMP_READY;
            d->entry_us = 0;
        }
        return;
    }
    int pitch_delta = pitch_cd - d->baseline_pitch_cd;
    int roll_delta = roll_cd - d->baseline_roll_cd;
    int a = abs(pitch_delta);
    int b = abs(roll_delta);
    bool raised = a >= (int)c->entry_cd || b >= (int)c->entry_cd;
    /* A relaxed return gate tolerates a small residual bank/pitch. To avoid
     * closing at the crest, the deviation must also have fallen appreciably
     * from its peak. These values are provisional, not hardware-calibrated. */
    int current_peak = a > b ? a : b;
    int recorded_peak = d->peak_abs_pitch_cd > d->peak_abs_roll_cd ?
                        d->peak_abs_pitch_cd : d->peak_abs_roll_cd;
    bool near_reference = a <= (int)c->return_cd && b <= (int)c->return_cd;
    bool fell_from_peak = (int64_t)current_peak * 4 <= (int64_t)recorded_peak * 3;
    bool level = near_reference && fell_from_peak;

    if (d->phase == B4_HUMP_READY) {
        if (raised) {
            d->entry_us = safe_add(d->entry_us, dt, c->entry_hold_us);
            if (d->entry_us >= c->entry_hold_us) {
                d->phase = B4_HUMP_CANDIDATE;
                d->candidate_started_us = now;
                d->peak_abs_pitch_cd = a; d->peak_abs_roll_cd = b;
                d->forward_um = 0;
                d->path_usable = fresh(o, now);
                d->path_reason = d->path_usable ? B4_HUMP_PATH_NONE :
                                 B4_HUMP_PATH_NO_ODOMETRY;
                d->odometry_initialized = d->path_usable;
                if (d->path_usable) d->previous_odometry = *o;
            }
        } else d->entry_us = 0;
        return;
    }
    if (a > d->peak_abs_pitch_cd) d->peak_abs_pitch_cd = a;
    if (b > d->peak_abs_roll_cd) d->peak_abs_roll_cd = b;
    observe_odometry(d, o, now);
    if (now - d->candidate_started_us >= c->max_duration_us) {
        finish(d, B4_HUMP_TIMEOUT, now, c->min_forward_mm);
        return;
    }
    if (level) {
        if (d->phase != B4_HUMP_SETTLING) {
            d->phase = B4_HUMP_SETTLING;
            d->settle_us = 0;
        }
        d->settle_us = safe_add(d->settle_us, dt, c->level_hold_us);
        if (d->settle_us >= c->level_hold_us) {
            bool confirmed = d->path_usable &&
                 d->forward_um >= (int64_t)c->min_forward_mm * 1000;
            finish(d, confirmed ? B4_HUMP_TRAVERSAL_CANDIDATE : B4_HUMP_TILT_ONLY,
                   now, c->min_forward_mm);
        }
    } else {
        d->phase = B4_HUMP_CANDIDATE;
        d->settle_us = 0;
    }
}


/* V5 observer: group tilt excursions within a continuous wheel-motion pass.
 * Conservative on invalid odometry: never confirm a path containing a gap.
 * No dynamic allocation, waits or expensive floating point arithmetic. */
b4_cross_config_t b4_cross_default_config(void)
{
    return (b4_cross_config_t){
        .entry_cd = 400, .return_cd = 300,
        .entry_hold_us = 50000, .quiet_hold_us = 1200000,
        .max_duration_us = 20000000, .min_forward_mm = 10,
        .reverse_abort_mm = 15, .rearm_hold_us = 300000
    };
}

void b4_cross_init(b4_cross_tracker_t *t)
{
    if (t) memset(t, 0, sizeof(*t));
}

static void cross_finish(b4_cross_tracker_t *t, b4_cross_outcome_t out,
                         uint64_t now, uint32_t min_forward_mm)
{
    t->outcome = out;
    t->last_outcome = out;
    if (out == B4_CROSS_TIMEOUT) t->await_near_after_timeout = true;
    if (t->event_sequence < UINT32_MAX) ++t->event_sequence;
    t->last_forward_um = t->forward_um;
    t->last_duration_us = now >= t->started_us ? now - t->started_us : 0;
    t->last_peak_pitch_cd = t->peak_pitch_cd;
    t->last_peak_roll_cd = t->peak_roll_cd;
    t->last_tilt_rises = t->tilt_rises;
    t->last_gap_intervals = t->gap_intervals;
    t->last_recoveries = t->recoveries;
    t->last_path_reason = t->path_reason;
    if (out == B4_CROSS_UNCONFIRMED && t->path_usable &&
        t->forward_um < (int64_t)min_forward_mm * 1000)
        t->last_path_reason = B4_HUMP_PATH_TOO_LITTLE_TRAVEL;
    if (out == B4_CROSS_TRAVEL_CANDIDATE) {
        if (t->travel_candidates < UINT32_MAX) ++t->travel_candidates;
    } else if (out == B4_CROSS_UNCONFIRMED) {
        if (t->unconfirmed_candidates < UINT32_MAX) ++t->unconfirmed_candidates;
    } else if (out == B4_CROSS_TIMEOUT) {
        if (t->timeouts < UINT32_MAX) ++t->timeouts;
    }
    t->phase = B4_CROSS_IDLE;
    t->entry_us = 0;
    t->entry_forward_um = 0;
    t->entry_path_usable = false;
    t->quiet_since_us = 0;
    t->reverse_run_um = 0;
    t->gap_intervals = t->recoveries = 0;
    t->inside_gap = false;
    t->tilt_high = false;
    t->path_usable = false;
}

/* Returns a trusted signed wheel step, or a precise first-failure reason.
 * Check discontinuity BEFORE generic validity, because the test encoder
 * adapter marks the same faulty snapshot invalid. Rebase after every gap,
 * but never bridge unknown travel in an active crossing. */
static b4_hump_path_reason_t cross_wheel_step(b4_cross_tracker_t *t,
                    const imu_odometry_t *o, uint64_t now, int64_t *um)
{
    *um = 0;
    if (!o) { t->odometry_ready = false; return B4_HUMP_PATH_NO_ODOMETRY; }
    if (t->odometry_ready &&
        o->discontinuities != t->previous_odometry.discontinuities) {
        t->odometry_ready = false;
        return B4_HUMP_PATH_DISCONTINUITY;
    }
    if (!fresh(o, now)) {
        t->odometry_ready = false;
        return B4_HUMP_PATH_NO_ODOMETRY;
    }
    if (!t->odometry_ready) {
        t->previous_odometry = *o;
        t->odometry_ready = true;
        return B4_HUMP_PATH_NONE;
    }
    const imu_odometry_t *p = &t->previous_odometry;
    if (p->left_counts_per_metre != o->left_counts_per_metre ||
        p->right_counts_per_metre != o->right_counts_per_metre) {
        t->previous_odometry = *o;
        return B4_HUMP_PATH_SCALE_CHANGE;
    }
    if (p->timestamp_us > o->timestamp_us ||
        o->timestamp_us - p->timestamp_us > HEIGHT_ODOMETRY_MAX_AGE_US) {
        t->previous_odometry = *o;
        return B4_HUMP_PATH_TIMESTAMP;
    }
    int64_t dl = count_delta(o->left_count, p->left_count);
    int64_t dr = count_delta(o->right_count, p->right_count);
    uint64_t delta = o->timestamp_us - p->timestamp_us;
    if (delta == 0) {
        if (dl || dr) {
            t->previous_odometry = *o;
            return B4_HUMP_PATH_TIMESTAMP;
        }
        return B4_HUMP_PATH_NONE; /* Unchanged coherent sample. */
    }
    /* Prevent uint64 multiplication overflow using division first.
     * Actual timestamp increments must be within the freshness window. */
    int64_t ml = (int64_t)((2 * delta * o->left_counts_per_metre) / 1000000 + 2);
    int64_t mr = (int64_t)((2 * delta * o->right_counts_per_metre) / 1000000 + 2);
    if (dl < -ml || dl > ml || dr < -mr || dr > mr) {
        t->previous_odometry = *o;
        return B4_HUMP_PATH_IMPLAUSIBLE_DELTA;
    }
    *um = ((dl * INT64_C(1000000) / o->left_counts_per_metre) +
           (dr * INT64_C(1000000) / o->right_counts_per_metre)) / 2;
    t->previous_odometry = *o;
    return B4_HUMP_PATH_NONE;
}

void b4_cross_step(b4_cross_tracker_t *t, const b4_cross_config_t *c,
                   int pitch_cd, int roll_cd, int reference_pitch_cd,
                   int reference_roll_cd, uint64_t now,
                   bool imu_valid, const imu_odometry_t *o)
{
    if (!t || !c) return;
    t->outcome = B4_CROSS_NONE;
    if (!imu_valid || (t->previous_sample_us && now <= t->previous_sample_us) ||
        !c->entry_cd || c->entry_cd <= c->return_cd ||
        c->entry_cd > 9000 || !c->entry_hold_us || !c->quiet_hold_us ||
        !c->max_duration_us || !c->reverse_abort_mm ||
        !c->rearm_hold_us || pitch_cd < -9000 || pitch_cd > 9000 ||
        roll_cd < -18000 || roll_cd > 18000) {
        if (t->phase == B4_CROSS_TRACKING)
            cross_finish(t, B4_CROSS_UNCONFIRMED, now, c->min_forward_mm);
        t->previous_sample_us = 0;
        t->odometry_ready = false;
        t->entry_us = 0;
        t->entry_forward_um = 0;
        return;
    }
    uint64_t dt64 = t->previous_sample_us ? now - t->previous_sample_us : 0;
    t->previous_sample_us = now;
    if (dt64 > 50000) {
        if (t->phase == B4_CROSS_TRACKING)
            cross_finish(t, B4_CROSS_UNCONFIRMED, now, c->min_forward_mm);
        t->odometry_ready = false;
        t->entry_us = 0;
        t->entry_forward_um = 0;
        return;
    }
    int64_t step_um = 0;
    b4_hump_path_reason_t reason = cross_wheel_step(t, o, now, &step_um);
    int dp = abs(pitch_cd - (t->phase == B4_CROSS_TRACKING ?
                            t->baseline_pitch_cd : reference_pitch_cd));
    int dr = abs(roll_cd - (t->phase == B4_CROSS_TRACKING ?
                           t->baseline_roll_cd : reference_roll_cd));
    bool high = dp >= (int)c->entry_cd || dr >= (int)c->entry_cd;
    bool near = dp <= (int)c->return_cd && dr <= (int)c->return_cd;
    /* After an identified reverse/reposition segment, do not start another
     * candidate until the pose is near reference and the wheels remain still.
     * A held incline remains locked; a stopped mid-hump is handled normally. */
    if (t->phase == B4_CROSS_REPOSITIONING) {
        if (near && reason == B4_HUMP_PATH_NONE && step_um == 0) {
            if (!t->rearm_since_us) t->rearm_since_us = now;
            if (now - t->rearm_since_us >= c->rearm_hold_us) {
                t->phase = B4_CROSS_IDLE;
                t->rearm_since_us = 0;
                t->entry_us = 0;
                t->entry_forward_um = 0;
            }
        } else t->rearm_since_us = 0;
        return;
    }
    if (t->phase == B4_CROSS_IDLE) {
        /* Do not repeatedly count a held tilt after the duration guard. */
        if (t->await_near_after_timeout) {
            if (near) t->await_near_after_timeout = false;
            t->entry_us = 0;
            t->entry_forward_um = 0;
            return;
        }
        if (high) {
            if (!t->entry_us) {
                t->entry_forward_um = 0;
                t->entry_path_usable = true;
                t->entry_path_reason = B4_HUMP_PATH_NONE;
            }
            if (reason != B4_HUMP_PATH_NONE && t->entry_path_usable) {
                t->entry_path_usable = false;
                t->entry_path_reason = reason;
            }
            if (t->entry_path_usable) t->entry_forward_um += step_um;
            t->entry_us = safe_add(t->entry_us, (uint32_t)dt64, c->entry_hold_us);
            if (t->entry_us >= c->entry_hold_us) {
                t->phase = B4_CROSS_TRACKING;
                t->started_us = now;
                t->baseline_pitch_cd = reference_pitch_cd;
                t->baseline_roll_cd = reference_roll_cd;
                t->peak_pitch_cd = dp;
                t->peak_roll_cd = dr;
                t->tilt_rises = 1;
                t->tilt_high = true;
                t->forward_um = t->entry_forward_um;
                t->reverse_run_um = 0;
                t->gap_intervals = t->recoveries = 0;
                t->inside_gap = false;
                t->quiet_since_us = 0;
                t->path_usable = t->entry_path_usable && t->odometry_ready;
                t->path_reason = t->path_usable ? B4_HUMP_PATH_NONE :
                                (t->entry_path_reason != B4_HUMP_PATH_NONE ?
                                 t->entry_path_reason : B4_HUMP_PATH_NO_ODOMETRY);
            }
        } else {
            t->entry_us = 0;
            t->entry_forward_um = 0;
        }
        return;
    }
    if (dp > t->peak_pitch_cd) t->peak_pitch_cd = dp;
    if (dr > t->peak_roll_cd) t->peak_roll_cd = dr;
    if (high && !t->tilt_high && t->tilt_rises < UINT32_MAX)
        ++t->tilt_rises;
    t->tilt_high = high;
    if (reason != B4_HUMP_PATH_NONE) {
        if (!t->inside_gap && t->gap_intervals < UINT32_MAX)
            ++t->gap_intervals;
        t->inside_gap = true;
        if (t->path_usable) {
            t->path_usable = false;
            t->path_reason = reason; /* Preserve first fault for reporting. */
        }
    } else {
        if (t->inside_gap && t->recoveries < UINT32_MAX)
            ++t->recoveries;
        t->inside_gap = false;
        /* A fault splits the wheel-motion evidence. Never bridge its
         * unknown distance, but DO retain later trustworthy increments.
         * path_usable remains false: this does not certify a full path. */
        t->forward_um += step_um;
        if (step_um < 0) {
            if (t->reverse_run_um >= INT64_MIN - step_um)
                t->reverse_run_um += step_um;
            else t->reverse_run_um = INT64_MIN;
        } else if (step_um > 0) t->reverse_run_um = 0;
    }
    /* Distinguish backing up from an ordinary pause on an incline.
     * This guard is a *trial value*, not an experimentally validated length.
     * Cancel only after a sustained, trusted reverse segment. */
    if (t->reverse_run_um <= -(int64_t)c->reverse_abort_mm * 1000) {
        t->path_usable = false;
        t->path_reason = B4_HUMP_PATH_REPOSITIONING;
        if (t->reverse_aborts < UINT32_MAX) ++t->reverse_aborts;
        cross_finish(t, B4_CROSS_UNCONFIRMED, now, c->min_forward_mm);
        t->phase = B4_CROSS_REPOSITIONING;
        t->rearm_since_us = 0;
        return;
    }
    if (now - t->started_us >= c->max_duration_us) {
        cross_finish(t, B4_CROSS_TIMEOUT, now, c->min_forward_mm);
        return;
    }
    /* Finish only after both near-level AND wheels have stayed still.
     * A brief pitch/roll crest or stationary pause mid-hump does NOT finish.
     * This aggregates contacts during one continuous push, not yet
     * geometry-verified distinct obstacles. */
    if (near && step_um == 0) {
        if (!t->quiet_since_us) t->quiet_since_us = now;
        if (now - t->quiet_since_us >= c->quiet_hold_us) {
            bool supported = t->path_usable &&
                t->forward_um >= (int64_t)c->min_forward_mm * 1000;
            cross_finish(t, supported ? B4_CROSS_TRAVEL_CANDIDATE :
                         B4_CROSS_UNCONFIRMED, now, c->min_forward_mm);
        }
    } else t->quiet_since_us = 0;
}

#else
/* No symbols/behaviour in integrated RoboCar images. */
typedef int buddy4_candidate_disabled_translation_unit_t;
#endif /* ROBOT_BUDDY4_IMU_TEST */
