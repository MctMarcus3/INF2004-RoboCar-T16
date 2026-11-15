/* Buddy 4 roll-led hump height (KINc) and detector regression.
 * SYNTHETIC host inputs only: these check the implementation's properties,
 * that detection is unchanged and that the reported height of a roll-led
 * crossing comes from KINc. They do NOT show that the KINc model (rigid tilt
 * about a floor-level axis) matches the RoboCar. The synthetic accelerations
 * are pure gravity projections with no inertial term. */
#include "imu_monitor.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define PROD_Z 135U /* BUDDY4_KINC_IMU_HEIGHT_MM as configured in buddy4_utk.h */
static const double PI = 3.14159265358979323846;

/* ---- Shared helpers ---- */

/* Double-precision KINc reference: exact 1 - exp(-dt/tau) gain, tau =
 * sqrt(z/g), on the same input (the monitor's filtered roll). It restarts
 * at the input whenever the firmware filter does (first sample, gap, new z). */
typedef struct {
    double s1, s2;
    unsigned z;
    int running;
} kref_t;

/* Returns 1 when the reference (re)started on this sample. */
static int kref_step(kref_t *f, unsigned z, double x, uint64_t dt, int discontinuous)
{
    if (z < IMU_KINC_MIN_HEIGHT_MM || z > IMU_KINC_MAX_HEIGHT_MM) {
        f->running = 0;
        f->z = 0;
        return 0;
    }
    if (!f->running || discontinuous || f->z != z) {
        f->s1 = f->s2 = x;
        f->running = 1;
        f->z = z;
        return 1;
    }
    double a = 1.0 - exp(-(double)dt / (sqrt(z / 9806.65) * 1e6));
    f->s1 += a * (x - f->s1);
    f->s2 += a * (f->s1 - f->s2);
    return 0;
}

static unsigned geom_um(unsigned track_mm, double roll_cd)
{
    return (unsigned)lround(track_mm * 1000.0 * sin(fabs(roll_cd) / 100.0 * PI / 180.0));
}

static unsigned roll_mm(unsigned track_mm, double roll_deg)
{
    return (geom_um(track_mm, roll_deg * 100.0) + 500U) / 1000U;
}

static void assert_near(unsigned actual, unsigned expected)
{
    assert(actual + 1U >= expected && actual <= expected + 1U);
}

/* Detection cannot depend on the height estimator: everything except the
 * height outputs and the KINc state must be byte-identical. */
static void assert_same_detector(const imu_monitor_t *a, const imu_monitor_t *b)
{
    static imu_monitor_t x, y;
    memcpy(&x, a, sizeof(x));
    memcpy(&y, b, sizeof(y));
    imu_monitor_t *v[2] = {&x, &y};
    for (int i = 0; i < 2; ++i) {
        v[i]->current_hump_height_um = 0;
        v[i]->peak_hump_height_um = 0U;
        v[i]->height_valid = 0U;
        v[i]->last_completed_hump_height_mm = 0U;
        v[i]->last_height_valid = 0U;
        v[i]->maximum_hump_height_mm = 0U;
        v[i]->maximum_height_valid = 0U;
        memset(&v[i]->kinc, 0, sizeof(v[i]->kinc));
    }
    assert(memcmp(&x, &y, sizeof(x)) == 0);
}

/* Live values of an active roll-led crossing come from KINc's window. */
static void assert_live_kinc(const imu_monitor_t *m, const imu_monitor_config_t *c,
                             int32_t base_roll_cd)
{
    if (!(m->hump_sequence_active && m->terrain_rise_axis_roll)) return;
    if (!m->height_valid) {
        assert(m->current_hump_height_um == 0 && m->peak_hump_height_um == 0U);
        return;
    }
    const imu_kinc_t *k = &m->kinc;
    assert(c->kinc_imu_height_mm >= IMU_KINC_MIN_HEIGHT_MM &&
           c->kinc_imu_height_mm <= IMU_KINC_MAX_HEIGHT_MM);
    assert(k->entry_sign != 0 && (k->peak_cd > 0) == (k->entry_sign > 0));
    assert(abs((int)m->peak_hump_height_um -
               (int)geom_um(c->roll_track_width_mm, k->peak_cd)) <= 10);
    assert(abs(m->current_hump_height_um) <= (int)m->peak_hump_height_um + 10);
    double now_cd = k->stage2_q8 / 256.0 - base_roll_cd;
    if (fabs(now_cd) >= 1.0 && m->current_hump_height_um != 0)
        assert((m->current_hump_height_um > 0) == (now_cd * k->entry_sign > 0.0));
}

/* ---- Part A: one monitor at the production configuration ----
 * A sample carries body pitch and roll; odometry advances mm_per_tick each
 * 10 ms. Every roll-led completion is checked against the reference. */
typedef struct {
    imu_monitor_t m;
    imu_monitor_config_t c;
    uint64_t now;
    int32_t travel;
    kref_t ref;
    double ref_peak;          /* signed largest |reference - baseline| in the window */
    unsigned expect_mm;       /* reference height of the last roll-led completion */
    unsigned max_seen;
    int max_valid;
} rig_t;

typedef struct {
    unsigned tick, state, active, sequence, kind;
} transition_t;

static transition_t trace[64];
static unsigned trace_used, trace_tick;

static void rig_init(rig_t *r, unsigned track_mm)
{
    memset(r, 0, sizeof(*r));
    r->c = imu_monitor_default_config();
    r->c.use_encoder_height = 1;
    r->c.maximum_hump_duration_ms = 15000; /* as buddy4_init() */
    r->c.roll_track_width_mm = (uint16_t)track_mm;
    r->c.kinc_imu_height_mm = PROD_Z;
    imu_monitor_init(&r->m);
    trace_used = trace_tick = 0;
}

static void rig_check_completion(rig_t *r, int was_roll, int prev_valid, unsigned prev_peak)
{
    const imu_monitor_t *m = &r->m;
    if (m->hump_result.kind != HUMP_RESULT_COMPLETED) return;
    if (was_roll) {
        const imu_kinc_result_t *k = &m->kinc.last;
        assert(k->sequence == m->hump_result.sequence);
        assert(m->last_height_valid == (k->status == IMU_KINC_VALID));
        if (k->status == IMU_KINC_VALID) {
            assert(abs(abs(k->peak_cd) - (int)lround(fabs(r->ref_peak))) <= 2);
            assert(abs((int)k->height_um - (int)geom_um(r->c.roll_track_width_mm, k->peak_cd)) <= 10);
            assert(m->last_completed_hump_height_mm == (k->height_um + 500U) / 1000U);
            r->expect_mm = (geom_um(r->c.roll_track_width_mm, r->ref_peak) + 500U) / 1000U;
            assert_near(m->last_completed_hump_height_mm, r->expect_mm);
            /* The live peak at the last active sample IS the completed height. */
            assert(prev_valid && prev_peak == k->height_um);
        } else {
            assert(k->height_um == 0U && m->last_completed_hump_height_mm == 0U && !prev_valid);
        }
    } else {
        assert(m->kinc.last.sequence != m->hump_result.sequence); /* no KINc record */
    }
    if (m->last_height_valid && (!r->max_valid || m->last_completed_hump_height_mm > r->max_seen)) {
        r->max_seen = m->last_completed_hump_height_mm;
        r->max_valid = 1;
    }
    assert(m->maximum_height_valid == (unsigned)r->max_valid);
    if (r->max_valid) assert(m->maximum_hump_height_mm == r->max_seen);
}

static void tilt(rig_t *r, double pitch_deg, double roll_deg, int count, int mm_per_tick)
{
    const double radians = PI / 180.0;
    for (int i = 0; i < count; ++i) {
        imu_sample_t s;
        memset(&s, 0, sizeof(s));
        r->now += 10000;
        r->travel += mm_per_tick;
        s.valid = 1;
        s.timestamp_us = r->now;
        s.ax_mg = (int)lround(-1000.0 * sin(pitch_deg * radians));
        s.ay_mg = (int)lround(1000.0 * cos(pitch_deg * radians) * sin(roll_deg * radians));
        s.az_mg = (int)lround(1000.0 * cos(pitch_deg * radians) * cos(roll_deg * radians));
        s.mx_mgauss = 500;
        s.odometry.valid = 1;
        s.odometry.timestamp_us = r->now;
        s.odometry.left_counts_per_metre = s.odometry.right_counts_per_metre = 1000;
        s.odometry.left_count = s.odometry.right_count = (uint32_t)r->travel;
        int was_init = r->m.initialized, was_active = r->m.hump_sequence_active;
        int was_roll = r->m.terrain_rise_axis_roll, prev_valid = r->m.height_valid;
        unsigned prev_peak = r->m.peak_hump_height_um;
        uint32_t seq = r->m.hump_result.sequence;
        int32_t base = r->m.terrain_base_roll_cd;
        assert(imu_monitor_update(&r->m, &r->c, &s));
        kref_step(&r->ref, r->c.kinc_imu_height_mm, r->m.roll_cd, 10000U, !was_init);
        if (r->m.hump_sequence_active) {
            double d = r->ref.s2 - base;
            if (!was_active || fabs(d) > fabs(r->ref_peak)) r->ref_peak = d;
            assert_live_kinc(&r->m, &r->c, base);
        }
        if (was_active && !r->m.hump_sequence_active && r->m.hump_result.sequence != seq)
            rig_check_completion(r, was_roll, prev_valid, prev_peak);
        ++trace_tick;
        transition_t now = {trace_tick, r->m.hump_state, r->m.hump_sequence_active,
                            r->m.hump_result.sequence, r->m.hump_result.kind};
        if (!trace_used || trace[trace_used - 1].state != now.state ||
            trace[trace_used - 1].active != now.active ||
            trace[trace_used - 1].sequence != now.sequence) {
            assert(trace_used < sizeof(trace) / sizeof(trace[0]));
            trace[trace_used++] = now;
        }
    }
}

/* Level baseline, then one side on the hump at a fixed body pose, then level
 * long enough for the delayed descent and the 1.2 s completion gate. */
static void one_sided(rig_t *r, double pitch_deg, double roll_deg, int on_hump_ticks)
{
    tilt(r, 0, 0, 100, 2);
    tilt(r, pitch_deg, roll_deg, on_hump_ticks, 2);
    tilt(r, 0, 0, 160, 2);
}

/* Full-width ramp: pitch-led, needs a real nose-down reversal to descend. */
static void pitch_ramp(rig_t *r, double pitch_deg, int ticks)
{
    tilt(r, 0, 0, 100, 2);
    tilt(r, pitch_deg, 0, ticks, 2);
    tilt(r, -pitch_deg, 0, ticks, 2);
    tilt(r, 0, 0, 160, 2);
}

/* A stepped one-sided crossing: 7 deg, 4 deg, 1 deg, level. */
static void crossing(unsigned track_mm, unsigned z, int sign, unsigned *complete,
                     unsigned *height, unsigned *inclines, unsigned *descents)
{
    rig_t r;
    rig_init(&r, track_mm);
    r.c.kinc_imu_height_mm = (uint16_t)z;
    tilt(&r, 0, 0, 100, 2);
    tilt(&r, 0, sign * 7.0, 35, 2);
    *inclines = r.m.hump_state == IMU_HUMP_CLIMBING;
    tilt(&r, 0, sign * 4.0, 20, 2);
    tilt(&r, 0, sign * 1.0, 30, 2);
    *descents = r.m.hump_state == IMU_HUMP_DESCENDING;
    tilt(&r, 0, 0, 150, 2);
    *complete = r.m.completed_hump_count;
    *height = r.m.maximum_hump_height_mm;
    printf("track=%u z=%u sign=%d completed=%u last_valid=%u max_valid=%u height_mm=%u "
           "(static 7 deg: %u mm) states=%u/%u incomplete=%u\n",
           track_mm, z, sign, *complete, r.m.last_height_valid, r.m.maximum_height_valid,
           *height, roll_mm(track_mm, 7.0), *inclines, *descents, r.m.hump_result.incomplete_count);
    assert(r.m.hump_result.incomplete_count == 0);
    if (track_mm && z) {
        assert(r.m.maximum_height_valid && r.m.last_height_valid);
        assert(r.m.kinc.last.status == IMU_KINC_VALID);
        /* A low-pass of an input bounded by 7 deg cannot exceed 7 deg. */
        assert(*height > 0U && *height <= roll_mm(track_mm, 7.0) + 1U);
    } else {
        /* No wheel spacing, or no IMU height: unavailable, never a fallback. */
        assert(!r.m.maximum_height_valid && !r.m.last_height_valid);
        assert(r.m.last_completed_hump_height_mm == 0U);
        assert(r.m.kinc.last.status == (z ? IMU_KINC_INVALID_RANGE : IMU_KINC_DISABLED));
    }
}

/* Both sides, coupled caster-like pitch, and a roll-led hump whose pitch
 * integral is LARGER than the roll estimate. The maximum must come only from
 * the selected (KINc) result, never from the pitch integral. */
static void test_selected_result_sets_last_and_maximum(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        rig_t r;
        rig_init(&r, 145);
        one_sided(&r, -2.9, sign * 4.0, 60); /* nose-down pitch, as on a caster chassis */
        assert(r.m.completed_hump_count == 1 && r.m.hump_result.incomplete_count == 0);
        assert(r.m.last_height_valid && r.m.maximum_height_valid);
        assert_near(r.m.last_completed_hump_height_mm, r.expect_mm);
        assert(r.m.last_completed_hump_height_mm <= roll_mm(145, 4.0));
        assert(r.m.maximum_hump_height_mm == r.m.last_completed_hump_height_mm);

        rig_init(&r, 145);
        one_sided(&r, 3.0, sign * 4.0, 150); /* nose-up pitch for 300 mm of travel */
        unsigned pitch_mm = (r.m.distance_height.peak_um + 500U) / 1000U;
        printf("B1 sign=%d: pitch integral=%u mm, KINc result last=%u max=%u (static 4 deg: %u mm)\n",
               sign, pitch_mm, r.m.last_completed_hump_height_mm, r.m.maximum_hump_height_mm,
               roll_mm(145, 4.0));
        assert(pitch_mm >= r.expect_mm + 3U); /* the scenario really exercises B1 */
        assert(r.m.completed_hump_count == 1 && r.m.last_height_valid && r.m.maximum_height_valid);
        assert_near(r.m.last_completed_hump_height_mm, r.expect_mm);
        assert(r.m.maximum_hump_height_mm == r.m.last_completed_hump_height_mm);
    }
}

/* An unavailable KINc result keeps the previous valid maximum, reports "last"
 * as unavailable (0), and falls back to nothing: no other roll estimate, no
 * pitch integral, no earlier value. */
static void test_invalid_result_preserves_maximum(void)
{
    for (int variant = 0; variant < 3; ++variant) {
        rig_t r;
        rig_init(&r, 145);
        one_sided(&r, 0, 4.0, 60);
        unsigned first = r.m.maximum_hump_height_mm;
        assert(r.m.maximum_height_valid && r.m.last_height_valid && first > 0);

        if (variant == 0) r.c.roll_track_width_mm = 0;      /* INVALID_RANGE */
        if (variant == 1) r.c.kinc_imu_height_mm = 0;       /* DISABLED */
        if (variant == 2) r.c.kinc_imu_height_mm = 301;     /* DISABLED (out of range) */
        one_sided(&r, 3.0, -4.0, 150);
        assert(r.m.completed_hump_count == 2 && r.m.hump_result.incomplete_count == 0);
        assert(r.m.distance_height.peak_um > (first + 3U) * 1000U);
        assert(!r.m.last_height_valid && r.m.last_completed_hump_height_mm == 0);
        assert(r.m.maximum_height_valid && r.m.maximum_hump_height_mm == first);
        assert(!r.m.height_valid);
        assert(r.m.kinc.last.status == (variant ? IMU_KINC_DISABLED : IMU_KINC_INVALID_RANGE));
        assert(r.m.kinc.last.height_um == 0U);
    }
}

/* Repeated humps of different heights, both sides and one pitch-led ramp.
 * "Last" follows each crossing; the maximum only rises. */
static void test_repeated_humps(void)
{
    rig_t r;
    rig_init(&r, 145);
    one_sided(&r, -2.9, 4.0, 60);
    unsigned a = r.m.last_completed_hump_height_mm;
    assert_near(a, r.expect_mm);
    assert(r.m.maximum_hump_height_mm == a);

    one_sided(&r, -4.3, -6.0, 60);
    unsigned b = r.m.last_completed_hump_height_mm;
    assert_near(b, r.expect_mm);
    assert(b > a && r.m.maximum_hump_height_mm == b);

    one_sided(&r, -2.5, 3.5, 60);
    unsigned c = r.m.last_completed_hump_height_mm;
    assert_near(c, r.expect_mm);
    assert(c < b && r.m.maximum_hump_height_mm == b);

    pitch_ramp(&r, 5.0, 40); /* pitch-led: the pitch + encoder result is selected */
    unsigned d = r.m.last_completed_hump_height_mm;
    assert(d == (r.m.distance_height.peak_um + 500U) / 1000U && d > 0 && d < b);
    assert(r.m.maximum_hump_height_mm == b);

    assert(r.m.completed_hump_count == 4 && r.m.hump_result.incomplete_count == 0);
    assert(r.m.last_height_valid && r.m.maximum_height_valid);
    printf("repeated: last=%u,%u,%u,%u mm max=%u mm\n", a, b, c, d, r.m.maximum_hump_height_mm);
}

/* The height configuration cannot change detection. The full state/latch/
 * result transition trace is identical with roll height on or off. */
static unsigned record_trace(unsigned track_mm, unsigned z, transition_t *out)
{
    rig_t r;
    rig_init(&r, track_mm);
    r.c.kinc_imu_height_mm = (uint16_t)z;
    one_sided(&r, -2.9, 4.0, 60);
    one_sided(&r, 3.0, -4.0, 150);
    pitch_ramp(&r, 5.0, 40);
    memcpy(out, trace, trace_used * sizeof(trace[0]));
    return trace_used;
}

static void test_state_transitions_unchanged(void)
{
    static transition_t with_roll[64], other[64];
    unsigned n = record_trace(145, PROD_Z, with_roll);
    static const unsigned tracks[] = {0U, 145U, 0U}, zs[] = {PROD_Z, 0U, 0U};
    for (unsigned v = 0; v < 3; ++v) {
        assert(n == record_trace(tracks[v], zs[v], other));
        assert(memcmp(with_roll, other, n * sizeof(with_roll[0])) == 0);
    }
    unsigned climbs = 0, descents = 0, completions = 0;
    for (unsigned i = 1; i < n; ++i) {
        if (with_roll[i].active && !with_roll[i - 1].active) {
            assert(with_roll[i].state == IMU_HUMP_CLIMBING);
            ++climbs;
        }
        if (with_roll[i].active && with_roll[i].state == IMU_HUMP_DESCENDING &&
            with_roll[i - 1].state == IMU_HUMP_CLIMBING)
            ++descents;
        if (with_roll[i].sequence != with_roll[i - 1].sequence) {
            assert(with_roll[i].kind == HUMP_RESULT_COMPLETED && !with_roll[i].active);
            assert(with_roll[i].state == IMU_HUMP_IDLE);
            ++completions;
        }
    }
    assert(climbs == 3 && descents == 3 && completions == 3);
    printf("transitions: %u identical entries for roll height on/off and IMU height on/off\n", n);
}

/* ---- Part B: eight monitors in lockstep, one per IMU height ----
 * [0] z = 0 (roll-led heights unavailable) and [1..7] z = 90..180 mm in
 * 15 mm steps, around the approximate 135 mm mounting height. After EVERY
 * sample the detector state of all eight must be byte-identical, and every
 * roll-led result of every monitor is checked against its own reference. */
#define KRIGS 8
#define KPROD 4 /* z = 135 */
static const uint16_t kinc_z[KRIGS] = {0U, 90U, 105U, 120U, 135U, 150U, 165U, 180U};

typedef struct {
    double rise_mm, hold_mm, fall_mm; /* roll profile along the travel */
    double peak_deg, pitch_deg, speed_mm_s;
    double noise_deg, spike_deg, rock_deg, rock_hz;
    unsigned spike_every, drop_every;
    uint32_t dt_us, jitter_us, gap_after_ms, gap_us;
    double lead_s, tail_s;
} kscene_t;

typedef struct {
    imu_monitor_t m[KRIGS];
    imu_monitor_config_t c[KRIGS];
    uint64_t now, last_fed_us;
    double travel_mm;
    uint32_t lcg;
    unsigned index, window_samples;
    kref_t ref[KRIGS];
    double ref_window_peak[KRIGS];  /* signed, largest |reference - baseline| */
    double ref_global_peak[KRIGS];  /* largest |reference - baseline| since hump start */
    double in_lo[KRIGS], in_hi[KRIGS]; /* filter input range since its last restart */
    double raw_window_peak;         /* instantaneous filtered roll, |. - baseline| */
    uint32_t raw_peak_us;           /* its offset from the window start */
    uint64_t window_start_us;
    int32_t window_base;
    int global_on;
    int32_t global_base;
    int config_changed;             /* the configuration changed on this sample */
    unsigned max_seen[KRIGS];
    int max_valid[KRIGS];
    unsigned roll_results, pitch_results, incomplete_results;
} krig_t;

static void krig_init(krig_t *r)
{
    memset(r, 0, sizeof(*r));
    r->now = UINT64_C(5000000);
    r->last_fed_us = r->now;
    r->lcg = 12345U;
    for (unsigned i = 0; i < KRIGS; ++i) {
        r->c[i] = imu_monitor_default_config();
        r->c[i].use_encoder_height = 1;
        r->c[i].maximum_hump_duration_ms = 15000; /* as buddy4_init() */
        r->c[i].roll_track_width_mm = 111;        /* as buddy4_init() */
        r->c[i].kinc_imu_height_mm = kinc_z[i];
        imu_monitor_init(&r->m[i]);
    }
}

static double knoise(krig_t *r)
{
    r->lcg = r->lcg * 1664525U + 1013904223U;
    return (double)(r->lcg >> 8) / 8388608.0 - 1.0; /* [-1, 1) */
}

/* The contract for one monitor's completed roll-led crossing. */
static void check_roll_result(const krig_t *r, unsigned i, int prev_valid, unsigned prev_peak)
{
    const imu_monitor_t *m = &r->m[i];
    const imu_kinc_result_t *k = &m->kinc.last;
    assert(k->sequence == m->hump_result.sequence);
    assert(k->imu_height_mm == r->c[i].kinc_imu_height_mm);
    assert(k->samples == (r->window_samples > 65535U ? 65535U : r->window_samples));
    assert(m->last_height_valid == (k->status == IMU_KINC_VALID));
    if (k->status == IMU_KINC_VALID) {
        assert(k->height_um > 0U &&
               abs((int)k->height_um - (int)geom_um(r->c[i].roll_track_width_mm, k->peak_cd)) <= 10);
        assert(m->last_completed_hump_height_mm == (k->height_um + 500U) / 1000U);
        assert(k->entry_sign != 0 && (k->peak_cd > 0) == (k->entry_sign > 0));
    } else {
        assert(k->height_um == 0U && m->last_completed_hump_height_mm == 0U);
    }
    if (i == 0) assert(k->status == IMU_KINC_DISABLED);
    if (!r->config_changed) {
        /* Live value at the last active sample == the completed result. */
        assert(prev_valid == (k->status == IMU_KINC_VALID));
        if (prev_valid) assert(prev_peak == k->height_um);
    }
}

static void kfeed_at(krig_t *r, double pitch_deg, double roll_deg)
{
    const double rad = PI / 180.0;
    imu_sample_t s;
    memset(&s, 0, sizeof(s));
    s.valid = 1;
    s.timestamp_us = r->now;
    s.ax_mg = (int)lround(-1000.0 * sin(pitch_deg * rad));
    s.ay_mg = (int)lround(1000.0 * cos(pitch_deg * rad) * sin(roll_deg * rad));
    s.az_mg = (int)lround(1000.0 * cos(pitch_deg * rad) * cos(roll_deg * rad));
    s.mx_mgauss = 500;
    s.odometry.valid = 1;
    s.odometry.timestamp_us = r->now;
    s.odometry.left_counts_per_metre = s.odometry.right_counts_per_metre = 10000; /* 0.1 mm */
    s.odometry.left_count = s.odometry.right_count = (uint32_t)floor(r->travel_mm * 10.0);
    const imu_monitor_t *m0 = &r->m[0];
    int was_init = m0->initialized, was_active = m0->hump_sequence_active;
    int was_roll = m0->terrain_rise_axis_roll;
    uint32_t seq = m0->hump_result.sequence;
    int32_t base = m0->terrain_base_roll_cd;
    uint64_t dt = r->now - r->last_fed_us;
    int prev_valid[KRIGS], prev_last_valid[KRIGS], prev_max_valid[KRIGS];
    unsigned prev_peak[KRIGS], prev_last[KRIGS], prev_max[KRIGS];
    for (unsigned i = 0; i < KRIGS; ++i) {
        prev_valid[i] = r->m[i].height_valid;
        prev_peak[i] = r->m[i].peak_hump_height_um;
        prev_last_valid[i] = r->m[i].last_height_valid;
        prev_last[i] = r->m[i].last_completed_hump_height_mm;
        prev_max_valid[i] = r->m[i].maximum_height_valid;
        prev_max[i] = r->m[i].maximum_hump_height_mm;
    }
    for (unsigned i = 0; i < KRIGS; ++i) {
        assert(imu_monitor_update(&r->m[i], &r->c[i], &s));
        if (i) assert_same_detector(&r->m[0], &r->m[i]);
    }
    r->last_fed_us = r->now;
    /* Outside an active roll-led crossing the live outputs come from the
     * pitch path (or are cleared), so they are identical for every z. */
    if (!(m0->hump_sequence_active && m0->terrain_rise_axis_roll)) {
        for (unsigned i = 1; i < KRIGS; ++i)
            assert(r->m[i].height_valid == m0->height_valid &&
                   r->m[i].current_hump_height_um == m0->current_hump_height_um &&
                   r->m[i].peak_hump_height_um == m0->peak_hump_height_um);
    }
    for (unsigned i = 0; i < KRIGS; ++i) {
        double x = r->m[i].roll_cd;
        if (kref_step(&r->ref[i], r->c[i].kinc_imu_height_mm, x, dt,
                      !was_init || dt > r->c[i].maximum_dt_us)) {
            r->in_lo[i] = r->in_hi[i] = x;
        }
        if (x < r->in_lo[i]) r->in_lo[i] = x;
        if (x > r->in_hi[i]) r->in_hi[i] = x;
        assert_live_kinc(&r->m[i], &r->c[i], base);
        if (i == 0 && m0->hump_sequence_active && m0->terrain_rise_axis_roll)
            assert(!m0->height_valid); /* z = 0: never a roll-led height */
    }
    if (m0->hump_sequence_active) {
        if (!was_active) {
            r->window_samples = 0U;
            r->window_start_us = r->now;
            r->window_base = base;
        }
        uint32_t offset = (uint32_t)(r->now - r->window_start_us);
        double raw = fabs((double)m0->roll_cd - base);
        if (!was_active || raw > r->raw_window_peak) {
            r->raw_window_peak = raw;
            r->raw_peak_us = offset;
        }
        for (unsigned i = 0; i < KRIGS; ++i) {
            double d = r->ref[i].s2 - base;
            if (!was_active || fabs(d) > fabs(r->ref_window_peak[i])) r->ref_window_peak[i] = d;
        }
        ++r->window_samples;
    }
    if (r->global_on) {
        for (unsigned i = 0; i < KRIGS; ++i) {
            double g = fabs(r->ref[i].s2 - r->global_base);
            if (g > r->ref_global_peak[i]) r->ref_global_peak[i] = g;
        }
    }
    if (was_active && !m0->hump_sequence_active && m0->hump_result.sequence != seq) {
        if (m0->hump_result.kind == HUMP_RESULT_COMPLETED) {
            if (was_roll) {
                for (unsigned i = 0; i < KRIGS; ++i) check_roll_result(r, i, prev_valid[i], prev_peak[i]);
                ++r->roll_results;
            } else {
                for (unsigned i = 0; i < KRIGS; ++i) {
                    assert(r->m[i].kinc.last.sequence != m0->hump_result.sequence);
                    assert(r->m[i].last_height_valid == m0->last_height_valid &&
                           r->m[i].last_completed_hump_height_mm == m0->last_completed_hump_height_mm);
                }
                ++r->pitch_results;
            }
            for (unsigned i = 0; i < KRIGS; ++i) {
                const imu_monitor_t *m = &r->m[i];
                if (m->last_height_valid &&
                    (!r->max_valid[i] || m->last_completed_hump_height_mm > r->max_seen[i])) {
                    r->max_seen[i] = m->last_completed_hump_height_mm;
                    r->max_valid[i] = 1;
                }
                assert(m->maximum_height_valid == (unsigned)r->max_valid[i]);
                if (r->max_valid[i]) assert(m->maximum_hump_height_mm == r->max_seen[i]);
            }
        } else {
            /* Incomplete: no KINc record; last and maximum unchanged. */
            for (unsigned i = 0; i < KRIGS; ++i) {
                const imu_monitor_t *m = &r->m[i];
                assert(m->kinc.last.sequence != m0->hump_result.sequence);
                assert(m->last_height_valid == (unsigned)prev_last_valid[i] &&
                       m->last_completed_hump_height_mm == prev_last[i] &&
                       m->maximum_height_valid == (unsigned)prev_max_valid[i] &&
                       m->maximum_hump_height_mm == prev_max[i]);
            }
            ++r->incomplete_results;
        }
    }
    r->config_changed = 0;
}

/* One sample interval: jitter, dropped samples and one optional gap. */
static void kstep(krig_t *r, const kscene_t *sc, double pitch_deg, double roll_deg, uint32_t extra_us)
{
    uint32_t dt = sc->dt_us;
    if (sc->jitter_us) dt = (uint32_t)((int32_t)dt + (int32_t)lround(knoise(r) * sc->jitter_us));
    dt += extra_us;
    r->now += dt;
    r->travel_mm += sc->speed_mm_s * dt / 1e6;
    ++r->index;
    if (sc->drop_every && r->index % sc->drop_every == 0U) return; /* sample missing */
    double t = (double)r->now / 1e6;
    roll_deg += sc->noise_deg * knoise(r);
    if (sc->spike_every && r->index % sc->spike_every == 0U) roll_deg += sc->spike_deg;
    roll_deg += sc->rock_deg * sin(2.0 * PI * sc->rock_hz * t);
    kfeed_at(r, pitch_deg, roll_deg);
}

static double kprofile(const kscene_t *sc, double x)
{
    if (x <= 0.0) return 0.0;
    if (x < sc->rise_mm) return 0.5 * (1.0 - cos(PI * x / sc->rise_mm));
    x -= sc->rise_mm;
    if (x < sc->hold_mm) return 1.0;
    x -= sc->hold_mm;
    if (x < sc->fall_mm) return 0.5 * (1.0 + cos(PI * x / sc->fall_mm));
    return 0.0;
}

static void kready(krig_t *r, const kscene_t *sc)
{
    uint64_t limit = r->now + UINT64_C(5000000);
    while (!r->m[0].terrain_ready && r->now < limit) kstep(r, sc, 0, 0, 0);
    assert(r->m[0].terrain_ready);
}

/* Level until the detector's baseline is ready, lead_s more, the hump, then
 * level for tail_s (>= the 1.2 s completion gate). Returns hump start time. */
static uint64_t krun(krig_t *r, const kscene_t *sc)
{
    kready(r, sc);
    uint64_t until = r->now + (uint64_t)(sc->lead_s * 1e6);
    while (r->now < until) kstep(r, sc, 0, 0, 0);
    uint64_t start = r->now;
    double x0 = r->travel_mm, length = sc->rise_mm + sc->hold_mm + sc->fall_mm;
    int gap_done = sc->gap_us == 0U;
    r->global_on = 1;
    r->global_base = r->m[0].terrain_base_roll_cd;
    for (unsigned i = 0; i < KRIGS; ++i) r->ref_global_peak[i] = 0.0;
    while (r->travel_mm - x0 < length) {
        double f = kprofile(sc, r->travel_mm - x0);
        uint32_t extra = 0U;
        if (!gap_done && r->now - start >= (uint64_t)sc->gap_after_ms * 1000U) {
            extra = sc->gap_us;
            gap_done = 1;
        }
        kstep(r, sc, sc->pitch_deg * f, sc->peak_deg * f, extra);
    }
    until = r->now + (uint64_t)(sc->tail_s * 1e6);
    while (r->now < until) kstep(r, sc, 0, 0, 0);
    r->global_on = 0;
    return start;
}

static kscene_t kscene(double peak_deg, double speed_mm_s)
{
    kscene_t sc;
    memset(&sc, 0, sizeof(sc));
    sc.rise_mm = 25.0; sc.hold_mm = 15.0; sc.fall_mm = 25.0;
    sc.peak_deg = peak_deg; sc.pitch_deg = -0.4 * fabs(peak_deg); /* caster-like nose-down */
    sc.speed_mm_s = speed_mm_s; sc.dt_us = 10000U; sc.tail_s = 1.6;
    return sc;
}

/* The last result was a completed roll-led crossing; returns z=135's result. */
static const imu_kinc_result_t *kcompleted(const krig_t *r, unsigned completions)
{
    const imu_monitor_t *m = &r->m[0];
    assert(m->completed_hump_count == completions);
    assert(m->hump_result.kind == HUMP_RESULT_COMPLETED);
    for (unsigned i = 0; i < KRIGS; ++i) assert(r->m[i].kinc.last.sequence == m->hump_result.sequence);
    return &r->m[KPROD].kinc.last;
}

/* Every z: VALID, equal to its double reference, and within the range of
 * the filter's input since its last restart. Each stage computes y += a(x-y)
 * with 0 < a <= 1, so the output is a weighted average of past inputs with
 * non-negative weights summing to 1: it cannot leave the input's range
 * (+/-1 cd per stage for integer rounding). */
static void kcheck_all_valid(const krig_t *r)
{
    for (unsigned i = 1; i < KRIGS; ++i) {
        const imu_kinc_result_t *k = &r->m[i].kinc.last;
        assert(k->status == IMU_KINC_VALID && r->m[i].last_height_valid);
        assert(fabs(fabs((double)k->peak_cd) - fabs(r->ref_window_peak[i])) <= 2.0);
        assert((k->peak_cd > 0) == (r->ref_window_peak[i] > 0.0));
        double bound = fmax(fabs(r->in_hi[i] - r->window_base), fabs(r->in_lo[i] - r->window_base));
        assert(abs(k->peak_cd) <= (int)lround(bound) + 2);
    }
}

/* Larger z => no larger peak. For tau2 >= tau1, (1 + tau1 s)/(1 + tau2 s) =
 * tau1/tau2 + (1 - tau1/tau2)/(1 + tau2 s): a non-negative kernel of unit
 * area (also for the sampled filter at a fixed interval), so the tau2 output
 * is a weighted average of the tau1 output and cannot exceed tau1's largest
 * excursion since the hump began. Regular intervals only. */
static void kcheck_z_monotonic(const krig_t *r)
{
    for (unsigned i = 1; i + 1U < KRIGS; ++i)
        assert(abs(r->m[i + 1U].kinc.last.peak_cd) <= (int)lround(r->ref_global_peak[i]) + 4);
}

/* Cases 1-2: the default configuration has no roll height; an unset or
 * out-of-range IMU height makes every roll-led height unavailable without
 * rejecting samples; a pitch-led crossing produces no KINc record and the
 * same pitch result for every z. */
static void test_kinc_config_and_identity(void)
{
    assert(imu_monitor_default_config().kinc_imu_height_mm == 0U);
    assert(imu_monitor_default_config().roll_track_width_mm == 0U);
    krig_t r;
    krig_init(&r);
    kscene_t sc = kscene(7.0, 100.0);
    krun(&r, &sc);
    const imu_kinc_result_t *k = kcompleted(&r, 1);
    kcheck_all_valid(&r);
    assert(r.m[0].kinc.last.status == IMU_KINC_DISABLED && !r.m[0].last_height_valid);
    assert(r.m[0].kinc.filter_height_mm == 0U && !r.m[0].maximum_height_valid);
    static const uint16_t bad[] = {1U, 9U, 301U, 65535U};
    for (unsigned b = 0; b < sizeof(bad) / sizeof(bad[0]); ++b) {
        krig_init(&r);
        imu_monitor_config_set_kinc_imu_height_mm(&r.c[1], bad[b]);
        krun(&r, &sc);
        assert(r.m[1].kinc.last.status == IMU_KINC_DISABLED && !r.m[1].last_height_valid);
        /* 9-bit field: 1, 9 and 301 are stored exactly; 65535 is stored as 511,
         * which is still outside 10..300, so KINc stays disabled exactly as
         * before. Only the echoed value changes (65535 -> 511). */
        unsigned stored = bad[b] > IMU_CONFIG_9BIT_MAX ? IMU_CONFIG_9BIT_MAX : bad[b];
        assert(r.c[1].kinc_imu_height_mm == stored);
        assert(r.m[1].kinc.last.imu_height_mm == stored && r.m[1].kinc.filter_height_mm == 0U);
    }
    krig_init(&r);
    krun(&r, &sc);
    uint32_t roll_sequence = r.m[1].kinc.last.sequence;
    kscene_t ramp = kscene(0.0, 200.0); /* full-width ramp, as pitch_ramp() */
    kready(&r, &ramp);
    for (int i = 0; i < 40; ++i) kstep(&r, &ramp, 5.0, 0, 0);
    for (int i = 0; i < 40; ++i) kstep(&r, &ramp, -5.0, 0, 0);
    for (int i = 0; i < 160; ++i) kstep(&r, &ramp, 0, 0, 0);
    assert(r.m[0].completed_hump_count == 2 && r.pitch_results == 1);
    assert(r.m[0].hump_result.sequence != roll_sequence && r.m[1].kinc.last.sequence == roll_sequence);
    assert(r.m[KPROD].last_height_valid && r.m[KPROD].last_completed_hump_height_mm > 0U);
    printf("KINc 1-2: default no roll height; z=0/1/9/301/65535 -> unavailable; 8 monitors "
           "identical detection; pitch-led: same pitch result for every z (z=135 peak %.2f deg)\n",
           k->peak_cd / 100.0);
}

/* Case 3: a crossing that begins on the first sample after the baseline is
 * ready, straight after calibration, gives the same KINc result as one after
 * a long settled lead: the filter starts from the first roll, no warm-up. */
static void test_kinc_first_hump_after_calibration(void)
{
    krig_t r;
    krig_init(&r);
    imu_accel_calibration_t cal;
    imu_accel_calibration_begin(&cal);
    for (int i = 0; i < 200; ++i) {
        imu_sample_t s;
        memset(&s, 0, sizeof(s));
        s.valid = 1;
        s.ax_mg = 12; s.ay_mg = 30; s.az_mg = 1005; /* bias, as on the bench */
        assert(imu_accel_calibration_add(&cal, &s));
    }
    for (unsigned i = 0; i < KRIGS; ++i) assert(imu_accel_calibration_finish(&r.m[i], &cal));
    kscene_t sc = kscene(7.0, 100.0);
    sc.lead_s = 0.0;
    r.travel_mm = 0.0;
    kstep(&r, &sc, 0, 1.5, 0);
    for (unsigned i = 1; i < KRIGS; ++i) {
        assert(r.m[i].kinc.filter_height_mm == kinc_z[i]);
        assert(r.m[i].kinc.stage1_q8 == r.m[i].roll_cd * 256 &&
               r.m[i].kinc.stage2_q8 == r.m[i].roll_cd * 256);
    }
    uint64_t start = krun(&r, &sc);
    kcompleted(&r, 1);
    kcheck_all_valid(&r);
    krig_t late;
    krig_init(&late);
    for (unsigned i = 0; i < KRIGS; ++i) assert(imu_accel_calibration_finish(&late.m[i], &cal));
    kscene_t settled = sc;
    settled.lead_s = 10.0;
    /* Same first sample, so the tilt filter's integer dead band (up to ~3 cd)
     * settles identically and only KINc warm-up could differ. */
    kstep(&late, &settled, 0, 1.5, 0);
    krun(&late, &settled);
    kcompleted(&late, 1);
    for (unsigned i = 1; i < KRIGS; ++i) {
        assert(abs(r.m[i].kinc.last.peak_cd - late.m[i].kinc.last.peak_cd) <= 1);
        assert_near(r.m[i].last_completed_hump_height_mm, late.m[i].last_completed_hump_height_mm);
    }
    /* Pre-existing (unchanged): a hump before the 500 ms level baseline is
     * ready is not detected, so there is no result at all. */
    krig_t early;
    krig_init(&early);
    kscene_t soon = sc;
    for (int i = 0; i < 20; ++i) kstep(&early, &soon, 0, 0, 0);
    double x0 = early.travel_mm;
    while (early.travel_mm - x0 < 65.0) {
        double f = kprofile(&soon, early.travel_mm - x0);
        kstep(&early, &soon, soon.pitch_deg * f, soon.peak_deg * f, 0);
    }
    for (int i = 0; i < 160; ++i) kstep(&early, &soon, 0, 0, 0);
    assert(early.m[0].completed_hump_count == 0);
    for (unsigned i = 0; i < KRIGS; ++i)
        assert(early.m[i].kinc.last.status == IMU_KINC_NONE && !early.m[i].last_height_valid);
    printf("KINc 3: first hump %.2f s after calibration == settled at every z (z=135: %.2f vs "
           "%.2f deg); hump before baseline ready: not detected (pre-existing)\n",
           (double)(start - UINT64_C(5000000)) / 1e6, r.m[KPROD].kinc.last.peak_cd / 100.0,
           late.m[KPROD].kinc.last.peak_cd / 100.0);
}

/* Cases 4-5: short/long humps, slow/fast crossings. A long plateau is kept;
 * a short crest is attenuated (the documented KINc trade-off). */
static void test_kinc_lengths_and_speeds(void)
{
    static const struct { double rise, hold, fall, speed; int crest_first; const char *name; } cases[] = {
        {25.0, 100.0, 25.0, 50.0, 0, "long, slow"},
        {25.0, 100.0, 25.0, 400.0, 0, "long, fast"},
        {20.0, 0.0, 20.0, 30.0, 0, "short, slow"},
        {12.0, 0.0, 12.0, 30.0, 1, "very short, slow"},
        {20.0, 0.0, 20.0, 250.0, 0, "short, fast"},
        {25.0, 15.0, 25.0, 600.0, 0, "medium, very fast"},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        krig_t r;
        krig_init(&r);
        kscene_t sc = kscene(7.0, cases[i].speed);
        sc.rise_mm = cases[i].rise; sc.hold_mm = cases[i].hold; sc.fall_mm = cases[i].fall;
        krun(&r, &sc);
        const imu_kinc_result_t *k = kcompleted(&r, 1);
        kcheck_all_valid(&r);
        kcheck_z_monotonic(&r);
        double raw = r.raw_window_peak;
        if (cases[i].crest_first) {
            /* Pre-existing (unchanged): activation needs 10 mm of travel after
             * the 3 deg entry cue, so on a short, slow hump the crest passes
             * BEFORE the window opens; the instantaneous roll peaks at the
             * window's first sample, below the 7 deg crest. KINc's lag still
             * carries part of the crest into the window; the input-range bound
             * above (KINc <= the 7 deg crest) is the guaranteed property. */
            assert(r.raw_peak_us == 0U && raw < 700.0 - 100.0);
        }
        if (cases[i].hold >= 100.0 && cases[i].speed <= 50.0)
            for (unsigned z = 1; z < KRIGS; ++z) assert(raw - abs(r.m[z].kinc.last.peak_cd) <= 3.0);
        printf("KINc 4-5 %-17s: %4.0f ms, instantaneous roll %.2f deg | KINc z=90 %.2f, "
               "z=135 %.2f deg %.2f mm, z=180 %.2f deg%s\n", cases[i].name,
               (double)k->duration_ms, raw / 100.0, r.m[1].kinc.last.peak_cd / 100.0,
               k->peak_cd / 100.0, k->height_um / 1000.0, r.m[KRIGS - 1].kinc.last.peak_cd / 100.0,
               cases[i].crest_first ? "  [crest before activation: true 7.00 deg]" : "");
    }
}

/* Case 6: left and right roll are exact mirror images. */
static void test_kinc_left_right(void)
{
    krig_t side[2];
    for (int s = 0; s < 2; ++s) {
        krig_init(&side[s]);
        kscene_t sc = kscene(s ? -7.0 : 7.0, 120.0);
        krun(&side[s], &sc);
        kcompleted(&side[s], 1);
        kcheck_all_valid(&side[s]);
        kcheck_z_monotonic(&side[s]);
    }
    for (unsigned i = 1; i < KRIGS; ++i) {
        const imu_kinc_result_t *a = &side[0].m[i].kinc.last, *b = &side[1].m[i].kinc.last;
        assert(a->peak_cd > 0 && b->peak_cd < 0 && a->entry_sign == 1 && b->entry_sign == -1);
        assert(abs(a->peak_cd + b->peak_cd) <= 1);
        assert(a->height_um + 20U >= b->height_um && b->height_um + 20U >= a->height_um);
        assert(side[0].m[i].last_completed_hump_height_mm == side[1].m[i].last_completed_hump_height_mm);
    }
    const imu_kinc_result_t *l = &side[0].m[KPROD].kinc.last, *rr = &side[1].m[KPROD].kinc.last;
    printf("KINc 6: z=135 left %.2f deg / right %.2f deg -> %.2f / %.2f mm (mirror at every z)\n",
           l->peak_cd / 100.0, rr->peak_cd / 100.0, l->height_um / 1000.0, rr->height_um / 1000.0);
}

/* Case 7: noise, spikes and rocking: detection identical (checked per
 * sample), KINc tracks its reference, and a spike moves KINc far less than it
 * moves the instantaneous roll maximum. */
static void test_kinc_noise_spikes_rocking(void)
{
    krig_t clean;
    krig_init(&clean);
    kscene_t base = kscene(7.0, 100.0);
    krun(&clean, &base);
    kcompleted(&clean, 1);
    double raw0 = clean.raw_window_peak;
    int kinc0 = abs(clean.m[KPROD].kinc.last.peak_cd);
    static const struct { double noise, spike, rock, hz; unsigned every; const char *name; } cases[] = {
        {0.5, 0.0, 0.0, 0.0, 0U, "noise +/-0.5 deg"},
        {0.0, 3.0, 0.0, 0.0, 23U, "3 deg spikes"},
        {0.0, 0.0, 0.8, 4.0, 0U, "rocking 0.8 deg 4 Hz"},
        {0.4, 2.0, 0.5, 6.0, 31U, "all combined"},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        krig_t r;
        krig_init(&r);
        kscene_t sc = base;
        sc.noise_deg = cases[i].noise; sc.spike_deg = cases[i].spike;
        sc.spike_every = cases[i].every; sc.rock_deg = cases[i].rock; sc.rock_hz = cases[i].hz;
        krun(&r, &sc);
        kcompleted(&r, 1);
        kcheck_all_valid(&r);
        double raw_shift = r.raw_window_peak - raw0;
        int kinc_shift = abs(r.m[KPROD].kinc.last.peak_cd) - kinc0;
        assert(abs(kinc_shift) <= 60); /* within 0.6 deg of the clean KINc */
        if (cases[i].spike > 0.0) assert(abs(kinc_shift) < fabs(raw_shift));
        printf("KINc 7 %-21s: instantaneous roll %+.2f deg vs clean, KINc(135) %+.2f deg vs clean\n",
               cases[i].name, raw_shift / 100.0, kinc_shift / 100.0);
    }
}

/* Case 8: missing samples, irregular intervals, gaps and incomplete
 * crossings. A gap > maximum_dt_us inside a crossing makes its height
 * unavailable (no fallback); an incomplete crossing records nothing. */
static void test_kinc_missing_and_irregular(void)
{
    krig_t ref;
    krig_init(&ref);
    kscene_t base = kscene(7.0, 100.0);
    krun(&ref, &base);
    int regular = ref.m[KPROD].kinc.last.peak_cd;
    static const struct { uint32_t jitter; unsigned drop; const char *name; } cases[] = {
        {4000U, 0U, "jitter 6..14 ms"},
        {0U, 5U, "every 5th sample missing"},
        {3000U, 3U, "jitter + every 3rd missing"},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        krig_t r;
        krig_init(&r);
        kscene_t sc = base;
        sc.jitter_us = cases[i].jitter; sc.drop_every = cases[i].drop;
        krun(&r, &sc);
        const imu_kinc_result_t *k = kcompleted(&r, 1);
        kcheck_all_valid(&r);
        assert(abs(abs(k->peak_cd) - abs(regular)) <= 15);
        printf("KINc 8 %-27s: KINc(135) %.2f deg (regular %.2f), max interval %.1f ms\n",
               cases[i].name, k->peak_cd / 100.0, regular / 100.0, k->max_dt_us / 1000.0);
    }
    /* 70 ms interval inside the crossing: detection completes as usual
     * (identical, checked per sample); the height is unavailable at every z
     * and nothing older or different is reported in its place. */
    krig_t r;
    krig_init(&r);
    kscene_t gap = base;
    gap.gap_after_ms = 250U; gap.gap_us = 60000U;
    krun(&r, &gap);
    const imu_kinc_result_t *k = kcompleted(&r, 1);
    for (unsigned i = 1; i < KRIGS; ++i) {
        assert(r.m[i].kinc.last.status == IMU_KINC_INVALID_GAP && r.m[i].kinc.last.max_dt_us >= 70000U);
        assert(!r.m[i].last_height_valid && r.m[i].last_completed_hump_height_mm == 0U);
        assert(!r.m[i].maximum_height_valid);
    }
    (void)k;
    /* The next crossing is valid again: the filter restarted after the gap. */
    krun(&r, &base);
    kcompleted(&r, 2);
    kcheck_all_valid(&r);
    /* 150 ms gap: odometry is stale, so the crossing is INCOMPLETE; no
     * record, last/maximum unchanged (checked in kfeed_at). */
    krig_init(&r);
    gap.gap_us = 140000U;
    krun(&r, &gap);
    assert(r.m[0].completed_hump_count == 0 && r.m[0].hump_result.kind == HUMP_RESULT_INCOMPLETE);
    assert(r.incomplete_results == 1);
    for (unsigned i = 0; i < KRIGS; ++i) assert(r.m[i].kinc.last.status == IMU_KINC_NONE);
    /* Runtime-style recovery part-way through a crossing (abort + reinit, as
     * buddy4_runtime.c does after a sensor gap): no record; next valid. */
    krig_init(&r);
    krun(&r, &base);
    kcompleted(&r, 1);
    kscene_t sc = base;
    kready(&r, &sc);
    for (int i = 0; i < 40; ++i) kstep(&r, &sc, -2.8, 7.0, 0);
    assert(r.m[0].hump_sequence_active && r.m[0].terrain_rise_axis_roll);
    unsigned before[KRIGS];
    for (unsigned i = 0; i < KRIGS; ++i) {
        before[i] = r.m[i].last_completed_hump_height_mm;
        imu_monitor_abort_hump(&r.m[i], HUMP_REASON_SENSOR_GAP);
        r.m[i].initialized = 0;
        assert(r.m[i].hump_result.kind == HUMP_RESULT_INCOMPLETE && !r.m[i].height_valid);
        assert(r.m[i].kinc.last.sequence + 1U == r.m[i].hump_result.sequence);
        assert(r.m[i].last_completed_hump_height_mm == before[i]);
    }
    krun(&r, &base);
    kcompleted(&r, 2);
    kcheck_all_valid(&r);
    printf("KINc 8: 70 ms gap -> unavailable at every z (no fallback), 150 ms gap -> "
           "INCOMPLETE, no record; runtime abort mid-crossing -> no record; next crossing VALID\n");
}

/* Case 9: the filter's lag must not lose a peak at either end of the window:
 * the reference's maximum over the whole run equals its window maximum. */
static void test_kinc_peak_at_window_edges(void)
{
    static const struct { double rise, hold, fall, speed; const char *name; } cases[] = {
        {4.0, 0.0, 60.0, 100.0, "peak at start (step up)"},
        {60.0, 0.0, 4.0, 100.0, "peak at end (step down)"},
        {20.0, 0.0, 20.0, 30.0, "short crest, slow"},
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        krig_t r;
        krig_init(&r);
        kscene_t sc = kscene(7.0, cases[i].speed);
        sc.rise_mm = cases[i].rise; sc.hold_mm = cases[i].hold; sc.fall_mm = cases[i].fall;
        sc.tail_s = 3.0;
        krun(&r, &sc);
        const imu_kinc_result_t *k = kcompleted(&r, 1);
        kcheck_all_valid(&r);
        for (unsigned z = 1; z < KRIGS; ++z)
            assert(r.ref_global_peak[z] - fabs(r.ref_window_peak[z]) <= 1.0);
        assert(k->peak_ms >= r.raw_peak_us / 1000U); /* lag, but inside the window */
        assert(k->peak_ms + 1000U <= k->duration_ms);
        printf("KINc 9 %-24s: roll %.2f deg at +%u ms, KINc(135) %.2f deg at +%u ms, "
               "completion +%u ms\n", cases[i].name, r.raw_window_peak / 100.0,
               (unsigned)(r.raw_peak_us / 1000U), k->peak_cd / 100.0, (unsigned)k->peak_ms,
               (unsigned)k->duration_ms);
    }
}

/* Case 10: bounds. Out-of-geometry tilt, zero spacing, tiny height limit,
 * extreme z at the longest interval, roll wrap at +/-180 deg, a 14 s
 * crossing, sample-count saturation, and a large timestamp. */
static void test_kinc_bounds(void)
{
    krig_t r;
    krig_init(&r);
    kscene_t sc = kscene(50.0, 100.0); /* beyond the 45 deg geometry limit */
    sc.hold_mm = 150.0;
    sc.pitch_deg = 0.0;
    krun(&r, &sc);
    kcompleted(&r, 1);
    for (unsigned i = 1; i < KRIGS; ++i)
        assert(r.m[i].kinc.last.status == IMU_KINC_INVALID_RANGE && !r.m[i].last_height_valid);
    krig_init(&r);
    for (unsigned i = 0; i < KRIGS; ++i) r.c[i].roll_track_width_mm = 0;
    sc = kscene(7.0, 100.0);
    krun(&r, &sc);
    kcompleted(&r, 1);
    for (unsigned i = 1; i < KRIGS; ++i)
        assert(r.m[i].kinc.last.status == IMU_KINC_INVALID_RANGE && !r.m[i].last_height_valid);
    krig_init(&r);
    for (unsigned i = 0; i < KRIGS; ++i) r.c[i].maximum_hump_height_mm = 5;
    krun(&r, &sc);
    kcompleted(&r, 1);
    for (unsigned i = 1; i < KRIGS; ++i)
        assert(r.m[i].kinc.last.status == IMU_KINC_INVALID_RANGE && !r.m[i].last_height_valid);
    /* z = 10 and 300 at 50 ms intervals (largest gain and largest tau). */
    for (int e = 0; e < 2; ++e) {
        krig_init(&r);
        r.c[1].kinc_imu_height_mm = e ? IMU_KINC_MAX_HEIGHT_MM : IMU_KINC_MIN_HEIGHT_MM;
        sc = kscene(7.0, 40.0);
        sc.dt_us = 50000U;
        sc.hold_mm = 40.0;
        krun(&r, &sc);
        const imu_kinc_result_t *k = &r.m[1].kinc.last;
        kcompleted(&r, 1);
        assert(k->status == IMU_KINC_VALID && abs(k->peak_cd) <= (int)lround(r.raw_window_peak) + 1);
    }
    /* Roll wrap: upside down, alternating +179/-179 deg. Mean is 180, not 0. */
    krig_init(&r);
    sc = kscene(0.0, 0.0);
    for (int i = 0; i < 300; ++i) kstep(&r, &sc, 0, (i & 1) ? 179.0 : -179.0, 0);
    for (unsigned i = 1; i < KRIGS; ++i) {
        int32_t s2 = r.m[i].kinc.stage2_q8;
        assert(s2 >= -18000 * 256 && s2 <= 18000 * 256);
        assert(abs(s2) >= 17800 * 256);
    }
    /* A 14 s crossing (under the 15 s guard) at a large timestamp. */
    krig_init(&r);
    r.now = UINT64_C(1) << 40;
    r.last_fed_us = r.now;
    sc = kscene(7.0, 10.0);
    sc.hold_mm = 110.0;
    krun(&r, &sc);
    const imu_kinc_result_t *k = kcompleted(&r, 1);
    assert(k->status == IMU_KINC_VALID && k->duration_ms > 12000U && k->duration_ms < 15000U);
    uint32_t long_ms = k->duration_ms;
    /* Sample-count saturation: 0.15 ms intervals across a ~12 s window. */
    krig_init(&r);
    sc = kscene(7.0, 10.0);
    sc.dt_us = 150U;
    sc.hold_mm = 80.0;
    krun(&r, &sc);
    k = kcompleted(&r, 1);
    assert(r.window_samples > 65535U && k->samples == 65535U && k->status == IMU_KINC_VALID);
    printf("KINc 10: >45 deg, zero spacing, height limit -> unavailable; z=10/300 at 50 ms "
           "valid; wrap bounded; %.1f s crossing at t=2^40 us; %u samples -> %u\n",
           long_ms / 1000.0, r.window_samples, (unsigned)k->samples);
}

/* Find the sample on which a level step completes the active crossing. */
static int next_level_step_completes(const krig_t *r, const kscene_t *sc)
{
    static krig_t probe;
    probe = *r;
    uint32_t seq = probe.m[0].hump_result.sequence;
    kstep(&probe, sc, 0, 0, 0);
    return probe.m[0].hump_result.sequence != seq;
}

/* Changing the IMU height mid-crossing, or on its completing sample, never
 * produces a height built from a partial or mismatched window. */
static void test_kinc_runtime_toggle(void)
{
    static const uint16_t from[] = {0U, PROD_Z, PROD_Z}, to[] = {PROD_Z, 0U, 90U};
    static const imu_kinc_status_t expect[] = {IMU_KINC_NOT_TRACKED, IMU_KINC_DISABLED,
                                               IMU_KINC_NOT_TRACKED};
    for (unsigned t = 0; t < 3; ++t) {
        krig_t r;
        krig_init(&r);
        r.c[1].kinc_imu_height_mm = from[t];
        kscene_t sc = kscene(7.0, 100.0);
        kready(&r, &sc);
        for (int i = 0; i < 30; ++i) kstep(&r, &sc, -2.8, 7.0, 0);
        assert(r.m[0].hump_sequence_active);
        r.c[1].kinc_imu_height_mm = to[t];
        for (int i = 0; i < 30; ++i) kstep(&r, &sc, -2.8, 7.0, 0);
        for (int i = 0; i < 200; ++i) kstep(&r, &sc, 0, 0, 0);
        assert(r.m[0].completed_hump_count == 1 && r.roll_results == 1);
        assert(r.m[1].kinc.last.status == (uint8_t)expect[t]);
        assert(r.m[1].kinc.last.height_um == 0U && !r.m[1].last_height_valid);
        assert(r.m[KPROD].kinc.last.status == IMU_KINC_VALID);
    }
    /* Changed exactly on the completing sample (the window itself was whole). */
    krig_t r;
    krig_init(&r);
    kscene_t sc = kscene(7.0, 100.0);
    kready(&r, &sc);
    for (int i = 0; i < 60; ++i) kstep(&r, &sc, -2.8, 7.0, 0);
    int guard = 0;
    while (!next_level_step_completes(&r, &sc)) {
        kstep(&r, &sc, 0, 0, 0);
        assert(++guard < 1000);
    }
    assert(r.m[1].height_valid); /* live value valid up to the last active sample */
    r.c[1].kinc_imu_height_mm = 105U;
    r.config_changed = 1;
    kstep(&r, &sc, 0, 0, 0);
    assert(r.m[0].completed_hump_count == 1);
    assert(r.m[1].kinc.last.status == IMU_KINC_NOT_TRACKED && !r.m[1].last_height_valid);
    assert(r.m[KPROD].kinc.last.status == IMU_KINC_VALID);
    puts("KINc toggle: IMU height set/cleared/changed mid-crossing or on the completing "
         "sample -> unavailable, never a partial window");
}

/* The peak must lie on the detected entry side. Synthetic gravity-only
 * inputs never produce the opposite-side lobe the model predicts for a
 * narrow, fast crest, so the KINc state is forced (white-box). */
static void test_kinc_sign_mismatch(void)
{
    /* Opposite-side peak injected just before the completing sample. */
    krig_t r;
    krig_init(&r);
    kscene_t sc = kscene(7.0, 100.0);
    krun(&r, &sc);
    kcompleted(&r, 1);
    unsigned first_max = r.m[KPROD].maximum_hump_height_mm;
    kready(&r, &sc);
    for (int i = 0; i < 60; ++i) kstep(&r, &sc, -2.8, 4.0, 0);
    int guard = 0;
    while (!next_level_step_completes(&r, &sc)) {
        kstep(&r, &sc, 0, 0, 0);
        assert(++guard < 1000);
    }
    assert(r.m[KPROD].kinc.entry_sign == 1 && r.m[KPROD].height_valid);
    r.m[KPROD].kinc.peak_cd = -1500;
    r.config_changed = 1; /* the live value predates the forced state */
    kstep(&r, &sc, 0, 0, 0);
    const imu_kinc_result_t *k = kcompleted(&r, 2);
    assert(k->status == IMU_KINC_INVALID_SIGN && k->height_um == 0U && k->peak_cd == -1500);
    assert(!r.m[KPROD].last_height_valid && r.m[KPROD].last_completed_hump_height_mm == 0U);
    assert(r.m[KPROD].maximum_height_valid && r.m[KPROD].maximum_hump_height_mm == first_max);
    assert(r.m[KPROD - 1].kinc.last.status == IMU_KINC_VALID);
    /* Injected mid-crossing: the live height becomes unavailable at once and
     * the completed result agrees with it. */
    krig_init(&r);
    kready(&r, &sc);
    for (int i = 0; i < 30; ++i) kstep(&r, &sc, -2.8, 7.0, 0);
    assert(r.m[KPROD].terrain_rise_axis_roll && r.m[KPROD].height_valid);
    r.m[KPROD].kinc.peak_cd = -2500; /* larger than any later excursion */
    kstep(&r, &sc, -2.8, 7.0, 0);
    assert(!r.m[KPROD].height_valid && r.m[KPROD].peak_hump_height_um == 0U);
    for (int i = 0; i < 200; ++i) kstep(&r, &sc, 0, 0, 0);
    assert(r.m[0].completed_hump_count == 1);
    assert(r.m[KPROD].kinc.last.status == IMU_KINC_INVALID_SIGN && !r.m[KPROD].last_height_valid);
    puts("KINc sign: opposite-side peak (forced) -> unavailable live and completed; "
         "maximum kept; other z unaffected");
}

/* Consecutive crossings: valid, unavailable (no spacing), smaller valid,
 * pitch-led, larger valid, unavailable (gap), incomplete (runtime abort).
 * last/maximum stay consistent after every result (also checked per result
 * in kfeed_at); a previous height is never reused. */
static void test_kinc_consecutive_crossings(void)
{
    krig_t r;
    krig_init(&r);
    const imu_monitor_t *p = &r.m[KPROD];
    kscene_t sc = kscene(7.0, 100.0);
    krun(&r, &sc);
    kcompleted(&r, 1);
    unsigned a = p->last_completed_hump_height_mm;
    assert(p->last_height_valid && p->maximum_hump_height_mm == a);

    for (unsigned i = 0; i < KRIGS; ++i) r.c[i].roll_track_width_mm = 0;
    krun(&r, &sc);
    kcompleted(&r, 2);
    assert(p->kinc.last.status == IMU_KINC_INVALID_RANGE);
    assert(!p->last_height_valid && p->last_completed_hump_height_mm == 0U);
    assert(p->maximum_height_valid && p->maximum_hump_height_mm == a);

    for (unsigned i = 0; i < KRIGS; ++i) r.c[i].roll_track_width_mm = 111;
    kscene_t small = kscene(4.0, 100.0);
    krun(&r, &small);
    kcompleted(&r, 3);
    kcheck_all_valid(&r);
    unsigned c = p->last_completed_hump_height_mm;
    assert(c > 0U && c < a && p->maximum_hump_height_mm == a);

    kscene_t ramp = kscene(0.0, 200.0);
    kready(&r, &ramp);
    for (int i = 0; i < 40; ++i) kstep(&r, &ramp, 5.0, 0, 0);
    for (int i = 0; i < 40; ++i) kstep(&r, &ramp, -5.0, 0, 0);
    for (int i = 0; i < 160; ++i) kstep(&r, &ramp, 0, 0, 0);
    assert(r.m[0].completed_hump_count == 4 && r.pitch_results == 1);
    unsigned d = p->last_completed_hump_height_mm;
    assert(p->last_height_valid && d > 0U);
    assert(p->maximum_hump_height_mm == (d > a ? d : a));

    kscene_t big = kscene(10.0, 100.0);
    krun(&r, &big);
    kcompleted(&r, 5);
    kcheck_all_valid(&r);
    unsigned e = p->last_completed_hump_height_mm;
    assert(e > a && p->maximum_hump_height_mm == (e > d ? e : d));
    unsigned max_now = p->maximum_hump_height_mm;

    kscene_t gap = sc;
    gap.gap_after_ms = 250U; gap.gap_us = 60000U;
    krun(&r, &gap);
    kcompleted(&r, 6);
    assert(p->kinc.last.status == IMU_KINC_INVALID_GAP && !p->last_height_valid);
    assert(p->last_completed_hump_height_mm == 0U && p->maximum_hump_height_mm == max_now);

    kready(&r, &sc);
    for (int i = 0; i < 40; ++i) kstep(&r, &sc, -2.8, 7.0, 0);
    uint32_t seq = r.m[0].hump_result.sequence;
    for (unsigned i = 0; i < KRIGS; ++i) {
        imu_monitor_abort_hump(&r.m[i], HUMP_REASON_SENSOR_GAP);
        r.m[i].initialized = 0;
    }
    assert(r.m[0].hump_result.sequence == seq + 1U && p->kinc.last.sequence == seq);
    assert(!p->last_height_valid && p->maximum_hump_height_mm == max_now);
    krun(&r, &sc);
    kcompleted(&r, 7);
    kcheck_all_valid(&r);
    assert(p->last_completed_hump_height_mm > 0U && p->maximum_hump_height_mm == max_now);
    assert(r.roll_results == 6 && r.pitch_results == 1);
    printf("KINc consecutive (z=135): last %u, unavailable, %u, pitch %u, %u, unavailable, "
           "[incomplete], %u mm; max %u mm\n", a, c, d, e, p->last_completed_hump_height_mm,
           p->maximum_hump_height_mm);
}

/* Minimum-bit configuration storage. The 9-bit fields keep every value up to
 * 511 exactly; the setters store anything larger as 511, so out-of-range input
 * keeps its 16-bit outcome: an IMU height outside 10..300 disables KINc (it
 * never rejects samples) and a wheel spacing above 400 rejects every sample.
 * Without the setters 522 would wrap to 10 (enabled) and 600 to 88 (accepted). */
static void test_kinc_config_storage(void)
{
    static const uint32_t z_in[] = {0U, 1U, 9U, 10U, 135U, 300U, 301U, 511U, 512U, 522U,
                                    1000U, 65535U, 70000U};
    for (unsigned i = 0; i < sizeof(z_in) / sizeof(z_in[0]); ++i) {
        rig_t r;
        rig_init(&r, 145);
        imu_monitor_config_set_kinc_imu_height_mm(&r.c, z_in[i]);
        unsigned stored = z_in[i] > IMU_CONFIG_9BIT_MAX ? IMU_CONFIG_9BIT_MAX : z_in[i];
        bool enabled = stored >= IMU_KINC_MIN_HEIGHT_MM && stored <= IMU_KINC_MAX_HEIGHT_MM;
        assert(r.c.kinc_imu_height_mm == stored);
        one_sided(&r, 0, 4.0, 60); /* tilt() asserts every sample is accepted */
        assert(r.m.completed_hump_count == 1 && r.m.hump_result.incomplete_count == 0);
        assert(r.m.kinc.last.imu_height_mm == stored);
        assert(r.m.kinc.last.status == (enabled ? IMU_KINC_VALID : IMU_KINC_DISABLED));
        assert(r.m.last_height_valid == enabled);
        assert(r.m.kinc.filter_height_mm == (enabled ? stored : 0U));
    }
    /* Wheel spacing: acceptance of a level sample for every value; a crossing
     * only up to the production 111 mm, because the shared live-value helper's
     * 10 um tolerance (written for 111..145 mm) is exceeded at 400 mm by the
     * Q15 sine in the unmodified 16-bit baseline as well. */
    static const uint32_t t_in[] = {0U, 1U, 111U, 400U, 401U, 511U, 512U, 600U, 65535U, 70000U};
    for (unsigned i = 0; i < sizeof(t_in) / sizeof(t_in[0]); ++i) {
        rig_t r;
        rig_init(&r, 0);
        imu_monitor_config_set_roll_track_width_mm(&r.c, t_in[i]);
        unsigned stored = t_in[i] > IMU_CONFIG_9BIT_MAX ? IMU_CONFIG_9BIT_MAX : t_in[i];
        assert(r.c.roll_track_width_mm == stored);
        imu_sample_t s;
        memset(&s, 0, sizeof(s));
        s.valid = 1;
        s.timestamp_us = 10000U;
        s.az_mg = 1000;
        s.mx_mgauss = 500;
        s.odometry.valid = 1;
        s.odometry.timestamp_us = 10000U;
        s.odometry.left_counts_per_metre = s.odometry.right_counts_per_metre = 1000;
        bool accepted = imu_monitor_update(&r.m, &r.c, &s);
        assert(accepted == (stored <= IMU_ROLL_TRACK_MAX_MM) && r.m.initialized == accepted);
        if (stored <= 111U) {
            r.now = 10000U;
            one_sided(&r, 0, 4.0, 60); /* tilt() asserts every sample is accepted */
            assert(r.m.completed_hump_count == 1);
            /* 0 mm: no spacing; 1 mm: height rounds to 0 mm. Both INVALID_RANGE. */
            assert(r.m.kinc.last.status == (stored > 1U ? IMU_KINC_VALID : IMU_KINC_INVALID_RANGE));
        }
    }
    printf("KINc config storage: IMU height 0..511 stored exactly, larger stored as 511 "
           "(disabled); wheel spacing 0..400 accepted, 401..511 exact and rejected, larger "
           "stored as 511 (rejected)\n");
}

int main(void)
{
    unsigned completed_pos, completed_neg, completed_no_track, completed_no_z;
    unsigned height_pos, height_neg, height_no_track, height_no_z;
    unsigned climb_pos, climb_neg, climb_no_track, climb_no_z;
    unsigned desc_pos, desc_neg, desc_no_track, desc_no_z;
    crossing(145, PROD_Z, 1, &completed_pos, &height_pos, &climb_pos, &desc_pos);
    crossing(145, PROD_Z, -1, &completed_neg, &height_neg, &climb_neg, &desc_neg);
    crossing(0, PROD_Z, 1, &completed_no_track, &height_no_track, &climb_no_track, &desc_no_track);
    crossing(145, 0, 1, &completed_no_z, &height_no_z, &climb_no_z, &desc_no_z);
    assert(completed_pos == 1 && completed_neg == 1 && completed_no_track == 1 && completed_no_z == 1);
    assert(climb_pos && climb_neg && climb_no_track && climb_no_z);
    assert(desc_pos && desc_neg && desc_no_track && desc_no_z);
    assert(height_pos == height_neg);
    assert(height_no_track == 0 && height_no_z == 0);
    test_selected_result_sets_last_and_maximum();
    test_invalid_result_preserves_maximum();
    test_repeated_humps();
    test_state_transitions_unchanged();
    test_kinc_config_and_identity();
    test_kinc_first_hump_after_calibration();
    test_kinc_lengths_and_speeds();
    test_kinc_left_right();
    test_kinc_noise_spikes_rocking();
    test_kinc_missing_and_irregular();
    test_kinc_peak_at_window_edges();
    test_kinc_bounds();
    test_kinc_runtime_toggle();
    test_kinc_sign_mismatch();
    test_kinc_consecutive_crossings();
    test_kinc_config_storage();
    puts("PASS KINc roll-led height: reported via last/max, unavailable (no fallback) when "
         "invalid, z = 90..180 mm against a double reference, first hump, lengths, speeds, "
         "sides, noise, intervals, gaps, incomplete, window edges, bounds, toggling, sign, "
         "consecutive crossings (synthetic inputs)");
    puts("PASS detector unchanged by the height estimator: 8 monitors identical per sample, "
         "transition traces identical with roll height / IMU height on or off");
    puts("PASS single-writer completion: selected method, last/max consistency, invalid "
         "result keeps previous maximum, repeated humps");
    return 0;
}
