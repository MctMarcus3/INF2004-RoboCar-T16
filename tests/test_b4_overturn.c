/* PROTOTYPE host test for b4_overturn. Synthetic traces only (trace_model.h);
 * no result here is a hardware measurement. Values in EXP_* and the sweep are
 * experiment parameters, not proposed production constants. */
#include "b4_overturn.h"
#include "fixed_math.h"
#include "trace_model.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PERIOD_US 10000U
#define MAX_SAMPLES 16000U

typedef struct
{
    b4_overturn_input_t s[MAX_SAMPLES];
    size_t n;
    uint64_t t_us;
} trace_t;

static trace_t tr;
static lcg_t rng;
static int checks;

#define CHECK(cond)                                                                        \
    do                                                                                     \
    {                                                                                      \
        ++checks;                                                                          \
        if (!(cond))                                                                       \
        {                                                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                \
            exit(1);                                                                       \
        }                                                                                  \
    } while (0)

static void trace_reset(void)
{
    tr.n = 0;
    tr.t_us = 1000000U;
}

static void emit_raw(double ax, double ay, double az, bool valid)
{
    assert(tr.n < MAX_SAMPLES);
    tr.s[tr.n++] = b4_overturn_input_from_vector(tm_round(ax), tm_round(ay), tm_round(az), tr.t_us,
                                                 valid);
    tr.t_us += PERIOD_US;
}

static void emit(double theta, double phi, double af, double al, double au, double noise)
{
    double v[3];
    tm_reading(theta, phi, af, al, au, v);
    emit_raw(v[0] + noise * lcg_gauss(&rng), v[1] + noise * lcg_gauss(&rng),
             v[2] + noise * lcg_gauss(&rng), true);
}

static void hold_pose(double theta, double phi, double seconds, double noise)
{
    for (int i = 0; i < (int)lround(seconds * 100.0); ++i) emit(theta, phi, 0, 0, 0, noise);
}

/* Rotate from (t0,p0) to (t1,p1) over 'seconds' with a minimum-jerk profile. */
static void rotate(double t0, double p0, double t1, double p1, double seconds, double noise)
{
    int n = (int)lround(seconds * 100.0);
    for (int i = 1; i <= n; ++i)
    {
        double b = tm_minjerk((double)i / n);
        emit(t0 + (t1 - t0) * b, p0 + (p1 - p0) * b, 0, 0, 0, noise);
    }
}

static void spike(double theta, double phi, double mg, double seconds)
{
    for (int i = 0; i < (int)lround(seconds * 100.0); ++i) emit(theta, phi, 0, 0, mg, 0);
}

typedef struct
{
    uint32_t events;
    int64_t first_overturn_us; /* -1 if never */
    int64_t confirmed_us;      /* first time unsafe cleared; -1 if never */
    bool final_unsafe;
    b4_pose_t final_pose;
} result_t;

static result_t run(const b4_overturn_config_t *c, size_t from, size_t to, b4_overturn_t *keep)
{
    b4_overturn_t g;
    result_t r = {0, -1, -1, false, B4_POSE_UNKNOWN};
    if (!keep)
    {
        CHECK(b4_overturn_init(&g, c));
        keep = &g;
    }
    for (size_t i = from; i < to; ++i)
    {
        bool was_unsafe = keep->unsafe;
        uint32_t before = keep->overturn_events;
        b4_overturn_update(keep, &tr.s[i]);
        if (was_unsafe && !keep->unsafe && r.confirmed_us < 0) r.confirmed_us = (int64_t)tr.s[i].timestamp_us;
        if (keep->overturn_events != before && r.first_overturn_us < 0)
            r.first_overturn_us = (int64_t)tr.s[i].timestamp_us;
    }
    r.events = keep->overturn_events;
    r.final_unsafe = keep->unsafe;
    r.final_pose = (b4_pose_t)keep->pose;
    return r;
}

/* Experiment configuration used only to exercise behaviour in assertions. */
static b4_overturn_config_t exp_config(uint16_t enter_cd, uint16_t hold_ms, uint16_t band)
{
    b4_overturn_config_t c = {enter_cd, (uint16_t)(enter_cd - 1500U), hold_ms, 500U, band, 100U};
    return c;
}

static void test_config_and_cosines(void)
{
    b4_overturn_config_t c = exp_config(4500, 250, 200);
    CHECK(b4_overturn_config_valid(&c));
    b4_overturn_config_t bad = c;
    bad.clear_tilt_cd = bad.enter_tilt_cd;
    CHECK(!b4_overturn_config_valid(&bad));
    bad = c; bad.enter_tilt_cd = 18000; CHECK(!b4_overturn_config_valid(&bad));
    bad = c; bad.quasi_static_mg = 751; CHECK(!b4_overturn_config_valid(&bad));
    bad = c; bad.quasi_static_mg = 0; CHECK(!b4_overturn_config_valid(&bad));
    bad = c; bad.max_gap_ms = 0; CHECK(!b4_overturn_config_valid(&bad));
    bad = c; bad.clear_tilt_cd = 0; CHECK(!b4_overturn_config_valid(&bad));
    CHECK(!b4_overturn_config_valid(NULL));
    b4_overturn_t g;
    CHECK(!b4_overturn_init(&g, &bad));
    int max_err = 0;
    for (int cd = 1; cd <= 17999; cd += 7)
    {
        int32_t s, co;
        fx_sincos_q15(cd, &s, &co);
        int err = abs(co - (int)lround(32768.0 * cos(cd * M_PI / 18000.0)));
        if (err > max_err) max_err = err;
    }
    CHECK(max_err <= 8); /* Q15 units */
    printf("  cosine precompute: max |fx - libm| = %d Q15 units over 1..17999 cd\n", max_err);
}

static void test_startup_failsafe(void)
{
    b4_overturn_config_t c = exp_config(4500, 250, 200);
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    b4_overturn_t g;
    CHECK(b4_overturn_init(&g, &c));
    CHECK(g.unsafe && g.reason == B4_UNSAFE_UNCONFIRMED && g.pose == B4_POSE_UNKNOWN);
    for (size_t i = 0; i < tr.n; ++i)
    {
        b4_overturn_update(&g, &tr.s[i]);
        uint64_t elapsed = tr.s[i].timestamp_us - tr.s[0].timestamp_us;
        CHECK(g.unsafe == (elapsed < 500000U));
    }
    CHECK(g.reason == B4_UNSAFE_NONE && g.pose == B4_POSE_UPRIGHT && g.overturn_events == 0);
    /* Started overturned: never confirmed, stays unsafe. */
    trace_reset();
    hold_pose(0, 180, 2.0, 0);
    result_t r = run(&c, 0, tr.n, NULL);
    CHECK(r.final_unsafe && r.confirmed_us < 0 && r.events == 0 && r.final_pose == B4_POSE_INVERTED);
}

static void test_canonical_poses(void)
{
    struct { double theta, phi; b4_pose_t pose; const char *name; } poses[] = {
        {0, 0, B4_POSE_UPRIGHT, "upright"},
        {0, 90, B4_POSE_SIDE, "sideways roll +90"},
        {0, -90, B4_POSE_SIDE, "sideways roll -90"},
        {0, 180, B4_POSE_INVERTED, "upside down"},
        {90, 0, B4_POSE_NOSE_UP, "tail down / nose up (pitch +90)"},
        {-90, 0, B4_POSE_NOSE_DOWN, "nose down (pitch -90)"},
        {90, 137, B4_POSE_NOSE_UP, "pitch +90 with arbitrary roll"},
        {-90, -61, B4_POSE_NOSE_DOWN, "pitch -90 with arbitrary roll"},
    };
    b4_overturn_config_t c = exp_config(4500, 250, 200);
    for (size_t k = 0; k < sizeof(poses) / sizeof(poses[0]); ++k)
    {
        trace_reset();
        hold_pose(0, 0, 1.0, 0);
        size_t start = tr.n;
        hold_pose(poses[k].theta, poses[k].phi, 1.0, 0);
        result_t r = run(&c, 0, tr.n, NULL);
        bool expect = poses[k].pose != B4_POSE_UPRIGHT;
        CHECK(r.final_unsafe == expect);
        CHECK(r.final_pose == poses[k].pose);
        if (expect)
        {
            int64_t latency = r.first_overturn_us - (int64_t)tr.s[start].timestamp_us;
            CHECK(latency == 250000);
        }
        printf("  %-34s -> %s, pose %d\n", poses[k].name, r.final_unsafe ? "UNSAFE" : "safe",
               (int)r.final_pose);
    }
}

static void test_sphere_sweep(void)
{
    /* Every pose on a 3-degree grid, including the gimbal rows pitch = +/-90. */
    const uint16_t enters[] = {3000, 4500, 6000, 7500, 9000, 13500};
    int poses = 0, mismatches = 0, max_tilt_err = 0;
    for (size_t e = 0; e < sizeof(enters) / sizeof(enters[0]); ++e)
    {
        b4_overturn_config_t c = exp_config(enters[e], 0, 200);
        for (int th = -90; th <= 90; th += 3)
            for (int ph = -180; ph <= 180; ph += 3)
            {
                double tilt = tm_tilt_deg(th, ph);
                double v[3];
                tm_reading(th, ph, 0, 0, 0, v);
                b4_overturn_t g;
                CHECK(b4_overturn_init(&g, &c));
                /* confirm upright, then present the pose once */
                for (int i = 0; i < 60; ++i)
                {
                    b4_overturn_input_t in = b4_overturn_input_from_vector(0, 0, 1000, 1000000U + (uint64_t)i * PERIOD_US, true);
                    b4_overturn_update(&g, &in);
                }
                CHECK(!g.unsafe);
                b4_overturn_input_t in = b4_overturn_input_from_vector(
                    tm_round(v[0]), tm_round(v[1]), tm_round(v[2]), 1000000U + 60U * PERIOD_US, true);
                b4_overturn_update(&g, &in);
                ++poses;
                double limit = enters[e] / 100.0;
                if (fabs(tilt - limit) > 0.5 && g.unsafe != (tilt > limit)) ++mismatches;
                int err = abs(b4_overturn_tilt_cd(&g) - (int)lround(tilt * 100.0));
                if (err > max_tilt_err) max_tilt_err = err;
            }
    }
    CHECK(mismatches == 0);
    printf("  sphere sweep: %d pose/threshold cases, %d decision mismatches outside +/-0.5 deg of the limit; "
           "diagnostic tilt max error %d cd\n", poses, mismatches, max_tilt_err);
}

static void test_hold_hysteresis_and_brief_excursions(void)
{
    b4_overturn_config_t c = exp_config(4500, 250, 200);
    /* Brief 90-degree excursions shorter than the hold never latch. */
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    for (int k = 0; k < 10; ++k)
    {
        hold_pose(0, 90, 0.24, 0);
        hold_pose(0, 0, 0.30, 0);
    }
    CHECK(run(&c, 0, tr.n, NULL).events == 0);
    /* Hysteresis: after latching, a tilt between clear (30) and enter (45)
     * stays UNSAFE; below clear for less than clear_hold stays UNSAFE. */
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    hold_pose(0, 90, 0.5, 0);
    size_t a = tr.n;
    hold_pose(0, 40, 2.0, 0);
    size_t b = tr.n;
    hold_pose(0, 10, 0.49, 0);
    size_t d = tr.n;
    hold_pose(0, 10, 0.02, 0);
    b4_overturn_t g;
    CHECK(b4_overturn_init(&g, &c));
    run(&c, 0, a, &g);
    CHECK(g.unsafe && g.reason == B4_UNSAFE_OVERTURNED && g.overturn_events == 1);
    run(&c, a, b, &g);
    CHECK(g.unsafe);
    run(&c, b, d, &g);
    CHECK(g.unsafe);
    run(&c, d, tr.n, &g);
    CHECK(!g.unsafe && g.reason == B4_UNSAFE_NONE);
}

static double alpha_max_deg(uint16_t band)
{
    return acos(1000.0 / (1000.0 + band)) * 180.0 / M_PI;
}

static void test_acceleration(void)
{
    /* Upright robot under sustained linear acceleration. With |a| gated to
     * 1000 +/- band, pure horizontal acceleration can show at most
     * alpha_max = acos(1000 / (1000 + band)) of apparent tilt. */
    const uint16_t bands[] = {50, 100, 200, 300};
    for (size_t b = 0; b < 4; ++b)
    {
        double amax = alpha_max_deg(bands[b]);
        uint16_t enter_safe = (uint16_t)(ceil(amax) * 100.0 + 100.0);
        b4_overturn_config_t c = exp_config(enter_safe < 1600 ? 1600 : enter_safe, 0, bands[b]);
        int triggered = 0, cases = 0;
        for (int ah = 0; ah <= 3000; ah += 10)
            for (int dir = 0; dir < 8; ++dir)
            {
                trace_reset();
                hold_pose(0, 0, 0.6, 0);
                double ang = dir * M_PI / 4.0;
                for (int i = 0; i < 200; ++i) emit(0, 0, ah * cos(ang), ah * sin(ang), 0, 0);
                ++cases;
                if (run(&c, 0, tr.n, NULL).events) ++triggered;
            }
        CHECK(triggered == 0);
        /* The bound is tight: an enter limit below alpha_max can be reached. */
        b4_overturn_config_t low = exp_config((uint16_t)(floor(amax) * 100.0 - 200.0 < 1600 ? 1600 : floor(amax) * 100.0 - 200.0), 0, bands[b]);
        int low_hits = 0;
        if (low.enter_tilt_cd / 100.0 < amax)
        {
            for (int ah = 0; ah <= 3000; ah += 25)
            {
                trace_reset();
                hold_pose(0, 0, 0.6, 0);
                for (int i = 0; i < 200; ++i) emit(0, 0, ah, 0, 0, 0);
                if (run(&low, 0, tr.n, NULL).events) ++low_hits;
            }
            CHECK(low_hits > 0);
        }
        printf("  band +/-%3u mg: alpha_max %.1f deg; enter %.0f deg -> %d/%d sustained horizontal cases "
               "trigger; enter %.0f deg -> %d horizontal cases trigger\n",
               bands[b], amax, c.enter_tilt_cd / 100.0, triggered, cases, low.enter_tilt_cd / 100.0, low_hits);
    }
    /* Transient combined accelerations (100 ms, horizontal 0..1 g with vertical
     * -0.5..+0.5 g) while upright, enter 30 deg, band 300. */
    {
        const uint16_t th[] = {0, 150};
        for (size_t k = 0; k < 2; ++k)
        {
            b4_overturn_config_t ct = exp_config(3000, th[k], 300);
            int hits = 0, cases = 0;
            for (int ah = 0; ah <= 1000; ah += 50)
                for (int av = -500; av <= 500; av += 50)
                {
                    trace_reset();
                    hold_pose(0, 0, 0.6, 0);
                    for (int i = 0; i < 10; ++i) emit(0, 0, ah, 0, av, 0);
                    hold_pose(0, 0, 0.3, 0);
                    ++cases;
                    if (run(&ct, 0, tr.n, NULL).events) ++hits;
                }
            if (th[k] > 100) CHECK(hits == 0);
            printf("  100 ms combined accelerations, enter 30 deg, band 300, hold %3u ms: %d/%d cases trigger\n",
                   th[k], hits, cases);
        }
    }
    /* Impacts in any direction (1.5 .. 4 g, 10 .. 50 ms) while upright. */
    const uint16_t ih[] = {0, 60};
    for (size_t j = 0; j < 2; ++j)
    {
    rng.state = 0x1234u;
    b4_overturn_config_t c = exp_config(3000, ih[j], 300);
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    for (int k = 0; k < 400; ++k)
    {
        double mg = 1500.0 + 2500.0 * lcg_uniform(&rng);
        double az = 2.0 * M_PI * lcg_uniform(&rng), el = M_PI * (lcg_uniform(&rng) - 0.5);
        int n = 1 + (int)(5.0 * lcg_uniform(&rng));
        for (int i = 0; i < n; ++i) emit(0, 0, mg * cos(el) * cos(az), mg * cos(el) * sin(az), mg * sin(el), 0);
        hold_pose(0, 0, 0.2, 10);
    }
    result_t r = run(&c, 0, tr.n, NULL);
    if (ih[j] > 50) CHECK(r.events == 0);
    printf("  400 random-direction 1.5-4 g impacts (10-50 ms) while upright, enter 30 deg, band 300, hold %2u ms: %u events\n",
           ih[j], r.events);
    }
}

static void test_invalid_stale_and_rejection(void)
{
    b4_overturn_config_t c = exp_config(4500, 250, 200);
    /* Overturned with every other sample invalid: time-based hold still latches. */
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    size_t start = tr.n;
    for (int i = 0; i < 60; ++i)
    {
        double v[3];
        tm_reading(0, 180, 0, 0, 0, v);
        emit_raw(v[0], v[1], v[2], (i & 1) == 0);
    }
    result_t r = run(&c, 0, tr.n, NULL);
    CHECK(r.final_unsafe && r.events == 1);
    CHECK(r.first_overturn_us - (int64_t)tr.s[start].timestamp_us == 260000); /* first valid sample >= 250 ms */
    /* A 150 ms invalid gap (> max_gap 100 ms) while upright: UNCONFIRMED at the
     * next valid sample, then clears only after clear_hold of upright. */
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    for (int i = 0; i < 15; ++i) emit_raw(0, 0, 1000, false);
    size_t resume = tr.n;
    hold_pose(0, 0, 1.0, 0);
    b4_overturn_t g;
    CHECK(b4_overturn_init(&g, &c));
    run(&c, 0, resume, &g);
    CHECK(!g.unsafe);
    b4_overturn_update(&g, &tr.s[resume]);
    CHECK(g.unsafe && g.reason == B4_UNSAFE_UNCONFIRMED && g.overturn_events == 0);
    run(&c, resume + 1, tr.n, &g);
    CHECK(!g.unsafe);
    /* Overturned (latched), then a long stale stream: stays UNSAFE and keeps
     * its OVERTURNED reason; upright recovery needs clear_hold. */
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    hold_pose(0, 90, 0.5, 0);
    for (int i = 0; i < 300; ++i) emit_raw(0, 0, 1000, false);
    size_t up = tr.n;
    hold_pose(0, 0, 0.6, 0);
    CHECK(b4_overturn_init(&g, &c));
    run(&c, 0, up, &g);
    CHECK(g.unsafe && g.reason == B4_UNSAFE_OVERTURNED);
    b4_overturn_update(&g, &tr.s[up]);
    CHECK(g.unsafe && g.reason == B4_UNSAFE_OVERTURNED);
    run(&c, up + 1, tr.n, &g);
    CHECK(!g.unsafe);
    /* Non-increasing timestamps are rejected without any state change. */
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    CHECK(b4_overturn_init(&g, &c));
    run(&c, 0, tr.n, &g);
    b4_overturn_t copy;
    memcpy(&copy, &g, sizeof(g));
    b4_overturn_input_t dup = tr.s[tr.n - 1], old = tr.s[0];
    dup.az_mg = -1000;
    old.az_mg = -1000;
    CHECK(!b4_overturn_update(&g, &dup));
    CHECK(!b4_overturn_update(&g, &old));
    CHECK(g.rejected_samples == copy.rejected_samples + 2);
    g.rejected_samples = copy.rejected_samples;
    CHECK(memcmp(&g, &copy, sizeof(g)) == 0);
    CHECK(!b4_overturn_update(NULL, &dup) && !b4_overturn_update(&g, NULL));
    /* Free fall (|a| < 250 mg) and other out-of-band samples hold the state. */
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    size_t ff = tr.n;
    for (int i = 0; i < 40; ++i) emit_raw(20, -15, 30, true);
    CHECK(b4_overturn_init(&g, &c));
    run(&c, 0, ff, &g);
    memcpy(&copy, &g, sizeof(g));
    run(&c, ff, tr.n, &g);
    CHECK(!g.unsafe && g.unobservable_samples == copy.unobservable_samples + 40);
    /* An unobservable span longer than max_gap restarts a running enter timer. */
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    hold_pose(0, 90, 0.20, 0);
    for (int i = 0; i < 20; ++i) emit(0, 90, 0, 0, 900, 0); /* |a| ~ 1900: out of band */
    size_t back = tr.n;
    hold_pose(0, 90, 0.40, 0);
    r = run(&c, 0, tr.n, NULL);
    CHECK(r.events == 1 && r.first_overturn_us - (int64_t)tr.s[back].timestamp_us == 250000);
    printf("  invalid/stale/rejection: alternate-invalid latch at 260 ms; >max_gap gap -> UNCONFIRMED; "
           "latched state survives 3 s stale; duplicate/old timestamps rejected unchanged\n");
}

typedef struct
{
    const char *name;
    int kind; /* 0 two-wheel hump, 1 one-wheel hump, 2 level vibration+accel, 3 impacts */
    double peak_deg;
} normal_case_t;

/* Synthetic hump crossing at 15 cm/s: nose-up then nose-down (two-wheel) or a
 * one-sided roll (one-wheel), 12 mm of IMU rise, landing jolt, vibration. */
static void hump(int kind, double peak_deg, double noise)
{
    const double T = 1.2;
    int n = (int)lround(T * 100.0);
    for (int i = 0; i < n; ++i)
    {
        double s = (double)i / n;
        double up = s < 0.5 ? 12.0 * tm_minjerk_dd(s / 0.5) / pow(0.5 * T, 2) : -12.0 * tm_minjerk_dd((s - 0.5) / 0.5) / pow(0.5 * T, 2);
        double a_up = up / 9.80665; /* mm/s^2 -> mg */
        double th = kind == 0 ? peak_deg * sin(2.0 * M_PI * s) : 0.3 * peak_deg * sin(2.0 * M_PI * s);
        double ph = kind == 1 ? peak_deg * sin(M_PI * s) : 0.0;
        emit(th, ph, 0, 0, a_up, noise);
    }
    spike(0, 0, 800, 0.02); /* ~1.8 g landing jolt */
}

static void build_normal(int kind, double peak)
{
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    if (kind <= 1)
    {
        for (int k = 0; k < 5; ++k)
        {
            hold_pose(0, 0, 0.5, 15);
            hump(kind, peak, 15);
        }
    }
    else if (kind == 2)
    {
        for (int k = 0; k < 10; ++k)
        {
            for (int i = 0; i < 50; ++i) emit(0, 0, (k & 1) ? 150 : -150, 0, 0, 15);
            hold_pose(0, 0, 0.5, 15);
        }
    }
    else
    {
        for (int k = 0; k < 10; ++k)
        {
            hold_pose(0, 0, 0.8, 15);
            spike(0, 0, 1500, 0.03);
        }
    }
}

static void build_overturn(int which, double *rest_start_us, double *cross_us, double enter_deg)
{
    trace_reset();
    hold_pose(0, 0, 1.0, 0);
    double t1 = 0, p1 = 0, secs = 0.4;
    switch (which)
    {
        case 0: p1 = 90; break;             /* side */
        case 1: p1 = 180; secs = 0.7; break; /* upside down */
        case 2: t1 = -90; break;            /* nose down */
        case 3: t1 = 90; break;             /* tail down */
        case 4: p1 = 50; break;             /* partial tilt to 50 */
        default: p1 = 90; secs = 3.0; break; /* slow hand tilt */
    }
    size_t s0 = tr.n;
    rotate(0, 0, t1, p1, secs, 0);
    *cross_us = -1;
    for (size_t i = s0; i < tr.n; ++i)
    {
        double b = tm_minjerk((double)(i - s0 + 1) / (double)(tr.n - s0));
        if (tm_tilt_deg(t1 * b, p1 * b) > enter_deg)
        {
            *cross_us = (double)tr.s[i].timestamp_us;
            break;
        }
    }
    if (which < 4) spike(t1, p1, 1200, 0.02);
    *rest_start_us = (double)tr.t_us;
    hold_pose(t1, p1, 2.5, 10);
}

static void sweep(void)
{
    const uint16_t enters[] = {2000, 3000, 4500, 6000, 7500};
    const uint16_t holds[] = {0, 100, 250, 500};
    const uint16_t bands[] = {100, 200, 300};
    const double peaks[] = {6.2, 10, 15, 20, 25};
    printf("\n  SWEEP (synthetic): FP = overturn events over 5 two-wheel + 5 one-wheel crossings per peak,\n"
           "  level vibration/accel and 1.5 g jolts. Latency = ms from reaching the final pose at rest (from\n"
           "  crossing the enter limit). '-' = not detected.\n");
    printf("  enter hold band | FP(2w 6/10/15/20/25) FP(1w 6/10/15/20/25) FPlvl FPjolt | side inverted nose-down tail-down tilt50 slow-side\n");
    for (size_t e = 0; e < 5; ++e)
        for (size_t h = 0; h < 4; ++h)
            for (size_t b = 0; b < 3; ++b)
            {
                b4_overturn_config_t c = exp_config(enters[e], holds[h], bands[b]);
                char fp2[32] = "", fp1[32] = "";
                for (int kind = 0; kind <= 1; ++kind)
                    for (size_t p = 0; p < 5; ++p)
                    {
                        build_normal(kind, peaks[p]);
                        result_t r = run(&c, 0, tr.n, NULL);
                        CHECK(r.confirmed_us >= 0);
                        char *dst = kind ? fp1 : fp2;
                        size_t len = strlen(dst);
                        snprintf(dst + len, 32 - len, "%s%u", p ? "/" : "", r.events);
                    }
                build_normal(2, 0);
                uint32_t lvl = run(&c, 0, tr.n, NULL).events;
                build_normal(3, 0);
                uint32_t jolt = run(&c, 0, tr.n, NULL).events;
                printf("  %4.0f %4u %4u | %-20s %-20s %5u %6u |", enters[e] / 100.0, holds[h], bands[b], fp2,
                       fp1, lvl, jolt);
                for (int o = 0; o < 6; ++o)
                {
                    double rest, cross;
                    build_overturn(o, &rest, &cross, enters[e] / 100.0);
                    result_t r = run(&c, 0, tr.n, NULL);
                    if (r.first_overturn_us < 0) printf(" %9s", "-");
                    else
                        printf(" %4.0f(%4.0f)", ((double)r.first_overturn_us - rest) / 1000.0 < 0 ? 0.0 : ((double)r.first_overturn_us - rest) / 1000.0,
                               cross < 0 ? -1.0 : ((double)r.first_overturn_us - cross) / 1000.0);
                }
                printf("\n");
            }
}

int main(void)
{
    rng.state = 0x5eed2026u;
    puts("b4_overturn prototype (SYNTHETIC traces, experiment parameters only)");
    test_config_and_cosines();
    test_startup_failsafe();
    test_canonical_poses();
    test_sphere_sweep();
    test_hold_hysteresis_and_brief_excursions();
    test_acceleration();
    test_invalid_stale_and_rejection();
    sweep();
    printf("PASS b4_overturn prototype: %d checks\n", checks);
    return 0;
}
