/* Heading-derived turn rate and TURNING classification: host tests of the
 * CURRENT implementation in imu_monitor.c (single-sample classification, event
 * priority, heading filter, timestamps and north wrap).
 *
 * Inputs are synthetic and generated with the project's integer fx_sincos_q15(),
 * so every run is deterministic and platform independent. Gravity and the
 * magnetic field are rotated together (pitch about y, then roll about x, as in
 * test_imu_numeric), so a pure tilt carries no yaw.
 *
 * Values marked [characterisation] record what the current code produces for
 * one exact synthetic input. They detect unreviewed behaviour changes; they are
 * NOT accuracy targets, false-event limits or requirements, and the synthetic
 * noise and motions are not a model of the physical sensor. A reviewed change
 * to the filter or classifier is expected to update them. */
#include "fixed_math.h"
#include "imu_monitor.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

/* Monitor settings applied by buddy4_init() (buddy4_utk.c, buddy4_utk.h),
 * repeated because buddy4_utk.h pulls in the kernel headers. */
#define DEPLOYED_ROLL_TRACK_WIDTH_MM 111U
#define DEPLOYED_MAXIMUM_HUMP_DURATION_MS 15000U
#define DEPLOYED_KINC_IMU_HEIGHT_MM 135U

#define FIELD_H_MG 400  /* horizontal field */
#define FIELD_V_MG -107 /* vertical field: about 15 degrees inclination */

typedef struct
{
    int32_t yaw_cd, pitch_cd, roll_cd; /* yaw uses the heading convention of imu_monitor.c */
    int32_t forward_mg, vertical_mg;   /* added linear acceleration (vehicle x, z) */
    int32_t mag_noise[3], acc_noise[3];
} pose_t;

typedef struct
{
    unsigned samples, turning, masked; /* masked: |turn| >= threshold but not TURNING */
    int max_turn;
    int64_t sum_turn, sum_square;
    uint32_t hash;
} tally_t;

static unsigned mismatches;

static void characterise(const char *what, long current, long recorded)
{
    if (current != recorded)
    {
        printf("FAIL characterisation %s: current %ld, recorded %ld\n", what, current, recorded);
        mismatches++;
    }
}

static int32_t q15_round(int64_t v)
{
    return (int32_t)(v >= 0 ? (v + 16384) / 32768 : -((-v + 16384) / 32768));
}

static imu_sample_t make_sample(const pose_t *p, uint64_t t)
{
    int32_t sh, ch, sp, cp, sr, cr;
    fx_sincos_q15(p->yaw_cd, &sh, &ch);
    fx_sincos_q15(p->pitch_cd, &sp, &cp);
    fx_sincos_q15(p->roll_cd, &sr, &cr);
    /* Level field (Q15): x = H cos(yaw), y = -H sin(yaw), z = V; then pitch, then roll. */
    const int64_t lx = (int64_t)FIELD_H_MG * ch, ly = -(int64_t)FIELD_H_MG * sh;
    const int64_t lz = (int64_t)FIELD_V_MG * 32768;
    const int64_t px = (lx * cp - lz * sp) / 32768, pz = (lx * sp + lz * cp) / 32768;
    imu_sample_t s = {0};
    s.valid = 1;
    s.timestamp_us = t;
    s.ax_mg = q15_round(-1000LL * sp) + p->forward_mg + p->acc_noise[0];
    s.ay_mg = q15_round((int64_t)1000 * sr * cp / 32768) + p->acc_noise[1];
    s.az_mg = q15_round((int64_t)1000 * cr * cp / 32768) + p->vertical_mg + p->acc_noise[2];
    s.mx_mgauss = q15_round(px) + p->mag_noise[0];
    s.my_mgauss = q15_round((ly * cr + pz * sr) / 32768) + p->mag_noise[1];
    s.mz_mgauss = q15_round((-ly * sr + pz * cr) / 32768) + p->mag_noise[2];
    return s;
}

static imu_monitor_config_t unfiltered(void)
{
    imu_monitor_config_t c = imu_monitor_default_config();
    c.tilt_alpha_milli = 0; /* as test_buddy4_requirements: isolate single steps */
    c.heading_alpha_milli = 0;
    return c;
}

static imu_monitor_config_t deployed(void)
{
    imu_monitor_config_t c = imu_monitor_default_config();
    c.use_encoder_height = 1;
    imu_monitor_config_set_roll_track_width_mm(&c, DEPLOYED_ROLL_TRACK_WIDTH_MM);
    c.maximum_hump_duration_ms = DEPLOYED_MAXIMUM_HUMP_DURATION_MS;
    imu_monitor_config_set_kinc_imu_height_mm(&c, DEPLOYED_KINC_IMU_HEIGHT_MM);
    return c;
}

static int heading_delta(int a, int b)
{
    int d = a - b;
    if (d > 18000) d -= 36000;
    if (d < -18000) d += 36000;
    return d;
}

/* One update plus the invariants of the current implementation:
 * heading in 0..35999; turn = clamp(change of reported heading x 100000 /
 * actual interval, +/-7200); classify() priority pickup stop (code 6) > climbing >
 * descending > TURNING (|turn| >= threshold, this sample only) > others, with
 * HUMP_INCOMPLETE on the sample that records an incomplete result. */
static void feed(imu_monitor_t *m, const imu_monitor_config_t *c, const pose_t *p, uint64_t *t,
                 unsigned dt_us, tally_t *tally)
{
    const int was_initialized = m->initialized;
    const int previous_heading = m->heading_cd;
    const uint64_t previous_t = m->previous_timestamp_us;
    const uint32_t previous_result = m->hump_result.sequence;
    *t += dt_us;
    const imu_sample_t s = make_sample(p, *t);
    const int accepted = imu_monitor_update(m, c, &s);
    assert(accepted);
    const int turn = m->turn_ddps;
    assert(m->heading_cd < 36000);
    if (was_initialized)
    {
        int64_t expected =
            (int64_t)heading_delta(m->heading_cd, previous_heading) * 100000 / (int64_t)(*t - previous_t);
        if (expected > 7200) expected = 7200;
        if (expected < -7200) expected = -7200;
        assert(turn == expected);
    }
    else
    {
        assert(turn == 0);
    }
    const int over = abs(turn) >= (int)c->turn_threshold_ddps;
    const int incomplete_now =
        m->hump_result.sequence != previous_result && m->hump_result.kind == HUMP_RESULT_INCOMPLETE;
    if (m->collision_detected)
        assert(m->motion_event == IMU_EVENT_SUDDEN_IMPACT);
    else if (incomplete_now)
        assert(m->motion_event == IMU_EVENT_HUMP_INCOMPLETE);
    else if (m->hump_state == IMU_HUMP_CLIMBING)
        assert(m->motion_event == IMU_EVENT_CLIMBING_HUMP);
    else if (m->hump_state == IMU_HUMP_DESCENDING)
        assert(m->motion_event == IMU_EVENT_DESCENDING_HUMP);
    else if (over)
        assert(m->motion_event == IMU_EVENT_TURNING);
    else
        assert(m->motion_event == IMU_EVENT_STATIONARY || m->motion_event == IMU_EVENT_MOVING ||
               m->motion_event == IMU_EVENT_ACCELERATING);
    if (tally)
    {
        tally->samples++;
        if (m->motion_event == IMU_EVENT_TURNING)
            tally->turning++;
        else if (over)
            tally->masked++;
        if (abs(turn) > tally->max_turn) tally->max_turn = abs(turn);
        tally->sum_turn += turn;
        tally->sum_square += (int64_t)turn * turn;
        tally->hash = (tally->hash ^ (uint32_t)(turn + 7200) ^ ((uint32_t)m->heading_cd << 14) ^
                       ((uint32_t)m->motion_event << 29)) * 16777619U;
    }
}

static void start(imu_monitor_t *m, const imu_monitor_config_t *c, const pose_t *p, uint64_t *t)
{
    imu_monitor_init(m);
    *t = 1000000;
    feed(m, c, p, t, 10000, NULL);
}

static void settle(imu_monitor_t *m, const imu_monitor_config_t *c, const pose_t *p, uint64_t *t,
                   unsigned samples)
{
    for (unsigned i = 0; i < samples; ++i) feed(m, c, p, t, 10000, NULL);
}

/* 1. The pickup stop and hump events take priority over a simultaneous turn. */
static void test_priority(void)
{
    const imu_monitor_config_t configs[2] = {unfiltered(), deployed()};
    for (unsigned k = 0; k < 2; ++k)
    {
        const imu_monitor_config_t *c = &configs[k];
        const int threshold = (int)c->turn_threshold_ddps;
        imu_monitor_t m;
        uint64_t t;
        pose_t p = {0};
        start(&m, c, &p, &t);
        settle(&m, c, &p, &t, 30);
        /* The legacy (acceleration-only) path classifies pitch alone. The
         * deployed encoder path reports CLIMBING/DESCENDING only during a
         * confirmed crossing, which needs encoder travel; these samples carry
         * none, so a held pitch is IDLE there and a simultaneous turn is
         * TURNING. Hump precedence during a confirmed crossing on the deployed
         * path is checked in test_buddy4_terrain. */
        const int pitch_sets_state = !c->use_encoder_height;

        /* Nose up 5 degrees; with the pitch held, the heading moves 5 degrees in 10 ms. */
        p.pitch_cd = 500;
        settle(&m, c, &p, &t, 20);
        if (pitch_sets_state)
            assert(m.hump_state == IMU_HUMP_CLIMBING && m.motion_event == IMU_EVENT_CLIMBING_HUMP);
        else
            assert(!m.hump_sequence_active && m.hump_state == IMU_HUMP_IDLE &&
                   m.motion_event != IMU_EVENT_CLIMBING_HUMP);
        p.yaw_cd += 500;
        feed(&m, c, &p, &t, 10000, NULL);
        assert(abs(m.turn_ddps) >= threshold &&
               m.motion_event == (pitch_sets_state ? IMU_EVENT_CLIMBING_HUMP : IMU_EVENT_TURNING));

        /* Nose down 5 degrees with another heading step. */
        p.pitch_cd = -500;
        settle(&m, c, &p, &t, 20);
        assert(m.hump_state == (pitch_sets_state ? IMU_HUMP_DESCENDING : IMU_HUMP_IDLE));
        p.yaw_cd += 500;
        feed(&m, c, &p, &t, 10000, NULL);
        assert(abs(m.turn_ddps) >= threshold &&
               m.motion_event == (pitch_sets_state ? IMU_EVENT_DESCENDING_HUMP : IMU_EVENT_TURNING));

        /* Back to level: idle and no turn. */
        p.pitch_cd = 0;
        settle(&m, c, &p, &t, 100);
        assert(m.hump_state == IMU_HUMP_IDLE && m.motion_event == IMU_EVENT_STATIONARY);

        /* IMU collision detection was removed: one 1600 mg sample with a
         * heading step is TURNING, not a stop. */
        p.vertical_mg = 600;
        p.yaw_cd += 500;
        feed(&m, c, &p, &t, 10000, NULL);
        assert(!m.collision_detected && abs(m.turn_ddps) >= threshold);
        assert(m.motion_event == IMU_EVENT_TURNING);
        p.vertical_mg = 0;
        feed(&m, c, &p, &t, 10000, NULL);
        /* Pickup stop: 400 mg above 1 g for 120 ms (13 samples), the last with
         * a heading step, then another step inside the 300 ms hold: both are
         * the stop indication (code 6), not TURNING. */
        p.vertical_mg = 400;
        settle(&m, c, &p, &t, 12);
        assert(!m.collision_detected);
        p.yaw_cd += 500;
        feed(&m, c, &p, &t, 10000, NULL);
        assert(m.collision_detected && abs(m.turn_ddps) >= threshold);
        assert(m.motion_event == IMU_EVENT_SUDDEN_IMPACT);
        p.vertical_mg = 0;
        p.yaw_cd += 500;
        feed(&m, c, &p, &t, 10000, NULL);
        assert(m.collision_detected && abs(m.turn_ddps) >= threshold);
        assert(m.motion_event == IMU_EVENT_SUDDEN_IMPACT);
        settle(&m, c, &p, &t, 40);
        assert(!m.collision_detected);

        /* Control: the same heading step on level ground is TURNING. */
        p.yaw_cd += 500;
        feed(&m, c, &p, &t, 10000, NULL);
        assert(abs(m.turn_ddps) >= threshold && m.motion_event == IMU_EVENT_TURNING);

        /* Current behaviour: a roll-only tilt without a confirmed crossing sets no
         * hump state, so a simultaneous turn is reported as TURNING. */
        p.roll_cd = 800;
        settle(&m, c, &p, &t, 20);
        assert(m.hump_state == IMU_HUMP_IDLE);
        p.yaw_cd += 500;
        feed(&m, c, &p, &t, 10000, NULL);
        assert(abs(m.turn_ddps) >= threshold && m.motion_event == IMU_EVENT_TURNING);
    }
    puts("PASS turn-rate priority: the pickup stop (code 6, including the 300 ms hold) takes "
         "precedence over a simultaneous >= 25 deg/s turn in both configurations; CLIMBING_HUMP and "
         "DESCENDING_HUMP take precedence on the legacy path; on the deployed path a pitch or roll "
         "tilt without a confirmed crossing is IDLE and does not mask TURNING; the same turn on "
         "level ground is TURNING");
}

/* 2. TURNING is decided on each sample at |turn| >= threshold, with no hold. */
static void test_single_sample(void)
{
    const imu_monitor_config_t c = unfiltered();
    const int threshold = (int)c.turn_threshold_ddps;
    /* 1- and 2-degree steps: intervals of about 40 ms and 80 ms; the second is
     * beyond maximum_dt_us (50 ms), and the rate still uses the actual interval. */
    for (unsigned k = 0; k < 4; ++k)
    {
        const int step = k < 2 ? 100 : 200;
        const int sign = (k & 1U) ? 1 : -1;
        imu_monitor_t m;
        uint64_t t;
        pose_t p = {0};
        p.yaw_cd = 9200;
        start(&m, &c, &p, &t);
        settle(&m, &c, &p, &t, 1);
        /* Measure the reported heading change for the step, then pick the
         * interval that puts the rate exactly on, and one count below, 25.0 deg/s. */
        pose_t q = p;
        q.yaw_cd += sign * step;
        imu_monitor_t probe = m;
        uint64_t tp = t;
        feed(&probe, &c, &q, &tp, 40000, NULL);
        const int delta = abs(heading_delta(probe.heading_cd, m.heading_cd));
        assert(delta >= step - 10 && delta <= step + 10);
        const unsigned dt_on = (unsigned)(delta * 100000 / threshold);

        imu_monitor_t below = m;
        uint64_t tb = t;
        feed(&below, &c, &q, &tb, dt_on + 1, NULL);
        assert(below.turn_ddps == sign * (threshold - 1));
        assert(below.motion_event == IMU_EVENT_STATIONARY);

        feed(&m, &c, &q, &t, dt_on, NULL);
        assert(m.turn_ddps == sign * threshold && m.motion_event == IMU_EVENT_TURNING);
        /* No hold: the next sample without a heading change is not TURNING. */
        feed(&m, &c, &q, &t, 10000, NULL);
        assert(m.turn_ddps == 0 && m.motion_event == IMU_EVENT_STATIONARY);
    }

    /* Deployed heading filter: one 1.4-degree step gives one TURNING sample; the
     * filtered rate is below the threshold on the next sample. */
    const imu_monitor_config_t f = deployed();
    imu_monitor_t m;
    uint64_t t;
    pose_t p = {0};
    p.yaw_cd = 9200;
    start(&m, &f, &p, &t);
    settle(&m, &f, &p, &t, 50);
    p.yaw_cd += 140;
    feed(&m, &f, &p, &t, 10000, NULL);
    const int first = m.turn_ddps;
    assert(first >= (int)f.turn_threshold_ddps && m.motion_event == IMU_EVENT_TURNING);
    feed(&m, &f, &p, &t, 10000, NULL);
    const int second = m.turn_ddps;
    assert(second > 0 && second < (int)f.turn_threshold_ddps && m.motion_event != IMU_EVENT_TURNING);
    printf("PASS turn-rate single sample: TURNING at exactly 25.0 deg/s, not at 24.9 deg/s (both "
           "directions; intervals of about 40 and 80 ms); no hold on the next sample; deployed "
           "filter, one 1.4-degree step: "
           "%d.%d then %d.%d deg/s\n",
           first / 10, first % 10, second / 10, second % 10);
}

static uint32_t next_random(uint32_t *state)
{
    uint32_t x = *state; /* xorshift32 */
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *state = x;
}

/* Sum of four uniform integers in -amplitude..amplitude: bounded, roughly
 * bell-shaped, standard deviation 2 x sqrt(amplitude x (amplitude + 1) / 3). */
static int noise(uint32_t *state, int amplitude)
{
    int sum = 0;
    for (unsigned i = 0; i < 4; ++i)
        sum += (int)(next_random(state) % (uint32_t)(2 * amplitude + 1)) - amplitude;
    return sum;
}

/* 60 s stationary, deployed configuration, release lateness 0..175 us (the
 * largest lateness reported on hardware) that does not accumulate. */
static tally_t stationary_run(int mag_amplitude, int acc_amplitude, uint32_t seed)
{
    const imu_monitor_config_t c = deployed();
    imu_monitor_t m;
    uint64_t t;
    pose_t p = {0};
    p.yaw_cd = 9200;
    start(&m, &c, &p, &t);
    const int level_heading = m.heading_cd;
    tally_t tally = {0};
    tally.hash = 2166136261U;
    uint32_t state = seed;
    for (unsigned i = 0; i < 6000; ++i)
    {
        for (unsigned a = 0; a < 3; ++a)
        {
            p.mag_noise[a] = mag_amplitude ? noise(&state, mag_amplitude) : 0;
            p.acc_noise[a] = acc_amplitude ? noise(&state, acc_amplitude) : 0;
        }
        const unsigned lateness = next_random(&state) % 176U;
        feed(&m, &c, &p, &t, 10000U + lateness, &tally);
        t -= lateness;
        if (!mag_amplitude && !acc_amplitude) assert(m.heading_cd == level_heading);
    }
    return tally;
}

static int standard_deviation_ddps(const tally_t *a)
{
    const int64_t n = a->samples;
    return (int)fx_isqrt((uint64_t)((a->sum_square * n - a->sum_turn * a->sum_turn) / (n * n)));
}

/* 3a. Deterministic stationary heading noise. */
static void test_stationary_noise(void)
{
    const unsigned before = mismatches;
    const tally_t quiet = stationary_run(0, 0, 1U);
    assert(quiet.turning == 0 && quiet.masked == 0 && quiet.max_turn == 0);

    static const struct
    {
        int mag, acc;
        uint32_t seed;
        int sd, max;
        unsigned turning;
    } levels[] = {
        /* noise() amplitude (mG, mg), seed; recorded sd and max (ddps), TURNING */
        {1, 1, 0x2545F491U, 47, 160, 0},
        {2, 1, 0x9E3779B9U, 83, 282, 10},
    };
    char line[2][96];
    for (unsigned k = 0; k < 2; ++k)
    {
        const tally_t a = stationary_run(levels[k].mag, levels[k].acc, levels[k].seed);
        const tally_t b = stationary_run(levels[k].mag, levels[k].acc, levels[k].seed);
        assert(a.hash == b.hash && a.turning == b.turning && a.max_turn == b.max_turn);
        assert(a.masked == 0); /* level and still: no hump state, no impact */
        const int sd = standard_deviation_ddps(&a);
        characterise("stationary sd", sd, levels[k].sd);
        characterise("stationary max", a.max_turn, levels[k].max);
        characterise("stationary TURNING", (long)a.turning, (long)levels[k].turning);
        snprintf(line[k], sizeof line[k], "4 x +/-%d mG, 4 x +/-%d mg: sd %d.%d, max %d.%d deg/s, %u TURNING",
                 levels[k].mag, levels[k].acc, sd / 10, sd % 10, a.max_turn / 10, a.max_turn % 10,
                 a.turning);
    }
    printf("%s turn-rate stationary (6000 samples, 0..175 us lateness): noise-free input keeps the "
           "heading constant and never turns; seeded noise is reproducible; %s; %s "
           "[characterisation]\n",
           mismatches == before ? "PASS" : "FAIL", line[0], line[1]);
}

/* Raised-cosine profile 0 -> 1000 -> 0 over ramp, hold, ramp (in samples). */
static int profile_milli(unsigned i, unsigned ramp, unsigned hold)
{
    int32_t s, c;
    if (i < ramp)
    {
        fx_sincos_q15((int32_t)(18000U * i / ramp), &s, &c);
        return (int)((32768 - c) * 1000 / 65536);
    }
    if (i < ramp + hold) return 1000;
    if (i < 2 * ramp + hold)
    {
        fx_sincos_q15((int32_t)(18000U * (i - ramp - hold) / ramp), &s, &c);
        return (int)((32768 + c) * 1000 / 65536);
    }
    return 0;
}

/* One sine period of forward acceleration during each ramp, in mg. */
static int pulse_mg(unsigned i, unsigned ramp, unsigned hold, int amplitude)
{
    int32_t s, c;
    if (i < ramp)
    {
        fx_sincos_q15((int32_t)(36000U * i / ramp), &s, &c);
        return amplitude * s / 32768;
    }
    if (i >= ramp + hold && i < 2 * ramp + hold)
    {
        fx_sincos_q15((int32_t)(36000U * (i - ramp - hold) / ramp), &s, &c);
        return -amplitude * s / 32768;
    }
    return 0;
}

/* Constant yaw; tilt ramps up over ramp samples, is held 1 s, ramps back;
 * deployed configuration. */
static tally_t tilt_run(int32_t yaw_cd, int pitch_cd, int roll_cd, int pulse, unsigned ramp)
{
    const imu_monitor_config_t c = deployed();
    const unsigned hold = 100;
    imu_monitor_t m;
    uint64_t t;
    pose_t p = {0};
    p.yaw_cd = yaw_cd;
    start(&m, &c, &p, &t);
    settle(&m, &c, &p, &t, 100);
    const int level_heading = m.heading_cd;
    tally_t tally = {0};
    for (unsigned i = 0; i < 2 * ramp + hold + 100; ++i)
    {
        const int w = profile_milli(i, ramp, hold);
        p.pitch_cd = pitch_cd * w / 1000;
        p.roll_cd = roll_cd * w / 1000;
        p.forward_mg = pulse_mg(i, ramp, hold, pulse);
        feed(&m, &c, &p, &t, 10000, &tally);
        /* Settled tilt and settled level: heading within the 60 cd static
         * tolerance used by test_imu_numeric. */
        if ((i >= ramp + 60 && i < ramp + hold) || i >= 2 * ramp + hold + 60)
            assert(abs(heading_delta(m.heading_cd, level_heading)) <= 60);
    }
    return tally;
}

/* 3b. Tilt transients without yaw at heading 45 degrees, where pitch and roll
 * both couple into the heading (near 0 or 90 degrees one of them barely does):
 * 10 degrees over 200 ms, held 1 s, returned over 200 ms, alone and with one
 * forward acceleration pulse during each ramp. */
static void test_tilt_transients(void)
{
    const unsigned before = mismatches;
    static const struct
    {
        const char *name;
        int pitch, roll, pulse;
        int max;
        unsigned turning, masked;
    } cases[] = {
        /* recorded: max |turn| (ddps), TURNING samples, masked samples.
         * The 200 mg cases were 2/8 and 1/9 while the deployed path published
         * the raw pitch class outside a crossing: the pulse's apparent pitch
         * set CLIMBING/DESCENDING and masked those turns. These synthetic
         * runs have no encoder travel, so no crossing is confirmed; the same
         * 10 above-threshold samples (max |turn| unchanged) are now TURNING. */
        {"pitch", 1000, 0, 0, 40, 0, 0},
        {"roll", 0, 1000, 0, 40, 0, 0},
        {"pitch+100mg", 1000, 0, 100, 150, 0, 0},
        {"roll+100mg", 0, 1000, 100, 180, 0, 0},
        {"pitch+200mg", 1000, 0, 200, 310, 10, 0},
        {"roll+200mg", 0, 1000, 200, 340, 10, 0},
    };
    enum { CASES = sizeof cases / sizeof cases[0] };
    char text[CASES][64];
    for (unsigned k = 0; k < CASES; ++k)
    {
        const tally_t tally = tilt_run(4500, cases[k].pitch, cases[k].roll, cases[k].pulse, 20);
        characterise(cases[k].name, tally.max_turn, cases[k].max);
        characterise(cases[k].name, (long)tally.turning, (long)cases[k].turning);
        characterise(cases[k].name, (long)tally.masked, (long)cases[k].masked);
        snprintf(text[k], sizeof text[k], "%s %d.%d deg/s %u/%u", cases[k].name, tally.max_turn / 10,
                 tally.max_turn % 10, tally.turning, tally.masked);
    }
    printf("%s turn-rate tilt transients (heading 45 degrees, about 15 degrees inclination, no yaw; "
           "settled heading within 0.6 degrees; max |turn|, TURNING/masked samples): "
           "%s; %s; %s; %s; %s; %s [characterisation]\n",
           mismatches == before ? "PASS" : "FAIL", text[0], text[1], text[2], text[3], text[4], text[5]);
}

/* 4. Magnetometer at 75 Hz read every 10 ms: one read in four repeats the
 * previous magnetometer sample. Steady turns, including across north. */
static void repeated_turn(const imu_monitor_config_t *c, int32_t start_cd, int rate_ddps, int crosses_north)
{
    imu_monitor_t m;
    uint64_t t;
    pose_t p = {0};
    p.yaw_cd = start_cd;
    start(&m, c, &p, &t);
    settle(&m, c, &p, &t, 20);
    int64_t last_mag_index = -1, window_sum = 0;
    int previous_turn = 0, min_turn = 7200, max_turn = -7200, crossings = 0, crossing_turn = 0;
    unsigned repeats = 0;
    for (unsigned i = 1; i <= 300; ++i)
    {
        const int64_t mag_index = (int64_t)i * 10000 * 3 / 40000; /* 75 Hz samples so far */
        const int64_t mag_us = mag_index * 40000 / 3;
        const int repeated = mag_index == last_mag_index;
        last_mag_index = mag_index;
        const int64_t yaw = start_cd + (int64_t)rate_ddps * mag_us / 100000;
        p.yaw_cd = (int32_t)(((yaw % 36000) + 36000) % 36000);
        const int before = m.heading_cd;
        feed(&m, c, &p, &t, 10000, NULL);
        const int turn = m.turn_ddps;
        if (i > 60) /* filter settled; the window 61..300 is 60 whole 40 ms cycles */
        {
            window_sum += turn;
            if (c->heading_alpha_milli == 0)
                assert(repeated ? turn == 0 && m.motion_event != IMU_EVENT_TURNING : turn * rate_ddps > 0);
            else
                assert(turn * rate_ddps > 0 && (!repeated || abs(turn) < abs(previous_turn)));
            repeats += (unsigned)repeated;
            if (abs(m.heading_cd - before) > 18000)
            {
                crossings++;
                crossing_turn = turn;
            }
            else
            {
                if (turn < min_turn) min_turn = turn;
                if (turn > max_turn) max_turn = turn;
            }
        }
        previous_turn = turn;
    }
    assert(repeats == 60);
    assert(crossings == crosses_north);
    if (crossings) assert(crossing_turn >= min_turn && crossing_turn <= max_turn);
    /* Average over the window: within the 1 deg/s tolerance of test_buddy4_requirements. */
    assert(llabs(window_sum / 240 - rate_ddps) <= 10);
}

static void test_repeats_and_wrap(void)
{
    const imu_monitor_config_t raw = unfiltered(), filtered = deployed();
    static const struct
    {
        int32_t start;
        int rate, crosses_north;
    } cases[] = {
        {9200, 300, 0}, {9200, -300, 0}, {4500, 900, 0}, {33000, 300, 1},
        {3000, -300, 1}, {30000, 900, 1}, {6000, -900, 1},
    };
    for (unsigned k = 0; k < sizeof cases / sizeof cases[0]; ++k)
    {
        repeated_turn(&raw, cases[k].start, cases[k].rate, cases[k].crosses_north);
        repeated_turn(&filtered, cases[k].start, cases[k].rate, cases[k].crosses_north);
    }
    puts("PASS turn-rate 75 Hz repeats and north wrap: 60 repeated reads per 240-sample window; "
         "unfiltered repeats give 0 deg/s and no TURNING; deployed-filter repeats lower the rate "
         "without reversing it; 30 and 90 deg/s, both directions, crossing north without a rate "
         "outlier; window average within 1 deg/s of the commanded rate");
}

int main(void)
{
    test_priority();
    test_single_sample();
    test_stationary_noise();
    test_tilt_transients();
    test_repeats_and_wrap();
    if (mismatches)
    {
        printf("FAIL turn-rate characterisation: %u recorded value(s) differ from the current "
               "implementation\n",
               mismatches);
        return 1;
    }
    return 0;
}
