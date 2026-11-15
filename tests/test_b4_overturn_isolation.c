/* PROTOTYPE: proves the guard does not alter the production IMU monitor.
 * Two monitors with the deployed configuration process the same synthetic
 * trace; only monitor B is also read by the guard. Their full state must stay
 * byte-identical after every sample, and the adapter's input must match an
 * independent calibrated-vector computation. Production sources are compiled
 * unmodified from the workspace copy. */
#include "b4_overturn_monitor.h"
#include "buddy4_utk.h"
#include "fixed_math.h"
#include "trace_model.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                                        \
    do                                                                                     \
    {                                                                                      \
        if (!(cond))                                                                       \
        {                                                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                \
            exit(1);                                                                       \
        }                                                                                  \
    } while (0)

static const int BIAS[3] = {37, -24, 31}; /* synthetic sensor offsets, mg */
static lcg_t rng = {0xb4u};
static uint64_t now_us = 1000000U;
static uint32_t right_count, left_count;
static double heading_deg;

static imu_sample_t make(double theta, double phi, double af, double au, double noise, bool valid,
                         double speed_mm_s)
{
    double v[3];
    tm_reading(theta, phi, af, 0, au, v);
    imu_sample_t s;
    memset(&s, 0, sizeof(s));
    s.timestamp_us = now_us;
    s.ax_mg = tm_round(v[0] + BIAS[0] + noise * lcg_gauss(&rng));
    s.ay_mg = tm_round(v[1] + BIAS[1] + noise * lcg_gauss(&rng));
    s.az_mg = tm_round(v[2] + BIAS[2] + noise * lcg_gauss(&rng));
    double r = heading_deg * M_PI / 180.0;
    s.mx_mgauss = tm_round(4000 * cos(r));
    s.my_mgauss = tm_round(-4000 * sin(r));
    s.mz_mgauss = -3000;
    s.valid = valid;
    right_count += (uint32_t)lround(speed_mm_s * 0.01 * 2.0); /* 2000 counts per metre */
    left_count += (uint32_t)lround(speed_mm_s * 0.01 * 2.0);
    s.odometry.timestamp_us = now_us;
    s.odometry.right_count = right_count;
    s.odometry.left_count = left_count;
    s.odometry.left_counts_per_metre = s.odometry.right_counts_per_metre = 2000U;
    s.odometry.valid = 1U;
    now_us += 10000U;
    return s;
}

int main(void)
{
    imu_monitor_config_t c = imu_monitor_default_config();
    c.use_encoder_height = 1;
    imu_monitor_config_set_roll_track_width_mm(&c, BUDDY4_ROLL_TRACK_WIDTH_MM);
    c.maximum_hump_duration_ms = 15000;
    imu_monitor_config_set_kinc_imu_height_mm(&c, BUDDY4_KINC_IMU_HEIGHT_MM);
    imu_monitor_t a, b;
    imu_monitor_init(&a);
    imu_monitor_init(&b);
    imu_accel_calibration_t cal;
    imu_accel_calibration_begin(&cal);
    for (int i = 0; i < 200; ++i)
    {
        imu_sample_t s = make(0, 0, 0, 0, 3, true, 0);
        CHECK(imu_accel_calibration_add(&cal, &s));
    }
    CHECK(imu_accel_calibration_finish(&a, &cal) && imu_accel_calibration_finish(&b, &cal));
    b4_overturn_config_t gc = {4500, 3000, 250, 500, 200, 100}; /* experiment values */
    b4_overturn_t g;
    CHECK(b4_overturn_init(&g, &gc));
    int samples = 0, accepted = 0, rejected = 0, mag_mismatch = 0, vec_mismatch = 0;
    for (int phase = 0; phase < 9; ++phase)
    {
        int n = phase == 4 ? 30 : phase == 5 ? 5 : 150;
        for (int i = 0; i < n; ++i)
        {
            double s01 = (double)i / n, th = 0, ph = 0, af = 0, au = 0, speed = 150;
            bool valid = true;
            switch (phase)
            {
                case 0: speed = 0; break;                                     /* rest */
                case 1: af = 80; break;                                       /* drive off */
                case 2: th = 8 * sin(2 * M_PI * s01); au = 15 * sin(2 * M_PI * s01); break; /* two-wheel hump */
                case 3: ph = 6 * sin(M_PI * s01); break;                      /* one-wheel hump */
                case 4: valid = (i % 3) != 0; heading_deg += 3; break;        /* invalid samples + turn */
                case 5: au = -980; speed = 0; break;                          /* 50 ms near free fall */
                case 6: ph = 90 * tm_minjerk(s01 * 2); speed = 0; break;      /* tip to side */
                case 7: ph = 90 + 90 * tm_minjerk(s01 * 2); speed = 0; break; /* roll on to inverted */
                default: ph = 180 - 180 * tm_minjerk(s01 * 2); speed = 0; break; /* back upright */
            }
            imu_sample_t s = make(th, ph, af, au, 6, valid, speed);
            if (phase == 4 && i == 11) s.timestamp_us -= 10000U; /* repeats the accepted i=10 timestamp */
            bool ra = imu_monitor_update(&a, &c, &s);
            bool rb = imu_monitor_update(&b, &c, &s);
            CHECK(ra == rb);
            ++samples;
            if (rb)
            {
                ++accepted;
                b4_overturn_input_t in = b4_overturn_input_from_monitor(&b, &s);
                /* Independent |a|: fx_isqrt of the calibrated vector, compared
                 * with the magnitude the monitor itself stored. */
                b4_overturn_input_t ref = b4_overturn_input_from_vector(
                    s.ax_mg - b.accel_bias_x_mg, s.ay_mg - b.accel_bias_y_mg,
                    s.az_mg - b.accel_bias_z_mg, s.timestamp_us, true);
                if (in.magnitude_mg != ref.magnitude_mg) ++mag_mismatch;
                if (in.ax_mg != ref.ax_mg || in.ay_mg != ref.ay_mg || in.az_mg != ref.az_mg) ++vec_mismatch;
                b4_overturn_update(&g, &in);
            }
            else
            {
                ++rejected;
            }
            CHECK(memcmp(&a, &b, sizeof(a)) == 0);
        }
    }
    CHECK(mag_mismatch == 0 && vec_mismatch == 0);
    CHECK(g.overturn_events == 1 && !g.unsafe);
    printf("Isolation: %d samples (%d accepted, %d rejected by the monitor); monitor state byte-identical "
           "with and without the guard after every sample; adapter magnitude/vector mismatches %d/%d; "
           "guard events %u (tip-over), final %s; monitor bias %d/%d/%d mg (synthetic %d/%d/%d)\n",
           samples, accepted, rejected, mag_mismatch, vec_mismatch, g.overturn_events,
           g.unsafe ? "UNSAFE" : "safe", b.accel_bias_x_mg, b.accel_bias_y_mg, b.accel_bias_z_mg,
           BIAS[0], BIAS[1], BIAS[2]);
    return 0;
}
