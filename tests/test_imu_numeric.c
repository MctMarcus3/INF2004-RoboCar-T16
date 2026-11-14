#include "imu_monitor.h"
#include <math.h>
#include <stdlib.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
static int angle_error(int a, int b)
{
    int e = abs(a - b);
    return e > 18000 ? 36000 - e : e;
}
static void test_semantic_config_bounds(void)
{
    imu_sample_t sample = {0};
    sample.valid = 1;
    sample.az_mg = 1000;
    sample.mx_mgauss = 400;
    sample.timestamp_us = 10000;
    for (unsigned field = 0; field < 3U; ++field)
    {
        imu_monitor_t monitor;
        imu_monitor_init(&monitor);
        imu_monitor_config_t config = imu_monitor_default_config();
        assert(imu_monitor_update(&monitor, &config, &sample));
        imu_monitor_t saved = monitor;
        sample.timestamp_us += 10000;
        /* These values fit their packed storage but exceed the documented
         * physical-domain bounds. Reject before changing any filter/history. */
        if (field == 0U) config.turn_threshold_ddps = 7201;
        if (field == 1U) config.impact_threshold_mg = 14189;
        if (field == 2U) config.stationary_threshold_mg = 14189;
        assert(!imu_monitor_update(&monitor, &config, &sample));
        assert(memcmp(&monitor, &saved, sizeof(monitor)) == 0);
        if (field == 0U) config.turn_threshold_ddps = 7200;
        if (field == 1U) config.impact_threshold_mg = 14188;
        if (field == 2U) config.stationary_threshold_mg = 14188;
        assert(imu_monitor_update(&monitor, &config, &sample));
    }
}
int main(void)
{
    test_semantic_config_bounds();
    const double radians = 3.14159265358979323846 / 180.0;
    int max_pitch = 0, max_roll = 0, max_heading = 0;
    unsigned cases = 0;
    imu_monitor_config_t config = imu_monitor_default_config();
    config.tilt_alpha_milli = 0;
    config.heading_alpha_milli = 0;
    /* Vertical field along the accelerometer's +1 g axis: 0, and inclinations
     * of about 15 and 45 degrees in either direction for a 400 mG horizontal
     * field. A horizontal-only field hides tilt-compensation errors. */
    const int verticals[] = {0, -107, 107, -400, 400};
    for (unsigned v = 0; v < sizeof(verticals) / sizeof(verticals[0]); ++v)
    {
        for (int pitch = -80; pitch <= 80; pitch += 10)
        {
            for (int roll = -170; roll <= 170; roll += 10)
            {
                for (int heading = 0; heading < 360; heading += 10)
                {
                    double p = pitch * radians, r = roll * radians, h = heading * radians;
                    /* Physically consistent: the SAME rotation, roll about x after
                     * pitch about y, maps gravity and the level field into the body. */
                    double lx = 400 * cos(h), ly = -400 * sin(h), lz = verticals[v];
                    double px = lx * cos(p) - lz * sin(p), pz = lx * sin(p) + lz * cos(p);
                    imu_sample_t sample = {0};
                    sample.valid = 1;
                    sample.timestamp_us = 10000;
                    sample.ax_mg = (int)lround(-1000 * sin(p));
                    sample.ay_mg = (int)lround(1000 * sin(r) * cos(p));
                    sample.az_mg = (int)lround(1000 * cos(r) * cos(p));
                    sample.mx_mgauss = (int)lround(px);
                    sample.my_mgauss = (int)lround(ly * cos(r) + pz * sin(r));
                    sample.mz_mgauss = (int)lround(-ly * sin(r) + pz * cos(r));
                    imu_monitor_t monitor;
                    imu_monitor_init(&monitor);
                    assert(imu_monitor_update(&monitor, &config, &sample));
                    int ep = abs(monitor.pitch_cd - pitch * 100),
                        er = angle_error(monitor.roll_cd, roll * 100);
                    int eh = angle_error(monitor.heading_cd, heading * 100);
                    if (ep > max_pitch)
                    {
                        max_pitch = ep;
                    }
                    if (er > max_roll)
                    {
                        max_roll = er;
                    }
                    if (eh > max_heading)
                    {
                        max_heading = eh;
                    }
                    assert(ep <= 10 && er <= 30 && eh <= 60);
                    cases++;
                }
            }
        }
    }
    /* Out-of-range/invalid samples cannot modify filter state or calibration. */
    imu_sample_t bad = {0};
    bad.valid = 1;
    bad.ax_mg = 5000;
    bad.az_mg = 1000;
    bad.mx_mgauss = 400;
    imu_monitor_t monitor;
    imu_monitor_init(&monitor);
    assert(!imu_monitor_update(&monitor, &config, &bad));
    imu_accel_calibration_t cal;
    imu_accel_calibration_begin(&cal);
    assert(!imu_accel_calibration_add(&cal, &bad));
    assert(cal.sample_count == 0);
    /* Inverted roll crossing +/-180 degrees must not filter through zero. */
    config.tilt_alpha_milli = 700;
    imu_monitor_init(&monitor);
    imu_sample_t wrap = {0};
    wrap.valid = 1;
    wrap.timestamp_us = 10000;
    wrap.ay_mg = 17;
    wrap.az_mg = -1000;
    wrap.mx_mgauss = 400;
    assert(imu_monitor_update(&monitor, &config, &wrap));
    assert(monitor.roll_cd > 17800);
    wrap.ay_mg = -17;
    wrap.timestamp_us += 10000;
    assert(imu_monitor_update(&monitor, &config, &wrap));
    assert(abs(monitor.roll_cd) > 17800);
    wrap.ay_mg = 17;
    wrap.timestamp_us += 10000;
    assert(imu_monitor_update(&monitor, &config, &wrap));
    assert(abs(monitor.roll_cd) > 17800);

    /* Compass-derived rate uses actual elapsed time, not capped integrator dt. */
    config.tilt_alpha_milli = config.heading_alpha_milli = 0;
    imu_monitor_init(&monitor);
    imu_sample_t timed = {0};
    timed.valid = 1;
    timed.az_mg = 1000;
    timed.mx_mgauss = 400;
    timed.timestamp_us = 10000;
    assert(imu_monitor_update(&monitor, &config, &timed));
    timed.mx_mgauss = 386;
    timed.my_mgauss = -104;
    timed.timestamp_us += 75000;
    assert(imu_monitor_update(&monitor, &config, &timed));
    assert(abs(monitor.turn_ddps - 2011) < 30);
    timed.mx_mgauss = 400;
    timed.my_mgauss = 0;
    timed.timestamp_us += 75000;
    assert(imu_monitor_update(&monitor, &config, &timed));
    assert(abs(monitor.turn_ddps + 2011) < 30); /* signed division must stay signed */
    imu_monitor_t saved = monitor;
    for (unsigned magnitude = 0; magnitude < 250; ++magnitude)
    {
        timed.az_mg = magnitude;
        timed.timestamp_us += 10000;
        assert(!imu_monitor_update(&monitor, &config, &timed));
        assert(monitor.previous_timestamp_us == saved.previous_timestamp_us);
        assert(monitor.pitch_cd == saved.pitch_cd && monitor.heading_cd == saved.heading_cd);
    }
    printf(
        "IMU 3D references: %u orientations, max error pitch=%d roll=%d heading=%d centidegrees.\n",
        cases, max_pitch, max_roll, max_heading);
}
