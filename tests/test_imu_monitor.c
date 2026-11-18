#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "imu_monitor.h"

#define GRAVITY_MPS2 (9.80665F)
#define DEG_TO_RAD   (0.01745329252F)

static imu_sample_t make_sample(float pitch_deg,
                                float vertical_acceleration_mps2,
                                float heading_deg,
                                uint64_t timestamp_us)
{
    imu_sample_t sample;
    float pitch_rad = pitch_deg * DEG_TO_RAD;
    float heading_rad = heading_deg * DEG_TO_RAD;
    float magnitude = GRAVITY_MPS2 + vertical_acceleration_mps2;

    sample.ax_mg = (int)lroundf((-magnitude * sinf(pitch_rad)) / GRAVITY_MPS2 * 1000.0F);
    sample.ay_mg = (int)lroundf((0.0F) / GRAVITY_MPS2 * 1000.0F);
    sample.az_mg = (int)lroundf((magnitude * cosf(pitch_rad)) / GRAVITY_MPS2 * 1000.0F);
    sample.mx_mgauss = (int)lroundf((0.4F * cosf(heading_rad)) * 1000.0F);
    sample.my_mgauss = (int)lroundf((-0.4F * sinf(heading_rad)) * 1000.0F);
    sample.mz_mgauss = (int)lroundf((0.0F) * 1000.0F);
    sample.timestamp_us = timestamp_us;
    sample.valid = 1;
    return sample;
}

static void run_samples(imu_monitor_t *monitor,
                        const imu_monitor_config_t *config,
                        float pitch_deg,
                        float vertical_acceleration_mps2,
                        float heading_deg,
                        uint32_t count,
                        uint64_t *timestamp_us)
{
    uint32_t index;

    for (index = 0U; index < count; index++)
    {
        imu_sample_t sample;
        *timestamp_us += 10000U;
        sample = make_sample(pitch_deg,
                             vertical_acceleration_mps2,
                             heading_deg,
                             *timestamp_us);
        assert(imu_monitor_update(monitor, config, &sample));
    }
}

int main(void)
{
    imu_monitor_t monitor;
    imu_monitor_config_t config;
    imu_accel_calibration_t calibration;
    imu_sample_t sample;
    uint64_t timestamp_us = 0U;
    uint32_t index;

    imu_monitor_init(&monitor);
    config = imu_monitor_default_config();

    imu_accel_calibration_begin(&calibration);
    for (index = 0U; index < 200U; index++)
    {
        sample = make_sample(0.0F, 0.0F, 0.0F, timestamp_us);
        assert(imu_accel_calibration_add(&calibration, &sample));
    }
    assert(imu_accel_calibration_finish(&monitor, &calibration));

    run_samples(&monitor, &config, 0.0F, 0.0F, 0.0F, 30U, &timestamp_us);
    assert(abs(monitor.pitch_cd) < 10);
    assert(monitor.motion_event == IMU_EVENT_STATIONARY);

    timestamp_us += 10000U;
    sample = make_sample(0.0F, 0.0F, 0.0F, timestamp_us);
    sample.ax_mg = 122;
    assert(imu_monitor_update(&monitor, &config, &sample));
    assert(monitor.motion_event == IMU_EVENT_ACCELERATING);

    run_samples(&monitor, &config, 0.0F, 0.0F, 0.0F, 20U, &timestamp_us);

    /*
     * Incomplete hump:
     * level -> climb -> level, without descending.
     * It must cancel rather than remain stuck in CLIMBING.
     */
    run_samples(&monitor,
                &config,
                8.0F,
                0.0F,
                0.0F,
                30U,
                &timestamp_us);

    assert(monitor.hump_state == IMU_HUMP_CLIMBING);

    run_samples(&monitor,
                &config,
                0.0F,
                0.0F,
                0.0F,
                100U,
                &timestamp_us);

    assert(monitor.hump_state == IMU_HUMP_IDLE);
    assert(monitor.completed_hump_count == 0U);
    assert(monitor.current_hump_height_um == 0);

    /*
     * Proper completed hump:
     * level -> climb -> descend -> level.
     */
    run_samples(&monitor, &config, 8.0F, 1.0F, 0.0F, 30U, &timestamp_us);
    assert(monitor.hump_state == IMU_HUMP_CLIMBING);

    run_samples(&monitor, &config, -8.0F, -1.0F, 0.0F, 35U, &timestamp_us);
    assert(monitor.hump_state == IMU_HUMP_DESCENDING);

    run_samples(&monitor, &config, 0.0F, 0.0F, 0.0F, 50U, &timestamp_us);
    assert(monitor.hump_state == IMU_HUMP_IDLE);
    assert(monitor.completed_hump_count == 1U);
    assert(monitor.last_completed_hump_height_mm <= 1000);

    run_samples(&monitor, &config, 0.0F, 0.0F, 40.0F, 5U, &timestamp_us);
    assert(abs(monitor.turn_ddps) >= (int)config.turn_threshold_ddps);

    /*
     * IMU collision detection was removed: a single 3 g sample (a knock or a
     * landing jolt) must not start the stop indication.
     */
    timestamp_us += 10000U;
    sample = make_sample(0.0F,
                         (3.0F * GRAVITY_MPS2) - GRAVITY_MPS2,
                         40.0F,
                         timestamp_us);
    assert(imu_monitor_update(&monitor, &config, &sample));
    assert(!monitor.collision_detected);
    assert(monitor.motion_event != IMU_EVENT_SUDDEN_IMPACT);
    run_samples(&monitor, &config, 0.0F, 0.0F, 40.0F, 5U, &timestamp_us);

    /*
     * Pickup (rule: 50 mg above 1 g for 120 ms).
     * 400 mg of excess on 12 samples spans 110 ms: not yet a pickup. The
     * 13th sample (120 ms) starts the stop indication.
     */
    run_samples(&monitor, &config, 0.0F, 0.4F * GRAVITY_MPS2, 40.0F, 12U, &timestamp_us);
    assert(!monitor.collision_detected);
    run_samples(&monitor, &config, 0.0F, 0.4F * GRAVITY_MPS2, 40.0F, 1U, &timestamp_us);
    assert(monitor.collision_detected);
    assert(monitor.motion_event == IMU_EVENT_SUDDEN_IMPACT);

    /*
     * Normal readings for 290 ms.
     * The 300 ms stop indication must still be active.
     */
    run_samples(&monitor,
                &config,
                0.0F,
                0.0F,
                40.0F,
                29U,
                &timestamp_us);

    assert(monitor.collision_detected);
    assert(monitor.motion_event == IMU_EVENT_SUDDEN_IMPACT);

    /*
     * After one more 10 ms sample, 300 ms has elapsed since the last
     * qualifying sample. The stop indication must clear.
     */
    run_samples(&monitor,
                &config,
                0.0F,
                0.0F,
                40.0F,
                1U,
                &timestamp_us);

    assert(!monitor.collision_detected);
    assert(monitor.motion_event != IMU_EVENT_SUDDEN_IMPACT);

    /* Corrupt sensor data must not contaminate the filter/history. */
    {
        const int saved_pitch = monitor.pitch_cd;
        const uint64_t saved_time = monitor.previous_timestamp_us;
        sample = make_sample(0.0F, 0.0F, 0.0F, timestamp_us + 10000U);
        sample.valid = 0;
        assert(!imu_monitor_update(&monitor, &config, &sample));
        assert(monitor.pitch_cd == saved_pitch);
        assert(monitor.previous_timestamp_us == saved_time);
    }
    printf("All imu_monitor tests passed.\n");
    return 0;
}
