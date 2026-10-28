#include "terrain_height.h"
#include "fixed_math.h"
#include "imu_monitor.h"
#include <stddef.h>
#include <string.h>

void terrain_height_init(TerrainHeight *height)
{
    if (height != NULL)
    {
        memset(height, 0, sizeof(*height));
    }
}

void terrain_height_invalidate(TerrainHeight *height)
{
    if (height == NULL)
    {
        return;
    }
    if (height->active)
    {
        height->incomplete = 1U;
    }
    height->active = height->descended = height->ready = height->valid = 0U;
    height->height_um = 0;
    height->peak_um = 0U;
    height->initialized = 0U;
}

void terrain_height_fuse(TerrainHeight *height, uint64_t sample_us, uint64_t fusion_us,
                         uint64_t odometry_us, int32_t distance, int32_t pitch, unsigned hump_state,
                         bool encoder_valid)
{
    if (sample_us > fusion_us || fusion_us - sample_us > 100000U)
    {
        terrain_height_invalidate(height);
        return;
    }
    terrain_height_update(height, fusion_us, odometry_us, distance, pitch, hump_state,
                          encoder_valid);
}

void terrain_height_update(TerrainHeight *height, uint64_t now, uint64_t odometry_us,
                           int32_t distance, int32_t pitch, unsigned hump_state, bool encoder_valid)
{
    if (height == NULL)
    {
        return;
    }
    height->completed = 0U;
    if (!encoder_valid || now < odometry_us || now - odometry_us > 150000U || pitch < -9000 ||
        pitch > 9000 || hump_state > IMU_HUMP_DESCENDING ||
        (height->initialized &&
         (now <= height->previous_timestamp_us || now - height->previous_timestamp_us > 150000U)))
    {
        terrain_height_invalidate(height);
        return;
    }
    if (!height->initialized)
    {
        height->previous_distance_mm = distance;
        height->previous_pitch_cd = pitch;
        height->previous_timestamp_us = now;
        height->previous_odometry_us = odometry_us;
        height->initialized = 1U;
        height->ready = hump_state == IMU_HUMP_IDLE;
        height->valid = height->ready;
        return;
    }
    int64_t delta = (int64_t)distance - height->previous_distance_mm;
    uint64_t dt = now - height->previous_timestamp_us;
    /* Odometry updates at 20 Hz: a held value may jump on the next IMU
     * sample. Bound a single update to the 150 ms freshness window at 1 m/s. */
    if (delta < -150 || delta > 150 || dt > 150000U)
    {
        terrain_height_invalidate(height);
        return;
    }
    if (height->ready && !height->active && hump_state == IMU_HUMP_CLIMBING)
    {
        height->active = 1U;
        height->ready = height->descended = height->incomplete = 0U;
        height->height_um = 0;
        height->peak_um = 0U;
        height->started_ms = (uint32_t)(now / 1000U);
    }
    if (height->active)
    {
        if (hump_state == IMU_HUMP_DESCENDING)
        {
            height->descended = 1U;
        }
        int32_t previous_sine, sine, ignored;
        fx_sincos_q15(height->previous_pitch_cd, &previous_sine, &ignored);
        fx_sincos_q15(pitch, &sine, &ignored);
        int64_t next = height->height_um + delta * 1000 * (previous_sine + sine) / 65536;
        if (next < -1000000 || next > 1000000 ||
            (uint32_t)((uint32_t)(now / 1000U) - height->started_ms) > 4095U)
        {
            terrain_height_invalidate(height);
            return;
        }
        height->height_um = (int32_t)next;
        if (next > (int64_t)height->peak_um)
        {
            height->peak_um = (unsigned)next;
        }
        if (hump_state == IMU_HUMP_IDLE && height->descended)
        {
            if (height->peak_um == 0U)
            {
                terrain_height_invalidate(height);
                return;
            }
            height->last_height_mm = (height->peak_um + 500U) / 1000U;
            if (height->last_height_mm > height->maximum_height_mm)
            {
                height->maximum_height_mm = height->last_height_mm;
            }
            if (height->completed_count != UINT32_MAX)
            {
                ++height->completed_count;
            }
            height->completed = 1U;
            height->active = height->descended = 0U;
            height->height_um = 0;
            height->peak_um = 0U;
            height->ready = 1U;
        }
        else if (hump_state == IMU_HUMP_IDLE && !height->descended &&
                 (uint32_t)((uint32_t)(now / 1000U) - height->started_ms) > 500U)
        {
            terrain_height_invalidate(height);
            return;
        }
    }
    else if (hump_state == IMU_HUMP_IDLE)
    {
        height->ready = 1U;
    }
    height->valid = height->ready || height->active;
    height->previous_distance_mm = distance;
    /* Integrate between odometry endpoints. Held 100 Hz IMU samples must not
     * move the previous pitch forward while the 20 Hz distance is unchanged. */
    if (odometry_us != height->previous_odometry_us)
    {
        height->previous_pitch_cd = pitch;
        height->previous_odometry_us = odometry_us;
    }
    height->previous_timestamp_us = now;
}
