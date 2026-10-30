#ifndef ROBOCAR_TERRAIN_HEIGHT_H
#define ROBOCAR_TERRAIN_HEIGHT_H

#include <stdbool.h>
#include <stdint.h>

/* Legacy standalone helper: integrated Buddy 4 uses hump_height via imu_monitor.
 * Retained for existing isolated tests; never run alongside the active estimator. */

/* Pitch and signed encoder path length give dz = ds * sin(pitch).
 * This removes double-integration drift, but is still an experimental body-
 * pitch/wheel-slip dependent geometric estimate, not a calibrated sensor. */
typedef struct
{
    int32_t previous_distance_mm;
    uint64_t previous_timestamp_us;
    uint64_t previous_odometry_us;
    signed int previous_pitch_cd : 15;
    signed int height_um : 21; /* bounded +/-1,000,000 */
    unsigned int peak_um : 20;
    unsigned int last_height_mm : 10;
    unsigned int maximum_height_mm : 10;
    uint32_t completed_count;
    uint32_t started_ms;
    unsigned int initialized : 1;
    unsigned int ready : 1;
    unsigned int active : 1;
    unsigned int descended : 1;
    unsigned int valid : 1;
    unsigned int completed : 1;
    unsigned int incomplete : 1;
} TerrainHeight;

void terrain_height_init(TerrainHeight *height);
void terrain_height_invalidate(TerrainHeight *height);
void terrain_height_fuse(TerrainHeight *height, uint64_t sample_us, uint64_t fusion_us,
                         uint64_t odometry_us, int32_t distance_mm, int32_t pitch_cd,
                         unsigned hump_state, bool encoder_valid);
void terrain_height_update(TerrainHeight *height, uint64_t now_us, uint64_t odometry_us,
                           int32_t distance_mm, int32_t pitch_cd, unsigned hump_state,
                           bool encoder_valid);

#endif
