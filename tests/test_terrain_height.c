#include "terrain_height.h"
#include "imu_monitor.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static void step(TerrainHeight *height, uint64_t *time, int32_t distance, int32_t pitch,
                 unsigned state)
{
    *time += 50000U;
    /* Motion may preempt the IMU task between I2C sampling and fusion. */
    terrain_height_fuse(height, *time - 5000U, *time, *time - 1000U, distance, pitch, state, true);
}

int main(void)
{
    TerrainHeight height;
    terrain_height_init(&height);
    uint64_t time = 1000U;
    step(&height, &time, 0, 0, IMU_HUMP_IDLE);
    step(&height, &time, 0, 3000, IMU_HUMP_CLIMBING);
    /* 100 mm along a 30-degree ascent has a 50 mm vertical rise. */
    for (int distance = 5; distance <= 100; distance += 5)
    {
        step(&height, &time, distance, 3000, IMU_HUMP_CLIMBING);
    }
    assert(abs(height.height_um - 50000) <= 100);
    step(&height, &time, 100, -3000, IMU_HUMP_DESCENDING);
    for (int distance = 105; distance <= 200; distance += 5)
    {
        step(&height, &time, distance, -3000, IMU_HUMP_DESCENDING);
    }
    step(&height, &time, 200, 0, IMU_HUMP_IDLE);
    assert(height.valid && height.completed && height.completed_count == 1);
    assert(height.last_height_mm == 50 && height.maximum_height_mm == 50);
    /* Level wheel travel never creates an acceleration-integration drift. */
    for (int distance = 201; distance < 1000; ++distance)
    {
        step(&height, &time, distance, 0, IMU_HUMP_IDLE);
    }
    assert(height.height_um == 0 && height.maximum_height_mm == 50);
    step(&height, &time, 1000, 1000, IMU_HUMP_CLIMBING);
    terrain_height_update(&height, time + 200000U, time, 1000, 1000, IMU_HUMP_CLIMBING, true);
    assert(!height.valid && height.incomplete && !height.active);
    assert(height.maximum_height_mm == 50);
    /* Recovery in the middle of a hump cannot invent a complete baseline. */
    step(&height, &time, 1005, 1000, IMU_HUMP_CLIMBING);
    step(&height, &time, 1010, 1000, IMU_HUMP_CLIMBING);
    assert(!height.active && !height.valid);
    step(&height, &time, 1010, 0, IMU_HUMP_IDLE);
    step(&height, &time, 1010, 1000, IMU_HUMP_CLIMBING);
    assert(height.active);
    terrain_height_update(&height, time + 50000U, time + 50000U, 1000000, 1000, IMU_HUMP_CLIMBING,
                          true);
    assert(!height.valid && !height.active);
    terrain_height_init(&height);
    terrain_height_fuse(&height, 1000U, 200000U, 199000U, 0, 0, IMU_HUMP_IDLE, true);
    assert(!height.valid); /* fresh encoder cannot make an old IMU sample valid */
    terrain_height_update(&height, 210000U, 210000U, 0, 0, IMU_HUMP_IDLE, true);
    terrain_height_update(&height, 220000U, 220000U, 0, 0, IMU_HUMP_CLIMBING, true);
    for (unsigned i = 1U; i < 5U; ++i)
    {
        terrain_height_update(&height, 220000U + i * 10000U, 220000U, 0, i * 600, IMU_HUMP_CLIMBING,
                              true);
    }
    terrain_height_update(&height, 270000U, 270000U, 100, 3000, IMU_HUMP_CLIMBING, true);
    assert(abs(height.height_um - 25000) <= 100);
    terrain_height_invalidate(&height);
    assert(!height.valid && height.incomplete && !height.active);
    puts("Terrain height: known triangular hump, no level drift, stale/invalid odometry and "
         "incomplete recovery passed.");
    return 0;
}
