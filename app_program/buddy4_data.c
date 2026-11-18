#include "buddy4_data.h"
#include "robot_time.h"
#include <stddef.h>
void buddy4_apply_freshness(buddy4_snapshot_t *s, uint64_t now_us)
{
    if (s == NULL)
    {
        return;
    }
    if (s->sequence == 0U || robot_sample_age_us(now_us, s->timestamp_us) > IMU_STALE_US)
    {
        s->flags = (uint8_t)((s->flags | IMU_STALE) & (uint8_t)~IMU_VALID);
        s->height_valid = 0U;
        s->hump_active = 0U;
    }
}
