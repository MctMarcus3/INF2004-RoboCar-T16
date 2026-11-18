#include "buddy4_odometry.h"
#include "buddy4_runtime.h"
#include "encoder.h"
#include "robot_hardware.h"
#include <string.h>

/* Right-encoder-only hump odometry. The left encoder is a known faulty
 * component, so Buddy 4's crossing validation reads only the right encoder,
 * through the shared driver's coherent ISR snapshot. Read-only: nothing is
 * written to RobotState and no fault bit changes; the motion task keeps its
 * own two-wheel encoder policy. Both channels carry the right count and scale,
 * so the estimator's two-wheel average (hump_height.c) is exactly the
 * right-wheel distance and every existing right-wheel check still applies. */
void buddy4_read_odometry(buddy4_odometry_tracker_t *tracker, imu_odometry_t *out)
{
    EncoderReading r;
    memset(out, 0, sizeof(*out));
    uint64_t stamp = buddy4_time_us(); /* Snapshot before I2C acquisition. */
    encoder_read(&r);                   /* Coherent left/right ISR snapshot. */
    out->timestamp_us = stamp;
    out->left_count = r.right_count;
    out->right_count = r.right_count;
    out->left_counts_per_metre = ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE;
    out->right_counts_per_metre = ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE;
    out->valid = ROBOT_ENCODERS_ENABLED && out->right_counts_per_metre &&
                 r.right_invalid != UINT16_MAX &&
                 (!tracker->initialized ||
                  r.right_invalid == tracker->right_invalid);
    if (!out->valid && tracker->discontinuities != UINT32_MAX)
        ++tracker->discontinuities;
    out->discontinuities = tracker->discontinuities;
    tracker->right_invalid = r.right_invalid;
    tracker->initialized = true;
}
