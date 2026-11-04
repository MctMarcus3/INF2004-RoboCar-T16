#include "buddy4_odometry.h"
#include "robot_state.h"
#include <string.h>

void buddy4_read_odometry(buddy4_odometry_tracker_t *tracker, imu_odometry_t *out)
{
    uint16_t left_bad, right_bad;
    memset(out, 0, sizeof(*out));
    robot_state_lock();
    const RobotState *state = robot_state_get();
    /* These processed distances and their timestamp are published together.
     * Raw edge counters can be newer than that timestamp: do not pair them.
     * One count in this adapter is 1 mm, including signed reverse travel. */
    out->left_count = (uint32_t)state->left_distance_mm;
    out->right_count = (uint32_t)state->right_distance_mm;
    out->timestamp_us = state->odometry_timestamp_us;
    out->valid = state->encoder_calibrated && state->encoder_valid &&
                 state->odometry_timestamp_us != 0;
    left_bad = state->left_encoder_invalid;
    right_bad = state->right_encoder_invalid;
    robot_state_unlock();

    out->left_counts_per_metre = 1000U;
    out->right_counts_per_metre = 1000U;
    /* Cumulative bad-edge counters reveal faults even if the motion task
     * recovers before the IMU reads its next snapshot. Do not silently bridge
     * that unknown path. This does not alter the motor's noise tolerance. */
    if (left_bad == UINT16_MAX || right_bad == UINT16_MAX ||
        (tracker->initialized &&
         (left_bad != tracker->left_invalid || right_bad != tracker->right_invalid)))
        out->valid = false;
    if (!out->valid)
        tracker->discontinuities++;
    out->discontinuities = tracker->discontinuities;
    tracker->left_invalid = left_bad;
    tracker->right_invalid = right_bad;
    tracker->initialized = true;
}
