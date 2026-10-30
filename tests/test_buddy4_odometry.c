#include "buddy4_odometry.h"
#include "robot_state.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    buddy4_odometry_tracker_t tracker = {0};
    imu_odometry_t out;
    assert(robot_state_init());
    buddy4_read_odometry(&tracker, &out);
    assert(!out.valid);
    robot_state_lock();
    RobotState *s = robot_state_get();
    s->encoder_valid = s->encoder_calibrated = 1;
    s->odometry_timestamp_us = 50000;
    s->left_distance_mm = -12;
    s->right_distance_mm = 34;
    s->left_encoder_count = 999; /* deliberately newer than processed distance */
    robot_state_unlock();
    buddy4_read_odometry(&tracker, &out);
    assert(out.valid && out.timestamp_us == 50000);
    assert(out.left_count == (uint32_t)-12 && out.right_count == 34);
    assert(out.left_counts_per_metre == 1000 && out.right_counts_per_metre == 1000);
    uint32_t generation = out.discontinuities;
    robot_state_lock();
    s->left_encoder_invalid++;
    robot_state_unlock();
    buddy4_read_odometry(&tracker, &out);
    assert(!out.valid && out.discontinuities == generation + 1);
    buddy4_read_odometry(&tracker, &out);
    assert(out.valid && out.discontinuities == generation + 1);
    robot_state_lock();
    assert(s->encoder_valid); /* stricter height policy does not change motor state */
    s->right_encoder_invalid = UINT16_MAX;
    robot_state_unlock();
    buddy4_read_odometry(&tracker, &out);
    assert(!out.valid);
    buddy4_read_odometry(&tracker, &out);
    assert(!out.valid);
    puts("Buddy4 odometry: processed signed distance, coherent time, fault history and read-only ownership passed.");
    return 0;
}
