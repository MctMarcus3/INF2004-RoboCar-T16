#include "buddy4_odometry.h"
#include "encoder.h"
#include "robot_hardware.h"
#include "robot_state.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
/* Right-encoder-only hump odometry adapter: the left encoder is ignored. */
static uint64_t now_us = 1000;
static EncoderReading snapshot;
static unsigned reads;
uint64_t buddy4_time_us(void) { return now_us; }
void encoder_read(EncoderReading *out)
{
    *out = snapshot;
    ++reads;
    now_us += 7; /* time passes during the read: the stamp must precede it */
}
static void sample_at(buddy4_odometry_tracker_t *tracker, imu_odometry_t *out, uint64_t at)
{
    now_us = at;
    buddy4_read_odometry(tracker, out);
}
int main(void)
{
    buddy4_odometry_tracker_t tracker = {0};
    imu_odometry_t out;
    assert(robot_state_init());
    RobotState before;
    robot_state_lock();
    RobotState *s = robot_state_get();
    /* Motion's processed odometry and combined flag are not consumed. */
    s->encoder_valid = 0;
    s->encoder_calibrated = 0;
    s->left_distance_mm = -12;
    s->right_distance_mm = 34;
    s->odometry_timestamp_us = 0;
    memcpy(&before, s, sizeof(before));
    robot_state_unlock();

    /* Both channels carry the right count and scale; signed wrap passes through. */
    snapshot.right_count = 0xfffffff0u;
    snapshot.left_count = 999u;
    sample_at(&tracker, &out, 50000);
    assert(out.valid && out.timestamp_us == 50000 && reads == 1);
    assert(out.left_count == 0xfffffff0u && out.right_count == 0xfffffff0u);
    assert(out.left_counts_per_metre == ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE &&
           out.right_counts_per_metre == ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE);
    uint32_t generation = out.discontinuities;

    /* Left faults never invalidate: bad edges, saturation, backwards counts. */
    snapshot.right_count += 25u;
    snapshot.left_invalid = 7;
    snapshot.left_count -= 400u;
    sample_at(&tracker, &out, 60000);
    assert(out.valid && out.discontinuities == generation && out.right_count == 9u);
    snapshot.left_invalid = UINT16_MAX;
    sample_at(&tracker, &out, 70000);
    assert(out.valid && out.discontinuities == generation);

    /* A right bad edge since the last sample invalidates once (fault history). */
    snapshot.right_invalid = 1;
    sample_at(&tracker, &out, 80000);
    assert(!out.valid && out.discontinuities == generation + 1);
    sample_at(&tracker, &out, 90000);
    assert(out.valid && out.discontinuities == generation + 1);

    /* Unchanged counts at a fresh time are valid: stationary is not stale. */
    sample_at(&tracker, &out, 100000);
    assert(out.valid && out.timestamp_us == 100000 && out.right_count == 9u);

    /* A saturated right total stays invalid. */
    snapshot.right_invalid = UINT16_MAX;
    sample_at(&tracker, &out, 110000);
    assert(!out.valid);
    sample_at(&tracker, &out, 120000);
    assert(!out.valid && out.discontinuities == generation + 3);

    /* The discontinuity count saturates instead of wrapping. */
    tracker.discontinuities = UINT32_MAX;
    sample_at(&tracker, &out, 130000);
    assert(!out.valid && out.discontinuities == UINT32_MAX);

    /* Read-only: RobotState is never written (motion keeps its own policy). */
    robot_state_lock();
    assert(memcmp(&before, robot_state_get(), sizeof(before)) == 0);
    robot_state_unlock();
    puts("Buddy4 odometry: right-encoder-only snapshot, signed wrap, left faults ignored, right fault "
         "history and saturation, stationary not stale, stamp before read, read-only ownership passed.");
    return 0;
}
