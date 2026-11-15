#include "buddy4_runtime.h"
#include "lsm303dlhc_utk.h"
#include "robot_state.h"
#include "encoder.h"
#include "robot_hardware.h"
#include "fake_cyclic.h"
#include <assert.h>
#include <math.h>
#include <stdarg.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
static jmp_buf stop;
static uint64_t clock_us;
static unsigned acquisitions;
static uint64_t last_good_timestamp;
static uint64_t next_release_us;
static unsigned cyclic_fires;
static unsigned wait_calls;
static unsigned saw_skipped_releases;
static unsigned saw_deadline_overrun;
static unsigned saw_overrun_flag;
static unsigned saw_active_crossing;
static unsigned saw_interrupted_crossing;
static int distance_mm;
/* Buddy 4 reads the right encoder snapshot; the RobotState writes below model
 * the motion task, which Buddy 4 no longer consumes for hump odometry. */
void encoder_read(EncoderReading *out)
{
    memset(out, 0, sizeof(*out));
    out->left_count = out->right_count =
        (uint32_t)((int64_t)distance_mm * ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE / 1000);
}

/* Deliver releases in chronological order, even if the test's sensor read
 * consumes several periods. This models the hardware timer during a task. */
static void advance_us(uint64_t target)
{
    assert(target >= clock_us);
    while (next_release_us && next_release_us <= target) {
        clock_us = next_release_us;
        fake_cyclic_fire();
        cyclic_fires++;
        next_release_us += IMU_PERIOD_US;
    }
    clock_us = target;
}
static void on_cyclic_wait(void)
{
    buddy4_snapshot_t s;
    uint8_t faults;
    wait_calls++;
    if (!next_release_us) next_release_us = clock_us + IMU_PERIOD_US;
    if (acquisitions >= 3) {
        assert(robot_shared_read_imu(clock_us, &s, &faults));
        if (acquisitions == 3) {
            assert((s.flags & IMU_VALID) && !(faults & FAULT_IMU_FAIL));
            last_good_timestamp = s.timestamp_us;
        }
        if (acquisitions == 4) {
            assert((s.flags & IMU_READ_ERROR) && (faults & FAULT_IMU_FAIL));
            assert(!(s.flags & IMU_VALID) && !s.height_valid);
            assert(s.timestamp_us == last_good_timestamp);
        }
        if (acquisitions == 5 || acquisitions == 6)
            assert(!(s.flags & IMU_VALID) && !s.height_valid);
        if (acquisitions >= 7 && acquisitions <= 100)
            assert((s.flags & IMU_VALID) && !(faults & FAULT_IMU_FAIL));
        if (acquisitions == 100) {
            assert(s.hump_active && s.height_valid && s.completed_humps == 0);
            assert(!s.last_height_valid && !s.maximum_height_valid);
            saw_active_crossing++;
        }
        if (acquisitions == 101 || acquisitions == 102) {
            assert(!s.hump_active && !s.height_valid && !(s.flags & IMU_VALID));
            assert(s.hump_result.kind == HUMP_RESULT_INCOMPLETE);
            assert(s.hump_result.incomplete_count == 1);
            saw_interrupted_crossing++;
        }
        if (acquisitions == 9 && (s.flags & IMU_OVERRUN))
            saw_overrun_flag++;
        if (acquisitions >= 9 && s.deadline_misses > 0) {
            saw_skipped_releases++;
            if (s.max_execution_us >= 25100) saw_deadline_overrun++;
        }
    }
    if (acquisitions >= 102) longjmp(stop, 1);
    if (next_release_us > clock_us) advance_us(next_release_us);
    if (acquisitions >= 12) {
        if (acquisitions >= 72 && acquisitions < 100) distance_mm += 2;
        robot_state_lock();
        RobotState *motion = robot_state_get();
        motion->encoder_valid = motion->encoder_calibrated = 1;
        motion->odometry_timestamp_us = clock_us;
        motion->left_distance_mm = motion->right_distance_mm = distance_mm;
        robot_state_unlock();
    }
}

static unsigned init_calls;
static unsigned closed;

uint64_t buddy4_test_time_us(void)
{
    return clock_us;
}
int tm_printf(UB *fmt, ...)
{
    (void)fmt;
    return 0;
}
ER tk_dly_tsk(RELTIM ms)
{
    advance_us(clock_us + (uint64_t)ms * 1000U);
    return E_OK;
}
bool lsm303dlhc_init(lsm303dlhc_t *d, const UB *name)
{
    (void)name;
    init_calls++;
    d->initialized = true;
    d->i2c_device_id = 1;
    return true;
}
void lsm303dlhc_close(lsm303dlhc_t *d)
{
    closed++;
    d->initialized = false;
}
bool lsm303dlhc_read(lsm303dlhc_t *d, lsm303dlhc_sample_t *s)
{
    assert(d->initialized);
    memset(s, 0, sizeof(*s));
    s->az_mg = 1000;
    s->mx_mgauss = 400;
    s->valid = 1;
    s->timestamp_us = clock_us;
    /* calibration delays are 10ms; after 200 healthy samples, runtime starts.
     * Detect via total read count to keep this test independent of internals. */
    static unsigned good_reads;
    good_reads++;
    if (good_reads > 200)
    {
        acquisitions++;
        advance_us(clock_us + 100); /* simulated sensor/processing time */
        s->timestamp_us = clock_us;
        if (acquisitions == 2 || acquisitions == 3) { s->ay_mg = -600; s->az_mg = 800; }
        if (acquisitions >= 73 && acquisitions <= 100) { s->ay_mg = -174; s->az_mg = 985; }
        if (acquisitions == 4 || acquisitions == 101)
        {
            return false;
        }
        if (acquisitions == 8)
        {
            advance_us(clock_us + 25000); /* measured overrun */
        }
    }
    return true;
}
int main(int argc, char **argv)
{
    /* A second run crosses the low 32-bit timer wrap during sampling. */
    if (argc > 1 && strcmp(argv[1], "wrap") == 0)
        clock_us = (UINT64_C(1) << 32) - 2500000U;

    buddy4_snapshot_t s;
    uint8_t faults;
    assert(robot_state_init());
    assert(robot_shared_init());
    assert(!buddy4_startup_ready());
    fake_cyclic_set_wait_hook(on_cyclic_wait);
    /* Creation occurs after calibration. Initialize cycle phase on the
     * first wait (creation is synchronous, before the acquisition loop). */
    if (setjmp(stop) == 0) {
        buddy4_task(0, NULL);
    }
    assert(init_calls == 1 && closed == 0); /* Startup failures tested separately. */
    assert(robot_shared_read_imu(clock_us, &s, &faults));
    assert(s.read_errors == 2 && s.sequence >= 100);
    assert(s.completed_humps == 0 && s.current_height_mm == 0);
    assert(s.max_execution_us >= 25100 && s.deadline_misses >= 2);
    assert(cyclic_fires > acquisitions && wait_calls >= acquisitions);
    assert(saw_skipped_releases && saw_deadline_overrun && saw_overrun_flag);
    assert(s.max_release_lateness_us <= IMU_PERIOD_US);
    /* Release stamp reconstruction must work across the 32-bit wrap. */
    if (argc > 1) assert(clock_us > (UINT64_C(1) << 32));
    assert(!buddy4_startup_ready()); /* One recovery sample is not enough. */
    assert(s.height_source == 1 && !s.last_height_valid && !s.maximum_height_valid);
    assert(s.hump_result.sequence == 1 && s.hump_result.incomplete_count == 1);
    assert(saw_active_crossing == 1 && saw_interrupted_crossing == 2);
    puts("Runtime: deterministic cyclic releases, overrun coalescing, calibration, "
         "active crossing publication, single cancellation, read fault, recovery "
         "and timer-wrap path passed (simulated kernel).");
    return 0;
}
