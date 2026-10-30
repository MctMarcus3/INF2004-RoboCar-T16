#include "buddy4_runtime.h"
#include "lsm303dlhc_utk.h"
#include "robot_state.h"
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
        if (acquisitions >= 7)
            assert((s.flags & IMU_VALID) && !(faults & FAULT_IMU_FAIL));
        if (acquisitions == 9 && (s.flags & IMU_OVERRUN))
            saw_overrun_flag++;
        if (acquisitions >= 9 && s.deadline_misses > 0) {
            saw_skipped_releases++;
            if (s.max_execution_us >= 25100) saw_deadline_overrun++;
        }
    }
    if (acquisitions >= 12) longjmp(stop, 1);
    if (next_release_us > clock_us) advance_us(next_release_us);
}

static unsigned init_calls;
static unsigned closed;
static bool fail_cal_once = true;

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
    if (init_calls == 1)
    {
        return false;
    }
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
    /* First calibration rejected for a tilted/moving vehicle. */
    if (fail_cal_once)
    {
        s->ay_mg = 306;
        fail_cal_once = false;
        return true;
    }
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
        if (acquisitions == 4)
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
        clock_us = (UINT64_C(1) << 32) - 3250000U;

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
    assert(init_calls == 3 && closed == 1);
    assert(robot_shared_read_imu(clock_us, &s, &faults));
    assert(s.read_errors == 1 && s.sequence >= 11);
    assert(s.completed_humps == 0 && s.current_height_mm == 0);
    assert(s.max_execution_us >= 25100 && s.deadline_misses >= 2);
    assert(cyclic_fires > acquisitions && wait_calls >= acquisitions);
    assert(saw_skipped_releases && saw_deadline_overrun && saw_overrun_flag);
    assert(s.max_release_lateness_us <= IMU_PERIOD_US);
    /* Release stamp reconstruction must work across the 32-bit wrap. */
    if (argc > 1) assert(clock_us > (UINT64_C(1) << 32));
    assert(buddy4_startup_ready());
    assert(s.height_source == 1 && !s.last_height_valid && !s.maximum_height_valid);
    assert(s.hump_result.kind == HUMP_RESULT_INCOMPLETE);
    assert(s.hump_result.reason == HUMP_REASON_SENSOR_GAP);
    assert(s.hump_result.sequence == 1 && s.hump_result.incomplete_count == 1);
    puts("Runtime: deterministic cyclic releases, overrun coalescing, calibration, "
         "read fault, recovery and timer-wrap path passed (simulated kernel).");
    return 0;
}
