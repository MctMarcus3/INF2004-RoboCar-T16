/* Runtime fault policy with real calibration, monitor and publication code.
 * Separate child processes model clean power-on state; no hardware is used. */
#include "buddy4_runtime.h"
#include "lsm303dlhc_utk.h"
#include "fake_cyclic.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

enum { INIT_FAIL, CAL_FAIL, READ_LATCH, READ_RECOVER, ENCODER_ONLY, HEALTHY_RESTART };
static unsigned scenario, init_calls, close_calls, reads, acquisitions, holds, waits;
static uint64_t clock_us = 1000000U, next_release;
static int distance_mm;
static unsigned saved_peak;
static jmp_buf finished;

uint64_t buddy4_test_time_us(void) { return clock_us; }
int tm_printf(UB *format, ...) { (void)format; return 0; }

static buddy4_snapshot_t report(void)
{
    buddy4_snapshot_t s;
    uint8_t faults;
    assert(robot_shared_read_imu(clock_us, &s, &faults));
    assert(!!(faults & FAULT_IMU_FAIL) == !(s.flags & IMU_VALID));
    return s;
}

ER tk_dly_tsk(RELTIM ms)
{
    clock_us += (uint64_t)ms * 1000U;
    if (ms == IMU_PERIOD_MS) return E_OK; /* Startup calibration. */
    assert(ms == 1000U); /* Latched ERROR uses bounded sleeping, not retry I/O. */
    ++holds;
    buddy4_snapshot_t s = report();
    assert(s.fault_latched && !(s.flags & IMU_VALID));
    assert(!s.hump_active && !s.height_valid && !s.current_height_mm);
    assert(!s.current_peak_height_mm && !buddy4_startup_ready());
    assert(init_calls == 1);
    if (scenario == INIT_FAIL) {
        assert(s.flags & IMU_INIT_ERROR);
        assert(reads == 0 && close_calls == 0);
    } else if (scenario == CAL_FAIL) {
        assert(s.flags & IMU_CAL_ERROR);
        assert(reads == 1 && close_calls == 1);
        assert(!(s.flags & IMU_CALIBRATED));
    } else {
        assert(scenario == READ_LATCH && (s.flags & IMU_READ_ERROR));
        assert(acquisitions == 360U + IMU_READ_FAILURE_LIMIT);
        assert(s.read_errors == IMU_READ_FAILURE_LIMIT && close_calls == 1);
        assert(s.completed_humps == 1 && s.hump_result.incomplete_count == 1);
        assert(s.hump_result.sequence == 2 && s.hump_result.reason == HUMP_REASON_SENSOR_GAP);
        assert(s.last_height_valid && s.maximum_height_valid);
        assert(s.last_height_mm == saved_peak && s.maximum_height_mm == saved_peak);
    }
    /* Even a now-safe recalibration request cannot bypass the reset latch. */
    robot_state_lock();
    RobotState *r = robot_state_get();
    r->application_ready = r->motor_stopped = 1;
    r->motion_timestamp_ms = r->navigation_timestamp_ms = (uint32_t)(clock_us / 1000U);
    assert(!buddy4_calibration_request_locked(r, (uint32_t)(clock_us / 1000U)));
    robot_state_unlock();
    if (holds == 3U) longjmp(finished, 1);
    return E_OK;
}

bool lsm303dlhc_init(lsm303dlhc_t *d, const UB *name)
{
    (void)name;
    ++init_calls;
    if (scenario == INIT_FAIL) return false;
    d->initialized = true;
    d->i2c_device_id = 1;
    return true;
}
void lsm303dlhc_close(lsm303dlhc_t *d)
{
    ++close_calls;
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
    ++reads;
    if (scenario == CAL_FAIL) { s->ay_mg = 306; return true; }
    if (reads <= 200U) return true;
    ++acquisitions;
    clock_us += 100U;
    s->timestamp_us = clock_us;
    if ((acquisitions >= 61U && acquisitions <= 100U) ||
        (acquisitions >= 321U && acquisitions <= 360U)) {
        s->ay_mg = -500; s->az_mg = 866;
    } else if (acquisitions >= 101U && acquisitions <= 140U) {
        s->ay_mg = 500; s->az_mg = 866;
    }
    if (acquisitions > 360U) {
        if (scenario == READ_LATCH) return false;
        if (scenario == READ_RECOVER &&
            ((acquisitions <= 369U) || (acquisitions >= 373U && acquisitions <= 381U)))
            return false;
    }
    return true;
}

static void release(void)
{
    assert(++waits < 1000U);
    buddy4_snapshot_t s = report();
    assert(!s.fault_latched);
    if (acquisitions == 320U) {
        assert(s.completed_humps == 1 && s.hump_result.incomplete_count == 0);
        assert(s.last_height_valid && s.maximum_height_valid && s.last_height_mm > 0);
        saved_peak = s.last_height_mm;
    }
    if (acquisitions == 360U) {
        assert(s.hump_active && s.height_valid && (s.flags & IMU_VALID));
    }
    if (acquisitions > 360U) {
        assert(s.last_height_valid && s.maximum_height_valid);
        assert(s.maximum_height_mm == saved_peak && s.last_height_mm == saved_peak);
        if (scenario == READ_LATCH || scenario == READ_RECOVER) {
            assert(s.hump_result.incomplete_count == 1 && s.hump_result.sequence == 2);
            if (scenario == READ_LATCH || acquisitions < 372U ||
                (acquisitions >= 373U && acquisitions < 384U))
                assert(!(s.flags & IMU_VALID));
        }
        if (scenario == READ_RECOVER && (acquisitions == 372U || acquisitions == 384U)) {
            assert((s.flags & IMU_VALID) && buddy4_startup_ready());
            if (acquisitions == 384U) {
                assert(s.read_errors == 18U && close_calls == 0);
                longjmp(finished, 1);
            }
        }
        if (scenario == ENCODER_ONLY) {
            assert((s.flags & IMU_VALID) && !s.height_valid && !s.hump_active);
            assert(s.hump_result.incomplete_count == 1 && s.read_errors == 0);
        }
    }
    if (acquisitions == 400U) {
        assert(scenario == ENCODER_ONLY || scenario == HEALTHY_RESTART);
        assert((s.flags & IMU_VALID) && close_calls == 0 && init_calls == 1);
        longjmp(finished, 1);
    }
    if (!next_release) next_release = clock_us;
    next_release += IMU_PERIOD_US;
    clock_us = next_release;
    fake_cyclic_fire();
    unsigned next = acquisitions + 1U;
    if ((next >= 61U && next <= 140U) || (next >= 321U && next <= 360U))
        distance_mm += 3;
    robot_state_lock();
    RobotState *r = robot_state_get();
    r->encoder_valid = !(scenario == ENCODER_ONLY && next > 360U);
    r->encoder_calibrated = 1;
    r->odometry_timestamp_us = clock_us;
    r->left_distance_mm = r->right_distance_mm = distance_mm;
    robot_state_unlock();
}

static void run_case(unsigned which)
{
    scenario = which;
    assert(robot_state_init() && robot_shared_init());
    assert(!buddy4_startup_ready());
    fake_cyclic_set_wait_hook(release);
    if (!setjmp(finished)) buddy4_task(0, NULL);
    assert(init_calls == 1);
    if (which <= READ_LATCH) assert(holds == 3);
    else assert(holds == 0);
}
int main(void)
{
    /* Each case starts with zeroed firmware RAM, just like an intentional
     * board restart. No test-only reset bypass is added to production code. */
    for (unsigned which = INIT_FAIL; which <= HEALTHY_RESTART; ++which) {
        fflush(NULL);
        pid_t child = fork();
        assert(child >= 0);
        if (!child) { run_case(which); _exit(0); }
        int status;
        assert(waitpid(child, &status, 0) == child);
        assert(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    }
    puts("Buddy4 faults: initialization/calibration latch, ten-read persistence, "
         "two nine-read transient bursts, one cancellation, saved peak preservation, "
         "encoder-only validity and fresh-start recovery passed (simulated).");
    return 0;
}
