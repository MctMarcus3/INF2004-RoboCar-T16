/* Runtime fault policy with real calibration, monitor and publication code.
 * Separate child processes model clean power-on state; no hardware is used.
 * IMU faults enter a recoverable ERROR (no sensor I/O until a dashboard
 * Calibrate request); only a kernel/RTOS release failure latches. */
#include "buddy4_runtime.h"
#include "buddy4_utk.h"
#include "lsm303dlhc_utk.h"
#include "fake_cyclic.h"
#include "encoder.h"
#include "robot_hardware.h"
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

enum { INIT_FAIL, CAL_FAIL, READ_FAULT, READ_RECOVER, ENCODER_ONLY, HEALTHY_RESTART, ROLL_LED,
       KERNEL_LATCH };
/* ERROR scenarios stay idle this long (3 s) with no dashboard request. */
#define ERROR_IDLE_CYCLES 300U
/* ROLL_LED: one 7 deg roll-led crossing, 250 ms long, then level. */
#define ROLL_FIRST 61U
#define ROLL_SAMPLES 25U
static unsigned roll_live_peak, roll_live_seen;
static unsigned scenario, init_calls, close_calls, reads, acquisitions, holds, waits;
static unsigned error_cycles, reads_at_error;
static bool recovery_requested;
static uint64_t clock_us = 1000000U, next_release;
static int distance_mm;
static uint16_t right_bad_edges;
/* Buddy 4 reads the right encoder snapshot (right-encoder-only hump odometry). */
void encoder_read(EncoderReading *out)
{
    memset(out, 0, sizeof(*out));
    out->left_count = out->right_count =
        (uint32_t)((int64_t)distance_mm * ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE / 1000);
    out->right_invalid = right_bad_edges;
}
static unsigned saved_peak;
static jmp_buf finished;

/* The earlier, separately applied startup-diagnostics patch introduces
 * bounded initialization/calibration retries. Keep the fault-policy fixture
 * compatible with both that patch and the original V3 firmware. */
static unsigned expected_init_calls(void)
{
#ifdef BUDDY4_INIT_MAX_ATTEMPTS
    if (scenario == INIT_FAIL) return BUDDY4_INIT_MAX_ATTEMPTS;
#endif
    return 1U;
}
/* CAL_FAIL is tilted on every read: each read is rejected and a new window
 * starts at the next sample period until the bounded startup search budget is
 * spent (previously two one-read attempts, 100 ms apart). */
static unsigned expected_failed_cal_reads(void)
{
    return BUDDY4_STARTUP_CAL_BUDGET_MS / IMU_PERIOD_MS;
}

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
#ifdef BUDDY4_INIT_MAX_ATTEMPTS
    if (ms == 50U) { assert(scenario == INIT_FAIL); return E_OK; }
#endif
    /* Only a kernel/RTOS failure latches; it uses bounded sleeping, not I/O. */
    assert(scenario == KERNEL_LATCH && ms == 1000U);
    ++holds;
    buddy4_snapshot_t s = report();
    assert(s.fault_latched && !(s.flags & IMU_VALID) && (s.flags & IMU_INIT_ERROR));
    assert(!s.hump_active && !s.height_valid && !s.current_height_mm);
    assert(!s.current_peak_height_mm && !buddy4_startup_ready());
    assert(init_calls == 1U && close_calls == 1U && acquisitions == 360U);
    assert(s.completed_humps == 1 && s.hump_result.incomplete_count == 1);
    assert(s.hump_result.sequence == 2 && s.hump_result.reason == HUMP_REASON_SENSOR_GAP);
    assert(s.last_height_valid && s.maximum_height_valid);
    assert(s.last_height_mm == saved_peak && s.maximum_height_mm == saved_peak);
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
    /* Recovery re-initialization happens only after the dashboard request. */
    if (init_calls > expected_init_calls()) assert(recovery_requested);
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
    if (scenario == ROLL_LED) {
        /* Mounted 90 degrees: vehicle roll +7 deg -> sensor x = -sin(7 deg). */
        if (acquisitions >= ROLL_FIRST && acquisitions < ROLL_FIRST + ROLL_SAMPLES) {
            s->ax_mg = -122; s->az_mg = 993;
        }
        return true;
    }
    if ((acquisitions >= 61U && acquisitions <= 100U) ||
        (acquisitions >= 321U && acquisitions <= 360U)) {
        s->ay_mg = -500; s->az_mg = 866;
    } else if (acquisitions >= 101U && acquisitions <= 140U) {
        s->ay_mg = 500; s->az_mg = 866;
    }
    if (acquisitions > 360U) {
        if (scenario == READ_FAULT) return init_calls == 2U; /* fixed + re-initialized */
        if (scenario == READ_RECOVER &&
            ((acquisitions <= 369U) || (acquisitions >= 373U && acquisitions <= 381U)))
            return false;
    }
    return true;
}

/* Recoverable ERROR: invalid, uncalibrated, not latched and no sensor I/O. */
static void check_error(const buddy4_snapshot_t *s)
{
    Buddy4CalibrationStatus cal;
    buddy4_calibration_read(&cal);
    assert(!s->fault_latched && !(s->flags & (IMU_VALID | IMU_CALIBRATED)));
    assert(!s->hump_active && !s->height_valid && !s->current_height_mm);
    assert(!s->current_peak_height_mm && !buddy4_startup_ready());
    assert(init_calls == expected_init_calls() && !cal.retained_previous);
    assert(s->deadline_misses == 0U);
    if (scenario == INIT_FAIL) {
        assert((s->flags & IMU_INIT_ERROR) && cal.status == BUDDY4_CAL_IDLE);
        assert(reads == 0 && close_calls == 0);
    } else if (scenario == CAL_FAIL) {
        assert((s->flags & IMU_CAL_ERROR) && cal.status == BUDDY4_CAL_FAILED);
        assert(cal.reason == BUDDY4_CAL_REASON_POSE);
        assert(reads == expected_failed_cal_reads() && close_calls == 1);
    } else {
        assert(scenario == READ_FAULT && (s->flags & IMU_READ_ERROR));
        assert(cal.status == BUDDY4_CAL_SUCCEEDED && cal.sequence == 0U);
        assert(acquisitions == 360U + IMU_READ_FAILURE_LIMIT);
        assert(s->read_errors == IMU_READ_FAILURE_LIMIT && close_calls == 1);
        assert(s->completed_humps == 1 && s->hump_result.incomplete_count == 1);
        assert(s->hump_result.sequence == 2 && s->hump_result.reason == HUMP_REASON_SENSOR_GAP);
        assert(s->last_height_valid && s->maximum_height_valid);
        assert(s->last_height_mm == saved_peak && s->maximum_height_mm == saved_peak);
    }
    if (!error_cycles) reads_at_error = reads;
    assert(reads == reads_at_error); /* idle ERROR performs no sensor I/O */
}

static void release(void)
{
    assert(++waits < 1000U);
    buddy4_snapshot_t s = report();
    assert(!s.fault_latched);
    if (scenario <= READ_FAULT && !recovery_requested &&
        (s.flags & (IMU_INIT_ERROR | IMU_CAL_ERROR | IMU_READ_ERROR)) &&
        !(s.flags & IMU_CALIBRATED)) {
        check_error(&s);
        if (++error_cycles == ERROR_IDLE_CYCLES) {
            /* The dashboard Calibrate request is accepted in ERROR. */
            robot_state_lock();
            RobotState *r = robot_state_get();
            r->application_ready = r->motor_stopped = 1;
            r->motion_timestamp_ms = r->navigation_timestamp_ms = (uint32_t)(clock_us / 1000U);
            assert(buddy4_calibration_request_locked(r, (uint32_t)(clock_us / 1000U)));
            assert(!r->is_running && !r->manual_override && r->safety_stop);
            robot_state_unlock();
            recovery_requested = true;
            if (scenario != READ_FAULT) longjmp(finished, 1); /* see test_buddy4_recovery */
        }
    }
    if (scenario == READ_FAULT && recovery_requested && (s.flags & IMU_VALID)) {
        /* Recovered after re-initialization and the unchanged 200-sample
         * calibration. Completed results survive; the mission is not resumed. */
        Buddy4CalibrationStatus cal;
        buddy4_calibration_read(&cal);
        assert(init_calls == 2U && close_calls == 1U && buddy4_startup_ready());
        assert(cal.status == BUDDY4_CAL_SUCCEEDED && cal.sequence == 1U && cal.progress == 200U);
        assert(acquisitions == 360U + IMU_READ_FAILURE_LIMIT + 200U + IMU_RECOVERY_SAMPLES);
        assert(s.completed_humps == 1 && s.hump_result.incomplete_count == 1);
        assert(s.last_height_mm == saved_peak && s.maximum_height_mm == saved_peak);
        robot_state_lock();
        assert(!robot_state_get()->is_running && !robot_state_get()->manual_override);
        robot_state_unlock();
        longjmp(finished, 1);
    }
    if (acquisitions == 320U) {
        assert(s.completed_humps == 1 && s.hump_result.incomplete_count == 0);
        assert(s.last_height_valid && s.maximum_height_valid && s.last_height_mm > 0);
        saved_peak = s.last_height_mm;
    }
    if (scenario == ROLL_LED) {
        if (s.hump_active && s.height_valid) { roll_live_peak = s.current_peak_height_mm; ++roll_live_seen; }
        if (acquisitions == 320U) {
            /* Upper bound for KINc: the two-stage filter (tau = sqrt(z/g)) on
             * the raw 7 deg pulse. The tilt filter in front is a low-pass with
             * a non-negative unit-sum kernel and commutes with KINc, so it can
             * only lower the peak. The raw roll peak itself gives 111 x sin 7. */
            double tau = sqrt(BUDDY4_KINC_IMU_HEIGHT_MM / 9806.65), a = 1.0 - exp(-0.010 / tau);
            double s1 = 0.0, s2 = 0.0, peak = 0.0;
            for (unsigned i = 0; i < 300U; ++i) {
                double x = i < ROLL_SAMPLES ? 7.0 : 0.0;
                s1 += a * (x - s1); s2 += a * (s1 - s2);
                if (s2 > peak) peak = s2;
            }
            const double rad = 3.14159265358979323846 / 180.0;
            unsigned bound = (unsigned)lround(111.0 * sin(peak * rad)) + 1U;
            unsigned raw = (unsigned)lround(111.0 * sin(7.0 * rad));
            assert(bound < raw); /* the scenario separates KINc from the raw roll peak */
            assert(s.completed_humps == 1 && s.hump_result.incomplete_count == 0);
            assert(s.hump_result.kind == HUMP_RESULT_COMPLETED && s.hump_result.sequence == 1);
            assert(s.last_height_valid && s.maximum_height_valid);
            assert(s.last_height_mm > 0U && s.last_height_mm <= bound);
            assert(s.maximum_height_mm == s.last_height_mm);
            /* The live peak shown at the last active sample IS the result. */
            assert(roll_live_seen > 0U && roll_live_peak == s.last_height_mm);
            assert(!s.hump_active && !s.height_valid);
            printf("Buddy4 faults ROLL_LED: snapshot last=%u max=%u mm (KINc bound %u, raw roll "
                   "peak %u mm), live peak %u mm over %u snapshots\n", s.last_height_mm,
                   s.maximum_height_mm, bound, raw, roll_live_peak, roll_live_seen);
            fflush(stdout); /* the child exits with _exit() */
            longjmp(finished, 1);
        }
    }
    if (acquisitions == 360U) {
        assert(s.hump_active && s.height_valid && (s.flags & IMU_VALID));
    }
    if (acquisitions > 360U) {
        assert(s.last_height_valid && s.maximum_height_valid);
        assert(s.maximum_height_mm == saved_peak && s.last_height_mm == saved_peak);
        if (scenario == READ_FAULT || scenario == READ_RECOVER) {
            assert(s.hump_result.incomplete_count == 1 && s.hump_result.sequence == 2);
            if (scenario == READ_FAULT || acquisitions < 372U ||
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
    if (acquisitions == 400U && scenario != READ_FAULT) { /* READ_FAULT: recovery samples */
        assert(scenario == ENCODER_ONLY || scenario == HEALTHY_RESTART);
        assert((s.flags & IMU_VALID) && close_calls == 0 && init_calls == 1);
        longjmp(finished, 1);
    }
    if (scenario == KERNEL_LATCH && acquisitions == 360U) return; /* release wait fails */
    if (!next_release) next_release = clock_us;
    next_release += IMU_PERIOD_US;
    clock_us = next_release;
    fake_cyclic_fire();
    unsigned next = acquisitions + 1U;
    if ((next >= 61U && next <= 140U) || (next >= 321U && next <= 360U))
        distance_mm += 3;
    if (scenario == ROLL_LED && next > 140U) distance_mm += 3; /* keep moving, level */
    if (scenario == ENCODER_ONLY && next > 360U) ++right_bad_edges; /* right encoder fails */
    robot_state_lock();
    RobotState *r = robot_state_get();
    r->encoder_valid = !(scenario == ENCODER_ONLY && next > 360U);
    r->encoder_calibrated = 1;
    r->odometry_timestamp_us = clock_us;
    /* Motion and navigation tasks publish every 10 ms. */
    r->motion_timestamp_ms = r->navigation_timestamp_ms = (uint32_t)(clock_us / 1000U);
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
    assert(init_calls == expected_init_calls() + (which == READ_FAULT));
    if (which <= READ_FAULT) assert(recovery_requested && error_cycles == ERROR_IDLE_CYCLES);
    assert(holds == (which == KERNEL_LATCH ? 3U : 0U));
}
int main(void)
{
    /* Each case starts with zeroed firmware RAM, just like an intentional
     * board restart. No test-only reset bypass is added to production code. */
    for (unsigned which = INIT_FAIL; which <= KERNEL_LATCH; ++which) {
        fflush(NULL);
        pid_t child = fork();
        assert(child >= 0);
        if (!child) { run_case(which); _exit(0); }
        int status;
        assert(waitpid(child, &status, 0) == child);
        assert(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    }
    puts("Buddy4 faults: recoverable initialization/calibration/read ERROR with no idle I/O, "
         "ten-read persistence, dashboard recovery with saved peak preservation, two nine-read "
         "transient bursts, one cancellation, encoder-only validity, fresh-start recovery, "
         "kernel-failure latch and a roll-led (KINc) result in the shared snapshot passed "
         "(simulated).");
    return 0;
}
