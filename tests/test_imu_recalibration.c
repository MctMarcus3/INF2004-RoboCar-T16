/* Real owner-task recalibration with simulated sensor, time and state changes.
 * This executable cannot access a USB port, broker, PWM or physical robot.
 * A failed candidate puts the IMU in recoverable ERROR; case 7 is the
 * dashboard recovery request that follows (re-initialization + calibration). */
#include "buddy4_runtime.h"
#include "lsm303dlhc_utk.h"
#include "encoder.h"
#include <assert.h>
#include "fake_cyclic.h"
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

static uint64_t clock_us = 1000000U;
static unsigned startup_reads, normal_reads, active_case, completed_cases;
static bool awaiting_result, awaiting_recovery, timeout_injected;
static unsigned requested_case, request_sequence, error_cycles, total_reads, reads_at_error;
static unsigned init_calls;
enum { RECOVERY_CASE = 7U, ERROR_IDLE_CYCLES = 50U };
static jmp_buf finished;

uint64_t buddy4_test_time_us(void) { return clock_us; }
void encoder_read(EncoderReading *out) { memset(out, 0, sizeof(*out)); } /* stationary, healthy */
int tm_printf(UB *format, ...)
{
    (void)format;
    return 0;
}

static void refresh_control(void)
{
    RobotState *s = robot_state_get();
    s->motion_timestamp_ms = (uint32_t)(clock_us / 1000U);
    s->navigation_timestamp_ms = (uint32_t)(clock_us / 1000U);
}

static void request_case(unsigned which)
{
    robot_state_lock();
    RobotState *s = robot_state_get();
    refresh_control();
    if (which == 1U || which == RECOVERY_CASE)
    {
        /* The motion-safety gates also apply to a recovery request. */
        RobotState saved = *s;
        for (unsigned condition = 0; condition < 10U; ++condition)
        {
            *s = saved;
            switch (condition)
            {
            case 0:
                s->is_running = 1U;
                break;
            case 1:
                s->manual_override = 1U;
                break;
            case 2:
                s->motor_stopped = 0U;
                break;
            case 3:
                s->diagnostic_scan = 1U;
                break;
            case 4:
                s->left_target_dcms = 1;
                break;
            case 5:
                s->right_pwm = 1;
                break;
            case 6:
                s->left_speed_dcms = 3;
                break;
            case 7:
                s->motion_timestamp_ms -= 101U;
                break;
            case 8:
                s->navigation_timestamp_ms -= 101U;
                break;
            default:
                s->application_ready = 0U;
                break;
            }
            assert(!buddy4_calibration_request_locked(s, (uint32_t)(clock_us / 1000U)));
            assert(s->imu_calibration_sequence == saved.imu_calibration_sequence);
            assert(s->imu_calibration_status == saved.imu_calibration_status);
        }
        *s = saved;
    }
    assert(buddy4_calibration_request_locked(s, (uint32_t)(clock_us / 1000U)));
    assert(s->imu_calibrating && s->imu_calibration_status == BUDDY4_CAL_QUEUED);
    assert(s->imu_calibration_progress == 0U && s->safety_stop);
    assert(!buddy4_calibration_request_locked(s, (uint32_t)(clock_us / 1000U)));
    assert(s->imu_calibration_progress == 0U); /* duplicate does not restart it */
    robot_state_unlock();
    active_case = which;
    ++request_sequence;
    awaiting_result = true;
    awaiting_recovery = false;
    normal_reads = 0U;
}

ER tk_dly_tsk(RELTIM milliseconds)
{
    clock_us += (uint64_t)milliseconds * 1000U;
    refresh_control();
    if (startup_reads < 200U)
    {
        return E_OK;
    }
    Buddy4CalibrationStatus status;
    buddy4_calibration_read(&status);
    buddy4_snapshot_t sample;
    uint8_t faults;
    assert(robot_shared_read_imu(clock_us, &sample, &faults));
    if (awaiting_result && status.status == BUDDY4_CAL_ACQUIRING)
    {
        assert(!(sample.flags & IMU_VALID));
        assert(!sample.height_valid && (faults & FAULT_IMU_FAIL));
        assert(status.sequence == request_sequence && status.progress < 200U);
    }
    if (awaiting_result && !robot_state_get()->imu_calibrating)
    {
        assert(status.sequence == request_sequence);
        assert(!(sample.flags & IMU_VALID));
        assert(init_calls == (active_case == RECOVERY_CASE ? 2U : 1U));
        if (active_case == 1U || active_case == RECOVERY_CASE)
        {
            assert(status.status == BUDDY4_CAL_SUCCEEDED && status.progress == 200U);
            assert(status.reason == BUDDY4_CAL_REASON_NONE && !status.retained_previous);
        }
        else
        {
            /* Unsafe cancellation keeps the valid calibration; a failure
             * leaves no calibration in use (recoverable ERROR). */
            assert(status.retained_previous == (active_case == 4U));
            assert(!!(sample.flags & IMU_CAL_ERROR) == (active_case != 4U));
            assert(!!(sample.flags & IMU_CALIBRATED) == (active_case == 4U));
            if (active_case == 2U)
            {
                assert(status.status == BUDDY4_CAL_FAILED &&
                       status.reason == BUDDY4_CAL_REASON_POSE);
            }
            if (active_case == 3U)
            {
                assert(status.status == BUDDY4_CAL_FAILED &&
                       status.reason == BUDDY4_CAL_REASON_SPREAD);
            }
            if (active_case == 4U)
            {
                assert(status.status == BUDDY4_CAL_CANCELED &&
                       status.reason == BUDDY4_CAL_REASON_UNSAFE);
            }
            if (active_case == 5U)
            {
                assert(status.status == BUDDY4_CAL_FAILED &&
                       status.reason == BUDDY4_CAL_REASON_READ);
            }
            if (active_case == 6U)
            {
                assert(status.status == BUDDY4_CAL_FAILED &&
                       status.reason == BUDDY4_CAL_REASON_TIMEOUT);
            }
        }
        assert(status.bias_x_mg == 10 && status.bias_y_mg == 5 && status.bias_z_mg == -10);
        robot_state_get()->is_running = 0U; /* release the forced unsafe-state fixture */
        ++completed_cases;
        awaiting_result = false;
        awaiting_recovery = true;
        normal_reads = 0U;
    }
    assert(!sample.fault_latched); /* no restart-only latch for IMU faults */
    if (!awaiting_result && (sample.flags & IMU_CAL_ERROR))
    {
        /* Idle recoverable ERROR: invalid, no sensor I/O, motors untouched. */
        assert(active_case != 1U && active_case != 4U && active_case != RECOVERY_CASE);
        assert(status.status == BUDDY4_CAL_FAILED && !status.retained_previous);
        assert(!(sample.flags & (IMU_VALID | IMU_CALIBRATED)) && (faults & FAULT_IMU_FAIL));
        assert(!buddy4_startup_ready() && normal_reads == 0U);
        assert(!sample.height_valid && !sample.hump_active);
        assert(!robot_state_get()->is_running && !robot_state_get()->manual_override);
        if (error_cycles == 0U) reads_at_error = total_reads;
        assert(total_reads == reads_at_error);
        if (++error_cycles == ERROR_IDLE_CYCLES) request_case(RECOVERY_CASE);
        return E_OK;
    }
    if (!awaiting_result && normal_reads >= 3U)
    {
        assert((sample.flags & IMU_VALID) && buddy4_startup_ready());
        if (completed_cases == (requested_case == 4U ? 2U : 3U))
        {
            longjmp(finished, 1);
        }
        assert(completed_cases <= 1U); /* startup, then the case-1 success */
        request_case(completed_cases ? requested_case : 1U);
    }
    return E_OK;
}

bool lsm303dlhc_init(lsm303dlhc_t *sensor, const UB *name)
{
    (void)name;
    ++init_calls; /* boot, then once per recovery request */
    sensor->initialized = true;
    return true;
}
void lsm303dlhc_close(lsm303dlhc_t *sensor) { sensor->initialized = false; }
bool lsm303dlhc_read(lsm303dlhc_t *sensor, lsm303dlhc_sample_t *sample)
{
    assert(sensor->initialized);
    ++total_reads;
    memset(sample, 0, sizeof(*sample));
    sample->valid = 1U;
    sample->az_mg = 1000;
    sample->mx_mgauss = 400;
    RobotState *s = robot_state_get();
    if (startup_reads < 200U)
    {
        ++startup_reads;
    }
    else if (s->imu_calibration_status == BUDDY4_CAL_ACQUIRING)
    {
        unsigned progress = s->imu_calibration_progress;
        /* Sensor-to-vehicle transform: x=ay, y=-ax, z=az. */
        sample->ax_mg = -5;
        sample->ay_mg = 10;
        sample->az_mg = 990;
        if (active_case == 2U)
        {
            sample->ay_mg = 300; /* tilted / moved */
        }
        if (active_case == 3U)
        {
            sample->ay_mg = progress & 1U ? 40 : -40;
        }
        if (active_case == 4U && progress == 20U)
        {
            s->is_running = 1U;
        }
        if (active_case == 5U && progress == 10U)
        {
            return false;
        }
        if (active_case == 6U && progress == 10U && !timeout_injected)
        {
            clock_us += 5100000U;
            refresh_control();
            timeout_injected = true;
        }
    }
    else
    {
        ++normal_reads;
        if (awaiting_recovery || completed_cases)
        {
            sample->ax_mg = -5;
            sample->ay_mg = 10;
            sample->az_mg = 990;
        }
    }
    clock_us += 100U;
    sample->timestamp_us = clock_us;
    return true;
}

static void release(void) { (void)tk_dly_tsk(10); fake_cyclic_fire(); }
static void run_case(unsigned which)
{
    requested_case = which;
    assert(robot_state_init() && robot_shared_init());
    fake_cyclic_set_wait_hook(release);
    RobotState *s = robot_state_get();
    s->application_ready = 1U;
    s->motor_stopped = 1U;
    refresh_control();
    robot_state_lock();
    assert(!buddy4_calibration_request_locked(s, (uint32_t)(clock_us / 1000U)));
    robot_state_unlock();
    if (!setjmp(finished))
    {
        buddy4_task(0, NULL);
    }
    assert(completed_cases == (which == 4U ? 2U : 3U));
    assert(error_cycles == (which == 4U ? 0U : ERROR_IDLE_CYCLES));
    assert(init_calls == (which == 4U ? 1U : 2U));
}
int main(void)
{
    for (unsigned which = 2U; which <= 6U; ++which) {
        fflush(NULL);
        pid_t child = fork();
        assert(child >= 0);
        if (!child) { run_case(which); _exit(0); }
        int status;
        assert(waitpid(child, &status, 0) == child);
        assert(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    }
    puts("IMU recalibration: queued/busy, 200-sample success, invalid publication/recovery, "
         "pose/spread/read/timeout failures into recoverable ERROR, gated dashboard recovery with "
         "re-initialization, recoverable unsafe cancellation and retained old biases passed (simulated).");
    return 0;
}
