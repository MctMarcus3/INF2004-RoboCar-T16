/* Manual IMU fault recovery through the dashboard Calibrate request.
 * Real Buddy 4 owner task, calibration, monitor and shared publication; the
 * LSM303DLHC, I2C timing, clock and cyclic handler are simulated. No USB port,
 * broker, PWM or physical robot is used. The harness models the teammates'
 * Safety Monitoring stop (is_running cleared on an invalid IMU) and the
 * operator's start button; Buddy 4 never writes the mission or motor fields.
 * The in-service scenario checks what the dashboard is told about the
 * previous calibration (imu_calibration_retained) after each outcome. */
#include "buddy4_runtime.h"
#include "buddy4_utk.h"
#include "lsm303dlhc_utk.h"
#include "fake_cyclic.h"
#include "encoder.h"
#include "robot_readiness.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

enum { PERSISTENT_READ, STARTUP_INIT, STARTUP_CAL, REPEATED, HUNG_BUS, IN_SERVICE, STARTUP_SETTLE,
       STARTUP_READ, SCENARIO_COUNT };
static const char *const scenario_name[] = {
    "persistent read fault, 60 s without dashboard, failed/cancelled/successful recoveries",
    "startup initialization failure, then recovery",
    "startup calibration failure, then recovery",
    "25 fault/recovery cycles (no attempt limit)",
    "stuck I2C bus: read timeouts, failed re-initialization, then recovery",
    "in-service recalibration: cancelled (previous kept), later read fault, failed candidate, recoveries",
    "power-on disturbance: startup calibration settles by itself; runtime request contrast",
    "10 failed startup reads, then a still sensor: startup FAILED/READ, then recovery"};
#define SETTLE_ZERO_READS 30U /* accelerometer not converting yet: reads zero */
#define SETTLE_READS 150U     /* then a hand rocks the car (+/-400 mg) until here */
#define I2C_TIMEOUT_US 1000000U /* DEVCNF_I2C0_TMO: one stuck transfer aborts */
#define IDLE_NO_DASHBOARD 6000U /* 60 s in ERROR with no dashboard request */
#define IDLE_CYCLES 100U
#define REPEAT_COUNT 25U

static struct
{
    bool connected;  /* wiring and power present */
    bool configured; /* registers written by the last successful init */
    bool hung;       /* bus stuck: the first transfer times out */
    int ay_mg;       /* sensor y acceleration: 0 = level, 300 = tilted */
    bool settle;     /* STARTUP_SETTLE power-on disturbance (by read number) */
    unsigned bump;   /* next reads disturbed (+400 mg) */
    unsigned fail_reads; /* STARTUP_READ: reads up to this number fail (NACK) */
} sensor;
static unsigned scenario, step, step_cycles, hooks, repeats;
static unsigned init_calls, recovery_inits_ok, close_calls, reads, failed_reads, safety_stops;
static unsigned io_mark, reads_at_success, misses_mark, misses_before_request;
static uint16_t requested;
static uint64_t clock_us = 1000000U, next_release, block_start_us;
static bool pushed, cyclic_started;
static bool retained_expected; /* last request kept the previous calibration */
static jmp_buf finished;

uint64_t buddy4_test_time_us(void) { return clock_us; }
int tm_printf(UB *format, ...)
{
    (void)format;
    return 0;
}
void encoder_read(EncoderReading *out) { memset(out, 0, sizeof(*out)); }
static uint32_t now_ms(void) { return (uint32_t)(clock_us / 1000U); }

ER tk_dly_tsk(RELTIM ms)
{
    assert(ms != 1000U); /* the restart-only kernel latch is never entered */
    clock_us += (uint64_t)ms * 1000U;
    return E_OK;
}

bool lsm303dlhc_init(lsm303dlhc_t *d, const UB *name)
{
    (void)name;
    assert(!d->initialized); /* TD_EXCL: any old handle was closed first */
    ++init_calls;
    if (sensor.hung)
    {
        clock_us += I2C_TIMEOUT_US; /* identity read times out */
        return false;
    }
    if (!sensor.connected)
    {
        clock_us += 100U; /* identity read NACK */
        return false;
    }
    clock_us += 10600U; /* identity read, five writes, 10 ms turn-on delay */
    sensor.configured = true;
    recovery_inits_ok += cyclic_started;
    d->initialized = true;
    d->i2c_device_id = 1;
    return true;
}
void lsm303dlhc_close(lsm303dlhc_t *d)
{
    assert(d->initialized);
    ++close_calls;
    d->initialized = false;
    d->i2c_device_id = 0;
}
bool lsm303dlhc_read(lsm303dlhc_t *d, lsm303dlhc_sample_t *s)
{
    assert(d->initialized);
    ++reads;
    memset(s, 0, sizeof(*s));
    if (sensor.hung)
    {
        clock_us += I2C_TIMEOUT_US;
        /* While this read blocks, readers already see a stale, invalid IMU. */
        buddy4_snapshot_t seen;
        uint8_t mask;
        assert(robot_shared_read_imu(clock_us, &seen, &mask));
        assert(!(seen.flags & IMU_VALID) && (seen.flags & IMU_STALE) && (mask & FAULT_IMU_FAIL));
        ++failed_reads;
        return false;
    }
    clock_us += 300U;
    if (!sensor.connected || reads <= sensor.fail_reads)
    {
        ++failed_reads;
        return false;
    }
    s->valid = 1U;
    s->timestamp_us = clock_us;
    if (sensor.configured) /* else power was lost: accelerometer reads zero */
    {
        s->az_mg = 1000;
        s->ay_mg = sensor.ay_mg;
        s->mx_mgauss = 400;
        if (sensor.settle && reads <= SETTLE_ZERO_READS)
            s->az_mg = 0;
        else if (sensor.settle && reads <= SETTLE_READS)
            s->ay_mg = (reads & 1U) ? 400 : -400;
        if (sensor.bump)
        {
            --sensor.bump;
            s->ay_mg = 400;
        }
    }
    return true;
}

static buddy4_snapshot_t report(void)
{
    buddy4_snapshot_t s;
    uint8_t mask;
    assert(robot_shared_read_imu(clock_us, &s, &mask));
    assert(!!(mask & FAULT_IMU_FAIL) == !(s.flags & IMU_VALID));
    assert(!s.fault_latched);
    return s;
}
static bool imu_ok(const buddy4_snapshot_t *s)
{
    return (s->flags & (IMU_VALID | IMU_CALIBRATED)) == (IMU_VALID | IMU_CALIBRATED);
}
static bool imu_blocked(const buddy4_snapshot_t *s)
{
    robot_state_lock();
    bool blocked = (robot_start_blockers(robot_state_get(), s, now_ms()) & BLOCK_IMU) != 0U;
    robot_state_unlock();
    return blocked;
}
static Buddy4CalibrationStatus calibration(void)
{
    Buddy4CalibrationStatus c;
    buddy4_calibration_read(&c);
    return c;
}
static bool calibrating(void)
{
    robot_state_lock();
    bool active = robot_state_get()->imu_calibrating;
    robot_state_unlock();
    return active;
}
static void mission_untouched(void)
{
    robot_state_lock();
    const RobotState *r = robot_state_get();
    assert(!r->is_running && !r->manual_override && r->safety_stop);
    assert(!r->left_target_dcms && !r->right_target_dcms && !r->left_pwm && !r->right_pwm);
    robot_state_unlock();
}

/* Teammate tasks, modelled each cycle: fresh motion/navigation timestamps
 * and the Safety Monitoring stop when the IMU is not valid and calibrated. */
static void control_tasks(const buddy4_snapshot_t *s)
{
    robot_state_lock();
    RobotState *r = robot_state_get();
    r->application_ready = 1U;
    r->motion_timestamp_ms = r->navigation_timestamp_ms = now_ms();
    if (r->is_running && !imu_ok(s))
    {
        r->is_running = 0U;
        r->safety_stop = 1U;
        ++safety_stops;
    }
    r->motor_stopped = !r->is_running && !pushed;
    robot_state_unlock();
}
static void start_mission(void) /* the operator's start button, not Buddy 4 */
{
    robot_state_lock();
    RobotState *r = robot_state_get();
    r->is_running = 1U;
    r->safety_stop = 0U;
    r->motor_stopped = 0U;
    robot_state_unlock();
}
static void dashboard_calibrate(void)
{
    robot_state_lock();
    RobotState *r = robot_state_get();
    assert(buddy4_calibration_request_locked(r, now_ms()));
    requested = r->imu_calibration_sequence;
    assert(r->imu_calibration_status == BUDDY4_CAL_QUEUED && r->safety_stop && !r->is_running);
    assert(!buddy4_calibration_request_locked(r, now_ms())); /* one at a time */
    robot_state_unlock();
}
static void next_step(void)
{
    ++step;
    step_cycles = 0U;
}

/* Idle recoverable ERROR: invalid, not latched, no sensor I/O, and the 10 ms
 * cadence restored (no new deadline misses once a blocked cycle has passed). */
static void idle_error(const buddy4_snapshot_t *s, uint8_t cause)
{
    assert(!(s->flags & (IMU_VALID | IMU_CALIBRATED)) && (s->flags & cause));
    assert(!s->hump_active && !s->height_valid && !buddy4_startup_ready() && imu_blocked(s));
    assert(!calibrating() && calibration().retained_previous == retained_expected);
    mission_untouched();
    if (step_cycles == 0U) io_mark = reads + init_calls;
    assert(reads + init_calls == io_mark);
    if (step_cycles < 2U)
    {
        misses_mark = s->deadline_misses;
        return;
    }
    assert(s->deadline_misses == misses_mark && !(s->flags & IMU_OVERRUN));
}

/* Shared tail: a queued recovery request runs to SUCCEEDED, then IMU_VALID
 * returns on exactly the third normal sample. Returns true once valid. */
static bool recovery_completes(const buddy4_snapshot_t *s, unsigned expected_inits)
{
    if (step_cycles == 0U) reads_at_success = 0U;
    if (calibrating() || (!reads_at_success && !(s->flags & IMU_CALIBRATED)))
    {
        assert(!(s->flags & IMU_VALID) && imu_blocked(s));
        mission_untouched();
        return false;
    }
    if (!reads_at_success)
    {
        Buddy4CalibrationStatus c = calibration();
        assert(c.status == BUDDY4_CAL_SUCCEEDED && c.sequence == requested);
        assert(c.progress == BUDDY4_CALIBRATION_SAMPLES && !c.retained_previous);
        assert((s->flags & IMU_CALIBRATED) && !(s->flags & IMU_VALID));
        assert(!(s->flags & (IMU_INIT_ERROR | IMU_CAL_ERROR | IMU_READ_ERROR)));
        assert(init_calls == expected_inits);
        reads_at_success = reads;
        return false;
    }
    if (!(s->flags & IMU_VALID))
    {
        assert(reads - reads_at_success < IMU_RECOVERY_SAMPLES && imu_blocked(s));
        return false;
    }
    assert(reads - reads_at_success == IMU_RECOVERY_SAMPLES);
    assert(imu_ok(s) && buddy4_startup_ready() && !imu_blocked(s));
    mission_untouched(); /* recovery never restarts the motors or the mission */
    return true;
}

static void persistent_read(const buddy4_snapshot_t *s)
{
    Buddy4CalibrationStatus c;
    switch (step)
    {
    case 0: /* healthy start, then the operator starts a mission */
        if (imu_ok(s))
        {
            assert(!imu_blocked(s));
            start_mission();
            next_step();
        }
        break;
    case 1:
        if (step_cycles == 50U)
        {
            sensor.connected = sensor.configured = false; /* cable pulled */
            next_step();
        }
        break;
    case 2: /* nine transient failures, then ERROR on the tenth */
        if (!failed_reads) break;
        assert(!(s->flags & IMU_VALID) && (s->flags & IMU_READ_ERROR) && safety_stops == 1U);
        if (s->flags & IMU_CALIBRATED)
        {
            assert(failed_reads < IMU_READ_FAILURE_LIMIT && close_calls == 0U);
            break;
        }
        assert(failed_reads == IMU_READ_FAILURE_LIMIT && close_calls == 1U);
        next_step();
        break;
    case 3: /* dashboard unavailable for 60 s: stays invalid, no I/O */
        idle_error(s, IMU_READ_ERROR);
        if (step_cycles == IDLE_NO_DASHBOARD)
        {
            assert(calibration().status == BUDDY4_CAL_SUCCEEDED && calibration().sequence == 0U);
            dashboard_calibrate(); /* sensor still disconnected */
            next_step();
        }
        break;
    case 4: /* re-initialization fails: FAILED/READ, cause becomes INIT */
        if (calibrating()) break;
        c = calibration();
        assert(c.status == BUDDY4_CAL_FAILED && c.reason == BUDDY4_CAL_REASON_READ);
        assert(c.sequence == requested && init_calls == 2U);
        assert(reads + init_calls == io_mark + 1U); /* one init attempt, no reads */
        assert((s->flags & IMU_INIT_ERROR) && !(s->flags & IMU_READ_ERROR));
        next_step();
        break;
    case 5:
        idle_error(s, IMU_INIT_ERROR);
        if (step_cycles == IDLE_CYCLES)
        {
            sensor.connected = true; /* reconnected, registers at power-on reset */
            sensor.ay_mg = 300;      /* but the car is not flat */
            dashboard_calibrate();
            next_step();
        }
        break;
    case 6: /* re-initialized, first candidate sample fails the pose check */
        if (calibrating()) break;
        c = calibration();
        assert(c.status == BUDDY4_CAL_FAILED && c.reason == BUDDY4_CAL_REASON_POSE);
        assert(init_calls == 3U && close_calls == 2U && !c.retained_previous);
        assert((s->flags & IMU_CAL_ERROR) && !(s->flags & IMU_CALIBRATED));
        next_step();
        break;
    case 7:
        idle_error(s, IMU_CAL_ERROR);
        if (step_cycles == IDLE_CYCLES)
        {
            sensor.ay_mg = 0;
            dashboard_calibrate();
            next_step();
        }
        break;
    case 8: /* the car is pushed during collection: cancelled, still ERROR */
        if (calibrating())
        {
            c = calibration();
            if (c.status == BUDDY4_CAL_ACQUIRING && c.progress >= 50U) pushed = true;
            break;
        }
        c = calibration();
        assert(c.status == BUDDY4_CAL_CANCELED && c.reason == BUDDY4_CAL_REASON_UNSAFE);
        assert(c.progress >= 50U && init_calls == 4U && close_calls == 3U);
        assert((s->flags & IMU_CAL_ERROR) && !(s->flags & IMU_CALIBRATED));
        pushed = false;
        next_step();
        break;
    case 9:
        idle_error(s, IMU_CAL_ERROR);
        if (step_cycles == IDLE_CYCLES)
        {
            dashboard_calibrate();
            next_step();
        }
        break;
    case 10:
        if (recovery_completes(s, 5U)) next_step();
        break;
    default: /* valid, but nothing restarts the stopped mission */
        assert(imu_ok(s) && !imu_blocked(s));
        mission_untouched();
        assert(safety_stops == 1U);
        if (step_cycles == 500U)
        {
            assert(recovery_inits_ok == 3U && s->deadline_misses <= 2U * recovery_inits_ok);
            longjmp(finished, 1);
        }
    }
}

static void startup_failure(const buddy4_snapshot_t *s)
{
    bool init = scenario == STARTUP_INIT;
    Buddy4CalibrationStatus c;
    switch (step)
    {
    case 0:
        idle_error(s, init ? IMU_INIT_ERROR : IMU_CAL_ERROR);
        c = calibration();
        assert(c.sequence == 0U);
        if (init)
            assert(c.status == BUDDY4_CAL_IDLE && init_calls == BUDDY4_INIT_MAX_ATTEMPTS && !reads);
        else if (scenario == STARTUP_READ)
            /* Ten consecutive failed reads end the startup search (as at run
             * time) although every later read would be valid and still: the
             * dashboard shows "IMU read failed" and nothing retries alone. */
            assert(c.status == BUDDY4_CAL_FAILED && c.reason == BUDDY4_CAL_REASON_READ &&
                   init_calls == 1U && close_calls == 1U &&
                   reads == IMU_READ_FAILURE_LIMIT && failed_reads == IMU_READ_FAILURE_LIMIT);
        else
            /* Tilted on every read: the bounded startup search rejects each
             * read until its budget is spent (previously two reads). */
            assert(c.status == BUDDY4_CAL_FAILED && c.reason == BUDDY4_CAL_REASON_POSE &&
                   init_calls == 1U && close_calls == 1U &&
                   reads == BUDDY4_STARTUP_CAL_BUDGET_MS / IMU_PERIOD_MS);
        if (step_cycles == 5U * IDLE_CYCLES)
        {
            sensor.connected = true;
            sensor.ay_mg = 0;
            dashboard_calibrate();
            next_step();
        }
        break;
    default:
        if (recovery_completes(s, init ? BUDDY4_INIT_MAX_ATTEMPTS + 1U : 2U))
        {
            assert(s->deadline_misses <= 2U);
            longjmp(finished, 1);
        }
    }
}

static void repeated(const buddy4_snapshot_t *s)
{
    switch (step)
    {
    case 0:
        if (imu_ok(s)) next_step();
        break;
    case 1:
        sensor.connected = sensor.configured = false;
        failed_reads = 0U;
        next_step();
        break;
    case 2:
        if (!(s->flags & IMU_CALIBRATED))
        {
            assert((s->flags & IMU_READ_ERROR) && failed_reads == IMU_READ_FAILURE_LIMIT);
            assert(close_calls == repeats + 1U);
            next_step();
        }
        break;
    case 3:
        idle_error(s, IMU_READ_ERROR);
        if (step_cycles == 20U)
        {
            sensor.connected = true;
            dashboard_calibrate();
            next_step();
        }
        break;
    default:
        if (!recovery_completes(s, repeats + 2U)) break;
        assert(calibration().sequence == repeats + 1U);
        if (++repeats == REPEAT_COUNT)
        {
            assert(s->deadline_misses <= 2U * REPEAT_COUNT);
            longjmp(finished, 1);
        }
        step = 1U; /* next fault */
        step_cycles = 0U;
    }
}

static void hung_bus(const buddy4_snapshot_t *s)
{
    Buddy4CalibrationStatus c;
    switch (step)
    {
    case 0:
        if (imu_ok(s) && step_cycles >= 20U)
        {
            assert(s->deadline_misses == 0U);
            sensor.hung = true;
            block_start_us = clock_us;
            next_step();
        }
        break;
    case 1: /* every read blocks for one I2C timeout; releases coalesce */
        if (!failed_reads) break;
        assert(!(s->flags & IMU_VALID));
        if (s->flags & IMU_CALIBRATED) break;
        assert(failed_reads == IMU_READ_FAILURE_LIMIT && (s->flags & IMU_READ_ERROR));
        assert(clock_us - block_start_us >= IMU_READ_FAILURE_LIMIT * (uint64_t)I2C_TIMEOUT_US);
        assert(s->max_execution_us >= I2C_TIMEOUT_US);
        next_step();
        break;
    case 2:
        idle_error(s, IMU_READ_ERROR);
        if (step_cycles == 2U)
            /* About one hundred coalesced releases per blocked second. */
            assert(s->deadline_misses >= (IMU_READ_FAILURE_LIMIT - 1U) * 100U);
        if (step_cycles == IDLE_CYCLES)
        {
            misses_before_request = s->deadline_misses;
            dashboard_calibrate(); /* bus still stuck */
            next_step();
        }
        break;
    case 3: /* the single re-initialization attempt is bounded by one timeout */
        if (calibrating()) break;
        c = calibration();
        assert(c.status == BUDDY4_CAL_FAILED && c.reason == BUDDY4_CAL_REASON_READ);
        assert(init_calls == 2U && (s->flags & IMU_INIT_ERROR));
        next_step();
        break;
    case 4:
        idle_error(s, IMU_INIT_ERROR);
        if (step_cycles == 2U)
        {
            /* One blocked cycle (+1) and its ~100 coalesced releases. */
            unsigned added = s->deadline_misses - misses_before_request;
            assert(added >= 100U && added <= 102U);
        }
        if (step_cycles == IDLE_CYCLES)
        {
            sensor.hung = false; /* bus freed; sensor needs configuring */
            sensor.configured = false;
            dashboard_calibrate();
            next_step();
        }
        break;
    default:
        if (recovery_completes(s, 3U)) longjmp(finished, 1);
    }
}

/* Dashboard recalibration while the IMU is in service. A cancelled candidate
 * keeps the previous calibration (reported as retained) and a later read
 * fault does not rewrite that report. A failed candidate enters ERROR with no
 * calibration retained; recovery then works as for any other fault. */
static void in_service(const buddy4_snapshot_t *s)
{
    Buddy4CalibrationStatus c;
    switch (step)
    {
    case 0:
        if (imu_ok(s) && step_cycles >= 20U)
        {
            dashboard_calibrate();
            assert(calibration().retained_previous); /* a calibration is in use */
            next_step();
        }
        break;
    case 1: /* pushed during collection: cancelled, previous calibration kept */
        if (calibrating())
        {
            c = calibration();
            if (c.status == BUDDY4_CAL_ACQUIRING && c.progress >= 50U) pushed = true;
            break;
        }
        c = calibration();
        assert(c.status == BUDDY4_CAL_CANCELED && c.reason == BUDDY4_CAL_REASON_UNSAFE);
        assert(c.retained_previous && c.sequence == requested);
        assert((s->flags & IMU_CALIBRATED) && !(s->flags & (IMU_VALID | IMU_INIT_ERROR |
                                                            IMU_CAL_ERROR | IMU_READ_ERROR)));
        assert(init_calls == 1U && close_calls == 0U);
        pushed = false;
        next_step();
        break;
    case 2: /* valid again after three samples, then the cable is pulled */
        if (!imu_ok(s)) break;
        mission_untouched();
        sensor.connected = sensor.configured = false;
        failed_reads = 0U;
        next_step();
        break;
    case 3:
        if (s->flags & IMU_CALIBRATED) break;
        assert((s->flags & IMU_READ_ERROR) && failed_reads == IMU_READ_FAILURE_LIMIT);
        c = calibration(); /* request 1's report is unchanged */
        assert(c.status == BUDDY4_CAL_CANCELED && c.reason == BUDDY4_CAL_REASON_UNSAFE);
        assert(c.retained_previous && c.sequence == requested && close_calls == 1U);
        retained_expected = true;
        next_step();
        break;
    case 4:
        idle_error(s, IMU_READ_ERROR);
        if (step_cycles == IDLE_CYCLES)
        {
            sensor.connected = true;
            dashboard_calibrate();
            /* In ERROR no calibration is in use, so none can be retained. */
            assert(!calibration().retained_previous);
            retained_expected = false;
            next_step();
        }
        break;
    case 5:
        if (recovery_completes(s, 2U)) next_step();
        break;
    case 6: /* in service again; the car is now tilted for the next request */
        if (step_cycles >= 20U)
        {
            assert(imu_ok(s));
            sensor.ay_mg = 300;
            dashboard_calibrate();
            assert(calibration().retained_previous);
            next_step();
        }
        break;
    case 7: /* failed candidate: recoverable ERROR, previous calibration discarded */
        if (calibrating()) break;
        c = calibration();
        assert(c.status == BUDDY4_CAL_FAILED && c.reason == BUDDY4_CAL_REASON_POSE);
        assert(!c.retained_previous && c.sequence == requested);
        assert((s->flags & IMU_CAL_ERROR) && !(s->flags & (IMU_VALID | IMU_CALIBRATED)));
        assert(init_calls == 2U && close_calls == 2U);
        next_step();
        break;
    case 8:
        idle_error(s, IMU_CAL_ERROR);
        if (step_cycles == IDLE_CYCLES)
        {
            sensor.ay_mg = 0;
            dashboard_calibrate();
            next_step();
        }
        break;
    default:
        if (recovery_completes(s, 3U))
        {
            assert(recovery_inits_ok == 2U && s->deadline_misses <= 2U * recovery_inits_ok);
            longjmp(finished, 1);
        }
    }
}

/* Power-on disturbance (the field symptom): the accelerometer reads zero for
 * 30 reads, then a hand rocks the car for 120 more, then it is still. With
 * the previous two attempts, reads 1 and 2 ended startup in IMU_CAL_ERROR and
 * only a later request (GP20 on Bettina, dashboard here) could recover. Now
 * startup settles by itself: SUCCEEDED with no request, IMU_VALID on exactly
 * the third sample, bit 5 still blocking a start until 500 ms upright, and no
 * mission or motor change. Contrast: the same kind of disturbance on one read
 * fails an operator's runtime request at once (one attempt, immediate
 * feedback); a request while still then recovers as before. */
static unsigned settle_first_upright, settle_mark;
static void startup_settle(const buddy4_snapshot_t *s)
{
    mission_untouched();
    Buddy4CalibrationStatus c = calibration();
    switch (step)
    {
    case 0:
    {
        unsigned samples = reads - SETTLE_READS - BUDDY4_CALIBRATION_SAMPLES;
        assert(c.status == BUDDY4_CAL_SUCCEEDED && c.sequence == 0U && !c.retained_previous);
        assert(c.progress == BUDDY4_CALIBRATION_SAMPLES && c.reason == BUDDY4_CAL_REASON_NONE);
        assert(init_calls == 1U && close_calls == 0U && !calibrating());
        assert((s->flags & IMU_CALIBRATED) &&
               !(s->flags & (IMU_INIT_ERROR | IMU_CAL_ERROR | IMU_READ_ERROR)));
        assert(!!(s->flags & IMU_VALID) == (samples >= IMU_RECOVERY_SAMPLES));
        assert(imu_blocked(s) == (samples < IMU_RECOVERY_SAMPLES));
        assert(buddy4_startup_ready() == (samples >= IMU_RECOVERY_SAMPLES));
        bool unsafe = (s->state & 32U) != 0U;
        if (!unsafe && !settle_first_upright) settle_first_upright = samples;
        if (settle_first_upright) assert(!unsafe); /* stays clear while still */
        if (settle_first_upright && samples == settle_first_upright + 10U)
        {
            assert(settle_first_upright >= 50U && settle_first_upright <= 60U); /* 500 ms upright */
            robot_state_lock();
            unsigned blockers = robot_start_blockers(robot_state_get(), s, now_ms());
            robot_state_unlock();
            assert(!(blockers & (BLOCK_IMU | BLOCK_IMPACT)));
            settle_mark = reads;
            sensor.bump = 1U;
            dashboard_calibrate();
            next_step();
        }
        break;
    }
    case 1:
        if (step_cycles == 0U)
        {
            assert(c.sequence == requested && c.status == BUDDY4_CAL_FAILED);
            assert(c.reason == BUDDY4_CAL_REASON_POSE && reads == settle_mark + 1U);
            assert(close_calls == 1U && init_calls == 1U);
        }
        idle_error(s, IMU_CAL_ERROR);
        if (step_cycles == IDLE_CYCLES)
        {
            dashboard_calibrate();
            next_step();
        }
        break;
    default:
        if (recovery_completes(s, 2U))
        {
            assert(s->deadline_misses <= 2U);
            longjmp(finished, 1);
        }
    }
}

/* Called inside tk_wai_flg: check the last publication, model the other
 * tasks, then fire every release that fell due while the task was busy. */
static void release(void)
{
    assert(++hooks < 20000U);
    cyclic_started = true;
    buddy4_snapshot_t s = report();
    control_tasks(&s);
    unsigned before = step;
    if (hooks > 1U) /* the first wait precedes the first acquisition cycle */
    {
        switch (scenario)
        {
        case PERSISTENT_READ: persistent_read(&s); break;
        case STARTUP_INIT:
        case STARTUP_CAL:
        case STARTUP_READ: startup_failure(&s); break;
        case REPEATED: repeated(&s); break;
        case HUNG_BUS: hung_bus(&s); break;
        case STARTUP_SETTLE: startup_settle(&s); break;
        default: in_service(&s); break;
        }
        if (step == before) ++step_cycles; /* a new step starts counting at 0 */
    }
    uint64_t now = clock_us;
    if (!next_release) next_release = now;
    do
    {
        next_release += IMU_PERIOD_US;
        clock_us = next_release;
        fake_cyclic_fire();
    } while (next_release < now);
}

static void run_case(unsigned which)
{
    scenario = which;
    sensor.connected = which != STARTUP_INIT;
    sensor.ay_mg = which == STARTUP_CAL ? 300 : 0;
    sensor.settle = which == STARTUP_SETTLE;
    sensor.fail_reads = which == STARTUP_READ ? IMU_READ_FAILURE_LIMIT : 0U;
    assert(robot_state_init() && robot_shared_init());
    robot_state_lock();
    robot_state_get()->safety_stop = 1U; /* boot: stopped until the operator starts */
    robot_state_unlock();
    fake_cyclic_set_wait_hook(release);
    if (!setjmp(finished)) buddy4_task(0, NULL);
    buddy4_snapshot_t s = report();
    printf("Buddy4 recovery %u: %s: init=%u close=%u reads=%u deadline misses=%u "
           "max execution=%u us, %u cycles\n",
           which, scenario_name[which], init_calls, close_calls, reads,
           (unsigned)s.deadline_misses, (unsigned)s.max_execution_us, hooks);
    fflush(stdout); /* the child exits with _exit() */
}
int main(void)
{
    for (unsigned which = 0; which < SCENARIO_COUNT; ++which)
    {
        fflush(NULL);
        pid_t child = fork();
        assert(child >= 0);
        if (!child)
        {
            run_case(which);
            _exit(0);
        }
        int status;
        assert(waitpid(child, &status, 0) == child);
        assert(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    }
    puts("Buddy4 recovery: recoverable ERROR with no idle I/O, dashboard-gated re-initialization "
         "and calibration, failed/cancelled/repeated attempts, bounded I2C blocking, retained-"
         "calibration reporting, no automatic mission or motor restart, startup calibration "
         "settling after a power-on disturbance, and recovery after 10 failed startup reads "
         "passed (simulated).");
    return 0;
}
