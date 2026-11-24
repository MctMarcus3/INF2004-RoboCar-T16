#include "buddy4_runtime.h"
#include "buddy4_utk.h"
#include "robot_state.h"
#include "robot_time.h"
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include <tm/tmonitor.h>
_Static_assert(IMU_READ_FAILURE_LIMIT > 0U && IMU_READ_FAILURE_LIMIT <= 15U,
               "read-failure persistence must fit the four-bit counter");
#define TIMER_HI (*(volatile const uint32_t *)0x40054024U)
#define TIMER_LO (*(volatile const uint32_t *)0x40054028U)
static buddy4_t imu;
static buddy4_snapshot_t snapshot;
static ID imu_release_flag;
static _Atomic uint32_t imu_release_version, imu_release_stamp;
static uint32_t imu_consumed_version;

static imu_accel_calibration_t candidate;
static uint32_t calibration_started_ms;
static bool calibration_runtime_ready; /* RobotState mutex protected */
/* Recoverable section 6.4 ERROR state, owned by buddy4_task only: 0 when the
 * IMU is in service, otherwise the IMU_INIT_ERROR, IMU_CAL_ERROR or
 * IMU_READ_ERROR cause published until a dashboard recovery succeeds. */
static uint8_t imu_fault;

/* Console-only height details, local to Buddy 4: never on the wire and not
 * part of the shared snapshot. The owner task stores them before each
 * publication; the diagnostics task loads them after reading the snapshot.
 * Packing: method [1:0], encoder-path cause [2], roll peak cd [17:3],
 * result sequence low 14 bits [31:18] (matched against the snapshot). */
enum { HEIGHT_METHOD_NONE, HEIGHT_METHOD_PITCH, HEIGHT_METHOD_ROLL };
#define HEIGHT_DETAIL_ENCODER 4U
static _Atomic uint32_t live_height_detail, result_height_detail;
static _Atomic uint32_t encoder_discontinuities;
static uint32_t height_detail(unsigned method, unsigned encoder, unsigned roll_cd,
                              uint32_t sequence)
{
    return (method & 3U) | encoder | ((uint32_t)(roll_cd & 0x7fffU) << 3U) |
           ((sequence & 0x3fffU) << 18U);
}
/* KINc per-crossing detail (status, peak, timing), console only: never on
 * the wire, not in the shared snapshot (which carries the height itself).
 * Written by the owner task once per completed roll-led crossing; read by
 * the diagnostics task. Sequence lock: an odd version means a write is in
 * progress; a reader retries if the version moved. */
_Static_assert(sizeof(imu_kinc_result_t) % sizeof(uint32_t) == 0U,
               "KINc result must copy as whole words");
#define KINC_WORDS (sizeof(imu_kinc_result_t) / sizeof(uint32_t))
static _Atomic uint32_t kinc_version;
static _Atomic uint32_t kinc_words[KINC_WORDS];
static void kinc_publish(const imu_kinc_result_t *result)
{
    uint32_t words[KINC_WORDS];
    memcpy(words, result, sizeof(words));
    uint32_t version = atomic_load_explicit(&kinc_version, memory_order_relaxed);
    atomic_store_explicit(&kinc_version, version + 1U, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    for (unsigned i = 0; i < KINC_WORDS; ++i)
        atomic_store_explicit(&kinc_words[i], words[i], memory_order_relaxed);
    atomic_store_explicit(&kinc_version, version + 2U, memory_order_release);
}
static bool kinc_read(imu_kinc_result_t *result)
{
    for (unsigned attempt = 0; attempt < 3U; ++attempt) {
        uint32_t words[KINC_WORDS];
        uint32_t before = atomic_load_explicit(&kinc_version, memory_order_acquire);
        for (unsigned i = 0; i < KINC_WORDS; ++i)
            words[i] = atomic_load_explicit(&kinc_words[i], memory_order_relaxed);
        atomic_thread_fence(memory_order_acquire);
        if (!(before & 1U) &&
            before == atomic_load_explicit(&kinc_version, memory_order_relaxed)) {
            memcpy(result, words, sizeof(words));
            return true;
        }
    }
    return false;
}
static const char *height_method_name(unsigned method)
{
    return method == HEIGHT_METHOD_ROLL ? "KINc roll x wheel spacing" :
           method == HEIGHT_METHOD_PITCH ? "pitch + encoder" : "unknown";
}

static bool calibration_safe(const RobotState *s, uint32_t now)
{
    return s->application_ready && !s->is_running && !s->manual_override && s->motor_stopped &&
           !s->motion_busy && !s->motion_failed && !s->diagnostic_scan && !s->left_target_dcms &&
           !s->right_target_dcms && !s->left_pwm && !s->right_pwm && s->left_speed_dcms >= -2 &&
           s->left_speed_dcms <= 2 && s->right_speed_dcms >= -2 && s->right_speed_dcms <= 2 &&
           robot_sample_age_ms(now, s->motion_timestamp_ms) <= 100U &&
           robot_sample_age_ms(now, s->navigation_timestamp_ms) <= 100U;
}

bool buddy4_calibration_request_locked(RobotState *s, uint32_t now)
{
    if (!s || !calibration_runtime_ready || s->imu_calibrating || !calibration_safe(s, now))
    {
        return false;
    }
    ++s->control_epoch;
    ++s->imu_calibration_sequence;
    s->imu_calibrating = 1U;
    s->imu_calibration_status = BUDDY4_CAL_QUEUED;
    s->imu_calibration_progress = 0U;
    s->imu_calibration_reason = BUDDY4_CAL_REASON_NONE;
    s->imu_calibration_retained = imu.calibrated;
    s->safety_stop = 1U;
    return true;
}

void buddy4_calibration_read(Buddy4CalibrationStatus *out)
{
    if (!out)
    {
        return;
    }
    robot_state_lock();
    const RobotState *s = robot_state_get();
    out->status = s->imu_calibration_status;
    out->reason = s->imu_calibration_reason;
    out->progress = s->imu_calibration_progress;
    out->sequence = s->imu_calibration_sequence;
    out->retained_previous = s->imu_calibration_retained;
    out->bias_x_mg = s->imu_calibration_bias_x;
    out->bias_y_mg = s->imu_calibration_bias_y;
    out->bias_z_mg = s->imu_calibration_bias_z;
    robot_state_unlock();
}

static void calibration_finish_locked(RobotState *s, unsigned status, unsigned reason)
{
    s->imu_calibrating = 0U;
    s->imu_calibration_status = status;
    s->imu_calibration_reason = reason;
    s->imu_calibration_retained = status != BUDDY4_CAL_SUCCEEDED && imu.calibrated;
    s->imu_calibration_bias_x = imu.monitor.accel_bias_x_mg;
    s->imu_calibration_bias_y = imu.monitor.accel_bias_y_mg;
    s->imu_calibration_bias_z = imu.monitor.accel_bias_z_mg;
}

/* Invalidate current measurements and clear active hump integration.
 * Completed hump results (last/maximum height, counts) are kept. */
static void imu_invalidate_measurements(void)
{
    imu_monitor_abort_hump(&imu.monitor, HUMP_REASON_SENSOR_GAP);
    imu.monitor.hump_state = IMU_HUMP_IDLE;
    imu.monitor.initialized = false;
    snapshot.hump_result = imu.monitor.hump_result;
    snapshot.hump_active = snapshot.height_valid = 0U;
    snapshot.current_height_mm = snapshot.current_peak_height_mm = 0;
    snapshot.state = 0U;
}

/* Section 6.4 ERROR for an IMU fault (initialization, calibration or
 * persistent read failure). IMU_VALID and IMU_CALIBRATED are cleared, so the
 * unchanged Safety Monitoring stops or blocks the robot. The sensor handle is
 * closed; while idle in ERROR there is no sensor I/O, retry or console output.
 * Recovery needs the operator's dashboard Calibrate request (or a board
 * restart). Nothing here changes motors, is_running or the mission. */
static void imu_enter_fault(uint8_t error)
{
    imu_invalidate_measurements();
    snapshot.flags = (uint8_t)((snapshot.flags & (IMU_OVERRUN | IMU_HEIGHT_EXPERIMENTAL)) | error);
    imu_fault = error;
    if (imu.sensor.initialized) lsm303dlhc_close(&imu.sensor);
    robot_state_lock();
    /* buddy4_calibration_request_locked() reads imu.calibrated under this mutex. */
    imu.calibrated = false;
    imu.initialized = false;
    calibration_runtime_ready = true; /* accept a recovery request */
    RobotState *s = robot_state_get();
    /* Only the startup calibration has no recorded result (IDLE); a runtime
     * FAILED or CANCELED result is kept as reported. */
    if ((error & IMU_CAL_ERROR) && s->imu_calibration_status == BUDDY4_CAL_IDLE)
        calibration_finish_locked(s, BUDDY4_CAL_FAILED,
            imu.startup_cal_reason ? imu.startup_cal_reason : BUDDY4_CAL_REASON_NOT_READY);
    /* The retained bit reports the outcome of the last calibration request.
     * A failed calibration discards the previous calibration, so it is
     * cleared; a later read or initialization fault leaves an earlier
     * request's reported outcome unchanged. */
    if (error & IMU_CAL_ERROR) s->imu_calibration_retained = 0U;
    robot_state_unlock();
}

/* Kernel/RTOS failure (event flag, cyclic handler or release wait): the
 * acquisition schedule itself is lost, so Buddy 4 cannot run a recovery.
 * The operator fixes the fault and intentionally restarts the board. This
 * also clears RAM-only history and runs initialization/calibration again.
 * No sensor I/O, motor command or console logging occurs in this hold loop. */
static _Noreturn void imu_latch_fault(uint8_t error)
{
    imu_invalidate_measurements();
    snapshot.flags = (snapshot.flags & (uint8_t)~IMU_VALID) | error;
    if (error & IMU_CAL_ERROR) snapshot.flags &= (uint8_t)~IMU_CALIBRATED;
    snapshot.fault_latched = 1U;
    robot_state_lock();
    calibration_runtime_ready = false;
    RobotState *s = robot_state_get();
    if ((error & IMU_CAL_ERROR) && s->imu_calibration_status != BUDDY4_CAL_FAILED)
        calibration_finish_locked(s, BUDDY4_CAL_FAILED,
            imu.startup_cal_reason ? imu.startup_cal_reason : BUDDY4_CAL_REASON_NOT_READY);
    s->imu_calibrating = 0U;
    robot_state_unlock();
    if (imu.sensor.initialized) lsm303dlhc_close(&imu.sensor);
    for (;;) {
        (void)robot_shared_publish_imu(&snapshot);
        (void)tk_dly_tsk(1000);
    }
}

/* Exactly one candidate read per acquisition release. No extra sleeping, I/O
 * under a shared mutex, flash access, or processing of candidate data as valid
 * orientation occurs here. Caller publishes an invalid IMU snapshot this cycle. */
static bool calibration_cycle(uint32_t now)
{
    robot_state_lock();
    RobotState *s = robot_state_get();
    bool active = s->imu_calibrating;
    if (!active)
    {
        robot_state_unlock();
        return false;
    }
    if (!calibration_safe(s, now))
    {
        calibration_finish_locked(s, BUDDY4_CAL_CANCELED, BUDDY4_CAL_REASON_UNSAFE);
        robot_state_unlock();
        return true;
    }
    if (s->imu_calibration_status == BUDDY4_CAL_QUEUED)
    {
        imu_accel_calibration_begin(&candidate);
        calibration_started_ms = now;
        s->imu_calibration_status = BUDDY4_CAL_ACQUIRING;
    }
    if ((uint32_t)(now - calibration_started_ms) > 5000U)
    {
        calibration_finish_locked(s, BUDDY4_CAL_FAILED, BUDDY4_CAL_REASON_TIMEOUT);
        robot_state_unlock();
        return true;
    }
    uint16_t sequence = s->imu_calibration_sequence;
    robot_state_unlock();

    uint8_t reason;
    bool collected = buddy4_calibration_collect(&imu, &candidate, &reason);
    robot_state_lock();
    s = robot_state_get();
    if (!s->imu_calibrating || s->imu_calibration_sequence != sequence ||
        !calibration_safe(s, (uint32_t)(buddy4_time_us() / 1000U)))
    {
        calibration_finish_locked(s, BUDDY4_CAL_CANCELED, BUDDY4_CAL_REASON_UNSAFE);
    }
    else if (!collected)
    {
        calibration_finish_locked(s, BUDDY4_CAL_FAILED, reason);
    }
    else if ((uint32_t)((uint32_t)(buddy4_time_us() / 1000U) - calibration_started_ms) > 5000U)
    {
        calibration_finish_locked(s, BUDDY4_CAL_FAILED, BUDDY4_CAL_REASON_TIMEOUT);
    }
    else
    {
        s->imu_calibration_progress = candidate.sample_count;
        if (candidate.sample_count == BUDDY4_CALIBRATION_SAMPLES)
        {
            bool committed = buddy4_calibration_commit(&imu, &candidate);
            calibration_finish_locked(s, committed ? BUDDY4_CAL_SUCCEEDED : BUDDY4_CAL_FAILED,
                                      committed ? BUDDY4_CAL_REASON_NONE
                                                : BUDDY4_CAL_REASON_SPREAD);
        }
    }
    robot_state_unlock();
    return true;
}

/* One ERROR-state cycle. Without a pending dashboard Calibrate request it only
 * reads the request state under the mutex: no sensor I/O and no automatic
 * retry. A request first re-initializes and verifies the LSM303DLHC once
 * (identity check and configuration in lsm303dlhc_init(), I2C outside the
 * mutex). buddy4_init() is not used: it would also reset the monitor,
 * configuration, odometry trackers and completed hump results. The existing
 * calibration_cycle() then collects one sample per release with unchanged
 * criteria. Every failure returns to idle ERROR, ready for another request;
 * there is no attempt limit. Returns true only after a successful calibration. */
static bool imu_fault_cycle(uint32_t now)
{
    if (!imu.initialized)
    {
        robot_state_lock();
        const RobotState *s = robot_state_get();
        bool queued = s->imu_calibrating && s->imu_calibration_status == BUDDY4_CAL_QUEUED;
        uint16_t sequence = s->imu_calibration_sequence;
        robot_state_unlock();
        if (!queued)
        {
            return false;
        }
        bool opened = lsm303dlhc_init(&imu.sensor, BUDDY4_I2C_DEVICE_NAME);
        robot_state_lock();
        imu.initialized = opened;
        RobotState *w = robot_state_get();
        if (!opened && w->imu_calibrating && w->imu_calibration_sequence == sequence)
        {
            calibration_finish_locked(w, BUDDY4_CAL_FAILED, BUDDY4_CAL_REASON_READ);
        }
        robot_state_unlock();
        if (!opened)
        {
            imu_enter_fault(IMU_INIT_ERROR);
        }
        return false; /* calibration starts at the next release */
    }
    if (!calibration_cycle(now))
    {
        imu_enter_fault(imu_fault); /* request no longer active: close the sensor */
        return false;
    }
    Buddy4CalibrationStatus cal;
    buddy4_calibration_read(&cal);
    if (cal.status == BUDDY4_CAL_SUCCEEDED)
    {
        imu_fault = 0U;
        return true;
    }
    if (cal.status == BUDDY4_CAL_FAILED)
    {
        imu_enter_fault(IMU_CAL_ERROR);
    }
    else if (cal.status == BUDDY4_CAL_CANCELED)
    {
        imu_enter_fault(imu_fault);
    }
    return false;
}
uint64_t buddy4_time_us(void)
{
#ifdef BUDDY4_HOST_TEST
    extern uint64_t buddy4_test_time_us(void);
    return buddy4_test_time_us();
#else
    uint32_t a, b, lo;
    do
    {
        a = TIMER_HI;
        lo = TIMER_LO;
        b = TIMER_HI;
    } while (a != b);
    return ((uint64_t)a << 32U) | lo;
#endif
}
static uint32_t bounded_u32(uint64_t value)
{
    return value > UINT32_MAX ? UINT32_MAX : (uint32_t)value;
}
static void imu_release_handler(void *exinf)
{
    (void)exinf;

    uint32_t version = atomic_load(&imu_release_version);

    /* Odd version means the timestamp is being updated. */
    atomic_store(&imu_release_version, version + 1U);
    atomic_store(&imu_release_stamp, (uint32_t)buddy4_time_us());
    atomic_store(&imu_release_version, version + 2U);

    (void)tk_set_flg(imu_release_flag, 1U);
}

static bool imu_start_releases(void)
{
    T_CFLG flag = {0};
    T_CCYC cycle = {0};

    atomic_store(&imu_release_version, 0U);
    atomic_store(&imu_release_stamp, 0U);
    imu_consumed_version = 0U;

    imu_release_flag = tk_cre_flg(&flag);
    if (imu_release_flag < E_OK)
        return false;

    cycle.cycatr = TA_HLNG | TA_STA;

#if TK_SUPPORT_SMP
    /* Current app_main assigns Buddy 4 to processor 2. */
    cycle.cycatr |= TA_ASSPRC;
    cycle.assprc = 2U;
#endif

    cycle.cychdr = (FP)imu_release_handler;
    cycle.cyctim = IMU_PERIOD_MS;
    cycle.cycphs = IMU_PERIOD_MS;

    if (tk_cre_cyc(&cycle) < E_OK) {
        (void)tk_del_flg(imu_release_flag);
        return false;
    }

    return true;
}

static ER imu_wait_release(uint64_t *release_us, uint32_t *skipped)
{
    for (;;) {
        UINT pattern;

        ER error = tk_wai_flg(
            imu_release_flag,
            1U,
            TWF_ORW | TWF_CLR,
            &pattern,
            TMO_FEVR);

        if (error < E_OK)
            return error;

        uint32_t before, after, stamp;

        /* Read a consistent release version and timestamp. */
        do {
            before = atomic_load(&imu_release_version);
            stamp = atomic_load(&imu_release_stamp);
            after = atomic_load(&imu_release_version);
        } while ((before & 1U) || before != after);

        if (after == imu_consumed_version)
            continue;

        *skipped =
            (uint32_t)(after - imu_consumed_version) / 2U - 1U;

        imu_consumed_version = after;

        uint64_t now = buddy4_time_us();

        /*
         * Modular subtraction handles the 32-bit microsecond wrap.
         * A pending release must be consumed within one wrap
         * (approximately 71 minutes).
         */
        *release_us = now - (uint32_t)((uint32_t)now - stamp);

        return E_OK;
    }
}

bool buddy4_startup_ready(void)
{
    buddy4_snapshot_t s;
    uint8_t mask;
    return robot_shared_read_imu(buddy4_time_us(), &s, &mask) &&
           (s.flags & (IMU_CALIBRATED | IMU_VALID)) == (IMU_CALIBRATED | IMU_VALID);
}
void buddy4_task(INT stacd, void *exinf)
{
    uint64_t release_us;
    struct
    {
        unsigned int healthy : 2;
        unsigned int previous_impact : 1;
        unsigned int gap : 1;
        unsigned int overrun : 1;
        unsigned int failed_reads : 4; /* 0..10; independent of healthy recovery. */
    } history = {0};
    (void)stacd;
    (void)exinf;
    robot_state_lock();
    calibration_runtime_ready = false;
    RobotState *calibration_state = robot_state_get();
    calibration_state->imu_calibrating = 0U;
    calibration_state->imu_calibration_status = BUDDY4_CAL_IDLE;
    calibration_state->imu_calibration_progress = 0U;
    calibration_state->imu_calibration_reason = BUDDY4_CAL_REASON_NONE;
    calibration_state->imu_calibration_retained = 0U;
    calibration_state->imu_calibration_sequence = 0U;
    robot_state_unlock();
    memset(&snapshot, 0, sizeof(snapshot));
    snapshot.height_source = 1U;
    snapshot.flags = IMU_HEIGHT_EXPERIMENTAL;
    (void)robot_shared_publish_imu(&snapshot);
    uint8_t startup_error = 0U;
    if (!buddy4_init(&imu))
        startup_error = IMU_INIT_ERROR;
    else if (!buddy4_calibrate_stationary(&imu, BUDDY4_CALIBRATION_SAMPLES, IMU_PERIOD_MS))
        startup_error = IMU_CAL_ERROR;
    if (!startup_error)
    {
        robot_state_lock();
        calibration_runtime_ready = true;
        calibration_state = robot_state_get();
        calibration_state->imu_calibration_progress = BUDDY4_CALIBRATION_SAMPLES;
        calibration_finish_locked(calibration_state, BUDDY4_CAL_SUCCEEDED, BUDDY4_CAL_REASON_NONE);
        robot_state_unlock();
        snapshot.flags = IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL;
    }
    if (!imu_start_releases()) imu_latch_fault((uint8_t)(IMU_INIT_ERROR | startup_error));
    /* A startup failure waits in ERROR for a dashboard recovery request. */
    if (startup_error) imu_enter_fault(startup_error);
    for (;;)
    {
        uint64_t start, finish, elapsed, late;
        const buddy4_report_t *r;
        uint32_t skipped;
        /* Only a fresh, valid report may advertise an active crossing. */
        snapshot.hump_active = 0U;
        if (imu_wait_release(&release_us, &skipped) < E_OK) {
            imu_latch_fault(IMU_INIT_ERROR);
        }
        snapshot.deadline_misses = bounded_u32((uint64_t)snapshot.deadline_misses + skipped);
        if (skipped) history.overrun = true;
        start = buddy4_time_us();
        late = start > release_us ? start - release_us : 0U;
        if (late > snapshot.max_release_lateness_us)
        {
            snapshot.max_release_lateness_us = bounded_u32(late);
        }
        snapshot.flags = imu_fault ? (uint8_t)(IMU_HEIGHT_EXPERIMENTAL | imu_fault)
                                   : (uint8_t)(IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL);
        if (history.overrun)
        {
            snapshot.flags |= IMU_OVERRUN;
        }
        history.overrun = false;
        if (!imu_fault && (history.gap ||
            (snapshot.sequence != 0U && start - snapshot.timestamp_us > IMU_STALE_US)))
        {
            /* Retain calibration and historical hump totals, discard the
             * incomplete sequence and stale velocity BEFORE new processing. */
            imu_monitor_abort_hump(&imu.monitor, HUMP_REASON_SENSOR_GAP);
            imu.monitor.hump_completed = 0;
            snapshot.state &= 63U;
            snapshot.hump_result = imu.monitor.hump_result;
            imu.monitor.initialized = false;
            imu.monitor.hump_state = IMU_HUMP_IDLE;
            imu.monitor.hump_sequence_active = false;
            imu.monitor.hump_descent_seen = false;
            imu.monitor.vertical_velocity_um_s = 0;
            imu.monitor.current_hump_height_um = 0;
            imu.monitor.peak_hump_height_um = 0;
            imu.monitor.collision_hold_until_us = 0;
            history.healthy = 0;
            history.previous_impact = false;
            history.gap = false;

            snapshot.height_valid = 0U;
        }
        /* Console detail only: which estimate a result came from. */
        uint32_t result_before = imu.monitor.hump_result.sequence;
        bool roll_led_before = imu.monitor.terrain_rise_axis_roll;
        if (imu_fault)
        {
            if (imu_fault_cycle((uint32_t)(start / 1000U)))
            {
                /* Recovered: as after a runtime calibration, IMU_VALID needs
                 * three new normal samples. Motors stay stopped and a stopped
                 * mission stays stopped until the operator starts it again. */
                history.healthy = 0U;
                history.previous_impact = false;
                history.gap = true;
                history.failed_reads = 0U;
                snapshot.flags = (uint8_t)((snapshot.flags & IMU_OVERRUN) | IMU_CALIBRATED |
                                           IMU_HEIGHT_EXPERIMENTAL);
            }
            snapshot.height_valid = 0U;
        }
        else if (calibration_cycle((uint32_t)(start / 1000U)))
        {
            /* A valid previous bias is retained while candidate readings are
             * evaluated, but old orientation is never advertised as current.
             * Three new normal samples must recover IMU_VALID after a result. */
            history.healthy = 0U;
            history.previous_impact = false;
            history.gap = true;
            snapshot.height_valid = 0U;
            Buddy4CalibrationStatus cal;
            buddy4_calibration_read(&cal);
            if (cal.status == BUDDY4_CAL_FAILED) imu_enter_fault(IMU_CAL_ERROR);
        }
        else if (!buddy4_update(&imu))
        {
            imu_monitor_abort_hump(&imu.monitor, HUMP_REASON_SENSOR_GAP);
            imu.monitor.hump_completed = 0;
            snapshot.hump_result = imu.monitor.hump_result;
            snapshot.state &= 63U;
            snapshot.current_height_mm = 0;
            snapshot.current_peak_height_mm = 0;
            snapshot.flags |= IMU_READ_ERROR;
            snapshot.read_errors++;
            history.healthy = 0;
            history.gap = true;
            snapshot.height_valid = 0U;
            if (++history.failed_reads >= IMU_READ_FAILURE_LIMIT)
                imu_enter_fault(IMU_READ_ERROR);
        }
        else
        {
            history.failed_reads = 0U;
            r = buddy4_get_report(&imu);
            if (history.healthy < IMU_RECOVERY_SAMPLES)
            {
                history.healthy++;
            }
            if (history.healthy >= IMU_RECOVERY_SAMPLES)
            {
                snapshot.flags |= IMU_VALID;
            }
            snapshot.timestamp_us = r->timestamp_us;
            snapshot.sequence++;
            if (snapshot.sequence == 0U)
            {
                snapshot.sequence = 1U;
            }
            snapshot.pitch_cd = r->pitch_cd;
            snapshot.roll_cd = r->roll_cd;
            snapshot.heading_cd = r->heading_cd;
            snapshot.turn_ddps = r->turn_ddps;
            snapshot.acceleration_mg = r->acceleration_mg;
            snapshot.current_height_mm = r->current_height_mm;
            snapshot.last_height_mm = r->last_height_mm;
            snapshot.maximum_height_mm = r->maximum_height_mm;
            snapshot.completed_humps = r->completed_hump_count;
            /* Bit 5 is the shared stop/start-block indication read by
             * safety_task: pickup OR overturn (or not yet confirmed upright).
             * impact_count below still counts pickups only. */
            snapshot.state =
                (uint8_t)((unsigned)r->hump_state | ((unsigned)r->motion_event << 2U) |
                          ((r->collision_detected || r->overturn_active) ? 32U : 0U) |
                          (r->hump_completed ? 64U : 0U));
            snapshot.hump_result = r->hump_result;
            snapshot.hump_active = r->hump_active && (snapshot.flags & IMU_VALID);
            snapshot.height_valid = r->height_valid && (snapshot.flags & IMU_VALID);
            snapshot.last_height_valid = r->last_height_valid;
            snapshot.maximum_height_valid = r->maximum_height_valid;
            snapshot.current_peak_height_mm = r->current_peak_height_mm;

            if (r->collision_detected && !history.previous_impact)
            {
                snapshot.impact_count++;
            }
            history.previous_impact = r->collision_detected;
            if (imu.monitor.hump_result.sequence != result_before)
            {
                uint32_t sequence = imu.monitor.hump_result.sequence;
                /* A roll-led completion's height is KINc's. Its result was
                 * finalised by this update for exactly this sequence. */
                const imu_kinc_result_t *kinc = &imu.monitor.kinc.last;
                bool roll_result = roll_led_before && kinc->sequence == sequence;
                if (imu.monitor.hump_result.kind == HUMP_RESULT_COMPLETED)
                    atomic_store(&result_height_detail,
                                 height_detail(roll_led_before ? HEIGHT_METHOD_ROLL
                                                               : HEIGHT_METHOD_PITCH,
                                               0U, roll_result ? (unsigned)abs(kinc->peak_cd) : 0U,
                                               sequence));
                /* Inside buddy4_update() the monitor reports SENSOR_GAP only
                 * for an invalid encoder/odometry path. IMU read failures and
                 * stale IMU data are aborted by this task outside that call. */
                else if (imu.monitor.hump_result.reason == HUMP_REASON_SENSOR_GAP)
                    atomic_store(&result_height_detail,
                                 height_detail(HEIGHT_METHOD_NONE, HEIGHT_DETAIL_ENCODER, 0U,
                                               sequence));
                /* Once per completed roll-led crossing. */
                if (imu.monitor.hump_result.kind == HUMP_RESULT_COMPLETED && roll_result)
                    kinc_publish(kinc);
            }
        }
        atomic_store(&live_height_detail,
                     imu.monitor.hump_sequence_active
                         ? height_detail(imu.monitor.terrain_rise_axis_roll ? HEIGHT_METHOD_ROLL
                                                                            : HEIGHT_METHOD_PITCH,
                                         0U, (unsigned)abs(imu.monitor.kinc.peak_cd), 0U)
                         : 0U);
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
        atomic_store(&encoder_discontinuities, imu.test_encoder_tracker.discontinuities);
#else
        atomic_store(&encoder_discontinuities, imu.odometry_tracker.discontinuities);
#endif
        /* Measure through the protected publication. Metrics appear in the
         * following report, keeping the second copy out of the critical path. */
        (void)robot_shared_publish_imu(&snapshot);
        finish = buddy4_time_us();
        elapsed = finish - start;
        if (elapsed > snapshot.max_execution_us)
        {
            snapshot.max_execution_us = bounded_u32(elapsed);
        }
        if (finish - release_us > IMU_PERIOD_US) {
            snapshot.deadline_misses = bounded_u32((uint64_t)snapshot.deadline_misses + 1U);
            history.overrun = true;
        }
        /* No console or networking in the acquisition task. */
    }
}
static void imu_print_decimal(
    const char *label,
    int value,
    unsigned scale,
    unsigned decimals)
{
    unsigned mag = (unsigned)(value < 0 ? -value : value);

    tm_printf(
        (UB *)"%s=%s%u.",
        label,
        value < 0 ? "-" : "",
        mag / scale);

    if (decimals == 2U)
        tm_printf((UB *)"%02u", mag % scale);
    else if (decimals == 3U)
        tm_printf((UB *)"%03u", mag % scale);
    else
        tm_printf((UB *)"%u", mag % scale);
}

/* KINc console detail: runs only when a roll-led result arrives. */
static void kinc_print_deg(int cd)
{
    unsigned mag = (unsigned)(cd < 0 ? -cd : cd);
    tm_printf((UB *)"%s%u.%02u deg", cd < 0 ? "-" : "+", mag / 100U, mag % 100U);
}
static void kinc_print_mm(int um)
{
    unsigned hundredths = ((unsigned)(um < 0 ? -um : um) + 5U) / 10U;
    tm_printf((UB *)"%s%u.%02u mm", um < 0 ? "-" : "", hundredths / 100U, hundredths % 100U);
}
static const char *kinc_unavailable_reason(unsigned status)
{
    switch (status) {
    case IMU_KINC_DISABLED: return "IMU height not set or outside 10..300 mm";
    case IMU_KINC_INVALID_GAP: return "sample gap during crossing";
    case IMU_KINC_INVALID_RANGE: return "outside roll-height limits or no wheel spacing";
    case IMU_KINC_NOT_TRACKED: return "IMU height changed during crossing";
    case IMU_KINC_INVALID_SIGN: return "peak on the side opposite the entry";
    default: return "no result";
    }
}
static void kinc_print_result(const buddy4_snapshot_t *snapshot)
{
    uint32_t sequence = snapshot->hump_result.sequence;
    imu_kinc_result_t k;
    if (!kinc_read(&k) || k.sequence != sequence) {
        tm_printf((UB *)"  KINc detail: unavailable for this result\n");
        return;
    }
    tm_printf((UB *)"  KINc #%u: ", (unsigned)sequence);
    if (k.status != IMU_KINC_DISABLED && k.status != IMU_KINC_NOT_TRACKED) {
        tm_printf((UB *)"peak=");
        kinc_print_deg(k.peak_cd);
        tm_printf((UB *)" (entry %s) -> ", k.entry_sign < 0 ? "-" : k.entry_sign > 0 ? "+" : "?");
    }
    if (k.status == IMU_KINC_VALID) {
        kinc_print_mm((int)k.height_um);
        tm_printf((UB *)" VALID");
    } else {
        tm_printf((UB *)"UNAVAILABLE (%s)", kinc_unavailable_reason(k.status));
    }
    tm_printf((UB *)" | IMU height=%u mm (approximate unless measured)\n",
              (unsigned)k.imu_height_mm);
    tm_printf((UB *)"  crossing: %u.%02u s, %u samples, max interval %u.%u ms",
              (unsigned)(k.duration_ms / 1000U), (unsigned)(k.duration_ms % 1000U / 10U),
              (unsigned)k.samples, (unsigned)(k.max_dt_us / 1000U),
              (unsigned)(k.max_dt_us % 1000U / 100U));
    if (k.status != IMU_KINC_DISABLED && k.status != IMU_KINC_NOT_TRACKED)
        tm_printf((UB *)" | KINc peak at +%u ms", (unsigned)k.peak_ms);
    /* Measured on target by the acquisition task (existing counters). */
    tm_printf((UB *)"\n  IMU task: max execution %u us of %u us period, deadline misses %u "
                    "(since boot)\n",
              (unsigned)snapshot->max_execution_us, (unsigned)IMU_PERIOD_US,
              (unsigned)snapshot->deadline_misses);
}

/* The IMU test image starts no telemetry task, so no dashboard request can
 * arrive there; a board restart is its only recovery. */
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
#define IMU_RECOVERY_ACTION "restart the board (this test image has no dashboard)"
#else
#define IMU_RECOVERY_ACTION "press Calibrate on the dashboard (or restart the board)"
#endif
void buddy4_diagnostics_task(INT stacd, void *exinf)
{
    uint32_t last_result_sequence = 0;
    uint32_t last_discontinuities = 0;
    int previous_calibration_status = -1;

    (void)stacd;
    (void)exinf;

    for (;;) {
        buddy4_snapshot_t s;
        uint8_t faults;

        if (robot_shared_read_imu(buddy4_time_us(), &s, &faults)) {
            /* A transient read error keeps IMU_CALIBRATED (status 3); the
             * recoverable ERROR causes (1, 2, 5) clear it. */
            int status =
                s.fault_latched ? 4 :
                (s.flags & IMU_CALIBRATED) ? 3 :
                (s.flags & IMU_INIT_ERROR) ? 1 :
                (s.flags & IMU_CAL_ERROR) ? 2 :
                (s.flags & IMU_READ_ERROR) ? 5 : 0;

            if (status != previous_calibration_status) {
                static const char *const messages[] = {
                    "[CALIBRATING] Keep the car flat and still...\n",
                    "[ERROR] Sensor initialization failed.\n",
                    "[ERROR] Calibration failed. Keep the car flat "
                    "and still.\n",
                    "\n[READY] Calibration complete. "
                    "You can start testing.\n",
                    "[ERROR LATCHED] IMU unavailable. Fix the fault, then "
                    "restart the board with the car flat and still.\n",
                    "[ERROR] Persistent sensor read failure.\n"
                };

                tm_printf((UB *)"%s", messages[status]);
                if (status != 0 && status != 3) {
                    Buddy4CalibrationStatus cal;
                    buddy4_calibration_read(&cal);
                    if (s.fault_latched)
                        tm_printf((UB *)"Cause: IMU release scheduling failure (kernel/RTOS)%s\n",
                            (s.flags & IMU_CAL_ERROR) ? " after a calibration failure" :
                            (s.flags & IMU_READ_ERROR) ? " after a persistent sensor read failure" : "");
                    else
                        tm_printf((UB *)"IMU invalid; the robot stops and cannot start. Fix the "
                                        "fault, place the car flat and still, then "
                                        IMU_RECOVERY_ACTION ".\n");
                    /* This task runs outside the 10 ms sensor acquisition path;
                     * details are diagnostic only. Request sequence 0 means no
                     * dashboard request yet, so the failure is the startup one. */
                    if (cal.sequence == 0U && status == 1)
                        tm_printf((UB *)"IMU initialization attempts: %u\n",
                                  (unsigned)imu.init_attempts);
                    if (cal.sequence == 0U && (s.flags & IMU_CAL_ERROR)) {
                        tm_printf((UB *)"Startup calibration: attempt=%u, accepted=%u/%u, reason=%u, "
                                        "rejected read=%u pose=%u spread=%u\n",
                            (unsigned)imu.startup_cal_attempts,
                            (unsigned)imu.startup_cal_accepted,
                            (unsigned)BUDDY4_CALIBRATION_SAMPLES,
                            (unsigned)imu.startup_cal_reason,
                            (unsigned)imu.startup_cal_rejected.read,
                            (unsigned)imu.startup_cal_rejected.pose,
                            (unsigned)imu.startup_cal_rejected.spread);
                        if (imu.startup_cal_reason == 3U)
                            tm_printf((UB *)"Rejected calibration sample (mg): x=%d y=%d z=%d\n",
                                (int)imu.startup_cal_ax_mg, (int)imu.startup_cal_ay_mg,
                                (int)imu.startup_cal_az_mg);
                    } else if (cal.sequence != 0U && (status == 1 || status == 2)) {
                        tm_printf((UB *)"Calibration request %u: status=%u, reason=%u, accepted=%u/%u\n",
                            (unsigned)cal.sequence, (unsigned)cal.status,
                            (unsigned)cal.reason, (unsigned)cal.progress,
                            (unsigned)BUDDY4_CALIBRATION_SAMPLES);
                    }
                    if (imu.sensor.last_failure_stage != LSM303_FAILURE_NONE)
                        tm_printf((UB *)"Sensor driver: stage=%u, I2C addr=%u reg=%u, kernel=%d, transfer=%d, ID=[%u,%u,%u]\n",
                            (unsigned)imu.sensor.last_failure_stage,
                            (unsigned)imu.sensor.last_i2c_address,
                            (unsigned)imu.sensor.last_register,
                            (int)imu.sensor.last_io_result,
                            (int)imu.sensor.last_transfer_size,
                            (unsigned)imu.sensor.identification[0],
                            (unsigned)imu.sensor.identification[1],
                            (unsigned)imu.sensor.identification[2]);
                } else if (status == 3 && imu.startup_cal_attempts > 1U) {
                    /* Startup passed, but only after rejected windows: evidence
                     * of a start-up disturbance (sequence 0 = no request yet). */
                    Buddy4CalibrationStatus cal;
                    buddy4_calibration_read(&cal);
                    if (cal.sequence == 0U)
                        tm_printf((UB *)"Startup calibration passed after %u rejected windows "
                                        "(read=%u pose=%u spread=%u)\n",
                            (unsigned)(imu.startup_cal_attempts - 1U),
                            (unsigned)imu.startup_cal_rejected.read,
                            (unsigned)imu.startup_cal_rejected.pose,
                            (unsigned)imu.startup_cal_rejected.spread);
                }
                previous_calibration_status = status;
            }

            if (s.hump_result.sequence != last_result_sequence) {
                uint32_t delta =
                    s.hump_result.sequence - last_result_sequence;

                if (delta > 1U) {
                    tm_printf(
                        (UB *)"%s: %u new results; showing latest only\n",
                        "TERRAIN", (unsigned)delta);
                }

                /* Detail is used only when it belongs to this result. */
                uint32_t detail = atomic_load(&result_height_detail);
                bool detail_ok = (detail >> 18U) == (s.hump_result.sequence & 0x3fffU);
                unsigned method = detail_ok ? (detail & 3U) : HEIGHT_METHOD_NONE;
                if (s.hump_result.kind == HUMP_RESULT_COMPLETED &&
                    s.last_height_valid) {
                    tm_printf(
                        (UB *)"%s COMPLETED: height=%u mm via %s "
                              "[experimental]\n",
                        "TERRAIN",
                        (unsigned)s.last_height_mm,
                        height_method_name(method));
                    if (method == HEIGHT_METHOD_ROLL) {
                        imu_print_decimal("KINc roll peak", (int)((detail >> 3U) & 0x7fffU), 100U, 2U);
                        tm_printf((UB *)" deg above baseline | wheel spacing=%u mm (provisional)\n",
                                  (unsigned)imu.config.roll_track_width_mm);
                        kinc_print_result(&s);
                    }
                } else if (s.hump_result.kind == HUMP_RESULT_COMPLETED) {
                    tm_printf(
                        (UB *)"%s COMPLETED: height unavailable (%s)\n",
                        "TERRAIN",
                        method == HEIGHT_METHOD_ROLL ? "KINc roll estimate unavailable" :
                        method == HEIGHT_METHOD_PITCH ? "pitch + encoder found no positive rise" :
                        "estimate unconfirmed");
                    if (method == HEIGHT_METHOD_ROLL)
                        kinc_print_result(&s);
                } else if (s.hump_result.kind == HUMP_RESULT_INCOMPLETE) {
                    const char *why = imu_hump_reason_name(s.hump_result.reason);
                    if (s.hump_result.reason == HUMP_REASON_SENSOR_GAP)
                        why = detail_ok && (detail & HEIGHT_DETAIL_ENCODER)
                            ? "encoder path invalid (odometry discontinuity, bad edge or stale)"
                            : "IMU sensor read failure or stale IMU data";
                    tm_printf(
                        (UB *)"%s INCOMPLETE: %s\n",
                        "TERRAIN",
                        why);
                }

                last_result_sequence = s.hump_result.sequence;
            }

            if (s.fault_latched || !(s.flags & IMU_CALIBRATED)) {
                (void)tk_dly_tsk(500);
                continue;
            }

            tm_printf((UB *)"incomplete humps=%u\n",
                      (unsigned)s.hump_result.incomplete_count);

            bool valid =
                (s.flags & IMU_VALID) && !(s.flags & IMU_STALE);

            tm_printf(
                (UB *)"\n--- IMU sample %u ---\n",
                (unsigned)s.sequence);

            if (valid) {
                imu_print_decimal("pitch", s.pitch_cd, 100U, 2U);
                tm_printf((UB *)" deg | ");

                imu_print_decimal("roll", s.roll_cd, 100U, 2U);
                tm_printf((UB *)" deg | ");

                imu_print_decimal("heading", s.heading_cd, 100U, 2U);
                tm_printf((UB *)" deg\n");

                imu_print_decimal("turn", s.turn_ddps, 10U, 1U);
                tm_printf((UB *)" deg/s | ");

                imu_print_decimal("acc", s.acceleration_mg, 1000U, 3U);

                tm_printf(
                    (UB *)" g\nstate=%s | event=%s | hump=%s\n",
                    imu_hump_state_name(
                        (imu_hump_state_t)(s.state & 3U)),
                    imu_motion_event_name(
                        (imu_motion_event_t)((s.state >> 2U) & 7U)),
                    s.hump_active ? "active" : "inactive");

                if (!s.hump_active) {
                    tm_printf((UB *)"height: no active crossing\n");
                } else {
                    uint32_t live = atomic_load(&live_height_detail);
                    unsigned live_method = live & 3U;
                    tm_printf((UB *)"height method: %s [experimental]",
                              height_method_name(live_method));
                    if (live_method == HEIGHT_METHOD_ROLL) {
                        imu_print_decimal(" | KINc roll peak", (int)((live >> 3U) & 0x7fffU), 100U, 2U);
                        tm_printf((UB *)" deg");
                    }
                    tm_printf((UB *)"\n");
                    if (s.height_valid) {
                        tm_printf(
                            (UB *)"current=%d mm | current peak=%u mm\n",
                            (int)s.current_height_mm,
                            (unsigned)s.current_peak_height_mm);
                    } else {
                        tm_printf(
                            (UB *)"current height unavailable "
                                  "(%s estimate invalid)\n",
                            height_method_name(live_method));
                    }
                }

                if (s.last_height_valid)
                    tm_printf(
                        (UB *)"last=%u mm\n",
                        (unsigned)s.last_height_mm);
                else
                    tm_printf((UB *)"last height unavailable\n");

                if (s.maximum_height_valid)
                    tm_printf(
                        (UB *)"max completed=%u mm\n",
                        (unsigned)s.maximum_height_mm);
                else
                    tm_printf((UB *)"max completed unavailable\n");
            } else {
                tm_printf(
                    (UB *)"Readings unavailable: %s\n",
                    (s.flags & IMU_STALE)
                        ? "stale or no samples yet"
                        : "invalid");
            }

            /* Buddy 4's own encoder-path check, independent of hump state:
             * any invalid odometry sample cancels a pending/active crossing. */
            uint32_t discontinuities = atomic_load(&encoder_discontinuities);
            if (discontinuities == last_discontinuities)
                tm_printf((UB *)"encoder path: OK\n");
            else
                tm_printf((UB *)"encoder path: INVALID (%u invalid samples since last report)\n",
                          (unsigned)(discontinuities - last_discontinuities));
            last_discontinuities = discontinuities;

            tm_printf(
                (UB *)"sensor=%s | calibrated=%s | timing=%s\n",
                (faults & FAULT_IMU_FAIL)
                    ? "FAULT"
                    : (valid ? "OK" : "WAITING"),
                (s.flags & IMU_CALIBRATED) ? "yes" : "no",
                (s.flags & IMU_OVERRUN) ? "OVERRUN" : "OK");

            if (s.flags & IMU_INIT_ERROR)
                tm_printf((UB *)"Fault: sensor initialization failed\n");

            if (s.flags & IMU_READ_ERROR)
                tm_printf((UB *)"Fault: sensor read failed\n");

            if (s.flags & IMU_CAL_ERROR)
                tm_printf(
                    (UB *)"Fault: calibration failed; "
                          "keep car level and still\n");

            tm_printf(
                (UB *)"totals: pickup_triggers=%u | %s=%u | "
                      "read errors=%u\n",
                (unsigned)s.impact_count,
                "crossings",
                (unsigned)s.completed_humps,
                (unsigned)s.read_errors);

            tm_printf(
                (UB *)"timing: max execution=%u us | "
                      "max lateness=%u us | missed releases=%u\n",
                (unsigned)s.max_execution_us,
                (unsigned)s.max_release_lateness_us,
                (unsigned)s.deadline_misses);
        }

        (void)tk_dly_tsk(500);
    }
}
