#include "buddy4_runtime.h"
#include "buddy4_utk.h"
#include "robot_state.h"
#include "robot_time.h"
#include "terrain_height.h"

#include <string.h>
#include <tm/tmonitor.h>
#define TIMER_HI (*(volatile const uint32_t *)0x40054024U)
#define TIMER_LO (*(volatile const uint32_t *)0x40054028U)
static buddy4_t imu;
static buddy4_snapshot_t snapshot;
static TerrainHeight geometric_height;
static imu_accel_calibration_t candidate;
static uint32_t calibration_started_ms;
static bool calibration_runtime_ready; /* RobotState mutex protected */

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
static void sleep_until(uint64_t deadline)
{
    uint64_t now = buddy4_time_us();
    if (deadline > now)
    {
        (void)tk_dly_tsk((RELTIM)((deadline - now + 999U) / 1000U));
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
    uint64_t next;
    struct
    {
        unsigned int healthy : 2;
        unsigned int previous_impact : 1;
        unsigned int gap : 1;
        unsigned int overrun : 1;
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
    terrain_height_init(&geometric_height);
    snapshot.flags = IMU_HEIGHT_EXPERIMENTAL;
    for (;;)
    {
        snapshot.flags = IMU_HEIGHT_EXPERIMENTAL;
        (void)robot_shared_publish_imu(&snapshot);
        if (!buddy4_init(&imu))
        {
            snapshot.flags |= IMU_INIT_ERROR;
        }
        else if (!buddy4_calibrate_stationary(&imu, BUDDY4_CALIBRATION_SAMPLES, IMU_PERIOD_MS))
        {
            snapshot.flags |= IMU_CAL_ERROR;
            lsm303dlhc_close(&imu.sensor);
        }
        else
        {
            break;
        }
        (void)robot_shared_publish_imu(&snapshot);
        (void)tk_dly_tsk(1000); /* retry while startup motion gate remains closed */
    }
    robot_state_lock();
    calibration_runtime_ready = true;
    calibration_state = robot_state_get();
    calibration_state->imu_calibration_progress = BUDDY4_CALIBRATION_SAMPLES;
    calibration_finish_locked(calibration_state, BUDDY4_CAL_SUCCEEDED, BUDDY4_CAL_REASON_NONE);
    robot_state_unlock();
    snapshot.flags = IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL;
    next = buddy4_time_us();
    for (;;)
    {
        uint64_t start, finish, elapsed, late;
        const buddy4_report_t *r;
        sleep_until(next);
        start = buddy4_time_us();
        late = start > next ? start - next : 0U;
        if (late > snapshot.max_release_lateness_us)
        {
            snapshot.max_release_lateness_us = bounded_u32(late);
        }
        snapshot.flags = IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL;
        if (history.overrun)
        {
            snapshot.flags |= IMU_OVERRUN;
        }
        history.overrun = false;
        if (history.gap ||
            (snapshot.sequence != 0U && start - snapshot.timestamp_us > IMU_STALE_US))
        {
            /* Retain calibration and historical hump totals, discard the
             * incomplete sequence and stale velocity BEFORE new processing. */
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
            terrain_height_invalidate(&geometric_height);
            snapshot.height_valid = 0U;
        }
        if (calibration_cycle((uint32_t)(start / 1000U)))
        {
            /* A valid previous bias is retained while candidate readings are
             * evaluated, but old orientation is never advertised as current.
             * Three new normal samples must recover IMU_VALID after a result. */
            history.healthy = 0U;
            history.previous_impact = false;
            history.gap = true;
            snapshot.height_valid = 0U;
        }
        else if (!buddy4_update(&imu))
        {
            snapshot.flags |= IMU_READ_ERROR;
            snapshot.read_errors++;
            history.healthy = 0;
            history.gap = true;
            snapshot.height_valid = 0U;
        }
        else
        {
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
            snapshot.state =
                (uint8_t)((unsigned)r->hump_state | ((unsigned)r->motion_event << 2U) |
                          (r->collision_detected ? 32U : 0U) | (r->hump_completed ? 64U : 0U));
#ifndef BUDDY4_HOST_TEST
            /* Consume a coherent processed odometry snapshot, not raw encoder
             * or motor hardware. No I/O occurs under the state mutex. */
            robot_state_lock();
            const RobotState *motion = robot_state_get();
            int32_t distance_mm =
                (int32_t)(((int64_t)motion->left_distance_mm + motion->right_distance_mm) / 2);
            uint64_t odometry_us = motion->odometry_timestamp_us;
            bool encoder_valid = motion->encoder_valid;
            robot_state_unlock();
            terrain_height_fuse(&geometric_height, r->timestamp_us, buddy4_time_us(), odometry_us,
                                distance_mm, r->pitch_cd, r->hump_state, encoder_valid);
            snapshot.height_source = 1U;
            snapshot.height_valid = geometric_height.valid && (snapshot.flags & IMU_VALID);
            snapshot.current_height_mm = geometric_height.height_um / 1000;
            snapshot.last_height_mm = geometric_height.last_height_mm;
            snapshot.maximum_height_mm = geometric_height.maximum_height_mm;
            snapshot.completed_humps = geometric_height.completed_count;
            snapshot.state = (snapshot.state & 63U) | (geometric_height.completed ? 64U : 0U);
            if (geometric_height.incomplete && !r->collision_detected)
            {
                snapshot.state = (snapshot.state & 0x63U) | (IMU_EVENT_HUMP_INCOMPLETE << 2U);
                geometric_height.incomplete = 0U; /* one publication, not a permanent override */
            }
#endif
            if (r->collision_detected && !history.previous_impact)
            {
                snapshot.impact_count++;
            }
            history.previous_impact = r->collision_detected;
        }
        /* Measure through the protected publication. Metrics appear in the
         * following report, keeping the second copy out of the critical path. */
        (void)robot_shared_publish_imu(&snapshot);
        finish = buddy4_time_us();
        elapsed = finish - start;
        if (elapsed > snapshot.max_execution_us)
        {
            snapshot.max_execution_us = bounded_u32(elapsed);
        }
        next += IMU_PERIOD_US;
        if (finish > next)
        {
            uint64_t missed = (finish - next) / IMU_PERIOD_US + 1U;
            snapshot.deadline_misses = bounded_u32((uint64_t)snapshot.deadline_misses + missed);
            history.overrun = true;
            next += missed * IMU_PERIOD_US;
        }
        /* No console or networking in the acquisition task. */
    }
}
static void imu_print_decimal(const char *label, int value, unsigned scale, unsigned decimals)
{
    unsigned mag = (unsigned)(value < 0 ? -value : value);
    tm_printf((UB *)"%s=%s%u.", label, value < 0 ? "-" : "", mag / scale);
    if (decimals == 2U)
    {
        tm_printf((UB *)"%02u", mag % scale);
    }
    else if (decimals == 3U)
    {
        tm_printf((UB *)"%03u", mag % scale);
    }
    else
    {
        tm_printf((UB *)"%u", mag % scale);
    }
}
void buddy4_diagnostics_task(INT stacd, void *exinf)
{
    (void)stacd;
    (void)exinf;
    for (;;)
    {
        buddy4_snapshot_t s;
        uint8_t faults;
        if (robot_shared_read_imu(buddy4_time_us(), &s, &faults))
        {
            bool valid = (s.flags & IMU_VALID) && !(s.flags & IMU_STALE);
            tm_printf((UB *)"\n--- IMU sample %u ---\n", (unsigned)s.sequence);
            if (valid)
            {
                imu_print_decimal("pitch", s.pitch_cd, 100U, 2U);
                tm_printf((UB *)" deg | ");
                imu_print_decimal("roll", s.roll_cd, 100U, 2U);
                tm_printf((UB *)" deg | ");
                imu_print_decimal("heading", s.heading_cd, 100U, 2U);
                tm_printf((UB *)" deg\n");
                imu_print_decimal("turn", s.turn_ddps, 10U, 1U);
                tm_printf((UB *)" deg/s | ");
                imu_print_decimal("acc", s.acceleration_mg, 1000U, 3U);
                tm_printf((UB *)" g\nstate=%s | event=%s\n",
                          imu_hump_state_name((imu_hump_state_t)(s.state & 3U)),
                          imu_motion_event_name((imu_motion_event_t)((s.state >> 2U) & 7U)));
                tm_printf((UB *)"height [experimental]: current=%d mm | last=%d mm | max=%d mm\n",
                          (int)s.current_height_mm, (int)s.last_height_mm,
                          (int)s.maximum_height_mm);
            }
            else
            {
                tm_printf((UB *)"Readings unavailable: %s\n",
                          (s.flags & IMU_STALE) ? "stale or no samples yet" : "invalid");
            }
            tm_printf((UB *)"sensor=%s | calibrated=%s | timing=%s\n",
                      (faults & FAULT_IMU_FAIL) ? "FAULT" : (valid ? "OK" : "WAITING"),
                      (s.flags & IMU_CALIBRATED) ? "yes" : "no",
                      (s.flags & IMU_OVERRUN) ? "OVERRUN" : "OK");
            if (s.flags & IMU_INIT_ERROR)
            {
                tm_printf((UB *)"Fault: sensor initialization failed\n");
            }
            if (s.flags & IMU_READ_ERROR)
            {
                tm_printf((UB *)"Fault: sensor read failed\n");
            }
            if (s.flags & IMU_CAL_ERROR)
            {
                tm_printf((UB *)"Fault: calibration failed; keep car level and still\n");
            }
            tm_printf((UB *)"totals: impacts=%u | completed humps=%u | read errors=%u\n",
                      (unsigned)s.impact_count, (unsigned)s.completed_humps,
                      (unsigned)s.read_errors);
            tm_printf(
                (UB *)"timing: max execution=%u us | max lateness=%u us | missed releases=%u\n",
                (unsigned)s.max_execution_us, (unsigned)s.max_release_lateness_us,
                (unsigned)s.deadline_misses);
        }
        (void)tk_dly_tsk(500);
    }
}
