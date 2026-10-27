#include "buddy4_runtime.h"
#include "buddy4_utk.h"
#include "terrain_height.h"
#include "robot_state.h"

#include <string.h>
#include <tm/tmonitor.h>
#define TIMER_HI (*(volatile const uint32_t *)0x40054024U)
#define TIMER_LO (*(volatile const uint32_t *)0x40054028U)
static buddy4_t imu;
static buddy4_snapshot_t snapshot;
static TerrainHeight geometric_height;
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
        if (!buddy4_update(&imu))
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
