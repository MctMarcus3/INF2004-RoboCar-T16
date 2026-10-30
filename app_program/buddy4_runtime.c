#include "buddy4_runtime.h"
#include "buddy4_utk.h"
#include <stdatomic.h>

#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
#include "buddy4_hump_candidate.h"
/* Diagnostic-only shadow detector. The legacy monitor and wire snapshot
 * stay unchanged. This flag is enabled only in the IMU-only build. */
static buddy4_t imu;
static b4_hump_candidate_t candidate_detector;
static b4_hump_candidate_config_t candidate_config;
static b4_cross_tracker_t crossing_tracker;
static b4_cross_config_t crossing_config;
static _Atomic uint32_t crossing_event_version;
static _Atomic uint32_t crossing_event_sequence;
static _Atomic uint32_t crossing_travel_count;
static _Atomic uint32_t crossing_uncertain_count;
static _Atomic uint32_t crossing_timeout_count;
static _Atomic uint32_t crossing_phase;
static _Atomic uint32_t crossing_last_outcome;
static _Atomic uint32_t crossing_last_reason;
static _Atomic int32_t crossing_last_forward_mm;
static _Atomic uint32_t crossing_last_duration_ms;
static _Atomic uint32_t crossing_last_rises;
static _Atomic uint32_t crossing_last_gaps;
static _Atomic uint32_t crossing_last_recoveries;
static _Atomic uint32_t crossing_reverse_aborts;
static _Atomic uint32_t candidate_left_bad_edges;
static _Atomic uint32_t candidate_right_bad_edges;
static _Atomic int32_t crossing_last_peak_pitch_cd;
static _Atomic int32_t crossing_last_peak_roll_cd;
static _Atomic uint32_t candidate_travel_count;
static _Atomic uint32_t candidate_tilt_count;
static _Atomic uint32_t candidate_timeout_count;
static _Atomic uint32_t candidate_phase;
static _Atomic uint32_t candidate_path_usable;
static _Atomic uint32_t candidate_offset_rearms;
static _Atomic int32_t candidate_baseline_pitch_cd;
static _Atomic int32_t candidate_baseline_roll_cd;
static _Atomic uint32_t candidate_sample_left_count;
static _Atomic uint32_t candidate_sample_right_count;
static _Atomic uint32_t candidate_sample_valid;
static _Atomic uint32_t candidate_sample_discontinuities;
static _Atomic uint32_t candidate_event_version; /* Odd while publishing. */
static _Atomic uint32_t candidate_episode_sequence;
static _Atomic uint32_t candidate_last_outcome;
static _Atomic uint32_t candidate_last_path_reason;
static _Atomic int32_t candidate_last_forward_mm;
static _Atomic uint32_t candidate_last_duration_ms;
static _Atomic int32_t candidate_last_peak_pitch_cd;
static _Atomic int32_t candidate_last_peak_roll_cd;

static void candidate_publish_diagnostics(void)
{
    atomic_store(&candidate_travel_count, candidate_detector.completed_candidates);
    atomic_store(&candidate_tilt_count, candidate_detector.tilt_only_candidates);
    atomic_store(&candidate_timeout_count, candidate_detector.timed_out_candidates);
    atomic_store(&candidate_phase, (uint32_t)candidate_detector.phase);
    atomic_store(&candidate_path_usable, candidate_detector.path_usable ? 1U : 0U);
    atomic_store(&candidate_offset_rearms, candidate_detector.offset_rearms);
    atomic_store(&candidate_baseline_pitch_cd, candidate_detector.baseline_pitch_cd);
    atomic_store(&candidate_baseline_roll_cd, candidate_detector.baseline_roll_cd);
    atomic_store(&candidate_sample_left_count, imu.candidate_sample_odometry.left_count);
    atomic_store(&candidate_sample_right_count, imu.candidate_sample_odometry.right_count);
    atomic_store(&candidate_sample_valid, imu.candidate_sample_odometry.valid ? 1U : 0U);
    atomic_store(&candidate_sample_discontinuities,
                 imu.candidate_sample_odometry.discontinuities);
#if !defined(BUDDY4_HOST_TEST)
    atomic_store(&candidate_left_bad_edges, imu.test_encoder_tracker.left_invalid);
    atomic_store(&candidate_right_bad_edges, imu.test_encoder_tracker.right_invalid);
#endif
    atomic_store(&crossing_reverse_aborts, crossing_tracker.reverse_aborts);
    atomic_store(&crossing_travel_count, crossing_tracker.travel_candidates);
    atomic_store(&crossing_uncertain_count, crossing_tracker.unconfirmed_candidates);
    atomic_store(&crossing_timeout_count, crossing_tracker.timeouts);
    atomic_store(&crossing_phase, (uint32_t)crossing_tracker.phase);
    if (crossing_tracker.outcome != B4_CROSS_NONE ||
        crossing_tracker.event_sequence != atomic_load(&crossing_event_sequence)) {
        uint32_t cv = atomic_load(&crossing_event_version);
        atomic_store(&crossing_event_version, cv + 1U);
        int64_t mm = crossing_tracker.last_forward_um / INT64_C(1000);
        uint64_t ms = crossing_tracker.last_duration_us / UINT64_C(1000);
        atomic_store(&crossing_last_outcome, (uint32_t)crossing_tracker.last_outcome);
        atomic_store(&crossing_last_reason, (uint32_t)crossing_tracker.last_path_reason);
        atomic_store(&crossing_last_forward_mm,
                     mm > INT32_MAX ? INT32_MAX : mm < INT32_MIN ? INT32_MIN : (int32_t)mm);
        atomic_store(&crossing_last_duration_ms,
                     ms > UINT32_MAX ? UINT32_MAX : (uint32_t)ms);
        atomic_store(&crossing_last_rises, crossing_tracker.last_tilt_rises);
        atomic_store(&crossing_last_gaps, crossing_tracker.last_gap_intervals);
        atomic_store(&crossing_last_recoveries, crossing_tracker.last_recoveries);
        atomic_store(&crossing_last_peak_pitch_cd, crossing_tracker.last_peak_pitch_cd);
        atomic_store(&crossing_last_peak_roll_cd, crossing_tracker.last_peak_roll_cd);
        atomic_store(&crossing_event_sequence, crossing_tracker.event_sequence);
        atomic_store(&crossing_event_version, cv + 2U);
    }
    /* Publish a coherent completed-episode snapshot. Also clear a latched
     * result if the detector is reinitialized after a scheduling gap. */
    if (candidate_detector.outcome != B4_HUMP_NO_RESULT ||
        candidate_detector.episode_sequence !=
            atomic_load(&candidate_episode_sequence)) {
        uint32_t v = atomic_load(&candidate_event_version);
        atomic_store(&candidate_event_version, v + 1U);
        int64_t mm = candidate_detector.last_forward_um / INT64_C(1000);
        atomic_store(&candidate_last_outcome, (uint32_t)candidate_detector.last_outcome);
        atomic_store(&candidate_last_path_reason,
                     (uint32_t)candidate_detector.last_path_reason);
        atomic_store(&candidate_last_forward_mm,
                     mm > INT32_MAX ? INT32_MAX : mm < INT32_MIN ? INT32_MIN : (int32_t)mm);
        atomic_store(&candidate_last_duration_ms,
                     (candidate_detector.last_duration_us / UINT64_C(1000) > UINT32_MAX ?
                      UINT32_MAX : (uint32_t)(candidate_detector.last_duration_us / UINT64_C(1000))));
        atomic_store(&candidate_last_peak_pitch_cd,
                     candidate_detector.last_peak_abs_pitch_cd);
        atomic_store(&candidate_last_peak_roll_cd,
                     candidate_detector.last_peak_abs_roll_cd);
        atomic_store(&candidate_episode_sequence,
                     candidate_detector.episode_sequence);
        atomic_store(&candidate_event_version, v + 2U);
    }
}

typedef struct {
    uint32_t episode, outcome, reason, duration_ms;
    int32_t forward_mm, peak_pitch_cd, peak_roll_cd;
} candidate_event_view_t;

static candidate_event_view_t candidate_read_event(void)
{
    candidate_event_view_t v;
    uint32_t a, b;
    do {
        a = atomic_load(&candidate_event_version);
        if (a & 1U) continue;
        v.episode = atomic_load(&candidate_episode_sequence);
        v.outcome = atomic_load(&candidate_last_outcome);
        v.reason = atomic_load(&candidate_last_path_reason);
        v.forward_mm = atomic_load(&candidate_last_forward_mm);
        v.duration_ms = atomic_load(&candidate_last_duration_ms);
        v.peak_pitch_cd = atomic_load(&candidate_last_peak_pitch_cd);
        v.peak_roll_cd = atomic_load(&candidate_last_peak_roll_cd);
        b = atomic_load(&candidate_event_version);
    } while ((a & 1U) || a != b);
    return v;
}

typedef struct {
    uint32_t sequence, outcome, reason, duration_ms, rises, gaps, recoveries;
    int32_t forward_mm, peak_pitch_cd, peak_roll_cd;
} crossing_event_view_t;

static crossing_event_view_t crossing_read_event(void)
{
    crossing_event_view_t v;
    uint32_t a, b;
    do {
        a = atomic_load(&crossing_event_version);
        if (a & 1U) continue;
        v.sequence = atomic_load(&crossing_event_sequence);
        v.outcome = atomic_load(&crossing_last_outcome);
        v.reason = atomic_load(&crossing_last_reason);
        v.forward_mm = atomic_load(&crossing_last_forward_mm);
        v.duration_ms = atomic_load(&crossing_last_duration_ms);
        v.rises = atomic_load(&crossing_last_rises);
        v.gaps = atomic_load(&crossing_last_gaps);
        v.recoveries = atomic_load(&crossing_last_recoveries);
        v.peak_pitch_cd = atomic_load(&crossing_last_peak_pitch_cd);
        v.peak_roll_cd = atomic_load(&crossing_last_peak_roll_cd);
        b = atomic_load(&crossing_event_version);
    } while ((a & 1U) || a != b);
    return v;
}

static const char *crossing_outcome_name(uint32_t outcome)
{
    switch (outcome) {
    case B4_CROSS_TRAVEL_CANDIDATE: return "travel-candidate";
    case B4_CROSS_UNCONFIRMED: return "unconfirmed";
    case B4_CROSS_TIMEOUT: return "timeout";
    default: return "unknown";
    }
}

static const char *candidate_outcome_name(uint32_t outcome)
{
    switch (outcome) {
    case B4_HUMP_TILT_ONLY: return "tilt-only";
    case B4_HUMP_TRAVERSAL_CANDIDATE: return "travel-supported";
    case B4_HUMP_TIMEOUT: return "timeout";
    default: return "unknown";
    }
}

static const char *candidate_path_reason_name(uint32_t reason)
{
    switch (reason) {
    case B4_HUMP_PATH_NONE: return "none";
    case B4_HUMP_PATH_NO_ODOMETRY: return "missing-or-stale-encoder";
    case B4_HUMP_PATH_DISCONTINUITY: return "encoder-discontinuity";
    case B4_HUMP_PATH_TIMESTAMP: return "encoder-timestamp-gap";
    case B4_HUMP_PATH_SCALE_CHANGE: return "encoder-scale-changed";
    case B4_HUMP_PATH_IMPLAUSIBLE_DELTA: return "encoder-speed-outlier";
    case B4_HUMP_PATH_TOO_LITTLE_TRAVEL: return "insufficient-forward-travel";
    case B4_HUMP_PATH_REPOSITIONING: return "reverse-repositioning";
    default: return "unknown";
    }
}

static const char *candidate_phase_name(uint32_t phase)
{
    switch (phase) {
    case B4_HUMP_WAIT_LEVEL: return "WAIT_LEVEL";
    case B4_HUMP_READY: return "READY";
    case B4_HUMP_CANDIDATE: return "TILT_ACTIVE";
    case B4_HUMP_SETTLING: return "SETTLING";
    default: return "UNKNOWN";
    }
}
#endif
#include <string.h>
#include <tm/tmonitor.h>

#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
#define B4_HUMP_PRINT_LABEL "LEGACY pitch-only HUMP"
#define B4_HUMP_COUNT_LABEL "legacy completed humps"
#else
#define B4_HUMP_PRINT_LABEL "HUMP"
#define B4_HUMP_COUNT_LABEL "completed humps"
#endif

#define TIMER_HI (*(volatile const uint32_t *)0x40054024U)
#define TIMER_LO (*(volatile const uint32_t *)0x40054028U)

#if !defined(ROBOT_BUDDY4_IMU_TEST) || !ROBOT_BUDDY4_IMU_TEST
static buddy4_t imu;
#endif
static buddy4_snapshot_t snapshot;

/* One pending event combines releases instead of queuing old readings. */
static ID imu_release_flag;
static _Atomic uint32_t imu_release_version;
static _Atomic uint32_t imu_release_stamp;
static uint32_t imu_consumed_version;

uint64_t buddy4_time_us(void)
{
#ifdef BUDDY4_HOST_TEST
    extern uint64_t buddy4_test_time_us(void);
    return buddy4_test_time_us();
#else
    uint32_t a, b, lo;

    do {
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
           (s.flags & (IMU_CALIBRATED | IMU_VALID)) ==
               (IMU_CALIBRATED | IMU_VALID);
}

void buddy4_task(INT stacd, void *exinf)
{
    uint64_t release_us;

    struct {
        unsigned int healthy : 2;
        unsigned int previous_impact : 1;
        unsigned int gap : 1;
        unsigned int overrun : 1;
    } history = {0};

    (void)stacd;
    (void)exinf;

    memset(&snapshot, 0, sizeof(snapshot));
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
    b4_hump_candidate_init(&candidate_detector);
    candidate_config = b4_hump_candidate_default_config();
    b4_cross_init(&crossing_tracker);
    crossing_config = b4_cross_default_config();
    candidate_publish_diagnostics();
#endif
    snapshot.flags = IMU_HEIGHT_EXPERIMENTAL;
    snapshot.height_source = 1U;

    /* Initialize and calibrate before starting periodic acquisition. */
    for (;;) {
        snapshot.flags = IMU_HEIGHT_EXPERIMENTAL;
        snapshot.height_source = 1U;

        (void)robot_shared_publish_imu(&snapshot);

        if (!buddy4_init(&imu)) {
            snapshot.flags |= IMU_INIT_ERROR;
        } else if (!buddy4_calibrate_stationary(
                       &imu,
                       BUDDY4_CALIBRATION_SAMPLES,
                       IMU_PERIOD_MS)) {
            snapshot.flags |= IMU_CAL_ERROR;
            lsm303dlhc_close(&imu.sensor);
        } else {
            break;
        }

        (void)robot_shared_publish_imu(&snapshot);

        /* Retry while the startup motion gate remains closed. */
        (void)tk_dly_tsk(1000);
    }

    snapshot.flags = IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL;

    while (!imu_start_releases()) {
        snapshot.flags =
            IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL | IMU_INIT_ERROR;

        (void)robot_shared_publish_imu(&snapshot);
        (void)tk_dly_tsk(1000);
    }

    for (;;) {
        uint64_t start, finish, elapsed, late;
        uint32_t skipped;
        const buddy4_report_t *r;

        if (imu_wait_release(&release_us, &skipped) < E_OK) {
            snapshot.flags =
                IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL | IMU_INIT_ERROR;

            (void)robot_shared_publish_imu(&snapshot);

            history.gap = true;
            (void)tk_dly_tsk(1000);
            continue;
        }

        snapshot.deadline_misses = bounded_u32(
            (uint64_t)snapshot.deadline_misses + skipped);

        if (skipped)
            history.overrun = true;

        start = buddy4_time_us();
        late = start > release_us ? start - release_us : 0U;

        if (late > snapshot.max_release_lateness_us)
            snapshot.max_release_lateness_us = bounded_u32(late);

        snapshot.flags = IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL;

        if (history.overrun)
            snapshot.flags |= IMU_OVERRUN;

        history.overrun = false;

        if (history.gap ||
            (snapshot.sequence != 0U &&
             start - snapshot.timestamp_us > IMU_STALE_US)) {
            /*
             * Retain calibration and historical hump totals.
             * Discard the incomplete sequence and stale velocity
             * before processing new data.
             */
            imu_monitor_abort_hump(
                &imu.monitor,
                HUMP_REASON_SENSOR_GAP);

            imu.monitor.hump_completed = false;
            imu.monitor.initialized = false;
            imu.monitor.hump_state = IMU_HUMP_IDLE;
            imu.monitor.hump_sequence_active = false;
            imu.monitor.hump_descent_seen = false;
            imu.monitor.vertical_velocity_um_s = 0;
            imu.monitor.current_hump_height_um = 0;
            imu.monitor.peak_hump_height_um = 0;
            imu.monitor.collision_hold_until_us = 0;

#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
            /* Drop a partial tilt episode across a sensor/scheduling gap. */
            b4_hump_candidate_init(&candidate_detector);
            b4_cross_init(&crossing_tracker);
            candidate_publish_diagnostics();
#endif
            history.healthy = 0;
            history.previous_impact = false;
            history.gap = false;
        }

        if (!buddy4_update(&imu)) {
            /* Never repeat an old completion pulse on a read fault. */
            snapshot.state &= 63U;

            imu_monitor_abort_hump(
                &imu.monitor,
                HUMP_REASON_SENSOR_GAP);

            snapshot.hump_result = imu.monitor.hump_result;
            snapshot.height_valid = 0;
            snapshot.current_height_mm = 0;
            snapshot.current_peak_height_mm = 0;
            snapshot.flags |= IMU_READ_ERROR;
            snapshot.read_errors++;

            history.healthy = 0;
            history.gap = true;
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
            b4_hump_candidate_step(&candidate_detector, &candidate_config,
                                   0, 0, start, false, NULL);
            b4_cross_step(&crossing_tracker, &crossing_config,
                          0, 0, 0, 0, start, false, NULL);
            candidate_publish_diagnostics();
#endif
        } else {
            r = buddy4_get_report(&imu);

            if (history.healthy < IMU_RECOVERY_SAMPLES)
                history.healthy++;

            if (history.healthy >= IMU_RECOVERY_SAMPLES)
                snapshot.flags |= IMU_VALID;

            snapshot.timestamp_us = r->timestamp_us;
            snapshot.sequence++;

            if (snapshot.sequence == 0U)
                snapshot.sequence = 1U;

            snapshot.pitch_cd = r->pitch_cd;
            snapshot.roll_cd = r->roll_cd;
            snapshot.heading_cd = r->heading_cd;
            snapshot.turn_ddps = r->turn_ddps;
            snapshot.acceleration_mg = r->acceleration_mg;

#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
            /* Shadow observation only: never replace live shared fields,
             * legacy hump state, counters, or MQTT payload. */
            b4_hump_candidate_step(
                &candidate_detector, &candidate_config,
                r->pitch_cd, r->roll_cd, r->timestamp_us, true,
                &imu.candidate_sample_odometry);
            b4_cross_step(&crossing_tracker, &crossing_config,
                          r->pitch_cd, r->roll_cd,
                          candidate_detector.baseline_pitch_cd,
                          candidate_detector.baseline_roll_cd,
                          r->timestamp_us, true, &imu.candidate_sample_odometry);
            candidate_publish_diagnostics();
#endif

            snapshot.current_height_mm = r->current_height_mm;
            snapshot.last_height_mm = r->last_height_mm;
            snapshot.maximum_height_mm = r->maximum_height_mm;
            snapshot.completed_humps = r->completed_hump_count;

            snapshot.hump_result = r->hump_result;
            snapshot.height_valid = r->height_valid;
            snapshot.last_height_valid = r->last_height_valid;
            snapshot.maximum_height_valid = r->maximum_height_valid;
            snapshot.current_peak_height_mm = r->current_peak_height_mm;

            snapshot.state =
                (uint8_t)((unsigned)r->hump_state |
                          ((unsigned)r->motion_event << 2U) |
                          (r->collision_detected ? 32U : 0U) |
                          (r->hump_completed ? 64U : 0U));

            if (r->collision_detected && !history.previous_impact)
                snapshot.impact_count++;

            history.previous_impact = r->collision_detected;
        }

        /*
         * Measure through the protected publication.
         * Metrics appear in the following report.
         */
        (void)robot_shared_publish_imu(&snapshot);

        finish = buddy4_time_us();
        elapsed = finish - start;

        if (elapsed > snapshot.max_execution_us)
            snapshot.max_execution_us = bounded_u32(elapsed);

        if (finish - release_us > IMU_PERIOD_US) {
            snapshot.deadline_misses = bounded_u32(
                (uint64_t)snapshot.deadline_misses + 1U);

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

void buddy4_diagnostics_task(INT stacd, void *exinf)
{
    uint32_t last_result_sequence = 0;
#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
    uint32_t last_candidate_episode_sequence = 0;
    uint32_t last_crossing_sequence = 0;
#endif
    int previous_calibration_status = -1;

    (void)stacd;
    (void)exinf;

    for (;;) {
        buddy4_snapshot_t s;
        uint8_t faults;

        if (robot_shared_read_imu(buddy4_time_us(), &s, &faults)) {
            int status =
                (s.flags & IMU_CALIBRATED) ? 3 :
                (s.flags & IMU_INIT_ERROR) ? 1 :
                (s.flags & IMU_CAL_ERROR) ? 2 : 0;

            if (status != previous_calibration_status) {
                static const char *const messages[] = {
                    "[CALIBRATING] Keep the car flat and still...\n",
                    "[ERROR] Sensor initialization failed. Retrying...\n",
                    "[ERROR] Calibration failed. Keep the car flat "
                    "and still. Retrying...\n",
                    "\n[READY] Calibration complete. "
                    "You can start testing.\n"
                };

                tm_printf((UB *)"%s", messages[status]);
                previous_calibration_status = status;
            }

            if (!(s.flags & IMU_CALIBRATED)) {
                (void)tk_dly_tsk(500);
                continue;
            }

            if (s.hump_result.sequence != last_result_sequence) {
                uint32_t delta =
                    s.hump_result.sequence - last_result_sequence;

                if (delta > 1U) {
                    tm_printf(
                        (UB *)"%s: %u new results; showing latest only\n",
                        B4_HUMP_PRINT_LABEL, (unsigned)delta);
                }

                if (s.hump_result.kind == HUMP_RESULT_COMPLETED &&
                    s.last_height_valid) {
                    tm_printf(
                        (UB *)"%s COMPLETED: height=%u mm "
                              "[experimental]\n",
                        B4_HUMP_PRINT_LABEL,
                        (unsigned)s.last_height_mm);
                } else if (s.hump_result.kind == HUMP_RESULT_COMPLETED) {
                    tm_printf(
                        (UB *)"%s COMPLETED: height unavailable "
                              "(encoder path invalid)\n",
                        B4_HUMP_PRINT_LABEL);
                } else if (s.hump_result.kind == HUMP_RESULT_INCOMPLETE) {
                    tm_printf(
                        (UB *)"%s INCOMPLETE: %s\n",
                        B4_HUMP_PRINT_LABEL,
                        imu_hump_reason_name(s.hump_result.reason));
                }

                last_result_sequence = s.hump_result.sequence;
            }

#if defined(ROBOT_BUDDY4_IMU_TEST) && ROBOT_BUDDY4_IMU_TEST
            /* Print a latched outcome, not a transient 10 ms result pulse. */
            candidate_event_view_t event = candidate_read_event();
            if (event.episode < last_candidate_episode_sequence) {
                /* History intentionally resets when the IMU task recovers
                 * from a sample/scheduling gap. */
                tm_printf((UB *)"NEW shadow episode history reset after gap\n");
                last_candidate_episode_sequence = 0;
            }
            if (event.episode != last_candidate_episode_sequence) {
                uint32_t change = event.episode - last_candidate_episode_sequence;
                if (change > 1U)
                    tm_printf((UB *)"NEW shadow episodes: %u new; latest shown\n",
                              (unsigned)change);
                tm_printf((UB *)"NEW shadow result #%u: %s | reason=%s | "
                                "forward=%d mm | duration=%u ms | "
                                "peak pitch=%d cd | peak roll=%d cd\n",
                          (unsigned)event.episode,
                          candidate_outcome_name(event.outcome),
                          candidate_path_reason_name(event.reason),
                          (int)event.forward_mm,
                          (unsigned)event.duration_ms,
                          (int)event.peak_pitch_cd,
                          (int)event.peak_roll_cd);
                last_candidate_episode_sequence = event.episode;
            }
            crossing_event_view_t crossing = crossing_read_event();
            if (crossing.sequence < last_crossing_sequence) {
                tm_printf((UB *)"V6 crossing episode history reset after gap\n");
                last_crossing_sequence = 0;
            }
            if (crossing.sequence != last_crossing_sequence) {
                uint32_t change = crossing.sequence - last_crossing_sequence;
                if (change > 1U)
                    tm_printf((UB *)"V6 crossing episodes: %u new; latest shown\n",
                              (unsigned)change);
                tm_printf((UB *)"V6 crossing #%u: %s | reason=%s | "
                                "valid-net=%d mm | duration=%u ms | "
                                "tilt-rises=%u | encoder-gaps=%u | recovered=%u | "
                                "peak pitch=%d cd | peak roll=%d cd\n",
                          (unsigned)crossing.sequence,
                          crossing_outcome_name(crossing.outcome),
                          candidate_path_reason_name(crossing.reason),
                          (int)crossing.forward_mm, (unsigned)crossing.duration_ms,
                          (unsigned)crossing.rises, (unsigned)crossing.gaps,
                          (unsigned)crossing.recoveries,
                          (int)crossing.peak_pitch_cd,
                          (int)crossing.peak_roll_cd);
                last_crossing_sequence = crossing.sequence;
            }
            tm_printf((UB *)"V6 crossing [experimental]: phase=%s | "
                            "travel-candidates=%u | unconfirmed=%u | "
                            "timeouts=%u | reverse-aborts=%u\n",
                      atomic_load(&crossing_phase) == B4_CROSS_TRACKING ? "TRACKING" :
                      atomic_load(&crossing_phase) == B4_CROSS_REPOSITIONING ?
                      "REPOSITIONING" : "IDLE",
                      (unsigned)atomic_load(&crossing_travel_count),
                      (unsigned)atomic_load(&crossing_uncertain_count),
                      (unsigned)atomic_load(&crossing_timeout_count),
                      (unsigned)atomic_load(&crossing_reverse_aborts));
            tm_printf((UB *)"legacy pitch-only incomplete humps=%u\n",
                      (unsigned)s.hump_result.incomplete_count);
            tm_printf((UB *)"NEW one-wheel detector [experimental]: "
                            "phase=%s | raw-sample=%s | candidate-path=%s\n",
                      candidate_phase_name(atomic_load(&candidate_phase)),
                      atomic_load(&candidate_sample_valid) ? "valid" : "invalid",
                      atomic_load(&candidate_path_usable) ? "usable" : "unavailable");
            tm_printf((UB *)"NEW candidate totals: travel-supported=%u | "
                            "tilt-only=%u | timeouts=%u\n",
                      (unsigned)atomic_load(&candidate_travel_count),
                      (unsigned)atomic_load(&candidate_tilt_count),
                      (unsigned)atomic_load(&candidate_timeout_count));
            tm_printf((UB *)"NEW raw encoder snapshot: left=%u | right=%u | "
                            "valid=%u | discontinuities=%u | bad-left=%u | bad-right=%u\n",
                      (unsigned)atomic_load(&candidate_sample_left_count),
                      (unsigned)atomic_load(&candidate_sample_right_count),
                      (unsigned)atomic_load(&candidate_sample_valid),
                      (unsigned)atomic_load(&candidate_sample_discontinuities),
                      (unsigned)atomic_load(&candidate_left_bad_edges),
                      (unsigned)atomic_load(&candidate_right_bad_edges));
            tm_printf((UB *)"NEW reference: ");
            imu_print_decimal("pitch", atomic_load(&candidate_baseline_pitch_cd), 100U, 2U);
            tm_printf((UB *)" deg | ");
            imu_print_decimal("roll", atomic_load(&candidate_baseline_roll_cd), 100U, 2U);
            tm_printf((UB *)" deg | offset-rearms=%u\n",
                      (unsigned)atomic_load(&candidate_offset_rearms));
#else
            tm_printf((UB *)"incomplete humps=%u\n",
                      (unsigned)s.hump_result.incomplete_count);
#endif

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
                    (UB *)" g\nstate=%s | event=%s\n",
                    imu_hump_state_name(
                        (imu_hump_state_t)(s.state & 3U)),
                    imu_motion_event_name(
                        (imu_motion_event_t)((s.state >> 2U) & 7U)));

                tm_printf(
                    (UB *)"height method: pitch + encoder "
                          "[experimental]\n");

                if (s.height_valid) {
                    tm_printf(
                        (UB *)"current=%d mm | current peak=%u mm\n",
                        (int)s.current_height_mm,
                        (unsigned)s.current_peak_height_mm);
                } else {
                    tm_printf(
                        (UB *)"current height unavailable "
                              "(inactive or invalid encoder path)\n");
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
                (UB *)"totals: impacts=%u | %s=%u | "
                      "read errors=%u\n",
                (unsigned)s.impact_count,
                B4_HUMP_COUNT_LABEL,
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
