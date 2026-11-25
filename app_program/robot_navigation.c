#include "robot_navigation.h"
#include "navigation_logic.h"
#include "robot_state.h"
#include "robot_hardware.h"
#include "robot_shared.h"
#include "buddy4_runtime.h"
#include "barcode.h"
#include "line_sensor.h"
#include "ultrasonic.h"
#include "manual_test.h"
#include "robot_readiness.h"
#include "robot_scan.h"
#include "line_follow_test.h"
#include "offline_test.h"
#include <tm/tmonitor.h>
#if ROBOT_WIDTH_PROBE
#include "robot_diagnostics.h"
#endif
#include <stdlib.h>

static MotionRequest latest_request;
static bool pending_start_after_cal = false;
static bool cal_requested = false;
static uint32_t cal_trigger_ms = 0;

static void arm_mission_if_ready_locked(RobotState *s, const buddy4_snapshot_t *imu, uint32_t ms)
{
    RobotState ready_check = *s;
    if (!ready_check.range_valid || robot_sample_age_ms(ms, ready_check.range_timestamp_ms) > 300U)
    {
        ready_check.range_valid = 1;
        ready_check.front_distance_cm = 100U;
        ready_check.range_timestamp_ms = ms;
    }
    if (ready_check.line_state == LINE_LOST)
    {
        ready_check.line_state = LINE_RIGHT;
    }
    unsigned blockers = robot_start_blockers(&ready_check, imu, ms);
    unsigned ignored =
        ROBOT_MQTT_MANUAL_TEST ? 0U : BLOCK_ASSESSMENT | BLOCK_NETWORK | BLOCK_MOTION;
#if ROBOT_LINE_FOLLOW_TEST
    ignored = BLOCK_ASSESSMENT | BLOCK_NETWORK;
#endif
    if (!(blockers & ~ignored))
    {
#if ROBOT_LINE_FOLLOW_TEST
        (void)robot_line_test_start_locked(s, ms);
#elif ROBOT_MQTT_MANUAL_TEST
        robot_manual_enable_locked(s, ms);
#else
        ++s->control_epoch;
        s->is_running = 1;
        s->manual_override = 0;
        s->safety_stop = 0;
        s->motion_failed = 0;
        s->current_action = ACT_LINE_FOLLOW;
#endif
    }
}

void robot_motion_read(MotionRequest *out)
{
    robot_state_lock();
    *out = latest_request;
    robot_state_unlock();
}

void robot_ultrasonic_startup(void)
{
    /* The operator has confirmed this assembled robot's sonar wiring. Enable
     * acquisition on every boot without a USB confirmation round-trip. This
     * setting is not an electrical measurement and never arms the motors. */
    robot_hardware_confirm(ROBOT_ULTRASONIC_ENABLED != 0);
}

void robot_hardware_confirm(bool confirmed)
{
    confirmed = confirmed && (ROBOT_ULTRASONIC_ENABLED != 0);
    robot_state_lock();
    RobotState *s = robot_state_get();
    ++s->control_epoch;
    s->diagnostic_scan = 0;
    s->scan_status = confirmed ? SCAN_IDLE : SCAN_DISABLED;
    s->apparent_width_available = 0;
    s->ultrasonic_enabled = confirmed;
    ultrasonic_set_enabled(confirmed);
    s->range_valid = 0;
    s->profile_ready = 0;
    s->profile_valid = 0;
    if (!confirmed)
    {
        robot_manual_stop_locked(s, (uint32_t)(buddy4_time_us() / 1000U));
        s->is_running = 0;
        s->safety_stop = 1;
    }
    robot_state_unlock();
}

bool robot_ultrasonic_begin(uint32_t now_us)
{
    robot_state_lock();
    /* Recheck live acquisition enable, serialized with revocation. The driver
     * performs only bounded MMIO and the 12 us trigger pulse here; echo waiting
     * and all acquisition delays remain outside the shared mutex. */
    bool started = robot_state_get()->ultrasonic_enabled && ultrasonic_begin(now_us);
    robot_state_unlock();
    return started;
}

void robot_local_mission_stop(void)
{
    robot_state_lock();
    RobotState *s = robot_state_get();
    ++s->control_epoch;
    if (s->diagnostic_scan)
    {
        s->scan_status = SCAN_ABORTED;
    }
    s->diagnostic_scan = 0;
    s->is_running = 0;
    s->auto_scan_enabled = 0;
    s->auto_scan_state = AUTO_SCAN_OFF;
    robot_manual_stop_locked(s, (uint32_t)(buddy4_time_us() / 1000U));
    s->manual_override = 0;
    s->safety_stop = 1;
    s->current_action = ACT_STOP;
#if ROBOT_LINE_FOLLOW_TEST
    robot_line_test_stop_locked(s, OFFLINE_STOP_ACTION);
#endif
    pending_start_after_cal = false;
    cal_requested = false;
    robot_state_unlock();
}

void robot_local_mission_start(void)
{
    uint64_t now = buddy4_time_us();
    uint32_t ms = (uint32_t)(now / 1000U);
    buddy4_snapshot_t imu = {0};
    uint8_t faults = 0;
    bool imu_ok = robot_shared_read_imu(now, &imu, &faults) && (imu.flags & IMU_VALID);
    bool already_cal = imu_ok && (imu.flags & IMU_CALIBRATED) && !(imu.flags & 32U) &&
                       !(imu.state & (1U << 5));

    robot_state_lock();
    RobotState *s = robot_state_get();
    if (s->application_ready && !s->is_running)
    {
        if (already_cal)
        {
            /* Keep valid boot calibration instead of re-triggering on uneven tape */
            pending_start_after_cal = false;
            cal_requested = false;
            arm_mission_if_ready_locked(s, &imu, ms);
        }
        else if (!pending_start_after_cal)
        {
            /* Wait 250 ms for physical GP20 press vibration to settle before sampling */
            pending_start_after_cal = true;
            cal_requested = false;
            cal_trigger_ms = ms + 250U;
        }
    }
    robot_state_unlock();
}

void line_barcode_task(INT code, void *arg)
{
    (void)code;
    (void)arg;
    struct
    {
        unsigned int same : 2;
        unsigned int previous : 2;
        unsigned int stable : 2;
        unsigned int initialized : 1;
        unsigned int junction_ticks : 4;
    } history = {0};
    for (;;)
    {
        UB left, right;
        line_sensor_read(&left, &right);
        unsigned pair = (unsigned)left | ((unsigned)right << 1U);
        if (pair == history.previous)
        {
            if (history.same < 1U)
            {
                ++history.same;
            }
        }
        else
        {
            history.previous = pair;
            history.same = 0;
        }
        if (history.same >= 1U)
        {
            history.stable = pair;
            history.initialized = 1;
        }

        uint32_t now_ms = (uint32_t)(buddy4_time_us() / 1000U);
        static uint32_t last_barcode_ms = 0;

        robot_state_lock();
        RobotState *s = robot_state_get();
        bool can_accept_barcode = s->is_running &&
                                  (s->nav_state == NAV_FOLLOW || s->nav_state == NAV_RECOVERY);
        robot_state_unlock();

        barcode_set_confident(can_accept_barcode);

        char mark = 0;
        bool decoded = false;
        if (can_accept_barcode)
        {
            decoded = barcode_poll(&mark);
        }
        else
        {
            /* Discard edges captured while disarmed or during turns/scans/bypass
             * so stale hand-handling never decodes or corrupts the next barcode. */
            barcode_reset();
        }

        uint8_t decoded_id = ROBOT_BARCODE_NONE;
        robot_state_lock();
        s = robot_state_get();
        bool still_accepting = s->is_running &&
                               (s->nav_state == NAV_FOLLOW || s->nav_state == NAV_RECOVERY);
        if (decoded && (!still_accepting || (uint32_t)(now_ms - last_barcode_ms) < 600U))
        {
            decoded = false;
        }
        if (decoded)
        {
            last_barcode_ms = now_ms;
            decoded_id = robot_barcode_id(mark);
            s->last_barcode = decoded_id;
            ++s->barcode_sequence;
        }
        if (history.stable == 3U)
        {
            history.junction_ticks = 8U;
        }
        else if (history.junction_ticks)
        {
            --history.junction_ticks;
        }
        pair = history.stable;
        s->line_left = pair & 1U;
        s->line_right = (pair >> 1U) & 1U;
        s->line_state = !history.initialized     ? LINE_UNKNOWN
                        : history.junction_ticks ? LINE_JUNCTION
                        : pair == 0              ? LINE_LOST
                        : pair == 1              ? LINE_LEFT
                        : pair == 2              ? LINE_RIGHT
                                                 : LINE_ON_TRACK;
        s->barcode_dropped_edges = barcode_dropped_edges();
        s->line_timestamp_ms = now_ms;
        robot_state_unlock();

        if (decoded)
        {
            tm_printf((UB *)"[BARCODE] decoded='%c' id=%u\n", mark, (unsigned)decoded_id);
        }
        (void)tk_dly_tsk(5);
    }
}
static void button_init(unsigned pin)
{
    out_w(UINT32_C(0x40014000) + 8U * pin + 4U, 5U);
    out_w(UINT32_C(0x4001c000) + 4U + 4U * pin, 0x4aU);
    out_w(UINT32_C(0xd0000028), 1U << pin);
}

void safety_task(INT code, void *arg)
{
    (void)code;
    (void)arg;
    button_init(ROBOT_LOCAL_START_PIN);
    button_init(ROBOT_LOCAL_STOP_PIN);
    struct
    {
        unsigned int start_count : 3;
        unsigned int stop_count : 3;
        unsigned int start_held : 1;
        unsigned int stop_held : 1;
    } buttons = {0};
#if ROBOT_LINE_FOLLOW_TEST
    /* A button held during power-up must be released before it can start. */
    buttons.start_held = 1;
#endif
    for (;;)
    {
        uint32_t pins = in_w(UINT32_C(0xd0000004));
        if (!(pins & (1U << ROBOT_LOCAL_STOP_PIN)))
        {
            if (buttons.stop_count < 4U)
            {
                ++buttons.stop_count;
            }
        }
        else
        {
            buttons.stop_count = 0;
            buttons.stop_held = 0;
        }
        if (buttons.stop_count >= 4U && !buttons.stop_held)
        {
            robot_local_mission_stop();
            buttons.stop_held = 1;
        }
        if (!(pins & (1U << ROBOT_LOCAL_START_PIN)))
        {
            if (buttons.start_count < 4U)
            {
                ++buttons.start_count;
            }
        }
        else
        {
            buttons.start_count = 0;
            buttons.start_held = 0;
        }
        if (buttons.start_count >= 4U && !buttons.start_held && !buttons.stop_count)
        {
            robot_local_mission_start();
            buttons.start_held = 1;
        }
        uint64_t now = buddy4_time_us();
        uint32_t ms = (uint32_t)(now / 1000U);
        buddy4_snapshot_t imu;
        uint8_t faults;
        bool imu_ok = robot_shared_read_imu(now, &imu, &faults) && (imu.flags & IMU_VALID) &&
                      (imu.flags & IMU_CALIBRATED);
        bool valid = imu_ok && !(imu.state & (1U << 5));
        robot_state_lock();
        RobotState s = *robot_state_get();
        robot_state_unlock();
        if (pending_start_after_cal)
        {
            if (!cal_requested && (int32_t)(ms - cal_trigger_ms) >= 0)
            {
                robot_state_lock();
                RobotState *out = robot_state_get();
                if (!buddy4_calibration_request_locked(out, ms))
                {
                    ++out->imu_calibration_sequence;
                }
                robot_state_unlock();
                cal_requested = true;
                cal_trigger_ms = ms;
            }
            else if (cal_requested && !s.imu_calibrating &&
                     (uint32_t)(ms - cal_trigger_ms) >= 300U)
            {
                pending_start_after_cal = false;
                cal_requested = false;
                if (valid)
                {
                    robot_state_lock();
                    RobotState *out = robot_state_get();
                    arm_mission_if_ready_locked(out, &imu, ms);
                    robot_state_unlock();
                }
            }
        }
        bool scanning = s.nav_state == NAV_SCAN || s.nav_state == NAV_OBSTACLE_STOP ||
                        (s.nav_state == NAV_BYPASS && s.motor_stopped && s.scan_phase != 0);
#if ROBOT_LINE_FOLLOW_TEST
        (void)scanning;
        if (s.offline_phase == OFFLINE_RUN &&
            (!valid || !robot_line_test_permitted(&s, ms) ||
             robot_sample_age_ms(ms, s.motion_timestamp_ms) > 100U))
        {
            robot_state_lock();
            RobotState *out = robot_state_get();
            robot_line_test_stop_locked(out, robot_line_test_expired(ms) ? OFFLINE_STOP_TIME :
                                               !valid ? OFFLINE_STOP_IMU : OFFLINE_STOP_ACTION);
            robot_state_unlock();
        }
#else
        if (s.is_running && imu_ok && (imu.state & (1U << 5)))
        {
            robot_local_mission_stop();
            tm_printf((UB *)"[SAFETY] Pickup/overturn detected -> mission stopped\n");
        }
        (void)valid;
        (void)scanning;
#endif
        (void)tk_dly_tsk(10);
    }
}
bool robot_navigation_commit_locked(const RobotState *snapshot, const MotionRequest *request,
                                    uint32_t now)
{
    RobotState *shared = robot_state_get();
    shared->navigation_timestamp_ms = now;
    if (shared->control_epoch != snapshot->control_epoch || shared->manual_override ||
        shared->diagnostic_scan)
    {
        return false;
    }
    if (!snapshot->is_running)
    {
#if ROBOT_LINE_FOLLOW_TEST
        robot_line_test_stop_locked(shared, OFFLINE_STOP_ACTION);
#endif
        shared->is_running = 0;
    }
    if (snapshot->safety_stop)
    {
        shared->safety_stop = 1;
    }
    if (snapshot->nav_state == NAV_FAULT)
    {
        shared->auto_scan_enabled = 0;
        shared->auto_scan_state = AUTO_SCAN_OFF;
    }
    shared->nav_state = snapshot->nav_state;
    shared->current_action = snapshot->current_action;
    shared->width_probe_active = snapshot->width_probe_active;
    shared->bypass_active = snapshot->bypass_active;
    shared->bypass_state = snapshot->bypass_state;
    shared->bypass_reason = snapshot->bypass_reason;
    shared->width_probe_state = snapshot->width_probe_state;
    shared->width_probe_reason = snapshot->width_probe_reason;
    if (snapshot->scan_status == SCAN_ACQUIRING && snapshot->width_probe_active &&
        shared->scan_status != SCAN_ACQUIRING)
    {
        shared->scan_status = SCAN_ACQUIRING;
        shared->apparent_width_available = shared->width_valid = 0;
        shared->scan_started_ms = now;
    }
    if (snapshot->width_probe_result_seq != shared->width_probe_result_seq)
    {
        /* Width probe result (navigation_logic.c, NAV_SCAN). */
        shared->width_probe_result_seq = snapshot->width_probe_result_seq;
        shared->apparent_width_cm = snapshot->apparent_width_cm;
        shared->apparent_width_available = snapshot->apparent_width_available;
        shared->width_valid = snapshot->width_valid;
        shared->profile_valid = snapshot->profile_valid;
        shared->closest_distance_cm = snapshot->closest_distance_cm;
        shared->closest_angle_deg = snapshot->closest_angle_deg;
        shared->left_clearance_cm = snapshot->left_clearance_cm;
        shared->right_clearance_cm = snapshot->right_clearance_cm;
        shared->scan_status = snapshot->scan_status;
        /* Failed probe: its reason (1..11) rides in the otherwise unused ray
         * count, so the dashboard sees it even if the log items are lost. */
        shared->scan_valid_rays = snapshot->width_valid ? 0U : snapshot->width_probe_reason;
        shared->profile_ready = snapshot->width_valid; /* dashboard shows the result */
        shared->profile_timestamp_ms = now;
        uint32_t duration = now - shared->scan_started_ms;
        shared->scan_duration_ms = duration > 65535U ? 65535U : duration;
    }
    if (snapshot->scan_request_sequence != shared->scan_request_sequence)
    {
        shared->scan_request_sequence = snapshot->scan_request_sequence;
        shared->profile_ready = 0;
        shared->scan_targeted = snapshot->scan_targeted;
    }
    latest_request = *request;
    return true;
}

void navigation_task(INT code, void *arg)
{
    (void)code;
    (void)arg;
    NavigationCore core;
    navigation_core_init(&core);
#if ROBOT_WIDTH_PROBE
    uint8_t probe_log_seq = 0;
#endif
#if ROBOT_OBSTACLE_BYPASS
    uint8_t bypass_log_seq = 0;
#endif
    for (;;)
    {
        uint32_t now = (uint32_t)(buddy4_time_us() / 1000U);
        robot_state_lock();
        RobotState *manual = robot_state_get();
        if (manual->manual_override)
        {
            robot_manual_request_locked(manual, now, &latest_request);
            manual->navigation_timestamp_ms = now;
            robot_state_unlock();
            (void)tk_dly_tsk(20);
            continue;
        }
        RobotState s = *robot_state_get();
        RobotAction mapped =
            robot_actions_get_for_code(robot_barcode_char((uint8_t)s.last_barcode));
        robot_state_unlock();
#if ROBOT_WIDTH_PROBE
        {
            /* Compass heading for the width probe's turns. */
            buddy4_snapshot_t imu;
            uint8_t faults;
            bool ok = robot_shared_read_imu(buddy4_time_us(), &imu, &faults) && (imu.flags & IMU_VALID) &&
                      (imu.flags & IMU_CALIBRATED) && !(imu.state & (1U << 5)) && imu.heading_cd <= 35999U;
            s.sweep_imu_ok = ok;
            s.sweep_imu_heading_cd = ok ? (uint16_t)imu.heading_cd : 0U;
        }
#endif
        navigation_core_step(&core, &s, mapped, now);
#if ROBOT_WIDTH_PROBE
        WidthProbeLog probe_rec;
        /* One record per 20 ms tick: ten queued items at once overflowed the
         * diagnostics queue on the 19 Nov run and mixed two records. */
        if (width_probe_next_log(&core.probe, &probe_log_seq, &probe_rec))
        {
            /* Human-readable probe log on the USB console (docs/WIDTH_PROBE.md). */
            const WidthProbeLog *l = &probe_rec;
            if (l->kind == 1U)
                tm_printf((UB *)"[WIDTH] measure side=%d y_mm=%d range_mm=%d expect_mm=%d off_face=%d heading_ddeg=%d\n",
                          (int)l->side, (int)l->y_mm, (int)l->range_mm, (int)l->expect_mm, (int)l->off_face,
                          (int)l->extra_mm);
            else if (l->kind == 4U)
                tm_printf((UB *)"[WIDTH] odometry true_per_1000_encoder=%d sonar_travel_mm=%d encoder_travel_mm=%d used=%d\n",
                          (int)l->y_mm, (int)l->range_mm, (int)l->expect_mm, (int)l->extra_mm);
            else if (l->kind == 2U)
                tm_printf((UB *)"[WIDTH] DONE width_mm=%d raw_span_mm=%d edge0_mm=%d edge1_mm=%d\n",
                          (int)l->range_mm, (int)l->y_mm, (int)l->expect_mm, (int)l->extra_mm);
            else if (l->kind == 6U)
                tm_printf((UB *)"[WIDTH] edge side=%d raw_mm=%d face_range_mm=%d spill_mm=%d edge_mm=%d\n",
                          (int)l->side, (int)l->y_mm, (int)l->range_mm, (int)l->expect_mm, (int)l->extra_mm);
            else if (l->kind == 7U && l->off_face)
                tm_printf((UB *)"[WIDTH] tape_reject reason=%d a_mm=%d b_mm=%d motion=%d sensor=%d\n",
                          (int)l->y_mm, (int)l->range_mm, (int)l->expect_mm, (int)l->extra_mm / 10,
                          (int)l->extra_mm % 10);
            else if (l->kind == 7U)
                tm_printf((UB *)"[WIDTH] tape_fix correction_mm=%d true_y_mm=%d tape_seen_mm=%d sides_mask=%d\n",
                          (int)l->y_mm, (int)l->range_mm, (int)l->expect_mm, (int)l->extra_mm);
            else if (l->kind == 5U)
                tm_printf((UB *)"[WIDTH] approach range_mm=%d drive_mm=%d target_mm=%d\n", (int)l->range_mm,
                          (int)l->y_mm, (int)l->expect_mm);
            else
                tm_printf((UB *)"[WIDTH] FAILED reason=%d state=%d moves=%d y_mm=%d\n", (int)l->y_mm,
                          (int)l->range_mm, (int)l->expect_mm, (int)l->extra_mm);
            /* Same record to the dashboard (Debug logs) as command_outcome
             * items: opcode 3, outcome 3, operations base+1..base+4 then base,
             * which completes the record (telemetry_gui/width_probe_status.py).
             * base is 40 for even and 45 for odd records, so a dropped item
             * can never glue two records together. */
            unsigned base = 40U + 5U * (l->seq & 1U);
            uint16_t words[5] = {
                (uint16_t)((l->kind & 7U) | ((l->side & 1U) << 3) | ((l->off_face & 1U) << 4) |
                           ((l->moves & 63U) << 5) | ((l->seq & 31U) << 11)),
                (uint16_t)(l->y_mm + 20000), (uint16_t)(l->range_mm + 20000), (uint16_t)(l->expect_mm + 20000),
                (uint16_t)(l->extra_mm + 20000)};
            for (unsigned i = 1; i <= 5U; ++i)
                robot_diagnostics_command(now, 3U, base + i % 5U, 3U, words[i % 5U]);
        }
#endif
#if ROBOT_OBSTACLE_BYPASS
        ObstacleBypassLog bypass_rec;
        /* Bypass records (obstacle_bypass.h), same five-item layout as the
         * probe's: head + a, b, c, d. The operation field is 6 bits (0..63),
         * so even records use 50..54 and odd ones 55, 56, 60, 61, 62 (9..32
         * stop reasons, 33..39 / 57..59 old adaptive bypass, 40..49 probe);
         * telemetry_gui/obstacle_bypass_status.py. Only once the probe's
         * records are out. */
        if (
#if ROBOT_WIDTH_PROBE
            probe_log_seq == core.probe.log.seq &&
#endif
            obstacle_bypass_next_log(&core.bypass, &bypass_log_seq, &bypass_rec))
        {
            const ObstacleBypassLog *l = &bypass_rec;
            tm_printf((UB *)"[BYPASS] kind=%d side=%d flag=%d turns=%d a=%d b=%d c=%d d=%d\n", (int)l->kind,
                      (int)l->side, (int)l->flag, (int)l->turns, (int)l->a, (int)l->b, (int)l->c, (int)l->d);
            static const uint8_t bypass_ops[2][5] = {{50, 51, 52, 53, 54}, {55, 56, 60, 61, 62}};
            const uint8_t *ops = bypass_ops[l->seq & 1U];
            uint16_t words[5] = {
                (uint16_t)((l->kind & 7U) | ((l->side & 1U) << 3) | ((l->flag & 1U) << 4) |
                           ((l->turns & 63U) << 5) | ((l->seq & 31U) << 11)),
                (uint16_t)(l->a + 20000), (uint16_t)(l->b + 20000), (uint16_t)(l->c + 20000),
                (uint16_t)(l->d + 20000)};
            for (unsigned i = 1; i <= 5U; ++i)
                robot_diagnostics_command(now, 3U, ops[i % 5U], 3U, words[i % 5U]); /* head last */
        }
#endif
        robot_state_lock();
        robot_navigation_commit_locked(&s, &core.request, now);
        robot_state_unlock();
        (void)tk_dly_tsk(20);
    }
}
