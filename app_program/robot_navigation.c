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
#include "body_scan.h"
#include "width_sweep.h"
#if ROBOT_ADAPTIVE_BYPASS
#include "avoid_logic.h"
#endif
#include <stdlib.h>
static MotionRequest latest_request;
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
        robot_manual_safety_stop_locked(s, (uint32_t)(buddy4_time_us() / 1000U));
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
static void stop_mission(RobotManualStop reason)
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
    robot_manual_fault_stop_locked(s, (uint32_t)(buddy4_time_us() / 1000U), reason);
#if !ROBOT_MQTT_MANUAL_TEST
    /* Mission: keep the reason for the stop-evidence diagnostic. */
    s->manual_stop_reason = reason;
    s->manual_stop_ms = (uint32_t)(buddy4_time_us() / 1000U);
#endif
    s->manual_override = 0;
    s->safety_stop = 1;
    s->current_action = ACT_STOP;
#if ROBOT_ADAPTIVE_BYPASS
    s->probe_hold = 0; /* the navigation task reports the bypass as stopped on its next release */
    s->avoid_guard = AVG_NONE;
#endif
#if ROBOT_LINE_FOLLOW_TEST
    robot_line_test_stop_locked(s, OFFLINE_STOP_ACTION);
#elif ROBOT_BODY_SCAN
    robot_body_scan_stop_locked(s, BODY_LOCAL_STOP);
#endif
    robot_state_unlock();
}
void robot_local_mission_stop(void)
{
    stop_mission(MANUAL_STOP_GP21);
}
void robot_local_mission_start(void)
{
    uint64_t now = buddy4_time_us();
    buddy4_snapshot_t imu = {0};
    uint8_t faults;
    bool imu_ready = robot_shared_read_imu(now, &imu, &faults) && (imu.flags & IMU_VALID) &&
                     (imu.flags & IMU_CALIBRATED) && !(imu.state & (1U << 5));
    uint32_t ms = (uint32_t)(now / 1000U);
    robot_state_lock();
    RobotState *s = robot_state_get();
#if ROBOT_BODY_SCAN
    if (imu_ready) (void)robot_body_scan_start_locked(s, &imu, ms);
#else
    unsigned blockers = robot_start_blockers(s, &imu, ms);
    unsigned ignored =
        ROBOT_MQTT_MANUAL_TEST ? 0U : BLOCK_ASSESSMENT | BLOCK_NETWORK | BLOCK_MOTION;
#if ROBOT_LINE_FOLLOW_TEST
    ignored = BLOCK_ASSESSMENT | BLOCK_NETWORK; /* DONE is a per-boot latch. */
#endif
    if (imu_ready && !(blockers & ~ignored))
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
#endif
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
            if (history.same < 2U)
            {
                ++history.same;
            }
        }
        else
        {
            history.previous = pair;
            history.same = 0;
        }
        if (history.same >= 2U)
        {
            history.stable = pair;
            history.initialized = 1;
        }
        char mark;
        bool decoded = barcode_poll(&mark);
        if (history.junction_ticks)
        {
            --history.junction_ticks;
        }
        if (decoded && history.stable == 3U)
        {
            history.junction_ticks = 10;
        }
        pair = history.stable;
        robot_state_lock();
        RobotState *s = robot_state_get();
        s->line_left = pair & 1U;
        s->line_right = (pair >> 1U) & 1U;
        s->line_state = !history.initialized     ? LINE_UNKNOWN
                        : pair == 0              ? LINE_LOST
                        : pair == 1              ? LINE_LEFT
                        : pair == 2              ? LINE_RIGHT
                        : history.junction_ticks ? LINE_JUNCTION
                                                 : LINE_ON_TRACK;
        /* A barcode-marked both-black observation is only a junction candidate.
         * Two digital sensors do not prove branch topology; no turn is made
         * without a framed, validated navigation barcode. */
        if (decoded)
        {
            s->last_barcode = robot_barcode_id(mark);
            ++s->barcode_sequence;
        }
        s->barcode_dropped_edges = barcode_dropped_edges();
        s->line_timestamp_ms = (uint32_t)(buddy4_time_us() / 1000U);
        robot_state_unlock();
        (void)tk_dly_tsk(10);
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
#if ROBOT_LINE_FOLLOW_TEST || ROBOT_BODY_SCAN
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
        buddy4_snapshot_t imu = {0}; /* state is read below even when the IMU read fails */
        uint8_t faults;
        bool valid = robot_shared_read_imu(now, &imu, &faults) && (imu.flags & IMU_VALID) &&
                     (imu.flags & IMU_CALIBRATED) && !(imu.state & (1U << 5));
        robot_state_lock();
#if ROBOT_MQTT_MANUAL_TEST
        robot_state_get()->manual_local_stop_held = buttons.stop_count != 0U;
#endif
        RobotState s = *robot_state_get();
        robot_state_unlock();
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
#elif ROBOT_BODY_SCAN
        (void)scanning;
        if (robot_body_scan_active(&s) &&
            (!valid || s.imu_calibrating || !s.ultrasonic_enabled || s.servo_pwm_status != 1U ||
             !s.encoder_valid || !s.encoder_calibrated || !s.wifi_connected || !s.mqtt_connected ||
             robot_sample_age_ms(ms, s.motion_timestamp_ms) > 100U ||
             robot_sample_age_ms(ms, s.navigation_timestamp_ms) > 100U))
        {
            robot_state_lock();
            robot_body_scan_stop_locked(robot_state_get(), !valid ? BODY_IMU : BODY_CONTROL);
            robot_state_unlock();
        }
#else
        /* Mission: the left encoder logs bad transitions (12 Nov bench) and a
         * split-second invalid sample stopped the whole mission. The motion
         * task already stops the wheels while feedback is invalid, so stop the
         * mission only if it stays invalid for 300 ms (as the width sweep does).
         * Manual (bench) driving keeps the immediate stop. */
        static uint32_t encoder_bad_since;
        if (s.encoder_valid) encoder_bad_since = 0;
        else if (!encoder_bad_since) encoder_bad_since = ms ? ms : 1U;
        bool encoder_bad = !s.encoder_calibrated ||
            (!s.encoder_valid && (s.manual_override || (uint32_t)(ms - encoder_bad_since) > 300U));
        bool impact = (imu.state & (1U << 5)) != 0U;
        /* Mission: a single IMU I2C read error marks the IMU invalid until three
         * good samples (about 30 ms). On 12 Nov that happened at the start of
         * the sweep's drive back (motor start) and stopped the mission. Stop
         * only if it stays invalid for 300 ms; an impact or IMU calibration
         * still stops at once, and manual driving keeps the immediate stop. */
        static uint32_t imu_bad_since;
        bool imu_read_ok = valid || impact;
        if (imu_read_ok) imu_bad_since = 0;
        else if (!imu_bad_since) imu_bad_since = ms ? ms : 1U;
        bool imu_bad = impact || s.imu_calibrating ||
            (!imu_read_ok && (s.manual_override || (uint32_t)(ms - imu_bad_since) > 300U));
        bool range_bad = s.is_running && !scanning &&
            (!s.range_valid || robot_sample_age_ms(ms, s.range_timestamp_ms) > 300U || s.front_distance_cm <= 15U);
#if ROBOT_ADAPTIVE_BYPASS
        /* Adaptive bypass. While the car stands still with the head held, or
         * turns on the spot beside the obstacle, a close or missing forward
         * range is expected and nothing translates (the motion gate allows
         * only what the guard names). A bypass leg is a bounded step with
         * room measured beforehand, so it may run closer than 15 cm but stops
         * at once at AVOID_LEG_WATCHDOG_CM; "nothing in range" also supports
         * it, and the two or three pings between a lost echo and that verdict
         * get the same 300 ms grace as the encoders. */
        static uint32_t leg_range_bad_since;
        if (s.avoid_guard == AVG_LEG && s.is_running)
        {
            bool close = s.range_valid && robot_sample_age_ms(ms, s.range_timestamp_ms) <= 300U &&
                         s.front_distance_cm <= AVOID_LEG_WATCHDOG_CM;
            if (avoid_leg_range_ok(&s, ms)) leg_range_bad_since = 0;
            else if (!leg_range_bad_since) leg_range_bad_since = ms ? ms : 1U;
            range_bad = close || (leg_range_bad_since && (uint32_t)(ms - leg_range_bad_since) > 300U);
        }
        else
        {
            leg_range_bad_since = 0;
            if (avoid_range_exempt(&s)) range_bad = false;
        }
#endif
        if ((s.is_running || s.manual_override) &&
            (imu_bad || !s.ultrasonic_enabled || s.servo_pwm_status >= 2U || encoder_bad ||
             robot_sample_age_ms(ms, s.motion_timestamp_ms) > 100U ||
             robot_sample_age_ms(ms, s.navigation_timestamp_ms) > 100U ||
             robot_sample_age_ms(ms, s.line_timestamp_ms) > 100U || range_bad))
        {
            /* The reason is reported as command_outcome 8 + reason. In the
             * mission INTERLOCK means an IMU impact (collision) flag. */
            RobotManualStop reason = impact ? MANUAL_STOP_INTERLOCK :
                imu_bad ? MANUAL_STOP_IMU :
                !s.ultrasonic_enabled ? MANUAL_STOP_SONAR_DISABLED :
                s.servo_pwm_status >= 2U ? MANUAL_STOP_SERVO :
                encoder_bad ? MANUAL_STOP_ENCODER :
                range_bad && !s.range_valid ? MANUAL_STOP_RANGE_INVALID :
                range_bad && robot_sample_age_ms(ms, s.range_timestamp_ms) > 300U ? MANUAL_STOP_RANGE_STALE :
                range_bad ? MANUAL_STOP_CLOSE : MANUAL_STOP_TASK_STALE;
            stop_mission(reason);
        }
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
#if ROBOT_WIDTH_SWEEP
    if (snapshot->sweep_mission_pending) shared->sweep_mission_pending = 1;
#endif
    if (snapshot->nav_event_seq != shared->nav_event_seq)
    {
        shared->nav_event = snapshot->nav_event;
        shared->nav_event_seq = snapshot->nav_event_seq;
    }
#if ROBOT_ADAPTIVE_BYPASS
    /* Navigation-owned bypass fields. Perception owns the probe results. */
    shared->probe_hold = snapshot->probe_hold;
    shared->probe_early = snapshot->probe_early;
    shared->probe_head_deg = snapshot->probe_head_deg;
    shared->probe_request_seq = snapshot->probe_request_seq;
    shared->avoid_state = snapshot->avoid_state;
    shared->avoid_side = snapshot->avoid_side;
    shared->avoid_plan = snapshot->avoid_plan;
    shared->avoid_guard = snapshot->avoid_guard;
    shared->avoid_reason = snapshot->avoid_reason;
    shared->avoid_confidence = snapshot->avoid_confidence;
    shared->avoid_width_state = snapshot->avoid_width_state;
    shared->avoid_left = snapshot->avoid_left;
    shared->avoid_right = snapshot->avoid_right;
    shared->avoid_peek_class = snapshot->avoid_peek_class;
    shared->avoid_peek_kind = snapshot->avoid_peek_kind;
    shared->avoid_peek_cm = snapshot->avoid_peek_cm;
    shared->avoid_closest_cm = snapshot->avoid_closest_cm;
    shared->avoid_closest_deg = snapshot->avoid_closest_deg;
    shared->avoid_line_early = snapshot->avoid_line_early;
    shared->avoid_width_max_mm = snapshot->avoid_width_max_mm;
    shared->avoid_lateral_mm = snapshot->avoid_lateral_mm;
    shared->avoid_along_mm = snapshot->avoid_along_mm;
    shared->avoid_edge_lo_mm = snapshot->avoid_edge_lo_mm;
    shared->avoid_edge_hi_mm = snapshot->avoid_edge_hi_mm;
    shared->avoid_end_lo_mm = snapshot->avoid_end_lo_mm;
    shared->avoid_end_hi_mm = snapshot->avoid_end_hi_mm;
    shared->avoid_event_seq = snapshot->avoid_event_seq;
#endif
    if (snapshot->scan_request_sequence != shared->scan_request_sequence)
    {
        shared->scan_request_sequence = snapshot->scan_request_sequence;
        shared->profile_ready = 0;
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
    for (;;)
    {
        uint32_t now = (uint32_t)(buddy4_time_us() / 1000U);
#if ROBOT_BODY_SCAN
        buddy4_snapshot_t imu = {0};
        uint8_t faults;
        (void)robot_shared_read_imu(buddy4_time_us(), &imu, &faults);
        robot_state_lock();
        RobotState *body_state = robot_state_get();
        robot_body_scan_step_locked(body_state, &imu, now, &latest_request);
        body_state->navigation_timestamp_ms = now;
        robot_state_unlock();
        (void)tk_dly_tsk(20);
        continue;
#endif
#if ROBOT_WIDTH_SWEEP || ROBOT_ADAPTIVE_BYPASS
        /* Compass heading for the sweep's and the bypass's IMU-closed turns. */
        buddy4_snapshot_t sweep_imu = {0};
        uint8_t sweep_faults;
        bool sweep_imu_ok = robot_shared_read_imu(buddy4_time_us(), &sweep_imu, &sweep_faults) &&
                            (sweep_imu.flags & IMU_VALID) && (sweep_imu.flags & IMU_CALIBRATED) &&
                            sweep_imu.heading_cd <= 35999U;
#endif
        robot_state_lock();
        RobotState *manual = robot_state_get();
#if ROBOT_WIDTH_SWEEP || ROBOT_ADAPTIVE_BYPASS
        manual->sweep_imu_ok = sweep_imu_ok;
        manual->sweep_imu_heading_cd = sweep_imu_ok ? sweep_imu.heading_cd : 0U;
#endif
#if ROBOT_WIDTH_SWEEP
        if (robot_width_sweep_navigation_locked(manual, now, &latest_request))
        {
            manual->navigation_timestamp_ms = now;
            robot_state_unlock();
            (void)tk_dly_tsk(20);
            continue;
        }
#endif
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
        navigation_core_step(&core, &s, mapped, now);
        robot_state_lock();
        robot_navigation_commit_locked(&s, &core.request, now);
        robot_state_unlock();
        (void)tk_dly_tsk(20);
    }
}
