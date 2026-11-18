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
        robot_manual_stop_locked(s);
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
    robot_manual_stop_locked(s);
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
        char mark;
        bool decoded = barcode_poll(&mark);
        uint32_t now_ms = (uint32_t)(buddy4_time_us() / 1000U);
        static uint32_t armed_since_ms = 0;
        static uint32_t last_barcode_ms = 0;

        robot_state_lock();
        RobotState *s = robot_state_get();
        bool nav_active = s->is_running &&
                          (s->nav_state == NAV_FOLLOW || s->nav_state == NAV_RECOVERY ||
                           barcode_is_active());
        if (!nav_active)
        {
            armed_since_ms = 0;
        }
        else if (armed_since_ms == 0)
        {
            armed_since_ms = now_ms;
        }
        bool confident_on_line = nav_active && (uint32_t)(now_ms - armed_since_ms) >= 100U;
        robot_state_unlock();

        barcode_set_confident(confident_on_line);

        robot_state_lock();
        s = robot_state_get();
        if (decoded && (!confident_on_line || (uint32_t)(now_ms - last_barcode_ms) < 600U))
        {
            decoded = false;
        }
        if (decoded)
        {
            last_barcode_ms = now_ms;
        }
        if (history.junction_ticks)
        {
            --history.junction_ticks;
        }
        if (decoded && history.stable == 3U)
        {
            history.junction_ticks = 10;
        }
        pair = history.stable;
        s->line_left = pair & 1U;
        s->line_right = (pair >> 1U) & 1U;
        s->line_state = !history.initialized     ? LINE_UNKNOWN
                        : pair == 0              ? LINE_LOST
                        : pair == 1              ? LINE_LEFT
                        : pair == 2              ? LINE_RIGHT
                        : history.junction_ticks ? LINE_JUNCTION
                                                 : LINE_ON_TRACK;
        if (decoded)
        {
            s->last_barcode = robot_barcode_id(mark);
            ++s->barcode_sequence;
        }
        s->barcode_dropped_edges = barcode_dropped_edges();
        s->line_timestamp_ms = now_ms;
        robot_state_unlock();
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
        bool valid = robot_shared_read_imu(now, &imu, &faults) && (imu.flags & IMU_VALID) &&
                     (imu.flags & IMU_CALIBRATED) && !(imu.state & (1U << 5));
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
        navigation_core_step(&core, &s, mapped, now);
        robot_state_lock();
        robot_navigation_commit_locked(&s, &core.request, now);
        robot_state_unlock();
        (void)tk_dly_tsk(20);
    }
}