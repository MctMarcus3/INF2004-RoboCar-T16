#include "task_perception.h"
#include "robot_state.h"
#include "robot_shared.h"
#include "robot_hardware.h"
#include "navigation_logic.h"
#include "robot_navigation.h"
#include "robot_scan.h"
#include "robot_diagnostics.h"
#include "obstacle_profile.h"
#include "buddy4_runtime.h"
#include "servo.h"
#include "ultrasonic.h"
#include "body_scan.h"
#include "manual_test.h"
#include "width_sweep.h"
#if ROBOT_ADAPTIVE_BYPASS
#include "avoid_logic.h"
#endif
#include <stdlib.h>
#include <string.h>
#define BENCH_SCAN_LIMIT_MS 30000U
static unsigned median3(unsigned a, unsigned b, unsigned c)
{
    unsigned t;
    if (a > b)
    {
        t = a;
        a = b;
        b = t;
    }
    if (b > c)
    {
        t = b;
        b = c;
        c = t;
    }
    return a > b ? a : b;
}
static unsigned stopped_delay(unsigned fallback, bool diagnostic)
{
    if (!diagnostic) return fallback;
    /* The short travel-based delay is tuned for the mission. Give stopped
     * diagnostic sweeps a longer settling margin even on the standard build. */
    unsigned minimum = servo_stopped_settle_ms > 400U ? servo_stopped_settle_ms : 400U;
    return fallback < minimum ? minimum : fallback;
}
static void fine_set(uint8_t *p, unsigned index, unsigned cm)
{
    for (unsigned bit = 0; bit < 9U; ++bit)
    {
        unsigned at = index * 9U + bit;
        uint8_t mask = (uint8_t)(1U << (at % 8U));
        p[at / 8U] = (uint8_t)((p[at / 8U] & ~mask) | ((cm & (1U << bit)) ? mask : 0));
    }
}
static unsigned fine_get(const uint8_t *p, unsigned index)
{
    unsigned value = 0;
    for (unsigned bit = 0; bit < 9U; ++bit)
    {
        unsigned at = index * 9U + bit;
        if (p[at / 8U] & (1U << (at % 8U)))
        {
            value |= 1U << bit;
        }
    }
    return value <= 400U ? value : 0U;
}
static unsigned fine_angle(unsigned center, unsigned index)
{
    unsigned start = center < 40U ? 30U : center > 140U ? 130U : center - 10U;
    return start + index * 5U;
}
/* Bounded actuator writes/readback under RobotState ownership. Publish the
 * requested angle and its register observation together, never a mixed pair. */
static void servo_publish_locked(RobotState *out, unsigned requested)
{
    unsigned pulse = 0;
    servo_set_angle((INT)requested + ROBOT_SERVO_OFFSET_DEG);
    out->servo_pwm_status = servo_read_pwm_status((INT)requested + ROBOT_SERVO_OFFSET_DEG, &pulse);
    out->servo_pulse_us = pulse;
    out->scan_angle_deg = requested;
}
void perception_task(INT code, void *arg)
{
    (void)code;
    (void)arg;
    ultrasonic_init();
    servo_init();
    uint8_t angle = 90;
    robot_state_lock();
    servo_publish_locked(robot_state_get(), angle);
    robot_state_unlock();
    uint32_t ready_ms = (uint32_t)(buddy4_time_us() / 1000U) + 200U;
    uint16_t request_sequence = 0;
    uint8_t rays[OBSTACLE_PACKED_BYTES] = {0}, fine[6] = {0}, extra[OBSTACLE_PACKED_BYTES] = {0};
    unsigned extra_mask = 0;
    struct
    {
        unsigned int stage : 2;
        unsigned int index : 4;
        unsigned int visited : 13;
        unsigned int retry_pass : 1;
        unsigned int edge_search : 1;
        unsigned int echo_retry : 1;
        unsigned int prefer_left : 1;
        unsigned int first_probe : 9; /* first batch, 0 ambiguous / 401 clean no-return */
        unsigned int waiting : 1;
        unsigned int centering : 1;
        unsigned int pwm_fault : 1;
        unsigned int count : 2;
        unsigned int attempts : 3;
        unsigned int no_returns : 3; /* all five must be clean no-rise timeouts */
        unsigned int failures : 2;
        unsigned int d0 : 9;
        unsigned int d1 : 9;
        unsigned int d2 : 9;
    } scan = {0};
    uint32_t authorization = ultrasonic_authorization_generation();
    uint8_t fine_center = 90;
    bool fine_edge_focus = false;
    bool held = false;
#if ROBOT_WIDTH_SWEEP
    bool sweep_owned = false;
#endif
#if ROBOT_BODY_SCAN
    bool body_owned = false;
#endif
#if ROBOT_ADAPTIVE_BYPASS
    /* Navigation-directed probes (adaptive bypass): one settled batch of
     * pings per request at the commanded head angle. */
    bool probe_owned = false;
    uint8_t probe_request = 0;
    uint16_t probe_raw[AVOID_PROBE_PINGS] = {0};
    unsigned probe_pings = 0;
    unsigned quiet_streak = 0; /* consecutive clean no-returns while looking forward */
#endif
    uint32_t held_epoch = 0;
    const unsigned coarse[5] = {0, 3, 6, 9, 12};
    for (;;)
    {
        uint64_t us = buddy4_time_us();
        uint32_t now = (uint32_t)(us / 1000U);
#if ROBOT_BODY_SCAN
        robot_state_lock();
        if (robot_body_scan_active(robot_state_get())) servo_publish_locked(robot_state_get(), 90);
        robot_state_unlock();
        if (robot_body_scan_perception(us))
        {
            memset(&scan, 0, sizeof(scan));
            angle = 90;
            body_owned = true;
            (void)tk_dly_tsk(2);
            continue;
        }
        if (body_owned)
        {
            ultrasonic_cancel();
            memset(&scan, 0, sizeof(scan));
            body_owned = false;
            ready_ms = now + 1000U;
        }
#endif
        unsigned pulse = 0;
        unsigned pwm_status = servo_read_pwm_status((INT)angle + ROBOT_SERVO_OFFSET_DEG, &pulse);
        robot_state_lock();
        RobotState *live = robot_state_get();
        if (robot_servo_hold_owned(live, now))
        {
            if (!held || held_epoch != live->servo_hold_epoch)
            {
                ultrasonic_cancel();
                memset(&scan, 0, sizeof(scan));
                ready_ms = now + stopped_delay(500U, true);
                held_epoch = live->servo_hold_epoch;
            }
            request_sequence = live->scan_request_sequence;
            angle = live->servo_hold_angle;
            servo_publish_locked(live, angle);
            live->range_valid = live->profile_ready = live->profile_valid = 0;
            live->front_distance_cm = live->apparent_width_available = 0;
            held = true;
            robot_state_unlock();
            /* Settled held-angle echoes are diagnostics only. The forward
             * range/profile stay invalid throughout, including at 90 degrees.
             * The owner recheck and 12 us trigger are bounded under the mutex;
             * echo waiting and diagnostic publication remain outside it. */
            if ((int32_t)(now - ready_ms) >= 0)
            {
                INT held_cm = -1;
                bool complete = false;
                if (scan.waiting) complete = ultrasonic_poll((uint32_t)us, &held_cm);
                else
                {
                    robot_state_lock();
                    RobotState *out = robot_state_get();
                    if (robot_servo_hold_owned(out, now) && out->servo_hold_epoch == held_epoch &&
                        ultrasonic_begin((uint32_t)us)) scan.waiting = 1;
                    robot_state_unlock();
                }
                if (complete)
                {
                    scan.waiting = 0;
                    robot_diagnostics_sonar_raw(now, angle, 0, held_cm, 1);
                    ready_ms = now + 60U;
                }
            }
            (void)tk_dly_tsk(20);
            continue;
        }
        if (held || live->servo_hold_active)
        {
            /* Release only our lease; a newer scan requested after local STOP
             * retains its ownership and starts after this recenter. */
            if (live->servo_hold_epoch == live->control_epoch)
            {
                live->diagnostic_scan = 0;
                live->scan_status = SCAN_ABORTED;
            }
            live->servo_hold_active = 0;
            held = false;
            ultrasonic_cancel();
            memset(&scan, 0, sizeof(scan));
            angle = 90;
            ready_ms = now + stopped_delay(200U, true);
            servo_publish_locked(live, angle);
            live->range_valid = live->profile_ready = live->profile_valid = 0;
            live->front_distance_cm = live->apparent_width_available = live->scan_phase = 0;
            robot_state_unlock();
            (void)tk_dly_tsk(2);
            continue;
        }
#if ROBOT_WIDTH_SWEEP
        if (live->sweep_active)
        {
            /* The width sweep owns the head while it runs; the forward range is
             * not published because the head is deliberately off-axis. */
            if (!sweep_owned)
            {
                ultrasonic_cancel();
                memset(&scan, 0, sizeof(scan));
                sweep_owned = true;
            }
            if (angle != live->sweep_head_deg)
            {
                unsigned delta = angle > live->sweep_head_deg ? angle - live->sweep_head_deg
                                                              : live->sweep_head_deg - angle;
                angle = (uint8_t)live->sweep_head_deg;
                ready_ms = now + 60U + 4U * delta;
            }
            servo_publish_locked(live, angle);
            live->range_valid = 0;
            live->front_distance_cm = 0;
            bool sampling = live->sweep_sampling;
            uint32_t epoch = live->sweep_epoch;
            robot_state_unlock();
            if (!sampling)
            {
                scan.waiting = 0;
                ultrasonic_cancel();
            }
            else if ((int32_t)(now - ready_ms) >= 0)
            {
                INT sweep_cm = -1;
                bool complete = false;
                if (scan.waiting) complete = ultrasonic_poll((uint32_t)us, &sweep_cm);
                else if (robot_ultrasonic_begin((uint32_t)us)) scan.waiting = 1;
                if (complete)
                {
                    scan.waiting = 0;
                    robot_state_lock();
                    RobotState *out = robot_state_get();
                    /* The navigation task classifies each ping within 20 ms; log
                     * the previous ping's decision with this one (attempt 1..5). */
                    unsigned decision = out->sweep_ping_class;
                    /* Angle field during a sweep: the previous ping's sensor
                     * lateral position, 90 + mm / 2 (head angle is fixed). */
                    unsigned lateral = (unsigned)(90 + out->sweep_ping_x2);
                    if (out->sweep_active && out->sweep_sampling && out->sweep_epoch == epoch &&
                        authorization == ultrasonic_authorization_generation())
                    {
                        out->sweep_ping_cm = sweep_cm > 400 ? 400 : sweep_cm;
                        ++out->sweep_ping_seq;
                    }
                    robot_state_unlock();
                    robot_diagnostics_sonar_raw(now, lateral, 3U, sweep_cm,
                                                decision >= 1U && decision <= 5U ? decision : 5U);
                    ready_ms = now + 60U;
                }
            }
            (void)tk_dly_tsk(2);
            continue;
        }
        if (sweep_owned)
        {
            /* Recenter and require a fresh forward median after the sweep. */
            sweep_owned = false;
            ultrasonic_cancel();
            memset(&scan, 0, sizeof(scan));
            angle = 90;
            servo_publish_locked(live, angle);
            live->range_valid = 0;
            robot_state_unlock();
            ready_ms = now + stopped_delay(200U, true);
            (void)tk_dly_tsk(2);
            continue;
        }
#endif
#if ROBOT_ADAPTIVE_BYPASS
        if (live->probe_hold && live->is_running && !live->safety_stop && live->ultrasonic_enabled &&
            !live->manual_override && !live->diagnostic_scan &&
            (live->nav_state == NAV_SCAN || live->nav_state == NAV_BYPASS || live->nav_state == NAV_RECOVERY))
        {
            /* The bypass owns the head. The forward range is not published
             * while it is held (even at 90: the batch belongs to the look). */
            if (!probe_owned)
            {
                ultrasonic_cancel();
                memset(&scan, 0, sizeof(scan));
                probe_owned = true;
                probe_request = live->probe_result_seq;
                probe_pings = 0;
            }
            if (angle != live->probe_head_deg)
            {
                unsigned delta = angle > live->probe_head_deg ? angle - live->probe_head_deg
                                                              : live->probe_head_deg - angle;
                angle = (uint8_t)live->probe_head_deg;
                /* Let the head stop ringing before the first ping. */
                ready_ms = now + AVOID_SETTLE_BASE_MS + AVOID_SETTLE_PER_DEG_MS * delta;
                ultrasonic_cancel();
                scan.waiting = 0;
                probe_pings = 0;
            }
            servo_publish_locked(live, angle);
            live->range_valid = live->range_open = 0;
            live->front_distance_cm = 0;
            live->scan_phase = 1;
            uint8_t request = live->probe_request_seq;
            bool wanted = request != live->probe_result_seq && live->motor_stopped && !live->motion_busy;
            bool early = live->probe_early;
            robot_state_unlock();
            quiet_streak = 0;
            if (!wanted || request != probe_request)
            {
                /* New request (or the car is not standing still): start the
                 * batch again; never mix pings from two requests. */
                if (scan.waiting) ultrasonic_cancel();
                scan.waiting = 0;
                probe_pings = 0;
                probe_request = request;
            }
            if (wanted && (int32_t)(now - ready_ms) >= 0)
            {
                INT probe_cm = -1;
                bool complete = false;
                if (scan.waiting) complete = ultrasonic_poll((uint32_t)us, &probe_cm);
                else if (robot_ultrasonic_begin((uint32_t)us)) scan.waiting = 1;
                if (complete)
                {
                    scan.waiting = 0;
                    probe_raw[probe_pings++] = probe_cm == ULTRASONIC_NO_RETURN ? SCAN_RAW_NO_RETURN
                        : probe_cm > 400 ? 400U : probe_cm > 0 ? (uint16_t)probe_cm : SCAN_RAW_FAULT;
                    robot_diagnostics_sonar_raw(now, angle, !early ? 3U : angle % 30U ? 2U : 1U, probe_cm, probe_pings);
                    /* A scan batch may end after three echoes within 2 cm. */
                    bool agree = early && probe_pings == 3U;
                    for (unsigned i = 0; agree && i < 3U; ++i)
                        agree = probe_raw[i] >= 1U && probe_raw[i] <= 400U &&
                                probe_raw[i] + 2U >= probe_raw[0] && probe_raw[0] + 2U >= probe_raw[i];
                    if (probe_pings >= AVOID_PROBE_PINGS || agree)
                    {
                        robot_state_lock();
                        RobotState *out = robot_state_get();
                        if (out->probe_hold && out->probe_request_seq == request && out->probe_head_deg == angle &&
                            authorization == ultrasonic_authorization_generation())
                        {
                            for (unsigned i = 0; i < AVOID_PROBE_PINGS; ++i)
                                out->probe_cm[i] = i < probe_pings ? probe_raw[i] : SCAN_RAW_FAULT;
                            out->probe_count = probe_pings;
                            out->probe_timestamp_ms = now;
                            out->probe_result_seq = request;
                        }
                        robot_state_unlock();
                        probe_pings = 0;
                    }
                    ready_ms = now + 60U;
                }
            }
            (void)tk_dly_tsk(2);
            continue;
        }
        if (probe_owned)
        {
            /* Released: recentre and require a fresh forward median. */
            unsigned delta = angle > 90U ? angle - 90U : 90U - angle;
            probe_owned = false;
            ultrasonic_cancel();
            memset(&scan, 0, sizeof(scan));
            angle = 90;
            servo_publish_locked(live, angle);
            live->range_valid = live->range_open = 0;
            live->scan_phase = 0;
            robot_state_unlock();
            ready_ms = now + (delta ? AVOID_SETTLE_BASE_MS + AVOID_SETTLE_PER_DEG_MS * delta : 0U);
            (void)tk_dly_tsk(2);
            continue;
        }
#endif
        live->servo_pwm_status = pwm_status;
        live->servo_pulse_us = pulse;
        if (scan.stage) {
            if (pwm_status != 1U) scan.pwm_fault = 1;
            live->scan_pwm_fault = scan.pwm_fault;
            uint32_t elapsed = now - live->scan_started_ms;
            live->scan_elapsed_ms = elapsed > 65535U ? 65535U : elapsed;
        }
        (void)robot_auto_scan_step_locked(live, now);
        RobotState s = *robot_state_get();
        robot_state_unlock();
        uint32_t current_authorization = ultrasonic_authorization_generation();
        if (current_authorization != authorization)
        {
            /* Even a revoke/re-enable between task releases invalidates every
             * median/profile sample gathered under the earlier electrical gate. */
            authorization = current_authorization;
            memset(&scan, 0, sizeof(scan));
            ultrasonic_cancel();
            request_sequence = s.scan_request_sequence;
            angle = 90;

            robot_state_lock();
            RobotState *out = robot_state_get();
            out->range_valid = out->profile_valid = out->profile_ready = 0;
            out->apparent_width_available = out->diagnostic_scan = 0;
            out->scan_status = s.ultrasonic_enabled ? SCAN_IDLE : SCAN_DISABLED;
            out->scan_valid_rays = 0;
            out->front_distance_cm = 0;
            out->scan_phase = 0;
            servo_publish_locked(out, 90);
            robot_state_unlock();
            ready_ms = (uint32_t)(buddy4_time_us() / 1000U) + stopped_delay(200U, s.diagnostic_scan);
        }
        if (!s.ultrasonic_enabled)
        {
            scan.waiting = 0;
            scan.stage = 0;
            scan.count = 0;
            scan.centering = 0;
            robot_state_lock();
            RobotState *out = robot_state_get();
            out->range_valid = 0;
            out->front_distance_cm = 0;
            out->scan_phase = 0;
            servo_publish_locked(out, 90);
            robot_state_unlock();
            (void)tk_dly_tsk(20);
            continue;
        }
        if (scan.stage && (!robot_scan_owned(&s, request_sequence) ||
            (ROBOT_MQTT_MANUAL_TEST && s.diagnostic_scan && now - s.scan_started_ms >= BENCH_SCAN_LIMIT_MS)))
        {
            scan.stage = 0;
            scan.edge_search = 0;
            scan.waiting = 0;
            scan.count = 0;
            scan.attempts = 0;
            scan.no_returns = 0;
            scan.echo_retry = 0;
            scan.centering = 0;
            ultrasonic_cancel();
            angle = 90;

            ready_ms = now + 200U;
            robot_state_lock();
            RobotState *out = robot_state_get();
            servo_publish_locked(out, 90);
            out->scan_phase = 0;
            out->range_valid = 0;
            if ((int32_t)(out->auto_scan_next_ms - now) < 600)
                out->auto_scan_next_ms = now + 600U;
            if (out->scan_request_sequence == request_sequence)
            {
                out->diagnostic_scan = 0;
                out->scan_status = SCAN_ABORTED;
                out->scan_elapsed_ms = 0;
                out->profile_ready = out->profile_valid = out->apparent_width_available = 0;
            }
            robot_state_unlock();
        }
        /* Bench image: the scan request moves the wheels (width sweep) instead.
         * Mission image: head scans are disarmed diagnostics only; the mission
         * obstacle stop uses the width sweep (robot_scan_owned excludes it). */
        if (!ROBOT_WIDTH_SWEEP_BENCH && !scan.stage && !scan.waiting && robot_scan_owned(&s, s.scan_request_sequence) &&
            s.scan_request_sequence != request_sequence)
        {
            request_sequence = s.scan_request_sequence;
            memset(rays, 0, sizeof(rays));
            memset(fine, 0, sizeof(fine));
            memset(extra, 0, sizeof(extra));
            extra_mask = 0;
            scan.stage = 1;
            scan.index = 0;
            scan.visited = 0;
            scan.retry_pass = 0;
            scan.edge_search = 0;
            scan.echo_retry = 0;
            scan.prefer_left = 0;
            scan.centering = 0;
            scan.count = 0;
            scan.attempts = 0;
            scan.no_returns = 0;
            scan.pwm_fault = 0;
            angle = 30;

            robot_state_lock();
            RobotState *out = robot_state_get();
            if (robot_scan_owned(out, request_sequence) &&
                authorization == ultrasonic_authorization_generation())
            {
                out->range_valid = out->profile_ready = out->profile_valid = 0;
                out->scan_valid_rays = out->apparent_width_available = 0;
                out->scan_status = SCAN_ACQUIRING;
                out->scan_started_ms = now;
                out->scan_elapsed_ms = 0;
                out->scan_progress = 0;
                out->edge_probe_mask = 0;
                out->scan_targeted = !out->diagnostic_scan;
                out->fine_start_offset = 0;
                memset(out->scan_distances, 0, sizeof(out->scan_distances));
                memset(out->fine_distances, 0, sizeof(out->fine_distances));
                out->scan_phase = 1;
                servo_publish_locked(out, 30);
                scan.pwm_fault = out->servo_pwm_status != 1U;
                out->scan_pwm_fault = scan.pwm_fault;
            }
            robot_state_unlock();
            ready_ms = (uint32_t)(buddy4_time_us() / 1000U) + stopped_delay(200U, s.diagnostic_scan);
        }
        if ((int32_t)(now - ready_ms) < 0)
        {
            (void)tk_dly_tsk(2);
            continue;
        }
        INT cm = -1;
        bool complete = false;
        if (scan.waiting)
        {
            complete = ultrasonic_poll((uint32_t)us, &cm);
        }
        else if (robot_ultrasonic_begin((uint32_t)us))
        {
            scan.waiting = 1;
        }
        else if ((uint32_t)(now - ready_ms) > 200U)
        {
            complete = true;
        }
        if (!complete)
        {
            (void)tk_dly_tsk(2);
            continue;
        }
        scan.waiting = 0;
        robot_diagnostics_sonar_raw(now, angle, scan.edge_search ? 3U : scan.stage, cm,
                                    scan.stage ? scan.attempts + 1U : 1U);
        if (!scan.stage)
        {
#if ROBOT_ADAPTIVE_BYPASS
            /* On a bypass leg one missing echo keeps the previous range for
             * up to 200 ms (as on the bench); three clean no-returns in a row
             * are reported as "nothing in range", which is not a distance. */
            bool leg = s.is_running && s.avoid_guard == AVG_LEG;
            quiet_streak = cm == ULTRASONIC_NO_RETURN ? (quiet_streak < 3U ? quiet_streak + 1U : 3U) : 0U;
#else
            bool leg = false;
#endif
            bool isolated_miss = (ROBOT_MQTT_MANUAL_TEST || leg) && cm == ULTRASONIC_NO_RETURN &&
                scan.failures == 0U && scan.count == 3U;
            if (cm > 0)
            {
                scan.failures = 0;
                if (scan.count < 3U)
                {
                    ++scan.count;
                }
                scan.d0 = scan.d1;
                scan.d1 = scan.d2;
                scan.d2 = (unsigned)cm;
            }
            else
            {
                if (!isolated_miss) scan.count = 0;
                if (scan.failures < 3U)
                {
                    ++scan.failures;
                }
            }
            unsigned median = scan.count == 3U ? median3(scan.d0, scan.d1, scan.d2) : 0U;
            robot_state_lock();
            RobotState *out = robot_state_get();
            bool current =
                out->ultrasonic_enabled && authorization == ultrasonic_authorization_generation();
            /* Allow a single missing echo during an already accepted movement.
             * Keep the original timestamp. A second miss or malformed pulse
             * invalidates immediately, and a new close hit is never masked. */
            bool provisional = current && isolated_miss && !scan.centering && out->range_valid &&
                robot_sample_age_ms(now, out->range_timestamp_ms) <= MANUAL_PROVISIONAL_RANGE_MS;
            out->range_provisional = provisional;
            if (cm <= 0 && !provisional) scan.count = 0;
            if (cm <= 0) median = provisional ? out->front_distance_cm : 0U;
            if (ROBOT_MQTT_MANUAL_TEST && median && cm > 0 && (unsigned)cm <= MANUAL_CLOSE_STOP_CM)
                median = (unsigned)cm;
            if (!current)
            {
                median = 0;
            }
            out->range_valid = median != 0;
#if ROBOT_ADAPTIVE_BYPASS
            out->range_open = current && !median && quiet_streak >= 3U;
#endif
            out->front_distance_cm = median;
            out->obstacle_detected = median != 0 && median <= 25U;
            if (!provisional) out->range_timestamp_ms = now;
            servo_publish_locked(out, 90);
            if (current && (median || !scan.centering ||
                robot_sample_age_ms(now, out->profile_timestamp_ms) >= 1000U))
            {
                out->scan_phase = 0;
                scan.centering = 0;
            }
            robot_state_unlock();
            (void)robot_shared_update_fault(FAULT_NO_ECHO, scan.failures >= 3U);
            ready_ms = now + 60U;
            continue;
        }
        ++scan.attempts;
        if (cm == ULTRASONIC_NO_RETURN) ++scan.no_returns;
        if (cm > 0)
        {
            if (scan.count == 0U)
            {
                scan.d0 = (unsigned)cm;
            }
            else if (scan.count == 1U)
            {
                scan.d1 = (unsigned)cm;
            }
            else
            {
                scan.d2 = (unsigned)cm;
            }
            if (scan.count < 3U)
            {
                ++scan.count;
            }
        }
        if (scan.count < 3U && scan.attempts < 5U)
        {
            ready_ms = now + 60U;
            continue;
        }
        unsigned filtered = scan.count == 3U ? median3(scan.d0, scan.d1, scan.d2) : 0U;
        bool clean_batch = scan.attempts == 5U && scan.no_returns == 5U;
        bool no_return = !filtered && clean_batch;
        robot_diagnostics_sonar_ray(now, angle, scan.edge_search ? 3U : scan.stage,
                                    filtered, scan.count, scan.attempts);
        if (scan.edge_search && !scan.echo_retry)
        {
            /* Check both marginal hits and no-returns at the settled bearing.
             * Each batch independently requires three valid echoes for a median. */
            scan.first_probe = no_return ? OBSTACLE_NO_RETURN : filtered;
            scan.echo_retry = 1;
            scan.count = scan.attempts = scan.no_returns = 0;
            ready_ms = now + 60U;
            continue;
        }
        unsigned ray = scan.stage == 1 ? coarse[scan.index] : scan.index;
        if (scan.edge_search)
        {
            unsigned first = scan.first_probe;
            unsigned difference = first > filtered ? first - filtered : filtered - first;
            unsigned tolerance = first / 10U;
            if (tolerance < 3U) tolerance = 3U;
            /* A clean exterior requires two clean batches. An initially
             * mixed batch can recover a positive median, never a no-return. */
            no_return = no_return && first == OBSTACLE_NO_RETURN;
            if (first == OBSTACLE_NO_RETURN || (first && difference > tolerance)) filtered = 0U;
            unsigned index = (angle - 35U)/10U;
            (void)obstacle_distance_set(extra, index, filtered);
            if (no_return) (void)obstacle_no_return_set(extra, index);
            extra_mask |= 1U << index;
            scan.prefer_left = !scan.prefer_left;
        }
        else if (scan.stage == 2)
        {
            fine_set(fine, scan.index, no_return ? OBSTACLE_NO_RETURN : filtered);
            robot_state_lock();
            RobotState *out = robot_state_get();
            if (robot_scan_owned(out, request_sequence) &&
                authorization == ultrasonic_authorization_generation())
            {
                memcpy(out->fine_distances, fine, sizeof(fine));
                ++out->scan_progress;
            }
            robot_state_unlock();
        }
        else
        {
            obstacle_distance_set(rays, ray, filtered);
            /* A missed slot may contain intermittent echoes from its first
             * acquisition. Only a new median can replace it on the retry. */
            if (no_return && !scan.retry_pass) (void)obstacle_no_return_set(rays,ray);
            scan.visited |= 1U << ray;
            unsigned count = 0;
            for (unsigned i = 0; i < 13U; ++i)
            {
                if (obstacle_distance_get(rays, i))
                {
                    ++count;
                }
            }
            robot_state_lock();
            RobotState *out = robot_state_get();
            if (robot_scan_owned(out, request_sequence) &&
                authorization == ultrasonic_authorization_generation())
            {
                out->scan_valid_rays = count;
                if (!scan.retry_pass) ++out->scan_progress;
                if (scan.stage == 3 && !out->diagnostic_scan)
                    memcpy(out->scan_distances, rays, sizeof(rays));
            }
            robot_state_unlock();
        }
        scan.count = 0;
        scan.attempts = 0;
        scan.no_returns = 0;
        scan.echo_retry = 0;
        bool bench_edges = ROBOT_MQTT_MANUAL_TEST && s.diagnostic_scan;
        bool found = false;
        unsigned probe_angle = 0;
        while (!found && scan.stage)
        {
            if (!scan.edge_search) ++scan.index;
            /* Publish collected evidence when there is too little time to
             * settle the servo and finish another two batches. */
            if (bench_edges && scan.stage == 2 && scan.index == 5U && !scan.pwm_fault &&
                now - s.scan_started_ms + stopped_delay(200U, true) + 1800U < BENCH_SCAN_LIMIT_MS)
            {
                probe_angle = obstacle_next_edge_probe(rays, extra, extra_mask, scan.prefer_left);
                if (probe_angle)
                {
                    scan.edge_search = 1;
                    break;
                }
            }
            scan.edge_search = 0;
            bool follow_up = scan.stage == 3 && !s.diagnostic_scan;
            bool profiling = !s.diagnostic_scan && ((scan.stage == 2 && scan.index == 5U) ||
                                                    (follow_up && scan.index == OBSTACLE_SCAN_COUNT));
            ObstacleProfile targeted = {0};
            if (profiling)
                targeted = obstacle_targeted_profile(rays, fine, fine_angle(fine_center, 0), follow_up);
            if (scan.stage == 1 && scan.index >= 5U && !s.diagnostic_scan &&
                !scan.pwm_fault && obstacle_profile_analyze(rays).valid)
            {
                fine_center = obstacle_profile_analyze(rays).closest_angle;
                fine_edge_focus = false; /* Mission localisation retains its existing window. */
                scan.stage = 2;
                scan.index = 0;
            }
            else if (scan.stage == 1 && scan.index >= 5U && s.diagnostic_scan)
            {
                scan.stage = 3;
                scan.index = 0;
            }
            else if (scan.stage == 3 && scan.index >= OBSTACLE_SCAN_COUNT && s.diagnostic_scan)
            {
                unsigned retries = scan.pwm_fault || scan.retry_pass ? 0U : obstacle_edge_retry_mask(rays, bench_edges);
                if (retries)
                {
                    /* Unmark only the selected slots so the existing grid
                     * scheduler acquires them again before the fine sweep. */
                    scan.visited &= ~retries;
                    scan.retry_pass = 1;
                }
                else if (bench_edges)
                {
                    scan.stage = 2;
                    scan.index = 4U; /* skip the legacy five-angle window */
                    continue;
                }
                else
                {
                    ObstacleProfile before = obstacle_profile_analyze(rays);
                    fine_center = before.valid ? before.closest_angle : 90U;
                    unsigned edge = scan.pwm_fault ? 0U :
                        obstacle_refinement_center(rays, (request_sequence & 1U) == 0U);
                    fine_edge_focus = edge != 0U;
                    if (fine_edge_focus) fine_center = edge;
                    scan.stage = 2;
                }
                scan.index = 0;
            }
            else if (profiling && targeted.refine_edges && !scan.pwm_fault)
            {
                scan.stage = 3;
                scan.index = 0;
                /* The original fine observations win at duplicate bearings.
                 * Skip those grid positions and every acquired coarse ray. */
                unsigned first = fine_angle(fine_center, 0);
                for (unsigned i = 0; i < OBSTACLE_SCAN_COUNT; ++i)
                {
                    unsigned degrees = 30U + 10U * i;
                    if (degrees >= first && degrees <= first + 20U)
                        scan.visited |= 1U << i;
                }
            }
            else if (profiling || ((scan.stage == 1 || scan.stage == 2) && scan.index >= 5U))
            {
                /* Mission geometry is for inspection and grants no clearance. */
                bool coarse_only = !s.diagnostic_scan;
                ObstacleProfile profile = obstacle_profile_analyze(rays);
                bool all_valid = true;
                unsigned valid_rays = 0;
                for (unsigned i = 0; i < 13U; ++i)
                {
                    if (!obstacle_distance_get(rays, i))
                    {
                        unsigned degrees = 30U + 10U * i;
                        unsigned first = fine_angle(fine_center, 0);
                        if (!coarse_only || i % 3U == 0U ||
                            (follow_up && (degrees < first || degrees > first + 20U))) all_valid = false;
                    }
                    else
                    {
                        ++valid_rays;
                    }
                }
                unsigned fine_closest = 0, fine_closest_angle = fine_center;
                for (unsigned i = 0; !bench_edges && (scan.stage == 2 || follow_up) && i < 5U; ++i)
                {
                    unsigned distance = fine_get(fine, i), a = fine_angle(fine_center, i);
                    if (!distance)
                    {
                        all_valid = false;
                    }
                    unsigned delta = a > fine_center ? a - fine_center : fine_center - a;
                    unsigned best_delta = fine_closest_angle > fine_center ? fine_closest_angle - fine_center : fine_center - fine_closest_angle;
                    if (distance && (!fine_closest || distance < fine_closest ||
                        (distance == fine_closest && delta < best_delta)))
                    {
                        fine_closest = distance;
                        fine_closest_angle = a;
                    }
                }
                if (fine_closest && !fine_edge_focus)
                {
                    profile.closest_cm = fine_closest;
                    profile.closest_angle = fine_closest_angle;
                }
                if (profiling)
                    profile = targeted;
                robot_state_lock();
                RobotState *out = robot_state_get();
                bool current = robot_scan_owned(out, request_sequence) &&
                               authorization == ultrasonic_authorization_generation();
                if (!current)
                {
                    servo_publish_locked(out, 90);
                    out->scan_phase = 0;
                    out->range_valid = 0;
                    out->scan_elapsed_ms = 0;
                    if ((int32_t)(out->auto_scan_next_ms - now) < 600)
                        out->auto_scan_next_ms = now + 600U;
                    if (out->scan_request_sequence == request_sequence)
                    {
                        out->scan_status = SCAN_ABORTED;
                        out->diagnostic_scan = 0;
                        out->profile_ready = out->profile_valid = out->apparent_width_available = 0;
                    }
                    robot_state_unlock();
                    scan.stage = 0;
                    scan.count = 0;
                    angle = 90;

                    ready_ms = now + 200U;
                    break;
                }
                memcpy(out->scan_distances, rays, sizeof(rays));
                out->edge_probe_mask = extra_mask;
                memcpy(out->edge_probe_distances, extra, sizeof(out->edge_probe_distances));
                out->closest_distance_cm = profile.closest_cm;
                out->closest_angle_deg = profile.closest_angle;
                out->apparent_width_cm = coarse_only && !profiling ? 0U : profile.apparent_width_cm;
                out->left_clearance_cm = coarse_only ? 0U : profile.left_clearance_cm;
                out->right_clearance_cm = coarse_only ? 0U : profile.right_clearance_cm;
                out->profile_valid =
                    !coarse_only && current && profile.valid && all_valid && !profile.boundary_open &&
                    out->servo_pwm_status == 1U && !scan.pwm_fault;
                out->width_valid = 0;
                out->apparent_width_available = (!coarse_only || profiling) && profile.apparent_width_available &&
                                                 out->servo_pwm_status == 1U && !scan.pwm_fault;
                out->scan_pwm_fault = scan.pwm_fault;
                out->scan_valid_rays = valid_rays;
                bool complete_coarse = coarse_only && all_valid &&
                                       out->servo_pwm_status == 1U && !scan.pwm_fault;
                out->scan_status = !valid_rays ? SCAN_NO_RETURNS
                                   : out->profile_valid || complete_coarse ? SCAN_COMPLETE
                                                                          : SCAN_PARTIAL;
                if (coarse_only)
                {
                    /* This is a one-shot stop/inspect workflow. No additional
                     * automatic diagnostic sweep may start after this result. */
                    out->auto_scan_enabled = 0;
                    out->auto_scan_state = AUTO_SCAN_OFF;
                }
                out->diagnostic_scan = 0;
                out->profile_timestamp_ms = now;
                uint32_t duration = now - out->scan_started_ms;
                out->scan_duration_ms = duration > 65535U ? 65535U : duration;
                out->scan_elapsed_ms = 0;
                if (current)
                {
                    ++out->profile_sequence;
                }
                out->profile_ready = current;
                out->scan_phase = current ? 2U : 0U;
                servo_publish_locked(out, 90);
                if (out->servo_pwm_status != 1U)
                {
                    out->scan_pwm_fault = 1;
                    out->profile_valid = out->apparent_width_available = 0;
                    out->scan_status = valid_rays ? SCAN_PARTIAL : SCAN_NO_RETURNS;
                }
                out->range_valid = 0;
                robot_state_unlock();
                scan.stage = 0;
                scan.centering = 1;
                scan.count = 0;
                angle = 90;

                ready_ms = now + stopped_delay(200U, s.diagnostic_scan);
                break;
            }
            if (scan.stage == 1)
            {
                ray = coarse[scan.index];
                found = true;
            }
            else if (scan.stage == 3)
            {
                ray = scan.index;
                if (!(scan.visited & (1U << ray)))
                {
                    found = true;
                }
            }
            else if (scan.stage == 2)
            {
                found = true;
            }
        }
        if (scan.stage)
        {
            unsigned next = probe_angle ? probe_angle : scan.stage == 2 ?
                fine_angle(fine_center, scan.index) : 30U + ray * 10U;
            unsigned delta = next > angle ? next - angle : angle - next;

            robot_state_lock();
            RobotState *out = robot_state_get();
            if (robot_scan_owned(out, request_sequence) &&
                authorization == ultrasonic_authorization_generation())
            {
                if (probe_angle || (scan.stage == 2 && scan.index == 0U))
                {
                    /* Publish the actual window, not a clamped/repeated angle.
                     * Coarse medians stay separately available during fine scan. */
                    if (!probe_angle) out->fine_start_offset = fine_angle(fine_center, 0) - 29U;
                    memcpy(out->scan_distances, rays, sizeof(rays));
                }
                angle = next;
                out->scan_phase = scan.stage;
                servo_publish_locked(out, angle);
                if (out->servo_pwm_status != 1U) scan.pwm_fault = 1;
                out->scan_pwm_fault = scan.pwm_fault;
            }
            robot_state_unlock();
            ready_ms = (uint32_t)(buddy4_time_us() / 1000U) + stopped_delay(60U + 2U * delta, s.diagnostic_scan);
        }
        (void)tk_dly_tsk(2);
    }
}
