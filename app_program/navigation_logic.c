#include "navigation_logic.h"
#include "robot_time.h"
#include "robot_hardware.h"
#include "line_follow_test.h"
#include "offline_test.h"
#include "robot_scan.h"
#include "barcode.h"
#include <stdlib.h>
#include <string.h>

/* 0 = Right-sensor tracking (GP6 rides on black line, GP2 on white to the left)
 * 1 = Straddle tracking (black line sits in the white gap between GP2 and GP6) */
#ifndef LINE_PID_STRADDLE_MODE
#define LINE_PID_STRADDLE_MODE 0
#endif

#define LINE_PID_KP 18000U
#define LINE_PID_KI 4000U
#define LINE_PID_KD 300U
#define RECOVERY_SWEEP_DCMS 50
#define BARCODE_TURN_90_DDEG 830
#define BARCODE_TURN_180_DDEG 1660
#define BARCODE_TURN_SPEED_DCMS 55
#define BARCODE_CATCH_90_MIN_MM 55   /* ~47 deg: past original tape before catching 90 deg branch */
#define BARCODE_CATCH_180_MIN_MM 145 /* ~125 deg: past 90 deg branch before catching 180 deg line */

static int clamp_speed(int v, int low, int high)
{
    return v < low ? low : v > high ? high : v;
}

static void emit(NavigationCore *n, unsigned mode, int value, int left, int right)
{
    if (mode == MOTION_SPEED && n->request.mode == mode && n->request.left_dcms == left &&
        n->request.right_dcms == right)
    {
        return;
    }
    ++n->request.sequence;
    n->request.mode = mode;
    n->request.left_dcms = left;
    n->request.right_dcms = right;
    n->request.distance_mm = mode == MOTION_DISTANCE ? value : 0;
    n->request.angle_ddeg = mode == MOTION_TURN ? value : 0;
    n->request.speed_dcms = 75;
}

static void enter(NavigationCore *n, unsigned state, uint32_t now)
{
    n->state = state;
    n->since_ms = now;
    n->curve_since_ms = now;
    n->line_confirmations = 0;
}

void navigation_core_init(NavigationCore *n)
{
    memset(n, 0, sizeof(*n));
    pid_reset(&n->line_pid);
    n->search_left = 0;
}

#if !ROBOT_LINE_FOLLOW_TEST
static void begin_recovery(NavigationCore *n, uint32_t now)
{
    n->stage = 0;
    n->line_confirmations = 0;
    enter(n, NAV_RECOVERY, now);
    int sweep = RECOVERY_SWEEP_DCMS;
    emit(n, MOTION_SPEED, 0, n->search_left ? -sweep : sweep, n->search_left ? sweep : -sweep);
}

__attribute__((unused)) static void recover_next(NavigationCore *n, uint32_t now)
{
    int angle = n->search_left ? 200 : -200;
    ++n->stage;
    switch (n->stage)
    {
    case 1:
        emit(n, MOTION_TURN, angle, 0, 0);
        break;
    case 2:
        emit(n, MOTION_DISTANCE, 100, 0, 0);
        break;
    case 3:
        emit(n, MOTION_TURN, -2 * angle, 0, 0);
        break;
    case 4:
        emit(n, MOTION_DISTANCE, 100, 0, 0);
        break;
    case 5:
        emit(n, MOTION_TURN, angle, 0, 0);
        break;
    default:
        emit(n, MOTION_STOP, 0, 0, 0);
        enter(n, NAV_FAULT, now);
        break;
    }
}

static bool completed(NavigationCore *n, const RobotState *s)
{
    return s->motion_sequence == n->request.sequence && !s->motion_busy;
}

static void bypass_next(NavigationCore *n, uint32_t now)
{
    int turn = n->left_side ? 900 : -900;
    switch (n->stage)
    {
    case 0:
        emit(n, MOTION_TURN, turn, 0, 0);
        break;
    case 1:
        emit(n, MOTION_DISTANCE, (int)n->offset_mm, 0, 0);
        break;
    case 2:
        emit(n, MOTION_TURN, -turn, 0, 0);
        break;
    case 3:
        emit(n, MOTION_DISTANCE, 600, 0, 0);
        break;
    case 4:
        emit(n, MOTION_TURN, -turn, 0, 0);
        break;
    case 5:
        emit(n, MOTION_DISTANCE, (int)n->offset_mm, 0, 0);
        break;
    case 6:
        emit(n, MOTION_TURN, turn, 0, 0);
        break;
    default:
        begin_recovery(n, now);
        break;
    }
}
#endif

void navigation_core_step(NavigationCore *n, RobotState *s, RobotAction code, uint32_t now)
{
#if ROBOT_LINE_FOLLOW_TEST
    (void)code;
    if (!robot_line_test_permitted(s, now))
    {
        emit(n, MOTION_STOP, 0, 0, 0);
        if (s->is_running)
        {
            s->is_running = 0;
            s->safety_stop = 1;
            s->current_action = ACT_STOP;
        }
        enter(n, s->offline_phase == OFFLINE_DONE || (s->safety_stop && s->offline_phase == OFFLINE_RUN)
                     ? NAV_LINE_TEST_DONE : NAV_LINE_TEST_READY, now);
    }
    else
    {
        int base = ROBOT_LINE_TEST_SPEED_DCMS;
        int steer = s->line_state == LINE_LEFT ? -base / 2 :
                    s->line_state == LINE_RIGHT ? base / 2 : 0;
        int left = base + steer, right = base - steer;
        emit(n, MOTION_SPEED, 0, clamp_speed(left, -50, 50), clamp_speed(right, -50, 50));
        enter(n, NAV_LINE_TEST_RUN, now);
        s->current_action = ACT_LINE_FOLLOW;
    }
    s->nav_state = n->state;
#else
    static uint8_t last_known_dir = 0; /* 0 = unknown, 1 = left, 2 = right */
    static uint8_t prev_line_state = LINE_UNKNOWN;
    static bool has_armed_barcode = false;
    static uint8_t armed_barcode_id = ROBOT_BARCODE_NONE;
    static RobotAction active_barcode_action = ACT_LINE_FOLLOW;
    static RobotAction armed_barcode_action = ACT_LINE_FOLLOW;
    static int32_t turn_start_left_mm = 0;
    static int32_t turn_start_right_mm = 0;
    static uint8_t bypass_last_ir_dir = 0;
    static uint32_t right_lock_until_ms = 0;
    static uint8_t recovery_cycles = 0;
#if !LINE_PID_STRADDLE_MODE
    static bool straight_ref_valid = false;
    static int32_t straight_left_mm = 0;
    static int32_t straight_right_mm = 0;
#endif

    if (!s->is_running || s->safety_stop || s->motion_failed)
    {
#if ROBOT_WIDTH_PROBE
        if (s->width_probe_active)
        {
            /* Say why the probe ended (motion fault, GP21, safety stop). */
            width_probe_abort(&n->probe, &n->request, s->motion_failed ? WPR_MOTION : WPR_STOPPED, now);
            s->width_probe_state = n->probe.state;
            s->width_probe_reason = n->probe.reason;
            ++s->width_probe_result_seq;
            s->apparent_width_available = s->width_valid = s->profile_valid = 0;
            s->scan_status = SCAN_PARTIAL;
        }
#endif
        s->width_probe_active = 0; /* no probe moves outside a running probe */
#if ROBOT_OBSTACLE_BYPASS
        if (s->bypass_active)
        {
            obstacle_bypass_abort(&n->bypass, &n->request, BPR_STOPPED, now);
            s->bypass_state = n->bypass.state;
            s->bypass_reason = n->bypass.reason;
        }
#endif
        s->bypass_active = 0;
    }
    if (!s->is_running)
    {
        last_known_dir = 0;
        bypass_last_ir_dir = 0;
        prev_line_state = LINE_UNKNOWN;
        has_armed_barcode = false;
        armed_barcode_id = ROBOT_BARCODE_NONE;
        active_barcode_action = ACT_LINE_FOLLOW;
        armed_barcode_action = ACT_LINE_FOLLOW;
        right_lock_until_ms = 0;
        recovery_cycles = 0;
#if !LINE_PID_STRADDLE_MODE
        straight_ref_valid = false;
#endif
        pid_reset(&n->line_pid);
        n->line_error_milli = 0;
        n->last_step_ms = now;
        if (n->state != NAV_DISARMED)
        {
            emit(n, MOTION_STOP, 0, 0, 0);
        }
        enter(n, NAV_DISARMED, now);
        n->barcode_sequence = s->barcode_sequence;
    }
    else if (s->safety_stop || s->motion_failed)
    {
        last_known_dir = 0;
        bypass_last_ir_dir = 0;
        prev_line_state = LINE_UNKNOWN;
        has_armed_barcode = false;
        armed_barcode_id = ROBOT_BARCODE_NONE;
        active_barcode_action = ACT_LINE_FOLLOW;
armed_barcode_action = ACT_LINE_FOLLOW;
        right_lock_until_ms = 0;
        recovery_cycles = 0;
#if !LINE_PID_STRADDLE_MODE
        straight_ref_valid = false;
#endif
        pid_reset(&n->line_pid);
        n->line_error_milli = 0;
        n->last_step_ms = now;
        if (n->state != NAV_FAULT)
        {
            emit(n, MOTION_STOP, 0, 0, 0);
        }
        enter(n, NAV_FAULT, now);
    }
    else
    {
        switch (n->state)
        {
        case NAV_DISARMED:
        case NAV_READY:
            last_known_dir = 0;
            bypass_last_ir_dir = 0;
            prev_line_state = LINE_UNKNOWN;
            has_armed_barcode = false;
            armed_barcode_id = ROBOT_BARCODE_NONE;
            active_barcode_action = ACT_LINE_FOLLOW;
armed_barcode_action = ACT_LINE_FOLLOW;
            right_lock_until_ms = 0;
            recovery_cycles = 0;
#if !LINE_PID_STRADDLE_MODE
            straight_ref_valid = false;
#endif
            pid_reset(&n->line_pid);
            n->line_error_milli = 0;
            n->last_step_ms = now;
#if ROBOT_WIDTH_PROBE
            /* Stationary width test: GP20 with a box already within the
             * probe's range ahead measures it where the car stands, without
             * line following (docs/WIDTH_PROBE.md). Wait up to 0.5 s for a
             * fresh range before deciding. */
            if (n->state == NAV_DISARMED)
            {
                enter(n, NAV_READY, now);
                emit(n, MOTION_STOP, 0, 0, 0);
                break;
            }
            {
                bool fresh = s->range_valid && robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U &&
                             s->front_distance_cm > 0U;
                if (fresh && s->front_distance_cm * 10U <= WP_START_MAX_MM)
                {
                    enter(n, NAV_OBSTACLE_STOP, now);
                    emit(n, MOTION_STOP, 0, 0, 0);
                    break;
                }
                if (!fresh && (uint32_t)(now - n->since_ms) < 500U) break;
            }
#endif
            enter(n, NAV_FOLLOW, now);
            break;

        case NAV_FOLLOW:
        {
            /* Only stop for an obstacle when range_valid is true and reading is fresh */
            if (s->range_valid && robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U &&
                s->front_distance_cm > 0U && s->front_distance_cm <= 25U)
            {
                right_lock_until_ms = 0;
#if !LINE_PID_STRADDLE_MODE
                straight_ref_valid = false;
#endif
                pid_reset(&n->line_pid);
                n->line_error_milli = 0;
                enter(n, NAV_OBSTACLE_STOP, now);
                emit(n, MOTION_STOP, 0, 0, 0);
                break;
            }

            /* Latch newly decoded barcode and allow live MQTT remapping until junction arrives */
            if (s->barcode_sequence != n->barcode_sequence)
            {
                n->barcode_sequence = s->barcode_sequence;
                armed_barcode_id = (uint8_t)s->last_barcode;
                armed_barcode_action = code;
                has_armed_barcode = (code != ACT_LINE_FOLLOW);
            }
            else if (has_armed_barcode && armed_barcode_id == (uint8_t)s->last_barcode)
            {
                armed_barcode_action = code;
                has_armed_barcode = (code != ACT_LINE_FOLLOW);
            }

            int base = s->base_speed_dcms > 0U ? (int)s->base_speed_dcms / 2 : 65;
            base = clamp_speed(base, 55, 65);

            uint8_t prior_state = prev_line_state;
            if (s->line_state != prev_line_state)
            {
                n->curve_since_ms = now;
                prev_line_state = s->line_state;
            }

            uint32_t dt_ms = n->last_step_ms ? (uint32_t)(now - n->last_step_ms) : 20U;
            if (dt_ms == 0U || dt_ms > 200U)
            {
                dt_ms = 20U;
            }
            n->last_step_ms = now;

            bool at_junction = (s->line_state == LINE_ON_TRACK ||
                                s->line_state == LINE_JUNCTION ||
                                (s->line_left && s->line_right));

            if (s->line_state == LINE_UNKNOWN)
            {
#if !LINE_PID_STRADDLE_MODE
                straight_ref_valid = false;
#endif
                pid_reset(&n->line_pid);
                n->line_error_milli = 0;
                emit(n, MOTION_SPEED, 0, base, base);
                s->current_action = ACT_LINE_FOLLOW;
                break;
            }

            if (at_junction)
            {
                /* Both IR sensors lit -> Junction detected: execute stored barcode action */
                n->since_ms = now;
                right_lock_until_ms = 0;
#if !LINE_PID_STRADDLE_MODE
                straight_ref_valid = false;
#endif
                pid_reset(&n->line_pid);
                n->line_error_milli = 0;

                if (has_armed_barcode)
                {
                    RobotAction action = armed_barcode_action;
                    has_armed_barcode = false;
                    armed_barcode_id = ROBOT_BARCODE_NONE;
                    active_barcode_action = ACT_LINE_FOLLOW;
armed_barcode_action = ACT_LINE_FOLLOW;

                    if (action == ACT_STOP)
                    {
                        s->is_running = 0;
                        s->current_action = ACT_STOP;
                        emit(n, MOTION_STOP, 0, 0, 0);
                        break;
                    }
                    if (action == ACT_STRAIGHT)
                    {
                        s->current_action = ACT_STRAIGHT;
                        emit(n, MOTION_SPEED, 0, base, base);
                        break;
                    }
                    enter(n, NAV_BARCODE, now);
                    n->stage = 0;
                    active_barcode_action = action;
                    s->current_action = action;
                    /* Advance 45 mm so wheel axle sits over the junction before turning */
                    emit(n, MOTION_DISTANCE, 45, 0, 0);
                    n->request.speed_dcms = BARCODE_TURN_SPEED_DCMS;
                    break;
                }

                emit(n, MOTION_SPEED, 0, base, base);
                s->current_action = ACT_LINE_FOLLOW;
                break;
            }

            if (s->line_state == LINE_RIGHT)
            {
                if (prior_state == LINE_LOST || prior_state == LINE_UNKNOWN)
                {
                    right_lock_until_ms = now + 100U;
#if !LINE_PID_STRADDLE_MODE
                    straight_ref_valid = false;
#endif
                }
                n->since_ms = now;
#if !LINE_PID_STRADDLE_MODE
                pid_reset(&n->line_pid);
                n->line_error_milli = 0;
                if ((int32_t)(right_lock_until_ms - now) > 0)
                {
                    last_known_dir = 2U;
                    n->search_left = 0U;
                    emit(n, MOTION_SPEED, 0, 35, 35);
                }
                else
                {
                    /* Trim wheel targets using encoder distance so the car drives dead-straight
                     * and knows which side it drifted off if GP6 leaves the tape. */
                    if (!straight_ref_valid)
                    {
                        straight_left_mm = s->left_distance_mm;
                        straight_right_mm = s->right_distance_mm;
                        straight_ref_valid = true;
                    }
                    int32_t dl = s->left_distance_mm - straight_left_mm;
                    int32_t dr = s->right_distance_mm - straight_right_mm;
                    int32_t drift = dl - dr; /* > 0 means left wheel ran ahead (drifted right) */

                    if (drift > 2)
                    {
                        last_known_dir = 1U;
                        n->search_left = 1U;
                    }
                    else
                    {
                        last_known_dir = 2U;
                        n->search_left = 0U;
                    }

                    int trim = clamp_speed((int)(drift * 2), -12, 12);
                    int left_cmd = clamp_speed(base - trim, 25, 80);
                    int right_cmd = clamp_speed(base + trim, 25, 80);
                    emit(n, MOTION_SPEED, 0, left_cmd, right_cmd);
                }
                s->current_action = ACT_LINE_FOLLOW;
                break;
#else
                last_known_dir = 2U;
                n->search_left = 0U;
#endif
            }

#if !LINE_PID_STRADDLE_MODE
            straight_ref_valid = false;
#endif
            int32_t raw_error = 0;
            if (s->line_state == LINE_LEFT)
            {
                right_lock_until_ms = 0;
                n->since_ms = now;
                last_known_dir = 1U;
                n->search_left = 1U;
                raw_error = -1000; /* Line is left -> steer left (left < right) */
            }
            else if (s->line_state == LINE_RIGHT)
            {
                /* Only reached when LINE_PID_STRADDLE_MODE == 1 */
                raw_error = 1000;
            }
            else /* LINE_LOST: both sensors blank */
            {
#if LINE_PID_STRADDLE_MODE
                n->since_ms = now;
                pid_reset(&n->line_pid);
                n->line_error_milli = 0;
                emit(n, MOTION_SPEED, 0, base, base);
                s->current_action = ACT_LINE_FOLLOW;
                break;
#else
                uint32_t lost_ms = (uint32_t)(now - n->since_ms);
                if (lost_ms > 900U)
                {
                    right_lock_until_ms = 0;
                    recovery_cycles = 0;
                    pid_reset(&n->line_pid);
                    n->line_error_milli = 0;
                    begin_recovery(n, now);
                    break;
                }
                raw_error = (last_known_dir == 1U) ? -1100 : 1100;
#endif
            }

            /* Fast half-step smoothing gives immediate response while keeping kd clean */
            n->line_error_milli = (n->line_error_milli + raw_error) / 2;

            PIDConfig line_cfg = {
                LINE_PID_KP,
                LINE_PID_KI,
                LINE_PID_KD,
                -28000,
                28000
            };
            int32_t steer_milli = pid_update(&n->line_pid, &line_cfg,
                                             n->line_error_milli, dt_ms * 1000U);
            int steer_dcms = steer_milli >= 0
                                 ? (int)((steer_milli + 500) / 1000)
                                 : -(int)((-steer_milli + 500) / 1000);

            int eff_base = base - abs(steer_dcms) / 2;
            if (eff_base < 45)
            {
                eff_base = 45;
            }
            /* Keep inner wheel >= 25 dcms so neither wheel stalls mid-curve */
            int left_cmd = clamp_speed(eff_base + steer_dcms, 25, 80);
            int right_cmd = clamp_speed(eff_base - steer_dcms, 25, 80);

            emit(n, MOTION_SPEED, 0, left_cmd, right_cmd);
            s->current_action = ACT_LINE_FOLLOW;
            break;
        }

        case NAV_BARCODE:
        {
            s->current_action = active_barcode_action;

            if (n->stage == 0U)
            {
                if (!completed(n, s))
                {
                    break;
                }
                int angle = 0;
                if (active_barcode_action == ACT_TURN_LEFT)
                {
                    angle = BARCODE_TURN_90_DDEG;
                }
                else if (active_barcode_action == ACT_TURN_RIGHT)
                {
                    angle = -BARCODE_TURN_90_DDEG;
                }
                else if (active_barcode_action == ACT_UTURN_LEFT)
                {
                    angle = BARCODE_TURN_180_DDEG;
                }
                else if (active_barcode_action == ACT_UTURN_RIGHT)
                {
                    angle = -BARCODE_TURN_180_DDEG;
                }
                else
                {
                    /* Never default an unexpected action to a U-turn */
                    active_barcode_action = ACT_LINE_FOLLOW;
                    s->current_action = ACT_LINE_FOLLOW;
                    enter(n, NAV_FOLLOW, now);
                    break;
                }

                n->stage = 1U;
                turn_start_left_mm = s->left_distance_mm;
                turn_start_right_mm = s->right_distance_mm;
                emit(n, MOTION_TURN, angle, 0, 0);
                n->request.speed_dcms = BARCODE_TURN_SPEED_DCMS;
                break;
            }

            /* Stage 1: stop early as soon as IR catches the target branch/return line */
            bool is_uturn = (active_barcode_action == ACT_UTURN_LEFT ||
                             active_barcode_action == ACT_UTURN_RIGHT);
            int32_t arc_mm = (abs(s->left_distance_mm - turn_start_left_mm) +
                              abs(s->right_distance_mm - turn_start_right_mm)) / 2;
            int32_t min_catch_mm = is_uturn ? BARCODE_CATCH_180_MIN_MM : BARCODE_CATCH_90_MIN_MM;
            bool sees_line = (s->line_state != LINE_LOST && s->line_state != LINE_UNKNOWN);

            if ((arc_mm >= min_catch_mm && sees_line) || completed(n, s))
            {
                bool turn_right = (active_barcode_action == ACT_TURN_RIGHT ||
                                   active_barcode_action == ACT_UTURN_RIGHT);
                last_known_dir = turn_right ? 2U : 1U;
                n->search_left = turn_right ? 0U : 1U;
                n->barcode_sequence = s->barcode_sequence;
                active_barcode_action = ACT_LINE_FOLLOW;
                recovery_cycles = 0;
#if !LINE_PID_STRADDLE_MODE
                straight_ref_valid = false;
#endif
                pid_reset(&n->line_pid);
                n->line_error_milli = 0;
                n->last_step_ms = now;

                if (sees_line)
                {
                    right_lock_until_ms = (s->line_state == LINE_RIGHT) ? (now + 100U) : 0U;
                    prev_line_state = LINE_UNKNOWN;
                    emit(n, MOTION_SPEED, 0, 35, 35);
                    enter(n, NAV_FOLLOW, now);
                }
                else
                {
                    right_lock_until_ms = 0;
                    begin_recovery(n, now);
                }
            }
            break;
        }
        case NAV_OBSTACLE_STOP:
#if ROBOT_WIDTH_PROBE
            if (s->motor_stopped && completed(n, s))
            {
                width_probe_start(&n->probe, s, now);
                s->width_probe_active = 1;
                s->width_probe_state = n->probe.state;
                s->width_probe_reason = WPR_NONE;
                s->apparent_width_available = 0;
                s->width_valid = 0;
                s->scan_status = SCAN_ACQUIRING;
                enter(n, NAV_SCAN, now);
            }
            else if ((uint32_t)(now - n->since_ms) > 1000U)
            {
                enter(n, NAV_FAULT, now);
            }
            break;
#elif ROBOT_OBSTACLE_BYPASS
            /* No width probe: bypass on the assumed edges straight away. */
            if (s->motor_stopped && completed(n, s))
            {
                ObstacleBypassInput in;
                obstacle_bypass_default_input(&in);
                obstacle_bypass_start(&n->bypass, &in, now);
                s->bypass_active = 1;
                s->bypass_state = n->bypass.state;
                s->bypass_reason = BPR_NONE;
                enter(n, NAV_BYPASS, now);
            }
            else if ((uint32_t)(now - n->since_ms) > 1000U)
            {
                enter(n, NAV_FAULT, now);
            }
            break;
#endif
            if (s->motor_stopped && completed(n, s))
            {
                n->profile_sequence = s->profile_sequence;
                ++s->scan_request_sequence;
                s->profile_ready = 0;
                s->scan_status = SCAN_QUEUED;
                s->scan_progress = 0;
                s->scan_targeted = 0;
                s->fine_start_offset = 0;
                memset(s->fine_distances, 0, sizeof(s->fine_distances));
                enter(n, NAV_SCAN, now);
            }
            else if ((uint32_t)(now - n->since_ms) > 1000U)
            {
                enter(n, NAV_FAULT, now);
            }
            break;

        case NAV_SCAN:
#if ROBOT_WIDTH_PROBE
        {
            WidthProbeState st = width_probe_step(&n->probe, s, &n->request, now);
            s->width_probe_state = st;
            if (st != WP_DONE && st != WP_FAILED) break;
            /* Section 1 of the bypass work: publish the width and stop, so it
             * can be read and checked on the dashboard. */
            s->width_probe_active = 0;
            s->width_probe_reason = n->probe.reason;
            ++s->width_probe_result_seq;
            if (st == WP_DONE)
            {
                bool side0_right = width_probe_side0_is_right(&n->probe);
                /* True edge positions (beam spill taken off at each edge's range). */
                unsigned e0 = n->probe.edge_mm[0] > 0 ? (unsigned)((n->probe.edge_mm[0] + 5) / 10) : 0U;
                unsigned e1 = n->probe.edge_mm[1] > 0 ? (unsigned)((n->probe.edge_mm[1] + 5) / 10) : 0U;
                s->apparent_width_cm = (unsigned)((n->probe.width_mm + 5) / 10);
                s->apparent_width_available = 1;
                s->width_valid = 1;
                s->profile_valid = 1;
                s->closest_distance_cm = (unsigned)(n->probe.start_range_mm / 10);
                s->closest_angle_deg = 90;
                s->right_clearance_cm = side0_right ? e0 : e1;
                s->left_clearance_cm = side0_right ? e1 : e0;
                s->scan_status = SCAN_COMPLETE;
#if ROBOT_OBSTACLE_BYPASS
                /* Section 2: drive round the box on the shorter side and
                 * rejoin the line (obstacle_bypass.c). */
                ObstacleBypassInput in;
                obstacle_bypass_default_input(&in);
                in.edges_known = true;
                in.edge_mm[0] = n->probe.edge_mm[0];
                in.edge_mm[1] = n->probe.edge_mm[1];
                in.width_mm = n->probe.width_mm;
                in.y_mm = n->probe.y_mm;
                in.turn90_ddeg = n->probe.turn90_ddeg;
                in.odom_permille = n->probe.odom_permille;
                obstacle_bypass_start(&n->bypass, &in, now);
                s->bypass_active = 1;
                s->bypass_state = n->bypass.state;
                s->bypass_reason = BPR_NONE;
                emit(n, MOTION_STOP, 0, 0, 0);
                enter(n, NAV_BYPASS, now);
                break;
#endif
            }
            else
            {
                s->apparent_width_available = 0;
                s->width_valid = 0;
                s->profile_valid = 0;
                s->scan_status = SCAN_PARTIAL;

                /* Obstacle gone / false trigger (reason 2: nothing within 80 cm):
                 * stay armed and resume line following instead of disarming. */
                bool clear_ahead = !s->range_valid || s->front_distance_cm == 0U ||
                                   s->front_distance_cm > 25U;
                if (n->probe.reason == 2U || clear_ahead)
                {
                    right_lock_until_ms = 0;
                    recovery_cycles = 0;
#if !LINE_PID_STRADDLE_MODE
                    straight_ref_valid = false;
#endif
                    pid_reset(&n->line_pid);
                    n->line_error_milli = 0;
                    n->last_step_ms = now;
                    prev_line_state = LINE_UNKNOWN;
                    s->current_action = ACT_LINE_FOLLOW;
                    if (s->line_state != LINE_LOST && s->line_state != LINE_UNKNOWN)
                    {
                        enter(n, NAV_FOLLOW, now);
                    }
                    else
                    {
                        begin_recovery(n, now);
                    }
                    break;
                }
#if ROBOT_OBSTACLE_BYPASS
                /* Real obstacle still ahead when width probe failed:
                 * fall back to obstacle bypass on default edges instead of disarming. */
                ObstacleBypassInput in;
                obstacle_bypass_default_input(&in);
                obstacle_bypass_start(&n->bypass, &in, now);
                s->bypass_active = 1;
                s->bypass_state = n->bypass.state;
                s->bypass_reason = BPR_NONE;
                emit(n, MOTION_STOP, 0, 0, 0);
                enter(n, NAV_BYPASS, now);
                break;
#endif
            }
            emit(n, MOTION_STOP, 0, 0, 0);
            s->is_running = 0;
            s->current_action = ACT_STOP;
            enter(n, NAV_DISARMED, now);
            break;
        }
#endif
            if (s->profile_ready && s->profile_sequence != n->profile_sequence)
            {
                if (s->scan_targeted || s->scan_progress == 5U)
                {
                    emit(n, MOTION_STOP, 0, 0, 0);
                    s->is_running = 0;
                    s->safety_stop = 1;
                    s->current_action = ACT_STOP;
                    enter(n, NAV_DISARMED, now);
                    break;
                }
                unsigned clearance = ROBOT_BODY_WIDTH_MM / 10U + 15U;
                if (!s->profile_valid ||
                    (s->left_clearance_cm < clearance && s->right_clearance_cm < clearance))
                {
                    enter(n, NAV_FAULT, now);
                    break;
                }
                n->left_side = s->left_clearance_cm >= s->right_clearance_cm;
                unsigned width_half_mm = s->apparent_width_cm ? (unsigned)s->apparent_width_cm * 5U : 0U;
                unsigned detour_mm = ROBOT_BODY_WIDTH_MM / 2U + width_half_mm + 150U;
                n->offset_mm = detour_mm > 450U ? 450U : detour_mm;
                n->stage = 0;
                enter(n, NAV_BYPASS, now);
                bypass_next(n, now);
            }
            else if ((uint32_t)(now - n->since_ms) > 10000U)
            {
                enter(n, NAV_FAULT, now);
            }
            break;

        case NAV_BYPASS:
#if ROBOT_OBSTACLE_BYPASS
        {
            /* Remember which IR sensor last saw the black tape while bypassing */
            if (s->line_left && !s->line_right)
            {
                bypass_last_ir_dir = 1U;
            }
            else if (s->line_right)
            {
                bypass_last_ir_dir = 2U;
            }

            ObstacleBypassState st = obstacle_bypass_step(&n->bypass, s, &n->request, now);
            s->bypass_state = st;
            if (st != BP_DONE && st != BP_FAILED) break;
            s->bypass_active = 0;
            s->bypass_reason = n->bypass.reason;

            has_armed_barcode = false;
            armed_barcode_id = ROBOT_BARCODE_NONE;
            active_barcode_action = ACT_LINE_FOLLOW;
armed_barcode_action = ACT_LINE_FOLLOW;
            recovery_cycles = 0;
            n->barcode_sequence = s->barcode_sequence;
#if !LINE_PID_STRADDLE_MODE
            straight_ref_valid = false;
#endif
            pid_reset(&n->line_pid);
            n->line_error_milli = 0;
            n->last_step_ms = now;
            prev_line_state = LINE_UNKNOWN;
            s->current_action = ACT_LINE_FOLLOW;

            if (st == BP_DONE || (s->line_state != LINE_LOST && s->line_state != LINE_UNKNOWN))
            {
                last_known_dir = (s->line_left && !s->line_right) ? 1U
                                 : s->line_right                  ? 2U
                                 : bypass_last_ir_dir             ? bypass_last_ir_dir
                                                                  : 2U;
                n->search_left = (last_known_dir == 1U);
                bypass_last_ir_dir = 0;
                right_lock_until_ms = (s->line_state == LINE_RIGHT) ? (now + 100U) : 0U;
                enter(n, NAV_FOLLOW, now);
            }
            else
            {
                /* Bypass stopped after/near the tape without landing squarely on it:
                 * stay armed and sweep with line recovery to find the black line back. */
                last_known_dir = bypass_last_ir_dir ? bypass_last_ir_dir : 2U;
                n->search_left = (last_known_dir == 1U);
                bypass_last_ir_dir = 0;
                right_lock_until_ms = 0;
                begin_recovery(n, now);
            }
            break;
        }
#endif
            if (completed(n, s))
            {
                ++n->stage;
                bypass_next(n, now);
            }
            break;

        case NAV_RECOVERY:
        {
            bool sees_line = (s->line_state != LINE_LOST && s->line_state != LINE_UNKNOWN);
            uint32_t elapsed = (uint32_t)(now - n->since_ms);

            if (sees_line)
            {
                if (s->line_left && !s->line_right)
                {
                    last_known_dir = 1U;
                    n->search_left = 1U;
                    right_lock_until_ms = 0;
                }
                else
                {
                    last_known_dir = 2U;
                    n->search_left = 0U;
                    right_lock_until_ms = now + 100U;
                }
                recovery_cycles = 0;
#if !LINE_PID_STRADDLE_MODE
                straight_ref_valid = false;
#endif
                pid_reset(&n->line_pid);
                n->line_error_milli = 0;
                n->last_step_ms = now;
                prev_line_state = LINE_UNKNOWN;
                enter(n, NAV_FOLLOW, now);
                break;
            }

            /* Stop cleanly for an obstacle <= 25 cm instead of timing out the motion gate */
            if (s->range_valid && robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U &&
                s->front_distance_cm > 0U && s->front_distance_cm <= 25U)
            {
                right_lock_until_ms = 0;
                recovery_cycles = 0;
#if !LINE_PID_STRADDLE_MODE
                straight_ref_valid = false;
#endif
                pid_reset(&n->line_pid);
                n->line_error_milli = 0;
                enter(n, NAV_OBSTACLE_STOP, now);
                emit(n, MOTION_STOP, 0, 0, 0);
                break;
            }

            n->line_confirmations = 0;
            int sweep = RECOVERY_SWEEP_DCMS;
            if (n->stage == 0U)
            {
                /* Sweep ~100 deg in last_known_dir */
                emit(n, MOTION_SPEED, 0, n->search_left ? -sweep : sweep,
                     n->search_left ? sweep : -sweep);
                if (elapsed >= 2400U)
                {
                    n->stage = 1U;
                    n->since_ms = now;
                }
            }
            else if (n->stage == 1U)
            {
                /* Sweep ~200 deg across center to ~100 deg on the opposite side */
                emit(n, MOTION_SPEED, 0, n->search_left ? sweep : -sweep,
                     n->search_left ? -sweep : sweep);
                if (elapsed >= 4800U)
                {
                    n->stage = 2U;
                    n->since_ms = now;
                }
            }
            else if (n->stage == 2U)
            {
                /* Return ~100 deg to center heading before repositioning */
                emit(n, MOTION_SPEED, 0, n->search_left ? -sweep : sweep,
                     n->search_left ? sweep : -sweep);
                if (elapsed >= 2400U)
                {
                    n->stage = 3U;
                    n->since_ms = now;
                }
            }
            else
            {
                /* Pull back onto an overshot line twice, then step forward once to stay anchored */
                int nudge = (recovery_cycles < 2U) ? -45 : 45;
                emit(n, MOTION_SPEED, 0, nudge, nudge);
                if (elapsed >= 400U)
                {
                    recovery_cycles = (uint8_t)((recovery_cycles + 1U) % 3U);
                    n->stage = 0U;
                    n->since_ms = now;
                }
            }
            break;
        }

        case NAV_FAULT:
            last_known_dir = 0;
            prev_line_state = LINE_UNKNOWN;
            right_lock_until_ms = 0;
            recovery_cycles = 0;
#if !LINE_PID_STRADDLE_MODE
            straight_ref_valid = false;
#endif
            pid_reset(&n->line_pid);
            n->line_error_milli = 0;
            n->last_step_ms = now;
            s->motion_failed = 0;
            s->safety_stop = 0;
            enter(n, NAV_FOLLOW, now);
            break;

        default:
            enter(n, NAV_FOLLOW, now);
            break;
        }
    }

    if (n->state == NAV_FAULT)
    {
        s->is_running = 0;
        s->safety_stop = 1;
        emit(n, MOTION_STOP, 0, 0, 0);
    }
    s->nav_state = n->state;
#endif
}