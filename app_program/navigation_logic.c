#include "navigation_logic.h"
#include "robot_time.h"
#include "robot_hardware.h"
#include "line_follow_test.h"
#include "offline_test.h"
#include "robot_scan.h"
#include "barcode.h"
#include <string.h>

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
    n->search_left = 0;
}

#if !ROBOT_LINE_FOLLOW_TEST
static void begin_recovery(NavigationCore *n, uint32_t now)
{
    n->stage = 0;
    n->line_confirmations = 0;
    enter(n, NAV_RECOVERY, now);
    int sweep = 36;
    emit(n, MOTION_SPEED, 0, n->search_left ? -sweep : sweep, n->search_left ? sweep : -sweep);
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
    static RobotAction armed_barcode_action = ACT_LINE_FOLLOW;
    static uint32_t right_lock_until_ms = 0;

    if (!s->is_running)
    {
        last_known_dir = 0;
        prev_line_state = LINE_UNKNOWN;
        has_armed_barcode = false;
        armed_barcode_action = ACT_LINE_FOLLOW;
        right_lock_until_ms = 0;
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
        prev_line_state = LINE_UNKNOWN;
        has_armed_barcode = false;
        armed_barcode_action = ACT_LINE_FOLLOW;
        right_lock_until_ms = 0;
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
            prev_line_state = LINE_UNKNOWN;
            has_armed_barcode = false;
            armed_barcode_action = ACT_LINE_FOLLOW;
            right_lock_until_ms = 0;
            enter(n, NAV_FOLLOW, now);
            break;

        case NAV_FOLLOW:
        {
            /* Only stop for an obstacle when range_valid is true and reading is fresh */
            if (s->range_valid && robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U &&
                s->front_distance_cm > 0U && s->front_distance_cm <= 25U)
            {
                enter(n, NAV_OBSTACLE_STOP, now);
                emit(n, MOTION_STOP, 0, 0, 0);
                break;
            }

            /* Latch newly decoded barcode so it executes when both line sensors hit the junction */
            if (s->barcode_sequence != n->barcode_sequence)
            {
                n->barcode_sequence = s->barcode_sequence;
                armed_barcode_action = code;
                has_armed_barcode = (code != ACT_LINE_FOLLOW);
            }

            int base = s->base_speed_dcms > 0U ? (int)s->base_speed_dcms / 2 : 70;
            base = clamp_speed(base, 60, 75);

            uint8_t prior_state = prev_line_state;
            if (s->line_state != prev_line_state)
            {
                n->curve_since_ms = now;
                prev_line_state = s->line_state;
            }

            int left_cmd = base;
            int right_cmd = base;
            bool reading_barcode = barcode_is_active();

            if (s->line_state == LINE_UNKNOWN)
            {
                left_cmd = 60;
                right_cmd = 60;
            }
            else if (s->line_state == LINE_ON_TRACK || s->line_state == LINE_JUNCTION)
            {
                /* Both IR sensors lit -> Junction detected: execute the stored barcode action */
                n->since_ms = now;
                if (!reading_barcode && has_armed_barcode)
                {
                    RobotAction action = armed_barcode_action;
                    has_armed_barcode = false;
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
                        left_cmd = base;
                        right_cmd = base;
                    }
                    else
                    {
                        enter(n, NAV_BARCODE, now);
                        s->current_action = action;
                        int angle = action == ACT_TURN_LEFT    ? 900
                                    : action == ACT_TURN_RIGHT ? -900
                                    : action == ACT_UTURN_LEFT ? 1800
                                                               : -1800;
                        emit(n, MOTION_TURN, angle, 0, 0);
                        break;
                    }
                }
                else
                {
                    /* No pending turn barcode -> drive straight through the junction */
                    left_cmd = base;
                    right_cmd = base;
                }
            }
            else if (s->line_state == LINE_RIGHT)
            {
                /* Newly acquired black line on right sensor: slow down symmetrically for 140 ms
                 * so rotational momentum settles without resetting wheel PI integrators */
                if (prior_state == LINE_LOST || prior_state == LINE_UNKNOWN)
                {
                    right_lock_until_ms = now + 140U;
                }
                n->since_ms = now;
                last_known_dir = 2U;
                n->search_left = 0U;

                if ((int32_t)(right_lock_until_ms - now) > 0)
                {
                    left_cmd = 25;
                    right_cmd = 25;
                }
                else
                {
                    /* Settled on right IR sensor -> follow the line forward */
                    left_cmd = base;
                    right_cmd = base;
                }
            }
            else if (s->line_state == LINE_LEFT)
            {
                /* Left IR lit -> gently steer left back onto right sensor without zeroing left PID */
                n->since_ms = now;
                last_known_dir = 1U;
                n->search_left = 1U;
                if (!reading_barcode)
                {
                    left_cmd = 18;
                    right_cmd = 54;
                }
            }
            else /* LINE_LOST: both sensors blank */
            {
                uint32_t lost_ms = (uint32_t)(now - n->since_ms);
                if (reading_barcode)
                {
                    if (lost_ms > 1400U)
                    {
                        begin_recovery(n, now);
                        break;
                    }
                    left_cmd = base - 10;
                    right_cmd = base - 10;
                }
                else
                {
                    if (lost_ms > 550U)
                    {
                        begin_recovery(n, now);
                        break;
                    }
                    /* Smooth arc back toward previous sensor side while keeping both PIDs active */
                    if (last_known_dir == 1U)
                    {
                        left_cmd = 18;
                        right_cmd = 54;
                    }
                    else
                    {
                        left_cmd = 54;
                        right_cmd = 18;
                    }
                }
            }

            emit(n, MOTION_SPEED, 0, clamp_speed(left_cmd, -90, 90),
                 clamp_speed(right_cmd, -90, 90));
            s->current_action = ACT_LINE_FOLLOW;
            break;
        }

        case NAV_BARCODE:
            if (completed(n, s))
            {
                bool turn_right = (s->current_action == ACT_TURN_RIGHT ||
                                   s->current_action == ACT_UTURN_RIGHT);
                last_known_dir = turn_right ? 2U : 1U;
                n->search_left = turn_right ? 0U : 1U;
                begin_recovery(n, now);
            }
            break;

        case NAV_OBSTACLE_STOP:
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
                }
                else
                {
                    last_known_dir = 2U;
                    n->search_left = 0U;
                }
                right_lock_until_ms = now + 140U;
                n->barcode_sequence = s->barcode_sequence;
                prev_line_state = LINE_UNKNOWN;
                enter(n, NAV_FOLLOW, now);
                break;
            }

            n->line_confirmations = 0;
            int sweep = 36;
            if (n->stage == 0U)
            {
                /* Sweep ~105 deg in last_known_dir */
                emit(n, MOTION_SPEED, 0, n->search_left ? -sweep : sweep,
                     n->search_left ? sweep : -sweep);
                if (elapsed >= 3400U)
                {
                    n->stage = 1U;
                    n->since_ms = now;
                }
            }
            else if (n->stage == 1U)
            {
                /* Sweep ~210 deg across center to ~105 deg on the opposite side */
                emit(n, MOTION_SPEED, 0, n->search_left ? sweep : -sweep,
                     n->search_left ? -sweep : sweep);
                if (elapsed >= 6800U)
                {
                    n->stage = 2U;
                    n->since_ms = now;
                }
            }
            else if (n->stage == 2U)
            {
                /* Return ~105 deg to center heading before forward creep */
                emit(n, MOTION_SPEED, 0, n->search_left ? -sweep : sweep,
                     n->search_left ? sweep : -sweep);
                if (elapsed >= 3400U)
                {
                    n->stage = 3U;
                    n->since_ms = now;
                }
            }
            else
            {
                /* Creep forward briefly to bridge line gaps, then repeat wide sweep */
                emit(n, MOTION_SPEED, 0, 45, 45);
                if (elapsed >= 500U)
                {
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