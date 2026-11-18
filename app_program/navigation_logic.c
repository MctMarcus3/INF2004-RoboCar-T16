#include "navigation_logic.h"
#include "robot_time.h"
#include "robot_hardware.h"
#include "line_follow_test.h"
#include "offline_test.h"
#include "robot_scan.h"
#include "barcode.h"
#include <string.h>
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
    n->request.speed_dcms = 60; /* 6 cm/s target so both left and right wheels engage smoothly */
}
static void enter(NavigationCore *n, unsigned state, uint32_t now)
{
    n->state = state;
    n->since_ms = now;
    n->line_confirmations = 0;
}
void navigation_core_init(NavigationCore *n)
{
    memset(n, 0, sizeof(*n));
    n->search_left = 1;
}
#if !ROBOT_LINE_FOLLOW_TEST
static void begin_recovery(NavigationCore *n, uint32_t now)
{
    n->stage = 0;
    n->line_confirmations = 0;
    enter(n, NAV_RECOVERY, now);
    emit(n, MOTION_TURN, n->search_left ? 140 : -140, 0, 0);
}

static void recover_next(NavigationCore *n, uint32_t now)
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
    (void)code; /* No barcode manoeuvres, search, scans or obstacle bypass. */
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
        int steer = s->line_state == LINE_LEFT ? -base / 3 :
                    s->line_state == LINE_RIGHT ? base / 3 : 0;
        int left = base + steer, right = base - steer;
        emit(n, MOTION_SPEED, 0, left > 50 ? 50 : left, right > 50 ? 50 : right);
        enter(n, NAV_LINE_TEST_RUN, now);
        s->current_action = ACT_LINE_FOLLOW;
    }
    s->nav_state = n->state;
#else
    static bool has_armed_barcode = false;
    static RobotAction armed_barcode_action = ACT_LINE_FOLLOW;
   static uint8_t last_known_dir = 0; /* 0 = unknown, 1 = left, 2 = right */
    static uint8_t opp_steps = 0;

    if (!s->is_running)
    {
        last_known_dir = 0;
        opp_steps = 0;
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
        opp_steps = 0;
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
            opp_steps = 0;
            enter(n, NAV_FOLLOW, now);
            break;
        case NAV_FOLLOW:
        {
            if (s->range_valid && robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U &&
                s->front_distance_cm > 0U && s->front_distance_cm <= 25U)
            {
                enter(n, NAV_OBSTACLE_STOP, now);
                emit(n, MOTION_STOP, 0, 0, 0);
                break;
            }
            if (s->front_distance_cm <= 25U)
            {
                enter(n, NAV_OBSTACLE_STOP, now);
                emit(n, MOTION_STOP, 0, 0, 0);
                break;
            }
            if (s->barcode_sequence != n->barcode_sequence)
            {
                n->barcode_sequence = s->barcode_sequence;
                if (code == ACT_STOP)
                {
                    s->is_running = 0;
                    emit(n, MOTION_STOP, 0, 0, 0);
                    break;
                }
                if (code != ACT_LINE_FOLLOW)
                {
                    enter(n, NAV_BARCODE, now);
                    s->current_action = code;
                    int angle = code == ACT_TURN_LEFT    ? 900
                                : code == ACT_TURN_RIGHT ? -900
                                : code == ACT_UTURN_LEFT ? 1800
                                                         : -1800;
                    emit(n, code == ACT_STRAIGHT ? MOTION_DISTANCE : MOTION_TURN,
                         code == ACT_STRAIGHT ? 100 : angle, 0, 0);
                    break;
                }
            }
            if (s->line_state == LINE_UNKNOWN)
            {
                emit(n, MOTION_SPEED, 0, 52, 52);
                break;
            }

            int base = s->base_speed_dcms > 60U ? 60 : (int)s->base_speed_dcms;
            if (base < 54)
            {
                base = 54;
            }
            int left_cmd = base;
            int right_cmd = base;

            if (s->line_state == LINE_LEFT)
            {
                /* Primary Left IR on black, Right IR on white -> drive straight */
                n->since_ms = now;
                last_known_dir = 1U;
                n->search_left = 1U;
            }
            else if (s->line_state == LINE_ON_TRACK || s->line_state == LINE_JUNCTION)
            {
                /* Both sensors on black -> preserve last_known_dir */
                if ((uint32_t)(now - n->since_ms) > 450U)
                {
                    /* Sustained both-black = circular endpoint -> gentle perimeter curve */
                    left_cmd = 62;
                    right_cmd = 50;
                }
            }
            else if (s->line_state == LINE_RIGHT)
            {
                /* Right guard IR engaged -> gentle 10-unit right trim (no overcorrection) */
                n->since_ms = now;
                last_known_dir = 2U;
                n->search_left = 0U;
                left_cmd = 62;
                right_cmd = 52;
            }
            else
            {
                /* Both sensors on white (LINE_LOST): glide smoothly before triggering recovery.
                 * Allow 650 ms when shifting from Right IR across the sensor gap toward Left IR,
                 * and 450 ms when Left IR steps slightly off the left edge. */
                uint32_t lost_grace_ms = (last_known_dir == 2U) ? 650U : 450U;
                if ((uint32_t)(now - n->since_ms) > lost_grace_ms)
                {
                    opp_steps = 0;
                    n->search_left = (last_known_dir == 2U) ? 0U : 1U;
                    begin_recovery(n, now);
                    break;
                }
                if (last_known_dir == 2U)
                {
                    left_cmd = 61;
                    right_cmd = 51;
                }
                else
                {
                    left_cmd = 51;
                    right_cmd = 61;
                }
            }
            emit(n, MOTION_SPEED, 0, left_cmd, right_cmd);
            s->current_action = ACT_LINE_FOLLOW;
            break;
        }
        case NAV_BARCODE:
            if (completed(n, s))
            {
                bool turn_right = (s->current_action == ACT_TURN_RIGHT ||
                                   s->current_action == ACT_UTURN_RIGHT);
                opp_steps = 0;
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

            /* Stage 6: Smooth handoff onto primary Left IR before resuming FOLLOW */
            if (n->stage == 6U)
            {
                if (s->line_left && !s->line_right)
                {
                    /* Primary Left IR is cleanly on the line -> hold straight for 120 ms */
                    emit(n, MOTION_SPEED, 0, 54, 54);
                    if (elapsed >= 120U)
                    {
                        last_known_dir = 1U;
                        n->search_left = 1U;
                        n->barcode_sequence = s->barcode_sequence;
                        enter(n, NAV_FOLLOW, now);
                    }
                    break;
                }
                if (!s->line_left && s->line_right)
                {
                    /* Right guard touched first -> smooth continuous arc right until Left IR hits tape */
                    emit(n, MOTION_SPEED, 0, 62, 50);
                    if (elapsed >= 700U)
                    {
                        last_known_dir = 2U;
                        n->search_left = 0U;
                        n->barcode_sequence = s->barcode_sequence;
                        enter(n, NAV_FOLLOW, now);
                    }
                    break;
                }
                if (s->line_left && s->line_right)
                {
                    /* Both sensors on tape -> gentle 8-unit trim toward Left IR edge */
                    emit(n, MOTION_SPEED, 0, 50, 58);
                    if (elapsed >= 150U)
                    {
                        last_known_dir = 1U;
                        n->search_left = 1U;
                        n->barcode_sequence = s->barcode_sequence;
                        enter(n, NAV_FOLLOW, now);
                    }
                    break;
                }
                /* Allow brief 250 ms cross-gap glide if Right IR just stepped across toward Left IR */
                if (elapsed < 250U)
                {
                    emit(n, MOTION_SPEED, 0, n->search_left ? 50 : 62, n->search_left ? 62 : 50);
                    break;
                }
                opp_steps = 0;
                begin_recovery(n, now);
                break;
            }

            /* Stages 0..5: Interrupt turn as soon as either IR sensor confirms the line */
            if (sees_line)
            {
                if (n->line_confirmations < 2U)
                {
                    ++n->line_confirmations;
                }
                if (n->line_confirmations >= 2U)
                {
                    n->stage = 6U;
                    n->since_ms = now;
                    emit(n, MOTION_SPEED, 0, 52, 52);
                }
                break;
            }

            n->line_confirmations = 0;
            if (completed(n, s))
            {
                if (n->stage < 5U)
                {
                    /* Up to 6 steps x 14 deg = 84 deg in last_known_dir (never 180 deg) */
                    ++n->stage;
                    emit(n, MOTION_TURN, n->search_left ? 140 : -140, 0, 0);
                }
                else
                {
                    /* Fallback if started off-line with unknown direction: sweep opposite side */
                    n->stage = 5U;
                    ++opp_steps;
                    if (opp_steps <= 10U)
                    {
                        emit(n, MOTION_TURN, n->search_left ? -140 : 140, 0, 0);
                    }
                    else
                    {
                        opp_steps = 0;
                        begin_recovery(n, now);
                    }
                }
            }
            break;
        }
        case NAV_FAULT:
            last_known_dir = 0;
            opp_steps = 0;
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
