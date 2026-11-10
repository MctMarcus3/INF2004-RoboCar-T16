#include "navigation_logic.h"
#include "robot_time.h"
#include "robot_hardware.h"
#include "line_follow_test.h"
#include "offline_test.h"
#include "robot_scan.h"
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
    n->request.speed_dcms = 80; /* 8 cm/s calibrated wheel targets during manoeuvres */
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
    enter(n, NAV_RECOVERY, now);
    emit(n, MOTION_DISTANCE, 50, 0, 0);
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
    if (!s->is_running)
    {
        if (n->state != NAV_DISARMED)
        {
            emit(n, MOTION_STOP, 0, 0, 0);
        }
        enter(n, NAV_DISARMED, now);
        n->barcode_sequence = s->barcode_sequence;
    }
    else if (s->safety_stop || s->motion_failed)
    {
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
            enter(n, NAV_FOLLOW, now);
            break;
        case NAV_FOLLOW:
        {
            if (!s->range_valid || robot_sample_age_ms(now, s->range_timestamp_ms) > 300U)
            {
                enter(n, NAV_FAULT, now);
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
            if (s->line_state == LINE_LOST || s->line_state == LINE_UNKNOWN)
            {
                begin_recovery(n, now);
                break;
            }
            int base = s->base_speed_dcms > 250U ? 250 : (int)s->base_speed_dcms;
            int steer = s->line_state == LINE_LEFT    ? -base / 3
                        : s->line_state == LINE_RIGHT ? base / 3
                                                      : 0;
            if (s->line_state == LINE_LEFT)
            {
                n->search_left = 1;
            }
            if (s->line_state == LINE_RIGHT)
            {
                n->search_left = 0;
            }
            emit(n, MOTION_SPEED, 0, base + steer, base - steer);
            s->current_action = ACT_LINE_FOLLOW;
            break;
        }
        case NAV_BARCODE:
            if (completed(n, s))
            {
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
                s->scan_targeted = 1;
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
                    /* Coarse/fine mission scan is for inspection, not a sparse
                     * clearance map. Stay stopped until a new local start. */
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
                /* 10-20cm objects are expected; use a conservative provisional
                 * rectangular detour, with live forward ranging on every segment.
                 * Geometry, turn width and clearance MUST be bench calibrated. */
                n->offset_mm = ROBOT_BODY_WIDTH_MM / 2U + 200U;
                n->stage = 0;
                enter(n, NAV_BYPASS, now);
                bypass_next(n, now);
            }
            /* A stopped follow-up can add six bearings, each with up to five
             * bounded echo attempts. Keep a finite watchdog for the sweep. */
            else if ((uint32_t)(now - n->since_ms) > 16000U)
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
            if (s->line_state != LINE_LOST && s->line_state != LINE_UNKNOWN)
            {
                if (n->line_confirmations < 4U)
                {
                    ++n->line_confirmations;
                }
            }
            else
            {
                n->line_confirmations = 0;
            }
            if (n->line_confirmations >= 4U)
            {
                emit(n, MOTION_STOP, 0, 0, 0);
                n->barcode_sequence = s->barcode_sequence;
                enter(n, NAV_FOLLOW, now);
            }
            else if ((uint32_t)(now - n->since_ms) > 5000U)
            {
                emit(n, MOTION_STOP, 0, 0, 0);
                enter(n, NAV_FAULT, now);
            }
            else if (completed(n, s))
            {
                recover_next(n, now);
            }
            break;
        case NAV_FAULT:
            emit(n, MOTION_STOP, 0, 0, 0);
            s->is_running = 0;
            s->safety_stop = 1;
            break;
        default:
            enter(n, NAV_FAULT, now);
            emit(n, MOTION_STOP, 0, 0, 0);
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
