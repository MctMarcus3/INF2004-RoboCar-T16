#include "navigation_logic.h"
#include "robot_time.h"
#include "robot_hardware.h"
#include "line_follow_test.h"
#include "offline_test.h"
#include "robot_scan.h"
#include <string.h>
#if ROBOT_WIDTH_SWEEP
#include "width_sweep.h"
/* Sweep bypass (12 Nov 2026). The width sweep returns the box edges as sideways
 * offsets from the robot's centre line. Go around the nearer edge:
 *   0 turn 90 toward that side      4 turn 90 back toward the line
 *   1 sideways: edge + half body    5 drive back until the IR sensors see the
 *     + margin                        line (at most the sideways leg + margin)
 *   2 turn 90 to the original        6 creep so the axle is over the line
 *     heading                        7 turn 90 onto the line, then the normal
 *   3 forward past the obstacle        line recovery confirms it and follows.
 * Every leg keeps the live forward-range gate (motion stops at 25 cm, 15 cm
 * for turns). Turns use the physical direction (SWEEP_CHASSIS_TURN_SIGN). */
#define BYPASS_TURN_90_DDEG 830     /* planner units for a physical 90 deg: the sweep odometry reads a
                                       commanded turn about 1.08x; CHECK on the floor and adjust */
#define BYPASS_HALF_BODY_MM 80      /* ROBOT_BODY_WIDTH_MM / 2 */
#define BYPASS_MARGIN_MM 70         /* clearance between body and box edge */
#define BYPASS_DEPTH_MM 200         /* assumed obstacle depth (not measurable from the front) */
#define BYPASS_TURN_CLEAR_MM 200    /* body corners swing about 170 mm from the axle in a turn, + margin */
#define BYPASS_SEARCH_EXTRA_MM 150  /* keep looking for the line this far past the expected point */
#define BYPASS_IR_TO_AXLE_MM 60     /* IR sensors ahead of the axle: MEASURE on the chassis */
#endif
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
#if !ROBOT_LINE_FOLLOW_TEST
/* Navigation fault with its reason (command_outcome operation 40 + code). */
enum
{
    NAV_EVENT_BASE = 40,
    NAV_WHY_RECOVERY_STAGES = 1, NAV_WHY_SAFETY_STOP, NAV_WHY_MOTION_FAILED, NAV_WHY_RANGE,
    NAV_WHY_STOP_TIMEOUT, NAV_WHY_SWEEP_TIMEOUT, NAV_WHY_RANGE_AFTER_SWEEP, NAV_WHY_NO_EDGE,
    NAV_WHY_SWEEP_ABORTED, NAV_WHY_HEAD_CLEARANCE, NAV_WHY_HEAD_TIMEOUT, NAV_WHY_LINE_NOT_FOUND,
    NAV_WHY_UNKNOWN_STATE,
    NAV_WHY_AVOID /* adaptive bypass stopped: avoid_reason says why (operation 54) */
};
static void fault(NavigationCore *n, RobotState *s, unsigned why, uint32_t now)
{
    if (n->state != NAV_FAULT && s)
    {
        s->nav_event = NAV_EVENT_BASE + why;
        ++s->nav_event_seq;
    }
    enter(n, NAV_FAULT, now);
}
#endif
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
static void recover_next(NavigationCore *n, RobotState *s, uint32_t now)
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
        fault(n, s, NAV_WHY_RECOVERY_STAGES, now);
        break;
    }
}
static bool completed(NavigationCore *n, const RobotState *s)
{
    return s->motion_sequence == n->request.sequence && !s->motion_busy;
}
/* Line recovery while following (line lost, or after a barcode manoeuvre). */
static void line_recovery(NavigationCore *n, RobotState *s, uint32_t now)
{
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
        fault(n, s, NAV_WHY_LINE_NOT_FOUND, now);
    }
    else if (completed(n, s))
    {
        recover_next(n, s, now);
    }
}
#if !ROBOT_ADAPTIVE_BYPASS
#if ROBOT_WIDTH_SWEEP
static void bypass_next(NavigationCore *n, uint32_t now)
{
    /* Physical left is positive; the planner's sign is SWEEP_CHASSIS_TURN_SIGN. */
    int out = (n->left_side ? 1 : -1) * SWEEP_CHASSIS_TURN_SIGN * BYPASS_TURN_90_DDEG;
    switch (n->stage)
    {
    case 0:
        emit(n, MOTION_TURN, out, 0, 0);
        break;
    case 1:
        emit(n, MOTION_DISTANCE, (int)n->offset_mm, 0, 0);
        break;
    case 2:
        emit(n, MOTION_TURN, -out, 0, 0);
        break;
    case 3:
        emit(n, MOTION_DISTANCE, (int)n->forward_mm, 0, 0);
        break;
    case 4:
        emit(n, MOTION_TURN, -out, 0, 0);
        break;
    case 5:
        n->line_confirmations = 0;
        emit(n, MOTION_DISTANCE, (int)n->offset_mm + BYPASS_SEARCH_EXTRA_MM, 0, 0);
        break;
    case 6:
        emit(n, MOTION_DISTANCE, BYPASS_IR_TO_AXLE_MM * 1000 / SWEEP_ODOMETRY_PERMILLE, 0, 0);
        break;
    case 7:
        emit(n, MOTION_TURN, out, 0, 0);
        break;
    default:
        begin_recovery(n, now);
        break;
    }
}
/* Plan the bypass from a finished mission sweep. False: no usable edge. */
static bool plan_sweep_bypass(NavigationCore *n, const RobotState *s)
{
    if (s->scan_status != SCAN_COMPLETE && s->scan_status != SCAN_PARTIAL) return false;
    /* Wire: 0 = not found, else outward offset mm + 201 (see width_sweep.c). */
    int right = s->right_clearance_cm ? (int)s->right_clearance_cm - 201 : -1;
    int left = s->left_clearance_cm ? (int)s->left_clearance_cm - 201 : -1;
    if (right < 0 && left < 0) return false;
    n->left_side = right < 0 || (left >= 0 && left < right);
    int edge = n->left_side ? left : right;
    /* Geometry is in true mm; the planner counts encoder mm, which over-read
     * (true = SWEEP_ODOMETRY_PERMILLE / 1000 x encoder, 11 Nov hand push). */
    int offset = (edge + BYPASS_HALF_BODY_MM + BYPASS_MARGIN_MM) * 1000 / SWEEP_ODOMETRY_PERMILLE;
    n->offset_mm = (unsigned)(offset > 511 ? 511 : offset);
    unsigned face_mm = (unsigned)s->closest_distance_cm * 10U + SWEEP_SENSOR_FORWARD_MM;
    n->forward_mm = (uint16_t)((face_mm + BYPASS_DEPTH_MM + BYPASS_TURN_CLEAR_MM) * 1000U / SWEEP_ODOMETRY_PERMILLE);
    n->stage = 0;
    return true;
}
#else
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
#endif /* !ROBOT_ADAPTIVE_BYPASS */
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
#if ROBOT_ADAPTIVE_BYPASS
        /* GP21 or a watchdog stop during the bypass: report it and release
         * the head; a later GP20 starts again from line following. */
        avoid_abort(&n->avoid, s, AVR_STOPPED);
        avoid_idle(&n->avoid, s);
#endif
    }
    else if (s->safety_stop || s->motion_failed)
    {
        if (n->state != NAV_FAULT)
        {
            emit(n, MOTION_STOP, 0, 0, 0);
        }
#if ROBOT_ADAPTIVE_BYPASS
        avoid_abort(&n->avoid, s, s->motion_failed ? AVR_MOTION_FAILED : AVR_STOPPED);
        avoid_idle(&n->avoid, s);
#endif
        fault(n, s, s->motion_failed ? NAV_WHY_MOTION_FAILED : NAV_WHY_SAFETY_STOP, now);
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
                fault(n, s, NAV_WHY_RANGE, now);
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
#if ROBOT_ADAPTIVE_BYPASS
            /* Head scan, then the probe-and-extend bypass (avoid_logic.c). */
            avoid_begin(&n->avoid, s, now);
            enter(n, NAV_SCAN, now);
#else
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
#if ROBOT_WIDTH_SWEEP
                s->sweep_mission_pending = 1; /* robot_navigation starts the width sweep */
#endif
                enter(n, NAV_SCAN, now);
            }
            else if ((uint32_t)(now - n->since_ms) > 1000U)
            {
                fault(n, s, NAV_WHY_STOP_TIMEOUT, now);
            }
#endif
            break;
        case NAV_SCAN:
#if ROBOT_ADAPTIVE_BYPASS
        case NAV_BYPASS:
        case NAV_RECOVERY:
            if (n->state == NAV_RECOVERY && n->avoid.state == AV_IDLE)
            {
                /* Ordinary line recovery (line lost while following, or after
                 * a barcode manoeuvre), not part of a bypass. */
                line_recovery(n, s, now);
                break;
            }
            switch (avoid_step(&n->avoid, s, &n->request, now))
            {
            case AVOID_FOLLOW:
                /* Hand-over: the line follower takes the next release. Any
                 * barcode seen during the bypass is not acted on. */
                n->barcode_sequence = s->barcode_sequence;
                n->avoid.state = AV_IDLE;
                enter(n, NAV_FOLLOW, now);
                break;
            case AVOID_FAILED:
                emit(n, MOTION_STOP, 0, 0, 0);
                fault(n, s, NAV_WHY_AVOID, now);
                break;
            default:
                if (n->state != avoid_nav_state(&n->avoid)) enter(n, avoid_nav_state(&n->avoid), now);
                break;
            }
            break;
#else
#if ROBOT_WIDTH_SWEEP
            if (s->sweep_active || s->sweep_mission_pending)
            {
                if ((uint32_t)(now - n->since_ms) > SWEEP_LIMIT_MS + 5000U) fault(n, s, NAV_WHY_SWEEP_TIMEOUT, now);
                break;
            }
            if (s->profile_ready && s->profile_sequence != n->profile_sequence)
            {
                /* The head recentres after the sweep: wait for a fresh forward
                 * range, or the motion gate would block (and fail) the first turn. */
                if (!s->range_valid || robot_sample_age_ms(now, s->range_timestamp_ms) > 300U)
                {
                    if ((uint32_t)(now - n->since_ms) > SWEEP_LIMIT_MS + 5000U) fault(n, s, NAV_WHY_RANGE_AFTER_SWEEP, now);
                    break;
                }
                n->profile_sequence = s->profile_sequence;
                if (!plan_sweep_bypass(n, s))
                {
                    fault(n, s, NAV_WHY_NO_EDGE, now); /* no edge found: stay stopped */
                    break;
                }
                enter(n, NAV_BYPASS, now);
                bypass_next(n, now);
            }
            else if (s->scan_status == SCAN_ABORTED || (uint32_t)(now - n->since_ms) > SWEEP_LIMIT_MS + 5000U)
            {
                /* Sweep refused or aborted (it never reports a profile then). */
                fault(n, s, s->scan_status == SCAN_ABORTED ? NAV_WHY_SWEEP_ABORTED : NAV_WHY_SWEEP_TIMEOUT, now);
            }
            break;
#endif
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
                    fault(n, s, NAV_WHY_HEAD_CLEARANCE, now);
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
                fault(n, s, NAV_WHY_HEAD_TIMEOUT, now);
            }
            break;
        case NAV_BYPASS:
#if ROBOT_WIDTH_SWEEP
            if (n->stage == 5U)
            {
                /* Returning toward the line: stop as soon as it is seen twice. */
                bool seen = s->line_state != LINE_LOST && s->line_state != LINE_UNKNOWN;
                n->line_confirmations = seen ? (n->line_confirmations < 2U ? n->line_confirmations + 1U : 2U) : 0U;
                if (n->line_confirmations >= 2U || completed(n, s))
                {
                    ++n->stage; /* on to the creep and the final turn either way */
                    bypass_next(n, now);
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
            line_recovery(n, s, now);
            break;
#endif
        case NAV_FAULT:
            emit(n, MOTION_STOP, 0, 0, 0);
            s->is_running = 0;
            s->safety_stop = 1;
            break;
        default:
            fault(n, s, NAV_WHY_UNKNOWN_STATE, now);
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
