#include "avoid_logic.h"
#include "navigation_logic.h"
#include "robot_time.h"
#include <stdlib.h>
#include <string.h>

/* Results of the small helpers below. */
enum
{
    BUSY,
    DONE,
    BLOCKED,
    CLEAR,
    FAILED
};
enum
{
    T_START,
    T_ROTATING,
    T_STOPPING,
    S_CHECK,      /* line search: stationary check after a sighting */
    S_CREEP_WAIT, /* line search: waiting for a forward range before the creep */
    S_CREEP
};
static const int16_t search_offsets[5] = {AVOID_LINE_SEARCH_DDEG, -AVOID_LINE_SEARCH_DDEG, 2 * AVOID_LINE_SEARCH_DDEG,
                                          -2 * AVOID_LINE_SEARCH_DDEG, 0};

static bool line_seen(const RobotState *s)
{
    return s->line_state == LINE_ON_TRACK || s->line_state == LINE_LEFT || s->line_state == LINE_RIGHT ||
           s->line_state == LINE_JUNCTION;
}
static void emit(MotionRequest *r, unsigned mode, int value, unsigned speed)
{
    ++r->sequence;
    r->mode = mode;
    r->left_dcms = r->right_dcms = 0;
    r->distance_mm = mode == MOTION_DISTANCE ? value : 0;
    r->angle_ddeg = mode == MOTION_TURN ? value : 0;
    r->speed_dcms = speed ? speed : AVOID_LEG_DCMS;
}
static void stop(MotionRequest *r)
{
    if (r->mode != MOTION_STOP) emit(r, MOTION_STOP, 0, 0);
}
static bool primitive_done(const RobotState *s, const MotionRequest *r)
{
    return s->motion_sequence == r->sequence && !s->motion_busy && s->motor_stopped;
}
static void enter(AvoidCore *a, RobotState *s, unsigned state, uint32_t now)
{
    a->state = state;
    a->phase = 0;
    a->since_ms = now;
    a->line_ticks = 0;
    s->avoid_state = state;
}
static void note(RobotState *s, unsigned reason)
{
    s->avoid_reason = reason;
    ++s->avoid_event_seq;
}
static unsigned fail(AvoidCore *a, RobotState *s, MotionRequest *r, unsigned reason, uint32_t now)
{
    if (r) stop(r);
    note(s, reason);
    s->probe_hold = 0;
    s->avoid_guard = AVG_NONE;
    s->avoid_plan = AVP_STOP;
    enter(a, s, AV_FAILED, now);
    return FAILED;
}
static uint16_t bracket_mm(int32_t mm)
{
    return mm < 0 ? 0U : mm > 2550 ? 2550U : (uint16_t)mm;
}
static int16_t clamp16(int32_t mm)
{
    return (int16_t)(mm < -2000 ? -2000 : mm > 2000 ? 2000 : mm);
}
static void publish_position(const AvoidCore *a, RobotState *s)
{
    s->avoid_lateral_mm = clamp16(a->lateral_mm);
    s->avoid_along_mm = clamp16(a->along_mm);
    s->avoid_side = a->side_chosen ? (a->side_left ? 1U : 2U) : 0U;
}

/* ---- Turns on the spot -------------------------------------------------- */
static int32_t imu_left_cd(const AvoidCore *a, const RobotState *s)
{
    int32_t d = (int32_t)s->sweep_imu_heading_cd - (int32_t)a->home_cd;
    while (d > 18000) d -= 36000;
    while (d <= -18000) d += 36000;
    return SWEEP_IMU_LEFT_SIGN * d;
}
/* Left-positive error between the commanded heading and the compass. */
static int32_t turn_error_cd(const AvoidCore *a, const RobotState *s)
{
    int32_t e = (int32_t)a->heading_ddeg * 10 - imu_left_cd(a, s);
    while (e > 18000) e -= 36000;
    while (e <= -18000) e += 36000;
    return e;
}
static void rotate(MotionRequest *r, bool left)
{
    int planner = SWEEP_CHASSIS_TURN_SIGN * (left ? 1 : -1); /* planner turn: left wheel -, right wheel + */
    ++r->sequence;
    r->mode = MOTION_SPEED;
    r->left_dcms = -planner * AVOID_TURN_DCMS;
    r->right_dcms = planner * AVOID_TURN_DCMS;
    r->distance_mm = r->angle_ddeg = 0;
    r->speed_dcms = AVOID_TURN_DCMS;
}
/* Set the new commanded heading; turn_poll() then performs the turn. */
static void turn_to(AvoidCore *a, RobotState *s, unsigned state, int target_ddeg, uint32_t now)
{
    enter(a, s, state, now);
    a->leg_from_mm = target_ddeg - a->heading_ddeg; /* encoder fallback: how far to turn */
    a->heading_ddeg = (int16_t)target_ddeg;
    a->turn_fixes = 0;
    a->imu_lost_ticks = 0;
}
static unsigned turn_poll(AvoidCore *a, RobotState *s, MotionRequest *r, uint32_t now)
{
    bool compass = AVOID_USE_IMU_TURNS && a->home_valid;
    s->avoid_guard = AVG_PIVOT;
    if (compass && !s->sweep_imu_ok)
    {
        /* Never rotate on a stale heading. A read error clears within about
         * 30 ms; the mission watchdog stops everything after 300 ms. */
        stop(r);
        if (a->phase == T_ROTATING) a->phase = T_START;
        if (a->imu_lost_ticks < 31U) ++a->imu_lost_ticks;
        return a->imu_lost_ticks > 25U ? fail(a, s, r, AVR_TURN_FAILED, now) : BUSY;
    }
    a->imu_lost_ticks = 0;
    switch (a->phase)
    {
    case T_START:
        if (!s->motor_stopped)
        {
            stop(r);
            return (uint32_t)(now - a->since_ms) > AVOID_STOP_WAIT_MS ? fail(a, s, r, AVR_MOTION_FAILED, now) : BUSY;
        }
        if (compass)
        {
            int32_t error = turn_error_cd(a, s);
            if (abs(error) <= AVOID_TURN_TOLERANCE_CD) return DONE;
            a->imu_turn = 1;
            a->turn_dir_left = error > 0;
            rotate(r, error > 0);
        }
        else
        {
            a->imu_turn = 0;
            if (abs(a->leg_from_mm) < 5) return DONE;
            emit(r, MOTION_TURN, SWEEP_CHASSIS_TURN_SIGN * a->leg_from_mm * AVOID_TURN_90_DDEG / 900,
                 AVOID_ENCODER_TURN_DCMS);
        }
        a->phase = T_ROTATING;
        a->since_ms = now;
        return BUSY;
    case T_ROTATING:
        if ((uint32_t)(now - a->since_ms) > AVOID_TURN_TIMEOUT_MS) return fail(a, s, r, AVR_TURN_FAILED, now);
        if (!a->imu_turn) return primitive_done(s, r) ? DONE : BUSY;
        {
            /* More than 90 degrees to go cannot be an overshoot (and the sign
             * of a half-turn error is not reliable near +/-180). */
            int32_t error = turn_error_cd(a, s);
            if (abs(error) > 9000) return BUSY;
            if (a->turn_dir_left ? error > AVOID_TURN_COAST_CD : error < -AVOID_TURN_COAST_CD) return BUSY;
        }
        stop(r);
        a->phase = T_STOPPING;
        a->since_ms = now;
        return BUSY;
    default:
        if (!s->motor_stopped)
            return (uint32_t)(now - a->since_ms) > AVOID_STOP_WAIT_MS ? fail(a, s, r, AVR_MOTION_FAILED, now) : BUSY;
        {
            int32_t error = turn_error_cd(a, s);
            if (abs(error) > AVOID_TURN_TOLERANCE_CD && a->turn_fixes < AVOID_TURN_FIXES)
            {
                ++a->turn_fixes;
                a->turn_dir_left = error > 0;
                rotate(r, error > 0);
                a->phase = T_ROTATING;
                a->since_ms = now;
                return BUSY;
            }
            /* Ten degrees off would put the body outside the checked lane. */
            if (abs(error) > 1000) return fail(a, s, r, AVR_TURN_FAILED, now);
        }
        return DONE;
    }
}

/* ---- Straight legs ------------------------------------------------------- */
/* Standing forward measurement before a leg. BUSY: no fresh observation yet.
 * DONE: *room_mm is how far the car may move (free distance less the nose
 * gap; a large number when nothing is in range). */
#define ROOM_OPEN 100000
static unsigned range_ready(const AvoidCore *a, const RobotState *s, uint32_t now, int32_t *room_mm)
{
    /* The median still holds echoes from before the turn for about 250 ms. */
    if ((uint32_t)(now - a->since_ms) < 300U || robot_sample_age_ms(now, s->range_timestamp_ms) > 300U) return BUSY;
    if (s->range_valid)
    {
        *room_mm = (int32_t)s->front_distance_cm * 10 - AVOID_NOSE_GAP_MM;
        return DONE;
    }
    *room_mm = ROOM_OPEN;
    return s->range_open ? DONE : BUSY;
}
static void leg_begin(AvoidCore *a, RobotState *s, MotionRequest *r, int32_t true_mm, unsigned speed, int32_t from_mm,
                      uint32_t now)
{
    a->leg_left_mm = s->left_distance_mm;
    a->leg_right_mm = s->right_distance_mm;
    a->leg_from_mm = from_mm;
    a->since_ms = now;
    a->range_bad_ticks = 0;
    /* The planner counts encoder mm, which over-read (true = 0.86 x encoder). */
    emit(r, MOTION_DISTANCE, true_mm * 1000 / SWEEP_ODOMETRY_PERMILLE, speed);
    s->avoid_guard = true_mm < 0 ? AVG_REVERSE : AVG_LEG;
}
static int32_t leg_travel(const AvoidCore *a, const RobotState *s)
{
    int32_t encoder = ((s->left_distance_mm - a->leg_left_mm) + (s->right_distance_mm - a->leg_right_mm)) / 2;
    return encoder * SWEEP_ODOMETRY_PERMILLE / 1000;
}
/* A forward leg in progress: DONE arrived, BLOCKED stopped early for something
 * ahead (wheels already stopped), FAILED no usable forward observation. */
static unsigned leg_poll(AvoidCore *a, RobotState *s, MotionRequest *r, uint32_t now)
{
    bool fresh = robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U;
    if (r->mode == MOTION_STOP) /* stopping early */
        return s->motor_stopped ? BLOCKED
               : (uint32_t)(now - a->since_ms) > AVOID_STOP_WAIT_MS ? fail(a, s, r, AVR_MOTION_FAILED, now) : BUSY;
    if (fresh && s->range_valid && s->front_distance_cm <= AVOID_LEG_STOP_CM)
    {
        s->avoid_peek_kind = a->state == AV_LATERAL ? AVOID_PEEK_SIDEWAYS : a->state == AV_ALONG ? AVOID_PEEK_AHEAD
                                                                                                   : AVOID_PEEK_CROSSING;
        s->avoid_peek_class = PEEK_BLOCKED;
        s->avoid_peek_cm = s->front_distance_cm;
        stop(r);
        a->since_ms = now;
        return BUSY;
    }
    if (fresh && (s->range_valid || s->range_open)) a->range_bad_ticks = 0;
    else if (++a->range_bad_ticks > 20U) /* 400 ms without a usable forward observation */
        return fail(a, s, r, AVR_RANGE_INVALID, now);
    return primitive_done(s, r) ? DONE : BUSY;
}

/* ---- Looks (stationary probe batches at head 90) ------------------------- */
static void probe_request(AvoidCore *a, RobotState *s, unsigned deg, bool early, uint32_t now)
{
    s->probe_hold = 1;
    s->probe_head_deg = deg;
    s->probe_early = early;
    a->probe_seq = ++s->probe_request_seq;
    a->since_ms = now;
    s->avoid_guard = AVG_HOLD;
}
static unsigned peek_poll(AvoidCore *a, RobotState *s, MotionRequest *r, int32_t limit_mm, unsigned kind, uint32_t now)
{
    s->avoid_guard = AVG_HOLD;
    stop(r);
    if (a->phase == 0)
    {
        if (!s->motor_stopped)
            return (uint32_t)(now - a->since_ms) > AVOID_STOP_WAIT_MS ? fail(a, s, r, AVR_MOTION_FAILED, now) : BUSY;
        if (a->peeks >= AVOID_PEEK_LIMIT) return fail(a, s, r, AVR_PEEK_LIMIT, now);
        ++a->peeks;
        a->peek_batches = a->peek_clear = 0;
        probe_request(a, s, 90U, false, now);
        a->phase = 1;
        return BUSY;
    }
    if (s->probe_result_seq != a->probe_seq)
        return (uint32_t)(now - a->since_ms) > AVOID_PROBE_TIMEOUT_MS ? fail(a, s, r, AVR_PROBE_TIMEOUT, now) : BUSY;
    unsigned nearest = 0;
    unsigned limit_cm = limit_mm <= 0 ? 1U : (unsigned)((limit_mm + 9) / 10);
    unsigned cls = scan_peek_classify(s->probe_cm, s->probe_count, limit_cm, &nearest);
    ++a->peek_batches;
    if (cls == PEEK_CLEAR) ++a->peek_clear;
    s->avoid_peek_kind = kind;
    s->avoid_peek_cm = nearest > 400U ? 400U : nearest;
    /* Clear needs two clear batches; anything unresolved after three batches
     * is treated as blocked, never as clear. */
    unsigned result = cls == PEEK_BLOCKED ? BLOCKED : a->peek_clear >= 2U ? CLEAR : a->peek_batches >= 3U ? BLOCKED : BUSY;
    if (result == BUSY)
    {
        probe_request(a, s, 90U, false, now);
        return BUSY;
    }
    s->avoid_peek_class = result == CLEAR ? PEEK_CLEAR : cls == PEEK_BLOCKED ? PEEK_BLOCKED : PEEK_UNKNOWN;
    s->probe_hold = 0;
    return result;
}

/* ---- Route bookkeeping ---------------------------------------------------- */
static int heading_out(const AvoidCore *a)
{
    return a->side_left ? 900 : -900;
}
static void publish_edge(const AvoidCore *a, RobotState *s)
{
    s->avoid_edge_lo_mm = bracket_mm(a->lateral_blocked_mm);
    s->avoid_edge_hi_mm = a->lateral_clear_mm < 0 ? 0U : bracket_mm(a->lateral_clear_mm);
}
static void publish_end(const AvoidCore *a, RobotState *s)
{
    /* Length of the obstacle along the path, from its near face. */
    int32_t lo = a->along_blocked_mm < 0 ? 0 : a->along_blocked_mm - a->face_plane_mm;
    s->avoid_end_lo_mm = bracket_mm(lo);
    s->avoid_end_hi_mm = a->along_clear_mm < 0 ? 0U : bracket_mm(a->along_clear_mm - a->face_plane_mm);
    if (a->along_clear_mm >= 0 && !s->avoid_end_hi_mm) s->avoid_end_hi_mm = 1U;
}
/* This side cannot be used (blocked, or the obstacle is wider than the limit). */
static unsigned side_unusable(AvoidCore *a, RobotState *s, MotionRequest *r, unsigned reason, uint32_t now)
{
    if (a->tried_other) return fail(a, s, r, reason, now);
    a->tried_other = 1;
    a->side_left = !a->side_left;
    a->lateral_mm = -a->lateral_mm; /* same place, measured toward the other side */
    a->lateral_blocked_mm = 0;
    a->lateral_clear_mm = -1;
    a->lateral_goal_mm = AVOID_LATERAL_FIRST_MM;
    s->avoid_plan = a->side_left ? AVP_LEFT : AVP_RIGHT;
    publish_edge(a, s);
    note(s, AVR_SWITCHED_SIDE);
    turn_to(a, s, AV_TURN_OUT, heading_out(a), now);
    return BUSY;
}
/* The lane ahead is still blocked at this sideways offset: step farther out. */
static unsigned extend_lateral(AvoidCore *a, RobotState *s, MotionRequest *r, uint32_t now)
{
    a->lateral_blocked_mm = a->lateral_mm;
    a->lateral_clear_mm = -1;
    a->lateral_goal_mm = a->lateral_mm + AVOID_LATERAL_STEP_MM;
    publish_edge(a, s);
    if (a->lateral_goal_mm > AVOID_LATERAL_MAX_MM) return side_unusable(a, s, r, AVR_LATERAL_LIMIT, now);
    turn_to(a, s, AV_TURN_OUT, heading_out(a), now);
    return BUSY;
}
static void plan(AvoidCore *a, RobotState *s, MotionRequest *r, uint32_t now)
{
    const ScanProfile *p = &a->profile;
    const ScanBatch *forward = &a->scan[(90U - SCAN_BEARING_MIN_DEG) / 5U];
    s->avoid_confidence = p->confidence;
    s->avoid_closest_cm = p->closest_cm;
    s->avoid_closest_deg = p->closest_deg;
    s->avoid_width_state = p->width_state;
    s->avoid_width_max_mm = p->width_max_mm;
    s->avoid_left = p->left;
    s->avoid_right = p->right;
    if (!p->valid)
    {
        /* Nothing near in the whole sector. Only confident evidence (far echo
         * or a full batch of clean no-returns straight ahead) lets it go on. */
        bool gone = forward->quality == SCAN_Q_NO_RETURN ||
                    (forward->quality == SCAN_Q_ECHO && forward->median_cm > AVOID_CLEAR_CM);
        if (gone)
        {
            s->avoid_plan = AVP_CONTINUE;
            note(s, AVR_OBSTACLE_GONE);
            s->avoid_guard = AVG_NONE;
            enter(a, s, AV_DONE, now);
        }
        else if (!a->rescan)
        {
            a->rescan = 1; /* one more scan, then stop */
            enter(a, s, AV_SCAN, now);
        }
        else (void)fail(a, s, r, AVR_SCAN_INVALID, now);
        return;
    }
    /* The obstacle's near face, measured along the original heading. */
    a->face_plane_mm = a->along_mm + AVOID_SENSOR_FORWARD_MM + (int32_t)p->closest_cm * 10;
    /* Room to turn on the spot: the swing circle must clear the face. */
    if (AVOID_SENSOR_FORWARD_MM + (int32_t)p->closest_cm * 10 < AVOID_SWING_MM + AVOID_PIVOT_MARGIN_MM)
    {
        if (a->reverses >= AVOID_REVERSE_LIMIT)
        {
            (void)fail(a, s, r, AVR_TOO_CLOSE, now);
            return;
        }
        s->avoid_plan = AVP_REVERSE;
        enter(a, s, AV_REVERSE, now);
        return;
    }
    /* Side choice. A blocked side is out. An observed side (quiet or far
     * beyond the echo) is preferred to one about which nothing is known;
     * "unobserved" and "echo to the travel limit" are never treated as clear,
     * and whichever side is chosen is measured directly, facing it, before the
     * car moves into it. Size of the free space does not rank the sides: it
     * only has to be enough. The shorter side cannot be told from here, so a
     * tie goes right (as the earlier bypass did). */
    static const uint8_t rank[5] = {1, 1, 2, 2, 0}; /* unobserved, to-limit, quiet, far, blocked */
    unsigned left = rank[p->left], right = rank[p->right];
    if (!left && !right)
    {
        (void)fail(a, s, r, AVR_SIDES_BLOCKED, now);
        return;
    }
    a->side_left = left > right;
    a->side_chosen = 1;
    a->tried_other = (a->side_left ? right : left) == 0U; /* the other side is already ruled out */
    a->lateral_mm = 0;
    a->lateral_blocked_mm = 0; /* the stop position itself is blocked */
    a->lateral_clear_mm = -1;
    a->along_blocked_mm = a->along_clear_mm = -1;
    a->lateral_goal_mm = AVOID_LATERAL_FIRST_MM;
    a->along_goal_mm = a->face_plane_mm + AVOID_BODY_PAST_MM;
    s->avoid_plan = a->side_left ? AVP_LEFT : AVP_RIGHT;
    publish_edge(a, s);
    publish_end(a, s);
    turn_to(a, s, AV_TURN_OUT, heading_out(a), now);
}

void avoid_idle(AvoidCore *a, RobotState *s)
{
    a->state = AV_IDLE; /* the reported state keeps a final DONE / FAILED */
    s->probe_hold = 0;
    s->avoid_guard = AVG_NONE;
    if (s->avoid_state != AV_DONE && s->avoid_state != AV_FAILED) s->avoid_state = AV_IDLE;
}
void avoid_abort(AvoidCore *a, RobotState *s, unsigned reason)
{
    if (a->state == AV_IDLE || a->state == AV_DONE || a->state == AV_FAILED) return;
    (void)fail(a, s, NULL, reason, a->since_ms);
}
void avoid_begin(AvoidCore *a, RobotState *s, uint32_t now)
{
    memset(a, 0, sizeof(*a));
    a->started_ms = now;
    a->lateral_clear_mm = a->along_clear_mm = a->along_blocked_mm = -1;
    s->probe_hold = 0;
    s->avoid_guard = AVG_HOLD;
    s->avoid_plan = AVP_NONE;
    s->avoid_side = 0;
    s->avoid_confidence = s->avoid_width_state = 0;
    s->avoid_left = s->avoid_right = SCAN_SIDE_UNOBSERVED;
    s->avoid_peek_class = s->avoid_peek_kind = 0;
    s->avoid_peek_cm = s->avoid_closest_cm = s->avoid_closest_deg = 0;
    s->avoid_line_early = 0;
    s->avoid_width_max_mm = 0;
    s->avoid_lateral_mm = s->avoid_along_mm = 0;
    s->avoid_edge_lo_mm = s->avoid_edge_hi_mm = s->avoid_end_lo_mm = s->avoid_end_hi_mm = 0;
    s->avoid_reason = AVR_NONE;
    enter(a, s, AV_ASSESS, now);
}
unsigned avoid_nav_state(const AvoidCore *a)
{
    return a->state <= AV_PLAN ? NAV_SCAN : a->state >= AV_LINE_CREEP ? NAV_RECOVERY : NAV_BYPASS;
}

unsigned avoid_step(AvoidCore *a, RobotState *s, MotionRequest *r, uint32_t now)
{
    unsigned result;
    int32_t room = 0;
    if (a->state == AV_DONE) return AVOID_FOLLOW;
    if (a->state == AV_FAILED || a->state == AV_IDLE) return AVOID_FAILED;
    if ((uint32_t)(now - a->started_ms) > AVOID_TIME_LIMIT_MS)
    {
        (void)fail(a, s, r, AVR_TIME_LIMIT, now);
        return AVOID_FAILED;
    }
    switch (a->state)
    {
    case AV_ASSESS:
        /* Stopped at the obstacle. If the way ahead is now open the obstacle
         * has gone: continue. Otherwise remember the heading and scan. */
        s->avoid_guard = AVG_HOLD;
        stop(r);
        if (!s->motor_stopped || robot_sample_age_ms(now, s->range_timestamp_ms) > 300U ||
            (!s->range_valid && !s->range_open))
        {
            if ((uint32_t)(now - a->since_ms) > AVOID_RANGE_WAIT_MS) (void)fail(a, s, r, AVR_RANGE_INVALID, now);
            break;
        }
        if (s->range_open || s->front_distance_cm > AVOID_CLEAR_CM)
        {
            if (!a->clear_since_ms) a->clear_since_ms = now ? now : 1U;
            if ((uint32_t)(now - a->clear_since_ms) >= 500U)
            {
                s->avoid_plan = AVP_CONTINUE;
                note(s, AVR_OBSTACLE_GONE);
                s->avoid_guard = AVG_NONE;
                enter(a, s, AV_DONE, now);
            }
            break;
        }
        a->home_valid = s->sweep_imu_ok;
        a->home_cd = s->sweep_imu_heading_cd;
        a->heading_ddeg = 0;
        enter(a, s, AV_SCAN, now);
        break;
    case AV_SCAN:
        s->avoid_guard = AVG_HOLD;
        stop(r);
        if (a->phase == 0)
        {
            if (!s->motor_stopped)
            {
                if ((uint32_t)(now - a->since_ms) > AVOID_STOP_WAIT_MS) (void)fail(a, s, r, AVR_MOTION_FAILED, now);
                break;
            }
            memset(a->scan, 0, sizeof(a->scan));
            a->scan_batches = 0;
            a->phase = 1;
        }
        if (a->phase == 2)
        {
            if (s->probe_result_seq != a->probe_seq)
            {
                if ((uint32_t)(now - a->since_ms) > AVOID_PROBE_TIMEOUT_MS) (void)fail(a, s, r, AVR_PROBE_TIMEOUT, now);
                break;
            }
            scan_store(a->scan, a->scan_deg, scan_batch(s->probe_cm, s->probe_count));
            a->phase = 1;
        }
        {
            bool fine = false;
            unsigned deg = scan_next_bearing(a->scan, &fine);
            if (deg && a->scan_batches < 40U)
            {
                ++a->scan_batches;
                a->scan_deg = deg;
                probe_request(a, s, deg, true, now);
                a->phase = 2;
                break;
            }
        }
        s->probe_hold = 0;
        a->profile = scan_profile_build(a->scan);
        enter(a, s, AV_PLAN, now);
        break;
    case AV_PLAN:
        s->avoid_guard = AVG_HOLD;
        stop(r);
        plan(a, s, r, now);
        break;
    case AV_REVERSE:
        /* Too close to turn: one short straight step back along the path just
         * driven, then scan again. The forward sonar cannot see behind. */
        if (a->phase == 0)
        {
            if (!s->motor_stopped) break;
            ++a->reverses;
            leg_begin(a, s, r, -AVOID_REVERSE_STEP_MM, AVOID_CREEP_DCMS, a->along_mm, now);
            a->phase = 1;
            break;
        }
        s->avoid_guard = AVG_REVERSE;
        a->along_mm = a->leg_from_mm + leg_travel(a, s);
        if (primitive_done(s, r)) enter(a, s, AV_SCAN, now);
        else if ((uint32_t)(now - a->since_ms) > 6000U) (void)fail(a, s, r, AVR_MOTION_FAILED, now);
        break;
    case AV_TURN_OUT:
        if (turn_poll(a, s, r, now) == DONE) enter(a, s, AV_LATERAL, now);
        break;
    case AV_LATERAL:
        if (a->phase == 0)
        {
            int32_t distance = a->lateral_goal_mm - a->lateral_mm;
            s->avoid_guard = AVG_HOLD;
            stop(r);
            if (distance <= 5)
            {
                turn_to(a, s, AV_TURN_AHEAD, 0, now);
                break;
            }
            /* Facing sideways, the forward range IS the free space on this
             * side: it must hold the whole step plus the car's nose and gap. */
            result = range_ready(a, s, now, &room);
            if (result == DONE && room < distance)
            {
                s->avoid_peek_kind = AVOID_PEEK_SIDEWAYS;
                s->avoid_peek_class = PEEK_BLOCKED;
                s->avoid_peek_cm = s->front_distance_cm;
                (void)side_unusable(a, s, r, AVR_SIDES_BLOCKED, now);
            }
            else if (result == DONE)
            {
                leg_begin(a, s, r, distance, AVOID_LEG_DCMS, a->lateral_mm, now);
                a->phase = 1;
            }
            else if ((uint32_t)(now - a->since_ms) > AVOID_RANGE_WAIT_MS) (void)fail(a, s, r, AVR_RANGE_INVALID, now);
            break;
        }
        result = leg_poll(a, s, r, now);
        if (result != FAILED) a->lateral_mm = a->leg_from_mm + leg_travel(a, s);
        if (result == DONE) turn_to(a, s, AV_TURN_AHEAD, 0, now);
        else if (result == BLOCKED) (void)side_unusable(a, s, r, AVR_SIDES_BLOCKED, now);
        break;
    case AV_TURN_AHEAD:
        if (turn_poll(a, s, r, now) == DONE) enter(a, s, AV_PEEK_AHEAD, now);
        break;
    case AV_PEEK_AHEAD:
    {
        /* Looking along the original heading from sideways offset y. The face
         * was measured at face_plane; a return up to AVOID_FACE_BAND_MM beyond
         * it is still the obstacle. Anything nearer than a useful step blocks too. */
        int32_t limit = a->face_plane_mm - AVOID_SENSOR_FORWARD_MM - a->along_mm + AVOID_FACE_BAND_MM;
        if (limit < AVOID_AHEAD_MIN_MM) limit = AVOID_AHEAD_MIN_MM;
        result = peek_poll(a, s, r, limit, AVOID_PEEK_AHEAD, now);
        if (result == BLOCKED) (void)extend_lateral(a, s, r, now);
        else if (result == CLEAR)
        {
            if (a->lateral_clear_mm < 0)
            {
                /* First clear look: the sonar axis is past the edge, so the
                 * edge lies between the last blocked offset and this one. The
                 * car centre must be a full lane beyond it. */
                a->lateral_clear_mm = a->lateral_mm;
                publish_edge(a, s);
            }
            if (a->lateral_mm >= a->lateral_clear_mm + AVOID_LANE_MM - 10)
                enter(a, s, AV_ALONG, now); /* clear again from the lane itself: go */
            else
            {
                a->lateral_goal_mm = a->lateral_clear_mm + AVOID_LANE_MM;
                if (a->lateral_goal_mm > AVOID_LATERAL_MAX_MM) (void)side_unusable(a, s, r, AVR_LATERAL_LIMIT, now);
                else turn_to(a, s, AV_TURN_OUT, heading_out(a), now);
            }
        }
        break;
    }
    case AV_ALONG:
        if (a->phase == 0)
        {
            int32_t distance = a->along_goal_mm - a->along_mm;
            s->avoid_guard = AVG_HOLD;
            stop(r);
            if (distance <= 5)
            {
                turn_to(a, s, AV_TURN_IN, -heading_out(a), now);
                break;
            }
            result = range_ready(a, s, now, &room);
            if (result == DONE && room < AVOID_MIN_STEP_MM) (void)extend_lateral(a, s, r, now); /* lane blocked: go wider */
            else if (result == DONE)
            {
                leg_begin(a, s, r, room < distance ? room : distance, AVOID_LEG_DCMS, a->along_mm, now);
                a->phase = 1;
            }
            else if ((uint32_t)(now - a->since_ms) > AVOID_RANGE_WAIT_MS) (void)fail(a, s, r, AVR_RANGE_INVALID, now);
            break;
        }
        result = leg_poll(a, s, r, now);
        if (result != FAILED) a->along_mm = a->leg_from_mm + leg_travel(a, s);
        if (result == DONE)
        {
            /* A leg shortened to the measured room measures again from here. */
            if (a->along_goal_mm - a->along_mm > 15)
            {
                a->phase = 0;
                a->since_ms = now;
            }
            else turn_to(a, s, AV_TURN_IN, -heading_out(a), now);
        }
        else if (result == BLOCKED) (void)extend_lateral(a, s, r, now); /* something else in the lane: go wider */
        break;
    case AV_TURN_IN:
        if (turn_poll(a, s, r, now) == DONE) enter(a, s, AV_PEEK_IN, now);
        break;
    case AV_PEEK_IN:
        /* Facing the line from beside the obstacle: the sonar now looks square
         * at where the obstacle's side would be. The lane back to the line,
         * and a little beyond it, must be empty. */
        result = peek_poll(a, s, r, a->lateral_mm - AVOID_SENSOR_FORWARD_MM + AVOID_CROSS_BEYOND_MM, AVOID_PEEK_CROSSING, now);
        if (result == BLOCKED && (int32_t)s->avoid_peek_cm * 10 > a->lateral_mm - AVOID_SENSOR_FORWARD_MM + 20 &&
            s->avoid_peek_class == PEEK_BLOCKED)
        {
            /* The echo comes from beyond the line, so it is not the obstacle
             * being passed and going farther will not move it out of the way.
             * Twice in a row: there is no room to rejoin the line here. */
            if (a->far_blocks) (void)fail(a, s, r, AVR_ROUTE_BLOCKED, now);
            else
            {
                a->far_blocks = 1;
                a->along_goal_mm = a->along_mm + AVOID_ALONG_STEP_MM;
                if (a->along_goal_mm > AVOID_ALONG_MAX_MM) (void)fail(a, s, r, AVR_ROUTE_BLOCKED, now);
                else turn_to(a, s, AV_TURN_BACK, 0, now);
            }
        }
        else if (result == BLOCKED)
        {
            a->far_blocks = 0;
            a->along_blocked_mm = a->along_mm;
            a->along_clear_mm = -1;
            a->along_goal_mm = a->along_mm + AVOID_ALONG_STEP_MM;
            publish_end(a, s);
            if (a->along_goal_mm > AVOID_ALONG_MAX_MM) (void)fail(a, s, r, AVR_ALONG_LIMIT, now);
            else turn_to(a, s, AV_TURN_BACK, 0, now);
        }
        else if (result == CLEAR)
        {
            a->far_blocks = 0;
            if (a->along_clear_mm < 0)
            {
                /* First clear look: the obstacle ends behind the sonar axis.
                 * The whole body, plus margin, must be past that point. */
                a->along_clear_mm = a->along_mm;
                publish_end(a, s);
            }
            if (a->along_mm >= a->along_clear_mm + AVOID_BODY_PAST_MM - 10) enter(a, s, AV_CROSS, now);
            else
            {
                a->along_goal_mm = a->along_clear_mm + AVOID_BODY_PAST_MM;
                if (a->along_goal_mm > AVOID_ALONG_MAX_MM) (void)fail(a, s, r, AVR_ALONG_LIMIT, now);
                else turn_to(a, s, AV_TURN_BACK, 0, now);
            }
        }
        break;
    case AV_TURN_BACK:
        if (turn_poll(a, s, r, now) == DONE) enter(a, s, AV_ALONG, now);
        break;
    case AV_CROSS:
        if (a->phase == 0)
        {
            s->avoid_guard = AVG_HOLD;
            stop(r);
            result = range_ready(a, s, now, &room);
            /* The IR sensors reach the line after the sideways offset less
             * their distance ahead of the axle. Both legs were measured with
             * the same encoders, so their scale cancels. */
            a->cross_expected_mm = a->lateral_mm - AVOID_IR_FORWARD_MM;
            if (result == DONE && room < a->cross_expected_mm + 10) (void)fail(a, s, r, AVR_ROUTE_BLOCKED, now);
            else if (result == DONE)
            {
                int32_t distance = a->cross_expected_mm + AVOID_LINE_EXTRA_MM;
                a->cross_from_mm = a->lateral_mm;
                leg_begin(a, s, r, room < distance ? room : distance, AVOID_LEG_DCMS, 0, now);
                a->line_found = 0;
                a->phase = 1;
            }
            else if ((uint32_t)(now - a->since_ms) > AVOID_RANGE_WAIT_MS) (void)fail(a, s, r, AVR_RANGE_INVALID, now);
            break;
        }
        {
            int32_t travelled = leg_travel(a, s);
            int32_t early = a->cross_from_mm * AVOID_LINE_EARLY_PERCENT / 100;
            if (early < AVOID_LINE_EARLY_MM) early = AVOID_LINE_EARLY_MM;
            a->lateral_mm = a->cross_from_mm - travelled;
            if (a->phase == 1 && line_seen(s))
            {
                /* A line well before the expected point is some other mark
                 * (or a large odometry error): recorded, not accepted. */
                if (travelled < a->cross_expected_mm - early) s->avoid_line_early = 1;
                else if (a->line_ticks < 7U) ++a->line_ticks;
                if (a->line_ticks >= AVOID_LINE_CONFIRM_TICKS)
                {
                    a->line_found = 1;
                    stop(r);
                    a->since_ms = now;
                    a->phase = 2;
                    break;
                }
            }
            else if (a->phase == 1) a->line_ticks = 0;
            if (a->phase == 2)
            {
                if (s->motor_stopped) enter(a, s, AV_LINE_CREEP, now);
                else if ((uint32_t)(now - a->since_ms) > AVOID_STOP_WAIT_MS) (void)fail(a, s, r, AVR_MOTION_FAILED, now);
                break;
            }
            result = leg_poll(a, s, r, now);
            if (result == BLOCKED) (void)fail(a, s, r, AVR_ROUTE_BLOCKED, now);
            else if (result == DONE) turn_to(a, s, AV_TURN_ALIGN, 0, now); /* not seen: align, then search */
        }
        break;
    case AV_LINE_CREEP:
        /* Bring the axle over the line so the turn leaves the sensors on it. */
        if (a->phase == 0)
        {
            s->avoid_guard = AVG_HOLD;
            stop(r);
            result = range_ready(a, s, now, &room);
            if (result == DONE && room >= AVOID_MIN_STEP_MM)
            {
                a->cross_from_mm = a->lateral_mm;
                leg_begin(a, s, r, room < AVOID_IR_FORWARD_MM ? room : AVOID_IR_FORWARD_MM, AVOID_CREEP_DCMS, 0, now);
                a->phase = 1;
            }
            else if (result == DONE || (uint32_t)(now - a->since_ms) > AVOID_RANGE_WAIT_MS)
                turn_to(a, s, AV_TURN_ALIGN, 0, now); /* no room to creep: turn where it stands */
            break;
        }
        result = leg_poll(a, s, r, now);
        if (result != FAILED) a->lateral_mm = a->cross_from_mm - leg_travel(a, s);
        if (result == DONE || result == BLOCKED) turn_to(a, s, AV_TURN_ALIGN, 0, now);
        break;
    case AV_TURN_ALIGN:
        if (turn_poll(a, s, r, now) == DONE) enter(a, s, AV_LINE_VERIFY, now);
        break;
    case AV_LINE_VERIFY:
        /* Standing still on the original heading: the line must be seen on
         * consecutive samples before the line follower gets the car back. */
        s->avoid_guard = AVG_HOLD;
        stop(r);
        if (!s->motor_stopped) break;
        if (line_seen(s))
        {
            if (a->line_ticks < 7U) ++a->line_ticks;
            if (a->line_ticks >= AVOID_LINE_VERIFY_TICKS)
            {
                note(s, AVR_COMPLETED);
                s->avoid_guard = AVG_NONE;
                enter(a, s, AV_DONE, now);
            }
        }
        else
        {
            a->line_ticks = 0;
            if ((uint32_t)(now - a->since_ms) > 600U)
            {
                a->search_step = a->search_round = 0;
                turn_to(a, s, AV_LINE_SEARCH, search_offsets[0], now);
            }
        }
        break;
    case AV_LINE_SEARCH:
        /* Bounded search: turn +15, -15, +30, -30 degrees about the line
         * heading and back to it; then one short creep and the same again.
         * A sighting during a turn stops the turn; it still has to pass the
         * stationary check before the hand-over. */
        if (a->phase == S_CHECK)
        {
            s->avoid_guard = AVG_HOLD;
            stop(r);
            if (!s->motor_stopped) break;
            if (line_seen(s))
            {
                if (a->line_ticks < 7U) ++a->line_ticks;
                if (a->line_ticks >= AVOID_LINE_VERIFY_TICKS)
                {
                    note(s, AVR_COMPLETED);
                    s->avoid_guard = AVG_NONE;
                    enter(a, s, AV_DONE, now);
                }
            }
            else if ((uint32_t)(now - a->since_ms) > 400U)
                turn_to(a, s, AV_LINE_SEARCH, search_offsets[a->search_step], now); /* lost again: go on turning */
            break;
        }
        if (a->phase == S_CREEP_WAIT)
        {
            s->avoid_guard = AVG_HOLD;
            stop(r);
            result = range_ready(a, s, now, &room);
            if (result == DONE && room >= AVOID_LINE_SEARCH_CREEP_MM)
            {
                leg_begin(a, s, r, AVOID_LINE_SEARCH_CREEP_MM, AVOID_CREEP_DCMS, a->along_mm, now);
                a->phase = S_CREEP;
            }
            else if (result == DONE || (uint32_t)(now - a->since_ms) > AVOID_RANGE_WAIT_MS)
                (void)fail(a, s, r, AVR_LINE_NOT_FOUND, now);
            break;
        }
        if (a->phase == S_CREEP)
        {
            result = leg_poll(a, s, r, now);
            if (result != FAILED) a->along_mm = a->leg_from_mm + leg_travel(a, s);
            if (result == DONE || result == BLOCKED)
            {
                a->search_step = 0;
                turn_to(a, s, AV_LINE_SEARCH, search_offsets[0], now);
            }
            break;
        }
        if (line_seen(s))
        {
            if (a->line_ticks < 7U) ++a->line_ticks;
        }
        else a->line_ticks = 0;
        if (a->line_ticks >= AVOID_LINE_CONFIRM_TICKS)
        {
            stop(r);
            a->line_ticks = 0;
            a->since_ms = now;
            a->phase = S_CHECK;
            break;
        }
        if (turn_poll(a, s, r, now) == DONE)
        {
            if (a->search_step + 1U < 5U)
            {
                ++a->search_step;
                turn_to(a, s, AV_LINE_SEARCH, search_offsets[a->search_step], now);
            }
            else if (a->search_round + 1U < AVOID_LINE_SEARCH_ROUNDS)
            {
                ++a->search_round;
                a->phase = S_CREEP_WAIT;
                a->since_ms = now;
            }
            else (void)fail(a, s, r, AVR_LINE_NOT_FOUND, now);
        }
        break;
    default:
        (void)fail(a, s, r, AVR_MOTION_FAILED, now);
        break;
    }
    publish_position(a, s);
    return a->state == AV_DONE ? AVOID_FOLLOW : a->state == AV_FAILED ? AVOID_FAILED : AVOID_RUNNING;
}

bool avoid_motion_permitted(const RobotState *s, uint32_t now, const MotionRequest *r)
{
    if (!s->is_running || s->safety_stop || s->manual_override || s->imu_calibrating || !s->ultrasonic_enabled ||
        s->servo_pwm_status >= 2U || !s->encoder_calibrated ||
        robot_sample_age_ms(now, s->navigation_timestamp_ms) > 100U ||
        (s->nav_state != NAV_SCAN && s->nav_state != NAV_BYPASS && s->nav_state != NAV_RECOVERY))
        return false;
    if (r->mode == MOTION_STOP) return s->avoid_guard != AVG_NONE;
    switch (s->avoid_guard)
    {
    case AVG_PIVOT:
        /* Rotation about the axle centre only: equal and opposite wheels. */
        return (r->mode == MOTION_TURN && r->speed_dcms <= AVOID_SPEED_LIMIT_DCMS) ||
               (r->mode == MOTION_SPEED && r->left_dcms == -r->right_dcms && abs(r->left_dcms) <= AVOID_SPEED_LIMIT_DCMS);
    case AVG_REVERSE:
        return r->mode == MOTION_DISTANCE && r->distance_mm < 0 && r->distance_mm >= -AVOID_REVERSE_MAX_ENCODER_MM &&
               r->speed_dcms <= AVOID_SPEED_LIMIT_DCMS;
    case AVG_LEG:
        /* Bounded forward step that navigation measured room for: a fresh
         * range above the leg gate, or a fresh "nothing in range". */
        return r->mode == MOTION_DISTANCE && r->distance_mm > 0 && r->speed_dcms <= AVOID_SPEED_LIMIT_DCMS &&
               robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U &&
               (s->range_valid ? s->front_distance_cm > AVOID_LEG_GATE_CM : s->range_open != 0U);
    default:
        return false;
    }
}
bool avoid_range_exempt(const RobotState *s)
{
    return s->is_running && (s->avoid_guard == AVG_HOLD || s->avoid_guard == AVG_PIVOT || s->avoid_guard == AVG_REVERSE);
}
bool avoid_leg_range_ok(const RobotState *s, uint32_t now)
{
    if (robot_sample_age_ms(now, s->range_timestamp_ms) > 300U) return false;
    return s->range_valid ? s->front_distance_cm > AVOID_LEG_WATCHDOG_CM : s->range_open != 0U;
}
