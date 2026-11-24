#include "obstacle_bypass.h"
#include "robot_time.h"
#include "fixed_math.h"
#include <string.h>

/* Route (planner frame, sigma = +1 passing on side 0, -1 on side 1):
 *
 *        line                      u = sideways offset from the line,
 *         |      .------.              toward the side being passed
 *         |      | box  |<-- look: facing the line, the sonar hears the
 *         |      '------'      box side at ~15 cm while beside it
 *       [car] -> turn out, side-step to edge + BP_LANE_MM, turn ahead,
 *                drive past the face, turn in and look; step on 10 cm
 *                and look again until clear; then one more step of
 *                BP_PAST_MM and a confirming look; then straight in to
 *                the tape, creep onto it, turn along it.
 *
 * The depth is never assumed: the looks find where the box ends, and the
 * confirming look BP_PAST_MM further on puts the box's back corner behind
 * the car's side before it drives in. */

static int32_t iabs(int32_t v)
{
    return v < 0 ? -v : v;
}
static int16_t clip16(int32_t v)
{
    return (int16_t)(v < -32000 ? -32000 : v > 32000 ? 32000 : v);
}
static int32_t sigma(const ObstacleBypass *b)
{
    return b->side ? -1 : 1;
}
static int32_t encoder_mean_mm(const RobotState *s)
{
    return (int32_t)(((int64_t)s->left_distance_mm + s->right_distance_mm) / 2);
}
static int32_t enc_from_true(const ObstacleBypass *b, int32_t true_mm)
{
    return (int32_t)(((int64_t)true_mm * 1000 + b->odom_permille / 2) / b->odom_permille);
}
static int32_t true_from_enc(const ObstacleBypass *b, int32_t enc_mm)
{
    return (int32_t)((int64_t)enc_mm * b->odom_permille / 1000);
}
static bool motion_done(const RobotState *s, const MotionRequest *r)
{
    return s->motion_sequence == r->sequence && !s->motion_busy && s->motor_stopped;
}
static void emit(MotionRequest *r, unsigned mode, int32_t value, unsigned speed)
{
    ++r->sequence;
    r->mode = mode;
    r->left_dcms = r->right_dcms = 0;
    r->distance_mm = mode == MOTION_DISTANCE ? value : 0;
    r->angle_ddeg = mode == MOTION_TURN ? value : 0;
    r->speed_dcms = speed;
}
static void write_log(ObstacleBypass *b, unsigned kind, int32_t a, int32_t bb, int32_t c, int32_t d, bool flag)
{
    ++b->log.seq;
    b->log.kind = (uint8_t)kind;
    b->log.side = b->side;
    b->log.flag = flag;
    b->log.turns = b->turns;
    b->log.a = clip16(a);
    b->log.b = clip16(bb);
    b->log.c = clip16(c);
    b->log.d = clip16(d);
    b->hist[b->log.seq & 3U] = b->log;
}
/* Enter a state whose work starts with a motion (turn in planner 0.1 deg,
 * or a forward drive in true mm), commanded once the car has stood still. */
static ObstacleBypassState begin(ObstacleBypass *b, unsigned state, bool turn, int32_t value, uint32_t now)
{
    b->state = state;
    b->phase = 0;
    b->pend_turn = turn;
    b->pend_value = value;
    b->since_ms = now;
    b->settled = 0;
    b->samples_n = 0;
    b->stop_on_tape = 0;
    return (ObstacleBypassState)state;
}
static ObstacleBypassState turn_deg(ObstacleBypass *b, unsigned state, int32_t planner_cd, uint32_t now)
{
    /* planner_cd: wanted heading change in 0.01 deg, planner frame. */
    int32_t ddeg = (int32_t)((int64_t)planner_cd * b->turn90_ddeg / 9000);
    return begin(b, state, true, ddeg ? ddeg : (planner_cd < 0 ? -1 : 1), now);
}
static ObstacleBypassState finish(ObstacleBypass *b, MotionRequest *r, unsigned reason, uint32_t now)
{
    if (r->mode != MOTION_STOP) emit(r, MOTION_STOP, 0, BP_TURN_DCMS);
    b->reason = reason;
    if (reason == BPR_OK || reason == BPR_GONE)
    {
        write_log(b, 5, (int32_t)reason, (int32_t)((now - b->start_ms) / 1000U), b->u_mm, b->x_mm, b->searched);
        b->state = BP_DONE;
    }
    else
    {
        bool way_in = b->state == BP_DIAG;
        write_log(b, 6, (int32_t)reason, (int32_t)b->state, way_in ? b->first_dark_mm : b->x_mm,
                  way_in ? b->expect_mm : b->u_mm, way_in && b->early); /* tape-like dark seen too early */
        b->state = BP_FAILED;
    }
    b->since_ms = now;
    return (ObstacleBypassState)b->state;
}
static unsigned median_cm(const ObstacleBypass *b)
{
    uint16_t v[BP_SAMPLES];
    unsigned n = b->samples_n;
    memcpy(v, b->samples, sizeof(v));
    for (unsigned i = 1; i < n; ++i)
        for (unsigned j = i; j > 0 && v[j - 1] > v[j]; --j)
        {
            uint16_t t = v[j];
            v[j] = v[j - 1];
            v[j - 1] = t;
        }
    return n ? v[n / 2] : 0U;
}
/* Standing range: BP_SAMPLES fresh readings after BP_SETTLE_MS still.
 * 1 = *mm holds the median (4000 = no echo), 0 = waiting, -1 = no range. */
static int read_range(ObstacleBypass *b, const RobotState *s, uint32_t now, int32_t *mm)
{
    if (!b->settled)
    {
        if (!s->motor_stopped || (uint32_t)(now - b->since_ms) < BP_SETTLE_MS)
            return (uint32_t)(now - b->since_ms) > BP_RANGE_WAIT_MS + BP_SETTLE_MS ? -1 : 0;
        b->settled = 1;
        b->sample_ts = s->range_timestamp_ms; /* nothing taken while moving */
        b->samples_n = 0;
        b->wait_ms = now;
        return 0;
    }
    if (s->range_valid && s->front_distance_cm && s->range_timestamp_ms != b->sample_ts &&
        robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U)
    {
        b->sample_ts = s->range_timestamp_ms;
        b->samples[b->samples_n++] = (uint16_t)s->front_distance_cm;
        b->wait_ms = now;
        if (b->samples_n < BP_SAMPLES) return 0;
        *mm = (int32_t)median_cm(b) * 10;
        return 1;
    }
    return (uint32_t)(now - b->wait_ms) > BP_RANGE_WAIT_MS ? -1 : 0;
}
static bool room_for(int32_t reading_mm, int32_t leg_mm)
{
    return reading_mm >= 4000 || reading_mm >= leg_mm + BP_NOSE_GAP_MM;
}
static bool ir_dark(const RobotState *s)
{
    return s->line_left || s->line_right;
}

/* ---- Route pieces ------------------------------------------------------- */
static int32_t side_step_mm(const ObstacleBypass *b)
{
    return b->edge_mm[b->side] + BP_LANE_MM - b->u_mm;
}
static ObstacleBypassState turn_out(ObstacleBypass *b, uint32_t now)
{
    return turn_deg(b, BP_TURN_OUT, sigma(b) * 9000, now);
}
/* Turn to face the line and look. The look that confirms a clear one stops
 * BP_IN_TILT_CD short of square, angled forward, away from the box: the car
 * goes in from that heading, so a few degrees of turn error tilting it back
 * toward the box cannot swing its side into the box's back corner. */
static ObstacleBypassState turn_in(ObstacleBypass *b, uint32_t now)
{
    b->in_cd = b->clear_once ? 9000 - BP_IN_TILT_CD : 9000;
    return turn_deg(b, BP_TURN_IN, -sigma(b) * b->in_cd, now);
}
/* Straight in to the line (facing it, square): drive until the IR reads
 * the tape. `mm` is the standing reading toward the line, for the room check. */
static ObstacleBypassState go_in(ObstacleBypass *b, MotionRequest *r, int32_t mm, uint32_t now)
{
    int32_t sine, cosine;
    fx_sincos_q15(b->in_cd, &sine, &cosine);
    int32_t path = (int32_t)((int64_t)b->u_mm * 32768 / (sine > 0 ? sine : 1)); /* to the line, along the heading */
    b->expect_mm = path - BP_IR_FORWARD_MM > 0 ? path - BP_IR_FORWARD_MM : 0;
    int32_t leg = b->expect_mm + BP_IR_FORWARD_MM;
    if (!room_for(mm, leg))
    {
        write_log(b, 2, leg + BP_NOSE_GAP_MM, mm, BP_TURN_IN, 0, false);
        return finish(b, r, BPR_NO_ROOM_AHEAD, now);
    }
    b->rise_ok = 0;
    b->dark_n[0] = b->dark_n[1] = 0;
    b->early = 0;
    b->first_dark_mm = -1;
    b->in_ticks = b->in_dark[0] = b->in_dark[1] = 0;
    b->seek_more = 0;
    return begin(b, BP_DIAG, false, b->expect_mm + BP_LINE_EXTRA_MM + b->expect_mm * BP_LINE_EXTRA_PERCENT / 100,
                 now);
}

/* A look saw the box side: one step further along and look again. */
static ObstacleBypassState box_side_seen(ObstacleBypass *b, MotionRequest *r, int32_t mm, uint32_t now)
{
    b->clear_once = 0;
    if (b->peeks >= BP_PEEKS_MAX || b->x_mm + BP_PEEK_STEP_MM > BP_ALONG_MAX_MM)
        return finish(b, r, BPR_TOO_LONG, now);
    /* The reading is the real gap from the axle to the box side: use it
     * for the sideways estimate, and win back any lane the car has lost
     * to unseen slide by backing away from the box. */
    int32_t gap = mm + BP_SENSOR_FWD_MM;
    b->u_mm = b->edge_mm[b->side] + gap;
    if (BP_LANE_MM - gap > BP_LANE_FIX_MM)
    {
        int32_t back = BP_LANE_MM - gap;
        return begin(b, BP_BACKOFF, false, -(back > BP_BACKOFF_MAX_MM ? BP_BACKOFF_MAX_MM : back), now);
    }
    return turn_deg(b, BP_TURN_BACK, sigma(b) * b->in_cd, now);
}
/* Square-up: next heading offset +1, +2, -1, -2 steps from the first. */
static ObstacleBypassState square_next(ObstacleBypass *b, uint32_t now)
{
    static const int8_t steps[4] = {1, 2, -1, -2};
    int32_t want = steps[b->sq_try & 3U] * BP_SQUARE_STEP_CD;
    ++b->sq_try;
    int32_t turn = want - b->sq_cd;
    b->sq_cd = want;
    return turn_deg(b, BP_SQUARE, turn, now);
}
/* The first look read clear and nothing put it right: not believed (the box
 * side must be beside the sonar there). Back to the line heading (undoing
 * offset_cd) and one normal step on; two clear looks are still needed. */
static ObstacleBypassState first_not_clear(ObstacleBypass *b, MotionRequest *r, int32_t offset_cd, uint32_t now)
{
    b->clear_once = 0;
    if (b->x_mm + BP_PEEK_STEP_MM > BP_ALONG_MAX_MM) return finish(b, r, BPR_TOO_LONG, now);
    return turn_deg(b, BP_TURN_BACK, sigma(b) * b->in_cd - offset_cd, now);
}

/* What a state does once its motion has ended and the car stands still. */
static ObstacleBypassState after_motion(ObstacleBypass *b, const RobotState *s, MotionRequest *r, uint32_t now)
{
    int32_t mm = 0;
    int got;
    switch (b->state)
    {
    case BP_TURN_OUT:
    {
        int32_t leg = side_step_mm(b);
        if ((got = read_range(b, s, now, &mm)) <= 0) return got < 0 ? finish(b, r, BPR_RANGE, now) : BP_TURN_OUT;
        if (room_for(mm, leg)) return begin(b, BP_SIDE, false, leg, now);
        write_log(b, 2, leg + BP_NOSE_GAP_MM, mm, BP_TURN_OUT, 0, !b->other_tried);
        if (b->other_tried) return finish(b, r, BPR_NO_ROOM_SIDE, now);
        /* Try the other side: turn round on the spot (box ~28 cm ahead of
         * the start is outside the 17 cm swing). */
        b->other_tried = 1;
        int32_t back = -sigma(b) * 18000;
        b->u_mm = -b->u_mm;
        b->side ^= 1U;
        return turn_deg(b, BP_TURN_OUT, back, now);
    }
    case BP_SIDE:
        b->u_mm += true_from_enc(b, encoder_mean_mm(s) - b->enc0_mm);
        return turn_deg(b, BP_TURN_AHEAD, -sigma(b) * 9000, now);
    case BP_TURN_AHEAD:
    {
        int32_t leg = b->peek_x_mm - b->x_mm;
        if (leg < 0) leg = 0;
        if ((got = read_range(b, s, now, &mm)) <= 0) return got < 0 ? finish(b, r, BPR_RANGE, now) : BP_TURN_AHEAD;
        if (!room_for(mm, leg))
        {
            write_log(b, 2, leg + BP_NOSE_GAP_MM, mm, BP_TURN_AHEAD, 0, false);
            return finish(b, r, BPR_NO_ROOM_AHEAD, now);
        }
        return leg ? begin(b, BP_ALONG, false, leg, now) : turn_in(b, now);
    }
    case BP_ALONG:
    case BP_STEP:
        b->x_mm += true_from_enc(b, encoder_mean_mm(s) - b->enc0_mm);
        return turn_in(b, now);
    case BP_TURN_IN:
    {
        /* Facing the line: the box side, if the sonar is still beside it,
         * reads about lane - sonar offset. */
        int32_t limit = BP_LANE_MM - BP_SENSOR_FWD_MM + BP_PEEK_BAND_MM;
        if ((got = read_range(b, s, now, &mm)) <= 0) return got < 0 ? finish(b, r, BPR_RANGE, now) : BP_TURN_IN;
        bool blocked = mm <= limit;
        ++b->peeks;
        write_log(b, 3, b->x_mm, mm, limit, b->peeks + (!blocked && b->clear_once ? 100 : 0), blocked);
        if (!blocked && b->peeks == 1U && BP_SQUARE_TRIES > 0U)
        {
            /* Sonar just past the face: the box side must be there, so a
             * clear reading means the car is off square (21 Nov 19:19: ~15 deg,
             * the flat side bounced the ping away). Square up on the side. */
            b->sq_try = 0;
            b->sq_cd = 0;
            b->sq_best_cd = 0;
            b->sq_best_mm = -1;
            return square_next(b, now);
        }
        if (!blocked && b->peeks == 1U && BP_FIRST_LOOK_TRUSTED == 0)
            return first_not_clear(b, r, 0, now);
        if (!blocked)
        {
            /* First clear look: the box ends somewhere behind the sonar, maybe
             * just behind it, and the car's side (half width 8 cm) would clip
             * its corner going straight in. Step BP_PAST_MM on and look again:
             * a second clear look means the whole body is past the box. */
            if (b->clear_once) return go_in(b, r, mm, now);
            b->clear_once = 1;
            return turn_deg(b, BP_TURN_BACK, sigma(b) * b->in_cd, now);
        }
        return box_side_seen(b, r, mm, now);
    }
    case BP_SQUARE:
    {
        int32_t limit = BP_LANE_MM - BP_SENSOR_FWD_MM + BP_PEEK_BAND_MM;
        if (b->sq_try > BP_SQUARE_TRIES) return box_side_seen(b, r, b->sq_best_mm, now); /* turned to the best */
        if ((got = read_range(b, s, now, &mm)) <= 0) return got < 0 ? finish(b, r, BPR_RANGE, now) : BP_SQUARE;
        bool blocked = mm <= limit;
        write_log(b, 0, b->sq_cd / 10, mm, limit, b->sq_try, blocked);
        if (blocked && (b->sq_best_mm < 0 || mm < b->sq_best_mm))
        {
            b->sq_best_mm = mm;
            b->sq_best_cd = b->sq_cd;
        }
        if (b->sq_try < BP_SQUARE_TRIES) return square_next(b, now);
        /* Shortest echo = nearest square: keep that heading as the new square. */
        if (b->sq_best_mm >= 0)
        {
            ++b->sq_try;
            write_log(b, 0, b->sq_best_cd / 10, b->sq_best_mm, limit, 9, true);
            return turn_deg(b, BP_SQUARE, b->sq_best_cd - b->sq_cd, now);
        }
        return first_not_clear(b, r, b->sq_cd, now); /* never echoed */
    }
    case BP_BACKOFF:
        b->u_mm -= true_from_enc(b, encoder_mean_mm(s) - b->enc0_mm); /* reversing: away from the line */
        return turn_deg(b, BP_TURN_BACK, sigma(b) * b->in_cd, now);
    case BP_TURN_BACK:
    {
        int32_t step = b->clear_once ? BP_PAST_MM : BP_PEEK_STEP_MM;
        if ((got = read_range(b, s, now, &mm)) <= 0) return got < 0 ? finish(b, r, BPR_RANGE, now) : BP_TURN_BACK;
        if (!room_for(mm, step))
        {
            write_log(b, 2, step + BP_NOSE_GAP_MM, mm, BP_TURN_BACK, 0, false);
            return finish(b, r, BPR_NO_ROOM_AHEAD, now);
        }
        return begin(b, BP_STEP, false, step, now);
    }
    case BP_CREEP:
        return turn_deg(b, BP_ALIGN, sigma(b) * b->cross_cd, now);
    case BP_ALIGN:
    case BP_SEARCH:
    {
        /* Standing on the line heading: the tape must be under the IR. */
        if (!s->motor_stopped) return (ObstacleBypassState)b->state;
        if (!b->settled)
        {
            b->settled = 1;
            b->wait_ms = now;
            b->verify_n = 0;
        }
        /* "Right IR" is the middle sensor: how the line follower rides. */
        if (s->line_right) ++b->verify_n;
        if (b->verify_n >= BP_VERIFY_DARK) return finish(b, r, BPR_OK, now);
        if ((uint32_t)(now - b->wait_ms) < BP_VERIFY_WAIT_MS) return (ObstacleBypassState)b->state;
        /* Not there: turn +20 deg, then -40, each stopping on the tape. */
        /* Search done: the left sensor on the tape still beats stopping (the
         * follower steers back onto the right one). */
        if (b->search_k >= 2U) return finish(b, r, ir_dark(s) ? BPR_OK : BPR_LOST_LINE, now);
        b->searched = 1;
        ObstacleBypassState st = turn_deg(b, BP_SEARCH, b->search_k++ ? -2 * BP_SEARCH_CD : BP_SEARCH_CD, now);
        b->stop_on_tape = 1;
        return st;
    }
    default:
        break;
    }
    return (ObstacleBypassState)b->state;
}

/* Straight in: watch both IR sensors. Each one's first dark reading inside
 * the window is where it reached the tape. The sensors sit 2 x 15 mm apart
 * across the car, so if the car is not square to the tape one of them gets
 * there first, by 30 / tan(A) for a crossing angle A: which one says which
 * way it is skewed, the distance by how much. Then stop, creep so the axle
 * ends with the middle sensor ("Right IR") over the tape, and turn onto the line by A
 * (90 deg when square), which takes out the heading error of the route. */
static ObstacleBypassState end_diag(ObstacleBypass *b, const RobotState *s, MotionRequest *r, int32_t done,
                                    uint32_t now)
{
    /* Sensors: index 1 "Right IR" = middle, on the car's centre line; index
     * 0 "Left IR" = BP_IR_SPACING_MM to the car's physical right. Facing the
     * line from side 0 (the car's right of it), the car's right points along
     * the original travel; from side 1, its left does. At a crossing angle A
     * (90 = square, < 90 = pointing forward along the line) the Left IR
     * reaches the tape D cot(A) later than the middle one from side 0, and
     * that much earlier from side 1. */
    bool both = b->rise_ok == 3U;
    int32_t first = both ? (b->rise_mm[0] < b->rise_mm[1] ? b->rise_mm[0] : b->rise_mm[1])
                         : b->rise_mm[b->rise_ok == 2U ? 1 : 0];
    int32_t lag = both ? b->rise_mm[0] - b->rise_mm[1] : 0; /* Left IR minus middle */
    int32_t a_cd = both ? fx_atan2_cd(BP_IR_SPACING_MM, b->side ? -lag : lag) : b->in_cd;
    bool measured = both && a_cd >= b->in_cd - BP_CROSS_TOL_CD && a_cd <= b->in_cd + BP_CROSS_TOL_CD;
    b->cross_cd = measured ? a_cd : b->in_cd;
    int32_t sine, cosine;
    fx_sincos_q15(b->cross_cd, &sine, &cosine);
    /* Drive on until the axle is over the tape centre, so that after the turn
     * the middle sensor is. Reference: where the middle sensor reached the
     * tape edge (WP_TAPE_HALF_MM from its centre); the axle was then
     * BP_IR_FORWARD_MM behind it. Only the Left IR seen: it sits
     * D cos(A) further along the line, toward (side 0) or away from the side. */
    int32_t at_mm, ref;
    if (b->rise_ok & 2U)
    {
        at_mm = WP_TAPE_HALF_MM;
        ref = b->rise_mm[1];
    }
    else
    {
        int32_t along = (int32_t)((int64_t)BP_IR_SPACING_MM * cosine / 32768);
        at_mm = WP_TAPE_HALF_MM + (b->side ? -along : along);
        ref = b->rise_mm[0];
    }
    int32_t creep = BP_IR_FORWARD_MM + (int32_t)((int64_t)at_mm * 32768 / (sine > 0 ? sine : 1)) - (done - ref);
    write_log(b, 4, first, b->expect_mm, measured ? b->cross_cd / 10 : 0, lag, b->early);
    emit(r, MOTION_STOP, 0, BP_DRIVE_DCMS);
    b->x_mm += (int32_t)((int64_t)done * cosine / 32768);
    b->u_mm -= (int32_t)((int64_t)done * sine / 32768);
    (void)s;
    if (creep < 5) return turn_deg(b, BP_ALIGN, sigma(b) * b->cross_cd, now);
    return begin(b, BP_CREEP, false, creep, now);
}
static ObstacleBypassState diag_watch(ObstacleBypass *b, const RobotState *s, MotionRequest *r, uint32_t now)
{
    int32_t done = true_from_enc(b, encoder_mean_mm(s) - b->enc0_mm);
    int32_t early = b->expect_mm * BP_LINE_EARLY_PERCENT / 100;
    bool in_window = done + (early > BP_LINE_EARLY_MM ? early : BP_LINE_EARLY_MM) >= b->expect_mm;
    bool dark[2] = {s->line_left != 0, s->line_right != 0};
    if (b->in_ticks < 65535U) ++b->in_ticks;
    for (unsigned k = 0; k < 2U; ++k)
    {
        if (dark[k] && b->in_dark[k] < 65535U) ++b->in_dark[k];
        if (!dark[k])
        {
            b->dark_n[k] = 0;
            continue;
        }
        if (b->dark_n[k] < 255U) ++b->dark_n[k];
        if (b->first_dark_mm < 0) b->first_dark_mm = done;
        if (b->rise_ok & (1U << k)) continue;
        if (b->dark_n[k] == 1U) b->rise_mm[k] = done;
        if (b->dark_n[k] == BP_LINE_CONFIRM_TICKS)
        {
            if (in_window) b->rise_ok |= 1U << k;
            else b->early = 1;
        }
    }
    if (b->rise_ok == 3U) return end_diag(b, s, r, done, now);
    if (b->rise_ok)
    {
        int32_t first = b->rise_mm[b->rise_ok == 2U ? 1 : 0];
        if (done - first > BP_SECOND_MAX_MM || motion_done(s, r)) return end_diag(b, s, r, done, now);
    }
    if (!motion_done(s, r)) return BP_DIAG;
    /* What the IR saw on the way (21 Nov: crossed the tape, never read dark). */
    if (!b->seek_more) write_log(b, 7, b->in_ticks, b->in_dark[0], b->in_dark[1], done, false);
    if (BP_LINE_SEEK_FOREVER)
    {
        /* No tape yet: drive straight on (BP_LINE_SEEK_FOREVER). The start
         * of the way in is kept, so `done` still counts from there. */
        b->seek_more = 1;
        emit(r, MOTION_DISTANCE, enc_from_true(b, BP_LINE_SEEK_CHUNK_MM), BP_DRIVE_DCMS);
        return BP_DIAG;
    }
    return finish(b, r, BPR_NO_LINE, now); /* drove the whole window without the tape */
}

/* ---- Public ------------------------------------------------------------- */
void obstacle_bypass_default_input(ObstacleBypassInput *in)
{
    memset(in, 0, sizeof(*in));
    in->edge_mm[0] = in->edge_mm[1] = BP_DEFAULT_EDGE_MM;
    in->turn90_ddeg = WP_TURN_90_DDEG;
    in->odom_permille = WP_ODOM_PERMILLE;
}

void obstacle_bypass_start(ObstacleBypass *b, const ObstacleBypassInput *in, uint32_t now)
{
    uint8_t seq = b->log.seq;
    memset(b, 0, sizeof(*b));
    b->log.seq = seq;
    b->start_ms = now;
    b->edges_known = in->edges_known;
    for (unsigned k = 0; k < 2U; ++k)
        b->edge_mm[k] = in->edges_known && in->edge_mm[k] > 0 ? in->edge_mm[k] : in->edges_known ? 0 : BP_DEFAULT_EDGE_MM;
    b->width_mm = in->width_mm;
    b->turn90_ddeg = in->turn90_ddeg > 0 ? in->turn90_ddeg : WP_TURN_90_DDEG;
    b->odom_permille = in->odom_permille > 0 ? in->odom_permille : WP_ODOM_PERMILLE;
    /* The shorter side-step; a tie (or no width probe) takes the default. */
    if (in->edges_known)
        b->side = b->edge_mm[1] + BP_SIDE_TIE_MM < b->edge_mm[0] ? 1U : 0U;
    else
        b->side = BP_DEFAULT_SIDE;
    b->u_mm = b->side ? -in->y_mm : in->y_mm;
    write_log(b, 0, b->turn90_ddeg, b->odom_permille, in->y_mm, 0, false); /* setup */
    (void)begin(b, BP_LOOK, false, 0, now);
    b->phase = 2; /* no motion first: just read the range */
}

void obstacle_bypass_abort(ObstacleBypass *b, MotionRequest *r, unsigned reason, uint32_t now)
{
    if (b->state != BP_IDLE && b->state != BP_DONE && b->state != BP_FAILED) (void)finish(b, r, reason, now);
}

ObstacleBypassState obstacle_bypass_step(ObstacleBypass *b, const RobotState *s, MotionRequest *r, uint32_t now)
{
    if (b->state == BP_IDLE || b->state == BP_DONE || b->state == BP_FAILED) return (ObstacleBypassState)b->state;
    /* The way in is exempt with BP_LINE_SEEK_FOREVER: the box is cleared,
     * only the tape is left to find. */
    if ((uint32_t)(now - b->start_ms) > BP_TIME_LIMIT_MS && !(BP_LINE_SEEK_FOREVER && b->state == BP_DIAG))
        return finish(b, r, BPR_TIMEOUT, now);
    if (b->state == BP_LOOK)
    {
        int32_t mm = 0;
        int got = read_range(b, s, now, &mm);
        if (got < 0) return finish(b, r, BPR_RANGE, now);
        if (!got) return BP_LOOK;
        if (mm > BP_FACE_MAX_MM) return finish(b, r, BPR_GONE, now);
        b->face_mm = mm;
        /* First look with the sonar just past the face plane: no depth
         * assumed, the looks find where the box ends. When the car faces the
         * line the sonar is level with the axle. */
        b->peek_x_mm = mm + BP_SENSOR_FWD_MM + BP_PEEK_PAST_MM;
        write_log(b, 1, side_step_mm(b), mm, b->peek_x_mm, b->edge_mm[b->side], b->edges_known);
        return turn_out(b, now);
    }
    if (b->phase == 0)
    {
        /* Stand still for BP_PRE_MOVE_MS (turning straight out of a drive
         * slipped the wheels), then command the move. */
        if (!motion_done(s, r))
        {
            b->since_ms = now;
            return (ObstacleBypassState)b->state;
        }
        if ((uint32_t)(now - b->since_ms) < BP_PRE_MOVE_MS) return (ObstacleBypassState)b->state;
        if (b->pend_turn)
        {
            ++b->turns;
            emit(r, MOTION_TURN, b->pend_value, BP_TURN_DCMS);
        }
        else
        {
            int32_t enc = enc_from_true(b, b->pend_value);
            b->enc0_mm = encoder_mean_mm(s);
            emit(r, MOTION_DISTANCE, enc ? enc : 1, BP_DRIVE_DCMS);
        }
        b->phase = 1;
        b->since_ms = now;
        return (ObstacleBypassState)b->state;
    }
    if (b->phase == 1)
    {
        if (b->state == BP_DIAG) return diag_watch(b, s, r, now);
        if (b->stop_on_tape && s->line_right && r->mode != MOTION_STOP) emit(r, MOTION_STOP, 0, BP_TURN_DCMS);
        if (!motion_done(s, r)) return (ObstacleBypassState)b->state;
        b->phase = 2;
        b->since_ms = now;
        b->settled = 0;
        b->samples_n = 0;
    }
    return after_motion(b, s, r, now);
}

bool obstacle_bypass_motion_ok(const RobotState *s, const MotionRequest *r, uint32_t now)
{
    if (r->mode == MOTION_STOP) return true;
    if (r->mode == MOTION_TURN)
        return iabs(r->angle_ddeg) <= 2 * WP_TURN_90_MAX_DDEG && r->speed_dcms <= BP_TURN_DCMS;
    if (r->mode == MOTION_DISTANCE && r->distance_mm < 0)
        /* Lane restore only: short, slow, straight back from the box side. */
        return r->distance_mm >= -(BP_BACKOFF_MAX_MM * 1000 / WP_ODOM_SELF_MIN_PERMILLE + 1) &&
               r->speed_dcms <= BP_DRIVE_DCMS;
    if (r->mode == MOTION_DISTANCE)
        return r->distance_mm > 0 && r->distance_mm <= BP_MAX_LEG_MM * 1000 / WP_ODOM_SELF_MIN_PERMILLE &&
               r->speed_dcms <= BP_DRIVE_DCMS && s->range_valid &&
               robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U && s->front_distance_cm > 10U;
    return false;
}

bool obstacle_bypass_next_log(const ObstacleBypass *b, uint8_t *cursor, ObstacleBypassLog *out)
{
    uint8_t behind = (uint8_t)(b->log.seq - *cursor);
    if (!behind) return false;
    if (behind > 4U) *cursor = (uint8_t)(b->log.seq - 4U);
    ++*cursor;
    *out = b->hist[*cursor & 3U];
    return out->seq == *cursor;
}
