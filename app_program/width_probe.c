#include "width_probe.h"
#include "fixed_math.h"
#include "robot_time.h"
#include <stdlib.h>
#include <string.h>

/* ---- Small helpers ------------------------------------------------------ */
static int32_t wrap_cd(int32_t d)
{
    while (d > 18000) d -= 36000;
    while (d <= -18000) d += 36000;
    return d;
}
static int32_t iabs(int32_t v)
{
    return v < 0 ? -v : v;
}
static int16_t clip16(int32_t v)
{
    return (int16_t)(v < -32000 ? -32000 : v > 32000 ? 32000 : v);
}
static bool compass_present(const RobotState *s)
{
    return s->sweep_imu_ok && s->sweep_imu_heading_cd <= 35999U;
}
static bool compass_usable(const WidthProbe *p, const RobotState *s)
{
    return !p->compass_off && p->home_ok && compass_present(s);
}
static int32_t compass_delta_cd(const WidthProbe *p, const RobotState *s)
{
    return wrap_cd((int32_t)s->sweep_imu_heading_cd - (int32_t)p->home_cd);
}
/* Compass heading now minus at the start, 0.1 deg (clockwise +), for the
 * measure log; WP_NO_HEADING when there is no compass reading. Logged even
 * when the probe no longer steers by the compass (19 Nov: is the car still
 * square to the box after the side-steps?). */
static int32_t heading_log(const WidthProbe *p, const RobotState *s)
{
    return p->home_ok && compass_present(s) ? compass_delta_cd(p, s) / 10 : WP_NO_HEADING;
}
/* Heading relative to the start, planner frame (+ = planner-positive turn).
 * Encoder estimate: turns are commanded out and back with equal commands. */
static int32_t heading_cd(const WidthProbe *p, const RobotState *s)
{
    (void)s;
    return p->est_cd;
}
static int32_t encoder_mean_mm(const RobotState *s)
{
    return (int32_t)(((int64_t)s->left_distance_mm + s->right_distance_mm) / 2);
}
/* Left/right turn trim (config WP_TURN_TRIM_PERMILLE): planner-positive
 * turns shorter, negative ones longer, by the same fraction. */
static int32_t trim_turn(int32_t ddeg)
{
    if (!WP_TURN_TRIM_PERMILLE || !ddeg) return ddeg;
    int64_t v = (int64_t)ddeg * (ddeg > 0 ? 1000 - WP_TURN_TRIM_PERMILLE : 1000 + WP_TURN_TRIM_PERMILLE);
    int32_t out = (int32_t)((v + (v >= 0 ? 500 : -500)) / 1000);
    return out ? out : (ddeg > 0 ? 1 : -1);
}
static void emit(MotionRequest *r, unsigned mode, int32_t value, unsigned speed)
{
    ++r->sequence;
    r->mode = mode;
    r->left_dcms = r->right_dcms = 0;
    r->distance_mm = mode == MOTION_DISTANCE ? value : 0;
    r->angle_ddeg = mode == MOTION_TURN ? trim_turn(value) : 0;
    r->speed_dcms = speed;
}
static bool motion_done(const RobotState *s, const MotionRequest *r)
{
    return s->motion_sequence == r->sequence && !s->motion_busy && s->motor_stopped;
}
static void enter(WidthProbe *p, unsigned state, uint32_t now)
{
    p->state = state;
    p->since_ms = now;
    p->samples_n = 0;
    p->settled = 0;
}
static void write_log(WidthProbe *p, unsigned kind, int32_t a, int32_t b, int32_t c, int32_t d, bool off)
{
    ++p->log.seq;
    p->log.kind = (uint8_t)kind;
    p->log.side = p->side;
    p->log.off_face = off;
    p->log.y_mm = clip16(a);
    p->log.range_mm = clip16(b);
    p->log.expect_mm = clip16(c);
    p->log.extra_mm = clip16(d);
    p->log.moves = p->moves;
    p->hist[p->log.seq & 3U] = p->log;
}
/* ---- Tape re-reference ------------------------------------------------- */
/* The car starts on the black line. The IR line sensors sit WP_IR_FORWARD_MM
 * ahead of the axle, so at heading phi (planner frame, + toward +y) their
 * centre is at y + WP_IR_FORWARD_MM x sin(phi). Every main turn and sideways
 * drive is watched, and each tape edge one sensor sees becomes an estimated
 * position of the pair centre. Each sensor crosses the tape on its own (they
 * are 3 cm apart, the tape 1.8 cm wide): the middle of its dark stretch is
 * where that sensor was over the tape centre. The two sensors sit either side
 * of the pair centre, so the average of their two middles is where the pair
 * centre was over it; the tape is really at y = 0, so that average is the
 * error of the estimate. Far out the drives cross the tape; within
 * WP_IR_FORWARD_MM the sensors sweep across it during the 90 degree turns.
 * (19 Nov: the car slid ~0.5 cm per move toward side 1, unseen.) */
static int32_t tape_coord(const WidthProbe *p, const RobotState *s)
{
    return p->tape_turn ? s->left_distance_mm - s->right_distance_mm : encoder_mean_mm(s);
}
static bool eye_dark(const RobotState *s, unsigned k)
{
    return k ? s->line_right : s->line_left;
}
static unsigned tape_kind(const WidthProbe *p)
{
    return p->tape_turn ? (p->then_measure ? 2U : 0U) : 1U;
}
static int32_t ir_lateral(int32_t phi_cd);
/* A tape crossing that was not used (kind 7, off_face 1): the field runs had
 * no tape fixes at all and nothing said why. */
static void tape_reject(WidthProbe *p, int32_t why, int32_t b, int32_t c, unsigned sensor)
{
    write_log(p, 7, why, b, c, 10 * (int32_t)tape_kind(p) + (int32_t)sensor, true);
}
/* One sensor crossed in this move and the other did not: no fix. */
static void tape_unpaired(WidthProbe *p)
{
    if (p->eye[0].mid_ok == p->eye[1].mid_ok) return;
    unsigned k = p->eye[1].mid_ok ? 1U : 0U;
    tape_reject(p, WP_TAPE_REJ_ONE, p->eye[k].mid_ir, 0, k);
    p->eye[0].mid_ok = p->eye[1].mid_ok = 0;
}
static void tape_arm(WidthProbe *p, const RobotState *s, bool turn)
{
    if (turn && !p->then_measure) tape_unpaired(p); /* before the new move clears it */
    p->tape_turn = turn;
    p->tape_armed = 1;
    p->tape_c0 = tape_coord(p, s);
    p->drive_y0 = p->y_mm;
    if (turn && !p->then_measure)
    {
        p->eye[0].mid_ok = p->eye[1].mid_ok = 0; /* a new move: pair up afresh */
        p->sweep_used = 0;
    }
    for (unsigned k = 0; k < 2U; ++k)
    {
        WidthProbeEye *e = &p->eye[k];
        bool dark = eye_dark(s, k);
        e->rise_raw = e->fall_raw = e->fall3 = 0;
        /* Something changed while not watched (compass nudge): start over. */
        if (dark != (e->phase != 0U))
        {
            e->phase = dark ? 3U : 0U;
            e->rise_ok = 0;
        }
    }
    /* A turn facing the box near the line: the sensors straddle the tape and
     * swing across its edges; the position there is close to known anyway. */
    if (turn && iabs(p->y_mm) < WP_TAPE_NEAR_MM) p->tape_armed = 0;
    /* 10:59 run: 90 deg sweeps read the tape 3-7 cm wide and scattered +-3 cm.
     * With the line check they are not needed. */
    if (turn && (WP_RECENTRE || !WP_USE_TAPE)) p->tape_armed = 0;
    /* A sweep assumes the turn reaches 90 deg: with the sensors 12 cm out, a
     * turn 10 deg short puts the fix ~1 cm out. Skip sweeps when the turns
     * look off: the turn check did not pass and the probe had to move its
     * 90 deg command more than 5 % from the configured one. */
    if (turn && !p->cal_ok && iabs(p->turn90_ddeg - WP_TURN_90_DDEG) * 20 > WP_TURN_90_DDEG) p->tape_armed = 0;
    p->seen_dark = 0;
    if (!p->tape_armed) return;
    for (unsigned k = 0; k < 2U; ++k)
    {
        if (!eye_dark(s, k)) continue;
        p->seen_dark |= (uint8_t)(1U << k);
        /* Dark with no start seen: this crossing cannot be used. */
        if (p->eye[k].phase == 3U) tape_reject(p, WP_TAPE_REJ_DARK_AT_START, p->y_mm + ir_lateral(p->est_cd), 0, k);
    }
}
static void tape_watch(WidthProbe *p, const RobotState *s)
{
    if (!p->tape_armed) return;
    for (unsigned k = 0; k < 2U; ++k)
    {
        WidthProbeEye *e = &p->eye[k];
        bool dark = eye_dark(s, k);
        if (dark) p->seen_dark |= (uint8_t)(1U << k);
        if (e->phase == 0U && dark)
        {
            e->rise_c = tape_coord(p, s);
            e->rise_raw = 1;
            e->rise_ok = 0;
            e->rise_kind = (uint8_t)tape_kind(p);
            e->phase = 1;
        }
        else if (e->phase != 0U && !dark && !e->fall_raw)
        {
            e->fall_c = tape_coord(p, s);
            e->fall_raw = e->phase == 1U; /* from phase 3 the start is unknown */
            e->fall3 = e->phase == 3U;    /* ... but the far edge is known (relative fix) */
            if (e->phase == 3U) e->rise_ok = 0;
            e->phase = 0;
        }
    }
}
static int32_t ir_lateral(int32_t phi_cd)
{
    int32_t sine, cosine;
    fx_sincos_q15(phi_cd, &sine, &cosine);
    return (int32_t)((int64_t)WP_IR_FORWARD_MM * sine / 32768);
}
/* Estimated pair-centre position at watch coordinate c of the motion that
 * just ended (turn: heading linear in the wheel travel; drive: est_cd). */
static int32_t ir_at(const WidthProbe *p, int32_t c, int32_t c_end)
{
    if (p->tape_turn)
    {
        int32_t span = c_end - p->tape_c0, done = c - p->tape_c0;
        int32_t phi = p->turn_from_cd;
        if (span)
        {
            if ((span > 0) != (done > 0)) done = 0;
            if (iabs(done) > iabs(span)) done = span;
            phi += (int32_t)((int64_t)(p->est_cd - p->turn_from_cd) * done / span);
        }
        return p->y_mm + ir_lateral(phi);
    }
    int32_t sine, cosine;
    fx_sincos_q15(p->est_cd, &sine, &cosine);
    int32_t moved = (int32_t)((int64_t)(c - p->tape_c0) * p->odom_permille / 1000);
    return p->drive_y0 + (int32_t)((int64_t)moved * sine / 32768) + ir_lateral(p->est_cd);
}
/* At the end of a watched motion (a drive's travel already in y_mm): convert
 * each sensor's tape edges; once both sensors have crossed, correct y_mm.
 * Bracket data taken since the last fix were measured in the same drifted
 * frame: shift them by their share of the correction. */
/* Correct y_mm by delta (true minus estimate) after an absolute fix (tape
 * crossing or line check). Bracket data taken since the last fix were measured
 * in the same drifted frame: shift them by their share of the correction. */
/* learn = 0 (relative tape fix): shift only; no slide learning, no record
 * (the caller writes its own). */
/* learn: 0 = no slide learning, else the gain divisor (2 = half gain for a
 * fix ~0.5 cm uncertain, 1 = full gain). */
static void apply_fix_r(WidthProbe *p, int32_t delta, int32_t span, int learn, int retro_div);
static void apply_fix(WidthProbe *p, int32_t delta, int32_t span, int learn)
{
    apply_fix_r(p, delta, span, learn, 1);
}
/* retro_div: share of delta given back to the bracket points (1 all, 2 half,
 * 0 none). */
static void apply_fix_r(WidthProbe *p, int32_t delta, int32_t span, int learn, int retro_div)
{
    /* The slide builds up move by move (19 Nov: steady ~0.5 cm per move), so
     * a point taken k of the n moves since the last fix carries k/n of it. */
    unsigned mask = p->dirty;
    int32_t n = (int32_t)(uint8_t)(p->moves - p->fix_mv);
    if (n < 1) n = 1;
    for (unsigned side = 0; side < 2U; ++side)
    {
        if (!(mask & (1U << side))) continue;
        int32_t du = side ? -delta : delta; /* offsets are measured toward each side */
        du = retro_div ? du / retro_div : 0;
        int32_t kf = (int32_t)p->face_mv[side] - p->fix_mv, ko = (int32_t)p->off_mv[side] - p->fix_mv;
        kf = kf < 0 ? 0 : kf > n ? n : kf;
        ko = ko < 0 ? 0 : ko > n ? n : ko;
        p->face_u[side] += du * kf / n;
        if (p->off_u[side] >= 0)
        {
            p->off_u[side] += du * ko / n;
            if (p->off_u[side] < 0) p->off_u[side] = 0;
        }
        if (p->edge_done & (1U << side))
        {
            int32_t corr = p->edge_mm[side] - p->edge_u[side]; /* spill and beam shift */
            p->edge_u[side] = (p->face_u[side] + p->off_u[side]) / 2;
            p->edge_mm[side] = p->edge_u[side] + corr;
        }
    }
    p->dirty = 0;
    bool moved = p->moves != p->fix_mv; /* not the start offset */
    p->fix_mv = p->moves;
    p->y_mm += delta;
    ++p->tape_fixes;
    if (!learn) return;
    p->tref_ok = 0; /* an absolute fix: a relative reference from before no longer fits */
    /* Learn the slide: what is left per move after the prediction (half
     * gain: one fix is ~0.5 cm uncertain). */
    if (moved) p->slide_dmm += delta * 10 / n / learn;
    if (p->slide_dmm > WP_SLIDE_MAX_DMM) p->slide_dmm = WP_SLIDE_MAX_DMM;
    if (p->slide_dmm < -WP_SLIDE_MAX_DMM) p->slide_dmm = -WP_SLIDE_MAX_DMM;
    write_log(p, 7, delta, p->y_mm, span, (int32_t)mask, false);
}
/* Relative fix: move y_mm and every bracket point measured since the
 * reference by delta. The field drift comes at the switch to side 2 (side 1
 * right, side 2 ~3 cm out), so points after the reference get all of it,
 * not a per-move share, and a side already finished before (side 1) stays
 * exactly as measured. Returns the sides changed (bit per side). */
static unsigned rel_shift(WidthProbe *p, int32_t delta)
{
    unsigned mask = 0;
    for (unsigned side = 0; side < 2U; ++side)
    {
        if ((p->edge_done & (1U << side)) && side != p->side) continue;
        int32_t du = side ? -delta : delta; /* offsets are measured toward each side */
        bool moved = false;
        if (p->face_u[side] > 0 && p->face_mv[side] >= p->tref_mv)
        {
            p->face_u[side] += du;
            if (p->face_u[side] < 0) p->face_u[side] = 0;
            moved = true;
        }
        if (p->off_u[side] >= 0 && p->off_mv[side] >= p->tref_mv)
        {
            p->off_u[side] += du;
            if (p->off_u[side] < 0) p->off_u[side] = 0;
            moved = true;
        }
        if (!moved) continue;
        mask |= 1U << side;
        if (p->edge_done & (1U << side))
        {
            int32_t corr = p->edge_mm[side] - p->edge_u[side]; /* spill and beam shift */
            p->edge_u[side] = (p->face_u[side] + p->off_u[side]) / 2;
            p->edge_mm[side] = p->edge_u[side] + corr;
        }
    }
    p->y_mm += delta;
    p->tref_mv = p->moves;
    ++p->tape_fixes;
    return mask;
}
/* WP_TAPE_RELATIVE: a straight sideways drive saw the tape at `seen`
 * (estimate frame). The first such crossing is the reference; a later one
 * elsewhere is drift since then (the tape does not move). */
static void tape_relative(WidthProbe *p, unsigned ok, const int32_t mm[2])
{
    int32_t seen;
    if (ok == 3U)
    {
        if (iabs(mm[0] - mm[1]) > WP_TAPE_REL_AGREE_MM)
        {
            write_log(p, 7, mm[0] - mm[1], mm[0], mm[1], 8 + 128, false);
            return;
        }
        seen = (mm[0] + mm[1]) / 2;
    }
    else
    {
        seen = mm[ok == 2U ? 1 : 0];
    }
    if (!p->tref_ok)
    {
        p->tref_ok = 1;
        p->tref_mm = seen;
        p->tref_mv = p->moves; /* points measured before stay exactly as measured */
        write_log(p, 7, 0, seen, seen, 8 + 16, false);
        return;
    }
    int32_t drift = seen - p->tref_mm;
    if (iabs(drift) > WP_TAPE_REL_MAX_MM)
    {
        write_log(p, 7, drift, seen, p->tref_mm, 8 + 32, false);
        return;
    }
    if (iabs(drift) < WP_TAPE_REL_MIN_MM)
    {
        write_log(p, 7, drift, seen, p->tref_mm, 8 + 64, false);
        return;
    }
    unsigned mask = rel_shift(p, -drift); /* the estimate ran `drift` ahead of the car */
    write_log(p, 7, drift, seen, p->tref_mm, 8 + (int32_t)mask, false);
}
static void tape_fix(WidthProbe *p, const RobotState *s)
{
    if (!p->tape_armed) return;
    p->tape_armed = 0;
    int32_t c_end = tape_coord(p, s);
    int32_t span = 0;
    bool rel_drive = WP_TAPE_RELATIVE && !WP_USE_TAPE && !p->tape_turn;
    unsigned rel_ok = 0;
    int32_t rel_mm[2] = {0, 0};
    for (unsigned k = 0; k < 2U; ++k)
    {
        WidthProbeEye *e = &p->eye[k];
        bool rise_here = e->rise_raw != 0U; /* dark began in this drive */
        if (e->rise_raw)
        {
            e->rise_ir = ir_at(p, e->rise_c, c_end);
            e->rise_ok = 1;
            e->rise_raw = 0;
        }
        if (e->fall3)
        {
            /* Dark when the drive started, light again during it: the IR left
             * the tape over its far edge. Dark for longer than any tape
             * reading: not the tape. */
            e->fall3 = 0;
            int32_t f = ir_at(p, e->fall_c, c_end), s0 = ir_at(p, p->tape_c0, c_end);
            if (rel_drive && iabs(f - s0) <= WP_TAPE_MAX_SPAN_MM)
            {
                rel_mm[k] = f - p->drive_dir * p->tape_half_mm;
                rel_ok |= 1U << k;
            }
        }
        else if (rel_drive && e->phase == 3U && eye_dark(s, k))
        {
            /* Dark for the whole of a short drive (field bisection steps are
             * 1-2 cm): the tape covers both ends, so its middle is within
             * half a dark width minus half the travel of their midpoint. */
            int32_t s0 = ir_at(p, p->tape_c0, c_end), e1 = ir_at(p, c_end, c_end);
            if (iabs(e1 - s0) <= 2 * p->tape_half_mm)
            {
                rel_mm[k] = (s0 + e1) / 2;
                rel_ok |= 1U << k;
            }
        }
        if (!e->fall_raw) continue;
        e->fall_raw = 0;
        if (!e->rise_ok) continue;
        e->rise_ok = 0;
        /* The sensors move one way through the turn out and the drive, and
         * back during the turn back: dark that starts before the turn back
         * and ends in it was a graze off one edge, not a crossing. */
        int32_t fall_ir = ir_at(p, e->fall_c, c_end);
        if (e->rise_kind != tape_kind(p) && (e->rise_kind != 0U || tape_kind(p) != 1U))
        {
            tape_reject(p, WP_TAPE_REJ_GRAZE, fall_ir, e->rise_kind, k);
            continue;
        }
        int32_t one = iabs(fall_ir - e->rise_ir);
        if (one < WP_TAPE_MIN_SPAN_MM || one > WP_TAPE_MAX_SPAN_MM)
        {
            tape_reject(p, WP_TAPE_REJ_SPAN, (e->rise_ir + fall_ir) / 2, one, k); /* not the tape */
            continue;
        }
        e->mid_ir = (e->rise_ir + fall_ir) / 2;
        e->mid_ok = 1;
        if (p->tape_turn || e->rise_kind == 0U) p->sweep_used = 1;
        span = one;
        if (rel_drive && rise_here)
        {
            /* A whole crossing in one drive: its middle, and how wide the IR
             * reads the tape (for far-edge-only crossings). */
            rel_mm[k] = e->mid_ir;
            rel_ok |= 1U << k;
            p->tape_half_mm = (p->tape_half_mm + one / 2 + 1) / 2;
        }
    }
    if (rel_ok) tape_relative(p, rel_ok, rel_mm);
    if (!p->seen_dark)
    {
        /* The estimate says the sensors crossed the line but neither went
         * dark: no tape there, or the estimate is far off. */
        int32_t a0 = ir_at(p, p->tape_c0, c_end), a1 = ir_at(p, c_end, c_end);
        if ((a0 < 0) != (a1 < 0) && iabs(a0) >= WP_TAPE_NEAR_MM && iabs(a1) >= WP_TAPE_NEAR_MM)
            tape_reject(p, WP_TAPE_REJ_NOT_SEEN, a0, a1, 2U);
    }
    if (!WP_USE_TAPE || !p->eye[0].mid_ok || !p->eye[1].mid_ok) return;
    p->eye[0].mid_ok = p->eye[1].mid_ok = 0;
    int32_t delta = -(p->eye[0].mid_ir + p->eye[1].mid_ir) / 2;
    {
        int32_t since = (int32_t)(uint8_t)(p->moves - p->fix_mv);
        int32_t limit = WP_TAPE_FIX_BASE_MM + WP_TAPE_FIX_PER_MOVE_MM * (since < 1 ? 1 : since);
        if (iabs(delta) > limit)
        {
            tape_reject(p, WP_TAPE_REJ_TOO_BIG, delta, limit, 2U);
            p->sweep_used = 0;
            return; /* too far off for the slide since the last fix: something else dark */
        }
    }
    /* A sweep carries any turn-angle error (12 cm lever): until the turn
     * check has passed, take half of it. */
    if (p->sweep_used && !p->cal_ok) delta /= 2;
    p->sweep_used = 0;
    apply_fix(p, delta, span, 2);
}
/* Beam spill past an edge at this face range (beam cone: grows with range). */
static int32_t spill_mm(int32_t range_mm)
{
    return (range_mm * WP_EDGE_SPILL_PERMILLE + 500) / 1000;
}
static WidthProbeState fail(WidthProbe *p, MotionRequest *r, unsigned reason, uint32_t now)
{
    if (r->mode != MOTION_STOP) emit(r, MOTION_STOP, 0, WP_TURN_DCMS);
    write_log(p, 3, (int32_t)reason, p->state, p->moves, p->y_mm, false);
    p->reason = reason;
    enter(p, WP_FAILED, now);
    return WP_FAILED;
}
static unsigned median_cm(WidthProbe *p)
{
    uint16_t v[WP_SAMPLES];
    unsigned n = p->samples_n;
    memcpy(v, p->samples, sizeof(v));
    for (unsigned i = 1; i < n; ++i)
        for (unsigned j = i; j > 0 && v[j - 1] > v[j]; --j)
        {
            uint16_t t = v[j];
            v[j] = v[j - 1];
            v[j - 1] = t;
        }
    return n ? v[n / 2] : 0U;
}
/* Fresh forward samples after the car has stood still for WP_SETTLE_MS.
 * 1 = enough samples, 0 = waiting, -1 = no range (or never stopped). */
static int collect(WidthProbe *p, const RobotState *s, uint32_t now, unsigned want)
{
    if (!p->settled)
    {
        if (!s->motor_stopped || (uint32_t)(now - p->since_ms) < WP_SETTLE_MS)
            return (uint32_t)(now - p->since_ms) > WP_RANGE_WAIT_MS + WP_SETTLE_MS ? -1 : 0;
        p->settled = 1;
        p->sample_ts = s->range_timestamp_ms; /* discard anything taken while moving */
        p->samples_n = 0;
        p->wait_ms = now;
        return 0;
    }
    if (s->range_valid && s->front_distance_cm && s->range_timestamp_ms != p->sample_ts &&
        robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U)
    {
        p->sample_ts = s->range_timestamp_ms;
        p->samples[p->samples_n++] = (uint16_t)s->front_distance_cm;
        p->wait_ms = now;
        return p->samples_n >= want ? 1 : 0;
    }
    return (uint32_t)(now - p->wait_ms) > WP_RANGE_WAIT_MS ? -1 : 0;
}

/* Closer by `drift` over `lat` of sideways driving: the car drove at
 * (90 - e) deg to the face with sin(e) = drift / lat (e ~ 57.3 deg x ratio).
 * Out-and-back turns are equal, so the car still ends up facing the box; this
 * only stops the sideways steps creeping toward (or away from) the face.
 * divisor 1 for the dedicated out-and-back step, 2 for search steps (noisier). */
static void calibrate_turn(WidthProbe *p, int32_t drift, int32_t lat, int32_t divisor)
{
    int32_t err_cd = (int32_t)((int64_t)5730 * drift / lat) / divisor;
    if (err_cd > WP_TURN_CAL_MAX_CD) err_cd = WP_TURN_CAL_MAX_CD;
    if (err_cd < -WP_TURN_CAL_MAX_CD) err_cd = -WP_TURN_CAL_MAX_CD;
    int32_t next = (int32_t)((int64_t)p->turn90_ddeg * 9000 / (9000 - err_cd));
    if (next < WP_TURN_90_MIN_DDEG) next = WP_TURN_90_MIN_DDEG;
    if (next > WP_TURN_90_MAX_DDEG) next = WP_TURN_90_MAX_DDEG;
    p->turn90_ddeg = next;
}

/* ---- Moves -------------------------------------------------------------- */
static void command_turn(WidthProbe *p, MotionRequest *r, int32_t err_cd)
{
    int32_t ddeg = err_cd * p->turn90_ddeg / 9000;
    if (!ddeg) ddeg = err_cd < 0 ? -1 : 1;
    p->turn_cmd_ddeg = ddeg;
    p->est_cd = wrap_cd(p->est_cd + err_cd); /* encoder estimate: assume it arrives */
    emit(r, MOTION_TURN, ddeg, WP_TURN_DCMS);
}
static WidthProbeState turn_to(WidthProbe *p, const RobotState *s, MotionRequest *r, int32_t goal_cd,
                               bool then_measure, uint32_t now)
{
    p->turn_goal_cd = goal_cd;
    p->then_measure = then_measure;
    p->fixes = 0;
    if (then_measure) p->nudge_cd = 0;
    (void)s;
    (void)r;
    /* The turn is commanded from WP_TURN once the car has stood still for
     * WP_PRE_TURN_MS: turning straight out of a drive slipped the wheels. */
    enter(p, WP_TURN, now);
    p->turn_pending = 1;
    return WP_TURN;
}
static WidthProbeState begin_move(WidthProbe *p, const RobotState *s, MotionRequest *r, int32_t target_y,
                                  uint32_t now)
{
    if (++p->moves > WP_MAX_MOVES) return fail(p, r, WPR_MOVES, now);
    p->target_y_mm = target_y;
    p->creep_tried = 0;
    p->rq_spot = 0; /* a new spot: it may be searched once */
    return turn_to(p, s, r, target_y > p->y_mm ? 9000 : -9000, false, now);
}
static WidthProbeState start_drive(WidthProbe *p, const RobotState *s, MotionRequest *r, uint32_t now)
{
    /* Predicted slide of the turn out just made (learned from tape fixes). */
    if (WP_SLIDE_LEARN) p->y_mm += (p->slide_dmm + (p->slide_dmm >= 0 ? 5 : -5)) / 10;
    int32_t true_mm = iabs(p->target_y_mm - p->y_mm);
    int32_t enc_mm = (true_mm * 1000 + p->odom_permille / 2) / p->odom_permille;
    p->enc_start_mm = encoder_mean_mm(s);
    p->drive_dir = p->target_y_mm > p->y_mm ? 1 : -1;
    tape_arm(p, s, false);
    emit(r, MOTION_DISTANCE, enc_mm > 0 ? enc_mm : 1, WP_DRIVE_DCMS);
    enter(p, WP_DRIVE, now);
    return WP_DRIVE;
}

/* ---- Line check -------------------------------------------------------- */
/* Facing the box near the line: turn -W, +2W, -W on the spot. The IR pair
 * (WP_IR_FORWARD_MM ahead of the axle) sweeps +-F sin(W) across the tape. A
 * sensor is over the tape centre when y + F sin(phi) + s_k = 0 (s_k its
 * across-car offset, +-15 mm); averaging the two sensors cancels s_k, and
 * averaging a positive and a negative sweep cancels sensor lag. */
/* Sweep i of the wiggle: -W, +2W, -W. The re-anchor swings wider: after
 * side 1 the car can be 3-4 cm off the line, and at +-25 deg the far sensor
 * never fully crosses the tape (sim, 3.3 cm off: one sensor only, rejected). */
static int32_t lc_turn_cd(const WidthProbe *p, unsigned i)
{
    int32_t w = p->reanchor ? WP_REANCHOR_CHECK_CD : WP_LINE_CHECK_CD;
    return i == 1U ? 2 * w : -w;
}

static WidthProbeState begin_line_check(WidthProbe *p, uint32_t now)
{
    enter(p, WP_LINECHK, now);
    p->lc_phase = 0;
    p->lc_len_sum = 0;
    p->lc_len_n = 0;
    memset(p->lc_n, 0, sizeof(p->lc_n));
    memset(p->lc_sum, 0, sizeof(p->lc_sum));
    p->lc_dark_sw[0] = p->lc_dark_sw[1] = 0;
    return WP_LINECHK;
}
static void lc_sweep_start(WidthProbe *p, const RobotState *s)
{
    p->lc_c0 = s->left_distance_mm - s->right_distance_mm;
    p->lc_phi0 = p->est_cd;
    for (unsigned k = 0; k < 2U; ++k)
    {
        p->lc_st[k] = eye_dark(s, k) ? 2U : 0U;
        p->lc_got[k] = 0;
        p->lc_any[k] = eye_dark(s, k);
    }
}
static void lc_watch(WidthProbe *p, const RobotState *s)
{
    int32_t c = s->left_distance_mm - s->right_distance_mm;
    for (unsigned k = 0; k < 2U; ++k)
    {
        bool dark = eye_dark(s, k);
        if (dark) p->lc_any[k] = 1;
        if (p->lc_st[k] == 0U && dark && !p->lc_got[k])
        {
            p->lc_rise[k] = c;
            p->lc_st[k] = 1;
        }
        else if (p->lc_st[k] == 1U && !dark)
        {
            p->lc_fall[k] = c;
            p->lc_got[k] = 1;
            p->lc_st[k] = 0;
        }
        else if (p->lc_st[k] == 2U && !dark)
        {
            p->lc_st[k] = 0;
        }
    }
}
/* IR pair-centre lateral offset (relative to the axle) at wheel coordinate c
 * of the sweep that just ended: heading linear in the wheel difference. */
static int32_t lc_lateral(const WidthProbe *p, int32_t c, int32_t c_end)
{
    int32_t span = c_end - p->lc_c0, done = c - p->lc_c0, phi = p->lc_phi0;
    if (span)
    {
        if ((span > 0) != (done > 0)) done = 0;
        if (iabs(done) > iabs(span)) done = span;
        phi += (int32_t)((int64_t)(p->est_cd - p->lc_phi0) * done / span);
    }
    return ir_lateral(phi);
}
static void lc_sweep_end(WidthProbe *p, const RobotState *s, unsigned sweep)
{
    int32_t c_end = s->left_distance_mm - s->right_distance_mm;
    unsigned dir = lc_turn_cd(p, sweep) > 0 ? 1U : 0U;
    for (unsigned k = 0; k < 2U; ++k)
    {
        p->lc_dark_sw[k] += p->lc_any[k];
        if (!p->lc_got[k]) continue;
        int32_t a = lc_lateral(p, p->lc_rise[k], c_end), b = lc_lateral(p, p->lc_fall[k], c_end);
        int32_t len = iabs(b - a);
        if (len < WP_LINE_DARK_MIN_MM || len > WP_LINE_DARK_MAX_MM)
        {
            write_log(p, 7, WP_TAPE_REJ_SPAN, (a + b) / 2, len, 30 + (int32_t)k, true);
            continue;
        }
        p->lc_sum[k][dir] += (a + b) / 2;
        ++p->lc_n[k][dir];
        p->lc_len_sum += len;
        ++p->lc_len_n;
    }
}
static WidthProbeState lc_finish(WidthProbe *p, const RobotState *s, MotionRequest *r, uint32_t now)
{
    p->lc_mv = p->moves;
    int32_t m[2] = {0, 0};
    unsigned seen = 0;
    for (unsigned k = 0; k < 2U; ++k)
    {
        int32_t sum = 0, n = 0;
        for (unsigned d = 0; d < 2U; ++d)
            if (p->lc_n[k][d])
            {
                sum += p->lc_sum[k][d] / p->lc_n[k][d];
                ++n;
            }
        if (n)
        {
            m[k] = sum / n;
            seen |= 1U << k;
        }
    }
    /* m_k = -y - s_k. Both sensors: learn s_0 = (m_1 - m_0) / 2 (expect
     * +-WP_IR_HALF_SPREAD_MM). One sensor: use the learned s_0. */
    int32_t y_true = 0;
    bool ok = true;
    if (seen == 3U)
    {
        y_true = -(m[0] + m[1]) / 2;
        int32_t s0 = (m[1] - m[0]) / 2;
        if (iabs(iabs(s0) - WP_IR_HALF_SPREAD_MM) <= 8) p->lc_s0 = s0;
    }
    else if (seen && p->lc_s0)
    {
        y_true = seen == 1U ? -m[0] - p->lc_s0 : -m[1] + p->lc_s0;
    }
    else ok = false;
    if (!ok)
    {
        write_log(p, 7, WP_TAPE_REJ_LINE_CHECK, p->lc_n[0][0] + p->lc_n[0][1] + 10 * p->lc_dark_sw[0],
                  p->lc_n[1][0] + p->lc_n[1][1] + 10 * p->lc_dark_sw[1], 32, true);
        /* 11:22 run: no wiggle ever saw dark, and the extra return trips
         * only added slide. Nothing under the IR here: probe the old way. */
        if (!p->lc_dark_sw[0] && !p->lc_dark_sw[1]) p->lc_dead = 1;
    }
    else
    {
        int32_t delta = y_true - p->y_mm;
        int32_t since = (int32_t)(uint8_t)(p->moves - p->fix_mv);
        int32_t limit = WP_TAPE_FIX_BASE_MM + WP_TAPE_FIX_PER_MOVE_MM * (since < 1 ? 1 : since);
        int32_t span = p->lc_len_n ? p->lc_len_sum / p->lc_len_n : 0;
        if (iabs(delta) > limit) write_log(p, 7, WP_TAPE_REJ_TOO_BIG, delta, limit, 32, true);
        else if (p->reanchor)
        {
            /* Before side 2: reset the position only. Side 1 was measured
             * before the drift (20 Nov) and keeps its edge; no slide learnt. */
            p->y_mm += delta;
            p->fix_mv = p->moves;
            p->dirty = 0;
            ++p->tape_fixes;
            write_log(p, 7, delta, p->y_mm, span, 4, false); /* extra 4 = re-anchor */
        }
        else apply_fix(p, delta, span, 2);
    }
    p->reanchor = 0;
    if (p->returning)
    {
        enter(p, WP_MEASURE, now);
        return WP_MEASURE;
    }
    p->recentring = 0;
    return begin_move(p, s, r, p->pend_target_mm, now);
}
/* Next side-step: from the line, checked there (WP_RECENTRE). */
static WidthProbeState go_to(WidthProbe *p, const RobotState *s, MotionRequest *r, int32_t target, uint32_t now)
{
    if (WP_RECENTRE && !p->lc_dead && target != 0 && iabs(target) <= WP_RECENTRE_MAX_MM)
    {
        p->pend_target_mm = target;
        if (iabs(p->y_mm) > WP_RECENTRE_TOL_MM)
        {
            p->recentring = 1;
            return begin_move(p, s, r, 0, now);
        }
        if (p->lc_mv != p->moves) return begin_line_check(p, now);
    }
    return begin_move(p, s, r, target, now);
}

/* Re-anchor on the start spot: square up on the face's echo arc first
 * (WP_REANCHOR_SQUARE), then the tape wiggle. The wiggle turns the IR's
 * tape crossings into a sideways position assuming the heading is right;
 * 1 deg wrong is ~2 mm (IR 122 mm ahead), and the sim's drifting car was
 * 11 deg off here (1 cm wrong). */
static void rq_begin(WidthProbe *p, unsigned mode, int dir, uint32_t now);
static WidthProbeState reanchor_check(WidthProbe *p, uint32_t now)
{
    if (WP_REANCHOR_SQUARE && WP_REACQ && p->start_ctr_ok)
    {
        p->rq_lo_cd = p->rq_hi_cd = 0;
        rq_begin(p, 3U, 1, now);
        return WP_REFIND;
    }
    return begin_line_check(p, now);
}

/* ---- Tape home (WP_TAPE_HOME) ------------------------------------------- */
/* Facing sideways (heading d x 90 deg) the IR pair sits WP_IR_FORWARD_MM
 * ahead of the axle in the travel direction, at y + d x F. A straight drive
 * carries it across the tape; the middle of each sensor's dark stretch is
 * where it was over the tape centre. Legs are signed true mm along the
 * facing (+ forward, - reverse). */
static WidthProbeState finish(WidthProbe *p, MotionRequest *r, uint32_t now);
/* Pre-move and sweep for a car at y facing d, the tape expected at y = 0. */
static void hm_plan(int32_t y, int d, int32_t *pre, int32_t *sweep)
{
    const int32_t w = WP_HOME_WINDOW_MM;
    int32_t a = d * (y + d * WP_IR_FORWARD_MM); /* IR along the facing, tape at 0 (+ = already past it) */
    if (a <= -w)
    {
        *pre = 0;
        *sweep = w - a; /* forward: tape ahead of the IR */
    }
    else if (a >= w)
    {
        *pre = 0;
        *sweep = -(a + w); /* reverse: the IR is already past the tape */
    }
    else
    {
        *pre = -(a + w); /* near the tape: back off to a clean start, then forward over it */
        *sweep = 2 * w;
    }
}
static int32_t hm_reverse_mm(int32_t pre, int32_t sweep)
{
    return (pre < 0 ? -pre : 0) + (sweep < 0 ? -sweep : 0);
}
static void hm_log(WidthProbe *p, int32_t a, int32_t b, unsigned sensors, bool failed)
{
    write_log(p, 7, a, b, 10 * (int32_t)p->hm_no + (int32_t)sensors, 256, failed); /* extra 256 = tape home */
}
static WidthProbeState hm_drive(WidthProbe *p, const RobotState *s, MotionRequest *r, uint32_t now)
{
    int32_t mm = p->hm_leg_mm;
    int32_t enc = (int32_t)(((int64_t)iabs(mm) * 1000 + p->odom_permille / 2) / p->odom_permille);
    if (!enc) enc = 1;
    p->enc_start_mm = encoder_mean_mm(s);
    if (p->hm_leg == 1U)
    {
        p->hm_c0 = p->enc_start_mm;
        p->hm_y0 = p->y_mm;
        for (unsigned k = 0; k < 2U; ++k)
        {
            p->hm_st[k] = eye_dark(s, k) ? 2U : 0U;
            p->hm_got[k] = 0;
        }
        p->seen_dark = 0;
    }
    emit(r, MOTION_DISTANCE, mm < 0 ? -enc : enc, p->hm_leg == 1U ? WP_HOME_SWEEP_DCMS : WP_DRIVE_DCMS);
    p->hm_phase = 2;
    enter(p, WP_HOME, now);
    return WP_HOME;
}
static WidthProbeState hm_turn_back(WidthProbe *p, const RobotState *s, MotionRequest *r, uint32_t now)
{
    p->hm_phase = 4;
    return turn_to(p, s, r, 0, true, now);
}
/* Start leg `leg` (skipping empty ones). Forward legs check the room first. */
static WidthProbeState hm_leg_start(WidthProbe *p, const RobotState *s, MotionRequest *r, unsigned leg, uint32_t now)
{
    for (; leg <= 2U; ++leg)
    {
        int32_t mm = leg == 0U ? p->hm_pre_mm : leg == 1U ? p->hm_sweep_mm : -p->hm_d * p->y_mm;
        if (iabs(mm) < 3) continue;
        p->hm_leg = leg;
        p->hm_leg_mm = mm;
        if (mm >= WP_PATH_CHECK_MIN_MM)
        {
            p->hm_phase = 3;
            enter(p, WP_HOME, now);
            return WP_HOME;
        }
        return hm_drive(p, s, r, now);
    }
    return hm_turn_back(p, s, r, now);
}
static void hm_watch(WidthProbe *p, const RobotState *s)
{
    int32_t c = encoder_mean_mm(s);
    for (unsigned k = 0; k < 2U; ++k)
    {
        bool dark = eye_dark(s, k);
        if (dark) p->seen_dark |= (uint8_t)(1U << k);
        if (p->hm_st[k] == 0U && dark && !p->hm_got[k])
        {
            p->hm_rise[k] = c;
            p->hm_st[k] = 1;
        }
        else if (p->hm_st[k] == 1U && !dark)
        {
            p->hm_fall[k] = c;
            p->hm_got[k] = 1;
            p->hm_st[k] = 0;
        }
        else if (p->hm_st[k] == 2U && !dark)
            p->hm_st[k] = 0;
    }
}
/* Sweep done: where was the tape? Re-zero y_mm on it. */
static void hm_sweep_end(WidthProbe *p)
{
    int32_t tape[2] = {0, 0}, sum = 0, span_sum = 0, n = 0;
    unsigned mask = 0;
    for (unsigned k = 0; k < 2U; ++k)
    {
        if (!p->hm_got[k]) continue;
        int32_t span = (int32_t)((int64_t)iabs(p->hm_fall[k] - p->hm_rise[k]) * p->odom_permille / 1000);
        if (span < WP_HOME_DARK_MIN_MM || span > WP_HOME_DARK_MAX_MM) continue;
        int32_t mid = (p->hm_rise[k] + p->hm_fall[k]) / 2;
        int32_t moved = (int32_t)((int64_t)(mid - p->hm_c0) * p->odom_permille / 1000);
        tape[k] = p->hm_y0 + p->hm_d * (moved + WP_IR_FORWARD_MM);
        sum += tape[k];
        span_sum += span;
        ++n;
        mask |= 1U << k;
    }
    if (!n)
    {
        /* reason 1: no full tape crossing; b = sensors that read dark at all (bit 0 left, bit 1 right) */
        hm_log(p, 1, p->seen_dark, 0, true);
        if (!p->seen_dark) p->home_dead = 1; /* nothing under the IR here: no tape, stop homing */
        return;
    }
    if (n == 2 && iabs(tape[0] - tape[1]) > WP_HOME_AGREE_MM)
    {
        hm_log(p, 2, tape[0] - tape[1], 2, true); /* reason 2: the two sensors disagree; b = difference */
        return;
    }
    int32_t fix = sum / n; /* where the tape is in the old estimate */
    if (iabs(fix) > WP_HOME_MAX_FIX_MM)
    {
        hm_log(p, 3, fix, mask == 3U ? 2U : mask - 1U, true); /* reason 3: too far to be the line; b = position */
        return;
    }
    /* 24 Nov field: the homes found 7-8 cm of drift per side, the same sign
     * under both facings, so it is slide built up move by move. apply_fix
     * moves the bracket points of the side just measured by their per-move
     * share (WP_HOME_RETRO_DIV of it: a jump at the switch would be wrongly
     * spread back) and learns the slide (half gain), so the next side is
     * predicted right. Sim, 16 mm/move slide: 9.7 cm -> 13.1 cm. */
    apply_fix_r(p, -fix, span_sum / n, 2, WP_HOME_RETRO_DIV);
    hm_log(p, fix, span_sum / n, mask == 3U ? 2U : mask - 1U, false);
}
/* Begin a home; afterwards go to `target` (or finish if no == 3). */
static WidthProbeState hm_begin(WidthProbe *p, const RobotState *s, MotionRequest *r, int32_t target, unsigned no,
                                uint32_t now)
{
    if (!WP_TAPE_HOME || p->home_dead)
    {
        if (no != 3U) return go_to(p, s, r, target, now);
        p->returning = 1;
        return begin_move(p, s, r, 0, now);
    }
    int d = WP_HOME_FACE;
    int32_t pre, sweep;
    hm_plan(p->y_mm, d, &pre, &sweep);
    if (no == 3U)
    {
        /* End: the width is known, only the car's position matters. */
        int32_t pre2, sweep2;
        hm_plan(p->y_mm, -d, &pre2, &sweep2);
        if (hm_reverse_mm(pre2, sweep2) < hm_reverse_mm(pre, sweep))
        {
            d = -d;
            pre = pre2;
            sweep = sweep2;
        }
        p->returning = 1;
    }
    p->hm_no = (uint8_t)no;
    p->hm_finish = no == 3U;
    p->hm_d = d;
    p->hm_pre_mm = pre;
    p->hm_sweep_mm = sweep;
    p->hm_target_mm = target;
    p->hm_phase = 1;
    return turn_to(p, s, r, d * 9000, false, now);
}
static WidthProbeState hm_step(WidthProbe *p, const RobotState *s, MotionRequest *r, uint32_t now)
{
    if (p->hm_phase == 3U)
    {
        int got = collect(p, s, now, WP_PATH_SAMPLES);
        if (got < 0) return fail(p, r, WPR_RANGE, now);
        if (!got) return WP_HOME;
        unsigned cm = median_cm(p);
        if (cm < 400U && (int32_t)cm * 10 < p->hm_leg_mm + WP_PATH_MARGIN_MM) return fail(p, r, WPR_PATH_BLOCKED, now);
        return hm_drive(p, s, r, now);
    }
    if (p->hm_leg == 1U) hm_watch(p, s);
    if (!motion_done(s, r))
    {
        if ((uint32_t)(now - p->since_ms) > 20000U) return fail(p, r, WPR_MOTION, now);
        return WP_HOME;
    }
    int32_t true_mm = (int32_t)((int64_t)(encoder_mean_mm(s) - p->enc_start_mm) * p->odom_permille / 1000);
    p->y_mm += p->hm_d * true_mm;
    if (p->hm_leg == 1U) hm_sweep_end(p);
    return hm_leg_start(p, s, r, p->hm_leg + 1U, now);
}
/* Back facing the box on the tape: read the face, then carry on. */
static WidthProbeState hm_measured(WidthProbe *p, const RobotState *s, MotionRequest *r, unsigned cm, int32_t mm,
                                   uint32_t now)
{
    bool on = cm < 400U && iabs(mm - p->face_ref_mm) <= WP_BACKOFF_MAX_MM;
    write_log(p, 1, p->y_mm, mm, p->face_ref_mm, p->moves ? heading_log(p, s) : p->turn90_ddeg, !on);
    if (on)
    {
        /* A fresh reference here: the turn check and creep guard start from it. */
        p->face_ref_mm = mm;
        p->cal_ref_mm = mm;
        p->lat_since_ref = 0;
        p->lat_total_mm = 0;
        p->pend_lat_mm = 0;
    }
    p->hm_phase = 0;
    if (p->hm_finish) return finish(p, r, now);
    return go_to(p, s, r, p->hm_target_mm, now);
}

/* ---- Edge search -------------------------------------------------------- */
static WidthProbeState finish(WidthProbe *p, MotionRequest *r, uint32_t now)
{
    tape_unpaired(p); /* a last half-crossing on the way back */
    int32_t raw = p->edge_u[0] + p->edge_u[1];
    int32_t spills = raw - p->edge_mm[0] - p->edge_mm[1];
    if (raw < spills + WP_MIN_SPAN_MARGIN_MM) return fail(p, r, WPR_TURN, now);
    /* Never on the face off the start, either side: the car was not facing
     * the box (tape fixes can stretch the raw span of a crooked run). */
    if (!p->face_seen) return fail(p, r, WPR_TURN, now);
    /* A side that never heard the face beyond the start and lost it into
     * silence (no echo, not the background): the heading had drifted too far
     * for the re-find to judge, not an edge next to the start (sim: uneven
     * turns, no compass, reported 6.5 cm for 16.2 cm). */
    for (unsigned side = 0; side < 2U; ++side)
        if (!(p->face_seen & (1U << side)) && (p->blind_off & (1U << side))) return fail(p, r, WPR_TURN, now);
    p->width_mm = p->edge_mm[0] + p->edge_mm[1];
    if (p->width_mm < 0) p->width_mm = 0;
    write_log(p, 2, raw, p->width_mm, p->edge_mm[0], p->edge_mm[1], false);
    if (r->mode != MOTION_STOP) emit(r, MOTION_STOP, 0, WP_TURN_DCMS);
    p->reason = WPR_OK;
    enter(p, WP_DONE, now);
    return WP_DONE;
}
/* Decide the next offset after a measurement at the current position. */
static WidthProbeState next_move(WidthProbe *p, const RobotState *s, MotionRequest *r, bool off, int32_t mm,
                                 uint32_t now)
{
    unsigned side = p->side;
    int32_t u = side ? -p->y_mm : p->y_mm; /* offset towards the side being searched */
    p->dirty |= 1U << side;
    if (!off)
    {
        if (u > 0) p->face_seen |= 1U << side;
        if (u > p->face_u[side])
        {
            p->face_u[side] = u;
            p->face_mv[side] = p->moves;
        }
        /* Face range for this side's spill: recent on-face readings averaged
         * (2-tap), since single readings jump +-1 cm (19 Nov run: 19/21/19/21). */
        if (u >= 0) p->face_r[side] = p->face_r[side] ? (p->face_r[side] + mm + 1) / 2 : mm;
        if (p->off_u[side] >= 0 && u >= p->off_u[side]) p->off_u[side] = -1; /* echo came back: search on */
    }
    else
    {
        /* Lost the face on the very first step to this side: the car is not
         * facing the box after turning back (or the box is under ~6 cm wide).
         * Say so instead of reporting a width of a centimetre or two. */
        /* No early stop when the first step is already off: on the car the
         * line often ends with the sonar near one corner (edge 2-5 cm away,
         * 18 Nov). The edge is then between the start and this step. A car
         * that is not facing the box loses it on both sides, and finish()
         * rejects that tiny span with WPR_TURN. */
        if (p->off_u[side] < 0 || u < p->off_u[side])
        {
            p->off_u[side] = u;
            p->off_mv[side] = p->moves;
            if (mm >= 4000) p->blind_off |= 1U << side; /* no echo at all */
            else p->blind_off &= ~(1U << side);
        }
        if (p->face_u[side] >= p->off_u[side])
        {
            p->face_mv[side] = p->moves;
            p->face_u[side] = p->off_u[side] - WP_COARSE_STEP_MM;
            if (p->face_u[side] < 0) p->face_u[side] = 0;
        }
    }
    int32_t next;
    if (p->off_u[side] < 0)
    {
        next = (u > p->face_u[side] ? u : p->face_u[side]) + WP_COARSE_STEP_MM;
        /* Same reach on both sides in TRUE edge terms: the side the beam is
         * aimed toward hears the face 2 x WP_BEAM_SHIFT_MM further out. */
        int32_t reach = WP_MAX_LATERAL_MM;
        if ((side ? WP_BEAM_SHIFT_MM : -WP_BEAM_SHIFT_MM) > 0) reach += 2 * iabs(WP_BEAM_SHIFT_MM);
        if (next > reach) return fail(p, r, WPR_NO_EDGE, now);
        /* Up to half a step of overshoot still counts as the first step (19 Nov:
         * a 41 mm first step skipped the turn check). */
        /* Either side: with the beam aimed toward side 2, side 1's first step
         * is already off for boxes under ~16 cm, and the check never ran (turns
         * then stayed uncorrected: slip-800 test read 13.2 for 11.8 cm). */
        if (!p->cal_ok && p->cal_rounds < WP_CAL_ROUNDS && u <= WP_COARSE_STEP_MM * 3 / 2)
        {
            /* Turn check: this step stayed on the face, so step back to the
             * middle and measure again. Both points are on the face, so the
             * range change over the out-and-back is turn drift only. */
            p->cal_back = 1;
            return begin_move(p, s, r, 0, now);
        }
    }
    else if (p->off_u[side] - p->face_u[side] > WP_RESOLUTION_MM)
    {
        next = (p->face_u[side] + p->off_u[side]) / 2;
    }
    else
    {
        p->edge_u[side] = (p->face_u[side] + p->off_u[side]) / 2;
        {
            int32_t range = p->face_r[side] ? p->face_r[side] : p->face_ref_mm;
            /* Lost into silence (nothing behind the box): the edge echo drops
             * out sooner, less spill (WP_EDGE_SPILL_SILENT_PERMILLE). */
            int32_t spill = (p->blind_off & (1U << side))
                                ? (range * WP_EDGE_SPILL_SILENT_PERMILLE + 500) / 1000 : spill_mm(range);
            /* Beam aimed toward side 2: side 1's edge reads short, side 2's
             * long, by the same amount (config: WP_BEAM_SHIFT_MM). */
            p->edge_mm[side] = p->edge_u[side] - spill + (side ? -WP_BEAM_SHIFT_MM : WP_BEAM_SHIFT_MM);
            p->edge_done |= 1U << side;
            write_log(p, 6, p->edge_u[side], range, spill, p->edge_mm[side], false);
        }
        /* The other side next, unless it is done (it may have been reset
         * when the compass was dropped). */
        if (!(p->edge_done & (1U << (side ^ 1U))))
        {
            p->side = side ^ 1U;
            next = p->face_u[p->side] + WP_COARSE_STEP_MM;
            int32_t target = p->side ? -next : next;
            /* Re-anchor on the line before the other side (WP_REANCHOR). */
            if (WP_REANCHOR && !p->lc_dead)
            {
                p->pend_target_mm = target;
                p->reanchor = 1;
                if (iabs(p->y_mm) <= WP_RECENTRE_TOL_MM) return reanchor_check(p, now);
                p->recentring = 1;
                return begin_move(p, s, r, 0, now);
            }
            /* Tape home before the other side (WP_TAPE_HOME): measured from the tape again. */
            return hm_begin(p, s, r, target, 2U, now);
        }
        /* Back to the line: tape home (WP_TAPE_HOME), else straight back to 0. */
        return hm_begin(p, s, r, 0, 3U, now);
    }
    return go_to(p, s, r, side ? -next : next, now);
}

/* ---- Re-find the face -------------------------------------------------- */
/* The sonar showed the compass had squared the car to the wrong heading:
 * stop steering by it. Once it has nudged the car, every spot since may have
 * been measured crooked (the turns out and back are equal, so a wrong nudge
 * stays in the heading), and crooked works both ways: pointed away the face
 * is lost, pointed at the box the sonar swings in over the face and hears
 * the corner from past the edge. So both edges are searched again (sim: kept
 * on-face spots moved an edge 1 cm out). */
static void drop_compass(WidthProbe *p)
{
    p->compass_off = 1;
    if (!p->ever_nudged) return;
    p->ever_nudged = 0;
    for (unsigned side = 0; side < 2U; ++side)
    {
        p->face_u[side] = 0;
        p->face_r[side] = 0;
        p->off_u[side] = -1;
    }
    p->edge_done = 0;
    p->blind_off = 0;
    p->face_seen = 0;
    write_log(p, 0, 0, 0, 0, 4, false);
}
static void rq_begin(WidthProbe *p, unsigned mode, int dir, uint32_t now)
{
    p->rq_mode = mode;
    p->rq_dir = dir;
    p->rq_k = 1;
    p->rq_hits = 0;
    p->rq_ok = 0;
    p->rq_turned = 0;
    p->rq_ddeg = 0;
    p->rq_rot_cd = 0;
    p->est_cd = 0; /* angles are taken from the heading the car has now */
    enter(p, WP_REFIND, now);
    p->rq_phase = 0;
}
/* Start a search after an off-face reading at this spot (WP_REACQ in the
 * config). false = not started: carry on as before. */
static bool reacq_start(WidthProbe *p, unsigned cm, int32_t mm, bool known, uint32_t now)
{
    if (!WP_REACQ || p->rq_spot || p->rq_count >= WP_REACQ_MAX) return false;
    if (cm < 400U && !WP_REACQ_ALL_OFF && !known) return false; /* heard something: the background */
    if (!known && !p->rq_arc_cd) return false; /* start arc unknown: a hit could not be judged */
    p->rq_spot = 1;
    ++p->rq_count;
    p->rq_mm = mm;
    rq_begin(p, known ? 2U : 1U, p->side ? -1 : 1, now);
    return true;
}
/* Searched this direction to the end, or past the face's arc. */
static void reacq_direction_done(WidthProbe *p)
{
    int32_t reach = (int32_t)WP_REACQ_STEPS * WP_REACQ_STEP_CD;
    /* Closed: a miss came after the last hit (the search starts on a miss,
     * or at the start on the baseline hit). */
    bool closed = p->rq_hits && iabs(p->rq_last_cd) < reach;
    if (p->rq_mode == 0U || p->rq_mode == 3U)
    {
        int32_t end = p->rq_hits ? p->rq_last_cd : 0;
        if (p->rq_dir > 0) p->rq_hi_cd = closed || !p->rq_hits ? end : reach + WP_REACQ_STEP_CD;
        else p->rq_lo_cd = closed || !p->rq_hits ? end : -reach - WP_REACQ_STEP_CD;
    }
    else if (p->rq_hits)
    {
        /* A crooked car in front of the face hears it over the same arc as
         * at the start. Past the edge the arc is a narrow corner echo or is
         * cut short where the sonar swings off the face (19 Nov sim: that
         * moved edges out by ~1 cm). Grid: the same arc can measure one
         * step narrower. A cut-short arc runs at most from square to where
         * a square car stops hearing the face, half the start arc, so more
         * than half (plus a step) also rules it out. 20 Nov field: the face
         * echoed over 32-36 deg, and needing the whole arc made a re-find
         * impossible within the search. */
        int32_t width = iabs(p->rq_last_cd - p->rq_first_cd);
        int32_t need = p->rq_arc_cd - WP_REACQ_STEP_CD, half = p->rq_arc_cd / 2 + WP_REACQ_STEP_CD;
        if (need > half) need = half;
        if (need < WP_REACQ_SPAN_CD) need = WP_REACQ_SPAN_CD;
        if (p->rq_mode == 2U || (closed && width >= need))
        {
            p->rq_ok = 1;
            p->rq_goal_cd = (p->rq_first_cd + p->rq_last_cd) / 2;
            p->rq_phase = 3;
            return;
        }
    }
    if (!p->rq_turned)
    {
        p->rq_turned = 1;
        p->rq_dir = -p->rq_dir;
        p->rq_k = 1;
        p->rq_hits = 0;
        p->rq_phase = 0;
        return;
    }
    if (p->rq_mode == 0U)
    {
        /* The arc a square car hears. Both ends found and centred on the
         * start heading: that width. Lopsided (a nearby edge cuts one side
         * short as the sonar swings 78 mm x sin(angle) sideways, or the car
         * stopped a little crooked): twice the longer side, which can only
         * make later searches stricter. An end not found: unknown (0), and
         * searches away from the start are off. */
        int32_t lo = p->rq_lo_cd, hi = p->rq_hi_cd, longer = hi > -lo ? hi : -lo;
        if (hi > reach || lo < -reach) p->rq_arc_cd = 0;
        else if (iabs(hi + lo) <= WP_REACQ_STEP_CD) p->rq_arc_cd = hi - lo;
        else p->rq_arc_cd = 2 * longer;
        /* Middle of the arc, for squaring up again before side 2. A
         * lopsided arc is fine: the re-anchor measures from the same spot. */
        p->start_ctr_ok = !(hi > reach || lo < -reach);
        p->start_ctr_cd = (lo + hi) / 2;
        p->rq_goal_cd = 0; /* stay: the middle of a cut-short arc is not square */
        p->rq_ok = 1;
        p->rq_phase = 3;
        return;
    }
    if (p->rq_mode == 3U)
    {
        /* Back on the start spot before side 2 (WP_REANCHOR_SQUARE): the
         * face's echo arc should sit where it did at the start. Turn by the
         * difference; an end not found: stay. */
        int32_t lo = p->rq_lo_cd, hi = p->rq_hi_cd;
        bool ok = !(hi > reach || lo < -reach);
        p->rq_goal_cd = ok ? (lo + hi) / 2 - p->start_ctr_cd : 0;
        p->rq_ok = ok;
        p->rq_phase = 3;
        return;
    }
    p->rq_ok = 0;
    p->rq_goal_cd = 0;
    p->rq_phase = 3;
}
static WidthProbeState reacq_end(WidthProbe *p, const RobotState *s, MotionRequest *r, uint32_t now)
{
    int32_t goal = p->rq_goal_cd;
    p->est_cd = 0; /* found: the middle of the echo arc is square; not found: back where it was */
    /* The car slides in every turn (WP_SLIDE_START_DMM is per move, two
     * 90 deg turns): add the same slide for the turning done here. */
    if (WP_SLIDE_LEARN)
    {
        int64_t dmm = (int64_t)p->slide_dmm * p->rq_rot_cd / 18000;
        p->y_mm += (int32_t)((dmm + (dmm >= 0 ? 5 : -5)) / 10);
    }
    if (p->rq_mode == 0U)
    {
        write_log(p, 0, p->rq_lo_cd / 10, p->rq_arc_cd / 10, p->rq_hi_cd / 10, 3, false);
        (void)goal;
        return go_to(p, s, r, WP_COARSE_STEP_MM, now);
    }
    if (p->rq_mode == 3U)
    {
        /* Squared up (or not) on the start spot: now the tape wiggle. Logged:
         * turn made, arc middle here and at the start (0.1 deg); off_face =
         * arc not closed, no turn made. */
        write_log(p, 0, goal / 10, ((p->rq_lo_cd + p->rq_hi_cd) / 2) / 10, p->start_ctr_cd / 10, 5, !p->rq_ok);
        return begin_line_check(p, now);
    }
    write_log(p, 0, goal / 10, p->rq_mm, p->face_ref_mm, p->rq_ok ? 1 : 2, !p->rq_ok);
    if (p->rq_ok)
    {
        /* The compass said square and the sonar disagreed: stop steering by
         * it (it is still logged). */
        drop_compass(p);
        enter(p, WP_MEASURE, now); /* measure here again, now square (cal_back kept) */
        return WP_MEASURE;
    }
    if (p->cal_back)
    {
        p->cal_back = 0;
        return fail(p, r, WPR_TURN, now);
    }
    return next_move(p, s, r, true, p->rq_mm, now);
}
static WidthProbeState reacq_step(WidthProbe *p, const RobotState *s, MotionRequest *r, uint32_t now)
{
    switch (p->rq_phase)
    {
    case 0:
    case 3:
    {
        if (!s->motor_stopped || (uint32_t)(now - p->since_ms) < WP_PRE_TURN_MS)
        {
            if ((uint32_t)(now - p->since_ms) > 5000U) return fail(p, r, WPR_MOTION, now);
            break;
        }
        int32_t goal = p->rq_phase == 3U ? p->rq_goal_cd : p->rq_dir * (int32_t)p->rq_k * WP_REACQ_STEP_CD;
        int32_t err = wrap_cd(goal - p->est_cd);
        if (!err)
        {
            if (p->rq_phase == 3U) return reacq_end(p, s, r, now);
            enter(p, WP_REFIND, now);
            p->rq_phase = 2;
            break;
        }
        /* Command the change in the TOTAL turn from where the search began:
         * rounding each 4 deg step on its own left the car ~0.3 deg off
         * after every search. */
        int32_t total = (goal * p->turn90_ddeg + (goal >= 0 ? 4500 : -4500)) / 9000;
        int32_t ddeg = total - p->rq_ddeg;
        if (!ddeg) ddeg = err < 0 ? -1 : 1;
        p->rq_ddeg += ddeg;
        p->rq_rot_cd += iabs(err);
        p->turn_cmd_ddeg = ddeg;
        p->est_cd = goal;
        emit(r, MOTION_TURN, ddeg, WP_TURN_DCMS);
        p->rq_phase = p->rq_phase == 3U ? 4U : 1U;
        p->since_ms = now;
        break;
    }
    case 1:
    case 4:
    {
        if (!motion_done(s, r))
        {
            if ((uint32_t)(now - p->since_ms) > 8000U) return fail(p, r, WPR_MOTION, now);
            break;
        }
        if (p->rq_phase == 4U) return reacq_end(p, s, r, now);
        enter(p, WP_REFIND, now); /* fresh settle and samples */
        p->rq_phase = 2;
        break;
    }
    default:
    {
        int got = collect(p, s, now, WP_PATH_SAMPLES);
        if (got < 0) return fail(p, r, WPR_RANGE, now);
        if (!got) break;
        unsigned cm = median_cm(p);
        int32_t mm = (int32_t)cm * 10;
        bool hit = cm < 400U && mm <= p->face_ref_mm + WP_OFF_RISE_MM && mm >= p->face_ref_mm - WP_NEARER_MM;
        write_log(p, 0, p->est_cd / 10, mm, p->face_ref_mm, 0, !hit);
        if (hit)
        {
            if (!p->rq_hits) p->rq_first_cd = p->est_cd;
            p->rq_last_cd = p->est_cd;
            ++p->rq_hits;
        }
        p->since_ms = now;
        /* Go on while not found yet (the start already has its hit at 0)
         * or still inside the face's arc. */
        bool more = hit || (!p->rq_hits && (p->rq_mode == 1U || p->rq_mode == 2U));
        if (more && p->rq_k < WP_REACQ_STEPS)
        {
            ++p->rq_k;
            p->rq_phase = 0;
            break;
        }
        reacq_direction_done(p);
        break;
    }
    }
    return (WidthProbeState)p->state;
}

/* ---- Public ------------------------------------------------------------- */
void width_probe_abort(WidthProbe *p, MotionRequest *r, unsigned reason, uint32_t now)
{
    if (p->state != WP_IDLE && p->state != WP_DONE && p->state != WP_FAILED) (void)fail(p, r, reason, now);
}

void width_probe_start(WidthProbe *p, const RobotState *s, uint32_t now)
{
    uint8_t seq = p->log.seq;
    int32_t turn90 = p->turn90_ddeg; /* learned on an earlier run since power-up */
    memset(p, 0, sizeof(*p));
    p->log.seq = seq;
    p->off_u[0] = p->off_u[1] = -1;
    p->lc_mv = 0xFFU;
    p->slide_dmm = WP_SLIDE_START_DMM;
    p->tape_half_mm = WP_TAPE_HALF_MM;
    p->odom_permille = WP_ODOM_PERMILLE;
    p->turn90_ddeg = turn90 >= WP_TURN_90_MIN_DDEG && turn90 <= WP_TURN_90_MAX_DDEG ? turn90 : WP_TURN_90_DDEG;
    p->start_ms = now;
    if (WP_USE_COMPASS && compass_present(s))
    {
        p->home_ok = 1;
        p->home_cd = s->sweep_imu_heading_cd;
    }
    else
    {
        p->compass_off = 1;
    }
    enter(p, WP_BASELINE, now);
}

WidthProbeState width_probe_step(WidthProbe *p, const RobotState *s, MotionRequest *r, uint32_t now)
{
    if (p->state == WP_IDLE || p->state == WP_DONE || p->state == WP_FAILED) return (WidthProbeState)p->state;
    if (s->motion_failed) return fail(p, r, WPR_MOTION, now);
    if ((uint32_t)(now - p->start_ms) > WP_TIME_LIMIT_MS) return fail(p, r, WPR_TIMEOUT, now);
    switch (p->state)
    {
    case WP_BASELINE:
    {
        int got = collect(p, s, now, WP_SAMPLES);
        if (got < 0) return fail(p, r, WPR_RANGE, now);
        if (!got) break;
        unsigned cm = median_cm(p);
        int32_t mm = (int32_t)cm * 10;
        if (cm >= 400U || mm > WP_START_MAX_MM) return fail(p, r, WPR_NO_FACE, now);
        if (mm < WP_MIN_FACE_MM) return fail(p, r, WPR_TOO_CLOSE, now);
        if (!p->first_range_mm)
        {
            p->first_range_mm = mm;
            p->enc_first_mm = encoder_mean_mm(s);
        }
        if (mm > WP_TARGET_RANGE_MM + WP_TARGET_TOL_MM && p->approaches < WP_APPROACH_STEPS)
        {
            /* Drive straight toward the face, at most 3/4 of the remaining
             * gap at a time, so an odometry error cannot overshoot. */
            int32_t gap = mm - WP_TARGET_RANGE_MM;
            int32_t drive = gap > 100 ? gap * 3 / 4 : gap;
            ++p->approaches;
            write_log(p, 5, drive, mm, WP_TARGET_RANGE_MM, p->approaches, false);
            emit(r, MOTION_DISTANCE, (drive * 1000 + p->odom_permille / 2) / p->odom_permille, WP_DRIVE_DCMS);
            enter(p, WP_APPROACH, now);
            break;
        }
        {
            /* Odometry from the approach: the sonar measured the real travel. */
            int32_t sonar = p->first_range_mm - mm, enc = encoder_mean_mm(s) - p->enc_first_mm;
            if (WP_ODOM_SELF && sonar >= WP_ODOM_SELF_MIN_MM && enc > 0)
            {
                int32_t k = (int32_t)((int64_t)sonar * 1000 / enc);
                if (k >= WP_ODOM_SELF_MIN_PERMILLE && k <= WP_ODOM_SELF_MAX_PERMILLE)
                {
                    p->odom_permille = k;
                    p->odom_measured = 1;
                }
                write_log(p, 4, k, sonar, enc, p->odom_measured, false);
            }
        }
        p->start_range_mm = mm;
        p->face_ref_mm = mm;
        p->cal_ref_mm = mm;
        write_log(p, 1, 0, mm, mm, p->turn90_ddeg, false); /* start: extra = turn command */
        if (WP_REACQ)
        {
            /* Facing the face: measure the arc it echoes over and square up
             * to its middle (the line may end crooked). */
            p->rq_lo_cd = p->rq_hi_cd = 0;
            rq_begin(p, 0U, 1, now);
            return WP_REFIND;
        }
        /* Tape home first (WP_TAPE_HOME): side 1 is measured from the tape. */
        return hm_begin(p, s, r, WP_COARSE_STEP_MM, 1U, now);
    }
    case WP_APPROACH:
    {
        /* Live guard: stop at once if the face comes nearer than expected. */
        if (r->mode == MOTION_DISTANCE && s->range_valid && s->front_distance_cm &&
            robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U &&
            (int32_t)s->front_distance_cm * 10 < WP_APPROACH_STOP_MM)
            emit(r, MOTION_STOP, 0, WP_DRIVE_DCMS);
        if (!motion_done(s, r))
        {
            if ((uint32_t)(now - p->since_ms) > 15000U) return fail(p, r, WPR_MOTION, now);
            break;
        }
        enter(p, WP_BASELINE, now);
        break;
    }
    case WP_TURN:
    {
        if (p->turn_pending)
        {
            if (!s->motor_stopped || (uint32_t)(now - p->since_ms) < WP_PRE_TURN_MS)
            {
                if ((uint32_t)(now - p->since_ms) > 5000U) return fail(p, r, WPR_MOTION, now);
                break;
            }
            p->turn_pending = 0;
            p->turn_from_cd = p->est_cd;
            tape_arm(p, s, true);
            command_turn(p, r, wrap_cd(p->turn_goal_cd - heading_cd(p, s)));
            p->since_ms = now;
            break;
        }
        tape_watch(p, s); /* the main turn only: compass nudges are not armed */
        if (!motion_done(s, r))
        {
            if ((uint32_t)(now - p->since_ms) > 12000U) return fail(p, r, WPR_MOTION, now);
            break;
        }
        tape_fix(p, s);
        if (!p->turn_sign && !p->compass_off && !p->then_measure)
        {
            /* First turn out: learn only which way the compass moves for a
             * planner-positive turn (its scale near the motors is unreliable). */
            if (!compass_present(s)) p->compass_off = 1;
            else
            {
                int32_t d = compass_delta_cd(p, s);
                if (iabs(d) < WP_COMPASS_MIN_CD) p->compass_off = 1;
                else p->turn_sign = (d > 0) == (p->turn_cmd_ddeg > 0) ? 1 : -1;
            }
        }
        p->last_err_cd = 0;
        if (p->then_measure && compass_usable(p, s) && p->turn_sign)
        {
            /* Turned back to face the box: a distorted compass still reads the
             * same value every time the car points the same way, so square up
             * to the reading taken at the start. Small nudges only. */
            int32_t err = -p->turn_sign * compass_delta_cd(p, s);
            p->last_err_cd = err;
            if (iabs(err) > WP_COMPASS_DISTRUST_CD)
            {
                p->compass_off = 1; /* moved a long way from home: not trustworthy */
            }
            else if (iabs(err) > WP_TURN_TOLERANCE_CD && p->fixes < WP_TURN_FIXES)
            {
                ++p->fixes;
                p->nudge_cd += err;
                p->ever_nudged = 1;
                int32_t ddeg = err * p->turn90_ddeg / 9000;
                if (!ddeg) ddeg = err < 0 ? -1 : 1;
                p->turn_cmd_ddeg = ddeg;
                emit(r, MOTION_TURN, ddeg, WP_TURN_DCMS);
                p->since_ms = now;
                break;
            }
        }
        p->est_cd = p->turn_goal_cd;
        if (p->then_measure)
        {
            if (p->hm_phase == 4U)
            {
                /* Tape home: facing the box on the tape, read the face. */
                p->hm_phase = 5;
                enter(p, WP_MEASURE, now);
                break;
            }
            /* Back on the line: measure where it really is first. */
            if (p->reanchor) return reanchor_check(p, now);
            if (WP_RECENTRE && (p->recentring || p->returning)) return begin_line_check(p, now);
            enter(p, WP_MEASURE, now);
            break;
        }
        if (p->hm_phase == 1U) return hm_leg_start(p, s, r, 0U, now); /* tape home: facing sideways */
        if (iabs(p->target_y_mm - p->y_mm) >= WP_PATH_CHECK_MIN_MM)
        {
            enter(p, WP_PATH, now);
            break;
        }
        return start_drive(p, s, r, now);
    }
    case WP_PATH:
    {
        int got = collect(p, s, now, WP_PATH_SAMPLES);
        if (got < 0) return fail(p, r, WPR_RANGE, now);
        if (!got) break;
        unsigned cm = median_cm(p);
        int32_t need = iabs(p->target_y_mm - p->y_mm) + WP_PATH_MARGIN_MM;
        if (cm < 400U && (int32_t)cm * 10 < need) return fail(p, r, WPR_PATH_BLOCKED, now);
        return start_drive(p, s, r, now);
    }
    case WP_LINECHK:
    {
        if (p->lc_phase & 0x80U)
        {
            unsigned sweep = p->lc_phase & 3U;
            lc_watch(p, s);
            if (!motion_done(s, r))
            {
                if ((uint32_t)(now - p->since_ms) > 8000U) return fail(p, r, WPR_MOTION, now);
                break;
            }
            lc_sweep_end(p, s, sweep);
            p->lc_phase = (uint8_t)(sweep + 1U);
            p->since_ms = now;
            break;
        }
        if (p->lc_phase < 3U)
        {
            if (!s->motor_stopped || (uint32_t)(now - p->since_ms) < WP_PRE_TURN_MS)
            {
                if ((uint32_t)(now - p->since_ms) > 5000U) return fail(p, r, WPR_MOTION, now);
                break;
            }
            lc_sweep_start(p, s);
            command_turn(p, r, lc_turn_cd(p, p->lc_phase));
            p->lc_phase |= 0x80U;
            p->since_ms = now;
            break;
        }
        /* Creep guard: the return moves take no sonar reading, so check the
         * range here (73 deg turn test crept to 14.9 cm). */
        if (!p->returning)
        {
            int got = collect(p, s, now, WP_PATH_SAMPLES);
            if (got < 0) return fail(p, r, WPR_RANGE, now);
            if (!got) break;
            unsigned cm = median_cm(p);
            int32_t mm = (int32_t)cm * 10;
            /* Only a face reading counts: on a box off to one side the sonar
             * can be past an edge here (60 mm box 4 cm off: 55 cm). */
            bool on = cm < 400U && mm <= p->face_ref_mm + WP_OFF_RISE_MM;
            /* Same spot (the line, facing the box) as the last check: a range
             * change over the round trips is turn error (turns not 90 deg
             * move the car toward or away from the box on every drive). */
            if (on && p->lc_range_mm && p->lc_lat_mm >= WP_TURN_CAL_MM &&
                iabs(p->lc_range_mm - mm) > WP_CAL_OK_MM)
                calibrate_turn(p, p->lc_range_mm - mm, p->lc_lat_mm, 2);
            if (on)
            {
                p->lc_range_mm = mm;
                p->lc_lat_mm = 0;
                /* On the line facing the box: a face reading. Keep the face
                 * reference current, or a creep-guard drive here makes the
                 * next on-face reading look like an edge. */
                if (iabs(mm - p->face_ref_mm) <= WP_BACKOFF_MAX_MM) p->face_ref_mm = mm;
            }
            int32_t back = p->start_range_mm - mm; /* + = away from the box */
            if (on && iabs(back) > WP_BACKOFF_TRIGGER_MM)
            {
                if (back > WP_BACKOFF_MAX_MM) back = WP_BACKOFF_MAX_MM;
                if (back < -WP_BACKOFF_MAX_MM) back = -WP_BACKOFF_MAX_MM;
                int32_t enc = (iabs(back) * 1000 + p->odom_permille / 2) / p->odom_permille;
                p->cal_ref_mm += back;
                p->lat_since_ref = 0;
                p->pend_lat_mm = 0;
                p->lc_backoff = 1;
                p->lc_range_mm += back;
                p->face_ref_mm = mm + back;
                p->enc_start_mm = encoder_mean_mm(s);
                emit(r, MOTION_DISTANCE, back > 0 ? -enc : enc, WP_DRIVE_DCMS);
                enter(p, WP_BACKOFF, now);
                break;
            }
        }
        return lc_finish(p, s, r, now);
    }
    case WP_REFIND:
        return reacq_step(p, s, r, now);
    case WP_HOME:
        return hm_step(p, s, r, now);
    case WP_BACKOFF:
    {
        if (!motion_done(s, r))
        {
            if ((uint32_t)(now - p->since_ms) > 10000U) return fail(p, r, WPR_MOTION, now);
            break;
        }
        int32_t true_mm = (int32_t)((int64_t)(encoder_mean_mm(s) - p->enc_start_mm) * p->odom_permille / 1000);
        p->fwd_mm += true_mm;
        if (p->lc_backoff)
        {
            p->lc_backoff = 0;
            return lc_finish(p, s, r, now);
        }
        enter(p, WP_MEASURE, now);
        break;
    }
    case WP_DRIVE:
    {
        tape_watch(p, s);
        if (!motion_done(s, r))
        {
            if ((uint32_t)(now - p->since_ms) > 15000U) return fail(p, r, WPR_MOTION, now);
            break;
        }
        int32_t true_mm = (int32_t)((int64_t)(encoder_mean_mm(s) - p->enc_start_mm) * p->odom_permille / 1000);
        int32_t sine, cosine;
        fx_sincos_q15(heading_cd(p, s), &sine, &cosine);
        p->y_mm += (int32_t)(((int64_t)true_mm * sine) / 32768);
        p->fwd_mm += (int32_t)(((int64_t)true_mm * cosine) / 32768);
        p->lat_since_ref += iabs(true_mm);
        p->lat_total_mm += iabs(true_mm);
        p->lc_lat_mm += iabs(true_mm);
        tape_fix(p, s);
        return turn_to(p, s, r, 0, true, now);
    }
    case WP_MEASURE:
    {
        int got = collect(p, s, now, WP_SAMPLES);
        if (got < 0) return fail(p, r, WPR_RANGE, now);
        if (!got) break;
        unsigned cm = median_cm(p);
        int32_t mm = (int32_t)cm * 10;
        if (p->hm_phase == 5U) return hm_measured(p, s, r, cm, mm, now); /* tape home: on the tape */
        /* Compare with the last reading that was on the face, so slow drift
         * toward or away from the box (turn errors) cannot fake an edge. */
        if (p->cal_back)
        {
            /* Lost the face? Judge against the last real face reading:
             * cal_ref_mm includes creep-guard drives (it is for the drift
             * sum), and a guard drive before the check made it 5 cm off. */
            bool lost = cm >= 400U || mm > p->face_ref_mm + 2 * WP_OFF_RISE_MM;
            write_log(p, 1, p->y_mm, mm, p->cal_ref_mm, heading_log(p, s), lost);
            /* Back at the start, where the face was: any heading that hears
             * it is fine. */
            if (lost && reacq_start(p, cm, mm, true, now)) return WP_REFIND;
            p->cal_back = 0;
            if (lost) return fail(p, r, WPR_TURN, now);
            int32_t drift = p->cal_ref_mm - mm;
            ++p->cal_rounds;
            if (iabs(drift) <= WP_CAL_OK_MM) p->cal_ok = 1;
            else if (p->lat_total_mm >= WP_TURN_CAL_MIN_STEP_MM) calibrate_turn(p, drift, p->lat_total_mm, 1);
            p->face_ref_mm = mm;
            p->cal_ref_mm = mm;
            p->lat_since_ref = 0;
            p->lat_total_mm = 0;
            if (!p->cal_ok && p->cal_rounds < WP_CAL_ROUNDS)
                return go_to(p, s, r, WP_COARSE_STEP_MM, now); /* another round */
            return next_move(p, s, r, false, mm, now);
        }
        /* Compare with the last on-face reading. No extrapolation: on the
         * 18 Nov runs a predicted drift absorbed the slow rise at an edge
         * (width 29 cm) and ran away to 48 cm. */
        int32_t expect = p->face_ref_mm;
        if (mm < WP_MIN_FACE_MM) return fail(p, r, WPR_TOO_CLOSE, now);
        bool off = cm >= 400U || mm > expect + WP_OFF_RISE_MM;
        if (off) p->pend_lat_mm = 0; /* the step before an edge may hold part of its rise */
        bool nearer = !off && mm < expect - WP_NEARER_MM;
        /* Much nearer: first assume the car crept toward the box (10:20 run
         * stopped here) and back off once; fail only if it is still nearer. */
        /* Not on the way back to the middle: both edges are already known and
         * the width does not use that reading. With short turns the return
         * crept 8 cm closer and threw a finished result away (slip-800 test).
         * The WP_MIN_FACE_MM too-close stop above still applies. */
        if (nearer && !p->returning &&
            (p->creep_tried || iabs(mm - p->start_range_mm) <= WP_BACKOFF_TRIGGER_MM))
            return fail(p, r, WPR_NEARER, now);
        bool creep = !off && !p->confirming;
        if (off && cm < 400U && mm <= expect + WP_CREEP_RISE_MM && !p->creep_tried) creep = true;
        if (creep && !p->returning && iabs(mm - p->start_range_mm) > WP_BACKOFF_TRIGGER_MM)
        {
            /* Turns not quite 90 deg made the side-steps creep toward (or
             * away from) the box: drive straight back to the start range, then
             * measure this spot again. Only the forward position changes. */
            int32_t back = p->start_range_mm - mm; /* + = away from the box */
            if (back > WP_BACKOFF_MAX_MM) back = WP_BACKOFF_MAX_MM;
            if (back < -WP_BACKOFF_MAX_MM) back = -WP_BACKOFF_MAX_MM;
            int32_t enc = (iabs(back) * 1000 + p->odom_permille / 2) / p->odom_permille;
            if (p->lc_range_mm) p->lc_range_mm += back;
            if (off || nearer) p->creep_tried = 1;
            else p->face_ref_mm = mm + back;
            p->cal_ref_mm += back; /* the turn check must not count this move as drift */
            p->lat_since_ref = 0;
            p->pend_lat_mm = 0;
            p->confirming = 0;
            p->enc_start_mm = encoder_mean_mm(s);
            emit(r, MOTION_DISTANCE, back > 0 ? -enc : enc, WP_DRIVE_DCMS);
            enter(p, WP_BACKOFF, now);
            break;
        }
        int32_t change = p->face_ref_mm - mm; /* + = got closer */
        if (!off && !p->confirming && !p->returning && iabs(change) <= WP_REF_FOLLOW_MM)
        {
            /* Small change: drift from turns that are not quite 90 deg. Follow
             * it, and during the coarse search use it to correct the turn.
             * Bigger changes (edge rise, something else in the beam) are not
             * drift and never move the reference. */
            if ((p->cal_ok || p->cal_rounds >= WP_CAL_ROUNDS) && p->off_u[p->side] < 0 &&
                p->lat_since_ref >= WP_TURN_CAL_MIN_STEP_MM)
            {
                /* Use the PREVIOUS step now that this one shows it was not the
                 * start of an edge; keep this one pending. */
                if (p->pend_lat_mm)
                {
                    p->acc_drift_mm += p->pend_drift_mm;
                    p->acc_lat_mm += p->pend_lat_mm;
                    if (p->acc_lat_mm >= WP_TURN_CAL_MM)
                    {
                        calibrate_turn(p, p->acc_drift_mm, p->acc_lat_mm, 2);
                        p->acc_drift_mm = p->acc_lat_mm = 0;
                    }
                }
                p->pend_drift_mm = change;
                p->pend_lat_mm = p->lat_since_ref;
            }
            p->face_ref_mm = mm;
            p->lat_since_ref = 0;
        }
        write_log(p, 1, p->y_mm, mm, expect, heading_log(p, s), off);
        if (off && !p->confirming && !p->returning)
        {
            /* Past the edge? Take a second batch at the same spot first:
             * one noisy batch must not create an edge. */
            p->confirming = 1;
            p->samples_n = 0;
            p->wait_ms = now;
            break;
        }
        p->confirming = 0;
        if (off && !p->returning)
        {
            /* No echo at all: maybe not square to the box (20 Nov). Search
             * by turning on the spot before calling it past the edge. A spot
             * where the face was already heard (the start) needs only one
             * hit; bracket spots are at least half a bracket step (5 mm)
             * further out and need the full arc. */
            int32_t u = p->side ? -p->y_mm : p->y_mm;
            if (reacq_start(p, cm, mm, u <= p->face_u[p->side] + WP_RESOLUTION_MM / 4, now)) return WP_REFIND;
        }
        if (p->returning)
        {
            /* A tape fix on the way back can show the car is still well off
             * its line (19 Nov: 8.6 cm): go the rest of the way, so the
             * avoidance starts from the line. */
            if (iabs(p->y_mm) > WP_RETURN_TOL_MM && p->return_moves < WP_RETURN_EXTRA_MOVES)
            {
                ++p->return_moves;
                return begin_move(p, s, r, 0, now);
            }
            return finish(p, r, now);
        }
        return next_move(p, s, r, off, mm, now);
    }
    default:
        break;
    }
    return (WidthProbeState)p->state;
}

bool width_probe_motion_ok(const RobotState *s, const MotionRequest *r, uint32_t now)
{
    if (r->mode == MOTION_STOP) return true;
    if (r->mode == MOTION_TURN)
        return iabs(r->angle_ddeg) <= 1200 && r->speed_dcms <= WP_TURN_DCMS;
    if (r->mode == MOTION_DISTANCE && r->distance_mm < 0)
        /* Creep guard: short, slow, straight back away from the face ... */
        /* ... or a tape home leg (WP_TAPE_HOME): sideways, along ground already covered. */
        return r->distance_mm >= -((WP_TAPE_HOME && WP_HOME_MAX_REVERSE_MM > WP_BACKOFF_MAX_MM ? WP_HOME_MAX_REVERSE_MM
                                                                                    : WP_BACKOFF_MAX_MM) * 1000 / WP_ODOM_PERMILLE + 20) &&
               r->speed_dcms <= WP_DRIVE_DCMS;
    if (r->mode == MOTION_DISTANCE)
        return r->distance_mm > 0 &&
               r->distance_mm <= (2 * WP_MAX_LATERAL_MM + 100) * 1000 / WP_ODOM_PERMILLE &&
               r->speed_dcms <= WP_DRIVE_DCMS && s->range_valid &&
               robot_sample_age_ms(now, s->range_timestamp_ms) <= 300U && s->front_distance_cm > 10U;
    return false;
}

bool width_probe_next_log(const WidthProbe *p, uint8_t *cursor, WidthProbeLog *out)
{
    uint8_t behind = (uint8_t)(p->log.seq - *cursor);
    if (!behind) return false;
    if (behind > 4U) *cursor = (uint8_t)(p->log.seq - 4U); /* older ones were overwritten */
    ++*cursor;
    *out = p->hist[*cursor & 3U];
    return out->seq == *cursor;
}

bool width_probe_side0_is_right(const WidthProbe *p)
{
    if (WP_SIDE0_IS_RIGHT >= 0) return WP_SIDE0_IS_RIGHT != 0;
    return p->turn_sign > 0;
}
