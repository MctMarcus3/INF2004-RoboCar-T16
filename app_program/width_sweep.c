#include "width_sweep.h"
#include "robot_scan.h"
#include "robot_time.h"
#include "robot_hardware.h"
#include "fixed_math.h"
#include "ultrasonic.h"
#include <stdlib.h>
#include <string.h>

/* Physical heading (positive left) from differential encoder travel:
 * rad = true dsum / measured track, with the chassis sign applied. */
static int32_t heading_cd(int32_t dsum_mm)
{
    return (int32_t)((int64_t)SWEEP_CHASSIS_TURN_SIGN * dsum_mm * SWEEP_ODOMETRY_PERMILLE * 18 * 113 /
                     (355 * (int32_t)SWEEP_TRACK_MM));
}
/* Turn angle (0.1 deg) the planner needs to undo dsum differential travel, in
 * the planner's own encoder units and configured track, so turns retrace exactly. */
static int32_t heading_ddeg(int32_t dsum_mm)
{
    return (int32_t)((int64_t)dsum_mm * 113 * 3600 / (2 * 355 * (int32_t)ROBOT_TRACK_WIDTH_MM));
}
static int32_t sensor_x_mm(const WidthSweep *w)
{
    int32_t sine, cosine;
    fx_sincos_q15(heading_cd(w->dsum_mm), &sine, &cosine);
    /* Forward unit vector is (-sin, cos) with x to the robot's right. */
    int64_t x_um = (int64_t)w->x_um - (int64_t)SWEEP_SENSOR_FORWARD_MM * 1000 * sine / 32768;
    return (int32_t)(x_um / 1000);
}
static int32_t sensor_y_mm(const WidthSweep *w)
{
    int32_t sine, cosine;
    fx_sincos_q15(heading_cd(w->dsum_mm), &sine, &cosine);
    int64_t y_um = (int64_t)w->y_um + (int64_t)SWEEP_SENSOR_FORWARD_MM * 1000 * cosine / 32768;
    return (int32_t)(y_um / 1000);
}
static void odometry(WidthSweep *w, const RobotState *s)
{
    int32_t dl = s->left_distance_mm - w->last_left_mm, dr = s->right_distance_mm - w->last_right_mm;
    w->last_left_mm = s->left_distance_mm;
    w->last_right_mm = s->right_distance_mm;
    int32_t sine, cosine;
    /* Midpoint heading of this short increment. */
    fx_sincos_q15(heading_cd(w->dsum_mm * 2 + (dr - dl)) / 2, &sine, &cosine);
    int64_t ds_um = (int64_t)(dl + dr) * SWEEP_ODOMETRY_PERMILLE / 2; /* true um */
    w->x_um -= (int32_t)(ds_um * sine / 32768);
    w->y_um += (int32_t)(ds_um * cosine / 32768);
    w->dsum_mm += dr - dl;
}
static void emit(WidthSweep *w, MotionRequest *out, unsigned mode, int value, int speed)
{
    memset(out, 0, sizeof(*out));
    out->sequence = ++w->motion_sequence;
    out->mode = mode;
    if (mode == MOTION_SPEED)
    {
        out->left_dcms = value;
        out->right_dcms = value;
    }
    else if (mode == MOTION_DISTANCE)
    {
        out->distance_mm = value;
        out->speed_dcms = (unsigned)speed;
    }
    else if (mode == MOTION_TURN)
    {
        out->angle_ddeg = value;
        out->speed_dcms = (unsigned)speed;
    }
}
static void hold(const WidthSweep *w, MotionRequest *out, const MotionRequest *previous)
{
    (void)w;
    *out = *previous; /* same sequence: the planner continues the same primitive */
}
static bool primitive_done(const WidthSweep *w, const RobotState *s)
{
    return s->motion_sequence == w->motion_sequence && !s->motion_busy && s->motor_stopped;
}
static void enter(WidthSweep *w, RobotState *s, unsigned phase, uint32_t now)
{
    w->phase = phase;
    w->phase_ms = now;
    s->sweep_phase = phase;
    s->scan_progress = (unsigned)(w->side * 8U + phase) & 31U;
    if (s->scan_progress > 18U) s->scan_progress = 18U;
}
int32_t width_sweep_width_mm(const int32_t edge_x_mm[2], const uint16_t edge_cm[2])
{
    int32_t right_tail = (int32_t)edge_cm[0] * 10 * SWEEP_TAIL_PERMILLE / 1000;
    int32_t left_tail = (int32_t)edge_cm[1] * 10 * SWEEP_TAIL_PERMILLE / 1000;
    return (edge_x_mm[0] - right_tail) - (edge_x_mm[1] + left_tail);
}
static unsigned health(const WidthSweep *w, const RobotState *s, uint32_t now)
{
    if (s->control_epoch != w->epoch || !s->diagnostic_scan || s->manual_override || s->is_running ||
        s->manual_local_stop_held || s->servo_hold_active)
        return SWEEP_ABORT_EPOCH;
    if (!s->wifi_connected || !s->mqtt_connected) return SWEEP_ABORT_LINK;
    if (!s->encoder_calibrated) return SWEEP_ABORT_ENCODER;
    if (!s->encoder_valid && w->encoder_bad_ms && (uint32_t)(now - w->encoder_bad_ms) > SWEEP_ENCODER_GRACE_MS)
        return SWEEP_ABORT_ENCODER;
    if (s->motion_failed) return SWEEP_ABORT_MOTION;
    if (!s->ultrasonic_enabled || s->servo_pwm_status > 1U || s->imu_calibrating) return SWEEP_ABORT_SENSOR;
    if ((uint32_t)(now - w->started_ms) > SWEEP_LIMIT_MS) return SWEEP_ABORT_TIME;
    return SWEEP_OK;
}
/* Edge offset on the wire: 0 not found, else offset_mm + 201 (-200..199 mm). */
static unsigned clamp_edge(int32_t mm)
{
    return mm < -200 ? 1U : mm > 199 ? 400U : (unsigned)(mm + 201);
}
static void finish(WidthSweep *w, RobotState *s, uint32_t now, unsigned reason, MotionRequest *out)
{
    emit(w, out, MOTION_STOP, 0, 0);
    w->reason = reason;
    s->sweep_reason = reason;
    s->sweep_active = s->sweep_sampling = 0;
    s->sweep_head_deg = 90;
    s->sweep_phase = SWEEP_IDLE;
    s->diagnostic_scan = 0;
    s->scan_phase = 0;
    s->scan_elapsed_ms = 0;
    s->profile_valid = s->width_valid = 0;
    s->edge_probe_mask = 0;
    s->fine_start_offset = 0;
    memset(s->scan_distances, 0, sizeof(s->scan_distances));
    memset(s->fine_distances, 0, sizeof(s->fine_distances));
    uint32_t duration = now - w->started_ms;
    s->scan_duration_ms = duration > 65535U ? 65535U : (uint16_t)duration;
    if (reason != SWEEP_OK && reason != SWEEP_NO_TARGET)
    {
        s->scan_status = SCAN_ABORTED;
        s->profile_ready = s->apparent_width_available = 0;
        return;
    }
    unsigned edges = (w->resolved & 1U) + ((w->resolved >> 1) & 1U);
    int32_t width = edges == 2U ? width_sweep_width_mm(w->edge_x_mm, w->edge_cm) : 0;
    bool valid = edges == 2U && width > 0 && width <= 8000;
    s->apparent_width_cm = valid ? (unsigned)((width + 5) / 10) : 0U;
    if (s->apparent_width_cm > 800U) s->apparent_width_cm = 800U;
    s->apparent_width_available = valid;
    /* Marker for the desktop: bench sweep result, not a head-angle profile.
     * Clearance fields carry the raw edge offsets in mm (0..400). */
    s->scan_targeted = 1;
    s->right_clearance_cm = (w->resolved & 1U) ? clamp_edge(w->edge_x_mm[0]) : 0U;
    s->left_clearance_cm = (w->resolved & 2U) ? clamp_edge(-w->edge_x_mm[1]) : 0U;
    s->closest_distance_cm = w->start_cm;
    s->closest_angle_deg = 90;
    s->scan_valid_rays = edges;
    s->scan_status = reason == SWEEP_NO_TARGET ? SCAN_NO_RETURNS : valid ? SCAN_COMPLETE : SCAN_PARTIAL;
    s->profile_timestamp_ms = now;
    ++s->profile_sequence;
    s->profile_ready = 1;
}
bool width_sweep_start_locked(WidthSweep *w, RobotState *s, uint32_t now)
{
    memset(w, 0, sizeof(*w));
    w->request_sequence = s->scan_request_sequence;
    w->motion_sequence = (uint16_t)(s->motion_sequence + 100U);
    w->epoch = s->control_epoch;
    w->started_ms = now;
    MotionRequest ignored;
    s->scan_started_ms = now;
    s->scan_targeted = 0;
    s->profile_ready = s->apparent_width_available = 0;
    bool ready = s->diagnostic_scan && !s->manual_override && !s->is_running && s->motor_stopped &&
        !s->motion_busy && !s->motion_failed && s->encoder_valid && s->encoder_calibrated &&
        s->wifi_connected && s->mqtt_connected && s->ultrasonic_enabled && s->servo_pwm_status <= 1U &&
        !s->imu_calibrating && !s->servo_hold_active && !s->manual_local_stop_held;
    if (!ready)
    {
        finish(w, s, now, SWEEP_ABORT_SENSOR, &ignored);
        return false;
    }
    if (!s->range_valid || robot_sample_age_ms(now, s->range_timestamp_ms) > 300U ||
        s->front_distance_cm <= SWEEP_MIN_START_CM || s->front_distance_cm > SWEEP_MAX_START_CM)
    {
        finish(w, s, now, SWEEP_NO_TARGET, &ignored);
        return false;
    }
    w->start_cm = s->front_distance_cm;
    w->last_left_mm = s->left_distance_mm;
    w->last_right_mm = s->right_distance_mm;
    s->sweep_active = 1;
    s->sweep_sampling = 0;
    s->sweep_epoch = w->epoch;
    s->sweep_reason = SWEEP_OK;
    s->scan_status = SCAN_ACQUIRING;
    s->scan_phase = 3;
    s->scan_progress = 0;
    return true;
}
static void begin_side(WidthSweep *w, RobotState *s, uint32_t now, MotionRequest *out)
{
    s->sweep_sampling = 0;
    s->sweep_head_deg = w->side ? SWEEP_HEAD_LEFT_DEG : SWEEP_HEAD_RIGHT_DEG;
    /* Physical turn away from the head direction: left for the right-edge pass. */
    int physical = w->side ? -SWEEP_TURN_LEFT_PASS_DDEG : SWEEP_TURN_RIGHT_PASS_DDEG;
    emit(w, out, MOTION_TURN, SWEEP_CHASSIS_TURN_SIGN * physical, SWEEP_TURN_DCMS);
    enter(w, s, SWEEP_TURN_OUT, now);
}
/* Predicted face reading (mm) at sensor forward position y from the fitted line. */
static int32_t face_predicted_mm(const WidthSweep *w, int32_t y)
{
    unsigned n = w->face_count < SWEEP_MEDIAN_PINGS ? w->face_count : SWEEP_MEDIAN_PINGS;
    int64_t sy = 0, sc = 0;
    for (unsigned i = 0; i < n; ++i)
    {
        unsigned at = (w->face_q_next + SWEEP_MEDIAN_PINGS - 1U - i) % SWEEP_MEDIAN_PINGS;
        sy += w->face_y_mm[at];
        sc += w->face_c_mm[at];
    }
    if (!n) return 0;
    int64_t my = sy / n, mc = sc / n, sxx = 0, sxy = 0;
    for (unsigned i = 0; i < n; ++i)
    {
        unsigned at = (w->face_q_next + SWEEP_MEDIAN_PINGS - 1U - i) % SWEEP_MEDIAN_PINGS;
        int64_t dy = w->face_y_mm[at] - my;
        sxx += dy * dy;
        sxy += dy * (w->face_c_mm[at] - mc);
    }
    /* Slope in 1/1000: physics says about -1000 (reading grows as y falls). */
    int64_t slope = n >= 3U && sxx >= 15 * 15 * (int64_t)n / 4 ? sxy * 1000 / sxx : -1000;
    if (slope > -400) slope = -400;
    if (slope < -1600) slope = -1600;
    return (int32_t)(mc + slope * ((int64_t)y - my) / 1000);
}
/* Shift one classified ping into the history and its position ring. */
static void classify(WidthSweep *w, int32_t x, bool past)
{
    w->cls_x_mm[w->cls_next] = x;
    w->cls_face_x_mm[w->cls_next] = w->face_x_mm;
    w->cls_face_cm[w->cls_next] = w->last_face_cm;
    w->cls_next = (w->cls_next + 1U) % 5U;
    w->history = ((w->history << 1) | (past ? 1U : 0U)) & 31U;
}
static void ping(WidthSweep *w, RobotState *s, int cm)
{
    int32_t x = sensor_x_mm(w), y = sensor_y_mm(w);
    bool past = false;
    s->sweep_ping_class = SWEEP_PING_NONE;
    if (cm > 0 && !w->seen_face)
    {
        /* First face echo: near the stopped forward range at the start. */
        if ((unsigned)cm + 5U < w->start_cm || (unsigned)cm > w->start_cm + 8U)
        {
            s->sweep_ping_class = SWEEP_PING_IGNORED;
            return;
        }
    }
    else if (cm > 0)
    {
        int32_t delta = cm * 10 - face_predicted_mm(w, y);
        past = delta >= SWEEP_STEP_MM;
        if (delta < -SWEEP_FACE_BELOW_MM)
        {
            /* The mirror echo is the nearest one: a clearly nearer level means
             * the reference was a corner or stray echo. Restart it here. */
            w->face_count = 0;
            w->face_q_next = 0;
            w->history = 0;
            s->sweep_ping_class = SWEEP_PING_RESET;
        }
        else if (!past && delta > SWEEP_FACE_ABOVE_MM)
        {
            /* Ambiguous: not face evidence, and not past-edge evidence either. */
            classify(w, x, false);
            s->sweep_ping_class = SWEEP_PING_AMBIGUOUS;
            return;
        }
    }
    else if (cm == ULTRASONIC_NO_RETURN && w->seen_face)
    {
        past = true;
    }
    else
    {
        s->sweep_ping_class = SWEEP_PING_IGNORED;
        return; /* faults never count */
    }
    if (!past)
    {
        w->seen_face = 1;
        w->last_face_cm = (uint16_t)cm;
        w->face_x_mm = x;
        w->face_y_mm[w->face_q_next] = (int16_t)(y < -30000 ? -30000 : y > 30000 ? 30000 : y);
        w->face_c_mm[w->face_q_next] = (int16_t)(cm * 10);
        w->face_q_next = (w->face_q_next + 1U) % SWEEP_MEDIAN_PINGS;
        if (w->face_count < 15U) ++w->face_count;
        classify(w, x, false);
        if (s->sweep_ping_class != SWEEP_PING_RESET) s->sweep_ping_class = SWEEP_PING_FACE;
        return;
    }
    if (w->face_count < SWEEP_MIN_FACE_PINGS)
    {
        s->sweep_ping_class = SWEEP_PING_IGNORED;
        return; /* not yet established on the face */
    }
    classify(w, x, true);
    s->sweep_ping_class = SWEEP_PING_PAST;
    unsigned recent = 0, oldest = 0;
    for (unsigned bit = 0; bit < 5U; ++bit)
        if ((w->history >> bit) & 1U)
        {
            ++recent;
            oldest = bit;
        }
    bool pair = (w->history & 3U) == 3U;
    if (pair || recent >= 3U)
    {
        /* Edge at the first past-edge ping of the triggering evidence: the pair,
         * or the oldest past-edge ping within the 3-of-5 window. */
        unsigned age = pair ? 1U : oldest;
        unsigned at = (w->cls_next + 5U - 1U - age) % 5U;
        w->edge_x_mm[w->side] = (w->cls_face_x_mm[at] + w->cls_x_mm[at]) / 2;
        w->edge_cm[w->side] = w->cls_face_cm[at];
        w->resolved |= 1U << w->side;
    }
}
void width_sweep_step_locked(WidthSweep *w, RobotState *s, uint32_t now, MotionRequest *out)
{
    MotionRequest previous = *out;
    odometry(w, s);
    uint32_t elapsed = now - w->started_ms;
    s->scan_elapsed_ms = elapsed > 65535U ? 65535U : (uint16_t)elapsed;
    if (s->encoder_valid) w->encoder_bad_ms = 0;
    else if (!w->encoder_bad_ms) w->encoder_bad_ms = now ? now : 1U;
    unsigned fault = health(w, s, now);
    if (fault)
    {
        finish(w, s, now, fault, out);
        return;
    }
    switch (w->phase)
    {
    case SWEEP_IDLE:
        begin_side(w, s, now, out);
        return;
    case SWEEP_TURN_OUT:
        if (!primitive_done(w, s)) break;
        emit(w, out, MOTION_STOP, 0, 0);
        enter(w, s, SWEEP_SETTLE, now);
        return;
    case SWEEP_SETTLE:
        if ((uint32_t)(now - w->phase_ms) < SWEEP_HEAD_SETTLE_MS || !s->motor_stopped) break;
        w->reverse_left_mm = s->left_distance_mm;
        w->reverse_right_mm = s->right_distance_mm;
        w->seen_face = 0;
        w->history = 0;
        w->face_count = 0;
        w->face_q_next = 0;
        w->cls_next = 0;
        w->ping_sequence = s->sweep_ping_seq;
        s->sweep_sampling = 1;
        emit(w, out, MOTION_SPEED, -SWEEP_REVERSE_DCMS, 0);
        enter(w, s, SWEEP_REVERSE, now);
        return;
    case SWEEP_REVERSE:
    {
        if (s->sweep_ping_seq != w->ping_sequence)
        {
            w->ping_sequence = s->sweep_ping_seq;
            ping(w, s, s->sweep_ping_cm);
        }
        int32_t reversed = -((s->left_distance_mm - w->reverse_left_mm) +
                             (s->right_distance_mm - w->reverse_right_mm)) / 2;
        if (!(w->resolved & (1U << w->side)) && reversed < SWEEP_MAX_REVERSE_MM) break;
        s->sweep_sampling = 0;
        emit(w, out, MOTION_STOP, 0, 0);
        enter(w, s, SWEEP_STOPPING, now);
        return;
    }
    case SWEEP_STOPPING:
        if (!s->motor_stopped) break;
        w->reversed_mm = -((s->left_distance_mm - w->reverse_left_mm) +
                           (s->right_distance_mm - w->reverse_right_mm)) / 2;
        /* Retrace slightly short: wheel coast/overshoot then errs away from the face. */
        if (w->reversed_mm > SWEEP_RETURN_SHORT_MM + 2)
        {
            emit(w, out, MOTION_DISTANCE, w->reversed_mm - SWEEP_RETURN_SHORT_MM, SWEEP_MOVE_DCMS);
            enter(w, s, SWEEP_RETURN, now);
            return;
        }
        /* fall through: nothing to retrace */
        /* fallthrough */
    case SWEEP_RETURN:
        if (w->phase == SWEEP_RETURN && !primitive_done(w, s)) break;
        {
            int32_t back = -heading_ddeg(w->dsum_mm); /* planner (encoder) convention */
            if (back >= 5 || back <= -5)
            {
                emit(w, out, MOTION_TURN, back, SWEEP_TURN_DCMS);
                enter(w, s, SWEEP_TURN_BACK, now);
                return;
            }
        }
        /* fallthrough */
    case SWEEP_TURN_BACK:
        if (w->phase == SWEEP_TURN_BACK && !primitive_done(w, s)) break;
        if (!w->side)
        {
            w->side = 1;
            begin_side(w, s, now, out);
            return;
        }
        s->sweep_head_deg = 90;
        emit(w, out, MOTION_STOP, 0, 0);
        enter(w, s, SWEEP_FINISH, now);
        return;
    case SWEEP_FINISH:
        if ((uint32_t)(now - w->phase_ms) < 200U || !s->motor_stopped) break;
        finish(w, s, now, SWEEP_OK, out);
        return;
    default:
        finish(w, s, now, SWEEP_ABORT_MOTION, out);
        return;
    }
    hold(w, out, &previous);
}
bool width_sweep_motion_permitted_locked(const RobotState *s, uint32_t now, int left, int right)
{
    return s->sweep_active && s->diagnostic_scan && s->control_epoch == s->sweep_epoch &&
        !s->manual_override && !s->is_running && !s->manual_local_stop_held &&
        s->wifi_connected && s->mqtt_connected && s->encoder_valid && s->encoder_calibrated &&
        s->ultrasonic_enabled && s->servo_pwm_status <= 1U && !s->imu_calibrating &&
        robot_sample_age_ms(now, s->navigation_timestamp_ms) <= 100U &&
        abs(left) <= SWEEP_MOVE_DCMS && abs(right) <= SWEEP_MOVE_DCMS;
}
#if ROBOT_WIDTH_SWEEP
static WidthSweep sweep;
bool robot_width_sweep_navigation_locked(RobotState *s, uint32_t now, MotionRequest *out)
{
    if (s->sweep_active)
    {
        width_sweep_step_locked(&sweep, s, now, out);
        return true;
    }
    if (!s->diagnostic_scan || s->servo_hold_active || s->scan_request_sequence == sweep.request_sequence)
        return false;
    if (!width_sweep_start_locked(&sweep, s, now)) return false;
    width_sweep_step_locked(&sweep, s, now, out);
    return true;
}
#endif
