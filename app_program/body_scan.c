#include "body_scan.h"
#if ROBOT_BODY_SCAN
#include "robot_readiness.h"
#include "robot_time.h"
#include <stdlib.h>
#include <string.h>
const uint16_t body_scan_profile[9] = {ROBOT_BODY_SCAN, BODY_SPAN_DDEG, BODY_STEP_DDEG,
    BODY_SPEED_DCMS, BODY_PWM_PERCENT, ROBOT_TRACK_WIDTH_MM, BODY_LIMIT_MS / 1000U, BODY_START_KP,
    1U}; /* coupled differential-yaw stop, rather than separate wheel stops */
_Static_assert(BODY_RAYS <= 31 && BODY_RAYS >= 5, "Body index must fit five bits");
static struct
{
    int32_t left_origin, right_origin, progress_left, progress_right;
    int32_t leg_left, leg_right;
    uint32_t started_ms, move_ms, progress_ms, settled_ms, healthy_ms, epoch;
    uint16_t heading_origin, heading, request_sequence;
    int16_t target, capture_left, capture_right;
    int8_t turn_direction;
    bool turn_needed;
    bool captured;
} body;
static int arc_mm(int ddeg)
{
    int magnitude = (int)(((int64_t)355 * ROBOT_TRACK_WIDTH_MM * abs(ddeg) + 203400) / 406800);
    return ddeg < 0 ? -magnitude : magnitude;
}
static int64_t left_mm(const RobotState *s) { return (int64_t)s->left_distance_mm - body.left_origin; }
static int64_t right_mm(const RobotState *s) { return (int64_t)s->right_distance_mm - body.right_origin; }
static bool imu_healthy(const buddy4_snapshot_t *imu, uint32_t now)
{
    return (imu->flags & IMU_VALID) && (imu->flags & IMU_CALIBRATED) &&
        !(imu->state & (1U << 5)) && imu->heading_cd <= 35999U &&
        robot_sample_age_ms(now, (uint32_t)(imu->timestamp_us / 1000U)) <= 100U;
}
bool robot_body_scan_active(const RobotState *s)
{
    return s->body_scan_phase >= BODY_MOVE && s->body_scan_phase <= BODY_RETURN;
}
unsigned robot_body_scan_blockers(const RobotState *s, const buddy4_snapshot_t *imu, uint32_t now)
{
    unsigned blocked = 0;
    if (!s->application_ready) blocked |= BLOCK_APPLICATION;
    if (!s->wifi_connected || !s->mqtt_connected) blocked |= BLOCK_NETWORK;
    if (!imu_healthy(imu, now) || s->imu_calibrating) blocked |= BLOCK_IMU;
    if (imu->state & (1U << 5)) blocked |= BLOCK_IMPACT;
    if (!s->encoder_valid || !s->encoder_calibrated) blocked |= BLOCK_ENCODER;
    if (!s->ultrasonic_enabled || s->servo_pwm_status != 1U || s->scan_angle_deg != 90U)
        blocked |= BLOCK_SONAR_GATE;
    if (!s->range_valid || robot_sample_age_ms(now, s->range_timestamp_ms) > 300U)
        blocked |= BLOCK_RANGE;
    if (s->range_valid && s->front_distance_cm < 40U) blocked |= BLOCK_CLEARANCE;
    if (!s->motor_stopped || s->motion_busy || s->is_running) blocked |= BLOCK_MOVING;
    if (robot_sample_age_ms(now, s->motion_timestamp_ms) > 100U ||
        robot_sample_age_ms(now, s->navigation_timestamp_ms) > 100U) blocked |= BLOCK_CONTROL;
    if (s->motion_failed || s->body_scan_phase != BODY_WAIT) blocked |= BLOCK_MOTION;
    if (s->diagnostic_scan || s->servo_hold_active || s->auto_scan_enabled || s->manual_override)
        blocked |= BLOCK_SCAN;
    return blocked;
}
static void target(RobotState *s, int ddeg, uint32_t now, bool returning)
{
    body.target = (int16_t)ddeg;
    int64_t error = 2 * arc_mm(ddeg) - (right_mm(s) - left_mm(s));
    body.turn_direction = error < 0 ? -1 : 1;
    body.turn_needed = llabs(error) > 2;
    body.leg_left = s->left_distance_mm;
    body.leg_right = s->right_distance_mm;
    body.move_ms = body.progress_ms = now;
    body.progress_left = s->left_distance_mm;
    body.progress_right = s->right_distance_mm;
    body.settled_ms = 0;
    body.captured = false;
    s->body_scan_phase = returning ? BODY_RETURN : BODY_MOVE;
    s->range_valid = s->front_distance_cm = 0;
}
bool robot_body_scan_start_locked(RobotState *s, const buddy4_snapshot_t *imu, uint32_t now)
{
    if (robot_body_scan_blockers(s, imu, now)) return false;
    memset(&body, 0, sizeof(body));
    body.left_origin = s->left_distance_mm;
    body.right_origin = s->right_distance_mm;
    body.heading_origin = body.heading = imu->heading_cd;
    body.started_ms = body.healthy_ms = now;
    body.epoch = ++s->control_epoch;
    s->body_scan_run = 1; /* one local run per boot */
    s->body_scan_elapsed_ms = 0;
    s->body_scan_index = s->body_scan_reason = 0;
    s->nav_state = NAV_BODY_SCAN;
    s->is_running = 1;
    s->safety_stop = s->manual_override = 0;
    s->current_action = ACT_STOP;
    s->profile_ready = s->profile_valid = s->width_valid = s->apparent_width_available = 0;
    s->left_clearance_cm = s->right_clearance_cm = 0;
    target(s, -BODY_SPAN_DDEG, now, false);
    return true;
}
void robot_body_scan_stop_locked(RobotState *s, unsigned reason)
{
    if (robot_body_scan_active(s))
    {
        ++s->control_epoch;
        s->body_scan_phase = BODY_ABORTED;
        s->body_scan_reason = reason;
    }
    s->is_running = s->manual_override = 0;
    s->safety_stop = 1;
    s->current_action = ACT_STOP;
    s->nav_state = NAV_BODY_SCAN;
}
static unsigned fault(const RobotState *s, uint32_t now)
{
    if (!s->is_running || s->safety_stop || s->control_epoch != body.epoch ||
        s->manual_override || s->diagnostic_scan || s->servo_hold_active || s->auto_scan_enabled)
        return BODY_REVOKED;
    if (!s->application_ready || robot_sample_age_ms(now, s->motion_timestamp_ms) > 100U ||
        robot_sample_age_ms(now, s->navigation_timestamp_ms) > 100U ||
        robot_sample_age_ms(now, body.healthy_ms) > 100U) return BODY_CONTROL;
    if (!s->wifi_connected || !s->mqtt_connected) return BODY_LINK;
    if (!s->encoder_valid || !s->encoder_calibrated) return BODY_ENCODER;
    if (s->motion_failed) return BODY_STALL;
    if (!s->ultrasonic_enabled || s->servo_pwm_status != 1U || s->scan_angle_deg != 90U)
        return BODY_SERVO;
    if (s->imu_calibrating) return BODY_IMU;
    if ((uint32_t)(now - body.started_ms) >= BODY_LIMIT_MS) return BODY_TIMEOUT;
    int64_t dl = left_mm(s), dr = right_mm(s), bound = arc_mm(BODY_SPAN_DDEG) + 12;
    if (llabs(dl) > bound || llabs(dr) > bound || llabs(dl + dr) > 30) return BODY_TRANSLATION;
    return BODY_OK;
}
bool robot_body_scan_motion_permitted(const RobotState *s, uint32_t now)
{
    return (s->body_scan_phase == BODY_MOVE || s->body_scan_phase == BODY_RETURN) && !fault(s, now);
}
void robot_body_scan_step_locked(RobotState *s, const buddy4_snapshot_t *imu,
                                 uint32_t now, MotionRequest *r)
{
    memset(r, 0, sizeof(*r));
    r->sequence = ++body.request_sequence;
    s->nav_state = NAV_BODY_SCAN;
    if (!robot_body_scan_active(s)) return;
    uint32_t elapsed = now - body.started_ms;
    s->body_scan_elapsed_ms = elapsed > BODY_LIMIT_MS ? BODY_LIMIT_MS : elapsed;
    if (!imu_healthy(imu, now)) { robot_body_scan_stop_locked(s, BODY_IMU); return; }
    body.heading = imu->heading_cd;
    body.healthy_ms = now;
    unsigned reason = fault(s, now);
    int dh = (int)body.heading - body.heading_origin;
    if (dh > 18000) dh -= 36000;
    if (dh < -18000) dh += 36000;
    /* Secondary bound only: magnetic heading is not the calibrated yaw source. */
    if (!reason && abs(dh) > BODY_SPAN_DDEG * 10 + 2000) reason = BODY_IMU;
    if (reason) { robot_body_scan_stop_locked(s, reason); return; }
    if (s->body_scan_phase == BODY_MOVE || s->body_scan_phase == BODY_RETURN)
    {
        int64_t differential_error = 2 * arc_mm(body.target) - (right_mm(s) - left_mm(s));
        if (body.turn_direction * differential_error <= 2)
        {
            /* Both motors stay engaged until the encoder yaw target is
             * reached. A fast wheel must not stop early and leave the other
             * wheel trying to pivot the loaded chassis alone. Reject a dead
             * wheel or a heavily unbalanced leg rather than accepting a
             * one-wheel pivot as a completed differential turn. */
            int64_t dl = -body.turn_direction * ((int64_t)s->left_distance_mm - body.leg_left);
            int64_t dr = body.turn_direction * ((int64_t)s->right_distance_mm - body.leg_right);
            if (body.turn_needed && (dl < 1 || dr < 1 || 2 * llabs(dl - dr) > dl + dr + 2))
            { robot_body_scan_stop_locked(s, BODY_STALL); return; }
            s->body_scan_phase = BODY_SETTLE;
            body.settled_ms = 0;
            return;
        }
        if (llabs((int64_t)s->left_distance_mm - body.progress_left) +
            llabs((int64_t)s->right_distance_mm - body.progress_right) >= 2)
        {
            body.progress_ms = now;
            body.progress_left = s->left_distance_mm;
            body.progress_right = s->right_distance_mm;
        }
        if ((uint32_t)(now - body.move_ms) >= 8000U || (uint32_t)(now - body.progress_ms) >= 1500U)
        { robot_body_scan_stop_locked(s, BODY_TIMEOUT); return; }
        /* Heading targets remain relative to the initial encoder pose, so
         * overshoot does not silently accumulate as a new target origin. */
        r->mode = MOTION_SPEED;
        r->left_dcms = -body.turn_direction * BODY_SPEED_DCMS;
        r->right_dcms = body.turn_direction * BODY_SPEED_DCMS;
    }
    else if (s->body_scan_phase == BODY_SETTLE)
    {
        if (!s->motor_stopped || s->motion_busy || s->left_pwm || s->right_pwm)
            body.settled_ms = 0;
        else if (!body.settled_ms) body.settled_ms = now;
        else if ((uint32_t)(now - body.settled_ms) >= 500U)
        {
            if (s->body_scan_index == BODY_RAYS)
            {
                s->body_scan_phase = BODY_DONE;
                ++s->control_epoch;
                s->is_running = 0;
                s->safety_stop = 1;
            }
            else s->body_scan_phase = BODY_ACQUIRE;
        }
    }
}
bool robot_body_scan_capture_locked(RobotState *s, uint32_t now, uint32_t *epoch)
{
    if (s->body_scan_phase != BODY_ACQUIRE || fault(s, now) ||
        !s->motor_stopped || s->motion_busy || s->left_pwm || s->right_pwm) return false;
    if (!body.captured)
    {
        body.capture_left = (int16_t)left_mm(s);
        body.capture_right = (int16_t)right_mm(s);
        body.captured = true;
    }
    *epoch = body.epoch;
    return true;
}
bool robot_body_scan_submit_locked(RobotState *s, uint32_t now, uint32_t epoch,
                                   unsigned cm, unsigned valid, unsigned attempts, BodyScanRay *ray)
{
    uint32_t current;
    if (epoch != body.epoch || !robot_body_scan_capture_locked(s, now, &current)) return false;
    if (llabs(left_mm(s) - body.capture_left) > 2 || llabs(right_mm(s) - body.capture_right) > 2)
    { robot_body_scan_stop_locked(s, BODY_TRANSLATION); return false; }
    if (cm > 401U || valid > 3U || !attempts || attempts > 5U ||
        (cm >= 1U && cm <= 400U && valid != 3U) || (cm == 401U && (valid || attempts != 5U)))
    { robot_body_scan_stop_locked(s, BODY_SENSOR); return false; }
    *ray = (BodyScanRay){s->body_scan_run, body.heading, (uint16_t)cm, body.target,
        (int16_t)left_mm(s), (int16_t)right_mm(s), s->body_scan_index, (uint8_t)valid, (uint8_t)attempts};
    s->body_scan_phase = BODY_LOG; /* no movement until the ray is queued */
    return true;
}
void robot_body_scan_logged_locked(RobotState *s, uint32_t now, uint32_t epoch,
                                   unsigned cm, bool logged)
{
    if (s->body_scan_phase != BODY_LOG || epoch != body.epoch || fault(s, now)) return;
    if (!logged) { robot_body_scan_stop_locked(s, BODY_LOG_LOSS); return; }
    if (!cm || cm < 30U) { robot_body_scan_stop_locked(s, cm ? BODY_TOO_CLOSE : BODY_SENSOR); return; }
    ++s->body_scan_index;
    if (s->body_scan_index < BODY_RAYS)
        target(s, -BODY_SPAN_DDEG + s->body_scan_index * BODY_STEP_DDEG, now, false);
    else target(s, 0, now, true);
}
#endif
