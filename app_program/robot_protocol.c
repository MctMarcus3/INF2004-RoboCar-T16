#include "robot_protocol.h"
#include "buddy4_data.h"
#include "manual_test.h"
#include "robot_readiness.h"
#include "robot_time.h"
#include "body_scan.h"
#include <string.h>
bool robot_command_decode(const uint8_t *p, size_t size, RobotCommand *out)
{
    if (!p || !out || !size || size > 2)
    {
        return false;
    }
    unsigned value = p[0] | (size == 2 ? (unsigned)p[1] << 8U : 0U);
    unsigned kind = value & 3U;
    bool scan_config = kind == 0 && size == 2 && (value & 15U) == 12U;
    if ((kind == 0 && !(scan_config ? (value >> 12U) == 0 && (value >> 5U) <= 118U
                                               : size == 1 && value <= 8U && !(value & 3U))) ||
        (kind == 1 && (size != 2 || (value >> 2U) > 9900U)) ||
        (kind == 2 && (size != 2 || (value >> 11U) || ((value >> 2U) & 63U) >= 39U ||
                       ((value >> 8U) & 7U) > ACT_STOP)) ||
        kind == 3)
    {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->kind = kind;
    if (kind == 0)
    {
        out->code = scan_config ? 3U : value >> 2U;
        if (scan_config) {
            out->auto_scan_enabled = (value >> 4U) & 1U;
            out->auto_scan_period_offset = value >> 5U;
        }
    }
    if (kind == 1)
    {
        out->period_offset = value >> 2U;
    }
    if (kind == 2)
    {
        out->code = (value >> 2U) & 63U;
        out->action = (value >> 8U) & 7U;
    }
    return true;
}
/* This API never starts/stops/drives the robot. Caller holds the RobotState
 * mutex for mapping changes shared with the navigation task. */
void robot_command_apply(const RobotCommand *command, RobotState *state)
{
    (void)state;
    if (command && command->kind == 2)
    {
        robot_actions_set_mapping(robot_barcode_char(command->code), (RobotAction)command->action);
    }
}
static void put(uint8_t *out, unsigned *offset, uint32_t value, unsigned bits)
{
    for (unsigned i = 0; i < bits; ++i, ++*offset)
    {
        if (value & (UINT32_C(1) << i))
        {
            out[*offset / 8U] |= (uint8_t)(1U << (*offset % 8U));
        }
    }
}
bool robot_telemetry_encode(const RobotState *s, uint8_t faults, uint16_t seq,
                            uint8_t out[ROBOT_TELEMETRY_BYTES])
{
    if (!s || !out || (faults & (uint8_t)~FAULT_ALL) || s->current_action > ACT_STOP ||
        (s->last_barcode >= 39U && s->last_barcode != ROBOT_BARCODE_NONE) ||
        s->front_distance_cm > 400U || s->left_speed_dcms < -1000 || s->left_speed_dcms > 1000 ||
        s->right_speed_dcms < -1000 || s->right_speed_dcms > 1000 || s->left_target_dcms < -1000 ||
        s->left_target_dcms > 1000 || s->right_target_dcms < -1000 || s->right_target_dcms > 1000 ||
        s->left_pwm < -100 || s->left_pwm > 100 || s->right_pwm < -100 || s->right_pwm > 100)
    {
        return false;
    }
    memset(out, 0, ROBOT_TELEMETRY_BYTES);
    unsigned at = 0;
#define PUT(value, bits) put(out, &at, (uint32_t)(value), bits)
    PUT(seq, 16);
    PUT(s->current_action, 3);
    PUT(s->is_running, 1);
    PUT(s->manual_override, 1);
    PUT(s->obstacle_detected, 1);
    PUT(s->line_left, 1);
    PUT(s->line_right, 1);
    PUT(s->last_barcode, 6);
    PUT(s->encoder_calibrated, 1);
    PUT(s->encoder_valid, 1);
    PUT(s->left_speed_dcms + 1000, 11);
    PUT(s->right_speed_dcms + 1000, 11);
    PUT(s->left_target_dcms + 1000, 11);
    PUT(s->right_target_dcms + 1000, 11);
    PUT(s->left_pwm + 100, 8);
    PUT(s->right_pwm + 100, 8);
    PUT(s->front_distance_cm, 9);
    PUT(faults, 5);
    PUT(s->left_encoder_count, 32);
    PUT(s->right_encoder_count, 32);
    PUT(s->left_encoder_invalid, 16);
    PUT(s->right_encoder_invalid, 16);
#undef PUT
    return at == 202U;
}

static uint16_t age_ms(uint32_t now, uint32_t stamp)
{
    uint32_t age = robot_sample_age_ms(now, stamp);
    return stamp == 0 || age > 65534U ? UINT16_MAX : (uint16_t)age;
}
static unsigned profile_distance(const uint8_t *packed, unsigned index)
{
    unsigned value = 0, start = index * 9U;
    for (unsigned bit = 0; bit < 9U; ++bit)
    {
        unsigned at = start + bit;
        value |= ((unsigned)(packed[at / 8U] >> (at % 8U)) & 1U) << bit;
    }
    return value;
}
bool robot_full_encode(const RobotState *s, const buddy4_snapshot_t *imu, uint8_t faults,
                       uint32_t session, uint16_t sequence, uint32_t uptime, uint16_t period,
                       uint8_t out[ROBOT_FULL_BYTES])
{
    uint8_t legacy[ROBOT_TELEMETRY_BYTES];
    if (!s || !imu || !out || period < 100U || period > 10000U ||
        !robot_telemetry_encode(s, faults, sequence, legacy) ||
        s->nav_state > (ROBOT_BODY_SCAN ? NAV_BODY_SCAN : ROBOT_LINE_FOLLOW_TEST ? 14U : ROBOT_MQTT_MANUAL_TEST ? MANUAL_DRIVING : 8U) || s->line_state > 5U ||
        s->scan_angle_deg > 180U || s->closest_distance_cm > 400U || s->closest_angle_deg > 180U ||
        s->apparent_width_cm > 800U || s->left_clearance_cm > 400U ||
        s->right_clearance_cm > 400U || s->scan_valid_rays > 13U || imu->pitch_cd < -9000 ||
        imu->pitch_cd > 9000 || imu->roll_cd < -18000 || imu->roll_cd > 18000 ||
        imu->heading_cd > 35999U || imu->turn_ddps < -7200 || imu->turn_ddps > 7200 ||
        (imu->state & 3U) > 2U || imu->current_height_mm < -1000 || imu->current_height_mm > 1000 ||
        imu->last_height_mm > 1000U || imu->maximum_height_mm > 1000U ||
        s->auto_scan_period_offset > 118U || s->scan_progress > 18U ||
        s->servo_pwm_status > 5U || s->servo_pulse_us > 2500U ||
        s->imu_calibration_status > 5U || s->imu_calibration_progress > 200U ||
        s->imu_calibration_bias_x < -153 || s->imu_calibration_bias_x > 153 ||
        s->imu_calibration_bias_y < -153 || s->imu_calibration_bias_y > 153 ||
        s->imu_calibration_bias_z < -153 || s->imu_calibration_bias_z > 153 ||
        s->manual_result > 11U || s->wifi_phase > WIFI_PHASE_FAILED ||
        s->fine_start_offset > 101U || (s->fine_distances[5] & 0xe0U))
    {
        return false;
    }
    for (unsigned i = 0; i < 13U; ++i)
    {
        if (profile_distance(s->scan_distances, i) > 401U)
        {
            return false;
        }
    }
    for (unsigned i = 0; i < 5U; ++i)
        if (profile_distance(s->fine_distances, i) > 401U ||
            (!s->fine_start_offset && profile_distance(s->fine_distances, i))) return false;
    memset(out, 0, ROBOT_FULL_BYTES);
    unsigned at = 0;
#define PUT(value, bits) put(out, &at, (uint32_t)(value), bits)
    PUT(ROBOT_WIRE_VERSION, 2);
    PUT(0, 1);
    PUT(session, 32);
    PUT(sequence, 16);
    PUT(uptime, 32);
    PUT(period - 100U, 14);
    PUT(s->current_action, 3);
    PUT(s->is_running, 1);
    PUT(s->nav_state, 4);
    PUT(s->line_state, 3);
    PUT(s->safety_stop, 1);
    PUT(s->motor_stopped, 1);
    PUT(s->motion_busy, 1);
    PUT(s->motion_failed, 1);
    PUT(s->line_left, 1);
    PUT(s->line_right, 1);
    PUT(s->last_barcode, 6);
    PUT(s->encoder_calibrated, 1);
    PUT(s->encoder_valid, 1);
    PUT(s->left_speed_dcms + 1000, 11);
    PUT(s->right_speed_dcms + 1000, 11);
    PUT(s->left_target_dcms + 1000, 11);
    PUT(s->right_target_dcms + 1000, 11);
    PUT(s->front_distance_cm, 9);
    PUT(s->range_valid, 1);
    PUT(age_ms(uptime, s->range_timestamp_ms), 16);
    PUT(faults, 5);
    PUT(s->left_encoder_count, 32);
    PUT(s->right_encoder_count, 32);
    PUT(s->left_encoder_invalid, 16);
    PUT(s->right_encoder_invalid, 16);
    PUT(s->left_distance_mm, 32);
    PUT(s->right_distance_mm, 32);
    PUT(imu->flags, 8);
    PUT(imu->pitch_cd + 9000, 15);
    PUT(imu->roll_cd + 18000, 16);
    PUT(imu->heading_cd, 16);
    PUT(imu->turn_ddps + 7200, 14);
    PUT(imu->state & 3U, 2);
    PUT((imu->state >> 2U) & 7U, 3);
    PUT(imu->current_height_mm + 1000, 11);
    PUT(imu->last_height_mm, 10);
    PUT(imu->maximum_height_mm, 10);
    PUT(imu->sequence ? age_ms(uptime, (uint32_t)(imu->timestamp_us / 1000U)) : UINT16_MAX, 16);
    PUT(s->profile_ready, 1);
    PUT(s->profile_valid, 1);
    PUT(s->width_valid, 1);
    PUT(s->scan_phase, 2);
    PUT(s->scan_angle_deg, 8);
    PUT(s->closest_distance_cm, 9);
    PUT(s->closest_angle_deg, 8);
    PUT(s->apparent_width_cm, 10);
    PUT(s->left_clearance_cm, 9);
    PUT(s->right_clearance_cm, 9);
    PUT(s->profile_sequence, 16);
    PUT(imu->completed_humps, 32);
    PUT(imu->impact_count, 32);
    PUT(profile_distance(s->scan_distances, 0U), 9);
    PUT(profile_distance(s->scan_distances, 1U), 9);
    PUT(profile_distance(s->scan_distances, 2U), 9);
    PUT(profile_distance(s->scan_distances, 3U), 9);
    PUT(profile_distance(s->scan_distances, 4U), 9);
    PUT(profile_distance(s->scan_distances, 5U), 9);
    PUT(profile_distance(s->scan_distances, 6U), 9);
    PUT(profile_distance(s->scan_distances, 7U), 9);
    PUT(profile_distance(s->scan_distances, 8U), 9);
    PUT(profile_distance(s->scan_distances, 9U), 9);
    PUT(profile_distance(s->scan_distances, 10U), 9);
    PUT(profile_distance(s->scan_distances, 11U), 9);
    PUT(profile_distance(s->scan_distances, 12U), 9);
    PUT(s->ultrasonic_enabled, 1);
    PUT(age_ms(uptime, s->profile_timestamp_ms), 16);
    PUT(age_ms(uptime, s->line_timestamp_ms), 16);
    PUT(age_ms(uptime, s->motion_timestamp_ms), 16);
    PUT(s->barcode_dropped_edges, 32);
    PUT(imu->height_valid, 1);
    PUT(imu->height_source, 1);
    PUT(ROBOT_MQTT_MANUAL_TEST ? 1U : 0U, 1);
    PUT(robot_start_blockers(s, imu, uptime), 14);
    PUT(s->diagnostic_scan, 1);
    PUT(s->scan_status, 3);
    PUT(s->scan_valid_rays, 4);
    PUT(s->apparent_width_available, 1);
    PUT(ROBOT_FEATURE_REVISION, 2); /* scan/fine 401 = repeated no-return evidence */
    PUT(s->auto_scan_enabled, 1);
    PUT(s->auto_scan_period_offset, 7);
    PUT(s->auto_scan_state, 3);
    PUT(s->scan_duration_ms, 16);
    PUT(s->scan_elapsed_ms, 16);
    PUT(s->scan_progress, 5);
    PUT(s->servo_pwm_status, 3);
    PUT(s->servo_pulse_us, 12);
    PUT(s->imu_calibration_status, 3);
    PUT(s->imu_calibration_progress, 8);
    PUT(s->imu_calibration_retained, 1);
    PUT(s->imu_calibration_sequence, 16);
    PUT(s->imu_calibration_reason, 3);
    PUT(s->imu_calibration_bias_x + 153, 9);
    PUT(s->imu_calibration_bias_y + 153, 9);
    PUT(s->imu_calibration_bias_z + 153, 9);
    PUT(s->manual_result_valid, 1);
    PUT(s->manual_result, 4);
    PUT(s->manual_result_sequence, 16);
    PUT(s->wifi_connected, 1);
    PUT(s->mqtt_connected, 1);
    PUT(s->wifi_phase, 3);
    PUT(s->ip_addr, 32);
    PUT(s->scan_pwm_fault, 1);
    PUT(s->scan_targeted, 1);
    PUT(s->fine_start_offset, 7);
    for (unsigned i = 0; i < 5U; ++i) PUT(profile_distance(s->fine_distances, i), 9);
#undef PUT
    return at == ROBOT_FULL_BITS;
}
void robot_heartbeat_encode(uint32_t session, uint16_t sequence, uint32_t uptime, bool online,
                            uint8_t out[ROBOT_HEARTBEAT_BYTES])
{
    unsigned at = 0;
    memset(out, 0, ROBOT_HEARTBEAT_BYTES);
    put(out, &at, ROBOT_WIRE_VERSION, 2);
    put(out, &at, 0, 1);
    put(out, &at, online, 1);
    put(out, &at, session, 32);
    put(out, &at, sequence, 16);
    put(out, &at, uptime, 32);
}
