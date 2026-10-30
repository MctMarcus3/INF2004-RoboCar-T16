#include "imu_monitor.h"
#include "fixed_math.h"
#include <stddef.h>
#include <string.h>
#include <stdlib.h>

static int heading_difference(int current, int previous) {
    int delta = current - previous;
    if (delta > 18000) delta -= 36000;
    if (delta < -18000) delta += 36000;
    return delta;
}
static void reset_hump(imu_monitor_t *m) {
    m->hump_sequence_active = m->hump_descent_seen = 0;
    m->hump_elapsed_us = m->hump_level_wait_us = 0;
    m->vertical_velocity_um_s = 0;
    m->current_hump_height_um = 0;
    m->peak_hump_height_um = 0;
    m->height_valid = 0;
}
void imu_monitor_abort_hump(imu_monitor_t *m, hump_result_reason_t reason) {
    if (!m || !m->hump_sequence_active) return;
    m->hump_result.kind = HUMP_RESULT_INCOMPLETE;
    m->hump_result.reason = reason;
    m->hump_result.sequence++;
    if (m->hump_result.incomplete_count != UINT32_MAX) m->hump_result.incomplete_count++;
    m->hump_completed = 0;
    reset_hump(m);
}
const char *imu_hump_reason_name(unsigned reason) {
    switch (reason) {
    case HUMP_REASON_LEVEL: return "returned to level without descent";
    case HUMP_REASON_TIMEOUT: return "timed out";
    case HUMP_REASON_LIMIT: return "integration limit exceeded";
    case HUMP_REASON_RESTART: return "new climb before completion";
    case HUMP_REASON_SENSOR_GAP: return "sensor read failure or stale data";
    default: return "none";
    }
}
static void update_hump(imu_monitor_t *m, const imu_monitor_config_t *c, uint32_t dt, const imu_sample_t *sample) {
    imu_hump_state_t old = m->hump_state, next = old;
    m->hump_completed = 0;
    if (m->pitch_cd >= (int)c->climb_pitch_cd) next = IMU_HUMP_CLIMBING;
    else if (m->pitch_cd <= -(int)c->descend_pitch_cd) next = IMU_HUMP_DESCENDING;
    else if (abs(m->pitch_cd) <= (int)c->level_pitch_cd) next = IMU_HUMP_IDLE;
    m->hump_state = next;
    if (next == IMU_HUMP_CLIMBING && old != IMU_HUMP_CLIMBING) {
        imu_monitor_abort_hump(m, HUMP_REASON_RESTART);
        reset_hump(m);
        m->hump_sequence_active = 1;
        if (c->use_encoder_height)
            hump_height_begin(&m->distance_height,&sample->odometry,sample->timestamp_us,m->pitch_cd);
        m->previous_vertical_acceleration_mg = m->vertical_acceleration_mg;
    }
    if (next == IMU_HUMP_DESCENDING && m->hump_sequence_active) {
        m->hump_descent_seen = 1;
        m->hump_level_wait_us = 0;
    }
    if (!m->hump_sequence_active) {
        m->vertical_velocity_um_s = m->current_hump_height_um = m->peak_hump_height_um = 0;
        return;
    }
    uint32_t elapsed = m->hump_elapsed_us + dt;
    if (elapsed >= c->maximum_hump_duration_ms * 1000U) { imu_monitor_abort_hump(m, HUMP_REASON_TIMEOUT); return; }
    m->hump_elapsed_us = elapsed;
    if (c->use_encoder_height) {
        hump_height_step(&m->distance_height,&sample->odometry,sample->timestamp_us,
                         m->pitch_cd,c->maximum_hump_height_mm);
        m->height_valid=m->distance_height.valid;
        m->current_hump_height_um=m->height_valid ? m->distance_height.height_um : 0;
        m->peak_hump_height_um=m->height_valid ? m->distance_height.peak_um : 0;
    } else {
        m->height_valid=1; /* Legacy experimental arithmetic, explicitly selected. */
    /* 1 mg = 9806.65 micrometres/s^2. Trapezoidal integration; products
     * use 64-bit working arithmetic before checking every stored bound. */
    int64_t velocity = m->vertical_velocity_um_s +
        (int64_t)(m->previous_vertical_acceleration_mg + m->vertical_acceleration_mg)
        * 980665 * dt / 200000000;
    int64_t height = m->current_hump_height_um +
        ((int64_t)m->vertical_velocity_um_s + velocity) * dt / 2000000;
    int64_t height_limit = (int64_t)c->maximum_hump_height_mm * 1000;
    if (velocity < -500000000 || velocity > 500000000 ||
        height < -height_limit || height > height_limit) { imu_monitor_abort_hump(m, HUMP_REASON_LIMIT); return; }
    m->vertical_velocity_um_s = (int32_t)velocity;
    m->current_hump_height_um = (int32_t)height;
    m->previous_vertical_acceleration_mg = m->vertical_acceleration_mg;
    if (height > (int64_t)m->peak_hump_height_um) m->peak_hump_height_um = (uint32_t)height;
    }
    if (next == IMU_HUMP_IDLE) {
        if (m->hump_descent_seen) {
            m->last_height_valid=m->height_valid;
            if (m->height_valid)
                m->last_completed_hump_height_mm = (m->peak_hump_height_um + 500U) / 1000U;
            if (m->completed_hump_count != UINT32_MAX) m->completed_hump_count++;
            m->hump_completed = 1;
            m->hump_result.kind = HUMP_RESULT_COMPLETED;
            m->hump_result.reason = HUMP_REASON_NONE;
            m->hump_result.sequence++;
            if (m->height_valid) {
                if (!m->maximum_height_valid || m->last_completed_hump_height_mm > m->maximum_hump_height_mm)
                    m->maximum_hump_height_mm = m->last_completed_hump_height_mm;
                m->maximum_height_valid=1;
            }
            reset_hump(m);
        } else {
            uint32_t wait = m->hump_level_wait_us + dt;
            if (wait >= c->hump_level_abort_ms * 1000U) imu_monitor_abort_hump(m, HUMP_REASON_LEVEL);
            else m->hump_level_wait_us = wait;
        }
    } else m->hump_level_wait_us = 0;
}
static void classify(imu_monitor_t *m, const imu_monitor_config_t *c) {
    if (m->collision_detected) m->motion_event = IMU_EVENT_SUDDEN_IMPACT;
    else if (m->hump_state == IMU_HUMP_CLIMBING) m->motion_event = IMU_EVENT_CLIMBING_HUMP;
    else if (m->hump_state == IMU_HUMP_DESCENDING) m->motion_event = IMU_EVENT_DESCENDING_HUMP;
    else if (abs(m->turn_ddps) >= (int)c->turn_threshold_ddps) m->motion_event = IMU_EVENT_TURNING;
    else if (abs(m->pitch_cd) <= (int)c->acceleration_level_pitch_cd &&
             abs(m->roll_cd) <= (int)c->acceleration_level_roll_cd &&
             abs(m->forward_acceleration_mg) >= (int)c->acceleration_threshold_mg)
        m->motion_event = IMU_EVENT_ACCELERATING;
    else if (abs(m->vertical_acceleration_mg) <= (int)c->stationary_threshold_mg)
        m->motion_event = IMU_EVENT_STATIONARY;
    else m->motion_event = IMU_EVENT_MOVING;
}
imu_monitor_config_t imu_monitor_default_config(void) {
    imu_monitor_config_t c = {0};
    c.tilt_alpha_milli = 700; c.heading_alpha_milli = 800;
    c.climb_pitch_cd = c.descend_pitch_cd = 400; c.level_pitch_cd = 200;
    c.turn_threshold_ddps = 250; c.impact_threshold_mg = 1500;
    c.acceleration_threshold_mg = 82; c.stationary_threshold_mg = 25;
    c.collision_hold_ms = 300; c.hump_level_abort_ms = 500;
    c.maximum_hump_duration_ms = 3000; c.maximum_hump_height_mm = 1000;
    c.acceleration_level_pitch_cd = 300; c.acceleration_level_roll_cd = 500;
    c.maximum_dt_us = 50000;
    return c;
}
void imu_monitor_init(imu_monitor_t *m) { if (m) memset(m, 0, sizeof(*m)); }
void imu_accel_calibration_begin(imu_accel_calibration_t *c) { if (c) memset(c, 0, sizeof(*c)); }
bool imu_accel_calibration_add(imu_accel_calibration_t *c, const imu_sample_t *s) {
    if (!c || !s || !s->valid || abs(s->ax_mg) > 4096 || abs(s->ay_mg) > 4096 ||
        abs(s->az_mg) > 4096 || c->sample_count == UINT16_MAX) return false;
    c->sum_ax += s->ax_mg; c->sum_ay += s->ay_mg; c->sum_az += s->az_mg;
    c->square_ax += (int64_t)s->ax_mg * s->ax_mg;
    c->square_ay += (int64_t)s->ay_mg * s->ay_mg;
    c->square_az += (int64_t)s->az_mg * s->az_mg;
    c->sample_count++;
    return true;
}
bool imu_accel_calibration_finish(imu_monitor_t *m, const imu_accel_calibration_t *c) {
    if (!m || !c || c->sample_count < 100) return false;
    m->accel_bias_x_mg = c->sum_ax / c->sample_count;
    m->accel_bias_y_mg = c->sum_ay / c->sample_count;
    m->accel_bias_z_mg = c->sum_az / c->sample_count - 1000;
    return true;
}
void imu_monitor_set_magnetometer_offsets(imu_monitor_t *m, int32_t x, int32_t y, int32_t z) {
    if (!m) return;
    m->mag_offset_x_mgauss = fx_clamp(x, -65536, 65535);
    m->mag_offset_y_mgauss = fx_clamp(y, -65536, 65535);
    m->mag_offset_z_mgauss = fx_clamp(z, -65536, 65535);
}
bool imu_monitor_update(imu_monitor_t *m, const imu_monitor_config_t *c, const imu_sample_t *s)
{
    if (!m || !c || !s || !s->valid || abs(s->ax_mg) > 4096 || abs(s->ay_mg) > 4096 ||
        abs(s->az_mg) > 4096 || c->tilt_alpha_milli > 1000 || c->heading_alpha_milli > 1000 ||
        c->maximum_dt_us < 100 || c->maximum_dt_us > 50000 || c->maximum_hump_height_mm > 1000 ||
        c->climb_pitch_cd > 9000 || c->descend_pitch_cd > 9000 || c->level_pitch_cd > 9000 ||
        c->acceleration_level_pitch_cd > 9000 || c->acceleration_level_roll_cd > 18000 ||
        (m->initialized && s->timestamp_us <= m->previous_timestamp_us))
    {
        return false;
    }
    int32_t ax = s->ax_mg - m->accel_bias_x_mg;
    int32_t ay = s->ay_mg - m->accel_bias_y_mg;
    int32_t az = s->az_mg - m->accel_bias_z_mg;
    if (abs(ax) > 8191 || abs(ay) > 8191 || abs(az) > 8191)
    {
        return false;
    }
    uint32_t magnitude = fx_isqrt((int64_t)ax * ax + (int64_t)ay * ay + (int64_t)az * az);
    if (magnitude < 250U)
    {
        /* A near-free-fall/noise vector does not support gravity-based tilt.
         * This is a conservative software observability gate, not a measured
         * sensor accuracy bound. Impact samples remain observable separately. */
        return false;
    }
    int32_t mx = s->mx_mgauss - m->mag_offset_x_mgauss;
    int32_t my = s->my_mgauss - m->mag_offset_y_mgauss;
    int32_t mz = s->mz_mgauss - m->mag_offset_z_mgauss;
    int32_t raw_roll = fx_atan2_cd(ay, az);
    int32_t raw_pitch = fx_atan2_cd(-ax, (int32_t)fx_isqrt((int64_t)ay * ay + (int64_t)az * az));
    int32_t roll = raw_roll, pitch = raw_pitch;
    if (m->initialized)
    {
        roll = m->roll_cd +
               (1000 - (int)c->tilt_alpha_milli) * heading_difference(raw_roll, m->roll_cd) / 1000;
        if (roll > 18000)
        {
            roll -= 36000;
        }
        if (roll < -18000)
        {
            roll += 36000;
        }
        pitch =
            (c->tilt_alpha_milli * m->pitch_cd + (1000 - (int)c->tilt_alpha_milli) * raw_pitch) /
            1000;
    }
    int32_t sr, cr, sp, cp;
    fx_sincos_q15(roll, &sr, &cr);
    fx_sincos_q15(pitch, &sp, &cp);
    int32_t hx = (int32_t)(((int64_t)mx * cp + (int64_t)mz * sp) / 32768);
    int32_t hy = (int32_t)(((int64_t)mx * sr * sp / 32768 + (int64_t)my * cr -
                            (int64_t)mz * sr * cp / 32768) /
                           32768);
    if (!hx && !hy)
    {
        return false; /* compass direction undefined */
    }
    int32_t raw_heading = fx_atan2_cd(-hy, hx);
    if (raw_heading < 0)
    {
        raw_heading += 36000;
    }
    m->roll_cd = roll;
    m->pitch_cd = pitch;
    m->acceleration_mg = magnitude;
    m->forward_acceleration_mg = ax;
    m->vertical_acceleration_mg = (int)magnitude - 1000;
    if (magnitude >= c->impact_threshold_mg)
    {
        m->collision_hold_until_us = s->timestamp_us + (uint64_t)c->collision_hold_ms * 1000;
    }
    m->collision_detected =
        m->collision_hold_until_us && s->timestamp_us < m->collision_hold_until_us;
    uint32_t previous_result = m->hump_result.sequence;
    if (!m->initialized)
    {
        m->heading_cd = raw_heading;
        m->turn_ddps = 0;
        m->previous_vertical_acceleration_mg = m->vertical_acceleration_mg;
        m->initialized = 1;
    }
    else
    {
        uint64_t actual_dt = s->timestamp_us - m->previous_timestamp_us;
        uint32_t dt = actual_dt > c->maximum_dt_us ? c->maximum_dt_us : (uint32_t)actual_dt;
        if (dt < 100)
        {
            dt = 100;
        }
        int32_t delta = heading_difference(raw_heading, m->heading_cd);
        int32_t heading =
            (int32_t)m->heading_cd + (1000 - (int)c->heading_alpha_milli) * delta / 1000;
        if (heading < 0)
        {
            heading += 36000;
        }
        if (heading >= 36000)
        {
            heading -= 36000;
        }
        /* Rate belongs to the real measurement interval. The integrator's
         * bounded dt must not make a late measurement appear to turn faster. */
        m->turn_ddps = actual_dt > UINT32_MAX
                           ? 0
                           : fx_clamp((int64_t)heading_difference(heading, m->heading_cd) * 100000 /
                                          (int64_t)actual_dt,
                                      -7200, 7200);
        m->heading_cd = heading;
        update_hump(m, c, dt, s);
    }
    classify(m, c);
    /* Retain wire event code 7 for existing consumers. The persistent result
     * and counter are authoritative if this single-sample event is missed. */
    if (m->hump_result.sequence != previous_result &&
        m->hump_result.kind == HUMP_RESULT_INCOMPLETE && !m->collision_detected)
        m->motion_event = IMU_EVENT_HUMP_INCOMPLETE;
    m->previous_timestamp_us = s->timestamp_us;
    return true;
}

const char *imu_motion_event_name(imu_motion_event_t event)
{
    switch (event)
    {
        case IMU_EVENT_STATIONARY:
            return "stationary";
        case IMU_EVENT_MOVING:
            return "moving";
        case IMU_EVENT_ACCELERATING:
            return "accelerating";
        case IMU_EVENT_TURNING:
            return "turning";
        case IMU_EVENT_CLIMBING_HUMP:
            return "climbing_hump";
        case IMU_EVENT_DESCENDING_HUMP:
            return "descending_hump";
        case IMU_EVENT_HUMP_INCOMPLETE:
            return "hump_incomplete";
        case IMU_EVENT_SUDDEN_IMPACT:
            return "sudden_impact";
        default:
            return "unknown";
    }
}

const char *imu_hump_state_name(imu_hump_state_t state)
{
    switch (state)
    {
        case IMU_HUMP_IDLE:
            return "idle";
        case IMU_HUMP_CLIMBING:
            return "climbing";
        case IMU_HUMP_DESCENDING:
            return "descending";
        default:
            return "unknown";
    }
}
