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
    m->terrain_ready = 0;
    m->terrain_entry_us = 0;
    m->terrain_rise_axis_cd = 0;
    m->terrain_rise_pitch_cd = 0;
    m->terrain_rise_axis_roll = 0;
    m->terrain_peak_abs_cd = 0;
    m->terrain_peak_travel_um = 0;
}
void imu_monitor_abort_hump(imu_monitor_t *m, hump_result_reason_t reason) {
    if (!m) return;
    if (!m->hump_sequence_active) {
        reset_hump(m);
        return;
    }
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
/* The only writer of a completed crossing's result. The caller has already
 * selected one method and validated its estimate. "Last" always describes
 * THIS crossing (0 when unavailable); the maximum changes only for a valid
 * selected result, so an invalid result preserves the previous maximum. */
static void record_completed_height(imu_monitor_t *m, bool valid, unsigned mm)
{
    m->last_height_valid = valid;
    m->last_completed_hump_height_mm = valid ? mm : 0U;
    if (valid && (!m->maximum_height_valid || mm > m->maximum_hump_height_mm)) {
        m->maximum_hump_height_mm = mm;
        m->maximum_height_valid = 1U;
    }
}
/* Zero means no qualifying sample yet; otherwise store 1 + elapsed usec.
 * This measures 50 ms from the first observation, rather than counting the
 * interval before that observation. Both uses fit the existing 16-bit field. */
static unsigned terrain_persistence(unsigned elapsed, uint32_t dt)
{
    const unsigned limit = 50001U;
    if (!elapsed) return 1U;
    return elapsed + dt < limit ? elapsed + dt : limit;
}
/* One active detector for both normal and isolated firmware. Provisional
 * gates: 50 ms entry/descent, 500 ms baseline, 1.2 s return, >=10 mm entry travel.
 * A completed result requires sustained nose-down pitch with forward travel.
 * Only completed results contribute to the saved maximum height.
 * These identify terrain excursions, not geometry-proven distinct obstacles.
 * A level crest lasting >=1.2 s before descent cancels the active event. */
static void update_encoder_hump(imu_monitor_t *m, const imu_monitor_config_t *c,
                                uint32_t dt, const imu_sample_t *s)
{
    const unsigned persistence_done = 50001U, return_us = 1200000U;
    int32_t previous_travel = m->distance_height.travel_um;
    int dp = m->pitch_cd - m->terrain_base_pitch_cd;
    int dr = heading_difference(m->roll_cd, m->terrain_base_roll_cd);
    bool near = abs(dp) <= (int)c->level_pitch_cd && abs(dr) <= (int)c->level_pitch_cd;
    /* A one-wheel hump can enter on either sign of roll even when pitch is
     * negative. Keep pitch-only entry directional: a purely nose-down slope
     * is not enough evidence to start a fresh hump. */
    bool raised = dp >= (int)c->climb_pitch_cd ||
                  abs(dr) >= (int)c->climb_pitch_cd;
    if (!m->terrain_ready && !m->hump_sequence_active) {
        /* Do not learn an arbitrary incline as a new flat surface. */
        if (abs(m->pitch_cd) <= (int)c->level_pitch_cd && abs(m->roll_cd) <= (int)c->level_pitch_cd) {
            m->hump_level_wait_us += dt;
            if (m->hump_level_wait_us >= 500000U) {
                m->terrain_base_pitch_cd = m->pitch_cd;
                m->terrain_base_roll_cd = m->roll_cd;
                m->terrain_ready = 1;
                m->hump_level_wait_us = 0;
            }
        } else m->hump_level_wait_us = 0;
        return;
    }
    if (!m->hump_sequence_active) {
        /* Hysteresis for a provisional one-wheel entry: the measured roll
         * around the halfway pose fluctuated about the 3-degree entry gate.
         * After an actual >=climb threshold observation, keep the pending
         * window while tilt remains beyond the existing level threshold.
         * Still require 50 ms and >=10 mm of valid forward encoder travel
         * before declaring CLIMBING. Tilt alone cannot confirm an event. */
        bool pending_tilt = m->terrain_entry_us != 0U &&
            (dp > (int)c->level_pitch_cd ||
             abs(dr) > (int)c->level_pitch_cd);
        if (!raised && !pending_tilt) {
            m->terrain_entry_us = 0;
            return;
        }
        if (!m->terrain_entry_us)
            hump_height_begin(&m->distance_height, &s->odometry, s->timestamp_us, dp);
        else
            hump_height_step(&m->distance_height, &s->odometry, s->timestamp_us, dp,
                             c->maximum_hump_height_mm);
        m->terrain_entry_us = terrain_persistence(m->terrain_entry_us, dt);
        if (!m->distance_height.valid) {
            m->terrain_entry_us = 0;
            m->terrain_ready = 0;
            return;
        }
        if (m->terrain_entry_us < persistence_done || m->distance_height.travel_um < 10000) return;
        m->hump_sequence_active = 1;
        m->terrain_ready = 0;
        m->terrain_entry_us = 0;
        m->hump_elapsed_us = m->hump_level_wait_us = 0;
        m->hump_descent_seen = 0;
        m->terrain_rise_pitch_cd = dp;
        /* The first qualifying pitch can precede the sideways tilt on a
         * single-wheel hump. Prefer a meaningful lateral component even
         * when pitch is temporarily larger. This is a heuristic, not a
         * measured wheel-on-crest position. Pitch-only ramps stay pitch-led. */
        m->terrain_rise_axis_roll = abs(dr) > abs(dp) ||
            (abs(dr) > 0 && abs(dr) >= (int)c->level_pitch_cd / 2 &&
             abs(dr) * 2 >= abs(dp));
        m->terrain_rise_axis_cd = m->terrain_rise_axis_roll ? dr : dp;
        m->terrain_peak_abs_cd = abs(m->terrain_rise_axis_cd);
        m->terrain_peak_travel_um = m->distance_height.travel_um;
    } else {
        hump_height_step(&m->distance_height, &s->odometry, s->timestamp_us, dp,
                         c->maximum_hump_height_mm);
    }
    if (!m->distance_height.valid) {
        imu_monitor_abort_hump(m, HUMP_REASON_SENSOR_GAP);
        return;
    }
    m->height_valid = 1;
    m->current_hump_height_um = m->distance_height.height_um;
    m->peak_hump_height_um = m->distance_height.peak_um;
    /* Keep the current peak provisional until the sequence completes. */
    uint32_t elapsed = (uint32_t)m->hump_elapsed_us + dt;
    if (m->distance_height.reverse_um >= 15000U) {
        imu_monitor_abort_hump(m, HUMP_REASON_RESTART);
        return;
    }
    if (elapsed >= c->maximum_hump_duration_ms * 1000U) {
        imu_monitor_abort_hump(m, HUMP_REASON_TIMEOUT);
        return;
    }
    m->hump_elapsed_us = elapsed;
    if (!m->hump_descent_seen) {
        int32_t forward_progress = m->distance_height.travel_um - previous_travel;
        /* Sideways tilt can develop AFTER a pitch-triggered entry. Promote
         * to the roll-based phase before committing an ambiguous pitch dip.
         * This keeps pitch-only, two-wheel climbs on their existing path. */
        if (!m->terrain_rise_axis_roll &&
            abs(dr) > 0 && abs(dr) >= (int)c->level_pitch_cd / 2 &&
            abs(dr) * 2 >= abs(dp)) {
            m->terrain_rise_axis_roll = 1;
            m->terrain_rise_axis_cd = dr;
            m->terrain_peak_abs_cd = abs(dr);
            m->terrain_peak_travel_um = m->distance_height.travel_um;
            m->terrain_entry_us = 0;
        }
        int axis_now = m->terrain_rise_axis_roll ? dr : dp;
        int axis_abs = abs(axis_now);
        /* A new peak invalidates a tentative return; a pause at constant
         * roll is not proof that the wheel has crossed the crest. Keep the
         * peak and its encoder position on the SAME selected tilt axis. */
        bool same_polarity = m->terrain_rise_axis_cd > 0 ? axis_now > 0 : axis_now < 0;
        if (same_polarity && axis_abs > (int)m->terrain_peak_abs_cd) {
            m->terrain_peak_abs_cd = (unsigned)axis_abs;
            m->terrain_peak_travel_um = m->distance_height.travel_um;
            m->terrain_entry_us = 0;
        }
        bool reversed = m->terrain_rise_axis_cd > 0 ?
            axis_now <= -(int)c->descend_pitch_cd :
            axis_now >= (int)c->descend_pitch_cd;
        /* On a one-wheel crossing, the signed roll must return close to
         * level AFTER its lateral peak (or reverse polarity) before descent
         * can be confirmed. A pitch dip while roll remains elevated is not
         * enough. The original pitch-reversal route remains for pitch-only
         * crossings, where roll never supplied a credible cue. */
        bool returned = (m->terrain_rise_axis_roll || m->terrain_rise_pitch_cd <= 0) &&
            axis_abs <= (int)(m->terrain_rise_axis_roll ? c->level_pitch_cd : c->descend_pitch_cd) &&
            (int)m->terrain_peak_abs_cd - axis_abs >= (int)c->descend_pitch_cd;
        bool moved_since_peak = m->distance_height.travel_um > m->terrain_peak_travel_um;
        if ((reversed || returned) && moved_since_peak && forward_progress >= 0) {
            /* Possible descent: sustain the cue for 50 ms and require a
             * fresh forward encoder increment when committing DESCENDING. */
            m->terrain_entry_us = terrain_persistence(m->terrain_entry_us, dt);
            if (m->terrain_entry_us >= persistence_done && forward_progress > 0) {
                m->hump_descent_seen = 1;
                m->terrain_entry_us = 0;
            }
        } else m->terrain_entry_us = 0;
    }
    /* A pause on a slope and a short level crest both preserve the same
     * baseline. A return to the reference pose must persist continuously. */
    m->hump_level_wait_us = near ? m->hump_level_wait_us + dt : 0;
    if (m->hump_level_wait_us >= return_us) {
        if (!m->hump_descent_seen) {
            imu_monitor_abort_hump(m, HUMP_REASON_LEVEL);
            return;
        }
        unsigned peak_mm = (m->peak_hump_height_um + 500U) / 1000U;
        /* A zero peak during a real crossing (as in the recorded one-wheel
         * test) is NOT evidence that the obstacle is 0 mm high. The signed
         * pitch+encoder estimate has not resolved a positive vertical rise.
         * A roll-led crossing is recorded once by observe_lateral_height()
         * from its roll estimate; this pitch integral must not touch its
         * last/maximum result. (The axis cannot change on this sample:
         * promotion clears terrain_entry_us, which blocks a same-sample
         * descent, and completion needs an earlier descent.) */
        if (!m->terrain_rise_axis_roll)
            record_completed_height(m, peak_mm > 0U, peak_mm);
        m->hump_completed = 1;
        if (m->completed_hump_count != UINT32_MAX) ++m->completed_hump_count;
        m->hump_result.kind = HUMP_RESULT_COMPLETED;
        m->hump_result.reason = HUMP_REASON_NONE;
        ++m->hump_result.sequence;
        reset_hump(m);
    }
}

/* Height for a detected one-sided (roll-led) crossing. The detector and
 * odometry integrity rules above are deliberately unchanged.
 * Simplified rigid-axle geometry: vertical side difference ~= track*sin(roll).
 * This is a provisional estimate, not a measurement of one tyre's rise when
 * the chassis pitches/flexes. No result without a configured track width. */
static unsigned roll_height_um(unsigned roll_cd, const imu_monitor_config_t *c)
{
    if (!c->roll_track_width_mm || c->roll_track_width_mm > 400U ||
        roll_cd > 4500U) return 0U;
    int32_t sine, cosine;
    fx_sincos_q15((int32_t)roll_cd, &sine, &cosine);
    (void)cosine;
    return (unsigned)(((uint64_t)c->roll_track_width_mm * 1000U *
                       (unsigned)sine + 16384U) / 32768U);
}

/* ---- KINc: the roll-led hump-height estimator ----
 * Model (an assumption, not a measurement): the car tilts as a rigid body
 * about a floor-level axis, so an IMU z above the floor reads
 * theta - (z/g)*theta''. Two cascaded causal one-pole low-pass stages with
 * tau = sqrt(z/g) each (magnitude 1/(1 + tau^2 w^2), the inverse of that
 * error) are applied to the tilt-filtered roll. The crossing's height is
 * wheel spacing x sin(peak), where peak is KINc's largest excursion from the
 * level baseline over the crossing's samples. The causal filter lags (its
 * peak arrives later than the roll peak) and its error depends on the hump's
 * shape and speed. Writes only m->kinc and the height fields. */
static bool kinc_enabled(const imu_monitor_config_t *c)
{
    return c->kinc_imu_height_mm >= IMU_KINC_MIN_HEIGHT_MM &&
           c->kinc_imu_height_mm <= IMU_KINC_MAX_HEIGHT_MM;
}

/* tau = sqrt(z / g), z in mm, in microseconds: sqrt(z * 1e12 / 9806.65). */
static uint32_t kinc_tau_us(unsigned z_mm)
{
    return fx_isqrt((uint64_t)z_mm * 101971621U);
}

/* One-pole gain for the actual interval: 1 - exp(-dt/tau) by its (1,1) Pade
 * form dt / (tau + dt/2), Q16. dt <= 50000 us here, so dt << 16 fits. */
static uint32_t kinc_alpha_q16(uint32_t dt_us, uint32_t tau_us)
{
    uint32_t alpha = (dt_us << 16) / (tau_us + dt_us / 2U);
    return alpha > 65536U ? 65536U : alpha;
}

/* state += alpha * (input - state), centidegrees x 256, with roll wrap. */
static int32_t kinc_step(int32_t state, int32_t input, uint32_t alpha_q16)
{
    const int32_t half = 18000 * 256, full = 36000 * 256;
    int32_t error = input - state;
    if (error > half) error -= full;
    if (error < -half) error += full;
    int64_t product = (int64_t)error * (int64_t)alpha_q16;
    int32_t next = state + (int32_t)(product >= 0 ? (product + 32768) / 65536
                                                  : -((-product + 32768) / 65536));
    if (next > half) next -= full;
    if (next < -half) next += full;
    return next;
}

static int32_t kinc_q8_to_cd(int32_t q8)
{
    return q8 >= 0 ? (q8 + 128) / 256 : -((-q8 + 128) / 256);
}

/* Largest magnitude, first occurrence kept (as the official peak). */
static void kinc_track(int16_t *peak, uint32_t *at_us, int32_t delta_cd,
                       uint32_t offset_us, bool first)
{
    if (first || abs(delta_cd) > abs(*peak)) {
        *peak = (int16_t)delta_cd;
        *at_us = offset_us;
    }
}

/* Every valid sample, BEFORE the detector. Reads only the new roll, the
 * timestamps and the configuration, so it cannot affect detection. Restarts
 * at the current roll on the first sample, after a gap > maximum_dt_us and
 * for a new z, so a crossing never starts from a cold or stale state. */
static void kinc_filter_step(imu_monitor_t *m, const imu_monitor_config_t *c,
                             const imu_sample_t *s)
{
    imu_kinc_t *k = &m->kinc;
    unsigned z = c->kinc_imu_height_mm;
    bool enabled = kinc_enabled(c);
    bool z_changed = enabled && k->filter_height_mm != z;
    uint64_t dt = m->initialized ? s->timestamp_us - m->previous_timestamp_us : 0U;
    bool continuous = m->initialized && dt <= c->maximum_dt_us;

    k->step_z_changed = z_changed;
    if (!enabled) {
        k->filter_height_mm = 0U;
    } else if (z_changed || !continuous) {
        if (z_changed) {
            k->tau_us = kinc_tau_us(z);
            k->filter_height_mm = (uint16_t)z;
        }
        k->stage1_q8 = k->stage2_q8 = m->roll_cd * 256;
    } else {
        uint32_t alpha = kinc_alpha_q16((uint32_t)dt, k->tau_us);
        k->stage1_q8 = kinc_step(k->stage1_q8, m->roll_cd * 256, alpha);
        k->stage2_q8 = kinc_step(k->stage2_q8, k->stage1_q8, alpha);
    }
}

/* The window so far -> status and height. One rule for the live value and
 * for the completed result. The peak must lie on the side the detector saw
 * the crossing enter (an opposite-side peak is a filter artefact or noise). */
static imu_kinc_status_t kinc_evaluate(const imu_monitor_t *m, const imu_monitor_config_t *c,
                                       unsigned *height_um)
{
    const imu_kinc_t *k = &m->kinc;
    *height_um = 0U;
    if (!kinc_enabled(c)) return IMU_KINC_DISABLED;
    if (!k->window_tracked || k->step_z_changed) return IMU_KINC_NOT_TRACKED;
    if (k->window_gap) return IMU_KINC_INVALID_GAP;
    if (!k->entry_sign || (k->peak_cd > 0 && k->entry_sign < 0) ||
        (k->peak_cd < 0 && k->entry_sign > 0))
        return IMU_KINC_INVALID_SIGN;
    unsigned um = roll_height_um((unsigned)abs(k->peak_cd), c);
    unsigned mm = (um + 500U) / 1000U;
    if (!um || um > (unsigned)c->maximum_hump_height_mm * 1000U || !mm)
        return IMU_KINC_INVALID_RANGE;
    *height_um = um;
    return IMU_KINC_VALID;
}

/* One active sample (after the detector). The window starts at activation;
 * the completing sample is not part of it. Returns KINc's signed roll above
 * the baseline at this sample. */
static int32_t kinc_window_sample(imu_monitor_t *m, const imu_monitor_config_t *c,
                                  const imu_sample_t *s, bool first, int32_t base_roll_cd)
{
    imu_kinc_t *k = &m->kinc;
    bool enabled = kinc_enabled(c);
    /* Called only from update_hump(), i.e. with the monitor initialised. */
    uint64_t dt = s->timestamp_us - m->previous_timestamp_us;
    if (first) {
        k->window_start_us = s->timestamp_us;
        k->window_tracked = enabled && !k->step_z_changed;
        k->window_gap = 0U;
        k->samples = 0U;
        k->max_dt_us = 0U;
        k->peak_cd = 0;
        k->peak_us = 0U;
        k->entry_sign = 0;
    }
    uint32_t offset = (uint32_t)(s->timestamp_us - k->window_start_us);
    if (k->samples != UINT16_MAX) ++k->samples;
    if (dt > k->max_dt_us) k->max_dt_us = dt > UINT32_MAX ? UINT32_MAX : (uint32_t)dt;
    if (dt > c->maximum_dt_us) k->window_gap = 1U;
    if (!enabled || k->step_z_changed) k->window_tracked = 0U;
    /* Fixed once the crossing is roll-led (at activation or on promotion);
     * reset_hump() clears the detector's copy at completion. */
    if (m->terrain_rise_axis_roll)
        k->entry_sign = m->terrain_rise_axis_cd > 0 ? 1 : (m->terrain_rise_axis_cd < 0 ? -1 : 0);
    int32_t now_cd = heading_difference(kinc_q8_to_cd(k->stage2_q8), base_roll_cd);
    if (enabled) kinc_track(&k->peak_cd, &k->peak_us, now_cd, offset, first);
    return now_cd;
}

/* Exactly once per completed roll-led crossing, BEFORE its official record. */
static void kinc_finalize(imu_monitor_t *m, const imu_monitor_config_t *c, const imu_sample_t *s)
{
    imu_kinc_t *k = &m->kinc;
    imu_kinc_result_t r;
    unsigned um;
    memset(&r, 0, sizeof(r));
    r.status = (uint8_t)kinc_evaluate(m, c, &um);
    r.sequence = m->hump_result.sequence;
    r.height_um = um;
    r.duration_ms = (uint32_t)((s->timestamp_us - k->window_start_us) / 1000U);
    r.peak_ms = k->peak_us / 1000U;
    r.max_dt_us = k->max_dt_us;
    r.samples = k->samples;
    r.imu_height_mm = (uint16_t)c->kinc_imu_height_mm;
    r.peak_cd = k->peak_cd;
    r.entry_sign = (int8_t)k->entry_sign;
    k->last = r;
}

/* Called after the original detector. Only the height fields and m->kinc are
 * written: never terrain phase, odometry history, hump state or counters. */
static void observe_lateral_height(imu_monitor_t *m, const imu_monitor_config_t *c,
                                   const imu_sample_t *s, bool was_active, bool was_roll,
                                   uint32_t result_seq_before, int32_t base_roll_cd)
{
    if (m->hump_sequence_active) {
        int32_t now_cd = kinc_window_sample(m, c, s, !was_active, base_roll_cd);
        if (m->terrain_rise_axis_roll) {
            /* Live values come from the same estimator as the result: the
             * live peak at the last active sample IS the completed height.
             * KINc lags the roll, so "current" trails the car; it is signed
             * (negative = KINc roll on the side opposite the entry). */
            unsigned peak;
            if (kinc_evaluate(m, c, &peak) != IMU_KINC_VALID) {
                m->height_valid = 0U;
                m->current_hump_height_um = 0;
                m->peak_hump_height_um = 0U;
            } else {
                int32_t current = (int32_t)roll_height_um((unsigned)abs(now_cd), c);
                bool entry_side = now_cd == 0 || (now_cd > 0) == (m->kinc.entry_sign > 0);
                m->height_valid = 1U;
                m->current_hump_height_um = entry_side ? current : -current;
                m->peak_hump_height_um = peak;
            }
        }
        return;
    }
    if (was_active && was_roll &&
        m->hump_result.sequence != result_seq_before &&
        m->hump_result.kind == HUMP_RESULT_COMPLETED) {
        /* The detector has just ended this roll-led crossing, so its window is
         * complete: finalise KINc once, then record once. An invalid KINc
         * result is reported as unavailable; it is never replaced by another
         * roll estimate, by the unrelated pitch integral or by an older value. */
        kinc_finalize(m, c, s);
        record_completed_height(m, m->kinc.last.status == IMU_KINC_VALID,
                                (m->kinc.last.height_um + 500U) / 1000U);
    }
}

static void update_hump(imu_monitor_t *m, const imu_monitor_config_t *c, uint32_t dt, const imu_sample_t *sample) {
    imu_hump_state_t old = m->hump_state, next = old;
    m->hump_completed = 0;
    if (m->pitch_cd >= (int)c->climb_pitch_cd) next = IMU_HUMP_CLIMBING;
    else if (m->pitch_cd <= -(int)c->descend_pitch_cd) next = IMU_HUMP_DESCENDING;
    else if (abs(m->pitch_cd) <= (int)c->level_pitch_cd) next = IMU_HUMP_IDLE;
    m->hump_state = next;
    if (c->use_encoder_height) {
        bool was_active = m->hump_sequence_active;
        bool was_roll = m->terrain_rise_axis_roll != 0U;
        uint32_t previous_result = m->hump_result.sequence;
        int32_t base_roll = m->terrain_base_roll_cd;
        update_encoder_hump(m, c, dt, sample);
        observe_lateral_height(m, c, sample, was_active, was_roll, previous_result, base_roll);
        /* During a confirmed event, report its progression, including a
         * roll-triggered entry and a brief level crest. The angles remain
         * available separately; the wire state/event codes are unchanged.
         * Outside a confirmed event the state is IDLE: a raw pitch excursion
         * (braking, accelerating, a slope) is not a hump phase. */
        if (m->hump_sequence_active)
            m->hump_state = m->hump_descent_seen ? IMU_HUMP_DESCENDING : IMU_HUMP_CLIMBING;
        else
            m->hump_state = IMU_HUMP_IDLE;
        return;
    }
    /* Legacy acceleration-only comparison path. Not selected by buddy4_init. */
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
    c.climb_pitch_cd = c.descend_pitch_cd = 300; c.level_pitch_cd = 200;
    c.turn_threshold_ddps = 250;
    c.pickup_excess_mg = 50; c.pickup_persist_ms = 120; /* |a| >= 1.05 g for 120 ms; bench-tested motor stop */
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
        c->turn_threshold_ddps > 7200 || c->pickup_excess_mg > 14188 ||
        c->stationary_threshold_mg > 14188 || c->roll_track_width_mm > 400U ||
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
         * sensor accuracy bound. */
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
    /* Level the field with the exact inverse of the tilt that roll and pitch
     * describe above: undo roll about x, then pitch about y. The opposite order
     * leaves a heading error that grows with roll x pitch (about 2 degrees at
     * 10 + 10 degrees); single-axis tilt is the same in either order. */
    int64_t mz_unrolled = ((int64_t)my * sr + (int64_t)mz * cr) / 32768;
    int32_t hx = (int32_t)(((int64_t)mx * cp + mz_unrolled * sp) / 32768);
    int32_t hy = (int32_t)(((int64_t)my * cr - (int64_t)mz * sr) / 32768);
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
    /* Pickup stop (replaces the removed collision trigger). Lifting the car
     * by hand holds |a| above 1 g for far longer than a hump landing or a
     * driving jolt does, and |a| does not change with tilt. Only the act of
     * lifting is visible: a car held still in the air reads 1 g, as on the
     * floor. A gap longer than maximum_dt_us restarts the run. */
    if (c->pickup_excess_mg && (int)magnitude - 1000 >= (int)c->pickup_excess_mg &&
        m->initialized && s->timestamp_us - m->previous_timestamp_us <= c->maximum_dt_us)
    {
        if (!m->pickup_candidate)
        {
            m->pickup_candidate = 1;
            m->pickup_since_us = s->timestamp_us;
        }
        if (s->timestamp_us - m->pickup_since_us >= (uint64_t)c->pickup_persist_ms * 1000)
        {
            m->collision_hold_until_us = s->timestamp_us + (uint64_t)c->collision_hold_ms * 1000;
        }
    }
    else
    {
        m->pickup_candidate = 0;
    }
    m->collision_detected =
        m->collision_hold_until_us && s->timestamp_us < m->collision_hold_until_us;
    uint32_t previous_result = m->hump_result.sequence;
    /* Roll-height filter: before the detector, so an active crossing sees
     * this sample's KINc value. It reads only roll, time and configuration. */
    kinc_filter_step(m, c, s);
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
            return "pickup_detected";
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
