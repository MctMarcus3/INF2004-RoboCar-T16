/* Buddy 4 overturn guard - see b4_overturn.h. */
#include "b4_overturn.h"
#include "fixed_math.h"
#include <stdlib.h>
#include <string.h>

bool b4_overturn_config_valid(const b4_overturn_config_t *c)
{
    return c && c->enter_tilt_cd >= 1U && c->enter_tilt_cd <= 17999U && c->clear_tilt_cd >= 1U &&
           c->clear_tilt_cd < c->enter_tilt_cd && c->quasi_static_mg >= 1U &&
           c->quasi_static_mg <= 750U && c->max_gap_ms >= 1U;
}

bool b4_overturn_init(b4_overturn_t *g, const b4_overturn_config_t *c)
{
    if (!g || !b4_overturn_config_valid(c))
    {
        return false;
    }
    int32_t s;
    memset(g, 0, sizeof(*g));
    g->config = *c;
    fx_sincos_q15(c->enter_tilt_cd, &s, &g->cos_enter_q15);
    fx_sincos_q15(c->clear_tilt_cd, &s, &g->cos_clear_q15);
    g->unsafe = 1U;
    g->reason = B4_UNSAFE_UNCONFIRMED;
    g->pose = B4_POSE_UNKNOWN;
    return true;
}

b4_overturn_input_t b4_overturn_input_from_vector(int32_t ax, int32_t ay, int32_t az,
                                                  uint64_t timestamp_us, bool valid)
{
    b4_overturn_input_t in = {ax, ay, az, 0U, timestamp_us, valid};
    in.magnitude_mg = fx_isqrt((uint64_t)((int64_t)ax * ax + (int64_t)ay * ay + (int64_t)az * az));
    return in;
}

static b4_pose_t classify(int32_t ax, int32_t ay, int32_t az, bool upright)
{
    int32_t x = abs(ax), y = abs(ay), z = abs(az);
    if (z >= x && z >= y)
    {
        return az < 0 ? B4_POSE_INVERTED : upright ? B4_POSE_UPRIGHT : B4_POSE_TILTED;
    }
    if (y >= x)
    {
        return B4_POSE_SIDE;
    }
    return ax < 0 ? B4_POSE_NOSE_UP : B4_POSE_NOSE_DOWN;
}

bool b4_overturn_update(b4_overturn_t *g, const b4_overturn_input_t *in)
{
    if (!g || !in)
    {
        return false;
    }
    if (!in->valid)
    {
        g->unobservable_samples++;
        return true; /* state held; a long gap is handled at the next valid sample */
    }
    const uint64_t now = in->timestamp_us;
    if (g->any_valid && now <= g->last_valid_us)
    {
        g->rejected_samples++;
        return false;
    }
    const uint64_t gap_us = (uint64_t)g->config.max_gap_ms * 1000U;
    if (g->any_valid && now - g->last_valid_us > gap_us)
    {
        /* Sensor gap: the pose may have changed unseen. Fail safe. An
         * already-overturned state keeps its reason. */
        if (!g->unsafe)
        {
            g->unsafe = 1U;
            g->reason = B4_UNSAFE_UNCONFIRMED;
        }
        g->timing = 0U;
        g->pose = B4_POSE_UNKNOWN;
    }
    g->any_valid = 1U;
    g->last_valid_us = now;
    const int32_t m = (int32_t)in->magnitude_mg;
    if (m < 1000 - (int32_t)g->config.quasi_static_mg ||
        m > 1000 + (int32_t)g->config.quasi_static_mg)
    {
        /* Linear acceleration dominates: gravity direction unobservable.
         * State and a running timer are held, not advanced or cleared. */
        g->unobservable_samples++;
        return true;
    }
    if (g->timing && now - g->last_observed_us > gap_us)
    {
        g->timing = 0U; /* too long without an observable sample: restart */
    }
    const int64_t z = (int64_t)in->az_mg * 32768;
    const bool beyond = z < (int64_t)g->cos_enter_q15 * m;
    const bool upright = z > (int64_t)g->cos_clear_q15 * m;
    g->pose = classify(in->ax_mg, in->ay_mg, in->az_mg, upright);
    g->last_ax_mg = in->ax_mg;
    g->last_ay_mg = in->ay_mg;
    g->last_az_mg = in->az_mg;
    g->last_observed_us = now;
    g->observed = 1U;
    const bool wanted = g->unsafe ? upright : beyond;
    if (!wanted)
    {
        g->timing = 0U;
        return true;
    }
    if (!g->timing)
    {
        g->timing = 1U;
        g->timer_start_us = now;
    }
    const uint64_t hold_us =
        (uint64_t)(g->unsafe ? g->config.clear_hold_ms : g->config.enter_hold_ms) * 1000U;
    if (now - g->timer_start_us >= hold_us)
    {
        g->timing = 0U;
        if (g->unsafe)
        {
            g->unsafe = 0U;
            g->reason = B4_UNSAFE_NONE;
        }
        else
        {
            g->unsafe = 1U;
            g->reason = B4_UNSAFE_OVERTURNED;
            g->overturn_events++;
        }
    }
    return true;
}

int32_t b4_overturn_tilt_cd(const b4_overturn_t *g)
{
    if (!g || !g->observed)
    {
        return -1;
    }
    uint32_t h = fx_isqrt((uint64_t)((int64_t)g->last_ax_mg * g->last_ax_mg +
                                     (int64_t)g->last_ay_mg * g->last_ay_mg));
    return fx_atan2_cd((int32_t)h, g->last_az_mg);
}
