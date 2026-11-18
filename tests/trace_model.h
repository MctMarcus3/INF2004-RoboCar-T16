#ifndef TRACE_MODEL_H
#define TRACE_MODEL_H
/* SYNTHETIC test-trace model (host only). Not measured robot data.
 *
 * Produces calibrated sensor-frame accelerometer readings (mg) for a body
 * with pitch theta and roll phi plus a world-frame linear acceleration.
 * Mapping matches imu_monitor.c: at rest
 *   ax = -1000 sin(theta), ay = 1000 sin(phi) cos(theta),
 *   az = 1000 cos(phi) cos(theta)
 * so roll = atan2(ay, az) and pitch = atan2(-ax, sqrt(ay^2 + az^2)).
 * Rotational (lever-arm) accelerations are not modelled. */
#include <math.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct
{
    uint64_t state;
} lcg_t;

static inline double lcg_uniform(lcg_t *r)
{
    r->state = r->state * 6364136223846793005ULL + 1442695040888963407ULL;
    return ((double)(r->state >> 11) + 0.5) / 9007199254740992.0;
}

static inline double lcg_gauss(lcg_t *r)
{
    double u1 = lcg_uniform(r), u2 = lcg_uniform(r);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

/* World frame: x forward (horizontal), y left, z up. Specific force reaction
 * at rest is +1000 mg along world z. a_* are linear accelerations in mg. */
static inline void tm_reading(double theta_deg, double phi_deg, double a_fwd, double a_lat,
                              double a_up, double out[3])
{
    double t = theta_deg * M_PI / 180.0, p = phi_deg * M_PI / 180.0;
    double w[3] = {a_fwd, a_lat, 1000.0 + a_up};
    /* body x (nose) = (cos t, 0, sin t); then roll about body x */
    double bx = cos(t) * w[0] + sin(t) * w[2];
    double tz = -sin(t) * w[0] + cos(t) * w[2];
    double by = cos(p) * w[1] + sin(p) * tz;
    double bz = -sin(p) * w[1] + cos(p) * tz;
    out[0] = -bx; /* sensor x points rearward in the code's convention */
    out[1] = by;
    out[2] = bz;
}

/* True tilt from upright (degrees) for a static pose. */
static inline double tm_tilt_deg(double theta_deg, double phi_deg)
{
    double c = cos(theta_deg * M_PI / 180.0) * cos(phi_deg * M_PI / 180.0);
    if (c > 1.0) c = 1.0;
    if (c < -1.0) c = -1.0;
    return acos(c) * 180.0 / M_PI;
}

/* Minimum-jerk blend 0..1 for s in 0..1. */
static inline double tm_minjerk(double s)
{
    if (s <= 0.0) return 0.0;
    if (s >= 1.0) return 1.0;
    return s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
}

/* Second derivative of the minimum-jerk blend (per s^2). */
static inline double tm_minjerk_dd(double s)
{
    if (s <= 0.0 || s >= 1.0) return 0.0;
    return 60.0 * s - 180.0 * s * s + 120.0 * s * s * s;
}

static inline int tm_round(double v)
{
    return (int)lround(v);
}
#endif
