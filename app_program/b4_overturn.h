#ifndef B4_OVERTURN_H
#define B4_OVERTURN_H
/* Buddy 4 overturn guard (the 2026-11-14 prototype algorithm, unchanged).
 *
 * Overturned / excessive-tilt detection from the calibrated accelerometer
 * vector. Tilt is the angle between the sensor z axis and the measured
 * gravity reaction, cos(tilt) = az / |a|. One quantity covers sideways,
 * upside-down, nose-down and tail-down poses and never uses roll, so the
 * nose/tail-down case (where roll = atan2(ay, az) is meaningless) is handled.
 *
 * The guard takes its limits from the caller. The firmware settings are in
 * buddy4_utk.h (BUDDY4_OVERTURN_*), used on the bench on 2026-11-15.
 *
 * The guard reads only its inputs. It never writes monitor, KINc, hump,
 * heading, calibration or scheduling state. The update path uses no division,
 * square root or trigonometry; cosines are precomputed at configuration. */
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint16_t enter_tilt_cd;   /* tilt beyond this runs the enter timer, 1..17999 */
    uint16_t clear_tilt_cd;   /* tilt below this runs the clear timer, 1..enter-1 */
    uint16_t enter_hold_ms;   /* time beyond enter_tilt before UNSAFE */
    uint16_t clear_hold_ms;   /* time below clear_tilt before SAFE */
    uint16_t quasi_static_mg; /* only |a| within 1000 +/- this is used, 1..750 */
    uint16_t max_gap_ms;      /* longer valid-sample gap: orientation unconfirmed */
} b4_overturn_config_t;

/* Diagnostic pose label (dominant gravity axis). Sign convention follows
 * imu_monitor.c: pitch = atan2(-ax, ...), climbing = positive pitch, so
 * nose-up / tail-down means ax ~ -1 g and nose-down means ax ~ +1 g. */
typedef enum
{
    B4_POSE_UNKNOWN,
    B4_POSE_UPRIGHT,   /* z dominant, tilt below clear_tilt */
    B4_POSE_TILTED,    /* z dominant, tilt at/above clear_tilt */
    B4_POSE_SIDE,      /* y dominant (roll ~ +/-90 degrees) */
    B4_POSE_NOSE_UP,   /* x dominant, ax < 0 (pitch ~ +90, tail down) */
    B4_POSE_NOSE_DOWN, /* x dominant, ax > 0 (pitch ~ -90) */
    B4_POSE_INVERTED   /* z dominant and negative (upside down) */
} b4_pose_t;

typedef enum
{
    B4_UNSAFE_NONE,
    B4_UNSAFE_UNCONFIRMED, /* start-up or after a sensor gap: not yet seen upright */
    B4_UNSAFE_OVERTURNED   /* confirmed safe, then tilt beyond enter for enter_hold */
} b4_unsafe_reason_t;

typedef struct
{
    int32_t ax_mg, ay_mg, az_mg; /* calibrated: raw minus accelerometer bias */
    uint32_t magnitude_mg;       /* |a| of the calibrated vector */
    uint64_t timestamp_us;
    bool valid;
} b4_overturn_input_t;

typedef struct
{
    b4_overturn_config_t config;
    int32_t cos_enter_q15, cos_clear_q15; /* precomputed at configuration */
    uint64_t last_valid_us;
    uint64_t last_observed_us;
    uint64_t timer_start_us;
    int32_t last_ax_mg, last_ay_mg, last_az_mg; /* last quasi-static vector */
    uint32_t overturn_events;      /* confirmed-safe -> OVERTURNED transitions */
    uint32_t unobservable_samples; /* invalid or outside the quasi-static band */
    uint32_t rejected_samples;     /* non-increasing timestamps */
    unsigned int unsafe : 1;       /* published with pickup as snapshot state bit 5 */
    unsigned int reason : 2;       /* b4_unsafe_reason_t */
    unsigned int timing : 1;       /* enter (safe) or clear (unsafe) timer running */
    unsigned int any_valid : 1;
    unsigned int observed : 1;     /* at least one quasi-static sample */
    unsigned int pose : 3;         /* b4_pose_t */
} b4_overturn_t;

bool b4_overturn_config_valid(const b4_overturn_config_t *c);
/* Fail-safe start: UNSAFE (UNCONFIRMED) until clear_hold_ms of upright samples. */
bool b4_overturn_init(b4_overturn_t *g, const b4_overturn_config_t *c);
/* Returns false, leaving the state unchanged, for a rejected input
 * (null pointer, or a valid sample with a non-increasing timestamp). */
bool b4_overturn_update(b4_overturn_t *g, const b4_overturn_input_t *in);
/* Builds an input from a calibrated vector (computes |a|). */
b4_overturn_input_t b4_overturn_input_from_vector(int32_t ax_mg, int32_t ay_mg, int32_t az_mg,
                                                  uint64_t timestamp_us, bool valid);
/* Diagnostic only: last observed tilt from upright, 0..18000 cd, or -1. */
int32_t b4_overturn_tilt_cd(const b4_overturn_t *g);
#endif
