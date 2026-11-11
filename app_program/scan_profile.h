#ifndef ROBOT_SCAN_PROFILE_H
#define ROBOT_SCAN_PROFILE_H
/* Stopped servo-scan statistics and obstacle profile for the adaptive bypass.
 *
 * What a stopped HC-SR04 scan can and cannot tell (bench, 11-12 Nov 2026):
 *  - A flat face reflects like a mirror. While the sensor stands in front of
 *    the face it hears the perpendicular echo at every head angle that still
 *    has the face normal inside the beam. The angle at which the echo drops
 *    out therefore measures the BEAM, not the object: moving the box 5 cm
 *    sideways did not move the drop-out.
 *  - So a commanded head angle is never taken as the direction of the
 *    reflecting point, and width is reported as UNRESOLVED unless both
 *    drop-outs lie clearly outside the calibrated beam (see width_state).
 *  - What the scan does give reliably: whether something is there, the
 *    nearest range, and whether a SECOND object stands close on one side.
 *
 * Pure integer logic, no I/O. Bearings are commanded servo angles, 30..150
 * in 5 degree steps (index = (deg - 30) / 5); 90 is forward, larger is left. */
#include <stdbool.h>
#include <stdint.h>

#define SCAN_RAW_FAULT 0U       /* malformed pulse, cancelled ping, stuck echo */
#define SCAN_RAW_NO_RETURN 401U /* clean no-rise timeout or out-of-range pulse */
#define SCAN_BEARING_COUNT 25U
#define SCAN_BEARING_MIN_DEG 30U
#define SCAN_BEARING_MAX_DEG 150U

/* Confidence of one settled batch of pings. */
enum
{
    SCAN_Q_UNKNOWN,   /* faults, or too few echoes to take a median */
    SCAN_Q_ECHO_LOW,  /* a median exists but the pings disagree or some were missing */
    SCAN_Q_ECHO,      /* three or more echoes that agree */
    SCAN_Q_NO_RETURN  /* every ping of a full batch was a clean no-return */
};
typedef struct
{
    unsigned int median_cm : 9; /* 0 none, 1..400 */
    unsigned int min_cm : 9;
    unsigned int max_cm : 9;
    unsigned int valid : 3;     /* echoes 0..5 */
    unsigned int no_return : 3; /* clean no-returns 0..5 */
    unsigned int pings : 3;     /* attempts 0..5 */
    unsigned int quality : 2;
    unsigned int sampled : 1;
    unsigned int retried : 1;   /* a second batch was taken at this bearing */
} ScanBatch;

/* One batch from raw pings (SCAN_RAW_* or 1..400 cm). */
ScanBatch scan_batch(const uint16_t *raw, unsigned count);

/* A look along a lane the car is about to enter. limit_cm is how far the lane
 * must be empty. An isolated missing or far echo never proves clearance:
 *   BLOCKED  two or more echoes at or inside the limit;
 *   CLEAR    a full batch of five with no echo inside the limit, at most one
 *            fault, and at least four pings that were far or clean no-returns;
 *   UNKNOWN  anything else (the caller looks again, then treats it as blocked). */
enum
{
    PEEK_UNKNOWN,
    PEEK_BLOCKED,
    PEEK_CLEAR
};
unsigned scan_peek_classify(const uint16_t *raw, unsigned count, unsigned limit_cm, unsigned *nearest_cm);

/* What the stopped scan showed on one side of the obstacle echo. */
enum
{
    SCAN_SIDE_UNOBSERVED,    /* no confident sample beyond the echo: nothing is known */
    SCAN_SIDE_FACE_TO_LIMIT, /* the echo continues to the head's travel limit: nothing is known beyond it */
    SCAN_SIDE_QUIET,         /* beyond the echo only clean no-returns: tentative free space */
    SCAN_SIDE_FAR,           /* beyond the echo a farther return: free to about that range on that bearing */
    SCAN_SIDE_BLOCKED        /* a second, separate return close by: do not go that way */
};
enum
{
    SCAN_WIDTH_UNRESOLVED,
    SCAN_WIDTH_UPPER_BOUND /* estimate; see scan_profile_build() */
};
typedef struct
{
    unsigned int valid : 1;       /* an obstacle return was found in the forward sector */
    unsigned int closest_cm : 9;  /* measured: nearest confident return */
    unsigned int closest_deg : 8; /* commanded bearing at the middle of the nearest returns */
    unsigned int span_lo_deg : 8; /* commanded extent of the same echo (right end) */
    unsigned int span_hi_deg : 8; /* (left end) */
    unsigned int left : 3;        /* SCAN_SIDE_* */
    unsigned int right : 3;
    unsigned int left_cm : 9;     /* nearest separate return on that side, 0 none */
    unsigned int right_cm : 9;
    unsigned int confidence : 2;  /* 0 none, 1 low, 2 medium, 3 high */
    unsigned int width_state : 2; /* SCAN_WIDTH_* */
    uint16_t width_max_mm;        /* only with SCAN_WIDTH_UPPER_BOUND */
} ScanProfile;

/* Scan sequencing, derived from what has been sampled so far (no hidden state):
 *   1 coarse  30, 60, 90, 120, 150;
 *   2 fine    the 10 degree bearings between any coarse pair that touches the
 *             obstacle echo, then the 5 degree neighbours of the nearest
 *             return and the 5 degree midpoint of each drop-out;
 *   3 retry   one more batch at any bearing that came back UNKNOWN.
 * Returns the next commanded bearing, or 0 when the scan is complete.
 * *fine is set when the bearing belongs to stage 2 or 3. */
unsigned scan_next_bearing(const ScanBatch set[SCAN_BEARING_COUNT], bool *fine);
/* Stores a finished batch; a retry keeps whichever batch is more confident. */
void scan_store(ScanBatch set[SCAN_BEARING_COUNT], unsigned bearing_deg, ScanBatch batch);

/* Profile of the nearest echo. Width: with a calibrated mirror-beam half
 * angle B, a drop-out clearly outside B on BOTH sides was extended by the
 * edge echo, so each edge lies inside its drop-out bearing and
 *     width <= d * (tan(left drop-out) + tan(right drop-out))
 * for a flat face square to the car at range d (head angles converted with
 * the photo-estimated travel in bypass_config.h). Otherwise the drop-out is
 * the beam and the width stays SCAN_WIDTH_UNRESOLVED. */
ScanProfile scan_profile_build(const ScanBatch set[SCAN_BEARING_COUNT]);

/* Photo-estimated physical head angle for a commanded angle, centidegrees,
 * positive left of forward. Label only: not a measured bearing. */
int32_t scan_head_physical_cd(unsigned commanded_deg);
#endif
