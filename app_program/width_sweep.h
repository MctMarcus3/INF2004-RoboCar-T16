#ifndef ROBOT_WIDTH_SWEEP_H
#define ROBOT_WIDTH_SWEEP_H
/* Wheel-assisted sideways sonar sweep for flat-face width (bench image only).
 *
 * A flat face square to the HC-SR04 returns its perpendicular (mirror) echo
 * while the sensor is in front of the face, whatever the head angle within
 * the beam. Angular head sweeps therefore measure the beam, not the object.
 * This sweep moves the sensor sideways instead: the robot turns a fixed angle,
 * points the head back toward the face, and reverses slowly while pinging.
 * The lateral sensor position (wheel odometry) where the face echo changes to
 * background is the edge. Width = right edge - left edge - calibrated tails.
 *
 * Caller owns the RobotState mutex for every _locked function. No I/O here.
 */
#include "robot_state.h"
#include "motion_plan.h"
#include "manual_test.h"
#include "robot_hardware.h"
#include <stdbool.h>
#include <stdint.h>

/* Geometry and motion profile. Distances in mm, angles in 0.1 degree. */
#define SWEEP_SENSOR_FORWARD_MM 78   /* wheel-axle centre line to sonar face (user measured 75..80) */
/* Bench odometry calibration, applied to the sweep only (the shared encoder
 * and track constants belong to the motion owner and are left unchanged):
 * a 300 mm hand push read +349/+347 mm (11 Nov), so 1 encoder mm = 0.86 true
 * mm; the measured track is 115 mm (configured ROBOT_TRACK_WIDTH_MM is 145). */
#define SWEEP_ODOMETRY_PERMILLE 860
#define SWEEP_TRACK_MM 115
/* Body turn away from the face before each reverse. The head points back by
 * its travel limit (about 19 deg right, 28 deg left), so the sonar stays within
 * about 11/12 deg of square to the face; the mirror echo holds to about 20. */
/* Physical rotation sign of a positive MOTION_TURN on this chassis. The
 * planner calls positive "left" (left wheel back), but on the bench robot a
 * positive turn rotated the car to the RIGHT (observed 11 Nov 2026, matching
 * earlier reversed-turn reports). Turn requests and odometry heading use it so
 * the sweep reasons in physical directions. Set to 1 if the wiring is fixed. */
#define SWEEP_CHASSIS_TURN_SIGN (-1)
/* Aim test, 12 Nov 2026: body turn matched to the head's travel so the sonar
 * points square at the face (as in the accurate 11 Nov hand-slide test). With
 * 30 deg both ways the sonar aimed 5-14 deg toward the box side, the corner
 * stayed in the beam past the edge, and the "edge" was wherever the echo faded
 * near 50 cm range: 12.5 cm box -> 27 cm, 21 cm box -> 24.8 cm. A commanded
 * turn reads about 1.1x on the sweep odometry (30 -> 33 deg), so 17 / 25 give
 * about 19 / 28 deg, the head's photo-estimated travel. */
/* 12 Nov heading-hold run (12.5 cm box): with the car held straight, a 17 deg
 * command put both passes at about 20-22 deg and the right edge, accurate when
 * the reverse drift had brought it to about 15 deg, now overshot by 3-4 cm.
 * The edge is sharp only when the sonar points square or slightly away from the
 * box, so command 12.5 deg (about 15 deg) on both sides. */
#define SWEEP_TURN_RIGHT_PASS_DDEG 125 /* turn left ~15 deg, head right, reverse -> sensor moves right */
#define SWEEP_TURN_LEFT_PASS_DDEG 125  /* turn right ~15 deg, head left, reverse -> sensor moves left */
/* IMU-closed turns (12 Nov 2026, evening): with the same 12.5 deg command the
 * body turned about 12 deg on the right pass and 20 deg on the left (encoders
 * and IMU compass agreed), outside the ~13..18 deg window the sweep needs, and
 * no edges were found. When the IMU heading is valid the sweep now rotates
 * until the compass has moved SWEEP_IMU_TURN_CD, and turns back to the start
 * heading the same way; otherwise it uses the encoder turn above. On this
 * robot the compass heading increases for a physical left turn. */
#define SWEEP_IMU_TURN_CD 1500          /* 15.0 deg physical body turn */
#define SWEEP_IMU_COAST_CD 100          /* stop this early: the body coasts about 1 deg */
#define SWEEP_IMU_BACK_TOL_CD 100       /* square again within 1 deg */
#define SWEEP_IMU_LEFT_SIGN 1           /* compass change sign for a physical left turn */
#define SWEEP_IMU_TURN_DCMS 50          /* wheel speed while rotating on the compass */
#define SWEEP_IMU_TURN_MS 5000U         /* give up (abort) if the turn takes longer */
#define SWEEP_HEAD_RIGHT_DEG 30U       /* commanded head angle for the right-edge pass */
#define SWEEP_HEAD_LEFT_DEG 150U       /* commanded head angle for the left-edge pass */
#define SWEEP_REVERSE_DCMS 60          /* 6 cm/s while sampling (about 2 mm lateral per ping) */
/* Heading hold while reversing (12 Nov): the face echo's growth showed the body
 * at about 15 deg on every right pass but about 30 deg on every left pass with
 * the same 17 deg turn, and earlier logs showed the heading drifting the same
 * rotational way while reversing (right pass back toward square, left pass away),
 * so the left pass ended aimed at the box. Equal speed targets let the wheels
 * diverge by 10-25 encoder mm. Keep (right - left) travel at its value when the
 * reverse began: each encoder mm of divergence moves the targets 2 mm/s apart
 * (per wheel), at most 15 mm/s. */
#define SWEEP_HOLD_GAIN_DCMS_PER_MM 2
#define SWEEP_HOLD_MAX_DCMS 15
/* Stall: abort if the reverse moves under SWEEP_STALL_MM in SWEEP_STALL_MS
 * (12 Nov: the robot backed into something at 6 cm/s, the wheels stopped and
 * the motion stall check did not trip at that speed). */
#define SWEEP_STALL_MS 1000U
#define SWEEP_STALL_MM 5
#define SWEEP_MOVE_DCMS 100            /* speed cap for sweep motion (manual straight-driving cap) */
/* Return leg speed. At 10 cm/s the reverse-to-forward start from rest jolted
 * the IMU past its 1.5 g collision threshold, and the mission watchdog stopped
 * the mission at the start of every return leg (12 Nov 2026, 3 of 3 runs; the
 * impact count rose by one each time). The 6 cm/s reverse starts never did. */
#define SWEEP_RETURN_DCMS 60
#define SWEEP_TURN_DCMS 60
#define SWEEP_MAX_REVERSE_MM 800 /* encoder mm (about 69 cm true): a 15 deg pass moves the sensor sideways only about 0.26 mm per mm */
#define SWEEP_RETURN_SHORT_MM 5 /* 15 crept the robot back ~2.5 cm per sweep */
#define SWEEP_HEAD_SETTLE_MS 600U
#define SWEEP_LIMIT_MS 90000U /* two full 69 cm reverses plus 6 cm/s returns take about 62 s (12 Nov: 60 s cut the last return short) */
/* Encoder feedback may glitch invalid briefly (seen 11 Nov mid-sweep); the
 * motion task already stops the wheels while invalid. Abort only if it stays
 * invalid longer than this. */
#define SWEEP_ENCODER_GRACE_MS 300U
#define SWEEP_MIN_START_CM 15U
#define SWEEP_MAX_START_CM 45U /* longer starts give longer, less consistent echo tails */
/* Echo tail past the true edge, as a fraction of the edge range (per mille).
 * The rule below fires where the reading jumps to the background, not at the
 * subtle corner onset: the head points 5-14 deg toward the corner, so the
 * corner echo is heard for a few cm past the true edge. Refit 12 Nov 2026 from
 * the clean 11 Nov bench sweeps with the 11.8 cm box (sets g1 and h1: raw edge
 * sums 216 / 230 mm at edge ranges of about 100 / 89 cm summed, which
 * need 98 / 126 per mille; mean 110). 12 (the old onset value) left every clean
 * run at 21-22 cm. Refit with the formula in docs/WIDTH_SIDEWAYS_SWEEP.md. */
#define SWEEP_TAIL_PERMILLE 12 /* 12 Nov: edge is now the corner onset (or a clean drop-out), so
                                  back to the hand-test onset value; 110 fitted the jump and read
                                  12 cm for a 21 cm box when the echo dropped out at the edge */
/* Fitted face reference. The face reading changes linearly with the sensor's
 * forward position while backing away (slope about -1 if odometry is exact;
 * calibration error or a small face tilt changes it). The reference is a
 * least-squares line through the last SWEEP_MEDIAN_PINGS face pings, slope
 * clamped to -1.3..-0.7 (-1 when their span is under 15 mm). Past the edge the
 * corner echo reads 3-13 cm long, as a step or over a few pings. A ping is:
 *   face        if reading - predicted is within -SWEEP_FACE_BELOW_MM..+SWEEP_FACE_ABOVE_MM;
 *   past-edge   if reading - predicted >= SWEEP_STEP_MM, or a clean no-return;
 *   ambiguous   otherwise (counts as not-past, never feeds the fit).
 * A clearly nearer reading restarts the reference (the mirror echo is nearest).
 * A fixed slope (previous median rule) drifted with the 16 % encoder error. */
#define SWEEP_MEDIAN_PINGS 8U
#define SWEEP_SLOPE_MIN_PERMILLE (-700)  /* was -400: lost lock under +3/+4 cm jitter */
#define SWEEP_SLOPE_MAX_PERMILLE (-1300) /* was -1600 (before the 0.86 odometry calibration) */
#define SWEEP_FACE_BELOW_MM 40
#define SWEEP_FACE_ABOVE_MM 20 /* 2 cm: at 1 cm, +3/+4 cm jitter left too few face pings to arm the edge (12 Nov sim) */
/* Past-edge needs a jump of 8 cm above the line (or a clean no-return). At 3 cm
 * the HC-SR04's oblique jitter (31 34 32 34 35 34 38 on a flat face) fired the
 * 3-of-5 rule early on the right pass in 3 of 4 bench runs (11 Nov, set h:
 * widths 15/16/15 cm with right edges at +23..+34 mm instead of about +110).
 * The background must therefore be at least 8 cm behind the face. */
#define SWEEP_STEP_MM 80
/* The edge zone alternates face and background echoes for a few cm, and
 * objects beside the box can add isolated stray echoes. An edge needs 2
 * background echoes in a row or 3 within the last 5 classified pings, and is
 * placed at the first background of that run; none counts before
 * SWEEP_MIN_FACE_PINGS face echoes. (2-of-4 gave false early left edges.) */
#define SWEEP_MIN_FACE_PINGS 6U
/* Two-box bench calibration, 12 Nov 2026 (15 deg passes, start 19-20 cm, re-centred
 * before every scan): 12.5 cm box read 13, 13, 13, 14, 15 (mean 13.6) and 21.5 cm
 * box read 21, 21, 24, 20, 22 (mean 21.6). Published width =
 * (geometric width - OFFSET) * 1000 / SCALE, which maps both means to the true
 * widths. Refit with two known boxes if the turns, head or start distance change.
 * The host simulation builds with 1000 / 0 (its echo model has no such error). */
#ifndef SWEEP_CAL_SCALE_PERMILLE
#define SWEEP_CAL_SCALE_PERMILLE 889
#endif
#ifndef SWEEP_CAL_OFFSET_MM
#define SWEEP_CAL_OFFSET_MM 25
#endif
/* Corner-onset search (see corner_onset() in width_sweep.c). */
#define SWEEP_ONSET_RING 64U       /* recent non-background pings kept per pass */
#define SWEEP_ONSET_LAG 60U        /* frozen face level from this many pings (~17 cm of travel at 15 deg) before the trigger */
#define SWEEP_ONSET_EXCESS_MM 35   /* corner reading 3.5 cm above the frozen line (3 cm: +3/+4 cm face jitter faked a zone) */
#define SWEEP_ONSET_MIN_PINGS 8U   /* sustained over 8+ pings (about 15 mm lateral) */
#define SWEEP_EDGE_MIN_MM 20       /* an edge must lie at least 2 cm outward of the start line
                                      (35 also rejected real edges of an 8 cm face 2.5 cm off-centre) */

enum
{
    SWEEP_IDLE,
    SWEEP_TURN_OUT,
    SWEEP_SETTLE,
    SWEEP_REVERSE,
    SWEEP_STOPPING,
    SWEEP_RETURN,
    SWEEP_TURN_BACK,
    SWEEP_FINISH
};
/* Decision for each sweep ping, logged by perception in the next raw echo's
 * attempt field (1..5) so the dashboard log shows the firmware's own view. */
enum
{
    SWEEP_PING_NONE,
    SWEEP_PING_FACE,
    SWEEP_PING_PAST,      /* past-edge evidence */
    SWEEP_PING_AMBIGUOUS,
    SWEEP_PING_RESET,     /* clearly nearer: reference restarted at this ping */
    SWEEP_PING_IGNORED    /* before the face / not yet established / fault */
};
enum
{
    SWEEP_OK,
    SWEEP_ABORT_EPOCH,      /* GP21, STOP, hardware revoke or other owner */
    SWEEP_ABORT_LINK,       /* Wi-Fi or broker lost */
    SWEEP_ABORT_ENCODER,
    SWEEP_ABORT_MOTION,     /* stall, blocked or failed primitive */
    SWEEP_ABORT_SENSOR,     /* sonar disabled, servo fault, IMU calibration */
    SWEEP_ABORT_TIME,
    SWEEP_ABORT_CLOSE,      /* a face echo nearer than the start limit */
    SWEEP_NO_TARGET         /* no valid forward range at start */
};

/* Pure state-machine core. Exposed for host tests. */
typedef struct
{
    uint16_t request_sequence;   /* scan request that started this sweep */
    uint16_t motion_sequence;    /* last motion request emitted */
    uint32_t epoch, started_ms, phase_ms;
    uint32_t encoder_bad_ms;     /* 0 while valid, else when it became invalid */
    int32_t last_left_mm, last_right_mm; /* previous odometry sample */
    int32_t side_left_mm, side_right_mm; /* phase start encoder values */
    int32_t x_um, y_um;          /* axle position since sweep start, micrometres */
    int32_t dsum_mm;             /* (right - left) wheel travel since start */
    int32_t reverse_left_mm, reverse_right_mm;
    int32_t reversed_mm;         /* measured reverse length for the return leg */
    int32_t reverse_dsum_mm;     /* (right - left) encoder travel when the reverse began */
    int16_t hold_dcms;           /* current heading-hold correction */
    int32_t stall_mm;            /* reverse progress at the last stall check */
    uint32_t stall_ms;
    int32_t face_x_mm, bg_x_mm;  /* sensor lateral at last face / first background ping */
    /* Last 5 classified pings (aligned with history bits): lateral position,
     * and the last face lateral/reading before each. */
    int32_t cls_x_mm[5], cls_face_x_mm[5];
    uint16_t cls_face_cm[5];
    int16_t face_y_mm[SWEEP_MEDIAN_PINGS]; /* recent face pings: sensor forward position */
    int16_t face_c_mm[SWEEP_MEDIAN_PINGS]; /* and reading, mm (ring) */
    int16_t ring_x_mm[SWEEP_ONSET_RING], ring_y_mm[SWEEP_ONSET_RING], ring_c_mm[SWEEP_ONSET_RING];
    int16_t ring_ref_mm[SWEEP_ONSET_RING], ring_slope[SWEEP_ONSET_RING]; /* face line predicted per ping */
    uint16_t ring_count;
    int32_t edge_x_mm[2];        /* 0 right edge, 1 left edge (sensor frame lateral) */
    uint16_t edge_cm[2];
    uint16_t ping_sequence;
    uint16_t start_cm, last_face_cm;
    unsigned int phase : 3;
    unsigned int side : 1;       /* 0 right-edge pass, 1 left-edge pass */
    unsigned int seen_face : 1;
    unsigned int history : 5;    /* last five classified pings, bit set = background */
    unsigned int face_count : 4; /* saturating face echoes this pass */
    unsigned int face_q_next : 3; /* ring write index */
    unsigned int cls_next : 3;   /* classified-ping ring write index (0..4) */
    unsigned int resolved : 2;   /* bit per side */
    unsigned int reason : 4;
    unsigned int mission : 1;    /* started by the mission (see width_sweep_start_mission_locked) */
    unsigned int imu_turn : 1;   /* current turn is closed on the IMU compass */
    unsigned int imu_home_valid : 1;
    uint16_t imu_home_cd;        /* compass heading at the sweep start (square to the face) */
} WidthSweep;

/* Start a sweep for the queued diagnostic request if every precondition holds.
 * Returns false and finishes the request (status set) when it cannot start. */
bool width_sweep_start_locked(WidthSweep *w, RobotState *s, uint32_t now);
/* Mission variant: the robot is running (GP20 mission) and stopped at an
 * obstacle. Same motion and edge logic; it aborts on GP21/STOP, safety stop,
 * motion or sensor faults and the time cap, but not on Wi-Fi/broker loss (the
 * mission must work without remote control). Returns false (status set) when
 * it cannot start. */
bool width_sweep_start_mission_locked(WidthSweep *w, RobotState *s, uint32_t now);
/* One 20 ms navigation release while s->sweep_active. Emits the motion request. */
void width_sweep_step_locked(WidthSweep *w, RobotState *s, uint32_t now, MotionRequest *out);
/* Motion-task gate: active sweep, same epoch, healthy, bounded wheel targets. */
bool width_sweep_motion_permitted_locked(const RobotState *s, uint32_t now, int left, int right);
/* Computes the published width from the two edges (mm); exposed for tests. */
int32_t width_sweep_width_mm(const int32_t edge_x_mm[2], const uint16_t edge_cm[2]);
/* Applies the bench calibration to a geometric width (mm). */
int32_t width_sweep_calibrated_mm(int32_t geometric_mm);

#if ROBOT_WIDTH_SWEEP
/* Navigation-task entry: starts queued requests and steps an active sweep.
 * Returns true when the sweep owns this release (caller skips other logic). */
bool robot_width_sweep_navigation_locked(RobotState *s, uint32_t now, MotionRequest *out);
#endif
#endif
