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
#define SWEEP_TURN_RIGHT_PASS_DDEG 300 /* turn left 30 deg, head right, reverse -> sensor moves right */
#define SWEEP_TURN_LEFT_PASS_DDEG 300  /* turn right 30 deg, head left, reverse -> sensor moves left.
                                          40 deg lost the face echo early on the bench (11 Nov). */
#define SWEEP_HEAD_RIGHT_DEG 30U       /* commanded head angle for the right-edge pass */
#define SWEEP_HEAD_LEFT_DEG 150U       /* commanded head angle for the left-edge pass */
#define SWEEP_REVERSE_DCMS 60          /* 6 cm/s while sampling (about 2 mm lateral per ping) */
#define SWEEP_MOVE_DCMS 100            /* return leg; same as manual straight driving */
#define SWEEP_TURN_DCMS 60
#define SWEEP_MAX_REVERSE_MM 480
#define SWEEP_RETURN_SHORT_MM 5 /* 15 crept the robot back ~2.5 cm per sweep */
#define SWEEP_HEAD_SETTLE_MS 600U
#define SWEEP_LIMIT_MS 45000U
/* Encoder feedback may glitch invalid briefly (seen 11 Nov mid-sweep); the
 * motion task already stops the wheels while invalid. Abort only if it stays
 * invalid longer than this. */
#define SWEEP_ENCODER_GRACE_MS 300U
#define SWEEP_MIN_START_CM 15U
#define SWEEP_MAX_START_CM 45U /* longer starts give longer, less consistent echo tails */
/* Echo tail past the true edge, as a fraction of range (per mille). The edge is
 * the onset of the corner echo, which the 11 Nov hand test put 0.1-0.6 cm past
 * the true edge at 30 cm -> about 12/1000. Refit from repeated runs. */
#define SWEEP_TAIL_PERMILLE 12
/* Fitted face reference. The face reading changes linearly with the sensor's
 * forward position while backing away (slope about -1 if odometry is exact;
 * calibration error or a small face tilt changes it). The reference is a
 * least-squares line through the last SWEEP_MEDIAN_PINGS face pings, slope
 * clamped to -1.6..-0.4 (-1 when their span is under 15 mm). Past the edge the
 * corner echo reads 3-13 cm long, as a step or over a few pings. A ping is:
 *   face        if reading - predicted is within -SWEEP_FACE_BELOW_MM..+SWEEP_FACE_ABOVE_MM;
 *   past-edge   if reading - predicted >= SWEEP_STEP_MM, or a clean no-return;
 *   ambiguous   otherwise (counts as not-past, never feeds the fit).
 * A clearly nearer reading restarts the reference (the mirror echo is nearest).
 * A fixed slope (previous median rule) drifted with the 16 % encoder error. */
#define SWEEP_MEDIAN_PINGS 8U
#define SWEEP_FACE_BELOW_MM 40
#define SWEEP_FACE_ABOVE_MM 10 /* one sonar cm; a corner rise must not feed the median */
#define SWEEP_STEP_MM 30
/* The edge zone alternates face and background echoes for a few cm, and
 * objects beside the box can add isolated stray echoes. An edge needs 2
 * background echoes in a row or 3 within the last 5 classified pings, and is
 * placed at the first background of that run; none counts before
 * SWEEP_MIN_FACE_PINGS face echoes. (2-of-4 gave false early left edges.) */
#define SWEEP_MIN_FACE_PINGS 6U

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
    int32_t face_x_mm, bg_x_mm;  /* sensor lateral at last face / first background ping */
    /* Last 5 classified pings (aligned with history bits): lateral position,
     * and the last face lateral/reading before each. */
    int32_t cls_x_mm[5], cls_face_x_mm[5];
    uint16_t cls_face_cm[5];
    int16_t face_y_mm[SWEEP_MEDIAN_PINGS]; /* recent face pings: sensor forward position */
    int16_t face_c_mm[SWEEP_MEDIAN_PINGS]; /* and reading, mm (ring) */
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
} WidthSweep;

/* Start a sweep for the queued diagnostic request if every precondition holds.
 * Returns false and finishes the request (status set) when it cannot start. */
bool width_sweep_start_locked(WidthSweep *w, RobotState *s, uint32_t now);
/* One 20 ms navigation release while s->sweep_active. Emits the motion request. */
void width_sweep_step_locked(WidthSweep *w, RobotState *s, uint32_t now, MotionRequest *out);
/* Motion-task gate: active sweep, same epoch, healthy, bounded wheel targets. */
bool width_sweep_motion_permitted_locked(const RobotState *s, uint32_t now, int left, int right);
/* Computes the published width from the two edges (mm); exposed for tests. */
int32_t width_sweep_width_mm(const int32_t edge_x_mm[2], const uint16_t edge_cm[2]);

#if ROBOT_WIDTH_SWEEP
/* Navigation-task entry: starts queued requests and steps an active sweep.
 * Returns true when the sweep owns this release (caller skips other logic). */
bool robot_width_sweep_navigation_locked(RobotState *s, uint32_t now, MotionRequest *out);
#endif
#endif
