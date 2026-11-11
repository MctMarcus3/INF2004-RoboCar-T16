#ifndef ROBOT_BYPASS_CONFIG_H
#define ROBOT_BYPASS_CONFIG_H
/* Adaptive obstacle bypass (avoid_logic.c): geometry and tuning.
 *
 * Every length is TRUE millimetres unless it says "encoder". Items marked
 * MEASURE are placeholders taken from earlier estimates in this repository,
 * not calibrated values: measure them on the chassis and edit them here.
 * docs/ADAPTIVE_BYPASS.md explains where each one enters the geometry. */
#include "robot_hardware.h"
#include "width_sweep.h" /* bench-measured odometry scale, turn sign, sonar offset */

/* ---- Chassis (plan view, origin = midpoint of the wheel axle) ---------- */
/* Sonar transducer face ahead of the axle. Measured 75..80 mm (11 Nov). */
#define AVOID_SENSOR_FORWARD_MM SWEEP_SENSOR_FORWARD_MM
/* MEASURE: axle to the front-most point of the car (bumper or sonar head). */
#ifndef AVOID_BODY_FRONT_MM
#define AVOID_BODY_FRONT_MM 150
#endif
/* MEASURE: axle to the rear-most point of the car (castor, battery, wires). */
#ifndef AVOID_BODY_REAR_MM
#define AVOID_BODY_REAR_MM 50
#endif
/* Half the widest part of the car. ROBOT_BODY_WIDTH_MM (160) is still marked
 * "provisional envelope" in robot_hardware.h: MEASURE it there. */
#define AVOID_BODY_HALF_WIDTH_MM ((int)(ROBOT_BODY_WIDTH_MM / 2U))
/* MEASURE: IR line sensors ahead of the axle (same unmeasured 60 mm the fixed
 * bypass used). Sets how far the car creeps so the axle sits on the line. */
#ifndef AVOID_IR_FORWARD_MM
#define AVOID_IR_FORWARD_MM 60
#endif
/* Radius of the circle the farthest body corner sweeps in an on-the-spot
 * turn: sqrt(max(front, rear)^2 + half_width^2), rounded up. 150/80 -> 170.
 * RECOMPUTE when the three numbers above change (checked below). */
#ifndef AVOID_SWING_MM
#define AVOID_SWING_MM 170
#endif
#if AVOID_SWING_MM * AVOID_SWING_MM < AVOID_BODY_FRONT_MM * AVOID_BODY_FRONT_MM + (ROBOT_BODY_WIDTH_MM / 2U) * (ROBOT_BODY_WIDTH_MM / 2U) || \
    AVOID_SWING_MM * AVOID_SWING_MM < AVOID_BODY_REAR_MM * AVOID_BODY_REAR_MM + (ROBOT_BODY_WIDTH_MM / 2U) * (ROBOT_BODY_WIDTH_MM / 2U)
#error "AVOID_SWING_MM is smaller than the body corner radius: recompute it"
#endif

/* ---- Safety margins ---------------------------------------------------- */
#define AVOID_MARGIN_MM 50       /* body side to obstacle while driving straight past it */
#define AVOID_PIVOT_MARGIN_MM 30 /* swing circle to obstacle while turning on the spot */
/* Car centre line to the obstacle surface it passes. The car turns on the spot
 * beside the obstacle to look at it, so the swing circle sets this, not the
 * half width: max(80 + 50, 170 + 30) = 200 mm. */
#define AVOID_LANE_MM \
    ((AVOID_SWING_MM + AVOID_PIVOT_MARGIN_MM) > (AVOID_BODY_HALF_WIDTH_MM + AVOID_MARGIN_MM) \
         ? (AVOID_SWING_MM + AVOID_PIVOT_MARGIN_MM) : (AVOID_BODY_HALF_WIDTH_MM + AVOID_MARGIN_MM))
/* Once the sonar axis has passed the end of the obstacle, the car must go
 * this much farther before its whole width (plus margin) is past it too. */
#define AVOID_BODY_PAST_MM (AVOID_BODY_HALF_WIDTH_MM + AVOID_MARGIN_MM)

/* ---- Servo head: commanded angle is NOT the acoustic direction --------- */
/* Commanded 30 / 150 turned the head only about 19 deg right / 28 deg left of
 * forward (overhead photos, 11 Nov; a camera estimate, not a protractor
 * measurement). MEASURE with docs/servo-angle-template.svg. Used only to label
 * profile bearings and for the width upper bound; no motion depends on it. */
#define AVOID_HEAD_RIGHT_CMD_DEG 30
#define AVOID_HEAD_LEFT_CMD_DEG 150
#ifndef AVOID_HEAD_RIGHT_PHYS_DEG
#define AVOID_HEAD_RIGHT_PHYS_DEG 19
#endif
#ifndef AVOID_HEAD_LEFT_PHYS_DEG
#define AVOID_HEAD_LEFT_PHYS_DEG 28
#endif
/* MEASURE: half angle over which a flat wall square to the sensor still
 * returns its mirror echo (stand the car square to a wall at 20-25 cm, sweep
 * the head, note where the echo is lost, convert with the travel above).
 * 22 is inferred from the 11 Nov box scans (left drop-out at commanded
 * 140-145), not measured against a wall. A drop-out must lie this far plus
 * the margin from forward before it says anything about an edge. */
#ifndef AVOID_BEAM_HALF_DEG
#define AVOID_BEAM_HALF_DEG 22
#endif
#define AVOID_BEAM_MARGIN_DEG 5
/* Servo settling before the first ping at a new bearing: base + per degree of
 * commanded travel. The mission scan used 60 + 2/deg, which pinged while the
 * head was still ringing after a 30 deg step. */
#define AVOID_SETTLE_BASE_MS 180U
#define AVOID_SETTLE_PER_DEG_MS 4U
#define AVOID_PROBE_PINGS 5U /* pings per settled bearing (60 ms apart) */

/* ---- Scan classification ----------------------------------------------- */
#define AVOID_OBSTACLE_MAX_CM 45U /* a return this near in the forward sector is "the obstacle" */
#define AVOID_SAME_FACE_CM 4U     /* +/- band around the nearest return: same mirror echo */
#define AVOID_BACKGROUND_JUMP_CM 8U /* farther than nearest + this: something else / background */
#define AVOID_CLEAR_CM 35U        /* forward range above this on the re-check: obstacle has gone */
#define AVOID_SIDE_BLOCK_CM 45U   /* a second object this near on one side: that side is blocked */

/* ---- Route limits (confined demonstration area) ------------------------ */
#define AVOID_LATERAL_FIRST_MM 100 /* first sideways step before looking ahead again */
#define AVOID_LATERAL_STEP_MM 60   /* later sideways steps while the lane ahead is blocked */
#ifndef AVOID_LATERAL_MAX_MM
#define AVOID_LATERAL_MAX_MM 500   /* never move the car centre farther than this from the line */
#endif
#define AVOID_ALONG_STEP_MM 120    /* step between "has it ended?" checks */
#ifndef AVOID_ALONG_MAX_MM
#define AVOID_ALONG_MAX_MM 1200    /* axle travel past the stop point before giving up */
#endif
#define AVOID_PEEK_LIMIT 14U       /* look-and-decide checks per bypass (both legs together) */
#define AVOID_TIME_LIMIT_MS 180000U
#define AVOID_REVERSE_STEP_MM 60   /* "reverse and reattempt": one short straight step back */
#define AVOID_REVERSE_LIMIT 2U     /* at most this many steps (12 cm in total) */
#define AVOID_REVERSE_MAX_ENCODER_MM 90 /* motion gate: longest single reverse it will permit */

/* ---- Ranges used while moving ------------------------------------------ */
/* Bypass legs are bounded steps, each preceded by a standing forward
 * measurement: a leg of length L starts only if the measured free distance is
 * at least L + AVOID_NOSE_GAP_MM (or nothing is in range), so a fixed object
 * cannot be reached. That lets a leg run closer than the 25 cm gate used for
 * open-ended line following, which matters in a confined area. */
#define AVOID_NOSE_GAP_MM (AVOID_BODY_FRONT_MM - AVOID_SENSOR_FORWARD_MM + 78) /* sonar range left at the end of a leg: nose + 78 mm */
#define AVOID_MIN_STEP_MM 30     /* shorter than this is not worth a move: blocked */
#define AVOID_LEG_STOP_CM 12U    /* navigation stops a leg here (something came closer than measured) */
#define AVOID_LEG_GATE_CM 11U    /* motion gate: a bypass leg needs a fresh range above this */
#define AVOID_LEG_WATCHDOG_CM 10U /* watchdog: at or below this on a leg stops the mission */
#define AVOID_FACE_BAND_MM 150   /* looking ahead: a return up to this far beyond the known face
                                    distance is still that obstacle (corner echoes read long) */
#define AVOID_AHEAD_MIN_MM (AVOID_NOSE_GAP_MM + 100) /* looking ahead: anything this near blocks the lane */
/* Looking back across: the way must be empty to this far past the line, which
 * is what the crossing leg and the creep onto the line need under the rule
 * above (sonar 78 mm past the line after the creep, plus the nose gap). */
#define AVOID_CROSS_BEYOND_MM (AVOID_SENSOR_FORWARD_MM + AVOID_NOSE_GAP_MM)

/* ---- Motion ------------------------------------------------------------ */
#define AVOID_LEG_DCMS 70   /* 7 cm/s straight legs (10 cm/s starts tripped the IMU impact flag) */
#define AVOID_CREEP_DCMS 50
#define AVOID_TURN_DCMS 50  /* wheel speed for compass-closed turns */
#define AVOID_ENCODER_TURN_DCMS 60
#define AVOID_SPEED_LIMIT_DCMS 80 /* motion gate cap for bypass turns and reverses */
/* Compass-closed turns (IMU heading relative to the heading at the obstacle
 * stop), as in the width sweep. Set to 0 to always use encoder turns. */
#ifndef AVOID_USE_IMU_TURNS
#define AVOID_USE_IMU_TURNS 1
#endif
#define AVOID_TURN_COAST_CD 100   /* stop this early: the body coasts about 1 deg */
#define AVOID_TURN_TOLERANCE_CD 300
#define AVOID_TURN_TIMEOUT_MS 7000U
#define AVOID_TURN_FIXES 2U       /* correction turns allowed after the first stop */
/* Encoder fallback: planner units for a physical 90 deg (existing bench value,
 * CHECK on the floor; only used when the compass is not valid). */
#define AVOID_TURN_90_DDEG 830

/* ---- Line recovery ----------------------------------------------------- */
#define AVOID_LINE_EARLY_MM 80       /* accept the line this much before the expected point... */
#define AVOID_LINE_EARLY_PERCENT 30  /* ...or this share of the sideways offset, whichever is larger */
#define AVOID_LINE_EXTRA_MM 150      /* keep looking this far past the expected point */
#define AVOID_LINE_CONFIRM_TICKS 2U  /* consecutive 20 ms sightings to stop on the line */
#define AVOID_LINE_VERIFY_TICKS 5U   /* consecutive sightings, stationary and aligned, to hand over */
#define AVOID_LINE_SEARCH_DDEG 150   /* search turns: +/-15 then +/-30 deg about the line heading */
#define AVOID_LINE_SEARCH_CREEP_MM 40
#define AVOID_LINE_SEARCH_ROUNDS 2U

/* ---- Timeouts ----------------------------------------------------------- */
#define AVOID_PROBE_TIMEOUT_MS 3000U /* one settled batch of pings */
#define AVOID_RANGE_WAIT_MS 2500U    /* fresh forward range after the head recentres */
#define AVOID_STOP_WAIT_MS 1500U     /* wheels reported stopped */
#endif
