#ifndef ROBOT_OBSTACLE_BYPASS_CONFIG_H
#define ROBOT_OBSTACLE_BYPASS_CONFIG_H
/* Obstacle bypass after the width probe (obstacle_bypass.c,
 * docs/OBSTACLE_BYPASS.md). True millimetres unless it says "encoder".
 * Turn and odometry calibration come from the width probe
 * (width_probe_config.h, and the probe's learned 90 deg command). */
#include "width_probe_config.h"
#include "robot_hardware.h"

/* ---- Chassis (plan view, origin = middle of the wheel axle) ------------- */
#define BP_SENSOR_FWD_MM 78                 /* sonar face ahead of the axle */
#define BP_IR_FORWARD_MM WP_IR_FORWARD_MM   /* IR line sensors ahead of the axle (122) */
/* The two line sensors (21 Nov, checked on the dashboard): "Right IR" is the
 * MIDDLE module, on the car's centre line; "Left IR" is the module to the
 * car's physical RIGHT of it (the wiring is mirrored, like the turns). The
 * line follower rides with the tape under the middle one (LINE_RIGHT =
 * straight on). Measured 21 Nov: 3.5 cm centre to centre. */
#ifndef BP_IR_SPACING_MM
#define BP_IR_SPACING_MM 35
#endif
#ifndef BP_BODY_FRONT_MM
#define BP_BODY_FRONT_MM 150                /* axle to the front-most point (sonar head) */
#endif
#define BP_HALF_BODY_MM ((int32_t)(ROBOT_BODY_WIDTH_MM / 2U))
/* Radius the farthest body corner sweeps in an on-the-spot turn:
 * sqrt(150^2 + 80^2) = 170. */
#define BP_SWING_MM 170
#if BP_SWING_MM * BP_SWING_MM < BP_BODY_FRONT_MM * BP_BODY_FRONT_MM + (ROBOT_BODY_WIDTH_MM / 2U) * (ROBOT_BODY_WIDTH_MM / 2U)
#error "BP_SWING_MM is smaller than the body corner radius: recompute it"
#endif

/* ---- Route ------------------------------------------------------------- */
/* Car centre to the box side while passing it. The car turns on the spot
 * beside the box (or just past its far corner) to look at it, so this must
 * clear the swing circle: 170 + 60. The unseen sideways slide (0.5-3 cm over
 * a few moves) and the edge error (1-2 cm) come straight off that 6 cm
 * (sim: 2.5 cm left with 8 mm slide per turn). Body to box while driving
 * past: 230 - 80 = 15 cm. */
#ifndef BP_LANE_MM
#define BP_LANE_MM 230
#endif
#if BP_LANE_MM < BP_SWING_MM + 20
#error "BP_LANE_MM must clear the turn swing"
#endif
/* Box depth is neither known nor guessed. The first look at the box side is
 * taken with the sonar BP_PEEK_PAST_MM past the face plane (so a box of any
 * depth is still beside it), then every BP_PEEK_STEP_MM until a look is
 * clear. Each look that still sees the box costs two on-the-spot turns; a
 * shorter step rejoins sooner after the box but turns more. */
#define BP_PEEK_PAST_MM 60      /* first look: sonar this far past the face (30 until 21 Nov: at
                                   30 the beam could miss past the front corner) */
#define BP_PEEK_STEP_MM 100     /* box side still there: go this much further and look again */
#define BP_PEEK_BAND_MM 150     /* a look reading up to lane - sonar offset + this is the box side
                                   (lane 230: 15 cm expected, anything up to 29 cm counts) */
#define BP_PEEKS_MAX 12U
/* The first look is taken with the sonar just past the face, so the box side
 * must be there. A clear reading there means the car is off square (21 Nov
 * 19:19: ~15 deg off, the flat side bounced the ping away). Square-up: turn
 * +1, +2, -1, -2 steps from that heading, reading at each; the shortest echo
 * is the squarest, and the car keeps that heading as its square. (Keeping the
 * first heading that echoed was ~10 deg wrong in the sim near the front
 * corner.) No echo at all: back to the first heading; the look still does not
 * count as clear (BP_FIRST_LOOK_TRUSTED 0), one normal step on. */
#ifndef BP_SQUARE_TRIES
#define BP_SQUARE_TRIES 4U
#endif
#define BP_SQUARE_STEP_CD 1000
#ifndef BP_FIRST_LOOK_TRUSTED
#define BP_FIRST_LOOK_TRUSTED 0
#endif
#define BP_ALONG_MAX_MM 1000    /* axle travel past the start before giving up */
/* A look that still sees the box measures the real gap to its side
 * (reading + sonar offset). The car slides 0.5-3 cm unseen per few turns,
 * and each look adds two turns: if the gap has shrunk by more than
 * BP_LANE_FIX_MM, the car backs straight away from the box (it is facing
 * it) to restore the lane, before turning back. No extra turns. */
#define BP_LANE_FIX_MM 10
#define BP_BACKOFF_MAX_MM 80
/* Probe off (or a box seen without one): assumed near-edge offset. */
#define BP_DEFAULT_EDGE_MM 120
#define BP_DEFAULT_SIDE 0       /* side 0 = width probe side 0 (planner-positive turn, the car's right) */
#define BP_SIDE_TIE_MM 10       /* edges this close: take side 0 */
/* Nothing nearer than this ahead when the bypass starts: the box has gone,
 * resume line following. */
#define BP_FACE_MAX_MM 450

/* ---- Room checks before each leg --------------------------------------- */
/* A leg of length L needs a forward reading of at least L + this (sonar to
 * nose, plus margin), or no echo at all. */
#define BP_NOSE_GAP_MM (BP_BODY_FRONT_MM - BP_SENSOR_FWD_MM + 50)

/* ---- Rejoining the line ------------------------------------------------ */
/* Back to the line: straight in (90 deg) from the second clear look. That
 * look is BP_PAST_MM after the first clear one, so the box's back corner is
 * at least that far behind the car's centre: half width + 4 cm. */
#define BP_PAST_MM (BP_HALF_BODY_MM + 40)
/* The confirming look (and the way in) stops this short of square, angled
 * forward, away from the box: turn errors tilting the car back toward the
 * box (4 % uneven turns: ~4 deg per look) cannot swing its side into the
 * corner. Costs u x tan(10 deg), ~5 cm of tape. The box side still echoes
 * 10 deg off square. */
#define BP_IN_TILT_CD 1000
/* Window for the tape on the way in. Each look is a turn in and a turn
 * back; uneven left/right turns leave a few degrees per look. The crossing
 * angle measured at the tape corrects the heading. */
/* 21 Nov 18:46: the car drove over the tape on the way in without counting
 * it (log: no crossing in the window), most likely because it came under the
 * IR earlier than the estimate allowed (start off the tape, unseen slide).
 * With one line on the track, the first tape on the way in is taken. */
#define BP_LINE_EARLY_MM 1000   /* accept the tape this much before the expected point... */
#define BP_LINE_EARLY_PERCENT 35 /* ...or this share of it, whichever is larger */
#define BP_LINE_EXTRA_MM 150    /* keep driving this far past it... */
#define BP_LINE_EXTRA_PERCENT 50 /* ...plus this share of it, before giving up */
#define BP_LINE_CONFIRM_TICKS 2U /* consecutive 20 ms dark readings for a sensor to count */
/* 24 Nov 14:56: the way in ended 40.8 cm in without reading the tape (window
 * 17.1 cm + extra) and the bypass stopped. Once the box is cleared, keep
 * driving straight in until an IR reads the tape, however far: no window,
 * no bypass timeout. Each drive is one more BP_LINE_SEEK_CHUNK_MM leg. The
 * robot's own safety stop still guards the front. 0 = old window. */
#ifndef BP_LINE_SEEK_FOREVER
#define BP_LINE_SEEK_FOREVER 1
#endif
#define BP_LINE_SEEK_CHUNK_MM 300
/* Crossing angle from the two IR sensors: they sit 2 x 15 mm apart across
 * the car, so on a path at angle A to the tape one goes dark 30 / tan(A)
 * before the other (0 when square, 5 mm at 80 deg, the way in). Which one is first gives
 * the direction. The turn onto the line uses A, not the 90 deg commanded,
 * which takes out the heading error of the turns so far. */
#define BP_SECOND_MAX_MM 40     /* second sensor not dark this far after the first: use the commanded angle */
#define BP_CROSS_TOL_CD 2500    /* measured angle more than 25 deg from the commanded one: use the commanded one */
/* The car ends centred on the tape: the middle sensor ("Right IR") over
 * it, as the line follower rides. (21 Nov: handed over with the other
 * sensor on the tape, the follower steered and lost the line.) */
#define BP_VERIFY_DARK 3U       /* dark ticks, standing, aligned, within BP_VERIFY_WAIT_MS: hand over */
#define BP_VERIFY_WAIT_MS 600U
/* Not under the IR after the turn onto the line: turn +20 then -40 deg,
 * stopping as soon as an IR reads the tape. +-20 deg swings the IR (12 cm
 * ahead of the axle) about 4 cm either way. 21 Nov, 16.2 cm box: the car
 * ended square to the line but ~2 cm beside it (the last 90 deg turn slid
 * it); +-8 deg (1.7 cm) just missed. The line follower then takes the
 * leftover heading error. */
#define BP_SEARCH_CD 2000

/* ---- Motion ------------------------------------------------------------ */
#define BP_TURN_DCMS WP_TURN_DCMS
#define BP_DRIVE_DCMS WP_DRIVE_DCMS
#define BP_PRE_MOVE_MS WP_PRE_TURN_MS /* stand still this long before each move */
#define BP_SETTLE_MS WP_SETTLE_MS     /* standing: let the rolling sonar median refill */
#define BP_SAMPLES 3U
#define BP_RANGE_WAIT_MS 2500U
#define BP_TIME_LIMIT_MS 150000U
#define BP_MAX_LEG_MM 1100      /* longest single drive (motion gate) */
#endif
