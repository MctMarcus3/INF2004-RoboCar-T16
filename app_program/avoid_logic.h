#ifndef ROBOT_AVOID_LOGIC_H
#define ROBOT_AVOID_LOGIC_H
/* Adaptive obstacle bypass and line recovery ("probe and extend").
 *
 * The obstacle's size is unknown and the stopped scan cannot measure it, so
 * the route is not computed in advance. The car drives a rectangle around the
 * obstacle whose sides grow until the sonar, pointed squarely by turning the
 * car, shows the next lane empty:
 *
 *   sideways leg   step out, turn back to the original heading, look ahead.
 *                  Obstacle still there -> turn out again and step farther.
 *                  First clear look at sideways offset y: the near edge is
 *                  inside y, so go on to y + AVOID_LANE_MM and look again.
 *   alongside leg  drive past, turn toward the line, look across.
 *                  Obstacle still there -> turn back and step farther.
 *                  First clear look at x: the far end is behind x, so go on to
 *                  x + AVOID_BODY_PAST_MM (whole body past it) and look again.
 *   crossing leg   drive back to the line, stop on it, turn onto it, verify.
 *
 * The head cannot face sideways on this car (about 19 / 28 degrees of travel),
 * so "looking at the obstacle side" is done with the body. The car never
 * reverses except for one or two short steps when it stopped too close to
 * turn. Every straight leg keeps the live forward range gate; looks are taken
 * standing still. No I/O here: the navigation task calls avoid_step() on its
 * snapshot every 20 ms and commits the result. */
#include "robot_state.h"
#include "motion_plan.h"
#include "scan_profile.h"
#include "bypass_config.h"
#include <stdbool.h>
#include <stdint.h>

/* States. Sensors: S sonar probe (head held), F live forward range,
 * E encoders, C compass (IMU heading), L IR line sensors. */
typedef enum
{
    AV_IDLE,
    AV_ASSESS,      /* stopped. F: is the obstacle still there? */
    AV_SCAN,        /* stopped. S: coarse 30..150, then fine bearings */
    AV_PLAN,        /* stopped. decide continue / stop / reverse / left / right */
    AV_REVERSE,     /* E: short straight reverse because too close to turn */
    AV_TURN_OUT,    /* C/E: turn on the spot to face sideways */
    AV_LATERAL,     /* F,E: sideways leg to the next look position */
    AV_TURN_AHEAD,  /* C/E: turn on the spot to the original heading */
    AV_PEEK_AHEAD,  /* stopped. S: is the lane past the obstacle empty? */
    AV_ALONG,       /* F,E: leg alongside the obstacle */
    AV_TURN_IN,     /* C/E: turn on the spot to face the line */
    AV_PEEK_IN,     /* stopped. S: has the obstacle ended? is the way back empty? */
    AV_TURN_BACK,   /* C/E: not yet: turn to the original heading and go on */
    AV_CROSS,       /* F,E,L: drive back to the line */
    AV_LINE_CREEP,  /* F,E: bring the axle over the line */
    AV_TURN_ALIGN,  /* C/E: turn onto the line's direction */
    AV_LINE_VERIFY, /* stopped. L: line seen continuously */
    AV_LINE_SEARCH, /* C/E,L: bounded search turns and one short creep */
    AV_DONE,        /* handed back to line following */
    AV_FAILED       /* stopped; avoid_reason says why */
} AvoidState;
#define AV_STATE_COUNT 20U

typedef enum
{
    AVP_NONE,
    AVP_CONTINUE, /* obstacle gone: resume line following */
    AVP_STOP,     /* no route the observations support */
    AVP_LEFT,
    AVP_RIGHT,
    AVP_REVERSE   /* too close to turn: short reverse, then scan again */
} AvoidPlan;

/* What the motion gate (task_motion.c) and the watchdog (safety_task) allow.
 * Outside the bypass (AVG_NONE) the normal mission gate applies unchanged. */
typedef enum
{
    AVG_NONE,
    AVG_HOLD,   /* no motion; head may be off-axis, forward range not required */
    AVG_PIVOT,  /* on-the-spot rotation only; forward range not required */
    AVG_LEG,    /* bounded forward step with measured room: fresh range above the leg gate, or "nothing in range" */
    AVG_REVERSE /* one short straight reverse; forward range not required */
} AvoidGuard;

typedef enum
{
    AVR_NONE,
    AVR_OBSTACLE_GONE,     /* decision: continue */
    AVR_COMPLETED,         /* line reacquired, handed over */
    AVR_SWITCHED_SIDE,     /* note: first side was blocked or too wide */
    AVR_SCAN_INVALID,      /* stop: no confident sonar data at the obstacle */
    AVR_TOO_CLOSE,         /* stop: cannot turn and the reverse limit is used up */
    AVR_SIDES_BLOCKED,     /* stop: no side with room for the car */
    AVR_LATERAL_LIMIT,     /* stop: obstacle wider than the sideways limit */
    AVR_ALONG_LIMIT,       /* stop: obstacle longer than the travel limit */
    AVR_PEEK_LIMIT,        /* stop: too many looks without a clear route */
    AVR_RANGE_INVALID,     /* stop: no valid forward range for a leg */
    AVR_ROUTE_BLOCKED,     /* stop: the way back to the line is blocked */
    AVR_TURN_FAILED,       /* stop: turn timed out or ended off heading */
    AVR_MOTION_FAILED,     /* stop: stall, blocked primitive or wheels not stopping */
    AVR_PROBE_TIMEOUT,     /* stop: sonar/servo gave no batch */
    AVR_LINE_NOT_FOUND,    /* stop: bounded line search exhausted */
    AVR_TIME_LIMIT,        /* stop: bypass took too long */
    AVR_STOPPED            /* GP21, watchdog or other mission stop during the bypass */
} AvoidReason;
#define AVR_COUNT 18U

enum
{
    AVOID_PEEK_NONE,
    AVOID_PEEK_AHEAD,
    AVOID_PEEK_CROSSING,
    AVOID_PEEK_SIDEWAYS /* live forward range on the sideways leg, not a probe */
};

/* command_outcome diagnostics (opcode 3, outcome 3): operation selects the
 * item, the 16-bit sequence field carries the value. Decoded on the desktop
 * by telemetry_gui/bypass_status.py. */
enum
{
    AVOID_OP_STATE = 33,   /* state 5 | side 2 | plan 3 | guard 3 | confidence 2 */
    AVOID_OP_REASON = 34,  /* reason 5 | event sequence 8 | early line 1 */
    AVOID_OP_CLOSEST = 35, /* closest cm 9 | commanded bearing / 5 (6 bits) */
    AVOID_OP_WIDTH = 36,   /* width state 2 | upper bound cm 10 */
    AVOID_OP_SIDES = 37,   /* left evidence 3 | right evidence 3 */
    AVOID_OP_LATERAL = 38, /* odometry estimate mm + 2000 */
    AVOID_OP_ALONG = 39,   /* odometry estimate mm + 2000 */
    AVOID_OP_EDGE = 57,    /* near edge bracket: low cm 8 | high cm 8 (0 unknown) */
    AVOID_OP_END = 58,     /* obstacle length bracket: low cm 8 | high cm 8 */
    AVOID_OP_PEEK = 59     /* nearest echo cm 9 | class 2 | kind 2 */
};
#define AVOID_OP_COUNT 10U
/* Value for each of the ten items above, in that order (header-only so the
 * diagnostics module needs no other object file). */
static inline void avoid_status_words(const RobotState *s, uint16_t words[AVOID_OP_COUNT], uint8_t operations[AVOID_OP_COUNT])
{
    static const uint8_t ops[AVOID_OP_COUNT] = {AVOID_OP_STATE, AVOID_OP_REASON, AVOID_OP_CLOSEST, AVOID_OP_WIDTH,
                                                AVOID_OP_SIDES, AVOID_OP_LATERAL, AVOID_OP_ALONG, AVOID_OP_EDGE,
                                                AVOID_OP_END, AVOID_OP_PEEK};
    unsigned width_cm = (s->avoid_width_max_mm + 5U) / 10U;
    unsigned edge_lo = (s->avoid_edge_lo_mm + 5U) / 10U, edge_hi = (s->avoid_edge_hi_mm + 9U) / 10U;
    unsigned end_lo = s->avoid_end_lo_mm / 10U, end_hi = (s->avoid_end_hi_mm + 9U) / 10U;
    for (unsigned i = 0; i < AVOID_OP_COUNT; ++i) operations[i] = ops[i];
    words[0] = (uint16_t)(s->avoid_state | (s->avoid_side << 5U) | (s->avoid_plan << 7U) | (s->avoid_guard << 10U) |
                          (s->avoid_confidence << 13U));
    words[1] = (uint16_t)(s->avoid_reason | ((unsigned)s->avoid_event_seq << 5U) | (s->avoid_line_early << 13U));
    words[2] = (uint16_t)(s->avoid_closest_cm | ((s->avoid_closest_deg / 5U) << 9U));
    words[3] = (uint16_t)(s->avoid_width_state | ((width_cm > 800U ? 800U : width_cm) << 2U));
    words[4] = (uint16_t)(s->avoid_left | (s->avoid_right << 3U));
    words[5] = (uint16_t)(s->avoid_lateral_mm + 2000);
    words[6] = (uint16_t)(s->avoid_along_mm + 2000);
    words[7] = (uint16_t)((edge_lo > 255U ? 255U : edge_lo) | ((edge_hi > 255U ? 255U : edge_hi) << 8U));
    words[8] = (uint16_t)((end_lo > 255U ? 255U : end_lo) | ((end_hi > 255U ? 255U : end_hi) << 8U));
    words[9] = (uint16_t)(s->avoid_peek_cm | (s->avoid_peek_class << 9U) | (s->avoid_peek_kind << 11U));
}

typedef struct
{
    ScanBatch scan[SCAN_BEARING_COUNT];
    ScanProfile profile;
    uint32_t started_ms, since_ms, clear_since_ms;
    int32_t leg_left_mm, leg_right_mm; /* encoder readings at the start of the leg */
    int32_t leg_from_mm;               /* axis position at the start of the leg, true mm */
    int32_t lateral_mm, along_mm;      /* car centre from the line / axle past the stop point */
    int32_t lateral_goal_mm, along_goal_mm;
    int32_t lateral_blocked_mm, lateral_clear_mm; /* last blocked / first clear look; -1 none */
    int32_t along_blocked_mm, along_clear_mm;
    int32_t face_plane_mm;             /* obstacle near face, along coordinate */
    int32_t cross_expected_mm, cross_from_mm;
    uint16_t home_cd;                  /* compass heading at the obstacle stop */
    int16_t heading_ddeg;              /* commanded heading from home, physical left positive */
    uint16_t range_bad_ticks;          /* 20 ms ticks on a leg without a usable forward observation */
    uint8_t probe_seq;
    unsigned int state : 5;
    unsigned int phase : 3;
    unsigned int side_left : 1;
    unsigned int tried_other : 1;
    unsigned int home_valid : 1;
    unsigned int imu_turn : 1;
    unsigned int turn_dir_left : 1;
    unsigned int turn_fixes : 2;
    unsigned int peeks : 4;
    unsigned int peek_batches : 2;   /* batches taken for the current look */
    unsigned int peek_clear : 2;     /* clear batches so far */
    unsigned int scan_batches : 6;   /* bound on batches in one stopped scan */
    unsigned int rescan : 1;         /* the one repeat scan after an inconclusive one is used */
    unsigned int side_chosen : 1;
    unsigned int far_blocks : 1;     /* the last crossing look was blocked from beyond the line */
    unsigned int reverses : 2;
    unsigned int line_ticks : 3;
    unsigned int line_found : 1;
    unsigned int search_step : 3;
    unsigned int search_round : 2;
    unsigned int scan_deg : 8;
    unsigned int imu_lost_ticks : 5;
} AvoidCore;

enum
{
    AVOID_RUNNING,
    AVOID_FOLLOW, /* hand back to line following (bypass complete, or obstacle gone) */
    AVOID_FAILED  /* stopped; s->avoid_reason holds the reason */
};
/* Call once when the car has been told to stop for an obstacle. */
void avoid_begin(AvoidCore *a, RobotState *s, uint32_t now);
/* One 20 ms navigation release. Writes the motion request and the avoid_ and
 * probe_ fields of the snapshot. */
unsigned avoid_step(AvoidCore *a, RobotState *s, MotionRequest *request, uint32_t now);
/* Mission stopped for another reason while the bypass was active. */
void avoid_abort(AvoidCore *a, RobotState *s, unsigned reason);
/* Clears the request fields when the mission is not running. */
void avoid_idle(AvoidCore *a, RobotState *s);
/* Which top-level navigation state the current bypass state belongs to
 * (NAV_SCAN, NAV_BYPASS or NAV_RECOVERY). */
unsigned avoid_nav_state(const AvoidCore *a);

/* Motion-task gate for the bypass guards. Health conditions shared with the
 * mission gate (running, no safety stop, sonar and servo healthy, navigation
 * fresh) are checked here too; encoder feedback and stall by the caller. */
bool avoid_motion_permitted(const RobotState *s, uint32_t now, const MotionRequest *request);
/* Watchdog: true when the forward-range stop must not fire (head deliberately
 * off-axis or an on-the-spot turn beside the obstacle). */
bool avoid_range_exempt(const RobotState *s);
/* Watchdog on a bypass leg: the forward observation supports travel. */
bool avoid_leg_range_ok(const RobotState *s, uint32_t now);
#endif
