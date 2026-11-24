#ifndef ROBOCAR_OBSTACLE_BYPASS_H
#define ROBOCAR_OBSTACLE_BYPASS_H
/* Drive round the box after the width probe and rejoin the line
 * (docs/OBSTACLE_BYPASS.md).
 *
 * Pure logic, like width_probe.c: reads a RobotState snapshot, writes
 * MotionRequests, owns no hardware. navigation_logic.c calls
 * obstacle_bypass_step() every 20 ms in NAV_BYPASS.
 *
 * Frame: the planner frame of the width probe. Side 0 is the side a
 * planner-positive turn faces (the car's right, WP_SIDE0_IS_RIGHT); "u" is
 * the sideways offset from the line toward the side being passed. */
#include "robot_state.h"
#include "motion_plan.h"
#include "obstacle_bypass_config.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    BP_IDLE,
    BP_LOOK,       /* standing, facing the box: is it still there, how far */
    BP_TURN_OUT,   /* 90 deg toward the side; then: room for the side-step? */
    BP_SIDE,       /* side-step out to the lane */
    BP_TURN_AHEAD, /* back to the line heading; then: room alongside? */
    BP_ALONG,      /* alongside the box, to the first look */
    BP_TURN_IN,    /* 90 deg toward the line; then: look at the box side */
    BP_TURN_BACK,  /* box side still there: back to the line heading; then: room? */
    BP_STEP,       /* a step further along */
    BP_TURN_DIAG,  /* not used (was: 45 deg back for a diagonal); kept so state numbers stay */
    BP_DIAG,       /* straight in toward the line until the IR reads the tape */
    BP_CREEP,      /* on until the axle is over the tape */
    BP_ALIGN,      /* 45 deg onto the line; then: tape under the IR? */
    BP_SEARCH,     /* small turns to find the tape under the IR */
    BP_DONE,
    BP_FAILED,
    BP_BACKOFF,    /* look saw the box nearer than the lane: back away from it, then turn back */
    BP_SQUARE      /* first look clear: small turns to find the box side, keep the squarest */
} ObstacleBypassState;

typedef enum
{
    BPR_NONE,
    BPR_OK,            /* back on the line */
    BPR_GONE,          /* nothing ahead any more: line following resumed */
    BPR_NO_ROOM_SIDE,  /* something beside the car on both sides */
    BPR_NO_ROOM_AHEAD, /* something ahead in the lane (or on the way back) */
    BPR_TOO_LONG,      /* box side still there after BP_ALONG_MAX_MM / BP_PEEKS_MAX looks */
    BPR_NO_LINE,       /* the tape was not found on the way back */
    BPR_RANGE,         /* sonar stopped giving readings */
    BPR_TIMEOUT,       /* whole bypass took too long */
    BPR_STOPPED,       /* mission stopped: GP21, safety stop or motion fault */
    BPR_LOST_LINE      /* tape crossed but not under the IR after turning onto it */
} ObstacleBypassReason;

/* Inputs from the width probe (or defaults when it did not run). */
typedef struct
{
    bool edges_known;
    int32_t edge_mm[2];   /* per probe side: true edge offset from the probe start */
    int32_t width_mm;     /* 0 unknown */
    int32_t y_mm;         /* car offset from the probe start now (+ = side 0) */
    int32_t turn90_ddeg;  /* planner command for a real 90 deg turn */
    int32_t odom_permille; /* true mm per 1000 encoder mm */
} ObstacleBypassInput;

/* One record per event, for the diagnostics log (operations 50..54 / 55, 56, 60..62). */
typedef struct
{
    uint8_t seq;   /* increments with every record */
    uint8_t kind;  /* 0 setup (a 90 deg turn command 0.1 deg, b odometry permille, c start offset mm,
                        + = side 0); sent first
                      0 square-up: d = try 1..4 (a heading offset 0.1 deg, b reading, c limit, flag 1 = echo);
                        d = 9: kept (a offset, b reading)
                      1 start (a side-step, b face range, c first look past the start, d near edge, flag edges known)
                      2 room refused (a needed, b reading, c state, flag 1 = trying the other side)
                      3 look at the box side (a axle past the start, b reading, c limit, d look number
                        (+100: second clear look in a row, going in), flag 1 = box still there)
                      4 tape crossed (a driven in to the first sensor, b expected, c crossing angle used
                        (0.1 deg, 900 = square; 0 = not measured, square assumed), d forward-side sensor's
                        rise minus the other's (mm, = 30 / tan A), flag 1 = dark readings ignored before the window)
                      5 done (a reason, b seconds, c lane offset, d axle past the start, flag 1 = search used)
                      7 way in ended without the tape (a readings taken, b Left IR dark readings,
                        c Right IR (middle) dark readings, d distance driven mm); sent just before 6
                      6 failed (a reason, b state, c axle past the start, d lane offset,
                        flag 1 = on the way in, dark was seen before the window and ignored);
                        "tape not found" instead: c = travel at the first dark reading (-1 none),
                        d = expected travel to the tape */
    uint8_t side;
    uint8_t flag;
    uint8_t turns; /* turns so far */
    int16_t a, b, c, d;
} ObstacleBypassLog;

typedef struct
{
    unsigned int state : 5;
    unsigned int reason : 4;
    unsigned int side : 1;
    unsigned int phase : 2;      /* 0 waiting to command, 1 moving, 2 standing after it */
    unsigned int settled : 1;
    unsigned int other_tried : 1;
    unsigned int edges_known : 1;
    unsigned int searched : 1;
    unsigned int pend_turn : 1;  /* pending motion is a turn (else a drive) */
    unsigned int early : 1;      /* way in: tape-like dark before the window, ignored */
    unsigned int clear_once : 1; /* the last look was clear: one more, BP_PAST_MM on, before going in */
    unsigned int stop_on_tape : 1; /* this turn: stop as soon as the IR reads dark */
    unsigned int seek_more : 1;  /* way in: past the window, still driving on for the tape */
    unsigned int rise_ok : 2;    /* way in: per sensor (bit 0 left, 1 right), dark seen in the window */
    uint8_t samples_n, verify_n, search_k, peeks, turns;
    uint8_t dark_n[2];           /* diagonal: consecutive dark ticks per sensor */
    int32_t rise_mm[2];          /* way in: travel where each sensor went dark */
    int32_t first_dark_mm;       /* way in: travel at the first dark reading of either sensor, -1 none */
    uint16_t in_ticks, in_dark[2]; /* way in: 20 ms readings taken, and dark ones per sensor (Left, Right IR) */
    int32_t cross_cd;            /* way in: crossing angle used for the turn onto the line */
    int32_t sq_cd, sq_best_cd;   /* square-up: heading offset now, and the one with the shortest echo (0.01 deg) */
    int32_t sq_best_mm;          /* square-up: shortest echo, -1 none */
    uint8_t sq_try;              /* square-up: tries made (BP_SQUARE_TRIES + 1: turning to the best) */
    int32_t in_cd;               /* last turn to face the line (0.01 deg): 90, or 90 - tilt for a confirming look */
    uint16_t samples[BP_SAMPLES];
    uint32_t start_ms, since_ms, wait_ms, sample_ts;
    int32_t pend_value;          /* pending motion: planner 0.1 deg, or true mm */
    int32_t edge_mm[2], width_mm;
    int32_t turn90_ddeg, odom_permille;
    int32_t u_mm;                /* estimate: axle offset from the line toward the side */
    int32_t x_mm;                /* estimate: axle travel along the line past the start */
    int32_t face_mm;             /* sonar to the face at the start */
    int32_t peek_x_mm;           /* first look position */
    int32_t enc0_mm;             /* encoder mean at the start of the drive */
    int32_t expect_mm;           /* diagonal: expected travel to the tape */
    ObstacleBypassLog log;
    ObstacleBypassLog hist[4];
} ObstacleBypass;

void obstacle_bypass_start(ObstacleBypass *b, const ObstacleBypassInput *in, uint32_t now_ms);
/* Inputs when no width probe result is available. */
void obstacle_bypass_default_input(ObstacleBypassInput *in);
ObstacleBypassState obstacle_bypass_step(ObstacleBypass *b, const RobotState *s, MotionRequest *request,
                                         uint32_t now_ms);
/* Record why a running bypass ended from outside (stop, fault). */
void obstacle_bypass_abort(ObstacleBypass *b, MotionRequest *request, unsigned reason, uint32_t now_ms);
/* Motion gate for task_motion.c while the bypass runs. */
bool obstacle_bypass_motion_ok(const RobotState *s, const MotionRequest *request, uint32_t now_ms);
bool obstacle_bypass_next_log(const ObstacleBypass *b, uint8_t *cursor, ObstacleBypassLog *out);
#endif
