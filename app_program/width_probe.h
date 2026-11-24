#ifndef ROBOCAR_WIDTH_PROBE_H
#define ROBOCAR_WIDTH_PROBE_H
/* Obstacle width by side-stepping (docs/WIDTH_PROBE.md).
 *
 * Pure logic: reads a RobotState snapshot, writes MotionRequests, owns no
 * hardware. The navigation task calls width_probe_step() every 20 ms while
 * the car is stopped in front of an obstacle.
 *
 * Inputs used: front_distance_cm / range_valid / range_timestamp_ms (head
 * at 90), motion_sequence / motion_busy / motor_stopped / motion_failed,
 * left/right_distance_mm (encoder mm), sweep_imu_ok / sweep_imu_heading_cd
 * (compass, filled by the navigation task). */
#include "robot_state.h"
#include "motion_plan.h"
#include "width_probe_config.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    WP_IDLE,
    WP_BASELINE, /* stopped, facing the obstacle: reference range */
    WP_APPROACH, /* driving straight toward the face, to WP_TARGET_RANGE_MM */
    WP_TURN,     /* turning on the spot to turn_goal_cd */
    WP_PATH,     /* facing sideways: is there room for the step? */
    WP_DRIVE,    /* driving the side-step */
    WP_MEASURE,  /* square to the face again: one median range */
    WP_DONE,
    WP_FAILED,
    WP_BACKOFF, /* driving straight back to the start range after the side-steps crept */
    WP_LINECHK, /* facing the box on the line: small wiggle to find the tape under the IR sensors */
    WP_REFIND,  /* no echo after a turn back: small turns on the spot to find the face again */
    WP_HOME     /* tape home: facing sideways, sweeping the IR across the tape / driving onto it */
} WidthProbeState;

typedef enum
{
    WPR_NONE,
    WPR_OK,
    WPR_NO_FACE,       /* nothing in range ahead at the start */
    WPR_TOO_CLOSE,     /* face nearer than WP_MIN_FACE_MM */
    WPR_PATH_BLOCKED,  /* something beside the car where it would step */
    WPR_NO_EDGE,       /* face still there at WP_MAX_LATERAL_MM */
    WPR_MOTION,        /* a turn or drive failed / stalled */
    WPR_TURN,          /* lost the face on the first side-step: not facing the box after the turn back */
    WPR_RANGE,         /* sonar stopped publishing */
    WPR_TIMEOUT,       /* whole probe took too long */
    WPR_MOVES,         /* too many side-steps */
    WPR_STOPPED,       /* mission stopped during the probe: GP21, safety stop or motion fault */
    WPR_NEARER         /* something much nearer than the face in front of the car (or car turned toward the box) */
} WidthProbeReason;

#define WP_NO_HEADING (-32000)
/* Why a tape crossing was not used (kind 7 records with off_face = 1). */
enum
{
    WP_TAPE_REJ_SPAN = 1,     /* one sensor's dark stretch not tape-sized: range = its middle, expect = its length */
    WP_TAPE_REJ_GRAZE = 2,    /* dark began before the turn back and ended in it: range = end, expect = motion it began in */
    WP_TAPE_REJ_ONE = 3,      /* only one sensor crossed in this move: range = its middle */
    WP_TAPE_REJ_TOO_BIG = 4,  /* correction larger than the slide allows: range = correction, expect = limit */
    WP_TAPE_REJ_DARK_AT_START = 5, /* sensor already dark when the motion started (start unknown): range = estimate */
    WP_TAPE_REJ_NOT_SEEN = 6, /* estimate crossed the line, IR never went dark: range = start, expect = end */
    WP_TAPE_REJ_LINE_CHECK = 7 /* line-check wiggle: a sensor never crossed the tape: range / expect =
                                  L / R crossings + 10 x sweeps (of 3) in which that sensor read dark at all */
};
/* One record per measurement, for the diagnostics log. */
typedef struct
{
    uint8_t seq;      /* increments with every new record */
    uint8_t kind;     /* 0 re-find (y = heading vs where the search began, 0.1 deg planner frame,
                           range = median range, expect = face range, extra = 0 reading
                           (off_face = no face echo), 1 face found again: car squared to y and
                           compass no longer used, 2 not found: back to the start heading,
                           3 start: face echo arc measured, y = one end, expect = other end
                           (0.1 deg, planner frame), range = full arc width used to judge later
                           searches (0.1 deg, 0 = an end not found: only the turn check searches),
                           4 compass dropped after it had nudged the car: both edges are
                           searched again),
                         1 measure, 2 done, 3 failed, 4 odometry (y = permille, range = sonar travel, expect = encoder travel),
                         5 approach (y = drive, range = range, expect = target, extra = drive number),
                         6 edge (y = raw edge offset, range = face range at that edge,
                                 expect = spill taken off, extra = corrected edge offset),
                         7 tape fix (y = correction applied, range = true offset after the drive,
                                 expect = tape width seen, extra = sides corrected: bit 0 side 1, bit 1 side 2);
                           extra bit 3 (8): relative tape fix (WP_TAPE_RELATIVE): y = drift (tape seen
                                 minus reference), range = tape seen, expect = reference; extra bits
                                 0-1 sides corrected, 16 = this crossing became the reference,
                                 32 = drift too big (ignored), 64 = drift too small (no change),
                                 128 = the two sensors disagreed (ignored);
                           extra 256: tape home (WP_TAPE_HOME): y = where the tape was in the old
                                 estimate (y_mm re-zeroed by it), range = dark width, expect =
                                 10 x home (1 before side 1, 2 before side 2, 3 end) + sensor
                                 (0 left, 1 right, 2 both); off_face = 1: tape not found, y =
                                 1 no full crossing (range = sensors that read dark, bit 0 left,
                                 bit 1 right), 2 sensors disagree (range = difference),
                                 3 too far from the line (range = position);
                           with off_face = 1: tape crossing NOT used (y = WP_TAPE_REJ_* reason,
                                 range / expect: see the reasons, extra = 10 x motion + sensor:
                                 motion 0 turn out, 1 drive, 2 turn back, 3 line-check wiggle;
                                 sensor 0 left, 1 right, 2 both) */
    uint8_t side;     /* 0 = planner-positive side, 1 = negative side */
    uint8_t off_face; /* measure: 1 if the reading counted as off the face */
    int16_t y_mm;     /* measure: sonar lateral offset; done: raw span; failed: reason */
    int16_t range_mm; /* measure: median range; done: width; failed: state */
    int16_t expect_mm; /* measure: expected face range; done: edge side 0; failed: moves */
    int16_t extra_mm;  /* measure: compass heading minus at the start (0.1 deg, clockwise +,
                          WP_NO_HEADING if none); start record (moves 0): turn command for 90 deg;
                          done: edge side 1 */
    uint8_t moves;     /* side-steps so far */
} WidthProbeLog;

/* One IR line sensor crossing the tape (width probe re-reference). */
typedef struct
{
    uint8_t phase;     /* 0 off the tape, 1 on it (edge seen), 3 on it (edge not seen) */
    uint8_t rise_raw;  /* edge seen in this motion, not converted yet */
    uint8_t fall_raw;
    uint8_t rise_ok;   /* rise_ir holds the converted edge */
    uint8_t rise_kind; /* motion it was seen in: 0 turn out, 1 drive, 2 turn back */
    uint8_t mid_ok;    /* a full crossing: mid_ir waits for the other sensor */
    uint8_t fall3;     /* this motion: went light after being dark at its start (fall_c = far edge) */
    int32_t rise_c, fall_c;
    int32_t rise_ir;   /* estimated pair-centre sideways position where this sensor's dark began */
    int32_t mid_ir;    /* ... and the middle of its dark stretch */
} WidthProbeEye;

typedef struct
{
    unsigned int state : 4;
    unsigned int reason : 4;
    unsigned int side : 1;        /* side being searched */
    unsigned int then_measure : 1; /* the current turn is the turn back (else turn out) */
    unsigned int turn_pending : 1; /* WP_TURN: waiting WP_PRE_TURN_MS before commanding it */
    unsigned int returning : 1;   /* final move back to the start offset */
    unsigned int compass_off : 1; /* compass unusable: encoder-only turns */
    unsigned int home_ok : 1;
    unsigned int settled : 1;
    unsigned int confirming : 1;
    unsigned int creep_tried : 1; /* this spot already re-measured after a creep correction */  /* second batch at the same spot after an off-face reading */
    unsigned int approaches : 3;
    signed int turn_sign : 2;     /* compass change sign per planner-positive turn, 0 unknown */
    unsigned int fixes : 2;
    unsigned int samples_n : 3;
    uint8_t moves;
    uint16_t home_cd;
    uint16_t samples[WP_SAMPLES];
    uint32_t sample_ts;
    uint32_t since_ms, start_ms, wait_ms;
    int32_t turn_goal_cd;   /* heading target relative to home, planner frame */
    int32_t est_cd;         /* encoder-estimated heading, planner frame */
    int32_t turn_cmd_ddeg;  /* last turn command */
    int32_t y_mm;           /* sonar lateral offset from the start, + = planner-positive side */
    int32_t fwd_mm;         /* forward (toward the face) travel since the start */
    int32_t target_y_mm;    /* end of the current side-step */
    int32_t enc_start_mm;   /* encoder mean at the start of the drive */
    int32_t start_range_mm; /* reference range at the start */
    int32_t face_ref_mm;    /* last reading that was on the face */
    int32_t face_u[2];      /* per side: largest offset (magnitude) still on the face */
    int32_t off_u[2];       /* per side: smallest offset off the face, -1 unknown */
    int32_t face_r[2];      /* per side: face range read at face_u (spill scales with it) */
    int32_t edge_u[2];      /* per side: edge offset (magnitude), raw */
    int32_t edge_mm[2];     /* per side: true edge offset = raw - range-scaled spill */
    int32_t width_mm;       /* result: edge_mm[0] + edge_mm[1] */
    int32_t last_err_cd;
    int32_t first_range_mm; /* first baseline (before the approach), 0 unset */
    int32_t enc_first_mm;   /* encoder mean at that baseline */
    int32_t odom_permille;  /* true mm per 1000 encoder mm used for this probe */
    unsigned int odom_measured : 1; /* odom_permille came from the approach (sonar vs encoders) */
    /* Turn self-calibration from the sonar: a side-step that is not square to
     * the face changes the face range by (sideways distance) x cos(turn). */
    int32_t turn90_ddeg;    /* planner command used for 90 deg (starts at WP_TURN_90_DDEG) */
    int32_t lat_since_ref;  /* true mm driven since face_ref_mm was last updated */
    int32_t acc_drift_mm;   /* coarse-step range change since the last calibration (telescopes) */
    int32_t acc_lat_mm;
    int32_t pend_drift_mm;  /* last coarse step: used only once the next step is still on the face */
    int32_t pend_lat_mm;
    int32_t lat_total_mm;   /* all sideways driving since the start (for the calibration step) */
    unsigned int cal_back : 1;  /* stepping back to the middle to learn the turn */
    unsigned int cal_ok : 1;    /* turn check passed (range unchanged over an out-and-back) */
    unsigned int cal_rounds : 2;
    int32_t cal_ref_mm;         /* range at the middle before this turn-check round */
    /* Tape re-reference (19 Nov drift check: the car slid ~0.5 cm per move
     * toward side 1, unseen by the encoders). When both IR line sensors have
     * crossed the black tape, y_mm is fixed absolutely. */
    unsigned int dirty : 2;        /* per side: bracket data taken since the last tape fix */
    unsigned int edge_done : 2;    /* per side: edge_u / edge_mm set */
    unsigned int face_seen : 2;    /* per side: an on-face reading away from the start */
    unsigned int return_moves : 2; /* extra moves back onto the tape after a fix */
    signed int drive_dir : 2;      /* this drive: +1 toward +y, -1 toward -y */
    unsigned int tape_turn : 1;    /* watching a turn (else a drive) */
    unsigned int tape_armed : 1;   /* the current turn / drive is being watched */
    unsigned int sweep_used : 1;   /* a pending sensor crossing came from a turn sweep */
    uint8_t tape_fixes;
    uint8_t seen_dark;             /* this watched motion: bit k = sensor k read dark */
    /* Return to the line before every side-step (WP_RECENTRE) and measure the
     * real sideways offset there with a small wiggle (WP_LINECHK). */
    unsigned int recentring : 1;   /* this move goes back to the line; pend_target_mm comes next */
    unsigned int reanchor : 1;     /* WP_REANCHOR: this return to the line re-anchors before side 2 */
    unsigned int lc_backoff : 1;
    unsigned int lc_dead : 1;      /* a wiggle saw no dark at all: tape not under the IR here, stop returning */   /* creep-guard drive after a line check: finish the check after it */
    uint8_t lc_phase;              /* wiggle sweep 0..2, 3 done; bit 7 = sweep running */
    uint8_t lc_mv;                 /* moves at the last line check (0xFF none) */
    uint8_t lc_st[2], lc_got[2];   /* per sensor: 0 white, 1 in a dark stretch, 2 dark at sweep start */
    uint8_t lc_n[2][2];
    uint8_t lc_any[2];             /* this sweep: sensor read dark at some point */
    uint8_t lc_dark_sw[2];         /* sweeps in which the sensor read dark at all */            /* per sensor, per sweep direction (0 negative, 1 positive) */
    int32_t pend_target_mm;
    int32_t lc_c0, lc_phi0;        /* sweep start: left - right encoder mm, heading */
    int32_t lc_rise[2], lc_fall[2];
    int32_t lc_sum[2][2];          /* sum of tape-centre lateral offsets seen (mm) */
    int32_t lc_len_sum;
    int32_t lc_range_mm;           /* range at the last line check (moved by creep-guard drives), 0 none */
    int32_t lc_lat_mm;             /* sideways driving since then */
    int32_t lc_s0;                 /* sensor 0's across-car offset, learned when both crossed (0 unknown) */
    uint8_t lc_len_n;
    /* Watch coordinate: encoder mean for drives, left - right for turns. */
    int32_t tape_c0;
    WidthProbeEye eye[2];          /* line_left, line_right */
    int32_t turn_from_cd;          /* turn being watched: heading before it (planner frame) */
    int32_t drive_y0;              /* drive being watched: y_mm at its start */
    uint8_t face_mv[2], off_mv[2]; /* move count when face_u / off_u were taken */
    uint8_t fix_mv;                /* move count at the last tape fix */
    unsigned int tref_ok : 1;      /* WP_TAPE_RELATIVE: tref_mm holds the reference crossing */
    uint8_t tref_mv;               /* moves at the reference (or the last relative fix) */
    int32_t tref_mm;               /* where the reference crossing saw the tape (estimate frame) */
    int32_t tape_half_mm;          /* half the dark width a drive reads (learned from full crossings) */
    int32_t slide_dmm;             /* learned slide per move, 0.1 mm (+ = toward +y), added to y_mm each move */
    /* Re-find the face (WP_REFIND, 20 Nov): a compass distorted by the room
     * squared the car to the wrong heading after the side-steps and the sonar
     * heard no echo at all. Small turns on the spot look for the face again.
     * Turning toward the box swings the sonar (78 mm ahead of the axle) in
     * over the face and points it at the corner, so from a spot really past
     * the edge it can hear the face again, but only over a narrow arc (corner)
     * or one cut short (sonar swinging off the face). A search counts only if
     * it hears the face over the whole arc a square car hears at the start. */
    unsigned int rq_phase : 3;     /* 0 wait to turn, 1 turning, 2 reading, 3 wait to turn to rq_goal_cd, 4 turning there */
    unsigned int rq_mode : 2;      /* 0 start: measure the echo arc, 1 no echo at a new spot, 2 spot known on the face,
                                      3 re-anchor: arc again on the start spot, square to the start's middle */
    unsigned int start_ctr_ok : 1; /* the start arc had both ends: start_ctr_cd is valid */
    unsigned int rq_spot : 1;      /* this spot was already searched (cleared each move) */
    unsigned int rq_ok : 1;        /* the search found the face: rq_goal_cd is square */
    unsigned int rq_turned : 1;    /* the second direction is being searched */
    signed int rq_dir : 2;         /* +1 / -1 (planner frame): direction being searched */
    unsigned int ever_nudged : 1;  /* the compass has nudged the car on a turn back */
    unsigned int blind_off : 2;    /* per side: off_u was a reading with no echo at all (400) */
    uint8_t rq_k;                  /* step number in this direction (1..WP_REACQ_STEPS) */
    uint8_t rq_hits;               /* hits in this direction */
    uint8_t rq_count;              /* searches this probe (the start one not counted) */
    int32_t rq_first_cd, rq_last_cd; /* first / last heading with a hit in this direction */
    int32_t rq_lo_cd, rq_hi_cd;    /* start: echo arc ends found so far */
    int32_t rq_goal_cd;            /* heading to turn to when the search ends */
    int32_t rq_ddeg;               /* turn commanded since the search began (planner units) */
    int32_t rq_rot_cd;             /* all turning in this search, either way (slide estimate) */
    int32_t rq_mm;                 /* the off reading that started the search */
    int32_t rq_arc_cd;             /* full arc a square car hears the face over (start); 0 unknown */
    int32_t start_ctr_cd;          /* middle of the start arc (search frame), for the re-anchor */
    int32_t nudge_cd;              /* compass correction turned on the last turn back */
    /* Tape home (WP_TAPE_HOME): before each side and at the end, sweep the
     * IR across the tape sideways, re-zero y_mm on it and park the axle there. */
    unsigned int hm_phase : 3;     /* 0 off, 1 turning out, 2 driving a leg, 3 room check before a leg,
                                      4 turning back to the box, 5 reading the face on the tape */
    unsigned int hm_leg : 2;       /* 0 pre-move, 1 sweep (watched), 2 onto the tape */
    unsigned int hm_finish : 1;    /* this home ends the probe (finish() instead of the next side) */
    unsigned int home_dead : 1;    /* a sweep saw no dark at all: no tape here, stop homing */
    signed int hm_d : 2;           /* facing during this home: +1 toward +y, -1 toward -y */
    uint8_t hm_no;                 /* 1 before side 1, 2 before side 2, 3 at the end */
    uint8_t hm_st[2], hm_got[2];   /* per sensor: 0 light, 1 dark (start seen), 2 dark at sweep start */
    int32_t hm_rise[2], hm_fall[2]; /* encoder mean at the dark start / end */
    int32_t hm_c0, hm_y0;          /* sweep start: encoder mean, y_mm */
    int32_t hm_pre_mm, hm_sweep_mm, hm_leg_mm; /* signed true mm along the facing (+ forward) */
    int32_t hm_target_mm;          /* first side-step after the home */
    WidthProbeLog log;      /* latest record */
    WidthProbeLog hist[4];  /* last 4 records by seq & 3: a step may write two */
} WidthProbe;

void width_probe_start(WidthProbe *p, const RobotState *s, uint32_t now_ms);
/* Record why a running probe ended from outside (stop, fault). */
void width_probe_abort(WidthProbe *p, MotionRequest *request, unsigned reason, uint32_t now_ms);
/* Returns the new state. Writes *request only when it needs a new motion. */
WidthProbeState width_probe_step(WidthProbe *p, const RobotState *s, MotionRequest *request,
                                 uint32_t now_ms);
/* Motion gate for task_motion.c while a probe runs: on-the-spot turns and
 * short forward side-steps at probe speed only. */
bool width_probe_motion_ok(const RobotState *s, const MotionRequest *request, uint32_t now_ms);
/* Which physical side side 0 is: WP_SIDE0_IS_RIGHT, or (-1) the compass learned on the first turn
 * (compass heading grows clockwise): 1 right, 0 left or unknown. */
bool width_probe_side0_is_right(const WidthProbe *p);
/* Next record after *cursor (a seq the caller already handled), oldest
 * first; false when none is left. Up to 4 records are kept. */
bool width_probe_next_log(const WidthProbe *p, uint8_t *cursor, WidthProbeLog *out);
#endif
