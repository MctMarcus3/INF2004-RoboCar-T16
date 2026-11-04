#ifndef BUDDY4_HUMP_CANDIDATE_H
#define BUDDY4_HUMP_CANDIDATE_H

#include "imu_odometry.h"
#include <stdbool.h>
#include <stdint.h>

/* Buddy 4 experiment, NOT connected to the firmware or MQTT wire schema.
 * Physical traversal needs a coherent forward-odometry path. IMU-only tilts
 * can exercise the candidate state machine without claiming a real hump. */
typedef enum {
    B4_HUMP_WAIT_LEVEL = 0,
    B4_HUMP_READY,
    B4_HUMP_CANDIDATE,
    B4_HUMP_SETTLING
} b4_hump_phase_t;
typedef enum {
    B4_HUMP_NO_RESULT = 0,
    B4_HUMP_TILT_ONLY,
    B4_HUMP_TRAVERSAL_CANDIDATE,
    B4_HUMP_TIMEOUT
} b4_hump_outcome_t;

/* Why the most recently closed tilt episode was not travel-supported.
 * These codes are diagnostic-only, not published in the RoboCar protocol. */
typedef enum {
    B4_HUMP_PATH_NONE = 0,
    B4_HUMP_PATH_NO_ODOMETRY,
    B4_HUMP_PATH_DISCONTINUITY,
    B4_HUMP_PATH_TIMESTAMP,
    B4_HUMP_PATH_SCALE_CHANGE,
    B4_HUMP_PATH_IMPLAUSIBLE_DELTA,
    B4_HUMP_PATH_TOO_LITTLE_TRAVEL,
    B4_HUMP_PATH_REPOSITIONING
} b4_hump_path_reason_t;

typedef struct {
    unsigned int entry_cd;      /* |pitch| OR |roll|, centidegrees */
    unsigned int level_cd;      /* Reference-pose tolerance for fast rearming */
    unsigned int return_cd;     /* Wider candidate return gate; below entry_cd */
    unsigned int quiet_cd;      /* Max pose drift while finding a new baseline */
    uint32_t entry_hold_us;     /* Reject a very short angular spike */
    uint32_t level_hold_us;     /* Avoid splitting one excursion at a crest */
    uint32_t ready_hold_us;     /* Require quiet level pose before rearming */
    uint32_t offset_hold_us;    /* Longer hold to rearm at a stable tilted pose */
    uint32_t max_duration_us;
    uint32_t min_forward_mm;    /* TUNING VALUE, not experimentally validated */
} b4_hump_candidate_config_t;

typedef struct {
    b4_hump_phase_t phase;
    b4_hump_outcome_t outcome;  /* last pulse; zero otherwise */
    /* Latched episode outcome, retained after WAIT_LEVEL resets active state. */
    uint32_t episode_sequence;
    b4_hump_outcome_t last_outcome;
    b4_hump_path_reason_t last_path_reason;
    int64_t last_forward_um;
    uint64_t last_duration_us;
    int last_peak_abs_pitch_cd, last_peak_abs_roll_cd;
    uint64_t last_timestamp_us;
    uint64_t candidate_started_us;
    uint32_t ready_us, entry_us, settle_us;
    int baseline_pitch_cd, baseline_roll_cd;  /* Static pose established in WAIT_LEVEL */
    int quiet_anchor_pitch_cd, quiet_anchor_roll_cd;
    bool baseline_initialized, quiet_anchor_valid;
    uint32_t offset_rearms;     /* Diagnostic: rearmed from a shifted level */
    uint32_t completed_candidates;
    uint32_t tilt_only_candidates;
    uint32_t timed_out_candidates;
    int peak_abs_pitch_cd, peak_abs_roll_cd;
    int64_t forward_um;
    bool path_usable;
    b4_hump_path_reason_t path_reason;
    bool odometry_initialized;
    imu_odometry_t previous_odometry;
} b4_hump_candidate_t;

b4_hump_candidate_config_t b4_hump_candidate_default_config(void);
void b4_hump_candidate_init(b4_hump_candidate_t *d);
void b4_hump_candidate_step(b4_hump_candidate_t *d,
                            const b4_hump_candidate_config_t *cfg,
                            int pitch_cd, int roll_cd,
                            uint64_t sample_timestamp_us,
                            bool imu_valid, const imu_odometry_t *odometry);


/* V5: separate, TEST-ONLY motion-aware traversal tracker.
 * V4 individual tilt results stay intact for side-by-side comparison.
 * Counts are *candidates*; wheelbase/obstacle geometry are not known. */
typedef enum {
    B4_CROSS_IDLE = 0, B4_CROSS_TRACKING, B4_CROSS_REPOSITIONING
} b4_cross_phase_t;
typedef enum {
    B4_CROSS_NONE = 0, B4_CROSS_TRAVEL_CANDIDATE,
    B4_CROSS_UNCONFIRMED, B4_CROSS_TIMEOUT
} b4_cross_outcome_t;
typedef struct {
    uint32_t entry_cd, return_cd;
    uint32_t entry_hold_us, quiet_hold_us, max_duration_us;
    uint32_t min_forward_mm;
    uint32_t reverse_abort_mm;   /* Provisional: sustained reverse travel. */
    uint32_t rearm_hold_us;     /* Stationary level wait after reposition. */
} b4_cross_config_t;
typedef struct {
    b4_cross_phase_t phase;
    b4_cross_outcome_t outcome;
    uint32_t event_sequence;
    uint32_t travel_candidates, unconfirmed_candidates, timeouts;
    b4_cross_outcome_t last_outcome;
    b4_hump_path_reason_t last_path_reason;
    int64_t last_forward_um;
    uint64_t last_duration_us;
    int last_peak_pitch_cd, last_peak_roll_cd;
    uint32_t last_tilt_rises;
    uint32_t last_gap_intervals, last_recoveries;
    int64_t forward_um;          /* Sum of *valid* signed wheel steps only. */
    int64_t reverse_run_um;      /* Continuous observed reverse segment. */
    uint32_t gap_intervals, recoveries, reverse_aborts;
    bool inside_gap;
    uint64_t rearm_since_us;
    b4_hump_path_reason_t path_reason;
    bool path_usable;
    int peak_pitch_cd, peak_roll_cd;
    uint32_t tilt_rises;
    bool tilt_high;
    bool await_near_after_timeout;
    uint64_t started_us, previous_sample_us, quiet_since_us;
    uint32_t entry_us;
    int64_t entry_forward_um;
    bool entry_path_usable;
    b4_hump_path_reason_t entry_path_reason;
    int baseline_pitch_cd, baseline_roll_cd;
    bool odometry_ready;
    imu_odometry_t previous_odometry;
} b4_cross_tracker_t;

b4_cross_config_t b4_cross_default_config(void);
void b4_cross_init(b4_cross_tracker_t *t);
void b4_cross_step(b4_cross_tracker_t *t, const b4_cross_config_t *cfg,
                   int pitch_cd, int roll_cd, int reference_pitch_cd,
                   int reference_roll_cd, uint64_t timestamp_us,
                   bool imu_valid, const imu_odometry_t *o);

#endif
