#ifndef APP_PROGRAM_ROBOT_STATE_H_
#define APP_PROGRAM_ROBOT_STATE_H_

#include "robot_actions.h"
#include "buddy4_kernel.h"
#include <stdint.h>
#include "robot_values.h"

typedef enum
{
    WIFI_PHASE_SCANNING = 0, /* Searching for SSID / beacon */
    WIFI_PHASE_JOINING,      /* Associating & WPA 4-way handshake */
    WIFI_PHASE_WAIT_DHCP,    /* Associated with AP! Waiting for router DHCP IP */
    WIFI_PHASE_CONNECTED,    /* IP received and link fully up */
    WIFI_PHASE_NO_SSID,      /* SSID not found (wrong channel or out of range) */
    WIFI_PHASE_BAD_AUTH,     /* Password rejected */
    WIFI_PHASE_FAILED        /* Association timeout / hardware failure */
} WifiPhase;

typedef enum
{
    OFFLINE_STOP_NONE,
    OFFLINE_STOP_TIME,
    OFFLINE_STOP_ENCODER,
    OFFLINE_STOP_STALL,
    OFFLINE_STOP_OBSTACLE,
    OFFLINE_STOP_IMU,
    OFFLINE_STOP_ACTION
} OfflineStopReason;

typedef struct
{
    /* System & Link */
    unsigned int is_running : 1;
    unsigned int manual_override : 1;
    unsigned int wifi_connected : 1;
    unsigned int mqtt_connected : 1;
    WifiPhase wifi_phase : 3;
    unsigned int wifi_elapsed_sec : 23; /* 32-bit ms timer / 1000 */
    uint32_t ip_addr;                   /* IPv4 in network numeric order, zero means unavailable */

    /* Navigation & Line */
    RobotAction current_action : 3;
    unsigned int last_barcode : 6;
    unsigned int line_left : 1;
    unsigned int line_right : 1;

    /* Sensors & Perception */
    unsigned int front_distance_cm : 9; /* 0 invalid, 1..400 cm */
    unsigned int obstacle_detected : 1;
    unsigned int encoder_calibrated : 1;
    unsigned int encoder_valid : 1;
    unsigned int offline_phase : 2; /* wait, delay, run, done */
    OfflineStopReason offline_stop_reason : 3;
    unsigned int offline_delay_seconds : 3; /* 0..7, saturating display */
    unsigned int offline_delay_resets : 4;  /* 0..15, saturating */
    OfflineStopReason offline_delay_reset_reason : 3;
    signed int left_speed_dcms : 11; /* +/-1000, 0.1 cm/s */
    signed int right_speed_dcms : 11;
    signed int left_target_dcms : 11;
    signed int right_target_dcms : 11;
    signed int left_pwm : 8; /* -100..100; sign is direction */
    signed int right_pwm : 8;
    uint32_t left_encoder_count, right_encoder_count;     /* modulo 2^32 */
    uint16_t left_encoder_invalid, right_encoder_invalid; /* saturating */

    /* Motor Parameters */
    unsigned int base_speed_dcms : 10; /* 0..1000, 0.1 cm/s */
    /* Gains use 0.001 units and seconds: 14000 means 14.000. */
    uint16_t kp_gain, ki_gain, kd_gain;
    uint16_t left_kp_gain, left_ki_gain, left_kd_gain;
    uint16_t right_kp_gain, right_ki_gain, right_kd_gain;

    /* Integrated acquisition/navigation snapshots. Never read/write from ISR. */
    unsigned int nav_state : 4;         /* assessment 0..8, manual 9..11, line 12..14, body scan 15 */
    unsigned int application_ready : 1; /* every task started successfully */
    unsigned int line_state : 3;        /* unknown/on-track/left/right/lost/junction */
    unsigned int safety_stop : 1;
    unsigned int motor_stopped : 1;
    unsigned int ultrasonic_enabled : 1; /* acquisition enabled; not measured wiring verification */
    unsigned int range_valid : 1;
    unsigned int range_provisional : 1; /* bench: one missed ping, original timestamp */
    unsigned int profile_ready : 1;
    unsigned int profile_valid : 1;
    unsigned int width_valid : 1;     /* physical width calibrated: false for raw acoustic span */
    unsigned int diagnostic_scan : 1; /* stopped-only diagnostic owns servo */
    unsigned int scan_status
        : 3; /* idle/queued/scanning/complete/partial/no returns/disabled/aborted */
    unsigned int scan_valid_rays : 4;          /* 0..13 coarse/full medians */
    unsigned int edge_probe_mask : 12;        /* 35..145 degrees at 10-degree intervals */
    uint8_t edge_probe_distances[14];         /* 12 packed 9-bit readings */
    unsigned int apparent_width_available : 1; /* bounded acoustic chord, not calibrated width */
    unsigned int scan_phase : 2;               /* forward/coarse/fine/full */
    unsigned int scan_angle_deg : 8;           /* 0..180 */
    unsigned int closest_distance_cm : 9;      /* 0 invalid, 1..400 */
    unsigned int closest_angle_deg : 8;
    unsigned int apparent_width_cm : 10; /* 0..800; targeted: edge-midpoint estimate;
                                         detailed: sampled span; never calibrated physical width */
    unsigned int left_clearance_cm : 9;
    unsigned int right_clearance_cm : 9;
    unsigned int motion_busy : 1;
    unsigned int motion_failed : 1;
    uint16_t profile_sequence;
    uint16_t barcode_sequence;
    uint16_t scan_request_sequence;
    uint16_t motion_sequence;
    uint8_t scan_distances[15]; /* 13 x 9 bits; 401 = repeated no-return, never clearance */
    uint64_t odometry_timestamp_us;
    int32_t left_distance_mm, right_distance_mm; /* signed boot-relative, saturating */
    uint32_t range_timestamp_ms, profile_timestamp_ms, line_timestamp_ms;
    uint32_t motion_timestamp_ms;
    uint32_t navigation_timestamp_ms;
    uint32_t control_epoch;         /* wrapping ownership generation; mutex protected */
    uint32_t barcode_dropped_edges; /* full-range saturating diagnostic */
    uint32_t motion_deadline_misses, motion_max_execution_us;
    /* Feature revision 1. Protected by the same mutex as scan/motion ownership. */
    unsigned int auto_scan_enabled : 1;
    unsigned int auto_scan_period_offset : 7; /* 1000 + 500*n ms; n=0..118 */
    unsigned int auto_scan_state : 3; /* off/wait/scan/manual/mission/moving/notready/cal */
    unsigned int scan_progress : 5; /* 0..18 filtered medians, never physical position */
    unsigned int scan_pwm_fault : 1; /* latched anywhere in the current/completed sweep */
    unsigned int servo_pwm_status : 3; /* register readback only, not servo feedback */
    unsigned int servo_pulse_us : 12; /* 0 unknown, configured compare 500..2500 us */
    uint16_t scan_duration_ms, scan_elapsed_ms; /* saturate 65535; zero not measured */
    uint32_t scan_started_ms, auto_scan_next_ms;
    unsigned int imu_calibrating : 1;
    unsigned int imu_calibration_status : 3;
    unsigned int imu_calibration_progress : 8; /* 0..200 accepted samples */
    unsigned int imu_calibration_retained : 1;
    unsigned int imu_calibration_reason : 3;
    signed int imu_calibration_bias_x : 9; /* accepted level-pose calibration +/-153 mg */
    signed int imu_calibration_bias_y : 9;
    signed int imu_calibration_bias_z : 9;
    uint16_t imu_calibration_sequence;
    unsigned int manual_result_valid : 1;
    unsigned int manual_local_stop_held : 1;
    unsigned int manual_result : 4; /* command result or robot-side stop */
    uint16_t manual_result_sequence;
    unsigned int manual_stop_reason : 4;
    /* Mission evidence (12 Nov 2026), reported as command_outcome diagnostics
     * (opcode 3): 8 + manual_stop_reason for watchdog/GP21 stops, 24 +
     * sweep_reason when a mission sweep ends, nav_event (40..53) for the
     * navigation fault that stopped the mission. */
    unsigned int nav_event : 6;
    uint8_t nav_event_seq;
    uint8_t sweep_event_seq;
    uint32_t manual_stop_ms;
    /* Revision 2: 0 absent, 1..101 -> first fine angle 30..130 degrees.
     * Five medians at 5-degree spacing; never measured shaft positions. */
    unsigned int scan_targeted : 1; /* mission coarse + local fine, no bypass */
    unsigned int fine_start_offset : 7;
    uint8_t fine_distances[6]; /* 5 x 9 bits (0 unknown, 1..400 cm, 401 no-return) */
    /* USB-only stopped servo measurement; never serialized or motor permission. */
    unsigned int servo_hold_active : 1;
    unsigned int servo_hold_angle : 8;
    uint32_t servo_hold_deadline_ms, servo_hold_epoch;
    /* Local body-scan diagnostics, carried by typed diagnostic events rather
     * than pretending these bearings belong to the fixed servo scan array. */
    unsigned int body_scan_phase : 3;
    unsigned int body_scan_reason : 4;
    unsigned int body_scan_index : 5;
    uint16_t body_scan_run;
    uint32_t body_scan_elapsed_ms;
    /* Bench wheel-assisted width sweep (width_sweep.c). The navigation task
     * owns the sequence; perception owns the servo/sonar and publishes pings. */
    unsigned int sweep_active : 1;
    unsigned int sweep_mission : 1;         /* the active sweep belongs to the autonomous mission */
    unsigned int sweep_imu_ok : 1;          /* sweep_imu_heading_cd is a fresh, valid IMU heading */
    uint16_t sweep_imu_heading_cd;          /* IMU compass heading for sweep turns, 0..35999 */
    unsigned int sweep_mission_pending : 1; /* mission obstacle stop requests a width sweep */
    unsigned int sweep_sampling : 1; /* perception pings at sweep_head_deg */
    unsigned int sweep_head_deg : 8;
    unsigned int sweep_phase : 3;
    unsigned int sweep_reason : 4;
    signed int sweep_ping_cm : 10; /* last ping: cm, -1 fault, -2 clean no-return */
    unsigned int sweep_ping_class : 3; /* firmware decision for the last processed ping */
    signed int sweep_ping_x2 : 8; /* sensor lateral of the last processed ping, mm / 2 (-90..90) */
    uint16_t sweep_ping_seq;
    uint32_t sweep_epoch;
    /* Navigation-directed sonar probes (adaptive bypass, avoid_logic.c).
     * Navigation owns the request fields, perception the result fields. */
    unsigned int probe_hold : 1;     /* head held at probe_head_deg; forward range is not published */
    unsigned int probe_early : 1;    /* a batch may end after three agreeing echoes */
    unsigned int probe_head_deg : 8; /* commanded 30..150, not a measured bearing */
    uint8_t probe_request_seq;       /* one settled batch per new value */
    uint8_t probe_result_seq;        /* batch finished for this request */
    unsigned int probe_count : 3;    /* pings in the batch, 0..5 */
    uint16_t probe_cm[5];            /* per ping: 0 fault, 1..400 cm, 401 clean no-return */
    uint32_t probe_timestamp_ms;
    /* Forward "nothing in range": three clean no-return pings in a row. Not a
     * distance and not range_valid; only bypass legs may move on it. */
    unsigned int range_open : 1;
    /* Adaptive bypass status (navigation owned; reported as command_outcome
     * diagnostics 33..39 and 54..56, see avoid_logic.h). */
    unsigned int avoid_state : 5;     /* AvoidState */
    unsigned int avoid_side : 2;      /* 0 none, 1 left, 2 right */
    unsigned int avoid_plan : 3;      /* AvoidPlan */
    unsigned int avoid_guard : 3;     /* AvoidGuard: what the motion gate may allow */
    unsigned int avoid_reason : 5;    /* AvoidReason: why it stopped or what it decided */
    unsigned int avoid_confidence : 2; /* profile: 0 none, 1 low, 2 medium, 3 high */
    unsigned int avoid_width_state : 2; /* 0 unresolved, 1 upper bound only */
    unsigned int avoid_left : 3;      /* AvoidSideEvidence */
    unsigned int avoid_right : 3;
    unsigned int avoid_peek_class : 2; /* last look: 0 unknown, 1 blocked, 2 clear */
    unsigned int avoid_peek_kind : 2;  /* 1 lane ahead, 2 crossing lane, 3 sideways lane */
    unsigned int avoid_peek_cm : 9;    /* nearest echo of the last look, 0 none */
    unsigned int avoid_closest_cm : 9; /* measured: nearest forward return at the stop */
    unsigned int avoid_closest_deg : 8; /* commanded bearing of that return */
    unsigned int avoid_line_early : 1; /* a line was seen before the expected window */
    uint16_t avoid_width_max_mm;      /* estimate: flat-face upper bound, 0 unavailable */
    int16_t avoid_lateral_mm;         /* estimate (odometry): car centre from the line */
    int16_t avoid_along_mm;           /* estimate (odometry): axle past the stop point */
    uint16_t avoid_edge_lo_mm, avoid_edge_hi_mm; /* near edge lies in (lo, hi] from the line; hi 0 = unknown */
    uint16_t avoid_end_lo_mm, avoid_end_hi_mm;   /* far end lies in (lo, hi] past the stop; hi 0 = unknown */
    uint8_t avoid_event_seq;          /* increments when avoid_reason is set */
    /* Buddy 5 width probe (width_probe.c). Navigation owns these; the
     * heading input reuses sweep_imu_ok / sweep_imu_heading_cd above. */
    unsigned int width_probe_active : 1; /* motion gate: probe moves only */
    unsigned int width_probe_state : 4;  /* WidthProbeState */
    unsigned int width_probe_reason : 4; /* WidthProbeReason */
    uint8_t width_probe_result_seq;      /* increments when a result is published */
    /* Obstacle bypass (obstacle_bypass.c). Navigation owns these. */
    unsigned int bypass_active : 1;      /* motion gate: bypass moves only */
    unsigned int bypass_state : 5;       /* ObstacleBypassState */
    unsigned int bypass_reason : 4;      /* ObstacleBypassReason */
} RobotState;

BOOL robot_state_init(void);
void robot_state_lock(void);
void robot_state_unlock(void);
RobotState *robot_state_get(void);

#endif /* APP_PROGRAM_ROBOT_STATE_H_ */
