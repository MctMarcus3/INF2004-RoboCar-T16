#ifndef ROBOT_BODY_SCAN_H
#define ROBOT_BODY_SCAN_H
#include "robot_hardware.h"
#include "robot_state.h"
#include "motion_plan.h"
#include "buddy4_data.h"
enum { NAV_BODY_SCAN = 15 };
enum { BODY_WAIT, BODY_MOVE, BODY_SETTLE, BODY_ACQUIRE, BODY_LOG,
       BODY_RETURN, BODY_DONE, BODY_ABORTED };
enum { BODY_OK, BODY_LOCAL_STOP, BODY_LINK, BODY_ENCODER, BODY_IMU,
       BODY_SERVO, BODY_TIMEOUT, BODY_TRANSLATION, BODY_STALL, BODY_TOO_CLOSE,
       BODY_LOG_LOSS, BODY_CONTROL, BODY_SENSOR, BODY_REVOKED };
#if ROBOT_BODY_SCAN
#define BODY_SPAN_DDEG (ROBOT_BODY_SCAN == 1 ? 100 : 750)
#define BODY_STEP_DDEG 50
#define BODY_RAYS (2 * BODY_SPAN_DDEG / BODY_STEP_DDEG + 1)
#define BODY_SPEED_DCMS 40
#define BODY_PWM_PERCENT ROBOT_BODY_SCAN_PWM_LIMIT
#define BODY_START_KP 6000U /* startup response only; independent PWM cap unchanged */
#define BODY_LIMIT_MS 120000U
typedef struct
{
    uint16_t run, heading_cd, packed_cm;
    int16_t target_ddeg, left_mm, right_mm;
    uint8_t index, valid_samples, attempts;
} BodyScanRay;
/* Except for active/blockers (pure snapshots) and perception (sole task owner),
 * callers hold RobotState's mutex for all controller helpers. */
/* Read-only initialized descriptor checked in the actual linked ELF. */
extern const uint16_t body_scan_profile[9];
bool robot_body_scan_active(const RobotState *s);
unsigned robot_body_scan_blockers(const RobotState *s, const buddy4_snapshot_t *imu, uint32_t now);
bool robot_body_scan_start_locked(RobotState *s, const buddy4_snapshot_t *imu, uint32_t now);
void robot_body_scan_stop_locked(RobotState *s, unsigned reason);
void robot_body_scan_step_locked(RobotState *s, const buddy4_snapshot_t *imu,
                                 uint32_t now, MotionRequest *request);
bool robot_body_scan_motion_permitted(const RobotState *s, uint32_t now);
bool robot_body_scan_capture_locked(RobotState *s, uint32_t now, uint32_t *epoch);
bool robot_body_scan_submit_locked(RobotState *s, uint32_t now, uint32_t epoch,
                                   unsigned packed_cm, unsigned valid, unsigned attempts,
                                   BodyScanRay *ray);
void robot_body_scan_logged_locked(RobotState *s, uint32_t now, uint32_t epoch,
                                   unsigned packed_cm, bool logged);
/* Perception task only; shares the sole ultrasonic owner with normal forward
 * acquisition. true means the body run currently owns acquisition. */
bool robot_body_scan_perception(uint64_t now_us);
#endif
#endif
