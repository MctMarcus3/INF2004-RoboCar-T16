#ifndef ROBOT_DIAGNOSTICS_H
#define ROBOT_DIAGNOSTICS_H
#include "robot_state.h"
#include "buddy4_data.h"
#include "imu_monitor.h"
#include "robot_diagnostics_wire.h"
#include "body_scan.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
enum
{
    DIAG_DEBUG,
    DIAG_INFO,
    DIAG_WARNING,
    DIAG_ERROR
};
enum
{
    DIAG_NETWORK = 1,
    DIAG_MOTORS,
    DIAG_LINE,
    DIAG_IMU,
    DIAG_NAVIGATION,
    DIAG_SONAR_RAW,
    DIAG_SONAR_RAY,
    DIAG_SONAR_PROFILE,
    DIAG_COMMAND,
    DIAG_STATISTICS,
    DIAG_IMU_RAW,
    DIAG_IMU_EVENT,
    DIAG_BODY_RAY,
    DIAG_BODY_STATE,
    DIAG_EDGE_PROBES
};
/* Exactly one task writes each producer's drop counter; no M0+ atomic RMW. */
enum
{
    DIAG_TELEMETRY_OWNER,
    DIAG_PERCEPTION_OWNER,
    DIAG_IMU_OWNER,
    DIAG_RADIO_OWNER,
    DIAG_OWNER_COUNT
};
bool robot_diagnostics_init(void); /* optional, once before tasks start */
void robot_diagnostics_set_session(uint32_t session);
/* TMO_POL only. Never call from an ISR, while holding RobotState, or network callbacks.
 * Typed wrappers below have fixed bounded payloads; no text or credentials accepted. */
bool robot_diagnostics_log(unsigned owner, unsigned kind, unsigned severity, uint32_t now_ms,
                           const int64_t *values, size_t count);
/* Exact-length encoding validates every range. Exposed for host golden tests. */
size_t robot_diagnostics_encode(unsigned kind, unsigned severity, uint32_t session,
                                uint16_t sequence, uint32_t now_ms, uint16_t dropped,
                                const int64_t *values, size_t count,
                                uint8_t out[ROBOT_DIAGNOSTIC_BYTES]);
size_t robot_diagnostics_take(uint8_t out[ROBOT_DIAGNOSTIC_BYTES], uint32_t now_ms);
uint16_t robot_diagnostics_dropped(void);
void robot_diagnostics_publish_failed(void); /* radio owner only */
void robot_diagnostics_snapshot(uint32_t now_ms, const RobotState *s, const buddy4_snapshot_t *imu,
                                uint8_t faults);
void robot_diagnostics_command(uint32_t now_ms, unsigned opcode, unsigned operation,
                               unsigned outcome, uint16_t sequence);
void robot_diagnostics_sonar_raw(uint32_t now_ms, unsigned angle, unsigned phase, int cm,
                                 unsigned attempt);
void robot_diagnostics_sonar_ray(uint32_t now_ms, unsigned angle, unsigned phase, unsigned cm,
                                 unsigned count, unsigned attempts);
void robot_diagnostics_imu_raw(const imu_sample_t *sample);
#if ROBOT_BODY_SCAN
bool robot_diagnostics_body_ray(uint32_t now, const BodyScanRay *ray);
#endif
#endif
