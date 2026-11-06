#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H
#include "robot_state.h"
#include "buddy4_data.h"
#include <stdbool.h>
#include <stddef.h>
#define ROBOT_TELEMETRY_BYTES 26U /* 202 meaningful bits, 6 zero pad bits */
#define ROBOT_WIRE_VERSION 3U
#define ROBOT_FEATURE_REVISION 3U
#define ROBOT_FULL_BITS 1075U /* revision 3 reuses 401 as a typed no-return sample */
#define ROBOT_FULL_BYTES 135U /* five checked zero padding bits */
#define ROBOT_HEARTBEAT_BYTES 11U /* 84 meaningful bits; four zero pad bits */
typedef struct
{
    unsigned int kind : 2; /* REQUEST_STATUS, SET_TELEMETRY_RATE, MAP; no motion */
    unsigned int code : 6;
    unsigned int action : 3;
    unsigned int period_offset : 14; /* milliseconds minus 100, 0..9900 */
    unsigned int auto_scan_enabled : 1;
    unsigned int auto_scan_period_offset : 7; /* 1000+500*n, n=0..118 */
} RobotCommand;
bool robot_command_decode(const uint8_t *payload, size_t size, RobotCommand *out);
void robot_command_apply(const RobotCommand *command, RobotState *state);
bool robot_telemetry_encode(const RobotState *state, uint8_t faults, uint16_t sequence,
                            uint8_t out[ROBOT_TELEMETRY_BYTES]);
bool robot_full_encode(const RobotState *state, const buddy4_snapshot_t *imu, uint8_t faults,
                       uint32_t session, uint16_t sequence, uint32_t uptime_ms, uint16_t period_ms,
                       uint8_t out[ROBOT_FULL_BYTES]);
void robot_heartbeat_encode(uint32_t session, uint16_t sequence, uint32_t uptime_ms, bool online,
                            uint8_t out[ROBOT_HEARTBEAT_BYTES]);
#endif
