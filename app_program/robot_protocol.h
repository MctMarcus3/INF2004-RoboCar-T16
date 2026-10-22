#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H
#include "robot_state.h"
#include <stdbool.h>
#include <stddef.h>
#define ROBOT_TELEMETRY_BYTES 26U /* 202 meaningful bits, 6 zero pad bits */
typedef struct {
    unsigned int kind : 3; /* STOP,RUN,STRAIGHT,LEFT,RIGHT,UTURN_L,UTURN_R,MAP */
    unsigned int code : 6;
    unsigned int action : 3;
} RobotCommand;
bool robot_command_decode(const uint8_t *payload, size_t size, RobotCommand *out);
void robot_command_apply(const RobotCommand *command, RobotState *state);
bool robot_telemetry_encode(const RobotState *state, uint8_t faults,
                            uint16_t sequence, uint8_t out[ROBOT_TELEMETRY_BYTES]);
#endif
