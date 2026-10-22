#ifndef ROBOCAR_OFFLINE_TEST_H
#define ROBOCAR_OFFLINE_TEST_H
#include <stdbool.h>
#include <stdint.h>
#include "robot_state.h"
enum { OFFLINE_WAIT, OFFLINE_DELAY, OFFLINE_RUN, OFFLINE_DONE };
typedef struct {
    uint32_t since_ms; /* modulo clock; the two timed phases are <= 65535 ms */
    unsigned int phase : 2;
} OfflineTest;
/* A zero-initialized test starts disarmed. Call only from the motion task. */
void offline_test_update(OfflineTest *test, uint32_t now_ms,
                         OfflineStopReason inhibit, RobotState *state);
#endif
