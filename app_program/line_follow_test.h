#ifndef ROBOT_LINE_FOLLOW_TEST_H
#define ROBOT_LINE_FOLLOW_TEST_H
#include <stdbool.h>
#include "robot_hardware.h"
#include "robot_state.h"
/* Previously unused values in the existing four-bit navigation field. No
 * packet growth or reassignment of assessment/manual states is required. */
enum { NAV_LINE_TEST_READY = 12, NAV_LINE_TEST_RUN, NAV_LINE_TEST_DONE };
#if ROBOT_LINE_FOLLOW_TEST
bool robot_line_test_start_locked(RobotState *state, uint32_t now_ms);
void robot_line_test_stop_locked(RobotState *state, OfflineStopReason reason);
bool robot_line_test_permitted(const RobotState *state, uint32_t now_ms);
bool robot_line_test_expired(uint32_t now_ms);
#endif
#endif
