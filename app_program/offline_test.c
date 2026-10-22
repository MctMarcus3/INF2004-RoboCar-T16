#include "offline_test.h"
#include "robot_hardware.h"
_Static_assert(ROBOT_OFFLINE_START_DELAY_MS > 0 && ROBOT_OFFLINE_START_DELAY_MS <= 65535U,
               "Offline start delay must be 1..65535 ms");
_Static_assert(ROBOT_OFFLINE_RUN_MS > 0 && ROBOT_OFFLINE_RUN_MS <= 65535U,
               "Offline duration must be 1..65535 ms");
static void stop_test(RobotState *state) {
    state->is_running = 0;
    state->manual_override = 0;
    state->current_action = ACT_STOP;
}
void offline_test_update(OfflineTest *test, uint32_t now,
                         OfflineStopReason inhibit, RobotState *state) {
    bool ready = inhibit == OFFLINE_STOP_NONE;
    uint32_t elapsed = now - test->since_ms;
    state->offline_delay_seconds = 0;
    switch (test->phase) {
    case OFFLINE_WAIT:
        stop_test(state);
        state->offline_stop_reason = OFFLINE_STOP_NONE;
        if (ready) {
            test->phase = OFFLINE_DELAY;
            test->since_ms = now;
            unsigned seconds = (ROBOT_OFFLINE_START_DELAY_MS + 999U) / 1000U;
            state->offline_delay_seconds = seconds > 7U ? 7U : seconds;
        }
        break;
    case OFFLINE_DELAY:
        stop_test(state);
        {
            uint32_t remaining = elapsed >= ROBOT_OFFLINE_START_DELAY_MS ? 0 :
                ROBOT_OFFLINE_START_DELAY_MS - elapsed;
            unsigned seconds = (remaining + 999U) / 1000U;
            state->offline_delay_seconds = seconds > 7U ? 7U : seconds;
        }
        if (!ready) {
            test->phase = OFFLINE_WAIT;
            state->offline_delay_seconds = 0;
            if (state->offline_delay_resets < 15U) state->offline_delay_resets++;
            state->offline_delay_reset_reason = inhibit;
        }
        else if (elapsed >= ROBOT_OFFLINE_START_DELAY_MS) {
            state->is_running = 1;
            state->current_action = ACT_LINE_FOLLOW;
            test->phase = OFFLINE_RUN;
            test->since_ms = now;
            state->offline_delay_seconds = 0;
        }
        break;
    case OFFLINE_RUN:
        if (!ready || !state->is_running || state->current_action == ACT_STOP ||
            elapsed >= ROBOT_OFFLINE_RUN_MS) {
            state->offline_stop_reason = !ready ? inhibit :
                (!state->is_running || state->current_action == ACT_STOP) ?
                OFFLINE_STOP_ACTION : OFFLINE_STOP_TIME;
            stop_test(state);
            test->phase = OFFLINE_DONE;
        }
        break;
    default: /* DONE cannot re-arm until the Pico is restarted. */
        stop_test(state);
        break;
    }
    state->offline_phase = test->phase;
}
