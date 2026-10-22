#include "offline_test.h"
#include "robot_hardware.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    OfflineTest test = {0};
    RobotState state = {0};
    offline_test_update(&test, 0, OFFLINE_STOP_ENCODER, &state);
    offline_test_update(&test, 50000, OFFLINE_STOP_ENCODER, &state);
    assert(!state.is_running && state.current_action == ACT_STOP);
    offline_test_update(&test, 60000, OFFLINE_STOP_NONE, &state);
    assert(state.offline_delay_seconds == 5);
    offline_test_update(&test, 61000, OFFLINE_STOP_NONE, &state);
    assert(state.offline_delay_seconds == 4);
    offline_test_update(&test, 60000 + ROBOT_OFFLINE_START_DELAY_MS - 1U, OFFLINE_STOP_NONE, &state);
    assert(!state.is_running);
    offline_test_update(&test, 60000 + ROBOT_OFFLINE_START_DELAY_MS, OFFLINE_STOP_NONE, &state);
    assert(state.is_running && state.current_action == ACT_LINE_FOLLOW);
    uint32_t started = test.since_ms;
    offline_test_update(&test, started + ROBOT_OFFLINE_RUN_MS - 1U, OFFLINE_STOP_NONE, &state);
    assert(state.is_running);
    offline_test_update(&test, started + ROBOT_OFFLINE_RUN_MS, OFFLINE_STOP_NONE, &state);
    assert(!state.is_running && state.current_action == ACT_STOP);
    assert(state.offline_phase == OFFLINE_DONE && state.offline_stop_reason == OFFLINE_STOP_TIME);
    offline_test_update(&test, 200000, OFFLINE_STOP_NONE, &state);
    assert(!state.is_running && test.phase == OFFLINE_DONE);
    test = (OfflineTest){0};
    offline_test_update(&test, 0, OFFLINE_STOP_NONE, &state);
    offline_test_update(&test, 1, OFFLINE_STOP_ENCODER, &state); /* failed readiness restarts delay */
    assert(state.offline_delay_resets == 1 && state.offline_delay_reset_reason == OFFLINE_STOP_ENCODER);
    offline_test_update(&test, 10000, OFFLINE_STOP_NONE, &state);
    assert(!state.is_running && test.phase == OFFLINE_DELAY);
    assert(state.offline_delay_seconds == 5);
    offline_test_update(&test, 10000 + ROBOT_OFFLINE_START_DELAY_MS, OFFLINE_STOP_NONE, &state);
    offline_test_update(&test, 10001 + ROBOT_OFFLINE_START_DELAY_MS, OFFLINE_STOP_ENCODER, &state);
    assert(!state.is_running && test.phase == OFFLINE_DONE); /* fault stops and latches */
    assert(state.offline_stop_reason == OFFLINE_STOP_ENCODER);
    for (OfflineStopReason fault = OFFLINE_STOP_ENCODER; fault <= OFFLINE_STOP_IMU; ++fault) {
        test = (OfflineTest){.phase = OFFLINE_RUN};
        state.is_running = 1;
        state.current_action = ACT_LINE_FOLLOW;
        offline_test_update(&test, 1, fault, &state);
        assert(!state.is_running && state.offline_stop_reason == fault);
        offline_test_update(&test, 2, OFFLINE_STOP_NONE, &state);
        assert(state.offline_stop_reason == fault); /* retain cause after transient clears */
    }
    test = (OfflineTest){0};
    offline_test_update(&test, UINT32_MAX - 999U, OFFLINE_STOP_NONE, &state);
    offline_test_update(&test, ROBOT_OFFLINE_START_DELAY_MS - 1000U, OFFLINE_STOP_NONE, &state);
    assert(state.is_running); /* modulo clock wrap */
    state.current_action = ACT_STOP; /* barcode/local STOP must not auto-resume */
    offline_test_update(&test, ROBOT_OFFLINE_START_DELAY_MS - 999U, OFFLINE_STOP_NONE, &state);
    assert(!state.is_running && test.phase == OFFLINE_DONE);
    assert(state.offline_stop_reason == OFFLINE_STOP_ACTION);
    test = (OfflineTest){0};
    state.offline_delay_resets = 0;
    for (uint32_t i=0; i<20; ++i) {
        offline_test_update(&test, i*1000U, OFFLINE_STOP_NONE, &state);
        offline_test_update(&test, i*1000U+1U, OFFLINE_STOP_ENCODER, &state);
    }
    assert(!state.is_running && state.offline_delay_resets == 15);
    assert(state.offline_delay_reset_reason == OFFLINE_STOP_ENCODER);
    puts("Offline test: readiness/delay, timed stop, faults, no re-arm and clock wrap passed.");
}
