#include "manual_test.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#if ROBOT_MQTT_MANUAL_TEST
static const uint32_t session = 0x12345678U;
static void put(uint8_t p[11], unsigned at, unsigned count, uint32_t value)
{
    for (unsigned i = 0; i < count; ++i)
    {
        if (value & (UINT32_C(1) << i))
        {
            p[(at + i) / 8] |= (uint8_t)(1U << ((at + i) % 8));
        }
    }
}
static void packet(uint8_t p[11], unsigned operation, uint16_t sequence, uint32_t issued)
{
    memset(p, 0, 11);
    put(p, 0, 2, 3);
    put(p, 2, 3, operation);
    put(p, 5, 32, session);
    put(p, 37, 16, sequence);
    put(p, 53, 32, issued);
}
static void healthy(RobotState *s, uint32_t now)
{
    s->application_ready = s->wifi_connected = s->mqtt_connected = 1;
    s->encoder_valid = s->encoder_calibrated = s->ultrasonic_enabled = s->range_valid = 1;
    s->motor_stopped = 1;
    s->motion_failed = 0;
    s->front_distance_cm = 100;
    s->range_timestamp_ms = s->motion_timestamp_ms = s->navigation_timestamp_ms = now;
}
#endif
int main(void)
{
    assert(robot_state_init());
    RobotState *s = robot_state_get();
    uint8_t p[11] = {0};
#if !ROBOT_MQTT_MANUAL_TEST
    p[0] = 3;
    assert(!robot_manual_receive(p, sizeof(p), 1, 1000));
    robot_manual_enable_locked(s, 1000);

    assert(!s->manual_override && !robot_manual_permitted_locked(s, 1000));
    puts("Assessment firmware: manual MQTT command API disabled.");
#else
    healthy(s, 1000);
    assert(!s->manual_result_valid); /* zero-filled sequence/result are not an ACK */
    packet(p, MANUAL_ARM, 65534, 1000);
    FILE *golden = fopen("manual_command_golden.hex", "r");
    assert(golden);
    for (unsigned i = 0; i < 11; ++i)
    {
        unsigned byte;
        assert(fscanf(golden, "%2x", &byte) == 1);
        assert(byte == p[i]);
    }
    fclose(golden);
    assert(!robot_manual_receive(p, 11, session, 1000)); /* no local enable */
    assert(s->manual_result == MANUAL_RESULT_NO_PERMISSION);
    assert(s->manual_result_valid);
    assert(s->manual_result_sequence == 65534U);
    assert(robot_manual_receive_result(p, 10, session, 1000) == MANUAL_RESULT_MALFORMED);
    assert(robot_manual_receive_result(p, 11, session + 1U, 1000) == MANUAL_RESULT_WRONG_SESSION);
    assert(robot_manual_receive_result(p, 11, session, 1601) == MANUAL_RESULT_STALE_COMMAND);
    /* Failed faulted readiness must not clear the controller's failure latch. */
    s->motion_failed = 1;
    robot_manual_enable_locked(s, 1000);
    assert(s->motion_failed && !s->manual_override);
    healthy(s, 1000);
    robot_manual_enable_locked(s, 1000);
    assert(!s->manual_result_valid); /* new local permission starts a new ACK baseline */
    uint8_t waiting_hold[11];
    packet(waiting_hold, MANUAL_HOLD, 0, 1000);
    assert(!robot_manual_receive(waiting_hold, 11, session, 1000)); /* HOLD cannot ARM */
    assert(s->manual_result == MANUAL_RESULT_ARM_REQUIRED && s->manual_result_sequence == 0);
    assert(s->manual_override && s->nav_state == MANUAL_READY && !s->is_running);
    MotionRequest request;
    robot_manual_request_locked(s, 1000, &request);
    assert(request.mode == MOTION_STOP && !robot_manual_permitted_locked(s, 1000));
    assert(robot_manual_receive(p, 11, session, 1000));
    assert(s->manual_result == MANUAL_RESULT_ACCEPTED && s->manual_result_sequence == 65534U);
    robot_manual_request_locked(s, 1000, &request);
    assert(request.mode == MOTION_STOP && s->nav_state == MANUAL_ARMED);
    packet(p, MANUAL_FORWARD, 65535, 1010);
    healthy(s, 1010);
    assert(robot_manual_receive(p, 11, session, 1010));
    assert(!robot_manual_receive(p, 11, session, 1010)); /* duplicate cannot renew lease */
    assert(s->manual_result == MANUAL_RESULT_REPLAY);
    robot_manual_request_locked(s, 1010, &request);
    assert(request.mode == MOTION_SPEED && request.left_dcms == 50 && request.right_dcms == 50);
    assert(s->nav_state == MANUAL_DRIVING);
    packet(p, MANUAL_LEFT, 0, 1020);
    healthy(s, 1020);
    assert(robot_manual_receive(p, 11, session, 1020)); /* sequence wrap */
    robot_manual_request_locked(s, 1020, &request);
    assert(request.left_dcms == -50 && request.right_dcms == 50);
    packet(p, MANUAL_RIGHT, 1, 1030);
    healthy(s, 1030);
    assert(robot_manual_receive(p, 11, session, 1030));
    robot_manual_request_locked(s, 1030, &request);
    assert(request.left_dcms == 50 && request.right_dcms == -50);
    packet(p, MANUAL_BACKWARD, 2, 1040);
    healthy(s, 1040);
    assert(robot_manual_receive(p, 11, session, 1040));
    robot_manual_request_locked(s, 1040, &request);
    assert(request.left_dcms == -50 && request.right_dcms == -50);
    packet(p, MANUAL_HOLD, 3, 1050);
    healthy(s, 1050);
    assert(robot_manual_receive(p, 11, session, 1050));
    robot_manual_request_locked(s, 1050, &request);
    assert(request.mode == MOTION_STOP && s->nav_state == MANUAL_ARMED);
    packet(p, MANUAL_FORWARD, 4, 500);
    assert(!robot_manual_receive(p, 11, session, 1050));
    packet(p, MANUAL_FORWARD, 4, 1050);
    assert(!robot_manual_receive(p, 11, session + 1, 1050));
    assert(!robot_manual_receive(p, 10, session, 1050));
    p[10] |= 0x80;
    assert(!robot_manual_receive(p, 11, session, 1050));
    p[10] &= 0x7f;
    packet(p, MANUAL_STOP, 4, 1050);
    assert(robot_manual_receive(p, 11, session, 1050));
    assert(!s->manual_override && s->safety_stop);
    packet(p, MANUAL_ARM, 5, 1050);
    assert(!robot_manual_receive(p, 11, session, 1050)); /* no network re-arm */
    healthy(s, 2000);
    robot_manual_enable_locked(s, 2000);
    packet(p, MANUAL_ARM, 0, 2000);
    assert(robot_manual_receive(p, 11, session, 2000));
    packet(p, MANUAL_FORWARD, 1, 2000);
    healthy(s, 2400);
    assert(robot_manual_receive(p, 11, session, 2400));
    healthy(s, 2499);
    assert(robot_manual_permitted_locked(s, 2499));
    healthy(s, 2500);
    assert(!robot_manual_permitted_locked(s, 2500));
    robot_manual_request_locked(s, 2500, &request);
    assert(!s->manual_override && request.mode == MOTION_STOP);
    /* Health gates affect the final actuator permission, even with a live lease. */
    healthy(s, 3000);
    robot_manual_enable_locked(s, 3000);
    packet(p, MANUAL_ARM, 0, 3000);
    assert(robot_manual_receive(p, 11, session, 3000));
    s->mqtt_connected = 0;
    assert(!robot_manual_permitted_locked(s, 3000));
    s->mqtt_connected = 1;
    s->front_distance_cm = 25;
    assert(!robot_manual_permitted_locked(s, 3000));
    s->front_distance_cm = 26;
    assert(robot_manual_permitted_locked(s, 3000));
    s->diagnostic_scan = 1;
    assert(!robot_manual_permitted_locked(s, 3000));
    s->diagnostic_scan = 0;
    s->encoder_valid = 0;
    assert(!robot_manual_permitted_locked(s, 3000));
    s->encoder_valid = 1;
    s->ultrasonic_enabled = 0;
    assert(!robot_manual_permitted_locked(s, 3000));
    healthy(s, 3000);
    /* Known register faults make requested angle geometry untrustworthy. Zero
     * is retained for legacy/initial host fixtures; real readback status1 is OK. */
    packet(p, MANUAL_HOLD, 1, 3000);
    for (unsigned status = 2; status <= 5; ++status)
    {
        s->servo_pwm_status = status;
        assert(!robot_manual_permitted_locked(s, 3000));
        assert(robot_manual_receive_result(p, 11, session, 3000) ==
               MANUAL_RESULT_SENSOR_UNHEALTHY);
    }
    s->servo_pwm_status = 1;
    assert(robot_manual_receive_result(p, 11, session, 3000) == MANUAL_RESULT_ACCEPTED);
    s->range_timestamp_ms = 2699;
    assert(!robot_manual_permitted_locked(s, 3000));
    /* A zero-speed HOLD can maintain an already accepted ARM while the GUI
     * waits more than500ms for its state acknowledgement. It never drives. */
    healthy(s, 4000);
    robot_manual_enable_locked(s, 4000);
    packet(p, MANUAL_ARM, 0, 4000);
    assert(robot_manual_receive(p, 11, session, 4000));
    for (unsigned i = 1; i <= 7; ++i)
    {
        uint32_t now = 4000U + i * 100U;
        healthy(s, now);
        packet(p, MANUAL_HOLD, (uint16_t)i, now);
        assert(robot_manual_receive(p, 11, session, now));
        robot_manual_request_locked(s, now, &request);
        assert(request.mode == MOTION_STOP && s->nav_state == MANUAL_ARMED);
        assert(robot_manual_permitted_locked(s, now));
    }
    packet(p, MANUAL_STOP, 8, 4700);
    assert(robot_manual_receive(p, 11, session, 4700));
    /* An acquisition publisher may complete after the caller captures now.
     * A bounded 1..20ms skew is fresh, never wrapped into 65535ms staleness. */
    healthy(s, 5000);
    s->range_timestamp_ms = s->motion_timestamp_ms = s->navigation_timestamp_ms = 5010;
    robot_manual_enable_locked(s, 5000);
    assert(s->manual_override);
    packet(p, MANUAL_ARM, 0, 5000);
    assert(robot_manual_receive_result(p, 11, session, 5000) == MANUAL_RESULT_ACCEPTED);
    s->navigation_timestamp_ms = 5021;
    packet(p, MANUAL_HOLD, 1, 5000);
    assert(robot_manual_receive_result(p, 11, session, 5000) == MANUAL_RESULT_SENSOR_UNHEALTHY);
    healthy(s, 5000);
    s->imu_calibrating = 1;
    assert(!robot_manual_permitted_locked(s, 5000));
    s->imu_calibrating = 0;
    packet(p, MANUAL_STOP, 1, 5000);
    assert(robot_manual_receive(p, 11, session, 5000));
    healthy(s, 6000);
    robot_manual_enable_locked(s, 6000);
    s->motor_stopped = 0;
    packet(p, MANUAL_ARM, 0, 6000);
    assert(robot_manual_receive_result(p, 11, session, 6000) == MANUAL_RESULT_ROBOT_MOVING);
    s->motor_stopped = 1;
    s->safety_stop = 1;
    assert(robot_manual_receive_result(p, 11, session, 6000) == MANUAL_RESULT_SAFETY_HOLD);
    s->safety_stop = 0;
    healthy(s, 21000);
    packet(p, MANUAL_ARM, 0, 21000);
    assert(robot_manual_receive_result(p, 11, session, 21000) == MANUAL_RESULT_PERMISSION_EXPIRED);
    healthy(s, UINT32_MAX - 100U);
    robot_manual_enable_locked(s, UINT32_MAX - 100U);
    packet(p, MANUAL_ARM, 0, UINT32_MAX - 100U);
    assert(robot_manual_receive(p, 11, session, UINT32_MAX - 100U));
    healthy(s, 398);
    assert(robot_manual_permitted_locked(s, 398));
    healthy(s, 399);
    assert(!robot_manual_permitted_locked(s, 399));
    puts("MQTT manual: C/Python golden, local permission, fixed directions, sequence/time wrap, "
         "stale/replayed/malformed/session rejection, STOP and sender-based 500ms lease passed.");
#endif
    return 0;
}
