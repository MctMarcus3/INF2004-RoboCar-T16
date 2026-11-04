#include "robot_range_policy.h"
#include "robot_readiness.h"
#include <assert.h>
#include <stdio.h>

static RobotState fresh(void)
{
    RobotState s = {0};
    s.ultrasonic_enabled = 1;
    s.servo_pwm_status = 1;
    s.forward_range_status = RANGE_VALID;
    s.forward_sample_cm = 100;
    s.forward_acquisition_ms = 1000;
    return s;
}

int main(void)
{
    RobotState s = {0};
    assert(robot_forward_range_decision(&s, 0) == FORWARD_UNKNOWN);
    s = fresh();
    const unsigned distances[] = {0, 1, 24, 25, 26, 400, 401, 511};
    const ForwardRangeDecision expected[] = {
        FORWARD_UNKNOWN, FORWARD_OBSTACLE, FORWARD_OBSTACLE, FORWARD_OBSTACLE,
        FORWARD_CLEAR, FORWARD_CLEAR, FORWARD_UNKNOWN, FORWARD_UNKNOWN
    };
    for (unsigned i = 0; i < sizeof(distances) / sizeof(distances[0]); ++i)
    {
        s.forward_sample_cm = distances[i];
        assert(robot_forward_range_decision(&s, 1000) == expected[i]);
    }

    s = fresh();
    s.forward_range_status = RANGE_NO_ECHO;
    s.forward_sample_cm = 0;
    assert(robot_forward_range_decision(&s, 1300) == FORWARD_NO_ECHO);
    assert(robot_forward_range_decision(&s, 1301) == FORWARD_UNKNOWN);
    s.forward_range_status = RANGE_BAD_ECHO;
    assert(robot_forward_range_decision(&s, 1000) == FORWARD_UNKNOWN);
    s.forward_range_status = RANGE_UNAVAILABLE;
    assert(robot_forward_range_decision(&s, 1000) == FORWARD_UNKNOWN);

    s = fresh();
    assert(robot_forward_range_decision(&s, 1300) == FORWARD_CLEAR);
    assert(robot_forward_range_decision(&s, 1301) == FORWARD_UNKNOWN);
    s.forward_sample_cm = 25;
    assert(robot_forward_range_decision(&s, 1301) == FORWARD_UNKNOWN);

    /* A fresh raw close echo must override an older clear median. */
    s.range_valid = 1;
    s.front_distance_cm = 100;
    assert(robot_forward_range_decision(&s, 1000) == FORWARD_OBSTACLE);

    for (unsigned status = RANGE_VALID; status <= RANGE_NO_ECHO; ++status)
    {
        s = fresh();
        s.forward_range_status = status;
        s.ultrasonic_enabled = 0;
        assert(robot_forward_range_decision(&s, 1000) == FORWARD_UNKNOWN);
        s.ultrasonic_enabled = 1;
        for (unsigned phase = 1; phase <= 3; ++phase)
        {
            s.scan_phase = phase;
            assert(robot_forward_range_decision(&s, 1000) == FORWARD_UNKNOWN);
        }
        s.scan_phase = 0;
        for (unsigned pwm = 0; pwm <= 7; ++pwm)
        {
            if (pwm == 1) continue;
            s.servo_pwm_status = pwm;
            assert(robot_forward_range_decision(&s, 1000) == FORWARD_UNKNOWN);
        }
    }

    /* Age remains correct across the 32-bit millisecond timer wrap. */
    s = fresh();
    s.forward_acquisition_ms = UINT32_MAX - 99U;
    assert(robot_forward_range_decision(&s, 200) == FORWARD_CLEAR);
    assert(robot_forward_range_decision(&s, 201) == FORWARD_UNKNOWN);
    s.forward_acquisition_ms = 1020;
    assert(robot_forward_range_decision(&s, 1000) == FORWARD_CLEAR);
    s.forward_acquisition_ms = 1021;
    assert(robot_forward_range_decision(&s, 1000) == FORWARD_UNKNOWN);

    s = fresh();
    s.is_running = 1;
    s.nav_state = NAV_FOLLOW;
    s.forward_range_status = RANGE_NO_ECHO;
    s.forward_sample_cm = 0;
    assert(robot_range_motion_permitted(&s, 1000, MOTION_SPEED, false));
    assert(!robot_range_motion_permitted(&s, 1301, MOTION_SPEED, false));
    assert(!robot_range_motion_permitted(&s, 1000, MOTION_SPEED, true));
    assert(!robot_range_motion_permitted(&s, 1000, MOTION_TURN, false));
    s.nav_state = NAV_RECOVERY;
    assert(!robot_range_motion_permitted(&s, 1000, MOTION_SPEED, false));
    s.nav_state = NAV_FOLLOW;
    s.forward_obstacle_latched = 1;
    assert(robot_forward_range_decision(&s, 1000) == FORWARD_OBSTACLE);
    assert(!robot_range_motion_permitted(&s, 1000, MOTION_SPEED, false));
    assert(robot_forward_range_decision(&s, 1301) == FORWARD_OBSTACLE);
    s.is_running = 0;
    buddy4_snapshot_t imu = {0};
    unsigned blockers = robot_start_blockers(&s, &imu, 1000);
#if ROBOT_MQTT_MANUAL_TEST
    assert(blockers & BLOCK_RANGE);
#else
    assert(!(blockers & (BLOCK_RANGE | BLOCK_CLEARANCE)));
#endif
    s.forward_range_status = RANGE_VALID;
    s.forward_sample_cm = 25;
    s.range_valid = 1;
    s.front_distance_cm = 25;
    s.range_timestamp_ms = 1000;
    assert(robot_start_blockers(&s, &imu, 1000) & BLOCK_CLEARANCE);

    puts("Range policy: distance boundaries, raw obstacle, no echo, invalid data, freshness, scan/PWM gates and timer wrap passed.");
    return 0;
}
