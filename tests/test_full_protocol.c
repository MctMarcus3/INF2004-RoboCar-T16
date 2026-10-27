#include "robot_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static void scan_set(uint8_t *p, unsigned index, unsigned value)
{
    for (unsigned bit = 0; bit < 9U; ++bit)
    {
        if (value & (1U << bit))
        {
            p[(index * 9U + bit) / 8U] |= (uint8_t)(1U << ((index * 9U + bit) % 8U));
        }
    }
}
int main(void)
{
    RobotState s = {0};
    buddy4_snapshot_t imu = {0};
    s.current_action = ACT_TURN_LEFT;
    s.is_running = 1;
    s.nav_state = 2;
    s.line_state = 1;
    s.motion_busy = 1;
    s.line_left = 1;
    s.last_barcode = robot_barcode_id('A');
    s.encoder_calibrated = 1;
    s.encoder_valid = 1;
    s.left_speed_dcms = -123;
    s.right_speed_dcms = 999;
    s.left_target_dcms = 150;
    s.right_target_dcms = -401;
    s.left_pwm = -20;
    s.right_pwm = 75;
    s.front_distance_cm = 321;
    s.range_valid = 1;
    s.range_timestamp_ms = 59960;
    s.left_encoder_count = 0x12345678;
    s.right_encoder_count = 0xfedcba98;
    s.left_encoder_invalid = 45;
    s.right_encoder_invalid = 46;
    s.left_distance_mm = -123456;
    s.right_distance_mm = 123456;
    s.profile_ready = 1;
    s.profile_valid = 1;
    s.scan_phase = 3;
    s.scan_angle_deg = 150;
    s.closest_distance_cm = 100;
    s.closest_angle_deg = 90;
    s.apparent_width_cm = 333;
    s.left_clearance_cm = 123;
    s.right_clearance_cm = 234;
    s.profile_sequence = 333;
    s.ultrasonic_enabled = 1;
    s.profile_timestamp_ms = 59940;
    s.line_timestamp_ms = 59980;
    s.motion_timestamp_ms = 59960;
    s.barcode_dropped_edges = 42;
    unsigned returns[13] = {0, 1, 4, 12, 33, 70, 100, 200, 250, 300, 350, 399, 400};
    for (unsigned i = 0; i < 13U; ++i)
    {
        scan_set(s.scan_distances, i, returns[i]);
    }
    imu.flags = 3;
    imu.pitch_cd = -1234;
    imu.roll_cd = 5678;
    imu.heading_cd = 35999;
    imu.turn_ddps = -7001;
    imu.state = 2U | (7U << 2U);
    imu.current_height_mm = -15;
    imu.last_height_mm = 777;
    imu.maximum_height_mm = 999;
    imu.sequence = 1;
    imu.timestamp_us = 59950000;
    imu.completed_humps = 5;
    imu.impact_count = 6;
    imu.height_valid = 1;
    imu.height_source = 1;
    uint8_t out[ROBOT_FULL_BYTES];
    const uint8_t expected[] = {
        0xc3, 0xb3, 0xa2, 0x91, 0x80, 0x90, 0x1,  0x53, 0x7,  0x0,  0x28, 0x46, 0x54, 0x42, 0x29,
        0xb7, 0xed, 0xf9, 0x7e, 0xbc, 0x52, 0xd0, 0x28, 0x0,  0x1b, 0xcf, 0x8a, 0x46, 0x2,  0x53,
        0x97, 0xdb, 0xbf, 0x5,  0xc0, 0x5,  0x0,  0xb8, 0xc3, 0xff, 0x1f, 0x48, 0x3c, 0x0,  0x60,
        0xc0, 0xca, 0xe3, 0xc7, 0xf5, 0xc9, 0x78, 0xc,  0xf8, 0xec, 0x25, 0x7c, 0xbe, 0xc,  0xc0,
        0xb6, 0x24, 0xa3, 0xd5, 0xd4, 0x1e, 0x75, 0x4d, 0x1,  0x5,  0x0,  0x0,  0x0,  0x6,  0x0,
        0x0,  0x0,  0x0,  0x2,  0x10, 0x60, 0x10, 0xc2, 0x8,  0x19, 0x64, 0xfa, 0x58, 0x7a, 0x7d,
        0xc,  0x39, 0xf,  0x0,  0x5,  0x0,  0xa,  0x80, 0xa,  0x0,  0x0,  0xc0, 0x0e, 0x0c, 0x00};
    assert(robot_full_encode(&s, &imu, 27, 0x12345678, 0x3210, 60000, 2345, out));
    assert(sizeof(expected) == sizeof(out) && !memcmp(out, expected, sizeof(out)));
    imu.heading_cd = 36000;
    assert(!robot_full_encode(&s, &imu, 27, 1, 1, 60000, 200, out));
    imu.heading_cd = 35999;
    s.front_distance_cm = 401;
    assert(!robot_full_encode(&s, &imu, 27, 1, 1, 60000, 200, out));
    s.front_distance_cm = 321;
    assert(!robot_full_encode(&s, &imu, 32, 1, 1, 60000, 200, out));
    assert(!robot_full_encode(&s, &imu, 0, 1, 1, 60000, 99, out));
    assert(!robot_full_encode(&s, &imu, 0, 1, 1, 60000, 10001, out));
    uint8_t heartbeat[ROBOT_HEARTBEAT_BYTES];
    const uint8_t expected_heartbeat[] = {0x8b, 0x67, 0x45, 0x23, 0x1, 0x21,
                                          0x3,  0xa6, 0xe,  0x0,  0x0};
    robot_heartbeat_encode(0x12345678, 0x3210, 60000, true, heartbeat);
    assert(!memcmp(heartbeat, expected_heartbeat, sizeof(heartbeat)));
    puts("Full protocol: C/Python 840-bit all-subsystem golden vector, heartbeat and invalid "
         "ranges passed.");
}
