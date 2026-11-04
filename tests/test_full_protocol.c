#include "robot_protocol.h"
#include "robot_range_policy.h"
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
static unsigned read_bits(const uint8_t *p, unsigned start, unsigned count)
{
    unsigned value = 0;
    for (unsigned bit = 0; bit < count; ++bit)
        value |= ((unsigned)(p[(start + bit) / 8U] >> ((start + bit) % 8U)) & 1U) << bit;
    return value;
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
    /* Range-validation readiness now requires an actual fresh forward sample. */
    s.forward_range_status = RANGE_VALID;
    s.forward_sample_cm = 321;
    s.forward_acquisition_ms = 59960;
    s.servo_pwm_status = 1;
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
        0xc,  0x39, 0xf,  0x0,  0x5,  0x0,  0xa,  0x80, 0xa,  0x0,  0x0,  0xc0, 0x0e, 0x0d, 0x00};
    assert(robot_full_encode(&s, &imu, 27, 0x12345678, 0x3210, 60000, 2345, out));
    assert(sizeof(expected) == 105U && !memcmp(out, expected, sizeof(expected)));
    assert(ROBOT_FULL_BITS == 1075U && sizeof(out) == 135U && !(out[134] & 0xf8U));
    s.scan_pwm_fault = 1;
    assert(robot_full_encode(&s, &imu, 27, 0x12345678, 0x3210, 60000, 2345, out));
    assert(out[127] & 0x20U);
    s.scan_pwm_fault = 0;
    s.auto_scan_enabled = 1;
    s.auto_scan_period_offset = 118;
    s.auto_scan_state = 7;
    s.scan_duration_ms = 8123;
    s.scan_elapsed_ms = 4321;
    s.scan_progress = 18;
    s.servo_pwm_status = 1;
    s.servo_pulse_us = 1444;
    s.imu_calibration_status = 4;
    s.imu_calibration_progress = 199;
    s.imu_calibration_retained = 1;
    s.imu_calibration_sequence = 0xbeef;
    s.imu_calibration_reason = 4;
    s.imu_calibration_bias_x = -153;
    s.imu_calibration_bias_y = 0;
    s.imu_calibration_bias_z = 153;
    s.manual_result_valid = 1;
    s.manual_result = 11;
    s.manual_result_sequence = 0x5678;
    s.wifi_connected = s.mqtt_connected = 1;
    s.wifi_phase = WIFI_PHASE_CONNECTED;
    s.ip_addr = UINT32_C(0xc0a81249);
    const uint8_t extension[23] = {0xb6, 0x7f, 0xf7, 0x23, 0x1c, 0x42, 0x86, 0xb4,
                                   0x78, 0xfc, 0xdd, 0x97, 0x00, 0x32, 0xc9, 0xbc,
                                   0x78, 0x56, 0x2f, 0x49, 0x02, 0x15, 0x18};
    uint8_t full_expected[ROBOT_FULL_BYTES] = {0};
    memcpy(full_expected, expected, sizeof(expected));
    /* Link-ready removes BLOCK_NETWORK from the legacy-prefix blocker mask. */
    full_expected[102] = 0x06;
    memcpy(full_expected + sizeof(expected), extension, sizeof(extension));
    assert(robot_full_encode(&s, &imu, 27, 0x12345678, 0x3210, 60000, 2345, out));
    assert(!memcmp(out, full_expected, sizeof(out)));
#define REJECT(field, value)                                                                       \
    do                                                                                             \
    {                                                                                              \
        RobotState bad = s;                                                                        \
        bad.field = value;                                                                         \
        assert(!robot_full_encode(&bad, &imu, 0, 1, 1, 60000, 200, out));                          \
    } while (0)
    REJECT(auto_scan_period_offset, 119);
    REJECT(scan_progress, 19);
    REJECT(servo_pwm_status, 6);
    REJECT(servo_pulse_us, 2501);
    REJECT(imu_calibration_status, 6);
    REJECT(imu_calibration_progress, 201);
    REJECT(imu_calibration_bias_x, -154);
    REJECT(imu_calibration_bias_y, 154);
    REJECT(manual_result, 12);
    REJECT(wifi_phase, 7);
    REJECT(fine_start_offset, 102);
#undef REJECT
    RobotState fine_state = s;
    s.fine_start_offset = 101; /* 130, 135, 140, 145, 150 degrees */
    s.scan_targeted = 1;
    for (unsigned i = 0; i < 5; ++i) scan_set(s.fine_distances, i, 400U-i);
    assert(robot_full_encode(&s, &imu, 0, 1, 1, 60000, 200, out));
    assert(read_bits(out, 1022, 1) == 1 && read_bits(out, 1023, 7) == 101);
    for (unsigned i = 0; i < 5; ++i) assert(read_bits(out, 1030+9*i, 9) == 400U-i);
    s.fine_start_offset = 0;
    assert(!robot_full_encode(&s, &imu, 0, 1, 1, 60000, 200, out));
    s.fine_start_offset = 101;
    s.fine_distances[5] |= 0x20U;
    assert(!robot_full_encode(&s, &imu, 0, 1, 1, 60000, 200, out));
    s = fine_state;
    RobotState saved_state = s;
    buddy4_snapshot_t saved_imu = imu;
    const unsigned age_offsets[5] = {176, 462, 734, 750, 766};
    for (unsigned future = 1; future <= 21U; ++future)
    {
        /* A second core can publish after the encoder sampled uptime. Bounded
         * 20ms ordering skew is age0; a farther future is invalid, never fresh. */
        s.range_timestamp_ms = s.profile_timestamp_ms = s.line_timestamp_ms =
            s.motion_timestamp_ms = 60000U + future;
        imu.timestamp_us = (uint64_t)(60000U + future) * 1000U;
        assert(robot_full_encode(&s, &imu, 0, 1, 1, 60000, 200, out));
        for (unsigned i = 0; i < 5U; ++i)
            assert(read_bits(out, age_offsets[i], 16U) == (future <= 20U ? 0U : 65535U));
    }
    s = saved_state;
    imu = saved_imu;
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
    puts("Full protocol: unchanged105-byte prefix, 1075-bit/135-byte feature golden, "
         "cross-core20ms age-skew, heartbeat and semantic range rejection passed.");
}
