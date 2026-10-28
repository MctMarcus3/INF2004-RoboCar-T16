#include "robot_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
int main(void)
{
    RobotState s = {0};
    s.current_action = ACT_STOP;
    s.is_running = 1;
    s.obstacle_detected = 1;
    s.line_left = 1;
    s.last_barcode = robot_barcode_id('S');
    s.encoder_calibrated = 1;
    s.encoder_valid = 1;
    s.left_speed_dcms = -1000;
    s.right_speed_dcms = 1000;
    s.left_target_dcms = 0;
    s.right_target_dcms = -500;
    s.left_pwm = -20;
    s.right_pwm = 55;
    s.front_distance_cm = 400;
    s.left_encoder_count = 0x12345678;
    s.right_encoder_count = 0xfedcba98;
    s.left_encoder_invalid = 0x4321;
    s.right_encoder_invalid = 0x8765;
    const uint8_t expected[26] = {0xaa, 0x55, 0x6e, 0xdc, 0x00, 0x80, 0x3e, 0xfa, 0xe8,
                                  0x03, 0xb5, 0x09, 0xf9, 0xe3, 0x59, 0xd1, 0x48, 0x60,
                                  0xea, 0x72, 0xfb, 0x87, 0x0c, 0x95, 0x1d, 0x02};
    uint8_t out[26];
    assert(robot_telemetry_encode(&s, 31, 0x55aa, out));
    assert(!memcmp(out, expected, sizeof(out)));
    RobotCommand command;
    robot_actions_init();
    assert(robot_actions_get_for_code('A') == ACT_TURN_LEFT);
    for (unsigned code = 0; code < 39; ++code)
    {
        for (unsigned action = 0; action < 7; ++action)
        {
            unsigned packed = 2U | (code << 2U) | (action << 8U);
            uint8_t p[2] = {(uint8_t)packed, (uint8_t)(packed >> 8U)};
            assert(robot_command_decode(p, 2, &command) && command.kind == 2 &&
                   command.code == code && command.action == action);
            RobotState before = s;
            robot_command_apply(&command, &s);
            assert(!memcmp(&before, &s, sizeof(s)));
            assert(robot_actions_get_for_code(robot_barcode_char((uint8_t)code)) ==
                   (RobotAction)action);
        }
    }
    for (unsigned period = 100; period <= 10000; ++period)
    {
        unsigned packed = 1U | ((period - 100U) << 2U);
        uint8_t p[2] = {(uint8_t)packed, (uint8_t)(packed >> 8U)};
        assert(robot_command_decode(p, 2, &command) && command.kind == 1 &&
               command.period_offset + 100U == period);
        RobotState before = s;
        robot_command_apply(&command, &s);
        assert(!memcmp(&before, &s, sizeof(s)));
    }
    for (unsigned value = 0; value < 256; ++value)
    {
        uint8_t byte = (uint8_t)value;
        assert(robot_command_decode(&byte, 1, &command) ==
               (value == 0 || value == 4 || value == 8));
    }
    for (unsigned enabled = 0; enabled <= 1U; ++enabled)
        for (unsigned offset = 0; offset <= 118U; ++offset)
        {
            unsigned value = 12U | (enabled << 4U) | (offset << 5U);
            uint8_t packet[2] = {(uint8_t)value, (uint8_t)(value >> 8U)};
            assert(robot_command_decode(packet, 2, &command) && !command.kind &&
                   command.code == 3U);
            assert(command.auto_scan_enabled == enabled &&
                   command.auto_scan_period_offset == offset);
            RobotState before = s;
            robot_command_apply(&command, &s); /* dispatcher owns actual settings */
            assert(!memcmp(&before, &s, sizeof(s)));
        }
    unsigned accepted = 0;
    for (unsigned value = 0; value <= 65535U; ++value)
    {
        uint8_t packet[2] = {(uint8_t)value, (uint8_t)(value >> 8U)};
        bool valid = ((value & 3U) == 1U && (value >> 2U) <= 9900U) ||
                     ((value & 3U) == 2U && !(value >> 11U) && ((value >> 2U) & 63U) < 39U &&
                      ((value >> 8U) & 7U) < 7U) ||
                     ((value & 15U) == 12U && !(value >> 12U) && (value >> 5U) <= 118U);
        assert(robot_command_decode(packet, 2, &command) == valid);
        if (valid)
            ++accepted;
    }
    assert(accepted == 9901U + 273U + 238U);
    uint8_t bad[] = {0xff, 0xff};
    assert(!robot_command_decode(bad, 2, &command));
    bad[0] = 0;
    bad[1] = 0;
    assert(!robot_command_decode(bad, 2, &command));
    s.last_barcode = 63;
    s.front_distance_cm = 401;
    assert(!robot_telemetry_encode(&s, 0, 0, out));
    printf("Vehicle protocol: golden202-bit legacy frame, all65536 two-byte words, 9901 rates, "
           "273 mappings, 238 auto-scan settings and calibration opcode; RobotState=%zu bytes.\n",
           sizeof(s));
}
