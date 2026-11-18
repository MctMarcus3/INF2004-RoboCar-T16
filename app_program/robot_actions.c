#include "robot_actions.h"
#include "robot_values.h"

/* 39 Code39 symbols x 3 action bits = 117 bits (15 byte container). */
static uint8_t mappings[15];
void robot_actions_set_mapping(char code, RobotAction act)
{
    unsigned id = robot_barcode_id(code);
    if (id >= 39U || act > ACT_STOP)
    {
        return;
    }
    unsigned at = id * 3U, byte = at / 8U, shift = at % 8U;
    unsigned word = mappings[byte];
    if (byte + 1U < sizeof(mappings))
    {
        word |= (unsigned)mappings[byte + 1U] << 8U;
    }
    word = (word & ~(7U << shift)) | ((unsigned)act << shift);
    mappings[byte] = (uint8_t)word;
    if (byte + 1U < sizeof(mappings))
    {
        mappings[byte + 1U] = (uint8_t)(word >> 8U);
    }
}
RobotAction robot_actions_get_for_code(char code)
{
    unsigned id = robot_barcode_id(code);
    if (id >= 39U)
    {
        return ACT_LINE_FOLLOW;
    }
    unsigned at = id * 3U, byte = at / 8U, shift = at % 8U, word = mappings[byte];
    if (byte + 1U < sizeof(mappings))
    {
        word |= (unsigned)mappings[byte + 1U] << 8U;
    }
    return (RobotAction)((word >> shift) & 7U);
}
void robot_actions_init(void)
{
    for (unsigned i = 0; i < sizeof(mappings); ++i)
    {
        mappings[i] = 0;
    }
    const char codes[] = "ABCDE12345S0";
    const uint8_t actions[] = {ACT_TURN_LEFT,  ACT_TURN_RIGHT, ACT_STRAIGHT,
                               ACT_UTURN_LEFT, ACT_UTURN_RIGHT,
                               ACT_TURN_LEFT,  ACT_TURN_RIGHT, ACT_STRAIGHT,
                               ACT_UTURN_LEFT, ACT_UTURN_RIGHT,
                               ACT_STOP,       ACT_STOP};
    for (unsigned i = 0; i < sizeof(actions); ++i)
    {
        robot_actions_set_mapping(codes[i], (RobotAction)actions[i]);
    }
}

const char *robot_action_to_string(RobotAction act)
{
    switch (act)
    {
    case ACT_STRAIGHT:
        return "STRAIGHT";
    case ACT_TURN_LEFT:
        return "TURN_LEFT";
    case ACT_TURN_RIGHT:
        return "TURN_RIGHT";
    case ACT_UTURN_LEFT:
        return "UTURN_LEFT";
    case ACT_UTURN_RIGHT:
        return "UTURN_RIGHT";
    case ACT_STOP:
        return "STOP";
    default:
        return "LINE_FOLLOW";
    }
}
