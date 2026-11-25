#include "robot_actions.h"
#include "robot_values.h"

/* 44 Code39 symbols x 3 action bits = 132 bits (17 byte container). */
static uint8_t mappings[17];

static void set_id_action(unsigned id, RobotAction act)
{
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

static RobotAction get_id_action(unsigned id)
{
    unsigned at = id * 3U, byte = at / 8U, shift = at % 8U, word = mappings[byte];
    if (byte + 1U < sizeof(mappings))
    {
        word |= (unsigned)mappings[byte + 1U] << 8U;
    }
    return (RobotAction)((word >> shift) & 7U);
}

void robot_actions_set_mapping(char code, RobotAction act)
{
    unsigned id = robot_barcode_id(code);
    if (id >= ROBOT_BARCODE_SYMBOL_COUNT || act > ACT_STOP)
    {
        return;
    }
    /* Keep strictly 1 symbol per action so two sets never compete */
    if (act != ACT_LINE_FOLLOW)
    {
        for (unsigned i = 0; i < ROBOT_BARCODE_SYMBOL_COUNT; ++i)
        {
            if (i != id && get_id_action(i) == act)
            {
                set_id_action(i, ACT_LINE_FOLLOW);
            }
        }
    }
    set_id_action(id, act);
}

RobotAction robot_actions_get_for_code(char code)
{
    unsigned id = robot_barcode_id(code);
    if (id >= ROBOT_BARCODE_SYMBOL_COUNT)
    {
        return ACT_LINE_FOLLOW;
    }
    return get_id_action(id);
}

uint64_t robot_actions_mapped_mask(void)
{
    uint64_t mask = 0ULL;
    for (unsigned i = 0; i < ROBOT_BARCODE_SYMBOL_COUNT; ++i)
    {
        if (i != 37U && get_id_action(i) != ACT_LINE_FOLLOW)
        {
            mask |= UINT64_C(1) << i;
        }
    }
    return mask;
}

void robot_actions_init(void)
{
    for (unsigned i = 0; i < sizeof(mappings); ++i)
    {
        mappings[i] = 0;
    }
    /* Single default letter set only */
    const char codes[] = "ABCDES";
    const uint8_t actions[] = {ACT_TURN_LEFT,  ACT_TURN_RIGHT, ACT_STRAIGHT,
                               ACT_UTURN_LEFT, ACT_UTURN_RIGHT, ACT_STOP};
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