#include "robot_values.h"

/* Complete 44-character Code 39 symbol table (index 37 is '*' start/stop delimiter) */
static const char symbols[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-* .$/+%";
_Static_assert(sizeof(symbols) - 1U == ROBOT_BARCODE_SYMBOL_COUNT,
               "Code 39 symbol table must contain 44 entries");

uint8_t robot_barcode_id(char code)
{
    for (unsigned i = 0; i < ROBOT_BARCODE_SYMBOL_COUNT; ++i)
    {
        if (symbols[i] == code)
        {
            return (uint8_t)i;
        }
    }
    return ROBOT_BARCODE_NONE;
}

char robot_barcode_char(uint8_t id)
{
    return id < ROBOT_BARCODE_SYMBOL_COUNT ? symbols[id] : '?';
}