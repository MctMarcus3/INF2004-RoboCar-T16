#include "robot_values.h"
static const char symbols[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-* ";
uint8_t robot_barcode_id(char code) {
    for (unsigned i = 0; i < sizeof(symbols)-1U; ++i)
        if (symbols[i] == code) return (uint8_t)i;
    return ROBOT_BARCODE_NONE;
}
char robot_barcode_char(uint8_t id) {
    return id < sizeof(symbols)-1U ? symbols[id] : '?';
}
