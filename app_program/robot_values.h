#ifndef ROBOT_VALUES_H
#define ROBOT_VALUES_H
#include <stdint.h>

#define ROBOT_BARCODE_SYMBOL_COUNT 44U
#define ROBOT_BARCODE_NONE 63U
uint8_t robot_barcode_id(char code);
char robot_barcode_char(uint8_t id);
#endif