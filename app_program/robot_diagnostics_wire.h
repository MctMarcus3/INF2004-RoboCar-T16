#ifndef ROBOT_DIAGNOSTICS_WIRE_H
#define ROBOT_DIAGNOSTICS_WIRE_H
#include <stddef.h>
#include <stdint.h>
#define ROBOT_DIAGNOSTIC_MAGIC 0xd4U
#define ROBOT_DIAGNOSTIC_BYTES 48U
#define ROBOT_DIAGNOSTIC_QUEUE 32U
#define ROBOT_DIAGNOSTIC_HEADER_BITS 110U
/* Radio-owner transport only: no kernel/task/sensor types in this interface. */
size_t robot_diagnostics_take(uint8_t out[ROBOT_DIAGNOSTIC_BYTES], uint32_t now_ms);
void robot_diagnostics_publish_failed(void);
#endif
