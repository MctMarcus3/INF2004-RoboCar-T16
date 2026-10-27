#ifndef ROBOCAR_CONFIG_RECORD_H
#define ROBOCAR_CONFIG_RECORD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Two independent flash sectors. Only the inactive sector is replaced. */
#define CONFIG_RECORD_PAYLOAD_MAX 512U
#define CONFIG_RECORD_HEADER_SIZE 16U
#define CONFIG_RECORD_PROGRAM_SIZE 768U /* three physical 256-byte pages */

bool config_record_encode(uint8_t out[CONFIG_RECORD_PROGRAM_SIZE], const void *payload,
                          size_t length, uint32_t generation);
bool config_record_read(const uint8_t *record, size_t capacity, uint32_t *generation,
                        size_t *length);
/* Returns -1 if neither slot is valid; generation comparison permits wrap. */
int config_record_select(const uint8_t *first, const uint8_t *second, size_t capacity);

#endif
