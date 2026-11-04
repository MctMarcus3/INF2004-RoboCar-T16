#ifndef HUMP_RESULT_H
#define HUMP_RESULT_H
#include <stdint.h>
typedef enum { HUMP_RESULT_NONE, HUMP_RESULT_COMPLETED, HUMP_RESULT_INCOMPLETE } hump_result_kind_t;
typedef enum { HUMP_REASON_NONE, HUMP_REASON_LEVEL, HUMP_REASON_TIMEOUT,
    HUMP_REASON_LIMIT, HUMP_REASON_RESTART, HUMP_REASON_SENSOR_GAP } hump_result_reason_t;
/* Persistent local history, not a wire format or an event queue.
 * Sequence wraps modulo 2^32; incomplete_count saturates. */
typedef struct {
    uint32_t sequence;
    uint32_t incomplete_count;
    unsigned int kind : 2;
    unsigned int reason : 3;
} hump_result_t;
#endif
