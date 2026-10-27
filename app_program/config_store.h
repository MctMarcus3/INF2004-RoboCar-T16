#ifndef ROBOCAR_CONFIG_STORE_H
#define ROBOCAR_CONFIG_STORE_H

#include <stdbool.h>
#include <stddef.h>

bool config_store_init(void); /* once, before application tasks */
bool config_store_load(void *out, size_t capacity, size_t *length);
/* Task context, physical core 0 only; rejects running/nonzero motor output.
 * Explicit save parks the other core in SRAM and masks both cores' IRQs.
 * It must never be called from a network callback or an ISR. */
bool config_store_save(const void *data, size_t length);

#endif
