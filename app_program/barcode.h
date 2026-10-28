#ifndef BARCODE_H_
#define BARCODE_H_

#include "buddy4_kernel.h"
#include <stdint.h>

#include "robot_hardware.h"
#include <stdbool.h>
#define BARCODE_PIN ROBOT_BARCODE_PIN

void barcode_init(void);
BOOL barcode_poll(char *out_char);
/* GPIO IRQ owner calls this bounded SPSC producer; no kernel API here. */
void barcode_capture_edge(uint32_t timestamp_us, bool level, uint32_t left_count,
                          uint32_t right_count);
uint32_t barcode_dropped_edges(void);

#endif /* BARCODE_H_ */
