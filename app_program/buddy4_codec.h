#ifndef BUDDY4_CODEC_H
#define BUDDY4_CODEC_H
#include <stddef.h>
#include "buddy4_data.h"
#define BUDDY4_WIRE_VERSION 1U
#define BUDDY4_WIRE_SIZE 8U
/* Candidate one-byte pitch/hump field: high 6 bits pitch, low 2 bits hump.
 * pitch 0..60 => -90..90 degrees, step 3 degrees (max rounding 1.5 degrees).
 * 61 below range, 62 above range, 63 unavailable. Hump 3 unavailable.
 * This quantization is TELEMETRY ONLY. It never feeds the detector. */
uint8_t buddy4_pack_pitch_hump(int16_t pitch_cd, uint8_t hump, bool valid);
bool buddy4_unpack_pitch_hump(uint8_t packed, int16_t *pitch_cd, uint8_t *hump);
bool buddy4_encode(const buddy4_snapshot_t *s, uint8_t system_faults,
                   uint64_t now_us, uint8_t *out, size_t capacity);
#endif
