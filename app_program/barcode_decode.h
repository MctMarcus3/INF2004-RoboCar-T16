#ifndef ROBOCAR_BARCODE_DECODE_H
#define ROBOCAR_BARCODE_DECODE_H
#include "robot_values.h"
#include <stdbool.h>
#include <stdint.h>

#define BARCODE_WINDOW_MAX 48U

typedef struct
{
    uint32_t widths[BARCODE_WINDOW_MAX]; /* alternating black (even), white (odd) */
    uint8_t count;
    uint8_t last_is_black;
} BarcodeDecoder;

typedef struct
{
    char best_char;
    uint16_t best_score; /* 0..1000 balanced accuracy */
    uint8_t mode;        /* 0=full *X*, 1=partial *X/X*, 2=single X, 3=exact */
    uint8_t reversed;    /* 0=forward, 1=reversed */
    uint8_t candidate_count;
    char candidate_chars[ROBOT_BARCODE_SYMBOL_COUNT];
    uint16_t candidate_scores[ROBOT_BARCODE_SYMBOL_COUNT];
} BarcodeGuessInfo;

void barcode_decoder_reset(BarcodeDecoder *decoder);
bool barcode_decoder_segment(BarcodeDecoder *decoder, uint32_t width, bool black_after,
                             uint64_t allowed_mask, char *out, BarcodeGuessInfo *info);
bool barcode_decoder_guess(BarcodeDecoder *decoder, uint64_t allowed_mask,
                           char *out, BarcodeGuessInfo *info);
uint8_t barcode_decoder_count(const BarcodeDecoder *decoder);
uint32_t barcode_decoder_width_from_end(const BarcodeDecoder *decoder, uint8_t offset_from_end);

#endif