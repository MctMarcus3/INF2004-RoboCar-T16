#ifndef ROBOCAR_BARCODE_DECODE_H
#define ROBOCAR_BARCODE_DECODE_H
#include <stdbool.h>
#include <stdint.h>
typedef struct
{
    uint8_t widths[21]; /* nine 18-bit widths, 0..200000 microseconds/micrometres */
    uint32_t ref_narrow;
    uint32_t ref_total;
    unsigned int index : 4;
    unsigned int collecting : 1;
    unsigned int framed : 1;
    unsigned int has_data : 1;
    unsigned int data : 6;
} BarcodeDecoder;
void barcode_decoder_reset(BarcodeDecoder *decoder);
/* Width measures the segment just ended; black_after identifies next segment.
 * Units may be time or calibrated distance, but must be consistent per symbol. */
bool barcode_decoder_segment(BarcodeDecoder *decoder, uint32_t width, bool black_after, char *out);
#endif
