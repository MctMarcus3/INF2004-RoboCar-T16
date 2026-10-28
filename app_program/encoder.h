#ifndef ROBOCAR_ENCODER_H
#define ROBOCAR_ENCODER_H
#include <stdbool.h>
#include <stdint.h>

/* Counts are full-range modulo-2^32 totals, not a guessed encoder resolution. */
typedef struct
{
    uint32_t count;
    uint16_t invalid_transitions;
    unsigned int previous_ab : 2;
} EncoderCounter;
typedef struct
{
    uint32_t left_count;
    uint32_t right_count;
    uint16_t left_invalid;
    uint16_t right_invalid;
} EncoderReading;

void encoder_counter_init(EncoderCounter *counter, uint8_t ab);
void encoder_counter_step(EncoderCounter *counter, uint8_t ab, int polarity);
int64_t encoder_count_delta(uint32_t current, uint32_t previous);
/* Preserve fractional counts between samples; signed millimetres saturate.
 * fraction is an arithmetic work value bounded to +/- (calibration-1). */
int32_t encoder_integrate_mm(int32_t previous_mm, int64_t delta_counts, uint32_t counts_per_metre,
                             int64_t *fraction);
/* Speeds are signed tenths of cm/s; false means missing calibration,
 * invalid interval, or measured speed outside the agreed +/-100.0 cm/s. */
bool encoder_speed_dcms(uint32_t current, uint32_t previous, uint32_t counts_per_metre,
                        uint32_t dt_us, int16_t *speed);
bool encoder_init(void);                /* once, before tasks; owns GPIO IRQ on calling core */
void encoder_read(EncoderReading *out); /* coherent ISR snapshot on either core */
/* Live GPIO levels for wiring diagnostics: bits 1:0 = left A:B,
 * bits 3:2 = right A:B; high four bits are always zero. No IRQ dependency. */
uint8_t encoder_gpio_levels(void);
#endif
