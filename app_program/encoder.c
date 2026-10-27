#include "encoder.h"
#include <limits.h>

void encoder_counter_init(EncoderCounter *counter, uint8_t ab)
{
    counter->count = 0;
    counter->invalid_transitions = 0;
    counter->previous_ab = ab & 3U;
}
void encoder_counter_step(EncoderCounter *counter, uint8_t ab, int polarity)
{
    static const int8_t step[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};
    unsigned old = counter->previous_ab;
    ab &= 3U;
    if ((old ^ ab) == 3U && counter->invalid_transitions != UINT16_MAX)
    {
        counter->invalid_transitions++;
    }
    int delta = step[(old << 2U) | ab] * polarity;
    /* Unsigned arithmetic intentionally wraps, including reverse motion. */
    if (delta > 0)
    {
        counter->count++;
    }
    if (delta < 0)
    {
        counter->count--;
    }
    counter->previous_ab = ab;
}
int64_t encoder_count_delta(uint32_t current, uint32_t previous)
{
    uint32_t delta = current - previous;
    return delta <= INT32_MAX ? (int64_t)delta : (int64_t)delta - INT64_C(4294967296);
}
int32_t encoder_integrate_mm(int32_t previous, int64_t delta, uint32_t calibration,
                             int64_t *fraction)
{
    if (!calibration || !fraction)
    {
        return previous;
    }
    int64_t scaled = delta * 1000 + *fraction;
    int64_t total = (int64_t)previous + scaled / calibration;
    *fraction = scaled % calibration;
    if (total > INT32_MAX)
    {
        return INT32_MAX;
    }
    if (total < INT32_MIN)
    {
        return INT32_MIN;
    }
    return (int32_t)total;
}
bool encoder_speed_dcms(uint32_t current, uint32_t previous, uint32_t counts_per_metre,
                        uint32_t dt_us, int16_t *speed)
{
    if (!speed)
    {
        return false;
    }
    *speed = 0;
    if (!counts_per_metre || !dt_us || dt_us > 250000U)
    {
        return false;
    }
    int64_t numerator = encoder_count_delta(current, previous) * INT64_C(1000000000);
    int64_t denominator = (int64_t)counts_per_metre * dt_us;
    int64_t value = numerator >= 0 ? (numerator + denominator / 2) / denominator
                                   : -((-numerator + denominator / 2) / denominator);
    if (value < -1000 || value > 1000)
    {
        return false;
    }
    *speed = (int16_t)value;
    return true;
}
