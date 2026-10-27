#include "encoder.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    EncoderCounter c;
    int16_t speed;
    encoder_counter_init(&c, 0);
    const uint8_t forward[] = {1, 3, 2, 0}, reverse[] = {2, 3, 1, 0};
    for (unsigned n = 0; n < 100; ++n)
    {
        for (unsigned i = 0; i < 4; ++i)
        {
            encoder_counter_step(&c, forward[i], 1);
        }
    }
    assert(c.count == 400 && c.invalid_transitions == 0);
    for (unsigned i = 0; i < 4; ++i)
    {
        encoder_counter_step(&c, reverse[i], 1);
    }
    assert(c.count == 396);
    for (unsigned i = 0; i < 4; ++i)
    {
        encoder_counter_step(&c, forward[i], -1);
    }
    assert(c.count == 392);
    encoder_counter_init(&c, 0);
    encoder_counter_step(&c, 0, 1);
    assert(c.count == 0);
    encoder_counter_step(&c, 3, 1);
    assert(c.invalid_transitions == 1 && c.count == 0);
    c.invalid_transitions = UINT16_MAX;
    encoder_counter_step(&c, 0, 1);
    assert(c.invalid_transitions == UINT16_MAX);
    c.count = UINT32_MAX;
    encoder_counter_step(&c, 1, 1);
    assert(c.count == 0);
    assert(encoder_count_delta(1, UINT32_MAX) == 2);
    assert(encoder_count_delta(UINT32_MAX, 1) == -2);
    assert(encoder_speed_dcms(20, 0, 1000, 100000, &speed) && speed == 200);
    assert(encoder_speed_dcms(0, 20, 1000, 100000, &speed) && speed == -200);
    assert(encoder_speed_dcms(1, UINT32_MAX, 1000, 100000, &speed) && speed == 20);
    assert(encoder_speed_dcms(100, 0, 1000, 100000, &speed) && speed == 1000);
    assert(!encoder_speed_dcms(101, 0, 1000, 100000, &speed) && speed == 0);
    assert(!encoder_speed_dcms(20, 0, 0, 100000, &speed));
    assert(!encoder_speed_dcms(20, 0, 1000, 0, &speed));
    assert(!encoder_speed_dcms(20, 0, 1000, 250001, &speed));
    int32_t mm = 0;
    int64_t fraction = 0;
    for (unsigned i = 0; i < 10300U; ++i)
    {
        mm = encoder_integrate_mm(mm, 1, 10300U, &fraction);
    }
    assert(mm == 1000 && fraction == 0);
    for (unsigned i = 0; i < 10300U; ++i)
    {
        mm = encoder_integrate_mm(mm, -1, 10300U, &fraction);
    }
    assert(mm == 0 && fraction == 0);
    assert(encoder_integrate_mm(INT32_MAX - 1, 10, 1000U, &fraction) == INT32_MAX);
    assert(encoder_integrate_mm(INT32_MIN + 1, -10, 1000U, &fraction) == INT32_MIN);
    assert(encoder_integrate_mm(123, 10, 0, &fraction) == 123);
    fraction = (int64_t)UINT32_MAX - 1;
    assert(encoder_integrate_mm(0, 0, UINT32_MAX, &fraction) == 0);
    assert(fraction == (int64_t)UINT32_MAX - 1);
    fraction = -((int64_t)UINT32_MAX - 1);
    assert(encoder_integrate_mm(0, 0, UINT32_MAX, &fraction) == 0);
    assert(fraction == -((int64_t)UINT32_MAX - 1));
    puts("Encoder: x4 forward/reverse, polarity, invalid edges, wrap and calibrated speed passed.");
}
