#ifndef ROBOT_FIXED_MATH_H
#define ROBOT_FIXED_MATH_H
#include <stdint.h>
uint32_t fx_isqrt(uint64_t value);
int32_t fx_atan2_cd(int32_t y, int32_t x);
void fx_sincos_q15(int32_t angle_cd, int32_t *sine, int32_t *cosine);
int32_t fx_clamp(int64_t value, int32_t minimum, int32_t maximum);
#endif
