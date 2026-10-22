#include "fixed_math.h"
/* CORDIC angle table: centidegrees * 65536. No run-time floating point. */
static const int32_t atan_table[24] = {294912000, 174096719, 91987925, 46694507, 23437865, 11730358, 5866610, 2933484, 1466764, 733385, 366693, 183346, 91673, 45837, 22918, 11459, 5730, 2865, 1432, 716, 358, 179, 90, 45};
int32_t fx_clamp(int64_t value, int32_t low, int32_t high) {
    return value < low ? low : value > high ? high : (int32_t)value;
}
uint32_t fx_isqrt(uint64_t value) {
    uint64_t root = 0, bit = UINT64_C(1) << 62;
    while (bit > value) bit >>= 2;
    while (bit) {
        if (value >= root + bit) { value -= root + bit; root = (root >> 1) + bit; }
        else root >>= 1;
        bit >>= 2;
    }
    return (uint32_t)root;
}
int32_t fx_atan2_cd(int32_t y_arg, int32_t x_arg) {
    if (!x_arg && !y_arg) return 0;
    int64_t x = x_arg, y = y_arg, angle = 0;
    if (x < 0) {
        angle = y >= 0 ? INT64_C(18000)*65536 : -INT64_C(18000)*65536;
        x = -x; y = -y;
    }
    /* Normalize to improve small-vector precision; 64-bit working values
     * also make INT32_MIN inputs safe. */
    while ((x < (INT64_C(1)<<28)) && (y < (INT64_C(1)<<28)) && (y > -(INT64_C(1)<<28))) {
        x *= 2; y *= 2;
    }
    for (unsigned i=0; i<24; ++i) {
        int64_t old_x = x;
        if (y > 0) { x += y >> i; y -= old_x >> i; angle += atan_table[i]; }
        else if (y < 0) { x -= y >> i; y += old_x >> i; angle -= atan_table[i]; }
    }
    return (int32_t)(angle >= 0 ? (angle + 32768)/65536 : -((-angle + 32768)/65536));
}
void fx_sincos_q15(int32_t angle_cd, int32_t *sine, int32_t *cosine) {
    angle_cd %= 36000;
    if (angle_cd > 18000) angle_cd -= 36000;
    if (angle_cd < -18000) angle_cd += 36000;
    int sign = 1;
    if (angle_cd > 9000) { angle_cd -= 18000; sign = -1; }
    if (angle_cd < -9000) { angle_cd += 18000; sign = -1; }
    int64_t x = 652032874, y = 0, z = (int64_t)angle_cd*65536;
    for (unsigned i=0; i<24; ++i) {
        int64_t old_x = x;
        if (z >= 0) { x -= y >> i; y += old_x >> i; z -= atan_table[i]; }
        else { x += y >> i; y -= old_x >> i; z += atan_table[i]; }
    }
    *sine = fx_clamp(sign*y/32768, -32768, 32768);
    *cosine = fx_clamp(sign*x/32768, -32768, 32768);
}
