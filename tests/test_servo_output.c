/* Real servo driver with captured MMIO. Registers do not establish output
 * voltage, PWM waveform at a connector, servo power, shaft angle or movement. */
#include "servo.h"
#include "robot_hardware.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

enum
{
    RESET, RESET_DONE, MUX, PAD, CSR, DIV, CTR, CC, TOP, REGISTER_COUNT
};
static const uintptr_t addresses[REGISTER_COUNT] = {
    UINT32_C(0x4000c000), UINT32_C(0x4000c008), UINT32_C(0x40014064),
    UINT32_C(0x4001c034), UINT32_C(0x40050078), UINT32_C(0x4005007c),
    UINT32_C(0x40050080), UINT32_C(0x40050084), UINT32_C(0x40050088)};
static UW registers[REGISTER_COUNT];
static unsigned writes[REGISTER_COUNT];
static unsigned index_of(uintptr_t address)
{
    for (unsigned i = 0; i < REGISTER_COUNT; ++i)
        if (addresses[i] == address) return i;
    assert(!"Servo touched a register outside its declared GP12/PWM6 resources");
    return 0;
}
UW servo_test_in(uintptr_t address)
{
    return registers[index_of(address)];
}
void servo_test_out(uintptr_t address, UW value)
{
    unsigned index = index_of(address);
    assert(index != RESET_DONE && index != PAD); /* these are read-only to this driver */
    registers[index] = value;
    ++writes[index];
}
static void status(unsigned code, INT angle, unsigned expected_pulse)
{
    unsigned pulse = UINT32_MAX;
    assert(servo_read_pwm_status(angle, &pulse) == code);
    assert(pulse == expected_pulse);
}
int main(void)
{
    assert(SERVO_PIN == 12 && ROBOT_SERVO_OFFSET_DEG == -10);
    registers[RESET] = UINT32_C(0xffffffff);
    registers[RESET_DONE] = 1U << 14;
    registers[PAD] = 0x56;
    registers[CSR] = 0x3f;
    servo_init();
    assert(registers[RESET] == (UINT32_C(0xffffffff) & ~(1U << 14)));
    assert(registers[MUX] == 4 && registers[CSR] == 1 && writes[CSR] == 2);
    assert(registers[DIV] == (125U << 4) && registers[CTR] == 0);
    unsigned diagnostic = ROBOT_SERVO_WIDE_TRIAL || ROBOT_SERVO_RESTRICTED_TRIAL;
    unsigned neutral = diagnostic ? 1444U : 1500U;
    INT neutral_angle = diagnostic ? 80 : 90;
    assert(registers[TOP] == 19999 && registers[CC] == neutral);
    assert(125000000U / (registers[DIV] >> 4U) / (registers[TOP] + 1U) == 50U);
    status(1, neutral_angle, neutral);
    assert(servo_pulse_profile.profile_id == (ROBOT_SERVO_RESTRICTED_TRIAL ? 2U : ROBOT_SERVO_WIDE_TRIAL));
    assert(servo_stopped_settle_ms == (diagnostic ? 1000U : 0U));
    unsigned minimum = UINT32_MAX, maximum = 0;
    for (INT logical = 30; logical <= 150; logical += 5)
    {
        INT commanded = logical + ROBOT_SERVO_OFFSET_DEG;
        servo_set_angle(commanded);
        unsigned expected = registers[CC];
#if !ROBOT_SERVO_WIDE_TRIAL
        assert(expected == 1000U + (unsigned)commanded * 1000U / 180U);
#endif
        status(1, commanded, expected);
        if (expected < minimum) minimum = expected;
        if (expected > maximum) maximum = expected;
    }
#if ROBOT_SERVO_WIDE_TRIAL || ROBOT_SERVO_RESTRICTED_TRIAL
#if ROBOT_SERVO_WIDE_TRIAL
    assert(minimum == 778 && maximum == 2110);
    const unsigned golden_pulses[] = {778,1111,1444,1777,2110};
#else
    assert(minimum == 1111 && maximum == 1777);
    const unsigned golden_pulses[] = {1111,1277,1444,1611,1777};
#endif
    const INT logical_angles[] = {30,60,90,120,150};
    for (unsigned i = 0; i < 5; ++i)
    {
        servo_set_angle(logical_angles[i] + ROBOT_SERVO_OFFSET_DEG);
        status(1, logical_angles[i] + ROBOT_SERVO_OFFSET_DEG, golden_pulses[i]);
    }
    unsigned previous = 0;
    for (INT a = -100; a <= 300; ++a)
    {
        servo_set_angle(a);
        assert(registers[CC] >= servo_pulse_profile.minimum_us &&
               registers[CC] <= servo_pulse_profile.maximum_us && registers[CC] >= previous);
        previous = registers[CC];
        status(1, a, registers[CC]);
    }
#else
    assert(minimum == 1111 && maximum == 1777);
#endif
    servo_set_angle(-100);
    status(1, 0, ROBOT_SERVO_RESTRICTED_TRIAL ? 1111 : ROBOT_SERVO_WIDE_TRIAL ? 750 : 1000);
    servo_set_angle(500);
    status(1, 180, ROBOT_SERVO_RESTRICTED_TRIAL ? 1777 : ROBOT_SERVO_WIDE_TRIAL ? 2150 : 2000);
    servo_set_pulse_us(-1);
    assert(registers[CC] == servo_pulse_profile.minimum_us);
    servo_set_pulse_us(5000);
    assert(registers[CC] == servo_pulse_profile.maximum_us);
    servo_set_angle(neutral_angle);
    registers[MUX] = 5;
    status(2, neutral_angle, neutral);
    registers[MUX] = 4;
    const unsigned config[] = {CSR, DIV, TOP};
    for (unsigned i = 0; i < sizeof(config) / sizeof(config[0]); ++i)
    {
        unsigned field = config[i];
        UW saved = registers[field];
        registers[field] = 0;
        status(3, neutral_angle, neutral);
        registers[field] = saved;
    }
    registers[CC] = 1400;
    status(4, neutral_angle, 1400);
    registers[CC] = 3000;
    status(4, neutral_angle, 0);
    registers[CC] = neutral;
    registers[PAD] |= 1U << 7;
    status(5, neutral_angle, neutral);
    registers[PAD] &= ~(1U << 7);
    assert(servo_read_pwm_status(neutral_angle, NULL) == 1);
#if ROBOT_SERVO_RESTRICTED_TRIAL
    puts("Servo restricted rollback: original 1111/1277/1444/1611/1777 us scan pulses, 1444 us startup/forward, all writes clamped to 1111..1777 us, 1 s stopped settling, monotonic mapping and register fault checks passed; mechanical clearance unverified.");
#elif ROBOT_SERVO_WIDE_TRIAL
    puts("Servo wide trial: real MMIO, exact 778/1111/1444/1777/2110 us scan outputs, unchanged 1444 us forward, 750..2150 us hard bounds, monotonic mapping and register fault checks passed; physical angles unverified.");
#else
    puts("Servo: real GP12/PWM6 MMIO, 125MHz/50Hz setup, 1111..1777us corrected scan "
         "commands, angle/pulse bounds and mux/config/compare/pad failures passed; "
         "register evidence only, no physical PWM/servo measurement.");
#endif
}
