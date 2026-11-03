/* Real motor driver, modeled RP2040 registers. No electrical/physical proof. */
#include "motor.h"
#include "robot_hardware.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
enum { RESET, RESET_DONE, GP8, GP9, GP10, GP11,
       R_CSR, R_DIV, R_CTR, R_CC, R_TOP, L_CSR, L_DIV, L_CTR, L_CC, L_TOP, COUNT };
static const uintptr_t address[COUNT] = {
    0x4000c000U, 0x4000c008U, 0x40014044U, 0x4001404cU, 0x40014054U, 0x4001405cU,
    0x40050050U, 0x40050054U, 0x40050058U, 0x4005005cU, 0x40050060U,
    0x40050064U, 0x40050068U, 0x4005006cU, 0x40050070U, 0x40050074U};
static UW registers[COUNT];
static unsigned index_of(uintptr_t value)
{
    for (unsigned i = 0; i < COUNT; ++i) if (address[i] == value) return i;
    assert(!"Motor touched a register outside GP8..11/PWM4..5");
    return 0;
}
UW motor_test_in(uintptr_t value) { return registers[index_of(value)]; }
void motor_test_out(uintptr_t value, UW data)
{
    unsigned index = index_of(value);
    assert(index != RESET_DONE);
    if (index >= GP8 && index <= GP11) {
        assert(!registers[L_CC] && !registers[R_CC]);
        assert(!registers[L_CSR] && !registers[R_CSR]);
    }
    registers[index] = data;
}
static UW compare(int percent)
{
    unsigned magnitude = (unsigned)(percent < 0 ? -percent : percent);
    UW duty = magnitude * 6250U / 100U;
    return percent < 0 ? duty << 16U : duty;
}
int main(void)
{
    assert(ROBOT_MOTOR_LEFT_A_PIN == 10 && ROBOT_MOTOR_LEFT_B_PIN == 11);
    assert(ROBOT_MOTOR_RIGHT_A_PIN == 8 && ROBOT_MOTOR_RIGHT_B_PIN == 9);
    assert(ROBOT_ENCODER_LEFT_A_PIN == 0 && ROBOT_ENCODER_LEFT_B_PIN == 1);
    assert(ROBOT_ENCODER_RIGHT_A_PIN == 26 && ROBOT_ENCODER_RIGHT_B_PIN == 27);
    assert(ROBOT_ENCODER_LEFT_COUNTS_PER_METRE == 9397);
    assert(ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE == 10300);
    registers[RESET] = UINT32_MAX;
    registers[RESET_DONE] = 1U << 14;
    registers[L_CC] = registers[R_CC] = UINT32_MAX;
    registers[L_CSR] = registers[R_CSR] = 1;
    registers[L_DIV] = registers[R_DIV] = 125U << 4;
    motor_init();
    assert(registers[RESET] == (UINT32_MAX & ~(1U << 14)));
    assert(registers[GP8] == 4 && registers[GP9] == 4 && registers[GP10] == 4 && registers[GP11] == 4);
    assert(registers[L_DIV] == 16 && registers[R_DIV] == 16);
    assert(registers[L_CSR] == 1 && registers[R_CSR] == 1);
    assert(registers[L_TOP] == 6250 && registers[R_TOP] == 6250);
    assert(!registers[L_CC] && !registers[R_CC]);
    /* Asymmetric requests identify swaps; test every integer duty and clamp. */
    for (int left = -120; left <= 120; ++left) {
        for (int right = -120; right <= 120; ++right) {
            int l = left > 100 ? 100 : left < -100 ? -100 : left;
            int r = right > 100 ? 100 : right < -100 ? -100 : right;
            motor_set_speed(left, right);
            assert(registers[L_CC] == compare(l) && registers[R_CC] == compare(r));
            int8_t reported_l, reported_r;
            motor_get_command(&reported_l, &reported_r);
            assert(reported_l == l && reported_r == r);
        }
    }
    motor_stop();
    int8_t l = 1, r = 1;
    motor_get_command(&l, &r);
    assert(!l && !r && !registers[L_CC] && !registers[R_CC]);
    puts("Motor MMIO: disarmed initialization, physical left=M2/PWM5, right=M1/PWM4, "
         "encoder pairing, 58081 signed/saturated requests and STOP passed; no physical motion tested.");
}
