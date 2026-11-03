#ifndef TEST_MOTOR_MMIO_H
#define TEST_MOTOR_MMIO_H
#include <tk/tkernel.h>
#undef in_w
#undef out_w
UW motor_test_in(uintptr_t address);
void motor_test_out(uintptr_t address, UW value);
#define in_w(address) motor_test_in((uintptr_t)(address))
#define out_w(address, value) motor_test_out((uintptr_t)(address), (UW)(value))
#endif
