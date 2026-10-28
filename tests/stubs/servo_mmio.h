#ifndef TEST_SERVO_MMIO_H
#define TEST_SERVO_MMIO_H
#include <tk/tkernel.h>
#undef in_w
#undef out_w
UW servo_test_in(uintptr_t address);
void servo_test_out(uintptr_t address, UW value);
#define in_w(address) servo_test_in((uintptr_t)(address))
#define out_w(address, value) servo_test_out((uintptr_t)(address), (UW)(value))
#endif
