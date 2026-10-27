#ifndef TEST_SONAR_MMIO_H
#define TEST_SONAR_MMIO_H
#include <tk/tkernel.h>
#undef in_w
#undef out_w
UW sonar_test_in(uintptr_t address);
void sonar_test_out(uintptr_t address, UW value);
#define in_w(address) sonar_test_in((uintptr_t)(address))
#define out_w(address, value) sonar_test_out((uintptr_t)(address), (UW)(value))
#endif
