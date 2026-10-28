#ifndef TEST_OLED_MMIO_H
#define TEST_OLED_MMIO_H
#include <tk/tkernel.h>
#undef out_w
void oled_test_out(uintptr_t address, UW value);
#define out_w(address, value) oled_test_out((uintptr_t)(address), (UW)(value))
ER tk_dis_dsp(void);
ER tk_ena_dsp(void);
#endif
