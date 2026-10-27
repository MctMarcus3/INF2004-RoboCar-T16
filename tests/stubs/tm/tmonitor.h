#ifndef TEST_TMONITOR_H
#define TEST_TMONITOR_H
#include <tk/tkernel.h>
int tm_putstring(const UB *text);
int tm_printf(UB *format, ...);
int tm_sprintf(UB *out, UB *format, ...);
#endif
