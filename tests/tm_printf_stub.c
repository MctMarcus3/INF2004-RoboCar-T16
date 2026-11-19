/* Host stand-in for the T-Kernel monitor console. */
#include <stdarg.h>
#include <stdio.h>
#include <tm/tmonitor.h>
int tm_printf(UB *format, ...)
{
    va_list args;
    va_start(args, format);
    int n = vprintf((const char *)format, args);
    va_end(args);
    return n;
}
