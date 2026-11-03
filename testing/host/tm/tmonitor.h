#ifndef HOST_TEST_TMONITOR_H
#define HOST_TEST_TMONITOR_H
#include <tk/tkernel.h>
INT tm_printf(const UB *format, ...);
INT tm_sprintf(UB *out, const UB *format, ...);
INT tm_putchar(INT c);
INT tm_putstring(const UB *text);
#endif
