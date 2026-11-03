/* Real formatter, fake nonblocking sink. Reentrant writes must never share
 * a formatting buffer or mask interrupts across conversion. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <tk/tkernel.h>
#include <tm/tmonitor.h>
static unsigned sends, nested;
static char last[513];
void tm_snd_dat(const UB *buf, INT size)
{
    assert(size >= 0 && size <= 512);
    ++sends;
    if (nested == 1) {
        nested = 2;
        char saved[513];
        memcpy(saved, buf, (unsigned)size);
        tm_printf((UB*)"nested %u\n", 42u);
        assert(memcmp(saved, buf, (unsigned)size) == 0);
    }
    memcpy(last, buf, (unsigned)size);
    last[size] = 0;
}
#include "../../lib/libtm/libtm_printf.c"
int main(void)
{
    assert(tm_printf((UB*)"v=%d/%u %02x %s\n", -12, 34u, 10u, "OK") == 15);
    assert(sends == 1 && strcmp(last, "v=-12/34 0a OK\r\n") == 0);
    char long_text[2000];
    memset(long_text, 'x', sizeof(long_text) - 1);
    long_text[sizeof(long_text) - 1] = 0;
    assert(tm_printf((UB*)"%s", long_text) == 1999);
    assert(strlen(last) == 512 && strcmp(last + 505, "[...]\r\n") == 0);
    nested = 1;
    tm_printf((UB*)"outer %u\n", 7u);
    assert(nested == 2 && strcmp(last, "outer 7\r\n") == 0);
    char formatted[64];
    tm_sprintf((UB*)formatted, (UB*)"%d/%u/%04x", -2, 3u, 10u);
    assert(strcmp(formatted, "-2/3/000a") == 0);
    tm_sprintf((UB*)formatted, (UB*)"%d/%u", INT32_MIN, UINT32_MAX);
    assert(strcmp(formatted, "-2147483648/4294967295") == 0);
    puts("Console records passed (one enqueue, CRLF, bounded truncation, reentrancy, sprintf).");
    return 0;
}
