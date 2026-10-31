#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "subsystem3/code39.h"

static unsigned results;
static char decoded[33];
static void hold(Code39 *c, bool black, uint32_t *t, uint32_t duration)
{
    for (uint32_t i = 0; i < duration; i += 5000) {
        if (code39_sample(c, black, *t)) {
            ++results;
            strcpy(decoded, c->text);
        }
        *t += 5000;
    }
}
static void symbol(Code39 *c, uint32_t *t, unsigned pattern, unsigned narrow)
{
    for (unsigned i = 0; i < 9; ++i)
        hold(c, !(i & 1), t, narrow * ((pattern & (1u << (8-i))) ? 3 : 1));
}
static void frame(Code39 *c, uint32_t *t, unsigned narrow, bool stop)
{
    hold(c, false, t, 12 * narrow);
    symbol(c, t, 0x094, narrow); /* * */
    hold(c, false, t, narrow);
    symbol(c, t, 0x109, narrow); /* A */
    hold(c, false, t, narrow);
    symbol(c, t, 0x121, narrow); /* 1 */
    hold(c, false, t, narrow);
    if (stop) symbol(c, t, 0x094, narrow);
    hold(c, false, t, 12 * narrow);
}
int main(void)
{
    assert(code39_width_class(10000, 20000) == '!');
    assert(code39_width_class(20000, 0) == '?');
    assert(code39_width_class(20000, 20000) == 'S');
    assert(code39_width_class(60000, 20000) == 'L');
    assert(code39_width_class(32000, 20000) == '?');
    assert(code39_width_class(100000, 20000) == '?');
    for (unsigned width = 15000; width <= 30000; width += 5000) {
        Code39 c = {0};
        uint32_t t = UINT32_MAX - 100000;
        results = 0;
        frame(&c, &t, width, true);
        assert(results == 1 && !strcmp(decoded, "A1"));
        frame(&c, &t, width, true);
        assert(results == 2);
    }
    Code39 c = {0};
    uint32_t t = 0;
    results = 0;
    frame(&c, &t, 20000, false);
    assert(results == 0); /* no stop marker, no decoded output */
    code39_reset(&c);
    frame(&c, &t, 5000, true);
    assert(results == 0); /* undersampled bars rejected */
    code39_reset(&c);
    hold(&c, false, &t, 250000);
    symbol(&c, &t, 0x094, 20000);
    hold(&c, false, &t, 20000);
    t += 100000; /* interrupted acquisition must discard the partial frame */
    symbol(&c, &t, 0x109, 20000);
    hold(&c, false, &t, 20000);
    symbol(&c, &t, 0x094, 20000);
    hold(&c, false, &t, 250000);
    assert(results == 0);
    uint32_t runs[9] = {20000,20000,20000,20000,20000,20000,20000,20000,20000};
    uint32_t narrow;
    assert(code39_character(runs, &narrow) == 0);
    puts("Code 39 tests passed (framing, timing, rollover, repeat, missing stop, undersampling, gaps).");
}
