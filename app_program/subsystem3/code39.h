#ifndef CODE39_H
#define CODE39_H
#include <stdbool.h>
#include <stdint.h>

#define CODE39_MAX_TEXT 32
/* Forward scans only; basic Code 39, no mandatory Mod-43 checksum. Caller
 * supplies a calibrated binary sensor at regular intervals. All times in us. */
typedef struct {
    uint32_t changed, sampled, runs[9], narrow, quiet;
    unsigned count, length;
    bool initialized, black, active, gap, ending;
    char text[CODE39_MAX_TEXT + 1];
} Code39;

/* Match the decoder's narrow/wide acceptance bands. '?' means there is
 * no reliable timing reference or the width falls between/outside bands. */
static inline char code39_width_class(uint32_t width, uint32_t narrow)
{
    if (width < 15000) return '!'; /* too short for current acquisition */
    if (!narrow) return '?';
    if (width >= narrow / 2 && width <= narrow * 3 / 2) return 'S';
    if (width >= narrow * 17 / 10 && width <= narrow * 4) return 'L';
    return '?';
}

static inline void code39_reset(Code39 *c)
{
    *c = (Code39){0};
}

static inline char code39_character(const uint32_t runs[9], uint32_t *narrow)
{
    static const char alphabet[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-. $/+%*";
    static const uint16_t patterns[] = {
        0x034,0x121,0x061,0x160,0x031,0x130,0x070,0x025,0x124,0x064,
        0x109,0x049,0x148,0x019,0x118,0x058,0x00d,0x10c,0x04c,0x01c,
        0x103,0x043,0x142,0x013,0x112,0x052,0x007,0x106,0x046,0x016,
        0x181,0x0c1,0x1c0,0x091,0x190,0x0d0,0x085,0x184,0x0c4,0x0a8,
        0x0a2,0x08a,0x02a,0x094
    };
    uint32_t sorted[9];
    for (unsigned i = 0; i < 9; ++i) sorted[i] = runs[i];
    for (unsigned i = 1; i < 9; ++i) {
        uint32_t v = sorted[i];
        unsigned j = i;
        while (j && sorted[j - 1] > v) { sorted[j] = sorted[j - 1]; --j; }
        sorted[j] = v;
    }
    /* Exactly six narrow and three wide elements. Reject undersampled or
     * poorly separated widths rather than guessing a character. */
    uint32_t n = (sorted[0]+sorted[1]+sorted[2]+sorted[3]+sorted[4]+sorted[5])/6;
    if (n < 15000 || sorted[0] * 2 < n || sorted[5] > n * 3 / 2 ||
        sorted[6] < n * 17 / 10 || sorted[8] > n * 4) return 0;
    unsigned pattern = 0;
    uint32_t threshold = (sorted[5] + sorted[6]) / 2;
    for (unsigned i = 0; i < 9; ++i)
        pattern = (pattern << 1) | (runs[i] > threshold);
    for (unsigned i = 0; i < sizeof(patterns)/sizeof(patterns[0]); ++i) {
        if (patterns[i] == pattern) { *narrow = n; return alphabet[i]; }
    }
    return 0;
}

/* Returns true once for a complete nonempty *text* with trailing quiet zone.
 * text remains valid until the next sample. Discontinuities reset framing. */
static inline bool code39_sample(Code39 *c, bool black, uint32_t now)
{
    if (c->initialized && (now - c->sampled > 20000 || now - c->changed > 2000000))
        code39_reset(c);
    c->sampled = now;
    if (!c->initialized) {
        c->initialized = true; c->black = black; c->changed = now;
        return false;
    }
    if (c->ending && !black && now - c->changed >= c->narrow * 10) {
        c->ending = false; c->active = false; c->gap = false; c->count = 0;
        return c->length > 0;
    }
    if (black == c->black) return false;
    uint32_t width = now - c->changed;
    bool was_black = c->black;
    c->black = black; c->changed = now;
    if (c->ending) { code39_reset(c); return false; }
    if (c->gap) {
        c->gap = false;
        if (was_black || width < c->narrow / 2 || width > c->narrow * 2) {
            code39_reset(c);
        }
        return false;
    }
    if (c->count == 0 && !was_black) { c->quiet = width; return false; }
    c->runs[c->count++] = width;
    if (c->count < 9) return false;
    uint32_t narrow = 0;
    char ch = code39_character(c->runs, &narrow);
    if (!c->active && ch == '*' && c->quiet >= narrow * 10) {
        c->active = true; c->length = 0; c->text[0] = 0;
    } else if (c->active && ch) {
        if (ch == '*') {
            c->ending = true;
        } else if (c->length < CODE39_MAX_TEXT) {
            c->text[c->length++] = ch;
            c->text[c->length] = 0;
        } else {
            code39_reset(c); return false;
        }
    } else {
        c->active = false; c->length = 0;
        /* Slide one bar/space pair to search for the next start marker. */
        c->quiet = c->runs[1];
        for (unsigned i = 0; i < 7; ++i) c->runs[i] = c->runs[i + 2];
        c->count = 7;
        return false;
    }
    c->narrow = narrow; c->count = 0; c->gap = !c->ending;
    return false;
}
#endif
