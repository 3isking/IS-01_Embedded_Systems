#ifndef CODE39_H
#define CODE39_H
#include <stdbool.h>
#include <stdint.h>

#define CODE39_MAX_TEXT 32
/* Diagnostic events describe the most recent sample, without changing framing. */
typedef enum {
    CODE39_NONE, CODE39_START, CODE39_CHAR, CODE39_STOP, CODE39_COMPLETE,
    CODE39_REJECT_SYMBOL, CODE39_REJECT_QUIET, CODE39_REJECT_NOT_START,
    CODE39_REJECT_EMPTY, CODE39_REJECT_GAP,
    CODE39_RESET_SAMPLE_GAP, CODE39_RESET_RUN_TIMEOUT,
    CODE39_RESET_TRAILING_QUIET, CODE39_RESET_OVERFLOW
} Code39Event;

static inline const char *code39_event_name(Code39Event event)
{
    switch (event) {
    case CODE39_START: return "START_MARKER";
    case CODE39_CHAR: return "CHARACTER";
    case CODE39_STOP: return "STOP_MARKER_WAIT_QUIET";
    case CODE39_COMPLETE: return "DECODED";
    case CODE39_REJECT_SYMBOL: return "REJECT_SYMBOL_WIDTHS_OR_PATTERN";
    case CODE39_REJECT_QUIET: return "REJECT_START_QUIET_TOO_SHORT";
    case CODE39_REJECT_NOT_START: return "WAIT_START_MARKER";
    case CODE39_REJECT_EMPTY: return "REJECT_EMPTY_TEXT";
    case CODE39_REJECT_GAP: return "RESET_INVALID_INTERCHAR_GAP";
    case CODE39_RESET_SAMPLE_GAP: return "RESET_SAMPLE_GAP_GT_20MS";
    case CODE39_RESET_RUN_TIMEOUT: return "RESET_NO_EDGE_GT_2S";
    case CODE39_RESET_TRAILING_QUIET: return "RESET_TRAILING_QUIET_TOO_SHORT";
    case CODE39_RESET_OVERFLOW: return "RESET_TEXT_TOO_LONG";
    default: return "NONE";
    }
}

/* Forward scans only; basic Code 39, no mandatory Mod-43 checksum. Caller
 * supplies a calibrated binary sensor at regular intervals. All times in us. */
typedef struct {
    uint32_t changed, sampled, runs[9], narrow, quiet;
    int32_t bias_us; /* positive: measured black runs grow, white runs shrink */
    unsigned count, length;
    bool initialized, black, active, gap, ending;
    char text[CODE39_MAX_TEXT + 1];
    Code39Event event;
    char character;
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

static inline int64_t code39_adjust_width(uint32_t width, bool black, int32_t bias_us)
{
    return (int64_t)width + (black ? -(int64_t)bias_us : bias_us);
}

static inline char code39_character_fit(const uint32_t runs[9], uint32_t *narrow,
                                        int32_t *bias_us)
{
    /* Sorted by the nine-bit pattern: binary lookup needs at most six
     * table probes, with the same compact table size as alphabetic lookup. */
    static const char alphabet[] = "QGNTDJ7%40LSBIPF296-+X*/$V ZKRAHOE185MC3U.YW";
    static const uint16_t patterns[] = {
        0x007,0x00d,0x013,0x016,0x019,0x01c,0x025,0x02a,0x031,0x034,
        0x043,0x046,0x049,0x04c,0x052,0x058,0x061,0x064,0x070,0x085,
        0x08a,0x091,0x094,0x0a2,0x0a8,0x0c1,0x0c4,0x0d0,0x103,0x106,
        0x109,0x10c,0x112,0x118,0x121,0x124,0x130,0x142,0x148,0x160,
        0x181,0x184,0x190,0x1c0
    };
    _Static_assert(sizeof(alphabet) - 1 == sizeof(patterns) / sizeof(patterns[0]),
                   "Code 39 pattern/alphabet size mismatch");
    uint32_t sorted[9];
    for (unsigned i = 0; i < 9; ++i) {
        if (!runs[i] || runs[i] > 2000000u) return 0;
        sorted[i] = runs[i];
    }
    for (unsigned i = 1; i < 9; ++i) {
        uint32_t v = sorted[i];
        unsigned j = i;
        while (j && sorted[j - 1] > v) { sorted[j] = sorted[j - 1]; --j; }
        sorted[j] = v;
    }
    /* Still require exactly three separated wide runs and an exact alphabet
     * pattern. Compensation may not reorder the raw narrow/wide ranking. */
    if (sorted[6] <= sorted[5]) return 0;
    unsigned pattern = 0;
    uint32_t threshold = (sorted[5] + sorted[6]) / 2;
    uint32_t black_sum = 0, white_sum = 0;
    unsigned black_count = 0, white_count = 0;
    for (unsigned i = 0; i < 9; ++i) {
        bool wide = runs[i] > threshold;
        pattern = (pattern << 1) | wide;
        if (!wide) {
            if (i & 1) { white_sum += runs[i]; white_count++; }
            else { black_sum += runs[i]; black_count++; }
        }
    }
    char ch = 0;
    unsigned lo = 0, hi = sizeof(patterns) / sizeof(patterns[0]);
    while (lo < hi) {
        unsigned mid = lo + (hi - lo) / 2;
        if (patterns[mid] < pattern) lo = mid + 1;
        else if (patterns[mid] > pattern) hi = mid;
        else { ch = alphabet[mid]; break; }
    }
    if (!ch) return 0;

    /* Model a fixed edge/optical offset, not different arbitrary tolerances:
     * raw black = true width + bias, raw white = true width - bias.
     * Estimate it only from narrow runs of BOTH colours. Bound correction to
     * half a narrow width, then reapply the original bands to ALL nine runs. */
    if (black_count && white_count) {
        uint32_t b = black_sum / black_count, w = white_sum / white_count;
        uint32_t base = (b + w) / 2;
        int32_t bias = ((int32_t)b - (int32_t)w) / 2;
        bool fitted = base >= 15000 &&
                      bias >= -(int32_t)(base / 2) && bias <= (int32_t)(base / 2);
        for (unsigned i = 0; fitted && i < 9; ++i) {
            int64_t adjusted = code39_adjust_width(runs[i], !(i & 1), bias);
            bool wide = pattern & (1u << (8 - i));
            fitted = wide ? adjusted >= base * 17 / 10 && adjusted <= base * 4 :
                            adjusted >= base / 2 && adjusted <= base * 3 / 2;
        }
        if (fitted) { *narrow = base; *bias_us = bias; return ch; }
    }
    /* Only evaluate the raw-width fallback if compensation did not fit.
     * Preserve previously accepted, unbiased/jittered symbols. */
    uint32_t n = (sorted[0]+sorted[1]+sorted[2]+sorted[3]+sorted[4]+sorted[5])/6;
    bool raw_valid = n >= 15000 && sorted[0] * 2 >= n && sorted[5] <= n * 3 / 2 &&
                     sorted[6] >= n * 17 / 10 && sorted[8] <= n * 4;
    if (raw_valid) { *narrow = n; *bias_us = 0; return ch; }
    return 0;
}

static inline char code39_character(const uint32_t runs[9], uint32_t *narrow)
{
    int32_t bias;
    return code39_character_fit(runs, narrow, &bias);
}

/* Returns true once for a complete nonempty *text* with trailing quiet zone.
 * text remains valid until the next sample. Discontinuities reset framing. */
static inline bool code39_sample(Code39 *c, bool black, uint32_t now)
{
    c->event = CODE39_NONE;
    c->character = 0;
    if (c->initialized) {
        bool sample_gap = now - c->sampled > 20000;
        bool idle_white = !c->black && !c->active && !c->gap &&
                          !c->ending && c->count == 0;
        if (sample_gap || (!idle_white && now - c->changed > 2000000)) {
            uint32_t white_since = c->changed;
            bool continuous_white = !sample_gap && !c->black;
            code39_reset(c);
            c->event = sample_gap ? CODE39_RESET_SAMPLE_GAP : CODE39_RESET_RUN_TIMEOUT;
            /* A healthy white margin is not a stuck run. Keep its true start
             * even when expiring a partial frame, or the next '*' can fail the
             * ten-narrow quiet-zone rule after waiting on white for seconds. */
            if (continuous_white) {
                c->initialized = true;
                c->changed = white_since;
            }
        }
    }
    c->sampled = now;
    if (!c->initialized) {
        c->initialized = true; c->black = black; c->changed = now;
        return false;
    }
    if (c->ending && !black && now - c->changed >= c->narrow * 10) {
        c->ending = false; c->active = false; c->gap = false; c->count = 0;
        c->event = c->length ? CODE39_COMPLETE : CODE39_REJECT_EMPTY;
        return c->length > 0;
    }
    if (black == c->black) return false;
    uint32_t width = now - c->changed;
    bool was_black = c->black;
    c->black = black; c->changed = now;
    if (c->ending) {
        code39_reset(c);
        c->event = CODE39_RESET_TRAILING_QUIET;
        return false;
    }
    if (c->gap) {
        c->gap = false;
        int64_t gap_width = code39_adjust_width(width, false, c->bias_us);
        if (was_black || gap_width < c->narrow / 2 || gap_width > c->narrow * 2) {
            code39_reset(c);
            c->event = CODE39_REJECT_GAP;
        }
        return false;
    }
    if (c->count == 0 && !was_black) { c->quiet = width; return false; }
    c->runs[c->count++] = width;
    if (c->count < 9) return false;
    uint32_t narrow = 0;
    int32_t bias = 0;
    char ch = code39_character_fit(c->runs, &narrow, &bias);
    c->character = ch;
    if (!c->active && ch == '*' && c->quiet >= narrow * 10) {
        c->active = true; c->length = 0; c->text[0] = 0;
        c->event = CODE39_START;
    } else if (c->active && ch) {
        if (ch == '*') {
            c->ending = true;
            c->event = CODE39_STOP;
        } else if (c->length < CODE39_MAX_TEXT) {
            c->text[c->length++] = ch;
            c->text[c->length] = 0;
            c->event = CODE39_CHAR;
        } else {
            code39_reset(c);
            c->event = CODE39_RESET_OVERFLOW;
            return false;
        }
    } else {
        c->event = !ch ? CODE39_REJECT_SYMBOL :
                   ch == '*' ? CODE39_REJECT_QUIET : CODE39_REJECT_NOT_START;
        c->active = false; c->length = 0;
        /* Slide one bar/space pair to search for the next start marker. */
        c->quiet = c->runs[1];
        for (unsigned i = 0; i < 7; ++i) c->runs[i] = c->runs[i + 2];
        c->count = 7;
        return false;
    }
    c->narrow = narrow; c->bias_us = bias;
    c->count = 0; c->gap = !c->ending;
    return false;
}
#endif
