#ifndef CODE39_H
#define CODE39_H
#include <stdbool.h>
#include <stdint.h>

#define CODE39_MAX_TEXT 32
/* Closed black/white runs retained for calibration and full-frame replay. */
#define CODE39_RUN_BUFFER_SIZE 384
#define CODE39_START_QUIET_NARROW_MULTIPLIER 3u
_Static_assert(CODE39_RUN_BUFFER_SIZE >= 1u + 9u + CODE39_MAX_TEXT * 10u + 10u,
               "Code 39 run ring must hold a maximum-length frame");
/* Diagnostic events describe the most recent sample, without changing framing. */
typedef enum {
    CODE39_NONE, CODE39_START, CODE39_CHAR, CODE39_STOP, CODE39_COMPLETE,
    CODE39_REJECT_SYMBOL, CODE39_REJECT_QUIET, CODE39_REJECT_NOT_START,
    CODE39_REJECT_EMPTY, CODE39_REJECT_GAP,
    CODE39_RESET_SAMPLE_GAP, CODE39_RESET_RUN_TIMEOUT,
    CODE39_RESET_TRAILING_QUIET, CODE39_RESET_RING_OVERFLOW, CODE39_RESET_OVERFLOW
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
    case CODE39_RESET_RING_OVERFLOW: return "RESET_RUN_RING_OVERFLOW";
    case CODE39_RESET_OVERFLOW: return "RESET_TEXT_TOO_LONG";
    default: return "NONE";
    }
}

/* Forward scans only; basic Code 39, no mandatory Mod-43 checksum. Caller
 * supplies a calibrated binary sensor at regular intervals. All times in us. */
typedef struct {
    uint32_t changed, sampled, runs[9], narrow, quiet;
    uint32_t wide;
    int32_t bias_us; /* positive: measured black runs grow, white runs shrink */
    uint32_t run_total, start_run_index;
    uint16_t ring_head, ring_count, start_offset, frame_start, frame_next, stop_offset;
    /* Each ring entry is one completed sensor-level run and its duration. */
    uint32_t ring_width[CODE39_RUN_BUFFER_SIZE];
    uint8_t ring_black[CODE39_RUN_BUFFER_SIZE];
    unsigned count, length;
    bool initialized, black, active, gap, ending, timing_valid;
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

static inline char code39_pattern_character(unsigned pattern)
{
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
    unsigned lo = 0, hi = sizeof(patterns) / sizeof(patterns[0]);
    while (lo < hi) {
        unsigned mid = lo + (hi - lo) / 2;
        if (patterns[mid] < pattern) lo = mid + 1;
        else if (patterns[mid] > pattern) hi = mid;
        else return alphabet[mid];
    }
    return 0;
}

static inline char code39_character_fit_profile(const uint32_t runs[9],
                                                uint32_t *narrow, uint32_t *wide_us,
                                                int32_t *bias_us)
{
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
    /* A Code 39 character has exactly three separated wide runs. */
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
    char ch = code39_pattern_character(pattern);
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
        if (fitted) {
            uint32_t long_sum = 0;
            unsigned long_count = 0;
            for (unsigned i = 0; i < 9; ++i) {
                if (pattern & (1u << (8 - i))) {
                    int64_t adjusted = code39_adjust_width(runs[i], !(i & 1), bias);
                    long_sum += (uint32_t)adjusted;
                    ++long_count;
                }
            }
            *narrow = base;
            if (wide_us) *wide_us = long_count ? long_sum / long_count : 0;
            *bias_us = bias;
            return ch;
        }
    }
    /* Only evaluate the raw-width fallback if compensation did not fit.
     * Preserve previously accepted, unbiased/jittered symbols. */
    uint32_t n = (sorted[0]+sorted[1]+sorted[2]+sorted[3]+sorted[4]+sorted[5])/6;
    bool raw_valid = n >= 15000 && sorted[0] * 2 >= n && sorted[5] <= n * 3 / 2 &&
                     sorted[6] >= n * 17 / 10 && sorted[8] <= n * 4;
    if (raw_valid) {
        *narrow = n;
        uint32_t long_sum = sorted[6] + sorted[7] + sorted[8];
        if (wide_us) *wide_us = long_sum / 3;
        *bias_us = 0;
        return ch;
    }
    return 0;
}

static inline char code39_character_fit(const uint32_t runs[9], uint32_t *narrow,
                                        int32_t *bias_us)
{
    return code39_character_fit_profile(runs, narrow, NULL, bias_us);
}

static inline char code39_character(const uint32_t runs[9], uint32_t *narrow)
{
    int32_t bias;
    return code39_character_fit(runs, narrow, &bias);
}

static inline uint16_t code39_ring_index(const Code39 *c, uint16_t offset)
{
    return (uint16_t)((c->ring_head + offset) % CODE39_RUN_BUFFER_SIZE);
}

static inline uint32_t code39_ring_width(const Code39 *c, uint16_t offset)
{
    return c->ring_width[code39_ring_index(c, offset)];
}

static inline bool code39_ring_black(const Code39 *c, uint16_t offset)
{
    return c->ring_black[code39_ring_index(c, offset)] != 0;
}

static inline void code39_ring_pop(Code39 *c, uint16_t count)
{
    if (count > c->ring_count) count = c->ring_count;
    c->ring_head = (uint16_t)((c->ring_head + count) % CODE39_RUN_BUFFER_SIZE);
    c->ring_count = (uint16_t)(c->ring_count - count);
}

static inline void code39_ring_clear(Code39 *c)
{
    c->ring_head = 0;
    c->ring_count = 0;
}

static inline void code39_abort_frame(Code39 *c, Code39Event event)
{
    c->active = false;
    c->ending = false;
    c->gap = false;
    c->timing_valid = false;
    c->length = 0;
    c->text[0] = 0;
    c->narrow = c->wide = 0;
    c->bias_us = 0;
    c->frame_start = c->frame_next = c->stop_offset = 0;
    c->count = 0;
    code39_ring_clear(c);
    c->event = event;
}

static inline void code39_ring_push(Code39 *c, uint32_t width, bool black)
{
    if (c->ring_count == CODE39_RUN_BUFFER_SIZE) {
        if (c->active) {
            code39_abort_frame(c, CODE39_RESET_RING_OVERFLOW);
        } else {
            code39_ring_pop(c, 1);
            c->event = CODE39_RESET_RING_OVERFLOW;
        }
    }
    uint16_t index = code39_ring_index(c, c->ring_count);
    c->ring_width[index] = width;
    c->ring_black[index] = black;
    ++c->ring_count;
    ++c->run_total;
    c->count = c->ring_count < 9 ? c->ring_count : 9;
}

static inline char code39_character_fixed(const uint32_t runs[9], uint32_t narrow,
                                          uint32_t wide_us, int32_t bias_us)
{
    if (!narrow || wide_us <= narrow) return 0;
    unsigned pattern = 0;
    for (unsigned i = 0; i < 9; ++i) {
        int64_t adjusted = code39_adjust_width(runs[i], !(i & 1), bias_us);
        if (adjusted <= 0 || adjusted > UINT32_MAX) return 0;
        uint32_t width = (uint32_t)adjusted;
        bool is_narrow = width >= narrow / 2 && width <= narrow * 3 / 2;
        uint32_t wide_min = wide_us / 2;
        if (wide_min < narrow * 17 / 10) wide_min = narrow * 17 / 10;
        uint32_t wide_max = wide_us * 3 / 2;
        if (wide_max > narrow * 4) wide_max = narrow * 4;
        bool is_wide = width >= wide_min && width <= wide_max;
        if (is_narrow == is_wide) return 0;
        pattern = (pattern << 1) | (is_wide ? 1u : 0u);
    }
    return code39_pattern_character(pattern);
}

static inline bool code39_find_start(Code39 *c)
{
    if (c->active || c->ring_count < 10) return false;
    uint16_t start = (uint16_t)(c->ring_count - 9);
    if (code39_ring_black(c, (uint16_t)(start - 1)) ||
        !code39_ring_black(c, start))
        return false;
    uint32_t runs[9], narrow = 0, wide_us = 0;
    int32_t bias_us = 0;
    for (unsigned i = 0; i < 9; ++i) {
        if (code39_ring_black(c, (uint16_t)(start + i)) != !(i & 1))
            return false;
        runs[i] = code39_ring_width(c, (uint16_t)(start + i));
    }
    char ch = code39_character_fit_profile(runs, &narrow, &wide_us, &bias_us);
    if (ch != '*') {
        if (ch) {
            c->event = CODE39_REJECT_NOT_START;
            c->character = ch;
        } else {
            c->event = CODE39_REJECT_SYMBOL;
            c->character = 0;
        }
        return false;
    }
    uint32_t quiet = code39_ring_width(c, (uint16_t)(start - 1));
    if ((uint64_t)quiet < (uint64_t)narrow * CODE39_START_QUIET_NARROW_MULTIPLIER) {
        c->event = CODE39_REJECT_QUIET;
        c->character = '*';
        return false;
    }

    c->start_run_index = c->run_total - c->ring_count + start;
    c->start_offset = start;
    c->narrow = narrow;
    c->wide = wide_us;
    c->bias_us = bias_us;
    c->timing_valid = true;
    c->active = true;
    c->length = 0;
    c->text[0] = 0;
    c->event = CODE39_START;
    c->character = '*';
    code39_ring_pop(c, (uint16_t)(start - 1));
    c->frame_start = 1;
    c->frame_next = (uint16_t)(c->frame_start + 9);
    c->count = 0;
    c->gap = true;
    return true;
}

static inline bool code39_scan_buffer_for_stop(Code39 *c)
{
    if (!c->active || c->ending || !c->timing_valid) return false;
    while (c->frame_next < c->ring_count) {
        /* A closed white gap can be checked before the next symbol ends. */
        uint16_t gap_offset = c->frame_next;
        if (code39_ring_black(c, gap_offset)) {
            code39_abort_frame(c, CODE39_REJECT_GAP);
            return false;
        }
        int64_t gap_width = code39_adjust_width(code39_ring_width(c, gap_offset),
                                                false, c->bias_us);
        if (gap_width < c->narrow / 2 || gap_width > c->narrow * 2) {
            code39_abort_frame(c, CODE39_REJECT_GAP);
            return false;
        }
        if ((uint32_t)gap_offset + 10u > c->ring_count) break;
        uint32_t runs[9];
        for (unsigned i = 0; i < 9; ++i) {
            uint16_t offset = (uint16_t)(gap_offset + 1 + i);
            if (code39_ring_black(c, offset) != !(i & 1)) {
                code39_abort_frame(c, CODE39_REJECT_SYMBOL);
                return false;
            }
            runs[i] = code39_ring_width(c, offset);
        }
        char ch = code39_character_fixed(runs, c->narrow, c->wide, c->bias_us);
        c->character = ch;
        if (!ch) {
            code39_abort_frame(c, CODE39_REJECT_SYMBOL);
            return false;
        }
        if (ch == '*') {
            c->stop_offset = (uint16_t)(gap_offset + 1);
            c->ending = true;
            c->gap = false;
            c->event = CODE39_STOP;
            return false;
        }
        if (c->length >= CODE39_MAX_TEXT) {
            code39_abort_frame(c, CODE39_RESET_OVERFLOW);
            return false;
        }
        c->text[c->length++] = ch;
        c->text[c->length] = 0;
        c->event = CODE39_CHAR;
        c->frame_next = (uint16_t)(gap_offset + 10);
    }
    c->count = c->ring_count > c->frame_next + 1
        ? c->ring_count - c->frame_next - 1 : 0;
    if (c->count > 9) c->count = 9;
    return false;
}

static inline bool code39_decode_buffer(Code39 *c)
{
    uint16_t offset = (uint16_t)(c->frame_start + 9);
    unsigned length = 0;
    c->text[0] = 0;
    while ((uint32_t)offset + 10u <= c->ring_count) {
        if (code39_ring_black(c, offset)) return false;
        int64_t gap_width = code39_adjust_width(code39_ring_width(c, offset),
                                                false, c->bias_us);
        if (gap_width < c->narrow / 2 || gap_width > c->narrow * 2) return false;
        uint32_t runs[9];
        for (unsigned i = 0; i < 9; ++i) {
            uint16_t run_offset = (uint16_t)(offset + 1 + i);
            if (code39_ring_black(c, run_offset) != !(i & 1)) return false;
            runs[i] = code39_ring_width(c, run_offset);
        }
        char ch = code39_character_fixed(runs, c->narrow, c->wide, c->bias_us);
        if (!ch) return false;
        if (ch == '*') {
            c->length = length;
            return offset + 1 == c->stop_offset && length > 0;
        }
        if (length >= CODE39_MAX_TEXT) return false;
        c->text[length++] = ch;
        c->text[length] = 0;
        offset = (uint16_t)(offset + 10);
    }
    return false;
}

/* Returns true once for a complete nonempty *text* with trailing quiet zone.
 * text remains valid until the next sample. Discontinuities reset framing. */
static inline bool code39_sample(Code39 *c, bool black, uint32_t now)
{
    c->event = CODE39_NONE;
    c->character = 0;
    if (c->initialized) {
        bool sample_gap = now - c->sampled > 20000;
        bool idle_white = !c->black && !c->active && !c->ending && !c->ring_count;
        if (sample_gap) {
            code39_reset(c);
            c->event = CODE39_RESET_SAMPLE_GAP;
            c->initialized = true;
            c->black = black;
            c->changed = c->sampled = now;
            return false;
        }
        if (!idle_white && now - c->changed > 2000000) {
            uint32_t white_since = c->changed;
            bool continuous_white = !c->black;
            code39_reset(c);
            c->event = CODE39_RESET_RUN_TIMEOUT;
            /* A healthy white margin is not a stuck run. Keep its true start
             * even when expiring a partial frame, or the next '*' can fail the
             * ten-narrow quiet-zone rule after waiting on white for seconds. */
            if (continuous_white) {
                c->initialized = true;
                c->black = false;
                c->changed = white_since;
                c->sampled = now;
                return false;
            }
            c->initialized = true;
            c->black = black;
            c->changed = c->sampled = now;
            return false;
        }
    }
    c->sampled = now;
    if (!c->initialized) {
        c->initialized = true; c->black = black; c->changed = now;
        return false;
    }
    if (c->ending && !black && now - c->changed >= c->narrow * 10) {
        bool empty_frame = c->length == 0;
        bool decoded = code39_decode_buffer(c);
        c->ending = false;
        c->active = false;
        c->gap = false;
        c->timing_valid = false;
        c->frame_start = c->frame_next = c->stop_offset = 0;
        c->count = 0;
        code39_ring_clear(c);
        if (decoded) {
            c->event = CODE39_COMPLETE;
            return true;
        }
        c->text[0] = 0;
        c->length = 0;
        c->event = empty_frame ? CODE39_REJECT_EMPTY : CODE39_REJECT_SYMBOL;
        return false;
    }
    if (black == c->black) return false;
    uint32_t width = now - c->changed;
    bool was_black = c->black;
    if (c->ending) {
        code39_reset(c);
        c->event = CODE39_RESET_TRAILING_QUIET;
        c->initialized = true;
        c->black = black;
        c->changed = c->sampled = now;
        return false;
    }
    c->black = black;
    c->changed = now;
    if (!was_black) c->quiet = width;
    code39_ring_push(c, width, was_black);
    if (c->active)
        (void)code39_scan_buffer_for_stop(c);
    else
        (void)code39_find_start(c);
    return false;
}
#endif
