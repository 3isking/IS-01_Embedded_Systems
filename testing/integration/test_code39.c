#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "subsystem3/code39.h"
#include "robot_config.h"

#ifndef CODE39_TEST_SAMPLE_US
#define CODE39_TEST_SAMPLE_US (ROBOT_LINE_PERIOD_MS * 1000u)
#endif
_Static_assert(CODE39_TEST_SAMPLE_US > 0 && CODE39_TEST_SAMPLE_US <= 20000,
               "Test sampling period must remain within acquisition limits");

static unsigned results;
static unsigned events[CODE39_RESET_OVERFLOW + 1];
static char decoded[33];
static void hold(Code39 *c, bool black, uint32_t *t, uint32_t duration)
{
    for (uint32_t i = 0; i < duration; i += CODE39_TEST_SAMPLE_US) {
        if (code39_sample(c, black, *t)) {
            ++results;
            strcpy(decoded, c->text);
        }
        assert(c->event <= CODE39_RESET_OVERFLOW);
        events[c->event]++;
        *t += CODE39_TEST_SAMPLE_US;
    }
}
static void symbol(Code39 *c, uint32_t *t, unsigned pattern, unsigned narrow)
{
    for (unsigned i = 0; i < 9; ++i)
        hold(c, !(i & 1), t, narrow * ((pattern & (1u << (8-i))) ? 3 : 1));
}
static void biased_runs(uint32_t runs[9], unsigned pattern, int32_t bias)
{
    unsigned narrow_bars = 0;
    for (unsigned i = 0; i < 9; ++i) {
        bool wide = pattern & (1u << (8 - i));
        int32_t width = wide ? 300000 : 100000;
        if (!(i & 1) && !wide) {
            /* Zero-mean variation in narrow bars, on top of optical bias. */
            if (narrow_bars < 2) width += 20000;
            else if (narrow_bars == 2) width -= 40000;
            narrow_bars++;
        }
        runs[i] = (uint32_t)(width + ((i & 1) ? -bias : bias));
    }
}

static void biased_symbol(Code39 *c, uint32_t *t, unsigned pattern, int32_t bias)
{
    uint32_t runs[9];
    biased_runs(runs, pattern, bias);
    for (unsigned i = 0; i < 9; ++i) hold(c, !(i & 1), t, runs[i]);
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

    Code39 buffered = {0};
    uint32_t buffered_time = 0;
    hold(&buffered, true, &buffered_time, 200000);
    hold(&buffered, false, &buffered_time, 250000);
    symbol(&buffered, &buffered_time, 0x094, 20000);
    hold(&buffered, false, &buffered_time, CODE39_TEST_SAMPLE_US);
    assert(buffered.event == CODE39_START && buffered.timing_valid);
    assert(buffered.start_offset == 2 && buffered.start_run_index == 2);
    assert(buffered.narrow == 20000 && buffered.wide == 60000);
    hold(&buffered, false, &buffered_time, 20000);
    symbol(&buffered, &buffered_time, 0x109, 20000);
    hold(&buffered, false, &buffered_time, CODE39_TEST_SAMPLE_US);
    assert(buffered.event == CODE39_CHAR && buffered.character == 'A');
    assert(buffered.length == 1 && !strcmp(buffered.text, "A") &&
           buffered.ring_count == 20);

    for (unsigned width = 15000; width <= 30000; width += 5000) {
        Code39 c = {0};
        uint32_t t = UINT32_MAX - 100000;
        results = 0;
        memset(events, 0, sizeof(events));
        frame(&c, &t, width, true);
        assert(results == 1 && !strcmp(decoded, "A1"));
        assert(events[CODE39_START] == 1 && events[CODE39_CHAR] == 2);
        assert(events[CODE39_STOP] == 1 && events[CODE39_COMPLETE] == 1);
        assert(events[CODE39_REJECT_SYMBOL] == 0);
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
    /* Diagnostics explain acquisition/framing failures without changing results. */
    code39_reset(&c);
    assert(c.event == CODE39_NONE && c.character == 0);
    assert(!code39_sample(&c, false, 0));
    assert(!code39_sample(&c, false, 25000));
    assert(c.event == CODE39_RESET_SAMPLE_GAP);
    assert(!code39_sample(&c, false, 30000));
    assert(c.event == CODE39_NONE); /* events belong to just one sample */

    code39_reset(&c);
    memset(events, 0, sizeof(events));
    t = 0;
    hold(&c, false, &t, 2100000);
    assert(events[CODE39_RESET_RUN_TIMEOUT] == 0 && c.changed == 0);
    code39_reset(&c);
    memset(events, 0, sizeof(events));
    hold(&c, true, &t, 2100000); /* stuck black must still time out */
    assert(events[CODE39_RESET_RUN_TIMEOUT] == 1);

    /* Expire a partial frame on white without losing the accumulated margin. */
    code39_reset(&c);
    memset(events, 0, sizeof(events));
    results = 0;
    hold(&c, false, &t, 250000);
    hold(&c, true, &t, 20000);
    uint32_t white_since = t;
    hold(&c, false, &t, 2975000);
    assert(events[CODE39_RESET_RUN_TIMEOUT] == 1);
    assert(c.changed == white_since && c.count == 0 && !c.active);
    frame(&c, &t, 20000, true);
    assert(results == 1 && !strcmp(decoded, "A1"));

    /* An actual sample discontinuity must not preserve unobserved white. */
    code39_reset(&c);
    assert(!code39_sample(&c, false, 0));
    assert(!code39_sample(&c, false, 3000000));
    assert(c.event == CODE39_RESET_SAMPLE_GAP && c.changed == 3000000);

    code39_reset(&c);
    memset(events, 0, sizeof(events));
    hold(&c, false, &t, 40000); /* less than ten narrow widths */
    symbol(&c, &t, 0x094, 20000);
    hold(&c, false, &t, 5000);
    assert(events[CODE39_REJECT_QUIET] == 1 && !c.active);

    code39_reset(&c);
    memset(events, 0, sizeof(events));
    hold(&c, false, &t, 250000);
    symbol(&c, &t, 0x109, 20000); /* valid A, but not a start marker */
    hold(&c, false, &t, 5000);
    assert(events[CODE39_REJECT_NOT_START] == 1);

    code39_reset(&c);
    memset(events, 0, sizeof(events));
    hold(&c, false, &t, 250000);
    symbol(&c, &t, 0x094, 20000);
    hold(&c, false, &t, 20000);
    symbol(&c, &t, 0x094, 20000); /* empty payload must not say DECODED */
    hold(&c, false, &t, 250000);
    assert(events[CODE39_REJECT_EMPTY] == 1 && events[CODE39_COMPLETE] == 0);

    code39_reset(&c);
    memset(events, 0, sizeof(events));
    hold(&c, false, &t, 250000);
    symbol(&c, &t, 0x094, 20000);
    hold(&c, false, &t, 100000); /* gap must be <= twice narrow */
    hold(&c, true, &t, 5000);
    assert(events[CODE39_REJECT_GAP] == 1);

    code39_reset(&c);
    memset(events, 0, sizeof(events));
    frame(&c, &t, 5000, true);
    assert(events[CODE39_REJECT_SYMBOL] > 0);

    code39_reset(&c);
    memset(events, 0, sizeof(events));
    hold(&c, false, &t, 250000);
    symbol(&c, &t, 0x094, 20000);
    hold(&c, false, &t, 20000);
    symbol(&c, &t, 0x109, 20000);
    hold(&c, false, &t, 20000);
    symbol(&c, &t, 0x094, 20000);
    hold(&c, false, &t, 20000);
    hold(&c, true, &t, 5000); /* insufficient trailing quiet */
    assert(events[CODE39_RESET_TRAILING_QUIET] == 1);

    code39_reset(&c);
    t = 0;
    results = 0;
    hold(&c, false, &t, 250000);
    symbol(&c, &t, 0x094, 20000);
    hold(&c, false, &t, 20000);
    for (unsigned i = 0; i < CODE39_MAX_TEXT; ++i) {
        symbol(&c, &t, 0x109, 20000);
        hold(&c, false, &t, 20000);
    }
    symbol(&c, &t, 0x094, 20000);
    hold(&c, false, &t, 250000);
    assert(results == 1 && strlen(decoded) == CODE39_MAX_TEXT);
    for (unsigned i = 0; i < CODE39_MAX_TEXT; ++i) assert(decoded[i] == 'A');

    code39_reset(&c);
    memset(events, 0, sizeof(events));
    hold(&c, false, &t, 250000);
    symbol(&c, &t, 0x094, 20000);
    for (unsigned i = 0; i <= CODE39_MAX_TEXT; ++i) {
        hold(&c, false, &t, 20000);
        symbol(&c, &t, 0x109, 20000);
    }
    hold(&c, false, &t, 5000);
    assert(events[CODE39_RESET_OVERFLOW] == 1);
    assert(!strcmp(code39_event_name(CODE39_RESET_SAMPLE_GAP), "RESET_SAMPLE_GAP_GT_20MS"));
    /* Captured user's *A* scan: a reset watchdog divider counted 512 reference
     * clocks/tick instead of 12. These durations were mislabeled microseconds.
     * Replaying in true microseconds must decode A, without relaxing grammar. */
    static const uint32_t captured_a[] = {
        2932,7615,3634,1874,9844,1757,7032,2226,3986,2836,
        8555,1873,3634,1758,3749,7265,3868,1992,8789,3986,
        3515,7850,4219,1760,10779,2932,9022,2112,3513
    };
    for (unsigned corrected = 0; corrected < 2; ++corrected) {
        uint32_t cycles = corrected ? 512u : 12u;
        code39_reset(&c);
        t = 0;
        results = 0;
        hold(&c, false, &t, 84978u * cycles / 12u);
        for (unsigned i = 0; i < sizeof(captured_a) / sizeof(captured_a[0]); ++i)
            hold(&c, !(i & 1), &t, captured_a[i] * cycles / 12u);
        hold(&c, false, &t, 2500000);
        if (corrected) assert(results == 1 && !strcmp(decoded, "A"));
        else assert(results == 0);
    }
    /* Latest real scan has enough leading white (~2.975 s), but the old idle
     * timeout chopped that down to ~0.975 s and rejected its genuine '*'. */
    static const uint32_t captured_a_quiet[] = {
        179998,344999,195001,90004,435055,74991,377032,84919,175061,79944,
        350000,81120,154875,81336,149707,309998,149997,90015,385995,140034,
        169958,340010,179993,81000,441997,84975,415059,109971,144958
    };
    code39_reset(&c);
    memset(events, 0, sizeof(events));
    t = 0;
    results = 0;
    hold(&c, false, &t, 2974947);
    for (unsigned i = 0; i < sizeof(captured_a_quiet) / sizeof(captured_a_quiet[0]); ++i)
        hold(&c, !(i & 1), &t, captured_a_quiet[i]);
    hold(&c, false, &t, 1500000);
    assert(results == 1 && !strcmp(decoded, "A"));
    assert(events[CODE39_START] == 1 && events[CODE39_CHAR] == 1);
    assert(events[CODE39_REJECT_QUIET] == 0);
    /* Third scan: narrow dark bars are inflated and white gaps shortened by
     * the sensor footprint/hysteresis. Keep the actual start/stop framing. */
    static const uint32_t captured_a_bias[] = {
        204968,324992,205004,60000,450001,69998,350054,69951,149996,75037,
        360002,75010,159968,65113,154951,284956,150006,85094,439863,90075,
        174924,345000,160060,89998,425987,79954,415068,49982,154949
    };
    code39_reset(&c);
    memset(events, 0, sizeof(events));
    t = 0;
    results = 0;
    hold(&c, false, &t, 5116815);
    for (unsigned i = 0; i < sizeof(captured_a_bias) / sizeof(captured_a_bias[0]); ++i)
        hold(&c, !(i & 1), &t, captured_a_bias[i]);
    hold(&c, false, &t, 2000000);
    assert(results == 1 && !strcmp(decoded, "A"));
    assert(events[CODE39_START] == 1 && events[CODE39_CHAR] == 1);
    assert(events[CODE39_REJECT_SYMBOL] == 0);
    /* Exercise the entire alphabet with either direction of edge bias, not
     * just A. Over-large correction and unknown patterns must still fail. */
    static const char alphabet[] = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-. $/+%*";
    static const unsigned patterns[] = {
        0x034,0x121,0x061,0x160,0x031,0x130,0x070,0x025,0x124,0x064,
        0x109,0x049,0x148,0x019,0x118,0x058,0x00d,0x10c,0x04c,0x01c,
        0x103,0x043,0x142,0x013,0x112,0x052,0x007,0x106,0x046,0x016,
        0x181,0x0c1,0x1c0,0x091,0x190,0x0d0,0x085,0x184,0x0c4,0x0a8,
        0x0a2,0x08a,0x02a,0x094
    };
    for (unsigned i = 0; i < sizeof(patterns) / sizeof(patterns[0]); ++i) {
        for (int32_t applied = -40000; applied <= 40000; applied += 40000) {
            uint32_t biased[9], fitted_narrow = 0;
            int32_t fitted_bias = 0;
            biased_runs(biased, patterns[i], applied);
            assert(code39_character_fit(biased, &fitted_narrow, &fitted_bias) == alphabet[i]);
            assert(fitted_narrow == 100000 && fitted_bias == applied);
        }
    }
    /* Exhaust all 512 nine-bit patterns against the canonical alphabet,
     * including unknown patterns before, between and after valid entries. */
    for (unsigned pattern = 0; pattern < 512; ++pattern) {
        char expected = 0;
        for (unsigned i = 0; i < sizeof(patterns) / sizeof(patterns[0]); ++i)
            if (patterns[i] == pattern) expected = alphabet[i];
        uint32_t ideal[9];
        for (unsigned i = 0; i < 9; ++i)
            ideal[i] = pattern & (1u << (8 - i)) ? 60000 : 20000;
        uint32_t fitted_narrow = UINT32_MAX;
        int32_t fitted_bias = INT32_MAX;
        assert(code39_character_fit(ideal, &fitted_narrow, &fitted_bias) == expected);
        if (expected) assert(fitted_narrow == 20000 && fitted_bias == 0);
        else assert(fitted_narrow == UINT32_MAX && fitted_bias == INT32_MAX);
    }
    uint32_t invalid[9];
    biased_runs(invalid, 0x1a0, 40000); /* three wide runs, but no such character */
    assert(code39_character(invalid, &narrow) == 0);
    biased_runs(invalid, 0x094, 80000); /* correction exceeds half a narrow */
    assert(code39_character(invalid, &narrow) == 0);
    invalid[0] = UINT32_MAX;
    assert(code39_character(invalid, &narrow) == 0);

    for (int32_t applied = -40000; applied <= 40000; applied += 80000) {
        code39_reset(&c);
        t = 0;
        results = 0;
        hold(&c, false, &t, 1250000);
        biased_symbol(&c, &t, 0x094, applied);
        hold(&c, false, &t, (uint32_t)(100000 - applied));
        biased_symbol(&c, &t, 0x058, applied); /* F, not hardcoded A */
        hold(&c, false, &t, (uint32_t)(100000 - applied));
        biased_symbol(&c, &t, 0x094, applied);
        hold(&c, false, &t, 1100000);
        assert(results == 1 && !strcmp(decoded, "F"));
    }
    printf("Code 39 tests passed at %u us sampling (ring calibration/start, captured scans, full alphabet/bias, rejection guards).\n",
           (unsigned)CODE39_TEST_SAMPLE_US);
}
