/* Host tests for the on-robot GP28 decoder: synthetic scans in wheel distance,
 * blurred by a Gaussian sensor spot, as the dashboard's tests used to model.
 * cc -std=c11 -Iapp_program testing/integration/test_barcode_decode.c -lm */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "subsystem3/barcode_decode.h"

/* Independent of the decoder's table: n = narrow, w = wide, bar first. */
static const char *const CODE39[26] = {
    "wnnnnwnnw", "nnwnnwnnw", "wnwnnwnnn", "nnnnwwnnw", "wnnnwwnnn", "nnwnwwnnn", "nnnnnwwnw",
    "wnnnnwwnn", "nnwnnwwnn", "nnnnwwwnn", "wnnnnnnww", "nnwnnnnww", "wnwnnnnwn", "nnnnwnnww",
    "wnnnwnnwn", "nnwnwnnwn", "nnnnnnwww", "wnnnnnwwn", "nnwnnnwwn", "nnnnwnwwn", "wwnnnnnnw",
    "nwwnnnnnw", "wwwnnnnnn", "nwnnwnnnw", "wwnnwnnnn", "nwwnwnnnn"};
static const char STAR[] = "nwnnwnwnn";

#define WHITE 210
#define BLACK 3300
#define MAX_BARS 64

static uint32_t rng_state;
static double uniform(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return (rng_state + 0.5) / 4294967296.0;
}
static double gauss(void)
{
    return sqrt(-2.0 * log(uniform())) * cos(6.283185307179586 * uniform());
}

typedef struct {
    double a[MAX_BARS], b[MAX_BARS], gain[MAX_BARS];
    int bars;
    double end;
} Scene;

/* Text such as "*R*" (characters separated by one narrow gap), after `quiet`
 * units of white. reverse: the robot crosses it right to left. */
static Scene scene(const char *text, bool reverse, double narrow, double wide, double quiet)
{
    char bits[512] = {0};
    size_t n = 0;
    for (const char *c = text; *c; ++c) {
        const char *p = *c == '*' ? STAR : CODE39[*c - 'A'];
        if (c != text) bits[n++] = 'n';
        memcpy(bits + n, p, 9);
        n += 9;
    }
    if (reverse)
        for (size_t i = 0; i < n / 2; ++i) {
            char t = bits[i];
            bits[i] = bits[n - 1 - i];
            bits[n - 1 - i] = t;
        }
    Scene s = {.bars = 0};
    double x = quiet;
    for (size_t i = 0; i < n; ++i) {
        double w = bits[i] == 'w' ? wide : narrow;
        if (i % 2 == 0) {
            s.a[s.bars] = x;
            s.b[s.bars] = x + w;
            s.gain[s.bars++] = 1.0;
        }
        x += w;
    }
    s.end = x + quiet;
    return s;
}

static double phi(double z) { return 0.5 * (1.0 + erf(z / sqrt(2.0))); }

typedef struct {
    double sigma, power, noise, speed;
    bool stop_go, square;
} Sensor;

typedef struct {
    BarcodeDecoder d;
    uint32_t t;
    uint32_t base;  /* encoder offset, to cross the int32 wrap */
    unsigned frames;
    bool rock; /* simulate per-wheel backlash with unchanged centre position */
    char last;
    int8_t direction;
    uint8_t method;
} Robot;

static void robot_init(Robot *r, uint16_t white, uint16_t black, uint32_t t, uint32_t base)
{
    memset(r, 0, sizeof(*r));
    barcode_decode_init(&r->d, white, black);
    r->t = t;
    r->base = base;
}

static void feed(Robot *r, uint16_t raw, double p)
{
    uint32_t pos = r->base + (uint32_t)p;
    r->t += 2000u;
    int32_t left = (int32_t)(pos - pos/2) + (r->rock && (r->t/2000u)%4 == 0 ? 2 : 0);
    if (barcode_decode_sample(&r->d, raw, r->t, left, (int32_t)(pos - (uint32_t)left), true)) {
        ++r->frames;
        r->last = r->d.frame.character;
        r->direction = r->d.frame.direction;
        r->method = r->d.frame.method;
    }
}

static double level_at(const Scene *s, const Sensor *k, double p)
{
    double v = 0;
    for (int i = 0; i < s->bars; ++i) {
        if (k->square) v += (p >= s->a[i] && p < s->b[i]) ? s->gain[i] : 0;
        else v += s->gain[i] * (phi((s->b[i] - p) / k->sigma) - phi((s->a[i] - p) / k->sigma));
    }
    return k->power != 1.0 && v > 0 ? pow(v, k->power) : v;
}

static uint16_t to_raw(double level, double noise, int white, int black)
{
    double raw = white + (black - white) * (level + noise * gauss());
    if (raw < 0) raw = 0;
    if (raw > 4095) raw = 4095;
    return (uint16_t)(raw + 0.5);
}

/* Drive across the scene: 2 ms samples, `speed` units per sample, optionally
 * stop-go (spurts at varying speed with 40-120 ms pauses, as at low duty). */
static void drive(Robot *r, const Scene *s, const Sensor *k)
{
    double p = 0;
    int moving = 0, still = 0;
    double v = k->speed;
    while (p < s->end) {
        feed(r, to_raw(level_at(s, k, p), k->noise, WHITE, BLACK), p);
        if (still) {
            --still;
            continue;
        }
        p += v;
        if (k->stop_go && --moving <= 0) {
            moving = 40 + (int)(uniform() * 110);
            v = k->speed * (0.6 + 0.9 * uniform());
            still = 20 + (int)(uniform() * 40);
        }
    }
}

static const Sensor WEAK = {27.0, 1.0, 0.015, 1.35, false, false};

#define expect(r, c, direction) expect_at(r, c, direction, __func__)
static void expect_at(Robot *r, char c, int8_t direction, const char *test)
{
    if (r->frames == 1 && r->last == c && r->direction == direction) return;
    fprintf(stderr, "%s: wanted %c dir %d, got %u frame(s), last %c dir %d (fit %d, error %u, %u bars)\n",
            test, c, direction, r->frames, r->last ? r->last : '-', r->direction, r->method,
            r->d.frame.error, (unsigned)r->d.bar_seq);
    assert(!"wrong decode");
}

/* Narrow bars peak at only ~52% of black: the old fixed thresholds missed them. */
static void test_weak_spot_all_letters(void)
{
    for (int c = 0; c < 26; ++c)
        for (int reverse = 0; reverse <= 1; ++reverse) {
            rng_state = 0x9e3779b9u ^ (uint32_t)(c * 2 + reverse);
            char text[4] = {'*', (char)('A' + c), '*', 0};
            Scene s = scene(text, reverse, 38, 99, 1200);
            Robot r;
            robot_init(&r, WHITE, BLACK, 0, 0);
            drive(&r, &s, &WEAK);
            expect(&r, (char)('A' + c), reverse ? -1 : 1);
            assert(r.d.bar_seq == 15);
        }
}

/* The robot's sensor: narrow bars peak at ~10-40% of a wide one (cubed blur). */
static void test_faint_narrow_bars(void)
{
    Sensor k = WEAK;
    k.power = 3.0;
    for (int c = 0; c < 26; ++c)
        for (int reverse = 0; reverse <= 1; ++reverse) {
            rng_state = 0x1234567u + (uint32_t)(c * 2 + reverse);
            char text[4] = {'*', (char)('A' + c), '*', 0};
            Scene s = scene(text, reverse, 38, 99, 1200);
            Robot r;
            robot_init(&r, WHITE, BLACK, 0, 0);
            drive(&r, &s, &k);
            expect(&r, (char)('A' + c), reverse ? -1 : 1);
        }
}

/* Sharper spot, each bar 30-100% dark: narrow and wide peak at similar heights,
 * so only edge widths can tell them apart. Edges also report true positions. */
static void test_uneven_bars_by_edges(void)
{
    Sensor k = {13.0, 1.0, 0.015, 1.35, false, false};
    for (int c = 0; c < 26; ++c)
        for (int reverse = 0; reverse <= 1; ++reverse) {
            rng_state = 0xabcdefu + (uint32_t)(c * 2 + reverse);
            char text[4] = {'*', (char)('A' + c), '*', 0};
            Scene s = scene(text, reverse, 38, 99, 1200);
            for (int i = 0; i < s.bars; ++i) s.gain[i] = 0.3 + 0.7 * uniform();
            Robot r;
            robot_init(&r, WHITE, BLACK, 0, 0);
            drive(&r, &s, &k);
            expect(&r, (char)('A' + c), reverse ? -1 : 1);
            assert(r.method == BARCODE_FIT_EDGES || r.d.frame.error < 200);
            for (int i = 0; i < 15; ++i) {
                const BarcodeBarReport *b = &r.d.report[(r.d.bar_seq - 15 + (unsigned)i) % 8];
                if (i < 7) continue; /* the ring keeps the newest 8 */
                assert(fabs(b->start - s.a[i]) < 0.35 * 38 && fabs(b->end - s.b[i]) < 0.35 * 38);
            }
        }
}

/* Same bar widths as the other fixtures. Several narrow gaps stay dark
 * even after a real drop from a neighbouring peak; other bars remain faint. */
static void test_dark_gaps(void)
{
    for (int reverse = 0; reverse <= 1; ++reverse) {
        Scene s = scene("*E*", reverse, 38, 99, 1200);
        Robot r;
        robot_init(&r, WHITE, BLACK, 0, 0);
        rng_state = 510 + reverse;
        for (double p = 0; p < s.end; p += 1.35) {
            double v = 0;
            for (int i = 0; i < s.bars; ++i) {
                if (p >= s.a[i] && p < s.b[i]) v = i == 10 ? 0.48 : 1.0;
                if (i > 0 && i < 9 && s.a[i] - s.b[i-1] == 38 && p >= s.b[i-1] && p < s.a[i]) v = 0.80;
            }
            feed(&r, to_raw(v, 0.007, WHITE, BLACK), p);
        }
        expect(&r, 'E', reverse ? -1 : 1);
        assert(r.d.bar_seq == 15);
    }
    /* Two dark-gap cells: enough local contrast before the long smoothing
     * filter, but not after it. Preserve the dip's position between peaks. */
    Robot r;
    robot_init(&r, WHITE, BLACK, 0, 0);
    for (int k = 0; k < 120; ++k) {
        double v = k < 20 || k >= 80 ? 0 : k == 48 || k == 49 ? 0.8 : 1.0;
        feed(&r, to_raw(v, 0, WHITE, BLACK), k * BARCODE_GRID_POS);
    }
    assert(r.d.bar_seq == 2 && !r.frames);
    /* Ripples on one dark patch are not a string of separate bars. */
    robot_init(&r, WHITE, BLACK, 0, 0);
    for (int p = 0; p < 2400; p += 2) {
        double v = (p < 300 || p > 2000) ? 0 : (p / 40 % 2 ? 1.0 : 0.94);
        feed(&r, to_raw(v, 0.004, WHITE, BLACK), p);
    }
    assert(r.d.bar_seq <= 1 && !r.frames);
}

/* Real D card. The export carries the sum of both wheels (not their 2 ms
 * per-wheel histories). Replay at its 4 ms cadence with and without a small
 * wheel rock that cancels in the sum. The recorded bar 8 really is long. */
static void test_recorded_d_card(void)
{
    static const struct { uint16_t raw; int8_t dp; } scan[] = {
#include "fixtures/d_card_gp28.inc"
    };
    for (int rock = 0; rock <= 1; ++rock) {
        BarcodeDecoder d;
        barcode_decode_init(&d, WHITE, BLACK);
        int32_t p = 1902;
        unsigned frames = 0;
        for (unsigned i = 0; i < sizeof(scan)/sizeof(scan[0]); ++i) {
            p += scan[i].dp;
            int32_t left = p/2 + (rock && i%4 == 0 ? 3 : 0);
            frames += barcode_decode_sample(&d, scan[i].raw, 4000u*i, left, p-left, true);
        }
        assert(!d.stream && d.bar_seq == 15 && frames == 1 && d.frame.character == 'D' && d.frame.direction == 1);
    }
    /* The retry must not hallucinate D if a bar is missing, or if the
     * anomalous wide bar is stretched far beyond the measured symbol scale. */
    for (int missing = 0; missing <= 1; ++missing) {
        BarcodeDecoder broken;
        barcode_decode_init(&broken, WHITE, BLACK);
        int32_t pos = 1902, extra = 0;
        for (unsigned i = 0; i < sizeof(scan)/sizeof(scan[0]); ++i) {
            pos += scan[i].dp;
            if (!missing && pos >= 3585 && pos <= 3932) extra += scan[i].dp;
            uint16_t raw = missing && pos >= 4540 && pos <= 4630 ? WHITE : scan[i].raw;
            int32_t centre = pos + extra;
            barcode_decode_sample(&broken, raw, i*4000u, centre-centre/2, centre/2, true);
        }
        assert(!broken.frame_seq);
    }
    /* A wheel creeping backwards one count per sample is still a pivot,
     * even when the centre keeps advancing. Do not join a scan across it. */
    BarcodeDecoder d;
    barcode_decode_init(&d, WHITE, BLACK);
    for (int i = 0; i <= BARCODE_WHEEL_BACKLASH + 1; ++i)
        barcode_decode_sample(&d, WHITE, i*2000u, 100-i, 100+2*i, true);
    assert(d.stream == 1 && !d.frame_seq);
}

/* Dashboard stream 0: 15 card bars, then an unrelated tape bar ~2400 counts later. */
static void test_recorded_p_card(void)
{
    static const struct { uint16_t raw; int8_t dp; } scan[] = {
#include "fixtures/p_card_gp28.inc"
    };
    BarcodeDecoder d;
    barcode_decode_init(&d, WHITE, BLACK);
    int32_t p = 6201;
    for (unsigned i = 0; i < sizeof(scan)/sizeof(scan[0]); ++i) {
        p += scan[i].dp;
        if (barcode_decode_sample(&d, scan[i].raw, i * 4000u, p/2, p-p/2, true)) {
            assert(d.bar_seq == 15 && p < 12516);
            assert(d.frame.character == 'P' && d.frame.direction == -1);
            assert(d.frame.method == BARCODE_FIT_EDGES && d.frame.error > BARCODE_EDGE_ERROR_MAX);
        }
    }
    assert(d.stream == 0 && d.frame_seq == 1 && d.bar_seq == 16);
}

/* The 29 widths from the Pico's own bar reports, not the downsampled replay.
 * Making the second wide bar group less distinct must reject the extra RMS
 * allowance, even though the overall RMS actually improves (~0.359). */
static void test_borderline_width_guard(void)
{
    static const int widths[] = {31,110,166,119,164,114,32,251,31,102,31,250,30,124,132,
                                  58,118,93,35,92,51,103,188,96,210,77,97,183,113};
    for (int ambiguous = 0; ambiguous <= 1; ++ambiguous) {
        BarcodeDecoder d = {0};
        int pos = 600;
        for (int i = 0; i < BARCODE_FRAME_RUNS; ++i) {
            int end = pos + (ambiguous && i == 22 ? 168 : widths[i]);
            if (!(i & 1)) d.bars[i/2] = (BarcodeBar){pos*256/BARCODE_GRID_POS, end*256/BARCODE_GRID_POS, 800};
            pos = end;
        }
        bd_try_frame(&d);
        if (ambiguous) assert(!d.pending);
        else assert(d.pending && d.next.character == 'P' && d.next.direction == -1);
    }
}

static void test_blurred_payload_gaps(void)
{
    const char cards[] = "PAX";
    for (unsigned c = 0; c < sizeof(cards)-1; ++c) for (int rev = 0; rev <= 1; ++rev) {
        char text[] = "*P*";
        text[1] = cards[c];
        Scene s = scene(text, rev, 38, 99, 1200);
        Robot r;
        robot_init(&r, WHITE, BLACK, 0, 0);
        rng_state = 123 + c;
        const Sensor blur = {19, 1.0, 0.005, 1.35, false, false}; /* narrow peaks ~68% */
        for (double p = 0; p < s.end; p += 1.35) {
            double v = level_at(&s, &blur, p);
            for (int i = 3; i < 7; ++i) { /* forward bars 4..8, mirrored on reverse passes */
                int j = rev ? 13-i : i;
                if (s.a[j+1]-s.b[j] == 38 && p >= s.b[j] && p < s.a[j+1] && v < 0.55) v = 0.55;
            }
            feed(&r, to_raw(v, 0.005, WHITE, BLACK), p);
        }
        expect(&r, cards[c], rev ? -1 : 1);
    }
}

/* Second D pass: these are the Pico's own 15 bar measurements (stream 0,
 * seq 1..15), not widths inferred from pixels or the averaged ADC replay. */
static void test_recorded_thin_ink(void)
{
    static const BarcodeBarReport measured[] = {
        {3171,3201,604}, {3440,3462,456}, {3660,3811,762}, {3927,4046,746}, {4159,4178,386},
        {4302,4320,314}, {4425,4445,425}, {4540,4686,759}, {5014,5047,565}, {5152,5299,757},
        {5394,5416,385}, {5645,5667,361}, {5786,5920,670}, {6044,6186,719}, {6289,6314,487}
    };
    for (int reverse = 0; reverse <= 1; ++reverse) {
        BarcodeDecoder d = {0};
        for (int i = 0; i < BARCODE_FRAME_BARS; ++i) {
            BarcodeBarReport b = measured[reverse ? BARCODE_FRAME_BARS-1-i : i];
            int32_t start = reverse ? 9500-b.end : b.start, end = reverse ? 9500-b.start : b.end;
            d.bars[i] = (BarcodeBar){start*256/BARCODE_GRID_POS, end*256/BARCODE_GRID_POS, b.peak};
        }
        bd_try_frame(&d);
        assert(d.pending && d.next.character == 'D' && d.next.direction == (reverse ? -1 : 1));
        d.pending = false;
        d.before = d.bars[0].start; /* no leading quiet margin */
        bd_try_frame(&d);
        assert(!d.pending);
    }
}

/* Thin-ink retry isn't a D shortcut. A clean E passes; one ambiguous
 * pair of white gaps still fails even if overall RMS is small. */
static void test_thin_ink_gap_separation(void)
{
    char runs[] = "nwnnwnwnn" "n" "wnnnwwnnn" "n" "nwnnwnwnn"; /* *E* */
    for (int ambiguous = 0; ambiguous <= 1; ++ambiguous) {
        BarcodeDecoder d = {0};
        int pos = 16000;
        for (int i = 0; i < BARCODE_FRAME_RUNS; ++i) {
            int width = (runs[i] == 'w' ? 210 : 100) + (i%2 ? 65 : -65);
            if (ambiguous && i == 1) width = 224; /* wide space */
            if (ambiguous && i == 3) width = 217; /* narrow space */
            if (!(i%2)) d.bars[i/2] = (BarcodeBar){pos, pos + width*16, 800};
            pos += width*16;
        }
        bd_try_frame(&d);
        if (ambiguous) assert(!d.pending);
        else assert(d.pending && d.next.character == 'E');
    }
}

/* Stop-go at low duty: pauses mid-bar must not stretch anything. */
static void test_stop_go(void)
{
    Sensor k = WEAK;
    k.stop_go = true;
    for (int c = 0; c < 26; ++c)
        for (int reverse = 0; reverse <= 1; ++reverse) {
            rng_state = 0x5151u + (uint32_t)(c * 2 + reverse);
            char text[4] = {'*', (char)('A' + c), '*', 0};
            Scene s = scene(text, reverse, 38, 99, 1200);
            Robot r;
            robot_init(&r, WHITE, BLACK, UINT32_MAX - 300000u, 0x7ffff000u);
            drive(&r, &s, &k);
            expect(&r, (char)('A' + c), reverse ? -1 : 1);
        }
}

static void test_inverted_polarity(void)
{
    rng_state = 77;
    Scene s = scene("*K*", false, 38, 99, 1200);
    Robot r;
    robot_init(&r, BLACK, WHITE, 0, 0); /* calibration: white reads high */
    double p = 0;
    while (p < s.end) {
        feed(&r, to_raw(level_at(&s, &WEAK, p), 0.01, BLACK, WHITE), p);
        p += 1.35;
    }
    expect(&r, 'K', 1);
}

static void test_not_route_frames(void)
{
    const char *const texts[] = {"*RU*", "R", "*R", "R*", "RU"};
    for (unsigned i = 0; i < sizeof(texts) / sizeof(texts[0]); ++i)
        for (int reverse = 0; reverse <= 1; ++reverse) {
            rng_state = 99 + i;
            Scene s = scene(texts[i], reverse, 38, 99, 1200);
            Robot r;
            robot_init(&r, WHITE, BLACK, 0, 0);
            drive(&r, &s, &WEAK);
            assert(r.frames == 0);
        }
    /* Two frames too close together: neither has its white margin. */
    rng_state = 5;
    Scene s = scene("*L*", false, 38, 99, 1200);
    Scene t = scene("*R*", false, 38, 99, 60);
    for (int i = 0; i < t.bars; ++i) {
        s.a[s.bars] = t.a[i] + s.end - 1200 + 60;
        s.b[s.bars] = t.b[i] + s.end - 1200 + 60;
        s.gain[s.bars++] = 1.0;
    }
    s.end += t.end;
    Robot r;
    robot_init(&r, WHITE, BLACK, 0, 0);
    drive(&r, &s, &WEAK);
    assert(r.frames == 0);
}

static void test_margin_gap_and_resend(void)
{
    Sensor square = {1.0, 1.0, 0.0, 2.0, false, true};
    Scene s = scene("*F*", false, 38, 99, 1200);
    double last = s.b[s.bars - 1];
    Robot r;
    robot_init(&r, WHITE, BLACK, 0, 0);
    double p = 0;
    for (; p < last + 30; p += 2.0) feed(&r, to_raw(level_at(&s, &square, p), 0, WHITE, BLACK), p);
    for (int i = 0; i < 200; ++i) feed(&r, WHITE, p); /* a pause is not a margin */
    assert(r.frames == 0);
    for (; p < s.end + 2000; p += 2.0) feed(&r, WHITE, p);
    expect(&r, 'F', 1); /* and white afterwards never re-sends it */

    /* A scheduling gap mid-scan, or reversing, drops the partial scan. */
    for (int mode = 0; mode < 2; ++mode) {
        robot_init(&r, WHITE, BLACK, 0, 0);
        bool done = false;
        for (p = 0; p < s.end; p += 2.0) {
            if (!done && p > s.a[7]) {
                done = true;
                if (mode == 0) r.t += BARCODE_GAP_US;
                else feed(&r, WHITE, p - 10); /* one wheel went backward */
            }
            feed(&r, to_raw(level_at(&s, &square, p), 0, WHITE, BLACK), p);
        }
        assert(r.frames == 0 && r.d.stream == 1);
    }
}

static void test_blank_paper_and_bad_calibration(void)
{
    /* Up to twice the robot's noise: not a single bar. At four times, noise
     * can touch the bar floor now and then, but never makes a frame. */
    const double noises[] = {0.0, 0.01, 0.02, 0.03, 0.06};
    Scene blank = {.bars = 0, .end = 20000};
    for (int i = 0; i < 5; ++i)
        for (uint32_t seed = 0; seed < 8; ++seed) {
            rng_state = 31 + 100 * (uint32_t)i + seed;
            Sensor k = WEAK;
            k.noise = noises[i];
            Robot r;
            robot_init(&r, WHITE, BLACK, 0, 0);
            drive(&r, &blank, &k);
            assert(r.frames == 0 && (noises[i] > 0.03 || r.d.bar_seq == 0));
        }
    Robot r;
    robot_init(&r, 1000, 1100, 0, 0); /* contrast below 200: disabled */
    Scene s = scene("*A*", false, 38, 99, 1200);
    drive(&r, &s, &WEAK);
    assert(!r.d.enabled && r.frames == 0);
}

/* Full black tape (a junction) is far wider than the ring: no bar, no frame,
 * and a frame right after it still needs its own white margin. */
static void test_tape_then_frame(void)
{
    Scene s = scene("*U*", false, 38, 99, 1200);
    for (int i = s.bars; i > 0; --i) {
        s.a[i] = s.a[i - 1] + 3000;
        s.b[i] = s.b[i - 1] + 3000;
        s.gain[i] = 1.0;
    }
    s.a[0] = 200;
    s.b[0] = 2200;
    s.gain[0] = 1.0;
    ++s.bars;
    s.end += 3000;
    rng_state = 8;
    Robot r;
    robot_init(&r, WHITE, BLACK, 0, 0);
    drive(&r, &s, &WEAK);
    expect(&r, 'U', 1);
    assert(r.d.bar_seq == 15);
}

/* What the line task sends: bars in order, a frame once, losses counted. */
static void test_report_cursor(void)
{
    rng_state = 3;
    Scene s = scene("*L*", false, 38, 99, 1200);
    Robot r;
    robot_init(&r, WHITE, BLACK, 0, 0);
    BarcodeDecodeCursor sent = {0};
    BarcodeDecodeBatch b;
    unsigned bars = 0, frames = 0, batches = 0;
    int32_t last_end = -1;
    double p = 0;
    while (p < s.end) {
        feed(&r, to_raw(level_at(&s, &WEAK, p), WEAK.noise, WHITE, BLACK), p);
        p += WEAK.speed;
        /* Flush like line_sensors.c, but refuse every third batch (full queue). */
        if (barcode_decode_pending(&r.d, &sent, &b) && ++batches % 3) {
            assert(b.first == sent.bars && b.count <= BARCODE_REPORT_BARS && b.lost == 0);
            for (unsigned i = 0; i < b.count; ++i) {
                assert(b.bars[i].start > last_end && b.bars[i].end > b.bars[i].start);
                last_end = b.bars[i].end;
            }
            bars += b.count;
            if (b.has_frame) {
                ++frames;
                assert(b.frame.character == 'L' && b.frame.start <= b.frame.end);
            }
            barcode_decode_sent(&sent, &b);
        }
    }
    assert(bars == 15 && frames == 1 && r.frames == 1);
    assert(!barcode_decode_pending(&r.d, &sent, &b));

    /* Never flushed: only the newest 8 bars survive; 7 are counted lost. */
    robot_init(&r, WHITE, BLACK, 0, 0);
    drive(&r, &s, &WEAK);
    sent = (BarcodeDecodeCursor){0};
    assert(barcode_decode_pending(&r.d, &sent, &b));
    assert(b.count == 8 && b.first == 7 && b.lost == 7 && b.has_frame && b.frame_seq == 1);
    barcode_decode_sent(&sent, &b);
    assert(!barcode_decode_pending(&r.d, &sent, &b) && sent.lost == 7);
}

/* Measure a baseline per size/ratio/spot, not one averaged score that could
 * hide a missing letter. Negative scenes use exactly the same sensor model. */
static void test_size_matrix(void)
{
    int failures = 0;
    for (int n = 30; n <= 90; n += 30) for (int ratio2 = 4; ratio2 <= 6; ++ratio2)
    for (int blur = 0; blur < 2; ++blur) {
        Sensor k = {n*(blur ? 0.65 : 0.30), 1.0, 0.012, 3.0, true, false};
        double wide = n*ratio2/2.0;
        unsigned ok = 0, false_reads = 0;
        for (int i = 0; i < 60; ++i) {
            int item = i/2, rev = i%2;
            char frame[] = "*A*";
            if (item < 26) frame[1] += item;
            Scene s = scene(item == 28 ? "*B" : item == 29 ? "*AB*" : frame, rev, n, wide, 10*n);
            if (item == 26) s.bars = 0; /* blank */
            if (item == 27) { s.bars = 1; s.b[0] = s.end-10*n; } /* tape */
            Robot r;
            robot_init(&r, WHITE, BLACK, 0, 0);
            r.rock = true;
            rng_state = 17u + i + n*60u + ratio2*6000u + blur*50000u;
            drive(&r, &s, &k);
            if (item < 26) ok += r.frames == 1 && r.last == frame[1] && r.direction == (rev ? -1 : 1);
            else false_reads += r.frames;
        }
        printf("matrix n=%d ratio=%.1f sigma/n=%.2f: %u/52, %u false in 8 negatives\n",
               n, ratio2/2.0, k.sigma/n, ok, false_reads);
        failures += ok != 52 || false_reads != 0;
    }
    fflush(stdout);
    assert(!failures);
}

int main(void)
{
    test_size_matrix();
    test_weak_spot_all_letters();
    test_faint_narrow_bars();
    test_dark_gaps();
    test_recorded_d_card();
    test_recorded_thin_ink();
    test_recorded_p_card();
    test_borderline_width_guard();
    test_blurred_payload_gaps();
    test_thin_ink_gap_separation();
    test_uneven_bars_by_edges();
    test_stop_go();
    test_inverted_polarity();
    test_not_route_frames();
    test_margin_gap_and_resend();
    test_blank_paper_and_bad_calibration();
    test_tape_then_frame();
    test_report_cursor();
    puts("Barcode decoder passed (weak/faint/uneven bars, stop-go, both directions, margins, gaps, reports).");
    return 0;
}
