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
    if (barcode_decode_sample(&r->d, raw, r->t, (int32_t)(pos - pos / 2), (int32_t)(pos / 2), true)) {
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

int main(void)
{
    test_weak_spot_all_letters();
    test_faint_narrow_bars();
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
