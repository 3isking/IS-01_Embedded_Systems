#ifndef BARCODE_DECODE_H
#define BARCODE_DECODE_H
#include <stdbool.h>
#include <stdint.h>

/* GP28 Code 39 route decoder (subsystem 3). The robot reads *LETTER* frames
 * itself; the dashboard only displays what is published.
 *
 * Works in wheel-encoder distance: at low duty the robot moves stop-go, and a
 * pause over a bar would stretch it in time. A pause adds nothing here.
 *  1. 2 ms ADC samples are averaged onto a distance grid (BARCODE_GRID_POS
 *     encoder units, ~0.1 mm); cells the robot skipped are interpolated;
 *  2. normalised with GP28's calibration (0 white, 1000 black) and smoothed
 *     with a binomial filter (shorter on dark dips to preserve narrow gaps);
 *  3. alternating peaks and valleys must differ by at least `swing`, set from
 *     the measured noise. A bar is a peak, however faint: it only has to
 *     rise above resting paper by a noise margin and fall by a noise swing;
 *  4. each bar is measured between its edges: where the trace crosses halfway
 *     between the bar's own peak and the valley on each side. A bar that only
 *     reaches 30% of black keeps its full width;
 *  5. 15 bars with a white margin of QUIET_NARROW narrow widths before and
 *     after are fitted to every *A*..*Z* template in both directions, two ways:
 *     - edge widths: each run = narrow or wide, plus a signed edge bias;
 *     - peak heights: wide bars must be PEAK_RATIO taller than narrow ones,
 *       then centre-to-centre distances are fitted (blur cannot move them).
 *     The lowest RMS error (per mille of the fitted narrow width) wins.
 * Integer arithmetic only: no floating point in the 2 ms line task. One task
 * owns a decoder; results are copied out by the caller, no locks. No
 * <string.h>: kernel sources include this header and define their own size_t. */

#define BARCODE_GRID_POS 3          /* encoder units (left + right counts) per cell */
#define BARCODE_RING 256            /* smoothed cells kept for edge searches (~26 mm) */
#define BARCODE_SWING_MIN 30        /* peak/valley hysteresis, 0..1000 scale */
#define BARCODE_SWING_MAX 150
#define BARCODE_PAPER_BAND 150      /* don't learn tape/ink as the paper baseline */
#define BARCODE_VALLEY_MAX 750      /* below here the normal noise swing suffices */
#define BARCODE_DARK_GAP_DROP 140   /* darker gap: require a 14%-of-span local drop as well */
#define BARCODE_MIN_CONTRAST 250    /* a frame's darkest bar: paper texture is not a barcode */
#define BARCODE_PEAK_RATIO_X10 13   /* peak fit: wide peaks >= 1.3x every narrow peak */
#define BARCODE_EDGE_ERROR_MAX 350  /* per mille of narrow: edge-width fit */
#define BARCODE_PEAK_ERROR_MAX 500  /* per mille of narrow: centre-gap fit */
#define BARCODE_QUIET_NARROW 3      /* white margin before and after a frame */
#define BARCODE_FLAT_CELLS 40       /* close a bar after ~4 mm without a new rise */
#define BARCODE_WHEEL_BACKLASH 4    /* x4 counts from each wheel's forward high-water mark */
#define BARCODE_MAX_STEP 40         /* encoder units per sample; more is a glitch */
#define BARCODE_GAP_US 20000u       /* scheduling gap: never join samples across it */
#define BARCODE_MAX_CELLS (1 << 20) /* restart a stream after ~100 m of travel */
#define BARCODE_FRAME_BARS 15       /* *X*: 3 characters x 5 bars */
#define BARCODE_FRAME_RUNS 29       /* bars and spaces */
#define BARCODE_REPORT_BARS 8       /* newest bars kept for the caller to publish */
_Static_assert((BARCODE_RING & (BARCODE_RING - 1)) == 0, "ring size must be a power of two");

enum { BARCODE_FIT_EDGES = 1, BARCODE_FIT_PEAKS = 2, BARCODE_FIT_PULSE = 3, BARCODE_FIT_GUESS = 4 };

/* Positions are absolute encoder positions (left + right counts), the same
 * units as the raw ADC stream, so the dashboard can place them on its trace. */
typedef struct { int32_t start, end; int16_t peak; } BarcodeBarReport;
#include "barcode_guess.h"
typedef struct {
    int32_t start, end;       /* first bar's rising edge, last bar's falling edge */
    int32_t narrow16, wide16; /* fitted widths, 1/16 encoder unit */
    uint16_t error;           /* edges/peaks: RMS per mille; pulse: unused; guess: mismatch x100 */
    char character;
    int8_t direction;         /* +1 forward, -1 read backward */
    uint8_t method;           /* BARCODE_FIT_*; a guess has no fitted narrow/wide widths */
} BarcodeFrame;

typedef struct { int32_t start, end; int16_t peak; } BarcodeBar; /* Q8 cells */
typedef struct { uint32_t rise, fall; int32_t start, end, peak; } BdPulse;
typedef struct {
    BdPulse p[16], current;
    int count;
    bool dark, armed, evaluate, pending;
    uint32_t before_us, quiet_us;
    int32_t before_pos, quiet_pos;
    BarcodeFrame candidate;
} BdPulseScan;
typedef struct { int32_t k, v; } BarcodePoint; /* smoothed cell, level */

typedef struct {
    int32_t white, contrast;  /* raw GP28 calibration; contrast carries polarity */
    bool enabled, guess_as_final; /* application policy; strict unless explicitly enabled */
    /* stream: one run of continuous forward travel */
    bool tracking;
    uint32_t last_us, origin;
    int32_t last_left, last_right, pos;
    /* distance grid */
    int32_t cell, prev_cell, prev_level, pushed;
    uint32_t acc_sum, acc_n;
    int32_t last_ink, pair_ink, support[7]; /* darker-than-paper excursion sustained for two samples */
    bool have_prev;
    /* smoothing and noise */
    int32_t hist[7], hist_n, noise16, swing, paper16; /* resting darkness, Q4 */
    int16_t ring[BARCODE_RING];
    int32_t y_first, y_last;
    bool have_y;
    /* peaks and valleys */
    int8_t trend;             /* 0 unknown, +1 rising, -1 falling */
    BarcodePoint lo, hi, cand, lv, pk;
    int32_t pk_seen;
    bool have_lv, have_pk, merge;
    /* bars of the current window */
    BarcodeBar bars[BARCODE_FRAME_BARS];
    int32_t bar_count, before; /* before: Q8 end of the bar ahead of bars[0] */
    /* a fitted frame waits for its trailing white margin */
    bool pending;
    BarcodeFrame next;
    int32_t quiet_until;
    /* outputs */
    uint32_t stream, bar_seq, frame_seq;
    BarcodeBarReport report[BARCODE_REPORT_BARS]; /* bar n is report[n % 8] */
    BarcodeFrame frame;                           /* newest, valid when frame_seq > 0 */
    BdRanking ranking;
    BdPulseScan pulse;
} BarcodeDecoder;

static inline void barcode_decode_init(BarcodeDecoder *d, uint16_t white, uint16_t black)
{
    *d = (BarcodeDecoder){0};
    d->white = white;
    d->contrast = (int32_t)black - white;
    d->enabled = white <= 4095 && black <= 4095 && (d->contrast >= 200 || d->contrast <= -200);
    d->noise16 = 668; /* swing 60 until GP28's noise is measured (~4 cm of travel) */
}

/* ADC failure, scheduling gap, reversing or a pivot: forget the partial scan. */
static inline void barcode_decode_break(BarcodeDecoder *d)
{
    d->pulse.count = 0;
    d->pulse.armed = d->pulse.dark = d->pulse.evaluate = d->pulse.pending = false;
    bd_rank_reset(&d->ranking);
    if (d->tracking) ++d->stream;
    d->tracking = d->have_prev = d->have_y = false;
    d->have_lv = d->have_pk = d->merge = d->pending = false;
    d->hist_n = d->pushed = d->bar_count = d->paper16 = 0;
    d->trend = 0;
}

static inline int16_t bd_get(const BarcodeDecoder *d, int32_t k)
{
    return d->ring[k & (BARCODE_RING - 1)];
}

static inline int32_t bd_pos(const BarcodeDecoder *d, int32_t q8)
{
    /* Cell j spans [3j, 3j + 3) units of travel; Q8 cell centres sit at +1.5. */
    return (int32_t)(d->origin + (uint32_t)((q8 * BARCODE_GRID_POS + 128 * BARCODE_GRID_POS) >> 8));
}

/* Where the trace drops through `level` walking from a peak to a valley,
 * interpolated between cells (Q8). False if the walk leaves the ring. */
static inline bool bd_edge(const BarcodeDecoder *d, int32_t peak, int32_t valley,
                           int32_t level, int32_t *q8)
{
    int32_t oldest = d->y_last - d->y_first >= BARCODE_RING ? d->y_last - BARCODE_RING + 1
                                                            : d->y_first;
    int32_t step = valley > peak ? 1 : -1, k = peak;
    if (k < oldest) return false;
    while (k != valley) {
        if (k + step < oldest || k + step > d->y_last) return false;
        if (bd_get(d, k + step) < level) break;
        k += step;
    }
    if (k == valley) {
        *q8 = valley << 8;
        return true;
    }
    int32_t hi = bd_get(d, k), lo = bd_get(d, k + step);
    *q8 = (k << 8) + step * (((hi - level) << 8) / (hi - lo));
    return true;
}

static inline uint32_t bd_isqrt(uint64_t x)
{
    uint64_t r = 0, bit = (uint64_t)1 << 62;
    while (bit > x) bit >>= 2;
    while (bit) {
        if (x >= r + bit) {
            x -= r + bit;
            r = (r >> 1) + bit;
        } else {
            r >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)r;
}

/* num / den in parts per million, without overflowing num * 10^6. Both fits
 * call this only for accepted errors (num/den <= 0.25), with den >= 10^9. */
static inline uint64_t bd_ratio_ppm(uint64_t num, uint64_t den)
{
    uint64_t unit = den / 1000000u;
    return unit ? num / unit : (den ? num * 1000000u / den : 0);
}

/* Wide elements of *LETTER* (29 runs, bar first) as bit masks, bit i = run i
 * in acquisition order, for forward and backward reads. */
static inline void bd_masks(int letter, uint32_t *forward, uint32_t *backward)
{
    static const uint16_t pattern[26] = {
        0x109, 0x049, 0x148, 0x019, 0x118, 0x058, 0x00d, 0x10c, 0x04c, 0x01c, 0x103, 0x043,
        0x142, 0x013, 0x112, 0x052, 0x007, 0x106, 0x046, 0x016, 0x181, 0x0c1, 0x1c0, 0x091,
        0x190, 0x0d0};
    const uint32_t star = 0x094;
    uint32_t f = 0, b = 0;
    for (int i = 0; i < 9; ++i) { /* runs 9 and 19 are the narrow gaps between characters */
        uint32_t s = (star >> (8 - i)) & 1u, l = ((uint32_t)pattern[letter] >> (8 - i)) & 1u;
        f |= s << i | l << (10 + i) | s << (20 + i);
        b |= s << (28 - i) | l << (18 - i) | s << (8 - i);
    }
    *forward = f;
    *backward = b;
}

static inline int32_t bd_bits(uint32_t x)
{
    int32_t n = 0;
    for (; x; x &= x - 1) ++n;
    return n;
}

#define BD_BAR_RUNS 0x15555555u /* even runs are bars */

typedef struct { int letter, direction, method; uint32_t error; int32_t narrow16, wide16; } BarcodeFit;

static inline void bd_offer(BarcodeFit *best, int letter, int direction, int method,
                            uint32_t error, int32_t narrow16, int32_t wide16)
{
    /* Equal errors: earlier letter, then backward before forward (as the
     * dashboard used to sort). */
    if (best->method && (error > best->error ||
        (error == best->error && (letter > best->letter ||
         (letter == best->letter && direction >= best->direction)))))
        return;
    *best = (BarcodeFit){letter, direction, method, error, narrow16, wide16};
}

/* Edge widths: measured = narrow or wide, + bias for bars, - bias for spaces.
 * Least squares for (narrow, wide, bias) in closed form: normal matrix M from
 * the template's element counts, right side g = (sum of narrow runs, sum of
 * wide runs, bars minus spaces); SSE = sum y^2 - theta . g. y is in 1/16 cell
 * (<= 4096), so the solution fits in 32 bits; only the error needs 64. */
typedef struct { int32_t total, gs, squares; } BdRunSums; /* squares <= 29 * 4096^2 */

/* An independent width classification for borderline RMS fits. Compare ink
 * within each symbol (contrast can drift across the card), but check ALL
 * spaces together, including the two narrow inter-character separators.
 * These strict separations can agree with at most one 29-bit template. */
static inline bool bd_separated_symbols(const int32_t y[BARCODE_FRAME_RUNS], uint32_t wide)
{
    int32_t narrow_gap = 0, wide_gap = 4096;
    for (int ch = 0; ch < 3; ++ch) {
        int32_t narrow_bar = 0, wide_bar = 4096;
        for (int i = ch * 10; i < (ch + 1) * 10 && i < BARCODE_FRAME_RUNS; ++i) {
            bool w = (wide >> i) & 1u;
            if (i & 1) {
                if (w && y[i] < wide_gap) wide_gap = y[i];
                if (!w && y[i] > narrow_gap) narrow_gap = y[i];
            } else {
                if (w && y[i] < wide_bar) wide_bar = y[i];
                if (!w && y[i] > narrow_bar) narrow_bar = y[i];
            }
        }
        if (2 * wide_bar < 3 * narrow_bar) return false;
    }
    return 4 * wide_gap >= 5 * narrow_gap;
}

static inline void bd_fit_edges(const int32_t y[BARCODE_FRAME_RUNS], const BdRunSums *sums,
                                int letter, int direction, uint32_t wide, int stretched, BarcodeFit *best,
                                BarcodeFit *borderline)
{
    /* Optional retry omits ONE abnormally long payload bar from the least
     * squares estimate. It must still classify unambiguously as wide. */
    if (stretched >= 0 && !(wide & (1u << stretched))) return;
    int32_t total = sums->total, gs = sums->gs, g1 = 0;
    int64_t squares = sums->squares;
    for (int i = 0; i < BARCODE_FRAME_RUNS; ++i)
        if (wide >> i & 1u) g1 += y[i];
    int32_t nw = bd_bits(wide), wide_bars = bd_bits(wide & BD_BAR_RUNS);
    int32_t m00 = BARCODE_FRAME_RUNS - nw, m11 = nw, m22 = BARCODE_FRAME_RUNS;
    int32_t m12 = 2 * wide_bars - nw; /* wide bars - wide spaces */
    int32_t m02 = (BARCODE_FRAME_BARS - wide_bars) - (BARCODE_FRAME_BARS - 1 - (nw - wide_bars));
    if (stretched >= 0) {
        int32_t omit = y[stretched]; /* wide, black */
        total -= omit; gs -= omit; g1 -= omit; squares -= omit * omit;
        --m11; --m12; --m22;
    }
    /* Adjugate of M = [[m00, 0, m02], [0, m11, m12], [m02, m12, m22]]. */
    int32_t a00 = m11 * m22 - m12 * m12, a01 = m02 * m12, a02 = -m11 * m02;
    int32_t a11 = m00 * m22 - m02 * m02, a12 = -m00 * m12, a22 = m00 * m11;
    int32_t det = m00 * a00 + m02 * a02, g0 = total - g1;
    if (det <= 0) return;
    int32_t n0 = a00 * g0 + a01 * g1 + a02 * gs; /* narrow * det */
    int32_t n1 = a01 * g0 + a11 * g1 + a12 * gs; /* wide * det */
    int32_t n2 = a02 * g0 + a12 * g1 + a22 * gs; /* bias * det */
    if (n0 < 16 * det || n0 > 4096 * det || 10 * (int64_t)n1 < 17 * (int64_t)n0 ||
        n1 > 4 * (int64_t)n0 || 2 * (int64_t)n2 > n0 ||
        (stretched < 0 ? -5 * (int64_t)n2 > 4 * (int64_t)n0 : -4 * (int64_t)n2 > 3 * (int64_t)n0)) return;
    if (stretched >= 0) {
        /* Stronger than RMS alone: all 29 widths, including both stars and
         * the omitted bar, must lie clearly on the correct side of halfway. */
        for (int i = 0; i < BARCODE_FRAME_RUNS; ++i) {
            int32_t unbiased = y[i] * det - (i % 2 ? -n2 : n2);
            int32_t side = 2 * unbiased - n0 - n1;
            if (!(wide & (1u << i))) side = -side;
            if (side < (n1 - n0) / 5) return;
        }
        if ((int64_t)y[stretched] * det > 3 * (int64_t)(n1 + n2)) return;
    }
    int64_t sse = squares * det - ((int64_t)n0 * g0 + (int64_t)n1 * g1 + (int64_t)n2 * gs);
    if (sse < 0) sse = 0;
    /* RMS/narrow <= 0.35  <=>  sse * det <= 0.1225 * 29 * n0^2 */
    if (sse * det * 400 > 49 * m22 * (int64_t)n0 * n0) {
        /* Recorded reverse pass: all 15 bars resolved, RMS 0.363. Permit
         * at most 3/8 narrow only with independent support for every bit.
         * Never combine with the stretched-bar retry or outrank a normal fit. */
        if (!borderline || sse * det * 64 > 9 * m22 * (int64_t)n0 * n0 ||
            !bd_separated_symbols(y, wide)) return;
        best = borderline;
    }
    if (stretched < 0 && -2 * (int64_t)n2 > n0) {
        /* The sensor can shrink black widths and expand white widths by
         * more than half a narrow module. Only accept this extra bias when
         * measurements independently support every bit of the template:
         * compare ink with ink and gaps with gaps, including both stars. */
        int32_t max_narrow[2] = {0, 0}, min_wide[2] = {4096, 4096};
        for (int i = 0; i < BARCODE_FRAME_RUNS; ++i) {
            int colour = i & 1;
            if (wide & (1u << i)) {
                if (y[i] < min_wide[colour]) min_wide[colour] = y[i];
            } else if (y[i] > max_narrow[colour]) max_narrow[colour] = y[i];
        }
        /* Wide bars >= 1.5x every narrow bar, wide gaps >= 1.1x every narrow gap. */
        if (2 * min_wide[0] < 3 * max_narrow[0] || 10 * min_wide[1] < 11 * max_narrow[1]) return;
    }
    uint64_t ppm = bd_ratio_ppm((uint64_t)(sse * det),
                                (uint64_t)m22 * (uint64_t)n0 * (uint64_t)n0);
    bd_offer(best, letter, direction, BARCODE_FIT_EDGES, bd_isqrt(ppm),
             (int32_t)((int64_t)n0 * BARCODE_GRID_POS / det),
             (int32_t)((int64_t)n1 * BARCODE_GRID_POS / det));
}

/* Peak heights pick the wide bars; centre-to-centre gaps fit narrow/wide:
 * gap = (b_k + b_k+1)/2 + s_k in narrow/wide units, unaffected by blur or by
 * the sensor's response curve. Doubled coefficients keep everything integer.
 * Most templates fail the peak-height check, before any multiplication. */
static inline void bd_fit_peaks(const int32_t gap[BARCODE_FRAME_BARS - 1], int64_t squares,
                                const int16_t peak[BARCODE_FRAME_BARS], int letter, int direction,
                                uint32_t wide, int stretched, BarcodeFit *best, BarcodeFit *borderline)
{
    if (stretched >= 0 && !(wide & (2u << (2 * stretched)))) return;
    int32_t tall = INT32_MAX, low = INT32_MIN;
    for (int j = 0; j < BARCODE_FRAME_BARS; ++j) {
        if (wide >> (2 * j) & 1u) {
            if (peak[j] < tall) tall = peak[j];
        } else if (peak[j] > low) {
            low = peak[j];
        }
    }
    if (10 * tall < BARCODE_PEAK_RATIO_X10 * low || (stretched >= 0 && tall < 2 * low)) return;
    int32_t saa = 0, sab = 0, sbb = 0, ga = 0, gb = 0;
    for (int k = 0; k < BARCODE_FRAME_BARS - 1; ++k) {
        if (k == stretched) { squares -= (int64_t)gap[k] * gap[k]; continue; }
        int32_t b2 = (int32_t)((wide >> (2 * k) & 1u) + (wide >> (2 * k + 2) & 1u) +
                               2 * (wide >> (2 * k + 1) & 1u));
        int32_t a2 = 4 - b2;
        saa += a2 * a2;
        sab += a2 * b2;
        sbb += b2 * b2;
        ga += a2 * gap[k]; /* <= 14 * 4 * 8192 */
        gb += b2 * gap[k];
    }
    int32_t det = saa * sbb - sab * sab;
    if (det <= 0) return;
    /* narrow/2 and wide/2, times det */
    int64_t na = (int64_t)ga * sbb - (int64_t)gb * sab, nb = (int64_t)saa * gb - (int64_t)sab * ga;
    if (2 * na < 16 * (int64_t)det || 5 * nb < 8 * na || nb > 4 * na) return;
    if (stretched >= 0) {
        if (10 * nb < 17 * na) return;
        for (int k = 0; k < BARCODE_FRAME_BARS - 1; ++k) {
            int b2 = (int)((wide >> (2*k) & 1u) + (wide >> (2*k+2) & 1u) + 2*(wide >> (2*k+1) & 1u));
            int64_t residual = gap[k]*(int64_t)det - ((4-b2)*na + b2*nb);
            /* An elongated payload space must still be wide. All other spaces
             * must independently be closer to their own class than the other. */
            if (k == stretched) { if (residual < 2*nb || residual > 6*nb) return; }
            else {
                /* One cell of centre quantisation is harmless only if it
                 * moves AWAY from the opposite width class. */
                int64_t away = (wide >> (2*k+1) & 1u) ? residual : -residual;
                if (-10*away > 9*(nb-na) || 10*away > 9*(nb-na) + 160LL*det) return;
            }
        }
    }
    if (10 * nb < 17 * na) {
        /* At printed ratio 2:1, blur shifts half-height centres and can fit
         * ~1.62:1 even with clearly separated peak heights. Only retry if
         * EVERY space fits within a third of the wide/narrow separation;
         * changing any space bit would then be measurably worse. */
        for (int k = 0; k < BARCODE_FRAME_BARS - 1; ++k) {
            int b2 = (int)((wide >> (2*k) & 1u) + (wide >> (2*k+2) & 1u) + 2*(wide >> (2*k+1) & 1u));
            int64_t residual = gap[k]*(int64_t)det - ((4-b2)*na + b2*nb);
            if (3*residual > 2*(nb-na) || -3*residual > 2*(nb-na)) return;
        }
        best = borderline; /* don't displace an ordinary fit */
    }
    int64_t sse = squares * det - (na * ga + nb * gb);
    if (sse < 0) sse = 0;
    /* RMS/narrow <= 0.5  <=>  sse * det <= 14 * na^2 */
    int count = stretched >= 0 ? 13 : 14;
    if (sse * det > count * na * na) return;
    uint64_t ppm = bd_ratio_ppm((uint64_t)(sse * det), (uint64_t)(4 * count * na * na));
    bd_offer(best, letter, direction, BARCODE_FIT_PEAKS, bd_isqrt(ppm),
             (int32_t)(2 * na * BARCODE_GRID_POS / det), (int32_t)(2 * nb * BARCODE_GRID_POS / det));
}

/* Called when the window holds 15 bars. A fit waits for its trailing margin. */
static inline void bd_try_frame(BarcodeDecoder *d)
{
    int32_t y[BARCODE_FRAME_RUNS], gap[BARCODE_FRAME_BARS - 1];
    int16_t peak[BARCODE_FRAME_BARS];
    int32_t darkest = 0, centre = 0;
    int64_t squares = 0;
    bool runs_ok = true, gaps_ok = true;
    for (int j = 0; j < BARCODE_FRAME_BARS; ++j) {
        const BarcodeBar *b = &d->bars[j];
        int32_t c = (b->start + b->end) >> 5; /* 1/16 cell */
        y[2 * j] = (b->end - b->start + 8) >> 4;
        if (j) {
            y[2 * j - 1] = (b->start - d->bars[j - 1].end + 8) >> 4;
            gap[j - 1] = c - centre;
            if (gap[j - 1] <= 0 || gap[j - 1] > 8192) gaps_ok = false;
            else squares += (int64_t)gap[j - 1] * gap[j - 1];
        }
        centre = c;
        peak[j] = b->peak;
        if (b->peak > darkest) darkest = b->peak;
    }
    BdRunSums sums = {0, 0, 0};
    for (int i = 0; i < BARCODE_FRAME_RUNS; ++i) {
        if (y[i] <= 0 || y[i] > 4096) {
            runs_ok = false; /* and no edge fit, so the sums are not needed */
            continue;
        }
        sums.total += y[i];
        sums.gs += i % 2 ? -y[i] : y[i];
        sums.squares += y[i] * y[i];
    }
    if (darkest < BARCODE_MIN_CONTRAST) return;
    BarcodeFit best = {0}, borderline = {0};
    bool ambiguous_retry = false;
    for (int letter = 0; letter < 26; ++letter) {
        uint32_t masks[2];
        bd_masks(letter, &masks[1], &masks[0]);
        for (int k = 0; k < 2; ++k) {
            int direction = k ? 1 : -1;
            BarcodeFit retry = {0};
            if (runs_ok) bd_fit_edges(y, &sums, letter, direction, masks[k], -1, &best, &retry);
            if (gaps_ok) bd_fit_peaks(gap, squares, peak, letter, direction, masks[k], -1, &best, &retry);
            if (retry.method) {
                if (borderline.method) ambiguous_retry = true; /* different letter or direction */
                borderline = retry;
            }
        }
    }
    if (!best.method && runs_ok) {
        int longest = 0, second = 0;
        for (int i = 2; i < BARCODE_FRAME_RUNS; i += 2) {
            if (y[i] > y[longest]) { second = y[longest]; longest = i; }
            else if (y[i] > second) second = y[i];
        }
        if (longest >= 10 && longest <= 18 && y[longest] >= 2 * second) {
            for (int letter = 0; letter < 26; ++letter) {
                uint32_t f, b;
                bd_masks(letter, &f, &b);
                BarcodeFit candidate = {0};
                bd_fit_edges(y, &sums, letter, 1, f, longest, &candidate, 0);
                if (candidate.method) { if (best.method) return; best = candidate; }
                candidate.method = 0;
                bd_fit_edges(y, &sums, letter, -1, b, longest, &candidate, 0);
                if (candidate.method) { if (best.method) return; best = candidate; }
            }
        }
    }
    if (!best.method && !ambiguous_retry) best = borderline;
    if (!best.method && !ambiguous_retry && gaps_ok) {
        int longest = 0, second = 0;
        for (int k = 1; k < BARCODE_FRAME_BARS - 1; ++k) {
            if (gap[k] > gap[longest]) { second = gap[longest]; longest = k; }
            else if (gap[k] > second) second = gap[k];
        }
        /* Only retry one conspicuous gap INSIDE the payload, never a star,
         * separator or quiet margin. Don't combine with any other retry. */
        if (longest >= 5 && longest <= 8 && gap[longest] >= 2 * second) {
            for (int letter = 0; letter < 26; ++letter) {
                uint32_t masks[2];
                bd_masks(letter, &masks[1], &masks[0]);
                for (int k = 0; k < 2; ++k) {
                    BarcodeFit candidate = {0};
                    bd_fit_peaks(gap, squares, peak, letter, k ? 1 : -1, masks[k], longest, &candidate, 0);
                    if (candidate.method) { if (best.method) return; best = candidate; }
                }
            }
        }
    }
    if (!best.method) return;
    /* narrow16 is 1/16 encoder unit; margins are compared in Q8 cells. */
    int32_t narrow_q8 = best.narrow16 * 16 / BARCODE_GRID_POS;
    int32_t margin = BARCODE_QUIET_NARROW * narrow_q8;
    if (d->bars[0].start - d->before < margin) return;
    d->next = (BarcodeFrame){bd_pos(d, d->bars[0].start), bd_pos(d, d->bars[BARCODE_FRAME_BARS - 1].end),
        best.narrow16, best.wide16, (uint16_t)best.error, (char)('A' + best.letter),
        (int8_t)best.direction, (uint8_t)best.method};
    d->quiet_until = d->bars[BARCODE_FRAME_BARS - 1].end + margin;
    d->pending = true;
}

/* A sixteenth bar needn't invalidate a clean card. Only try deleting ONE
 * interior speck if it is both uniquely thin (<= half every other bar) and
 * fainter than every retained bar. Then require the ordinary full-frame fit
 * and both quiet margins. At most one extra fit per completed bar. */
static inline void bd_try_speck(BarcodeDecoder *d, BarcodeBar first, int32_t before)
{
    int skip = -1;
    int32_t min = first.end - first.start, second = INT32_MAX;
    for (int j = 0; j < BARCODE_FRAME_BARS; ++j) {
        int32_t w = d->bars[j].end - d->bars[j].start;
        if (w < min) { second = min; min = w; skip = j; }
        else if (w < second) second = w;
    }
    if (skip < 0 || skip == BARCODE_FRAME_BARS-1 || min > second/2) return;
    BarcodeBar speck = d->bars[skip];
    if (speck.peak >= first.peak) return;
    for (int j = 0; j < BARCODE_FRAME_BARS; ++j)
        if (j != skip && speck.peak >= d->bars[j].peak) return;
    /* Temporarily align the 15 retained bars; keep raw reports unmodified. */
    for (int j = skip; j > 0; --j) d->bars[j] = d->bars[j-1];
    d->bars[0] = first;
    int32_t saved = d->before;
    d->before = before;
    bd_try_frame(d);
    d->before = saved;
    for (int j = 0; j < skip; ++j) d->bars[j] = d->bars[j+1];
    d->bars[skip] = speck;
}

static inline void bd_bar(BarcodeDecoder *d, BarcodePoint l, BarcodePoint p, BarcodePoint r)
{
    int32_t start, end;
    d->pending = false; /* any new bar inside the trailing margin cancels a frame */
    if (!bd_edge(d, p.k, l.k, (p.v + l.v) / 2, &start) ||
        !bd_edge(d, p.k, r.k, (p.v + r.v) / 2, &end) || end <= start) {
        bd_rank_reset(&d->ranking);
        d->bar_count = 0; /* too wide for the ring: tape or a junction, not a bar */
        d->before = r.k << 8;
        return;
    }
    BarcodeBarReport *report = &d->report[d->bar_seq % BARCODE_REPORT_BARS];
    *report = (BarcodeBarReport){bd_pos(d, start), bd_pos(d, end), (int16_t)p.v};
    ++d->bar_seq;
    bd_rank_add(&d->ranking, (BarcodeBarReport){(int32_t)((uint32_t)report->start - d->origin),
        (int32_t)((uint32_t)report->end - d->origin), report->peak});
    bool full = d->bar_count == BARCODE_FRAME_BARS;
    BarcodeBar first = {0};
    int32_t before = d->before;
    if (full) {
        first = d->bars[0];
        d->before = first.end;
        for (int j = 1; j < BARCODE_FRAME_BARS; ++j) d->bars[j - 1] = d->bars[j];
        --d->bar_count;
    }
    d->bars[d->bar_count++] = (BarcodeBar){start, end, (int16_t)p.v};
    if (d->bar_count == BARCODE_FRAME_BARS) bd_try_frame(d);
    if (full && !d->pending) bd_try_speck(d, first, before);
}

/* How dark a peak must be to count as a bar: on white paper, noise alone
 * must not reach it. */
static inline int32_t bd_floor(const BarcodeDecoder *d)
{
    /* Stricter than the reversal swing on noisy paper; on quiet paper the
     * swing alone suffices. Don't require a fixed absolute shade of black. */
    int32_t noise_margin = d->noise16 * 36 / 256;
    return d->paper16 / 16 + (noise_margin > d->swing ? noise_margin : d->swing);
}

static inline BarcodePoint bd_deeper(BarcodePoint a, BarcodePoint b) { return b.v < a.v ? b : a; }

static inline void bd_valley(BarcodeDecoder *d, BarcodePoint v)
{
    if (!d->have_lv || !d->have_pk) {
        d->lv = d->have_lv ? bd_deeper(d->lv, v) : v;
        d->have_lv = true;
        return;
    }
    if (d->pk.v < bd_floor(d)) { /* too faint: drop it with the shallower valley */
        d->lv = bd_deeper(d->lv, v);
        d->have_pk = d->merge = false;
        return;
    }
    /* bd_smoothed has already seen the signal rise again by one noise swing.
     * On a dark patch only split at a pronounced dip from the preceding peak.
     * Don't require a blurred gap to reach an absolute shade of white. */
    int32_t drop = d->pk.v - v.v;
    if (v.v > BARCODE_VALLEY_MAX && (drop < BARCODE_DARK_GAP_DROP || drop < 2 * d->swing)) {
        d->merge = true;
        return;
    }
    bd_bar(d, d->lv, d->pk, v);
    d->lv = v;
    d->have_pk = false;
}

static inline void bd_peak(BarcodeDecoder *d, BarcodePoint p)
{
    if (!d->have_lv) return; /* the stream began inside a bar */
    if (d->have_pk) {         /* after a shallow valley: keep the darker peak */
        if (p.v > d->pk.v) d->pk = p;
    } else {
        d->pk = p;
        d->have_pk = true;
    }
    d->merge = false;
    d->pk_seen = p.k;
}

static inline void bd_smoothed(BarcodeDecoder *d, int32_t k, int32_t v)
{
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    d->ring[k & (BARCODE_RING - 1)] = (int16_t)v;
    BarcodePoint now = {k, v};
    if (!d->have_y) {
        d->have_y = true;
        d->y_first = d->y_last = k;
        d->before = k << 8;
        d->lo = d->hi = now;
        return;
    }
    d->y_last = k;
    int32_t swing = d->noise16 * 23 / 256; /* 5 sigma after smoothing */
    if (swing < BARCODE_SWING_MIN) swing = BARCODE_SWING_MIN;
    if (swing > BARCODE_SWING_MAX) swing = BARCODE_SWING_MAX;
    d->swing = swing;
    if (!d->trend) {
        if (v < d->lo.v) d->lo = now;
        if (v > d->hi.v) d->hi = now;
        if (v - d->lo.v >= swing) {
            bd_valley(d, d->lo);
            d->trend = 1;
            d->cand = now;
        } else if (d->hi.v - v >= swing) {
            bd_peak(d, d->hi);
            d->trend = -1;
            d->cand = now;
        }
    } else if (d->trend > 0) {
        if (v > d->cand.v) d->cand = now;
        else if (d->cand.v - v >= swing) {
            bd_peak(d, d->cand);
            d->trend = -1;
            d->cand = now;
        }
    } else {
        if (v < d->cand.v) d->cand = now;
        else if (v - d->cand.v >= swing) {
            bd_valley(d, d->cand);
            d->trend = 1;
            d->cand = now;
        }
    }
    /* The last bar of a frame has no next rise: close it once the trace is
     * back near white, or has stayed low for BARCODE_FLAT_CELLS. */
    if (d->trend < 0 && d->have_lv && d->have_pk && !d->merge && d->pk.v >= bd_floor(d) &&
        d->cand.v <= BARCODE_VALLEY_MAX && (v <= d->paper16 / 16 + swing ||
        (k - d->pk_seen >= BARCODE_FLAT_CELLS && v <= d->pk.v / 2))) {
        bd_bar(d, d->lv, d->pk, d->cand);
        d->lv = d->cand;
        d->have_pk = false;
    }
    if (d->pending) {
        if (k << 8 < d->quiet_until) {
            if (d->trend > 0 && d->cand.v >= bd_floor(d)) d->pending = false;
        } else {
            d->frame = d->next;
            ++d->frame_seq;
            d->pending = false;
            d->before = d->bars[BARCODE_FRAME_BARS - 1].end;
            d->bar_count = 0; /* never re-send the same bars */
            bd_rank_reset(&d->ranking);
        }
    }
}

/* One normalised level per grid cell, in order; cells are consecutive. */
static inline void bd_push(BarcodeDecoder *d, int32_t level, int32_t support)
{
    int32_t *h = d->hist;
    for (int i = 0; i < 6; ++i) {
        h[i] = h[i + 1];
        d->support[i] = d->support[i + 1];
    }
    d->support[6] = support;
    h[6] = level;
    ++d->pushed;
    if (d->hist_n < 7 && ++d->hist_n < 7) return;
    /* Running median of |second difference| (robust to bar edges), in small
     * multiplicative steps so the swing stays steady. Kept across breaks. */
    int32_t d2 = h[2] - 2 * h[3] + h[4];
    int32_t x16 = (d2 < 0 ? -d2 : d2) * 16, step = d->noise16 / 128 + 1;
    d->noise16 += x16 > d->noise16 ? step : -step;
    if (d->noise16 < 16) d->noise16 = 16;
    int32_t y = h[0] + h[6] + 6 * (h[1] + h[5]) + 15 * (h[2] + h[4]) + 20 * h[3];
    y = (y + (y < 0 ? -32 : 32)) / 64;
    /* A narrow space between strong peaks gets filled in by seven cells of
     * smoothing. At a dark local minimum use the shorter, centred filter;
     * keep the existing noise suppression on white and on faint bars. */
    if (y > BARCODE_VALLEY_MAX && h[3] <= h[2] && h[3] <= h[4]) {
        int32_t local = (h[2] + 2 * h[3] + h[4]) / 4;
        if (local < y) y = local;
    }
    int32_t paper = d->paper16 / 16;
    int32_t swing = d->swing < BARCODE_SWING_MIN ? BARCODE_SWING_MIN : d->swing;
    /* Learn the resting level only from a full, quiet window near paper.
     * Freeze on rises so a long bar doesn't become the new baseline. */
    int32_t lo = h[0], hi = h[0];
    for (int i = 1; i < 7; ++i) {
        if (h[i] < lo) lo = h[i];
        if (h[i] > hi) hi = h[i];
    }
    if (hi - lo <= swing / 2 && lo >= -BARCODE_PAPER_BAND && hi <= BARCODE_PAPER_BAND && hi < paper + swing)
        d->paper16 += (16 * y - d->paper16) / 16;
    /* Unsmoothing costs noise rejection: require at least two samples and
     * a larger excursion than a smoothed peak, relative to the resting level. */
    if (d->support[3] - paper >= 2 * (y - paper) && d->support[3] - paper >= 2 * (bd_floor(d) - paper) &&
        d->support[3] > d->support[2] && d->support[3] >= d->support[4] &&
        (h[0] < bd_floor(d) || h[1] < bd_floor(d)) && (h[5] < bd_floor(d) || h[6] < bd_floor(d)))
        y = d->support[3];
    bd_smoothed(d, d->pushed - 4, y);
}

static inline void bd_cell(BarcodeDecoder *d, int32_t cell, int32_t level, int32_t support)
{
    if (d->have_prev && cell > d->prev_cell + 1) {
        int32_t span = cell - d->prev_cell;
        for (int32_t j = d->prev_cell + 1; j < cell; ++j)
            bd_push(d, d->prev_level + (level - d->prev_level) * (j - d->prev_cell) / span, -32768);
    }
    bd_push(d, level, support);
    d->have_prev = true;
    d->prev_cell = cell;
    d->prev_level = level;
}

#include "barcode_pulse.h"

/* Every 2 ms line-task sample. left/right: x4 encoder counts, read with the
 * ADC; valid: ADC, calibration and encoder reading all trustworthy.
 * Returns true when a frame was decoded (d->frame, d->frame_seq). */
static inline bool barcode_decode_sample(BarcodeDecoder *d, uint16_t raw, uint32_t now_us,
                                         int32_t left, int32_t right, bool valid)
{
    uint32_t frames = d->frame_seq;
    if (!d->enabled || !valid) {
        barcode_decode_break(d);
        return false;
    }
    if (d->tracking) {
        int32_t dl = (int32_t)((uint32_t)left - (uint32_t)d->last_left);
        int32_t dr = (int32_t)((uint32_t)right - (uint32_t)d->last_right);
        /* At low duty a wheel can rock back a count while the chassis still
         * moves forward. Compare with high-water marks (not just the previous
         * sample) so real creeping reverse motion still breaks the frame. */
        int32_t centre = (int32_t)((uint32_t)left + (uint32_t)right - d->origin);
        if (now_us - d->last_us > BARCODE_GAP_US || dl < -BARCODE_WHEEL_BACKLASH || dr < -BARCODE_WHEEL_BACKLASH ||
            dl > BARCODE_MAX_STEP || dr > BARCODE_MAX_STEP || centre < d->pos - BARCODE_WHEEL_BACKLASH ||
            centre > d->pos + BARCODE_MAX_STEP ||
            centre >= BARCODE_MAX_CELLS * BARCODE_GRID_POS) {
            barcode_decode_break(d); /* restart from this sample */
        } else {
            if (dl > 0) d->last_left = left;
            if (dr > 0) d->last_right = right;
            if (centre > d->pos) d->pos = centre; /* never double count the bounce back */
            int32_t cell = d->pos / BARCODE_GRID_POS;
            if (cell != d->cell) {
                int32_t avg = (int32_t)((d->acc_sum + d->acc_n / 2) / d->acc_n);
                bd_cell(d, d->cell, (avg - d->white) * 1000 / d->contrast,
                        d->pair_ink * 1000 / (d->contrast < 0 ? -d->contrast : d->contrast));
                if (cell != d->cell + 1) d->last_ink = -4096;
                d->pair_ink = -4096;
                d->cell = cell;
                d->acc_sum = d->acc_n = 0;
            }
        }
    }
    if (!d->tracking) {
        d->tracking = true;
        d->last_left = left;
        d->last_right = right;
        d->origin = (uint32_t)left + (uint32_t)right;
        d->pos = d->cell = 0;
        d->last_ink = d->pair_ink = -4096;
        d->acc_sum = d->acc_n = 0;
    }
    d->last_us = now_us;
    int32_t ink = (int32_t)(raw & 0x0FFFu) - d->white;
    if (d->contrast < 0) ink = -ink;
    int32_t pair = ink < d->last_ink ? ink : d->last_ink;
    if (pair > d->pair_ink) d->pair_ink = pair;
    d->last_ink = ink;
    d->acc_sum += raw & 0x0FFFu;
    if (++d->acc_n >= 65536u) { /* standing still: keep the average, bound the sum */
        d->acc_sum /= 2;
        d->acc_n /= 2;
    }
    if (frames == d->frame_seq) {
        int span = d->contrast < 0 ? -d->contrast : d->contrast;
        bd_pulse_sample(d, ink * 1000 / span, now_us);
    } else {
        d->pulse.count = 0;
        d->pulse.armed = d->pulse.dark = d->pulse.evaluate = d->pulse.pending = false;
    }
    if (!d->pending && !d->have_pk && !(d->trend > 0 && d->cand.v >= bd_floor(d))) {
        BdRanking *r = &d->ranking;
        bd_rank_tick(r, d->pos);
        /* Use the same final-frame path as a fit. Let an in-progress optical
         * pulse or a fit waiting for its white margin finish first. */
        if (d->guess_as_final && r->valid && !d->pulse.dark && !d->pulse.pending) {
            d->frame = (BarcodeFrame){(int32_t)(d->origin + (uint32_t)r->bars[0].start),
                (int32_t)(d->origin + (uint32_t)r->bars[r->count-1].end), 0, 0, r->result.cost,
                r->result.letter, r->result.direction, BARCODE_FIT_GUESS};
            ++d->frame_seq;
            /* Consume this window once: it cannot later trigger a second route. */
            bd_rank_reset(r);
            d->bar_count = 0; d->before = d->y_last << 8;
            d->pulse.count = 0;
            d->pulse.armed = d->pulse.evaluate = false;
        }
    }
    return d->frame_seq != frames;
}

/* Hand-over to telemetry: bars not yet sent (oldest first) and the newest
 * frame if it has not been sent. The caller keeps a cursor and commits it
 * only after the batch is queued, so a full queue loses nothing but bars the
 * ring of 8 has since overwritten (counted in `lost`). */
typedef struct { uint32_t bars, frames, lost, guesses; } BarcodeDecodeCursor;
typedef struct {
    uint32_t stream, first, lost, frame_seq; /* first: sequence number of bars[0] */
    int16_t swing;                           /* current peak/valley hysteresis */
    uint8_t count, has_frame;
    BarcodeBarReport bars[BARCODE_REPORT_BARS];
    BarcodeFrame frame;
    uint32_t guess_seq;
    bool has_guess;
    BarcodeGuess guess;
} BarcodeDecodeBatch;

static inline bool barcode_decode_pending(const BarcodeDecoder *d, BarcodeDecodeCursor *c,
                                          BarcodeDecodeBatch *b)
{
    if (d->bar_seq - c->bars > BARCODE_REPORT_BARS) {
        c->lost += d->bar_seq - c->bars - BARCODE_REPORT_BARS;
        c->bars = d->bar_seq - BARCODE_REPORT_BARS;
    }
    *b = (BarcodeDecodeBatch){0};
    b->stream = d->stream;
    b->first = c->bars;
    b->lost = c->lost;
    b->swing = (int16_t)d->swing;
    b->count = (uint8_t)(d->bar_seq - c->bars);
    for (unsigned i = 0; i < b->count; ++i)
        b->bars[i] = d->report[(c->bars + i) % BARCODE_REPORT_BARS];
    b->has_frame = d->frame_seq != c->frames;
    if (b->has_frame) {
        b->frame_seq = d->frame_seq;
        b->frame = d->frame;
    }
    /* Guess and frame objects are mutually exclusive, preserving the packet bound. */
    b->has_guess = !b->has_frame && d->ranking.valid && d->ranking.seq != c->guesses;
    if (b->has_guess) { b->guess = d->ranking.result; b->guess_seq = d->ranking.seq; }
    return b->count || b->has_frame || b->has_guess;
}

static inline void barcode_decode_sent(BarcodeDecodeCursor *c, const BarcodeDecodeBatch *b)
{
    c->bars = b->first + b->count;
    if (b->has_frame) c->frames = b->frame_seq;
    if (b->has_guess) c->guesses = b->guess_seq;
}
#endif
