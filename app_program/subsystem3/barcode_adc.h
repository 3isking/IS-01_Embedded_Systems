#ifndef BARCODE_ADC_H
#define BARCODE_ADC_H
#include <stdbool.h>
#include <stdint.h>
#include "barcode_capture.h" /* BARCODE_SAMPLE_GAP_US: same continuity rule */

/* GP28 raw ADC samples for dashboard-side bar detection. Acquisition only:
 * no thresholds, widths or characters. A narrow bar that is too weak for the
 * hysteresis thresholds in barcode_sensor.h is still a visible peak here.
 * Each sample also carries the wheel-encoder position, so the dashboard can
 * measure bars in distance: the robot moves stop-go at low duty, and a pause
 * over a bar or space stretches it in time but not in distance.
 * One task owns a stream; telemetry copies finished batches, no locks. */
#ifndef BARCODE_ADC_DECIMATE
#define BARCODE_ADC_DECIMATE 2u   /* average N line-task samples: 2 ms -> 4 ms */
#endif
#define BARCODE_ADC_BATCH 40u     /* samples per packet, 160 ms at 250 Hz; 7 JSON chars each */
#define BARCODE_ADC_TICK_US 50u   /* resolution of per-sample time steps */
#define BARCODE_ADC_DT_MAX 255u   /* one byte per step (12.75 ms); longer -> new batch */
#define BARCODE_ADC_DP_MAX 127    /* one signed byte per position step; larger -> new batch */
_Static_assert(BARCODE_ADC_DECIMATE >= 1u && BARCODE_ADC_DECIMATE <= 16u,
               "decimation must keep the 12-bit sum in range");
_Static_assert(BARCODE_ADC_BATCH >= 2u && BARCODE_ADC_BATCH <= 64u, "ADC batch size");

/* Position: left + right encoder counts (vehicle-forward positive), i.e. twice
 * the centre's travel in counts. On this robot one unit is ~0.034 mm. */
typedef struct {
    uint32_t stream, first, dropped, time_us; /* time_us: first sample's time */
    int32_t pos0;                             /* first sample's position */
    uint16_t white, black;                    /* GP28 calibration: polarity/scale */
    uint16_t raw[BARCODE_ADC_BATCH];          /* 12-bit, averaged */
    uint8_t dt[BARCODE_ADC_BATCH];            /* ticks since previous sample; dt[0]=0 */
    int8_t dp[BARCODE_ADC_BATCH];             /* position change since previous; dp[0]=0 */
    uint8_t count;
    uint8_t pos_ok;                           /* every encoder read in the batch was valid */
} BarcodeAdcBatch;

typedef struct {
    BarcodeAdcBatch batch, ready;   /* filling / finished, for the caller to hand over */
    uint32_t stream, next, dropped; /* next: sequence of the next averaged sample */
    uint32_t sampled, acc_first, acc_sum, batch_ticks;
    int32_t acc_pos, batch_pos;     /* first position of the pair / last pushed position */
    uint16_t white, black;
    uint8_t acc_count;
    bool acc_pos_ok, initialized;
} BarcodeAdcStream;

static inline void barcode_adc_init(BarcodeAdcStream *s, uint16_t white, uint16_t black)
{
    *s = (BarcodeAdcStream){.white = white, .black = black};
}

/* Move a partly filled batch to s->ready. */
static inline bool barcode_adc_close(BarcodeAdcStream *s)
{
    if (!s->batch.count) return false;
    s->ready = s->batch;
    s->batch.count = 0;
    return true;
}

/* ADC failure or scheduling gap: never join samples across it. The samples
 * already averaged are still valid and are handed over. */
static inline bool barcode_adc_break(BarcodeAdcStream *s)
{
    bool ready = barcode_adc_close(s);
    if (s->initialized) ++s->stream;
    s->initialized = false;
    s->acc_count = 0;
    return ready;
}

static inline bool barcode_adc_push(BarcodeAdcStream *s, uint16_t raw, uint32_t t,
                                    int32_t pos, bool pos_ok)
{
    bool ready = false;
    if (s->batch.count) {
        /* Ticks from the batch start (wrap-safe), rounded: no accumulated error. */
        uint32_t ticks = (t - s->batch.time_us + BARCODE_ADC_TICK_US / 2u) / BARCODE_ADC_TICK_US;
        uint32_t step = ticks - s->batch_ticks;
        int32_t move = (int32_t)((uint32_t)pos - (uint32_t)s->batch_pos);
        if (step <= BARCODE_ADC_DT_MAX && move >= -BARCODE_ADC_DP_MAX && move <= BARCODE_ADC_DP_MAX) {
            s->batch.raw[s->batch.count] = raw;
            s->batch.dp[s->batch.count] = (int8_t)move;
            s->batch.dt[s->batch.count++] = (uint8_t)step;
            s->batch.pos_ok = s->batch.pos_ok && pos_ok;
            s->batch_ticks = ticks;
            s->batch_pos = pos;
            ++s->next;
            return s->batch.count == BARCODE_ADC_BATCH ? barcode_adc_close(s) : false;
        }
        ready = barcode_adc_close(s); /* long step: restart timing in a new batch */
    }
    s->batch = (BarcodeAdcBatch){.stream = s->stream, .first = s->next, .dropped = s->dropped,
        .time_us = t, .pos0 = pos, .white = s->white, .black = s->black, .count = 1,
        .pos_ok = pos_ok};
    s->batch.raw[0] = raw;
    s->batch_ticks = 0;
    s->batch_pos = pos;
    ++s->next;
    return ready;
}

/* Returns true when s->ready holds a batch the caller must hand over now.
 * At most one batch completes per call. pos/pos_ok: wheel encoders, read
 * together with the ADC (pos_ok false if the reading was not trustworthy). */
static inline bool barcode_adc_sample(BarcodeAdcStream *s, uint16_t raw, uint32_t now,
                                      int32_t pos, bool pos_ok)
{
    bool ready = false;
    if (s->initialized && now - s->sampled > BARCODE_SAMPLE_GAP_US)
        ready = barcode_adc_break(s);
    s->initialized = true;
    s->sampled = now;
    if (!s->acc_count) {
        s->acc_first = now;
        s->acc_sum = 0;
        s->acc_pos = pos;
        s->acc_pos_ok = true;
    }
    s->acc_sum += raw & 0x0FFFu;
    s->acc_pos_ok = s->acc_pos_ok && pos_ok;
    if (++s->acc_count < BARCODE_ADC_DECIMATE) return ready;
    s->acc_count = 0;
    /* After a break the accumulator restarts, so a batch cannot also complete
     * here unless DECIMATE is 1 and then push only starts a new batch.
     * Time and position are both the pair's midpoint. */
    int32_t moved = (int32_t)((uint32_t)pos - (uint32_t)s->acc_pos);
    return barcode_adc_push(s,
        (uint16_t)((s->acc_sum + BARCODE_ADC_DECIMATE / 2u) / BARCODE_ADC_DECIMATE),
        s->acc_first + (now - s->acc_first) / 2u,
        (int32_t)((uint32_t)s->acc_pos + (uint32_t)(moved / 2)), s->acc_pos_ok) || ready;
}

/* The caller could not hand s->ready over: count it so the dashboard sees it. */
static inline void barcode_adc_lost(BarcodeAdcStream *s)
{
    s->dropped += s->ready.count;
    if (s->batch.count) s->batch.dropped = s->dropped;
}
#endif
