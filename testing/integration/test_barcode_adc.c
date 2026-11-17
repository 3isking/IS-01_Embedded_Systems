#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem3/barcode_adc.h"

static BarcodeAdcStream s;
static BarcodeAdcBatch last;
static unsigned handed;
static bool fail_handover;
static int32_t pos = INT32_MAX - 300; /* encoder sum wraps inside the first batch */
static bool pos_ok = true;

static void feed(uint16_t raw, uint32_t now)
{
    if (!barcode_adc_sample(&s, raw, now, pos, pos_ok)) return;
    if (fail_handover) {
        barcode_adc_lost(&s);
    } else {
        last = s.ready;
        ++handed;
    }
}

/* One averaged sample: two line-task samples 2 ms apart, moving `step` each. */
static void pair_moving(uint16_t a, uint16_t b, uint32_t *now, int32_t step)
{
    feed(a, *now);
    *now += 2000u;
    pos = (int32_t)((uint32_t)pos + (uint32_t)step);
    feed(b, *now);
    *now += 2000u;
    pos = (int32_t)((uint32_t)pos + (uint32_t)step);
}
static void pair(uint16_t a, uint16_t b, uint32_t *now) { pair_moving(a, b, now, 3); }

int main(void)
{
    assert(BARCODE_ADC_DECIMATE == 2u);
    barcode_adc_init(&s, 210, 3300);
    uint32_t now = UINT32_MAX - 100000u; /* timer wraps inside the first batch */
    uint32_t start = now;
    int32_t pos_start = pos;
    for (unsigned k = 0; k < BARCODE_ADC_BATCH; ++k)
        pair((uint16_t)(1000u + 10u * k), (uint16_t)(1001u + 10u * k), &now);
    /* Averages round; stamps are pair midpoints; steps are 4 ms = 80 ticks.
     * Positions are pair midpoints too: 6 units per averaged sample. */
    assert(handed == 1 && last.count == BARCODE_ADC_BATCH);
    assert(last.first == 0 && last.stream == 0 && last.dropped == 0);
    assert(last.time_us == start + 1000u && last.white == 210 && last.black == 3300);
    assert(last.pos0 == (int32_t)((uint32_t)pos_start + 1u) && last.pos_ok);
    assert(last.dt[0] == 0 && last.dp[0] == 0);
    for (unsigned k = 0; k < BARCODE_ADC_BATCH; ++k) {
        assert(last.raw[k] == 1001u + 10u * k);
        if (k) assert(last.dt[k] == 4000u / BARCODE_ADC_TICK_US && last.dp[k] == 6);
    }
    assert(s.batch.count == 0 && s.next == BARCODE_ADC_BATCH);

    /* Out-of-range ADC bits are masked to 12 bits, never wrap the average. */
    pair(0xFFFF, 0xFFFF, &now);
    assert(s.batch.count == 1 && s.batch.raw[0] == 4095 && s.batch.first == BARCODE_ADC_BATCH);

    /* Standing still and reversing are signed steps in the same batch
     * (midpoints: +1 after the last pair, then +6, then +6-10). */
    pair_moving(900, 900, &now, 0);
    pair_moving(900, 900, &now, -20);
    assert(s.batch.count == 3 && s.batch.dp[1] == 5 && s.batch.dp[2] == -10);
    /* A jump beyond one signed byte starts a new batch of the same stream. */
    pos = (int32_t)((uint32_t)pos + 400u);
    pair(900, 900, &now);
    assert(handed == 2 && last.count == 3 && s.batch.count == 1 && s.batch.dp[0] == 0);
    assert(s.batch.stream == 0 && s.batch.first == BARCODE_ADC_BATCH + 3u);
    /* An untrustworthy encoder read marks the batch, never drops samples. */
    pos_ok = false;
    pair(900, 900, &now);
    pos_ok = true;
    pair(900, 900, &now);
    assert(s.batch.count == 3 && !s.batch.pos_ok);

    /* A 15 ms hiccup (< 20 ms gap rule) exceeds one byte of ticks: the batch
     * is closed and timing restarts in a new batch of the same stream. */
    unsigned first = s.batch.first + s.batch.count;
    now += 15000u;
    pair(500, 500, &now);
    assert(handed == 3 && last.count == 3 && last.stream == 0 && !last.pos_ok);
    assert(s.batch.count == 1 && s.batch.first == first && s.batch.stream == 0);
    assert(s.batch.time_us == now - 3000u && s.batch.pos_ok);

    /* A real gap ends the stream: the partial batch is still handed over. */
    now += 25000u;
    feed(600, now);
    assert(handed == 4 && last.count == 1 && last.first == first);
    assert(s.stream == 1 && s.batch.count == 0 && s.acc_count == 1);
    now += 2000u;
    feed(602, now);
    now += 2000u;
    assert(s.batch.count == 1 && s.batch.stream == 1 && s.batch.first == first + 1u);
    assert(s.batch.raw[0] == 601);

    /* ADC failure: flush once, one new stream however many failures follow. */
    assert(barcode_adc_break(&s));
    last = s.ready;
    assert(last.count == 1 && last.stream == 1 && s.stream == 2);
    assert(!barcode_adc_break(&s) && !barcode_adc_break(&s) && s.stream == 2);

    /* A full handover queue drops the batch, counted in later batches. */
    fail_handover = true;
    for (unsigned k = 0; k < BARCODE_ADC_BATCH; ++k) pair(700, 700, &now);
    assert(s.dropped == BARCODE_ADC_BATCH);
    fail_handover = false;
    unsigned before = handed;
    for (unsigned k = 0; k < BARCODE_ADC_BATCH; ++k) pair(800, 800, &now);
    assert(handed == before + 1 && last.dropped == BARCODE_ADC_BATCH);
    assert(last.first == first + 2u + BARCODE_ADC_BATCH && last.stream == 2);
    puts("Raw ADC stream passed (averaging, timing, position, wrap, splits, gaps, failures, drops).");
    return 0;
}
