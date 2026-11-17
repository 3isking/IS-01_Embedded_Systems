#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem3/barcode_capture.h"

static void advance(BarcodeCapture *c, bool black, uint32_t *now, uint32_t us)
{
    while (us) {
        uint32_t step = us > 2000 ? 2000 : us;
        us -= step;
        *now += step;
        barcode_capture_sample(c, us ? c->black : black, *now);
    }
}

int main(void)
{
    BarcodeCapture c = {0};
    BarcodeRunBatch batch;
    uint32_t now = UINT32_MAX - 10000;
    barcode_capture_sample(&c, false, now);
    advance(&c, true, &now, 24000);
    assert(!barcode_capture_peek(&c, &batch)); /* discard unknown first margin */
    advance(&c, false, &now, 60000);
    advance(&c, true, &now, 24000);
    assert(barcode_capture_peek(&c, &batch));
    assert(batch.count == 2 && batch.first == 0 && batch.black_bits == 1);
    assert(batch.width_us[0] == 60000 && batch.width_us[1] == 24000);
    assert(c.count == 2); /* peek is retryable, copies not pointers */
    BarcodeRunBatch again;
    assert(barcode_capture_peek(&c, &again) && again.first == batch.first);
    barcode_capture_consume(&c, batch.count);
    assert(!barcode_capture_peek(&c, &batch));

    for (unsigned i = 0; i < BARCODE_RUN_CAPACITY + 10; ++i)
        advance(&c, !c.black, &now, 2000 + i);
    assert(c.count == BARCODE_RUN_CAPACITY && c.dropped == 10);
    assert(barcode_capture_peek(&c, &batch));
    assert(batch.first == 12 && batch.count == BARCODE_BATCH_RUNS);
    assert(batch.width_us[0] == 2010);
    unsigned stream = c.stream;
    barcode_capture_sample(&c, c.black, now + BARCODE_SAMPLE_GAP_US + 1);
    now += BARCODE_SAMPLE_GAP_US + 1;
    assert(c.stream == stream + 1 && c.count == 0 && c.dropped == 394);
    advance(&c, !c.black, &now, 2000);
    assert(c.count == 0); /* don't fabricate run across sampling gap */
    advance(&c, !c.black, &now, 4000);
    assert(c.count == 1);
    barcode_capture_break(&c); /* ADC failure */
    assert(!c.initialized && c.count == 0);
    stream = c.stream;
    barcode_capture_break(&c);
    assert(c.stream == stream); /* repeated failures don't flood epochs */
    puts("Raw barcode capture passed (timings, colours, wrap, backpressure, overflow, gaps).");
}
