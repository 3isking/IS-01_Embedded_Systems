#ifndef BARCODE_CAPTURE_H
#define BARCODE_CAPTURE_H
#include <stdbool.h>
#include <stdint.h>

/* Acquisition only: completed black/white durations, never width classes or
 * characters. Single task owns this ring. Telemetry copies batches, no locks. */
#define BARCODE_RUN_CAPACITY 384u
#define BARCODE_BATCH_RUNS 12u
#define BARCODE_SAMPLE_GAP_US 20000u
#define BARCODE_FLUSH_US 200000u

typedef struct {
    uint32_t stream, first, dropped, time_us;
    uint32_t width_us[BARCODE_BATCH_RUNS];
    uint16_t black_bits;
    uint8_t count;
} BarcodeRunBatch;

typedef struct {
    uint32_t widths[BARCODE_RUN_CAPACITY];
    uint8_t blacks[BARCODE_RUN_CAPACITY];
    uint32_t changed, sampled, stream, next, dropped;
    uint16_t head, count;
    bool initialized, black, have_edge;
} BarcodeCapture;

/* Preserve sequence/drop counters across discontinuities. A new stream must
 * never join two runs across an ADC failure or a scheduling gap. */
static inline void barcode_capture_break(BarcodeCapture *c)
{
    if (!c->initialized && !c->count) return;
    c->dropped += c->count;
    c->head = c->count = 0;
    c->initialized = c->have_edge = false;
    ++c->stream;
}

static inline void barcode_capture_sample(BarcodeCapture *c, bool black, uint32_t now)
{
    if (c->initialized && now - c->sampled > BARCODE_SAMPLE_GAP_US)
        barcode_capture_break(c);
    c->sampled = now;
    if (!c->initialized) {
        c->initialized = true;
        c->changed = now;
        c->black = black;
        return; /* first run has an unknown leading edge; never report it */
    }
    if (black == c->black) return;
    if (!c->have_edge) {
        c->have_edge = true;
        c->changed = now;
        c->black = black;
        return;
    }
    if (c->count == BARCODE_RUN_CAPACITY) {
        c->head = (uint16_t)((c->head + 1u) % BARCODE_RUN_CAPACITY);
        --c->count;
        ++c->dropped;
    }
    unsigned slot = (c->head + c->count) % BARCODE_RUN_CAPACITY;
    c->widths[slot] = now - c->changed; /* unsigned subtraction handles timer wrap */
    c->blacks[slot] = c->black;
    ++c->count;
    ++c->next;
    c->changed = now;
    c->black = black;
}

static inline bool barcode_capture_peek(const BarcodeCapture *c, BarcodeRunBatch *b)
{
    if (!c->count) return false;
    *b = (BarcodeRunBatch){.stream = c->stream, .first = c->next - c->count,
        .dropped = c->dropped, .time_us = c->sampled};
    b->count = c->count < BARCODE_BATCH_RUNS ? (uint8_t)c->count : BARCODE_BATCH_RUNS;
    for (unsigned i = 0; i < b->count; ++i) {
        unsigned slot = (c->head + i) % BARCODE_RUN_CAPACITY;
        b->width_us[i] = c->widths[slot];
        if (c->blacks[slot]) b->black_bits |= (uint16_t)(1u << i);
    }
    return true;
}

static inline void barcode_capture_consume(BarcodeCapture *c, unsigned count)
{
    if (count > c->count) count = c->count;
    c->head = (uint16_t)((c->head + count) % BARCODE_RUN_CAPACITY);
    c->count = (uint16_t)(c->count - count);
}
#endif
