#ifndef ENCODER_SNAPSHOT_RETRY_H
#define ENCODER_SNAPSHOT_RETRY_H
#include <stdbool.h>
#include <stdint.h>

#define ENCODER_SNAPSHOT_RETRY_MS 50u

typedef struct {
    bool waiting;
    uint32_t since_ms;
} EncoderSnapshotRetry;

typedef enum { ENCODER_SNAPSHOT_READY, ENCODER_SNAPSHOT_HOLD,
               ENCODER_SNAPSHOT_TIMEOUT } EncoderSnapshotAction;

/* This state survives motor-controller resets while PWM is held at zero.
 * Call only with busy=true for ENCODER_READ_SNAPSHOT_BUSY. Other invalid
 * statuses must still go through the permanent encoder-fault path. */
static inline EncoderSnapshotAction encoder_snapshot_retry(
    EncoderSnapshotRetry *s, bool busy, uint32_t now)
{
    if (!busy) {
        s->waiting = false;
        return ENCODER_SNAPSHOT_READY;
    }
    if (!s->waiting) {
        s->waiting = true;
        s->since_ms = now;
    }
    return now - s->since_ms >= ENCODER_SNAPSHOT_RETRY_MS ?
        ENCODER_SNAPSHOT_TIMEOUT : ENCODER_SNAPSHOT_HOLD;
}
#endif
