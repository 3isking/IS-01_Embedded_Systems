#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem2/encoder_snapshot_retry.h"

int main(void)
{
    EncoderSnapshotRetry s = {0};
    assert(encoder_snapshot_retry(&s, false, 0) == ENCODER_SNAPSHOT_READY);
    assert(encoder_snapshot_retry(&s, true, 100) == ENCODER_SNAPSHOT_HOLD);
    assert(encoder_snapshot_retry(&s, true, 149) == ENCODER_SNAPSHOT_HOLD);
    assert(encoder_snapshot_retry(&s, false, 150) == ENCODER_SNAPSHOT_READY);
    assert(!s.waiting);
    assert(encoder_snapshot_retry(&s, true, 200) == ENCODER_SNAPSHOT_HOLD);
    assert(encoder_snapshot_retry(&s, true, 250) == ENCODER_SNAPSHOT_TIMEOUT);
    assert(encoder_snapshot_retry(&s, true, 260) == ENCODER_SNAPSHOT_TIMEOUT);
    assert(encoder_snapshot_retry(&s, false, 270) == ENCODER_SNAPSHOT_READY);
    assert(encoder_snapshot_retry(&s, true, UINT32_MAX - 20u) == ENCODER_SNAPSHOT_HOLD);
    assert(encoder_snapshot_retry(&s, true, 28) == ENCODER_SNAPSHOT_HOLD);
    assert(encoder_snapshot_retry(&s, true, 29) == ENCODER_SNAPSHOT_TIMEOUT);
    puts("Encoder snapshot retry passed (recovery, timeout, reset, clock wrap).");
    return 0;
}
