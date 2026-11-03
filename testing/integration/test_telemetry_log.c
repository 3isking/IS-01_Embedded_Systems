#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "subsystem1/telemetry_log_buffer.h"

int main(void)
{
    TelemLogBuffer q = {0};
    char out[TELEM_LOG_CHUNK];
    assert(telem_log_buffer_peek(&q, out, sizeof(out)) == 0);
    telem_log_buffer_put(&q, "boot\nNAV: ready\n", 16);
    assert(telem_log_buffer_peek(&q, out, sizeof(out)) == 16);
    assert(!memcmp(out, "boot\nNAV: ready\n", 16));
    /* Failed publish must leave the exact same data available for retry. */
    assert(telem_log_buffer_peek(&q, out, 5) == 5);
    assert(!memcmp(out, "boot\n", 5));
    telem_log_buffer_consume(&q, 5);
    assert(telem_log_buffer_peek(&q, out, sizeof(out)) == 11);
    telem_log_buffer_consume(&q, 11);
    for (unsigned i = 0; i < TELEM_LOG_CAPACITY + 100; ++i) {
        char c = (char)(i % 127);
        telem_log_buffer_put(&q, &c, 1);
    }
    assert(q.used == TELEM_LOG_CAPACITY && q.dropped == 100);
    for (unsigned i = 0; i < TELEM_LOG_CAPACITY; ++i) {
        assert(telem_log_buffer_peek(&q, out, 1) == 1);
        assert(out[0] == (char)(i % 127));
        telem_log_buffer_consume(&q, 1);
    }
    assert(q.used == 0);
    telem_log_buffer_put(&q, "again", 5);
    assert(telem_log_buffer_peek(&q, out, 5) == 5 && !memcmp(out, "again", 5));
    puts("Serial telemetry buffer tests passed (retry, overflow, wraparound).");
}
