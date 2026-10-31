#ifndef TELEMETRY_LOG_BUFFER_H
#define TELEMETRY_LOG_BUFFER_H

/* Caller serializes access. No heap, RTOS, formatting or network calls. */
#define TELEM_LOG_CAPACITY 4096u
#define TELEM_LOG_CHUNK 256u

typedef struct {
    char data[TELEM_LOG_CAPACITY];
    unsigned head, tail, used, dropped;
} TelemLogBuffer;

static inline void telem_log_buffer_put(TelemLogBuffer *q, const char *s, unsigned n)
{
    unsigned available = TELEM_LOG_CAPACITY - q->used;
    unsigned accepted = n < available ? n : available;
    q->dropped += n - accepted;
    for (unsigned i = 0; i < accepted; ++i) {
        q->data[q->head] = s[i];
        q->head = (q->head + 1u) % TELEM_LOG_CAPACITY;
    }
    q->used += accepted;
}

static inline unsigned telem_log_buffer_peek(const TelemLogBuffer *q, char *out, unsigned max)
{
    unsigned n = q->used < max ? q->used : max;
    for (unsigned i = 0; i < n; ++i)
        out[i] = q->data[(q->tail + i) % TELEM_LOG_CAPACITY];
    return n;
}

static inline void telem_log_buffer_consume(TelemLogBuffer *q, unsigned n)
{
    if (n > q->used) n = q->used;
    q->tail = (q->tail + n) % TELEM_LOG_CAPACITY;
    q->used -= n;
}
#endif
