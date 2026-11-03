#ifndef ROBOT_RUNTIME_STATS_H
#define ROBOT_RUNTIME_STATS_H
#include <stdint.h>

/* One writer per record. Aligned 32-bit counters need no cross-core lock.
 * Readers get diagnostic (not transactional) samples; never control inputs.
 * Hardware timestamps include preemption, exposing interference, not just CPU.
 * Unsigned subtraction supports the hardware timer's ~71 minute wrap. */
typedef struct {
    uint32_t last_us, gap_max_us, work_max_us, samples, late;
} RuntimeTiming;
extern volatile RuntimeTiming runtime_line, runtime_motor, runtime_terrain;
extern volatile RuntimeTiming runtime_telem, runtime_publish;
static inline void runtime_begin(volatile RuntimeTiming *s, uint32_t now,
                                 uint32_t period_us)
{
    if (s->samples) {
        uint32_t gap = now - s->last_us;
        if (gap > s->gap_max_us) s->gap_max_us = gap;
        if (period_us && gap > period_us + 1000u) ++s->late;
    }
    s->last_us = now;
    ++s->samples;
}
static inline void runtime_end(volatile RuntimeTiming *s, uint32_t start, uint32_t now)
{
    uint32_t elapsed = now - start;
    if (elapsed > s->work_max_us) s->work_max_us = elapsed;
}
#endif
