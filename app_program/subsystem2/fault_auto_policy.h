#ifndef FAULT_AUTO_POLICY_H
#define FAULT_AUTO_POLICY_H
#include <stdbool.h>
#include <stdint.h>

/* Automatic fault recovery policy (pure logic, host-tested).
 *
 * The consecutive automatic-restart count survives the watchdog reboot in
 * RP2040 WATCHDOG_SCRATCH0 (scratch4-7 belong to the bootrom/SDK). Scratch
 * registers persist through a watchdog reset but are cleared at power-on, so
 * the magic tag distinguishes "our count" from a cold boot or stale data. */
#define FAULT_AUTO_MAGIC 0xfa170000u
#define FAULT_AUTO_MAGIC_MASK 0xffff0000u

static inline unsigned fault_auto_decode(uint32_t scratch)
{
    return (scratch & FAULT_AUTO_MAGIC_MASK) == FAULT_AUTO_MAGIC
           ? (unsigned)(scratch & 0xffffu) : 0u;
}

static inline uint32_t fault_auto_encode(unsigned attempts)
{
    return FAULT_AUTO_MAGIC | (attempts & 0xffffu);
}

typedef struct {
    bool waiting;
    uint32_t since;      /* start of the current continuous permanent stop */
    uint32_t healthy_ms; /* commanded-motion time accumulated this boot */
} FaultAutoRecovery;

/* True once a permanent (non-sensor) fault stop has persisted continuously
 * for delay_ms. Any interruption restarts the wait. Wrap-safe. */
static inline bool fault_auto_due(FaultAutoRecovery *r, bool eligible,
                                  uint32_t now, uint32_t delay_ms)
{
    if (!eligible) {
        r->waiting = false;
        return false;
    }
    if (!r->waiting) {
        r->waiting = true;
        r->since = now;
        return false;
    }
    return now - r->since >= delay_ms;
}

/* Accumulates fault-free driving time. Returns true exactly once, when the
 * total first reaches clear_ms: the restart count may then be forgotten. */
static inline bool fault_auto_healthy(FaultAutoRecovery *r, bool moving,
                                      uint32_t step_ms, uint32_t clear_ms)
{
    if (!moving || r->healthy_ms >= clear_ms) return false;
    r->healthy_ms += step_ms;
    return r->healthy_ms >= clear_ms;
}
#endif
