#ifndef FAULT_ACK_POLICY_H
#define FAULT_ACK_POLICY_H
#include <stdbool.h>
#include <stdint.h>

#define FAULT_ACK_RELEASE_MS 100u
#define FAULT_ACK_HOLD_MS 1000u

typedef struct {
    bool release_tracking, ready, holding, consumed;
    uint32_t release_since, hold_since;
} FaultAckButton;

/* Require a stable release AFTER entering an eligible fault stop. A press at
 * boot/during driving/at fault entry cannot acknowledge a future fault. */
static inline bool fault_ack_step(FaultAckButton *b, bool eligible,
                                  bool pressed, uint32_t now)
{
    if (!eligible) {
        *b = (FaultAckButton){0};
        return false;
    }
    if (b->consumed) return false;
    if (!pressed) {
        b->holding = false;
        if (!b->release_tracking) {
            b->release_tracking = true;
            b->release_since = now;
        }
        if (now - b->release_since >= FAULT_ACK_RELEASE_MS) b->ready = true;
        return false;
    }
    b->release_tracking = false;
    if (!b->ready) return false;
    if (!b->holding) {
        b->holding = true;
        b->hold_since = now;
    }
    if (now - b->hold_since < FAULT_ACK_HOLD_MS) return false;
    b->consumed = true;
    return true;
}
#endif
