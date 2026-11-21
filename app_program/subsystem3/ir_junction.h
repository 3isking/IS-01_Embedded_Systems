#ifndef IR_JUNCTION_H
#define IR_JUNCTION_H
#include "../robot_config.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t last_both, match, edge_ms;
    uint8_t edge_mask;
    bool previous_both, matched;
} IrJunction;

/* Confirm at the fast IR rate: two consecutive both-black samples. Alternating
 * steering edges never qualify. Retain only a confirmed match for the motor. */
static inline bool ir_junction_sample(IrJunction *ir, uint32_t now, uint8_t mask, bool valid)
{
    if (!valid) {
        *ir = (IrJunction){0};
        return false;
    }
    /* Preserve a one-sided flash between motor ticks. Both-black and ADC
     * faults invalidate it; consumers check its age and manoeuvre phase. */
    if (mask == 1 || mask == 2) { ir->edge_mask = mask; ir->edge_ms = now; }
    else if (mask == 3) ir->edge_mask = 0;
    if (mask == 3) {
        if (ir->previous_both && now - ir->last_both <= ROBOT_MOTOR_PERIOD_MS) {
            ir->match = now;
            ir->matched = true;
        }
        ir->last_both = now;
    }
    ir->previous_both = mask == 3;
    if (now - ir->match >= ROBOT_IR_JUNCTION_HOLD_MS) ir->matched = false;
    return ir->matched;
}
#endif
