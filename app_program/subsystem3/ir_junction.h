#ifndef IR_JUNCTION_H
#define IR_JUNCTION_H
#include "../robot_config.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t hit[2], match;
    uint8_t seen;
    bool matched;
} IrJunction;

/* Capture at IR sample rate, not motor tick rate. Two distinct sensors must
 * see black within the skew window. Keep short matches visible to the motor
 * owner without replacing the instantaneous steering error or sensor state. */
static inline bool ir_junction_sample(IrJunction *ir, uint32_t now, uint8_t mask, bool valid)
{
    if (!valid) {
        *ir = (IrJunction){0};
        return false;
    }
    for (unsigned i = 0; i < 2; ++i) {
        unsigned bit = 1u << i;
        if (mask & bit) {
            ir->seen |= bit;
            ir->hit[i] = now;
        } else if (now - ir->hit[i] > ROBOT_IR_JUNCTION_SKEW_MS) {
            ir->seen &= ~bit;
        }
    }
    if (mask && ir->seen == 3) {
        ir->match = now;
        ir->matched = true;
    }
    if (now - ir->match >= ROBOT_IR_JUNCTION_HOLD_MS) ir->matched = false;
    return ir->matched;
}
#endif
