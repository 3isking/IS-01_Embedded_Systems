#ifndef ENCODER_DECODE_H
#define ENCODER_DECODE_H

/* x4 quadrature: count every valid A/B transition. A two-bit jump means
 * a missed edge/noise; report it instead of inventing travel or direction. */
static inline int encoder_decode_step(unsigned previous, unsigned current)
{
    static const signed char delta[16] = {
         0,  1, -1,  0,
        -1,  0,  0,  1,
         1,  0,  0, -1,
         0, -1,  1,  0
    };
    return delta[((previous & 3u) << 2) | (current & 3u)];
}
/* Capture faults are bit flags; do not infer an order for coalesced edges. */
enum {
    ENCODER_CAPTURE_PHASE_JUMP = 1u,
    ENCODER_CAPTURE_BOTH_A = 2u,
    ENCODER_CAPTURE_BOTH_B = 4u
};

/* Each pin's captured edge pair is 0=none, 1=fall, 2=rise, 3=both.
 * Reconstruct the phase from the SAME latched flags which will be acknowledged,
 * not a later live GPIO read. An edge arriving after that snapshot stays pending
 * for the next ISR and must not advance this snapshot's phase early.
 * BOTH edges or a two-bit jump remain ambiguous and invalidate odometry. */
static inline unsigned encoder_capture_phase(unsigned previous, unsigned a_edges,
                                             unsigned b_edges, unsigned *current)
{
    unsigned next = previous & 3u;
    if (a_edges == 1u) next &= ~2u;
    else if (a_edges == 2u) next |= 2u;
    if (b_edges == 1u) next &= ~1u;
    else if (b_edges == 2u) next |= 1u;
    *current = next;
    return ((previous ^ next) == 3u ? ENCODER_CAPTURE_PHASE_JUMP : 0u) |
           (a_edges == 3u ? ENCODER_CAPTURE_BOTH_A : 0u) |
           (b_edges == 3u ? ENCODER_CAPTURE_BOTH_B : 0u);
}
#endif
