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
#endif
