#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem2/encoder_decode.h"

int main(void)
{
    const unsigned forward[] = {0, 1, 3, 2, 0};
    int count = 0;
    for (unsigned turn = 0; turn < 10; ++turn)
        for (unsigned i = 1; i < 5; ++i)
            count += encoder_decode_step(forward[i - 1], forward[i]);
    assert(count == 40);
    for (unsigned turn = 0; turn < 10; ++turn)
        for (unsigned i = 4; i > 0; --i)
            count += encoder_decode_step(forward[i], forward[i - 1]);
    assert(count == 0);
    for (unsigned i = 0; i < 4; ++i) {
        assert(encoder_decode_step(i, i) == 0);
        assert(encoder_decode_step(i, i ^ 3u) == 0);
        for (unsigned j = 0; j < 4; ++j)
            assert(encoder_decode_step(i, j) == -encoder_decode_step(j, i));
    }
    /* Every previous state and possible pair of latched edge flags. */
    for (unsigned previous = 0; previous < 4; ++previous)
        for (unsigned a = 0; a < 4; ++a)
            for (unsigned b = 0; b < 4; ++b) {
                unsigned next = 99;
                unsigned causes = encoder_capture_phase(previous, a, b, &next);
                assert(next < 4);
                assert(!!(causes & ENCODER_CAPTURE_BOTH_A) == (a == 3));
                assert(!!(causes & ENCODER_CAPTURE_BOTH_B) == (b == 3));
                assert(!!(causes & ENCODER_CAPTURE_PHASE_JUMP) == ((previous ^ next) == 3));
                if (a == 1) assert(!(next & 2));
                if (a == 2) assert(next & 2);
                if (b == 1) assert(!(next & 1));
                if (b == 2) assert(next & 1);
                if (!a) assert((next & 2) == (previous & 2));
                if (!b) assert((next & 1) == (previous & 1));
            }
    puts("Quadrature decoder tests passed (x4, reverse, captured phases, ambiguous edge rejection).");
    return 0;
}
