/* Encoder glitch tolerance: real driver + shared dispatcher, fake registers.
 * Reuses the integration-test harness; built with the default budget. */
#define ENCODER_HARNESS_ONLY
#include "test_encoder_integration.c"

static void glitch_right_b(void)
{
    raw[2] |= EDGE_BITS(RIGHT_ENCODER_B); /* spike: rise AND fall latched */
    registered(13);
    assert(raw[2] == 0);
}

int main(void)
{
    EncoderReading r;
    EncoderCaptureFault fault;
    const unsigned positive[] = {1, 3, 2, 0}, negative[] = {2, 3, 1, 0};
    const unsigned *right = RIGHT_ENCODER_FORWARD_SIGN == 1 ? positive : negative;
    _Static_assert(ENCODER_GLITCH_LIMIT >= 2, "test expects a nonzero budget");

    assert(app_gpio_irq_register(fake_echo) == E_OK);
    assert(encoder_init() == E_OK);

    /* Isolated glitches up to the budget: counted, reported, still valid. */
    for (unsigned i = 0; i < ENCODER_GLITCH_LIMIT; ++i) glitch_right_b();
    encoder_read(&r);
    assert(r.valid && r.read_status == ENCODER_READ_OK);
    assert(r.right_glitches == ENCODER_GLITCH_LIMIT && r.right_invalid == 0);
    assert(r.left_glitches == 0 && r.left_invalid == 0);
    assert(r.right_count == 0); /* a glitch never invents travel */
    assert(encoder_capture_fault(1, &fault) && fault.causes == ENCODER_CAPTURE_BOTH_B);
    assert(!encoder_capture_fault(0, &fault));

    /* Valid travel decays the debt: one forgiven per DECAY_COUNTS. Counting
     * continues correctly after the glitches (decoder resynced). */
    unsigned steps = ENCODER_GLITCH_DECAY_COUNTS * ENCODER_GLITCH_LIMIT;
    for (unsigned i = 0; i < steps; ++i) move(16, 17, right[i % 4u]);
    encoder_read(&r);
    assert(r.valid && r.right_count == (W)steps);

    /* Budget fully restored: another LIMIT glitches are tolerated ... */
    for (unsigned i = 0; i < ENCODER_GLITCH_LIMIT; ++i) glitch_right_b();
    encoder_read(&r);
    assert(r.valid && r.right_invalid == 0 && r.right_glitches == 2 * ENCODER_GLITCH_LIMIT);

    /* ... but a burst beyond the budget latches invalid (fault stop). */
    glitch_right_b();
    encoder_read(&r);
    assert(!r.valid && r.read_status == ENCODER_READ_CAPTURE_INVALID);
    assert(r.right_invalid == 1 && r.left_invalid == 0);

    /* Latched is permanent: travel does not clear it, later glitches add up. */
    for (unsigned i = 0; i < 4u * ENCODER_GLITCH_DECAY_COUNTS; ++i)
        move(16, 17, right[(steps + i) % 4u]);
    glitch_right_b();
    encoder_read(&r);
    assert(!r.valid && r.right_invalid == 2);

    /* The other wheel keeps its own independent budget. */
    raw[0] |= EDGE_BITS(LEFT_ENCODER_A);
    registered(13);
    encoder_read(&r);
    assert(r.left_glitches == 1 && r.left_invalid == 0);

    puts("Encoder glitch filter passed (budget, decay, latch, per-wheel isolation).");
    return 0;
}
