#include "drv_encoder.h"
#include "motor_config.h"
#include "encoder_decode.h"
#include "../gpio_irq.h"
#include "../subsystem5/s5_config.h"

#define RAW_IRQ(pin) (IO_BANK0_BASE + 0x0f0u + 4u * ((pin) / 8u))
#define CORE0_ENABLE(pin) (IO_BANK0_BASE + 0x100u + 4u * ((pin) / 8u))
#define EDGE_BITS(pin) (12u << (4u * ((pin) % 8u)))
#define LEFT_EDGES (EDGE_BITS(LEFT_ENCODER_A) | EDGE_BITS(LEFT_ENCODER_B))
#define RIGHT_EDGES (EDGE_BITS(RIGHT_ENCODER_A) | EDGE_BITS(RIGHT_ENCODER_B))
#define GPIO_INPUT_SNAPSHOT (SIO_BASE + 0x004u)
#ifndef BARRIER
#define BARRIER() __asm__ volatile ("dmb" ::: "memory")
#endif

_Static_assert(S5_SERVO_PIN != LEFT_ENCODER_A && S5_SERVO_PIN != LEFT_ENCODER_B &&
               S5_SERVO_PIN != RIGHT_ENCODER_A && S5_SERVO_PIN != RIGHT_ENCODER_B,
               "Servo signal conflicts with encoder pins");
_Static_assert((LEFT_ENCODER_FORWARD_SIGN == 1 || LEFT_ENCODER_FORWARD_SIGN == -1) &&
               (RIGHT_ENCODER_FORWARD_SIGN == 1 || RIGHT_ENCODER_FORWARD_SIGN == -1),
               "Encoder direction signs must be +/-1");

_Static_assert(ENCODER_GLITCH_DECAY_COUNTS > 0, "Glitch decay must be nonzero");

static volatile UW sequence, count[2], invalid[2], glitches[2];
static volatile BOOL ready;
static unsigned previous[2];
static unsigned glitch_debt[2], glitch_credit[2]; /* ISR-only leaky bucket */
static volatile EncoderCaptureFault first_fault[2];

static unsigned phase(UW input, unsigned a, unsigned b)
{
    return (((input >> a) & 1u) << 1) | ((input >> b) & 1u);
}

static void update(unsigned wheel, UW edges, unsigned a, unsigned b)
{
    unsigned current;
    unsigned causes = encoder_capture_phase(previous[wheel],
        (edges >> (4u * (a % 8u) + 2u)) & 3u,
        (edges >> (4u * (b % 8u) + 2u)) & 3u, &current);
    if (causes) {
        if (!glitches[wheel]) {
            int forward = wheel ? RIGHT_ENCODER_FORWARD_SIGN : LEFT_ENCODER_FORWARD_SIGN;
            first_fault[wheel] = (EncoderCaptureFault){
                .timestamp_us = in_w(TIMER_TIMERAWL), .edge_bits = edges,
                .count_before = (W)(forward == 1 ? count[wheel] : 0u - count[wheel]),
                .previous_phase = previous[wheel], .captured_phase = current,
                .causes = causes};
        }
        ++glitches[wheel];
        /* Once latched, stay invalid: every later glitch is counted too. */
        /* "+ 1u >" (not ">=") keeps LIMIT 0 free of -Wtype-limits. */
        if (invalid[wheel] || glitch_debt[wheel] + 1u > ENCODER_GLITCH_LIMIT)
            ++invalid[wheel];
        else
            ++glitch_debt[wheel];
    } else {
        int step = encoder_decode_step(previous[wheel], current);
        count[wheel] += (UW)step;
        if (step && glitch_debt[wheel] &&
            ++glitch_credit[wheel] >= ENCODER_GLITCH_DECAY_COUNTS) {
            glitch_credit[wheel] = 0;
            --glitch_debt[wheel];
        }
    }
    previous[wheel] = current;
}

static void encoder_isr(UINT intno)
{
    UW left = in_w(RAW_IRQ(LEFT_ENCODER_A)) & LEFT_EDGES;
    UW right = in_w(RAW_IRQ(RIGHT_ENCODER_A)) & RIGHT_EDGES;
    (void)intno;
    if (!(left | right)) return;
    out_w(RAW_IRQ(LEFT_ENCODER_A), left);
    out_w(RAW_IRQ(RIGHT_ENCODER_A), right);
    ++sequence;
    BARRIER();
    if (left) update(0, left, LEFT_ENCODER_A, LEFT_ENCODER_B);
    if (right) update(1, right, RIGHT_ENCODER_A, RIGHT_ENCODER_B);
    BARRIER();
    ++sequence;
}

ER encoder_init(void)
{
    const unsigned pins[] = {LEFT_ENCODER_A, LEFT_ENCODER_B,
                             RIGHT_ENCODER_A, RIGHT_ENCODER_B};
    if (in_w(SIO_CPUID_ADDR) != 0) return E_CTX;
    if (ready) return E_OK;
    for (unsigned i = 0; i < 4; ++i) {
        gpio_set_pin(pins[i], GPIO_MODE_IN);
        clr_w(GPIO(pins[i]), GPIO_PDE);
        set_w(GPIO(pins[i]), GPIO_PUE);
    }
    out_w(CORE0_ENABLE(LEFT_ENCODER_A) + 0x3000u, LEFT_EDGES);
    out_w(CORE0_ENABLE(RIGHT_ENCODER_A) + 0x3000u, RIGHT_EDGES);
    ER er = app_gpio_irq_register_capture(encoder_isr);
    if (er < E_OK) return er;
    UINT intsts;
    DI(intsts);
    out_w(RAW_IRQ(LEFT_ENCODER_A), LEFT_EDGES);
    out_w(RAW_IRQ(RIGHT_ENCODER_A), RIGHT_EDGES);
    UW input = in_w(GPIO_INPUT_SNAPSHOT);
    previous[0] = phase(input, LEFT_ENCODER_A, LEFT_ENCODER_B);
    previous[1] = phase(input, RIGHT_ENCODER_A, RIGHT_ENCODER_B);
    ready = TRUE;
    BARRIER();
    out_w(CORE0_ENABLE(LEFT_ENCODER_A) + 0x2000u, LEFT_EDGES);
    out_w(CORE0_ENABLE(RIGHT_ENCODER_A) + 0x2000u, RIGHT_EDGES);
    EI(intsts);
    return E_OK;
}

void encoder_read(EncoderReading *out)
{
    UW first, last, left, right, bad_left, bad_right, glitch_left, glitch_right;
    if (!out) return;
    *out = (EncoderReading){0};
    if (!ready) return;
    out->read_status = ENCODER_READ_SNAPSHOT_BUSY;
    /* Bounded seqlock read: never stall motor control under interrupt load. */
    for (unsigned attempt = 0; attempt < 8; ++attempt) {
        first = sequence;
        BARRIER();
        if (first & 1u) continue;
        left = count[0]; right = count[1];
        bad_left = invalid[0]; bad_right = invalid[1];
        glitch_left = glitches[0]; glitch_right = glitches[1];
        BARRIER();
        last = sequence;
        if (first != last) continue;
        out->left_count = (W)(LEFT_ENCODER_FORWARD_SIGN == 1 ? left : 0u - left);
        out->right_count = (W)(RIGHT_ENCODER_FORWARD_SIGN == 1 ? right : 0u - right);
        out->left_invalid = bad_left; out->right_invalid = bad_right;
        out->left_glitches = glitch_left; out->right_glitches = glitch_right;
        out->valid = !(bad_left | bad_right);
        out->read_status = out->valid ? ENCODER_READ_OK : ENCODER_READ_CAPTURE_INVALID;
        return;
    }
}

BOOL encoder_capture_fault(unsigned wheel, EncoderCaptureFault *out)
{
    if (wheel > 1u || !out || !ready) return FALSE;
    /* Rare fault path only: normal 100 Hz encoder snapshots copy no extra
     * diagnostic data and valid interrupts perform no timer reads. */
    for (unsigned attempt = 0; attempt < 8; ++attempt) {
        UW first = sequence;
        BARRIER();
        if (first & 1u) continue;
        EncoderCaptureFault record = first_fault[wheel];
        BARRIER();
        if (first != sequence) continue;
        if (!record.causes) return FALSE;
        *out = record;
        return TRUE;
    }
    return FALSE;
}
