/* Real shared GPIO dispatcher + encoder driver, fake RP2040 registers. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define APP_H
#define BARRIER() ((void)0)
typedef uint32_t UW;
typedef int32_t W;
typedef unsigned UINT;
typedef int ER;
typedef int BOOL;
typedef void (*FP)(UINT);
typedef struct { unsigned intatr; FP inthdr; } T_DINT;
#define TRUE 1
#define FALSE 0
#define E_OK 0
#define E_PAR (-1)
#define E_CTX (-2)
#define E_LIMIT (-3)
#define TA_HLNG 0
#define DI(x) do { (x) = 0; } while (0)
#define EI(x) ((void)(x))
#define SIO_BASE 0xd0000000u
#define SIO_CPUID_ADDR SIO_BASE
#define IO_BANK0_BASE 0x40014000u
#define GPIO(n) (0x4001c000u + 4u * (n))
#define GPIO_PDE 1u
#define GPIO_PUE 2u
#define GPIO_MODE_IN 0
#define TIMER_TIMERAWL 0x40054028u
#define NVIC_IPR(offset) (0xe000e400u + (offset))
static UW input, raw[4], enables[4], core, time_us = 12345;
static UW gpio_priority_word;
static FP registered;
static unsigned definitions, echo_calls;
static BOOL inject_edge_on_ack;
static UW in_w(UW address)
{
    if (address == SIO_CPUID_ADDR) return core;
    if (address == TIMER_TIMERAWL) return time_us;
    if (address == NVIC_IPR(12)) return gpio_priority_word;
    if (address == SIO_BASE + 4u) return input;
    if (address >= IO_BANK0_BASE + 0xf0u && address < IO_BANK0_BASE + 0x100u)
        return raw[(address - IO_BANK0_BASE - 0xf0u) / 4u];
    return 0;
}
static void out_w(UW address, UW value)
{
    if (address >= IO_BANK0_BASE + 0xf0u && address < IO_BANK0_BASE + 0x100u) {
        raw[(address - IO_BANK0_BASE - 0xf0u) / 4u] &= ~value;
        if (inject_edge_on_ack && address == IO_BANK0_BASE + 0xf0u) {
            /* A new A rising edge arrives AFTER the ISR read its pending
             * flags (B rising only), but BEFORE it reads live GPIO levels. */
            inject_edge_on_ack = FALSE;
            input |= 1u << 4;
            raw[0] |= 8u << (4u * 4u);
        }
    } else if (address >= IO_BANK0_BASE + 0x2100u && address < IO_BANK0_BASE + 0x2110u)
        enables[(address - IO_BANK0_BASE - 0x2100u) / 4u] |= value;
    else if (address >= IO_BANK0_BASE + 0x3100u && address < IO_BANK0_BASE + 0x3110u)
        enables[(address - IO_BANK0_BASE - 0x3100u) / 4u] &= ~value;
    else assert(!"Unexpected register write");
}
static ER tk_def_int(UINT irq, const T_DINT *def)
{
    assert(irq == 13);
    ++definitions; registered = def->inthdr; return E_OK;
}
static void EnableInt(UINT irq, UINT priority) {
    assert(irq == 13 && priority == 2);
    gpio_priority_word = priority << 14;
}
static void gpio_set_pin(unsigned pin, unsigned mode) { (void)pin; assert(mode == 0); }
static void clr_w(UW addr, UW bits) { (void)addr; (void)bits; }
static void set_w(UW addr, UW bits) { (void)addr; (void)bits; }
#include "../../app_program/gpio_irq.c"
#include "../../app_program/subsystem2/drv_encoder.c"
#include "../../app_program/subsystem2/encoder_odometry.h"

static void fake_echo(UINT irq)
{
    assert(irq == 13);
    if (raw[0] & EDGE_BITS(1)) { ++echo_calls; raw[0] &= ~EDGE_BITS(1); }
}
static void move(unsigned a, unsigned b, unsigned next)
{
    UW mask = (1u << a) | (1u << b), old = input;
    input = (input & ~mask) | ((next >> 1) << a) | ((next & 1u) << b);
    for (unsigned pin = a; pin <= b; ++pin) {
        if ((old ^ input) & (1u << pin))
            raw[pin / 8u] |= (1u << (4u * (pin % 8u) + ((input & (1u << pin)) ? 3u : 2u)));
    }
    /* A simultaneous Echo edge must survive encoder handling. */
    raw[0] |= EDGE_BITS(1);
    registered(13);
    assert(raw[0] == 0 && raw[2] == 0);
}
#ifndef ENCODER_HARNESS_ONLY
/* Strict-mode regression: built with -DENCODER_GLITCH_LIMIT=0 by test_robot.sh. */
_Static_assert(ENCODER_GLITCH_LIMIT == 0, "Build this test with -DENCODER_GLITCH_LIMIT=0");
int main(void)
{
    EncoderReading r;
    encoder_read(&r);
    assert(!r.valid && r.read_status == ENCODER_READ_NOT_READY);
    assert(app_gpio_irq_register(fake_echo) == E_OK);
    assert(encoder_init() == E_OK);
    assert(encoder_init() == E_OK);
    assert(definitions == 1 && handler_count == 2);
    assert(handlers[0] == encoder_isr && handlers[1] == fake_echo);
    assert(app_gpio_irq_priority() == 2);
    assert(app_gpio_irq_register_capture(encoder_isr) == E_OK);
    assert(handler_count == 2); /* idempotent registration does not duplicate capture */
    assert((enables[0] & LEFT_EDGES) == LEFT_EDGES);
    assert((enables[2] & RIGHT_EDGES) == RIGHT_EDGES);
    /* Force a writer-in-progress: bounded read must identify unavailable
     * counters rather than claiming a captured transition fault. */
    ++sequence;
    encoder_read(&r);
    assert(!r.valid && r.read_status == ENCODER_READ_SNAPSHOT_BUSY);
    assert(r.left_invalid == 0 && r.right_invalid == 0);
    ++sequence;
    /* Exercise normalised forward for the configured physical wiring signs. */
    const unsigned positive[] = {1, 3, 2, 0}, negative[] = {2, 3, 1, 0};
    const unsigned *left = LEFT_ENCODER_FORWARD_SIGN == 1 ? positive : negative;
    const unsigned *right = RIGHT_ENCODER_FORWARD_SIGN == 1 ? positive : negative;
    for (unsigned cycle = 0; cycle < 725; ++cycle)
        for (unsigned i = 0; i < 4; ++i) {
            move(4, 5, left[i]); move(16, 17, right[i]);
        }
    core = 1; /* coherent snapshot from motor-control core */
    encoder_read(&r);
    assert(r.valid && r.read_status == ENCODER_READ_OK);
    assert(r.left_count == 2900 && r.right_count == 2900);
    assert(encoder_centre_mm(r.left_count, r.right_count) == 197);
    assert(encoder_heading_mdeg(r.left_count, r.right_count) == 0);
    assert(encoder_centre_mm(-2900, -2900) == -197);
    assert(encoder_centre_mm(0, 0) == 0);
    int yaw = encoder_heading_mdeg(-1151, 1151);
    assert(yaw >= 89900 && yaw <= 90100);
    assert(encoder_centre_mm(-1151, 1151) == 0);
    assert(encoder_heading_mdeg(1151, -1151) == -yaw);
    assert(encoder_init() == E_CTX);
    core = 0;
    /* A pending-edge snapshot must not be paired with newer live GPIO levels.
     * Decode the captured B edge, then the still-pending A edge, exactly once. */
    input |= 1u << 5;
    raw[0] |= 8u << (4u * 5u);
    inject_edge_on_ack = TRUE;
    registered(13);
    encoder_read(&r);
    assert(r.valid && r.left_count == 2900 + LEFT_ENCODER_FORWARD_SIGN && r.left_invalid == 0);
    assert(raw[0] == (8u << (4u * 4u)));
    registered(13);
    encoder_read(&r);
    assert(r.valid && r.left_count == 2900 + 2 * LEFT_ENCODER_FORWARD_SIGN && raw[0] == 0);
    move(4, 5, 2);
    move(4, 5, 0);
    EncoderCaptureFault fault;
    assert(!encoder_capture_fault(0, &fault));
    assert(!encoder_capture_fault(1, &fault));
    assert(!encoder_capture_fault(2, &fault));
    assert(!encoder_capture_fault(0, NULL));
    move(4, 5, 3); /* genuinely coalesced two-bit jump still invalidates odometry */
    encoder_read(&r);
    assert(!r.valid && r.read_status == ENCODER_READ_CAPTURE_INVALID);
    assert(r.left_invalid == 1 && r.right_invalid == 0);
    assert(encoder_capture_fault(0, &fault));
    assert(fault.timestamp_us == 12345 && fault.previous_phase == 0 &&
           fault.captured_phase == 3 && fault.causes == ENCODER_CAPTURE_PHASE_JUMP &&
           fault.count_before == 2900 + 4 * LEFT_ENCODER_FORWARD_SIGN && fault.edge_bits == (LEFT_EDGES & 0x88888888u));
    /* Both polarities captured on A/B remain faults, not invented counts.
     * Preserve the FIRST capture even if subsequent noise changes the cause. */
    time_us += 10;
    raw[0] |= EDGE_BITS(LEFT_ENCODER_A);
    registered(13);
    assert(encoder_capture_fault(0, &fault) && fault.timestamp_us == 12345 &&
           fault.causes == ENCODER_CAPTURE_PHASE_JUMP);
    raw[2] |= EDGE_BITS(RIGHT_ENCODER_B);
    registered(13);
    assert(encoder_capture_fault(1, &fault) && fault.timestamp_us == 12355 &&
           fault.causes == ENCODER_CAPTURE_BOTH_B && fault.count_before == 2900);
    encoder_read(&r);
    assert(!r.valid && r.left_invalid == 2 && r.right_invalid == 1);
    assert(echo_calls == 5803 && definitions == 1);
    assert(r.left_glitches == 2 && r.right_glitches == 1);
    puts("Encoder integration passed (shared IRQ, x4, late-edge race, genuine faults, first-fault capture).");
    return 0;
}
#endif
