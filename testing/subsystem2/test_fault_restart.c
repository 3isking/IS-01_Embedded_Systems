/* Real GP21 restart module with fake GPIO/kernel/watchdog registers. */
#include <assert.h>
#include <stdbool.h>
#include <setjmp.h>
#include <stdio.h>
#include <tk/tkernel.h>
#define GPIO_MODE_IN 0u
#define GPIO_PDE 1u
#define GPIO_PUE 2u
#define GPIO(pin) (pin)
static UW clock_ms;
static unsigned level = 1, stop_calls, reset_writes;
static bool moving;
static UB stop_bits;
static jmp_buf rebooted;
static void gpio_set_pin(UINT pin, UINT mode) { assert(pin == 21 && mode == GPIO_MODE_IN); }
static void clr_w(UW pin, UW bits) { assert(pin == 21 && bits == GPIO_PDE); }
static void set_w(UW pin, UW bits) { assert(pin == 21 && bits == GPIO_PUE); }
static UINT gpio_get_val(UINT pin) { assert(pin == 21); return level; }
static void out_w(UW address, UW value)
{
    static const UW addresses[] = {0x4005b000u, 0x4005801cu, 0x40012008u, 0x4005a000u};
    static const UW values[] = {0x40000000u, 0, 0x0001fffcu, 0x80000000u};
    assert(!moving && stop_calls == 2 && reset_writes < 4);
    assert(address == addresses[reset_writes] && value == values[reset_writes]);
    if (++reset_writes == 4) longjmp(rebooted, 1);
}
INT tm_printf(const UB *fmt, ...) { (void)fmt; assert(!moving); return 0; }
UW robot_now_ms(void) { return clock_ms; }
void motor_stop(void) { moving = false; ++stop_calls; }
void robot_request_stop(UB cause) { stop_bits |= cause; }
UB robot_stop_latched(void) { return stop_bits; }
ER tk_dly_tsk(UW delay) { assert(!moving && delay == 100); clock_ms += delay; return E_OK; }
#include "../../app_program/subsystem2/fault_restart.c"

static void poll(bool eligible, unsigned gpio_level, UW now)
{
    level = gpio_level; clock_ms = now; fault_restart_poll(eligible);
    assert(reset_writes == 0);
}

int main(void)
{
    fault_restart_init();
    poll(false, 0, 0); poll(false, 0, 2000); /* driving: ignore held button */
    poll(true, 0, 2010); poll(true, 0, 4000); /* held at fault: still ignore */
    poll(true, 1, 4010); poll(true, 1, 4110); /* stable release arms */
    poll(true, 0, 4120); poll(true, 0, 4500);
    poll(true, 1, 4510); /* release cancels unfinished hold */
    poll(true, 0, 4520); poll(true, 0, 5519);
    moving = true; /* module must force stop before logs, delay, register writes */
    if (setjmp(rebooted) == 0) {
        level = 0; clock_ms = 5520; fault_restart_poll(true);
        assert(!"Expected watchdog trigger");
    }
    assert(!moving && reset_writes == 4 && (stop_bits & ROBOT_FAULT_SYSTEM));

    FaultAckButton b = {0};
    assert(!fault_ack_step(&b, true, false, UINT32_MAX - 150u));
    assert(!fault_ack_step(&b, true, false, UINT32_MAX - 50u));
    assert(!fault_ack_step(&b, true, true, UINT32_MAX - 20u));
    assert(!fault_ack_step(&b, true, true, 978));
    assert(fault_ack_step(&b, true, true, 979));
    assert(!fault_ack_step(&b, true, true, 2000)); /* one-shot */
    assert(!fault_ack_step(&b, false, false, 2010));
    assert(!b.ready && !b.consumed);
    puts("GP21 fault restart passed (fresh hold, ineligible/boot hold, cancellation, wrap, watchdog sequence).");
    return 0;
}
