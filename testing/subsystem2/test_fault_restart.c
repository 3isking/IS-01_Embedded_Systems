/* Real fault restart module (GP21 + automatic recovery) with fake GPIO,
 * kernel, watchdog scratch and reset registers. Built with
 * ROBOT_AUTO_RECOVERY_ENABLE=0 and =1. */
#include <assert.h>
#include <stdbool.h>
#include <setjmp.h>
#include <stdio.h>
#include <tk/tkernel.h>
#define GPIO_MODE_IN 0u
#define GPIO_PDE 1u
#define GPIO_PUE 2u
#define GPIO(pin) (pin)
#define SCRATCH0 0x4005800cu
static UW clock_ms, scratch0;
static unsigned level = 1, stop_calls, reset_writes, scratch_writes, prints;
static bool moving;
static UB stop_bits;
static jmp_buf rebooted;
static void gpio_set_pin(UINT pin, UINT mode) { assert(pin == 21 && mode == GPIO_MODE_IN); }
static void clr_w(UW pin, UW bits) { assert(pin == 21 && bits == GPIO_PDE); }
static void set_w(UW pin, UW bits) { assert(pin == 21 && bits == GPIO_PUE); }
static UINT gpio_get_val(UINT pin) { assert(pin == 21); return level; }
UW in_w(UW address) { assert(address == SCRATCH0); return scratch0; }
static void out_w(UW address, UW value)
{
    if (address == SCRATCH0) { scratch0 = value; ++scratch_writes; return; }
    static const UW addresses[] = {0x4005b000u, 0x4005801cu, 0x40012008u, 0x4005a000u};
    static const UW values[] = {0x40000000u, 0, 0x0001fffcu, 0x80000000u};
    assert(!moving && stop_calls == 2 && reset_writes < 4);
    assert(address == addresses[reset_writes] && value == values[reset_writes]);
    if (++reset_writes == 4) longjmp(rebooted, 1);
}
INT tm_printf(const UB *fmt, ...) { (void)fmt; ++prints; return 0; }
UW robot_now_ms(void) { return clock_ms; }
void motor_stop(void) { moving = false; ++stop_calls; }
void robot_request_stop(UB cause) { stop_bits |= cause; }
UB robot_stop_latched(void) { return stop_bits; }
ER tk_dly_tsk(UW delay) { assert(!moving && delay == 100); clock_ms += delay; return E_OK; }
#include "../../app_program/subsystem2/fault_restart.c"

static void boot(UW scratch, UB stop)
{
    scratch0 = scratch; stop_bits = stop; level = 1;
    stop_calls = reset_writes = scratch_writes = 0;
    fault_restart_init();
}

/* One motor-task cycle that must NOT reboot. */
static void poll(bool fault_stopped, bool driving, unsigned gpio_level, UW now)
{
    level = gpio_level; clock_ms = now; moving = driving;
    fault_restart_poll(fault_stopped, driving);
    assert(reset_writes == 0);
}

/* One cycle expected to reboot; returns the count saved for the next boot. */
static unsigned poll_reboots(bool fault_stopped, unsigned gpio_level, UW now)
{
    moving = true; /* module must force stop before logs, delay, register writes */
    if (setjmp(rebooted) == 0) {
        level = gpio_level; clock_ms = now;
        fault_restart_poll(fault_stopped, false);
        assert(!"Expected watchdog trigger");
    }
    assert(!moving && reset_writes == 4 && (stop_bits & ROBOT_FAULT_SYSTEM));
    return fault_auto_decode(scratch0);
}

static void test_gp21(void)
{
    /* Sensor-only stop: automatic recovery never fires, so only GP21 matters. */
    boot(0, ROBOT_FAULT_LINE);
    poll(false, false, 0, 0); poll(false, false, 0, 2000); /* driving: ignore held button */
    poll(true, false, 0, 2010); poll(true, false, 0, 4000); /* held at fault: still ignore */
    poll(true, false, 1, 4010); poll(true, false, 1, 4110); /* stable release arms */
    poll(true, false, 0, 4120); poll(true, false, 0, 4500);
    poll(true, false, 1, 4510); /* release cancels unfinished hold */
    poll(true, false, 0, 4520); poll(true, false, 0, 5519);
    assert(poll_reboots(true, 0, 5520) == 0); /* manual ack: fresh budget */
}

static void test_auto_recovery(void)
{
    /* Permanent motor fault: reboot after DELAY of continuous stop. */
    boot(0, ROBOT_FAULT_MOTOR);
    poll(false, true, 1, 0);            /* driving */
    poll(true, false, 1, 100);          /* fault stop begins */
    poll(true, false, 1, 100 + ROBOT_AUTO_RECOVERY_DELAY_MS - 1);
    assert(poll_reboots(true, 1, 100 + ROBOT_AUTO_RECOVERY_DELAY_MS) == 1);

    /* An interrupted stop (e.g. scan) restarts the wait. */
    boot(fault_auto_encode(1), ROBOT_FAULT_MOTOR | ROBOT_FAULT_LINE);
    poll(true, false, 1, 0);
    poll(false, false, 1, ROBOT_AUTO_RECOVERY_DELAY_MS - 10);
    poll(true, false, 1, ROBOT_AUTO_RECOVERY_DELAY_MS);
    poll(true, false, 1, 2 * ROBOT_AUTO_RECOVERY_DELAY_MS - 1);
    assert(poll_reboots(true, 1, 2 * ROBOT_AUTO_RECOVERY_DELAY_MS) == 2);

    /* Sensor-only stops never auto-reboot: they self-recover. */
    boot(0, ROBOT_FAULT_LINE | ROBOT_FAULT_RANGE);
    for (UW t = 0; t <= 60000; t += 10) poll(true, false, 1, t);

    /* Budget exhausted: stay stopped forever, report once, GP21 still works. */
    boot(fault_auto_encode(ROBOT_AUTO_RECOVERY_MAX), ROBOT_FAULT_MOTOR);
    unsigned before = prints;
    for (UW t = 0; t <= 60000; t += 10) poll(true, false, 1, t);
    assert(prints == before + 1);
    poll(true, false, 0, 60010); poll(true, false, 0, 61009);
    assert(poll_reboots(true, 0, 61010) == 0);

    /* Fault-free driving clears the budget exactly once; stops don't count. */
    boot(fault_auto_encode(2), 0);
    UW t = 0;
    for (unsigned i = 0; i < ROBOT_AUTO_RECOVERY_CLEAR_MS / ROBOT_MOTOR_PERIOD_MS - 1; ++i) {
        poll(false, true, 1, t += 10);
        if (i % 50 == 0) poll(false, false, 1, t += 10); /* line waits */
    }
    assert(scratch_writes == 0 && fault_auto_decode(scratch0) == 2);
    poll(false, true, 1, t += 10);
    assert(scratch_writes == 1 && scratch0 == fault_auto_encode(0));
    poll(false, true, 1, t += 10);
    assert(scratch_writes == 1);
    /* A later fault gets the full budget again. */
    stop_bits = ROBOT_FAULT_MOTOR;
    poll(true, false, 1, t += 10);
    assert(poll_reboots(true, 1, t + ROBOT_AUTO_RECOVERY_DELAY_MS) == 1);
}

static void test_auto_disabled(void)
{
    boot(0, ROBOT_FAULT_MOTOR);
    for (UW t = 0; t <= 60000; t += 10) poll(true, false, 1, t);
    boot(fault_auto_encode(2), 0);
    for (UW t = 0; t <= 2 * ROBOT_AUTO_RECOVERY_CLEAR_MS; t += 10) poll(false, true, 1, t);
    assert(scratch_writes == 0);
}

int main(void)
{
    test_gp21();
    if (ROBOT_AUTO_RECOVERY_ENABLE) test_auto_recovery();
    else test_auto_disabled();

    /* Scratch decoding: cold boot / foreign values mean zero attempts. */
    assert(fault_auto_decode(0) == 0 && fault_auto_decode(0xdeadbeefu) == 0);
    assert(fault_auto_decode(fault_auto_encode(3)) == 3);
    FaultAutoRecovery r = {0};
    assert(!fault_auto_due(&r, true, UINT32_MAX - 5u, 100));
    assert(!fault_auto_due(&r, true, 93, 100));
    assert(fault_auto_due(&r, true, 94, 100)); /* wrap-safe */

    FaultAckButton b = {0};
    assert(!fault_ack_step(&b, true, false, UINT32_MAX - 150u));
    assert(!fault_ack_step(&b, true, false, UINT32_MAX - 50u));
    assert(!fault_ack_step(&b, true, true, UINT32_MAX - 20u));
    assert(!fault_ack_step(&b, true, true, 978));
    assert(fault_ack_step(&b, true, true, 979));
    assert(!fault_ack_step(&b, true, true, 2000)); /* one-shot */
    assert(!fault_ack_step(&b, false, false, 2010));
    assert(!b.ready && !b.consumed);
    printf("Fault restart passed (auto=%d: GP21 hold, permanent-only auto reboot, budget, clear, exhaustion, wrap).\n",
           ROBOT_AUTO_RECOVERY_ENABLE);
    return 0;
}
