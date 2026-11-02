/* Host regression tests: compile the real driver against fake GPIO/kernel IO.
 * No hardware access; exercise us_measure() through its actual ISR.
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define SUBSYSTEM5_H /* replace only the target/kernel declarations */
#include "../../app_program/subsystem5/s5_config.h"
typedef uint32_t UW;
typedef unsigned int UINT;
typedef int ER;
typedef int ID;
typedef int INT;
typedef int BOOL;
typedef int TMO;
typedef void (*FP)(UINT);
typedef struct { UINT flgatr; } T_CFLG;
typedef struct { UINT intatr; FP inthdr; } T_DINT;
#define LOCAL static
#define EXPORT
#define IMPORT extern
#define TRUE 1
#define FALSE 0
static BOOL irq_masked;
#define DI(saved) do { (saved) = irq_masked; irq_masked = TRUE; } while (0)
#define EI(saved) do { irq_masked = (saved); } while (0)
#define E_OK 0
#define TA_TFIFO 0
#define TA_WSGL 0
#define TA_HLNG 0
#define TWF_ORW 1
#define TWF_CLR 2
#define TIMER_TIMERAWL 1
#define SIO_CPUID_ADDR 2
#define IO_BANK0_BASE 0x40014000U
#define GPIO_MODE_OUT 1
#define GPIO_MODE_IN 0
#define GPIO_PUE 1
#define GPIO_PDE 2
#define GPIO(n) (0x4001c000U + 4U * (n))

static UW clock_us, irq_status;
static UINT done;
static int echo_pin;
static ER tk_wai_flg(ID id, UINT bits, UINT mode, UINT *ptn, TMO timeout);
static UW in_w(UW addr)
{
    if (addr == TIMER_TIMERAWL) return clock_us++;
    if (addr == SIO_CPUID_ADDR) return 0;
    return irq_status;
}
static void out_w(UW addr, UW value)
{
    /* RP2040 raw edge register is write-one-to-clear. */
    if (addr == IO_BANK0_BASE + 0x0f0 + 4 * (S5_US_ECHO_PIN / 8))
        irq_status &= ~value;
}
static void gpio_set_pin(INT pin, INT mode) { (void)pin; (void)mode; }
static void gpio_set_val(INT pin, INT value)
{
    (void)pin;
    if (value) assert(irq_masked); /* trigger HIGH cannot be stretched by preemption */
}
static INT gpio_get_val(INT pin) { (void)pin; return echo_pin; }
static void clr_w(UW addr, UW mask) { (void)addr; (void)mask; }
static void set_w(UW addr, UW mask) { (void)addr; (void)mask; }
static ID tk_cre_flg(T_CFLG *flg) { (void)flg; return 1; }
static ER tk_def_int(INT irq, T_DINT *def) { (void)irq; (void)def; return E_OK; }
static void EnableInt(INT irq, INT pri) { (void)irq; (void)pri; }
static ER tk_set_flg(ID id, UINT bits) { (void)id; done |= bits; return E_OK; }
static ER tk_clr_flg(ID id, UINT mask) { (void)id; done &= mask; return E_OK; }

#include "../../app_program/gpio_irq.h"
ER app_gpio_irq_register(AppGpioHandler handler)
{
    T_DINT def = {TA_HLNG, (FP)handler};
    return tk_def_int(13, &def);
}
#define DRV_ENCODER_H /* hardware encoder tested separately */
static ER encoder_init(void) { return E_OK; }
#include "../../app_program/subsystem5/drv_ultrasonic.c"

enum Capture {
    VALID, COALESCED, FALL_FIRST, DOUBLE_RISE, ZERO_WIDTH,
    NO_RISE, NO_FALL, LATE_RISE, TOO_LONG, CLOSE_OBJECT, SUB_MINIMUM, WRAPPED
};
static enum Capture capture;

static void edge(UW bits, UW time_us)
{
    clock_us = time_us;
    irq_status |= bits;
    echo_isr(INTNO_IO_BANK0);
    assert(irq_status == 0);
}

static ER tk_wai_flg(ID id, UINT bits, UINT mode, UINT *ptn, TMO timeout)
{
    UW rise = clock_us + 100;
    (void)id; (void)bits; (void)mode;
    assert(timeout > 0);
    assert(!irq_masked); /* echo waits must not mask interrupts */
    assert(irq_status == 0); /* us_measure discarded stale latched edges */
    if (capture == NO_RISE) return -1;
    if (capture == COALESCED) {
        edge(ECHO_EDGES, rise);
    } else if (capture == FALL_FIRST) {
        edge(EDGE_LOW(S5_US_ECHO_PIN), rise);
    } else {
        if (capture == LATE_RISE) rise += S5_US_RISE_TIMEOUT_US;
        if (capture == WRAPPED) rise = UINT32_MAX - 500;
        edge(EDGE_HIGH(S5_US_ECHO_PIN), rise);
        if (capture == NO_FALL) return -1;
        if (capture == DOUBLE_RISE)
            edge(EDGE_HIGH(S5_US_ECHO_PIN), rise + 50);
        else
            edge(EDGE_LOW(S5_US_ECHO_PIN), rise +
                 (capture == ZERO_WIDTH ? 0 : capture == TOO_LONG ?
                  US_MAX_PULSE_US + 1 : capture == CLOSE_OBJECT ? 120 :
                  capture == SUB_MINIMUM ? 60 : 1000));
    }
    assert(done == EECHO_DONE);
    *ptn = done;
    done = 0;
    return E_OK;
}

static void check(enum Capture kind, ER expected)
{
    US_READING r = {0};
    clock_us = kind == WRAPPED ? UINT32_MAX - 1000 : 10000;
    capture = kind;
    /* A leftover IRQ/flag from a previous ping must not complete this one. */
    irq_status = ECHO_EDGES;
    done = EECHO_DONE;
    assert(us_measure(&r) == expected);
    if (expected == US_OK) {
        assert(r.pulse_us == (kind == CLOSE_OBJECT ? 120 : 1000));
        assert(r.dist_mm == (kind == CLOSE_OBJECT ? 21 : 172));
    } else if (kind == SUB_MINIMUM) {
        assert(r.pulse_us == 60 && r.dist_mm == 10);
    } else {
        assert(r.pulse_us == 0 && r.dist_mm == 0);
    }
}

int main(void)
{
    assert(S5_US_TRIG_PIN != S5_US_ECHO_PIN);
    /* Scanning may be enabled: servo must not share a motor PWM slice. */
    assert(!S5_USE_SCAN || (((S5_SERVO_PIN >> 1) & 7) != 4 &&
                            ((S5_SERVO_PIN >> 1) & 7) != 5));
    assert(us_init() == E_OK);
    edge(ECHO_EDGES, 100); /* unarmed stray edges do not signal completion */
    assert(done == 0);
    check(VALID, US_OK);
    check(COALESCED, US_ERR_GLITCH);
    check(FALL_FIRST, US_ERR_GLITCH);
    check(DOUBLE_RISE, US_ERR_GLITCH);
    check(ZERO_WIDTH, US_ERR_GLITCH);
    check(NO_RISE, US_ERR_NO_RISE);
    check(NO_FALL, US_ERR_NO_FALL);
    check(LATE_RISE, US_ERR_NO_RISE);
    check(TOO_LONG, US_ERR_NO_FALL);
    check(CLOSE_OBJECT, US_OK); /* real close objects are NOT filtered away */
    check(SUB_MINIMUM, US_ERR_GLITCH); /* below-spec pulse is BAD, not CLEAR */
    check(WRAPPED, US_OK);
    check(VALID, US_OK); /* recovery after all rejected captures */
    echo_pin = 1;
    assert(us_measure(NULL) == US_ERR_BUSY);
    assert(strstr(us_err_str(US_ERR_GLITCH), "ambiguous") != NULL);
    puts("Echo capture regression tests passed.");
    return 0;
}
