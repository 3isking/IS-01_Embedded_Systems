#include "app.h"
#include "gpio_irq.h"

#define GPIO_IRQ 13u
static AppGpioHandler handlers[2];
static UINT handler_count;

static void gpio_dispatch(UINT intno)
{
    /* Capture-only encoders first: Echo's tk_set_flg may wait on the SMP
     * kernel lock. Drain encoder edges before any such kernel operations. */
    for (UINT i = 0; i < handler_count; ++i) handlers[i](intno);
}

static ER register_handler(AppGpioHandler handler, BOOL capture_first)
{
    if (!handler || in_w(SIO_CPUID_ADDR) != 0) return E_PAR;
    for (UINT i = 0; i < handler_count; ++i)
        if (handlers[i] == handler) return E_OK;
    if (handler_count >= 2) return E_LIMIT;
    if (handler_count == 0) {
        T_DINT interrupt = {0};
        interrupt.intatr = TA_HLNG;
        interrupt.inthdr = (FP)gpio_dispatch;
        ER er = tk_def_int(GPIO_IRQ, &interrupt);
        if (er < E_OK) return er;
    }
    UINT intsts;
    DI(intsts);
    if (capture_first) {
        for (UINT i = handler_count; i > 0; --i) handlers[i] = handlers[i - 1];
        handlers[0] = handler;
    } else handlers[handler_count] = handler;
    ++handler_count;
    EI(intsts);
    EnableInt(GPIO_IRQ, 2); /* higher priority than USB (3), physical core 0 */
    return E_OK;
}

ER app_gpio_irq_register(AppGpioHandler handler)
{
    return register_handler(handler, FALSE);
}
ER app_gpio_irq_register_capture(AppGpioHandler handler)
{
    return register_handler(handler, TRUE);
}
UINT app_gpio_irq_priority(void)
{
    /* NVIC PPB registers require 32-bit reads too, not just word writes. */
    UW priorities = in_w(NVIC_IPR((GPIO_IRQ / 4u) * 4u));
    return (priorities >> ((GPIO_IRQ % 4u) * 8u + 6u)) & 3u;
}
