#include "app.h"
#include "gpio_irq.h"

#define GPIO_IRQ 13u
static AppGpioHandler handlers[2];
static UINT handler_count;

static void gpio_dispatch(UINT intno)
{
    /* Echo first, encoders second. Two bounded handlers; no waits in ISR. */
    for (UINT i = 0; i < handler_count; ++i) handlers[i](intno);
}

ER app_gpio_irq_register(AppGpioHandler handler)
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
    handlers[handler_count++] = handler;
    EI(intsts);
    EnableInt(GPIO_IRQ, 2); /* all sources routed to physical core 0 */
    return E_OK;
}
