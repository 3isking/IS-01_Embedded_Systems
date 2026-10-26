#if defined(_PICO_RP2040_)

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "hardware/irq.h"
#include "../app.h"

#define RP2040_IRQ_COUNT 32u
#define NVIC_ISER0 (*(volatile uint32_t *)0xe000e100u)
#define NVIC_ICER0 (*(volatile uint32_t *)0xe000e180u)

static irq_handler_t exclusive_handlers[RP2040_IRQ_COUNT];
static volatile ER irq_registration_error = E_OK;

ER rp2040_irq_last_error(void)
{
	return irq_registration_error;
}

static void rp2040_irq_dispatch(UINT intno)
{
	if (intno < RP2040_IRQ_COUNT && exclusive_handlers[intno] != NULL) {
		exclusive_handlers[intno]();
	}
}

void irq_set_exclusive_handler(uint num, irq_handler_t handler)
{
	T_DINT dint = {0};
	ER er;

	if (num >= RP2040_IRQ_COUNT || handler == NULL) {
		irq_registration_error = E_PAR;
		tm_printf((UB *)"ERROR irq_set_exclusive_handler: invalid IRQ %u\n", num);
		return;
	}

	exclusive_handlers[num] = handler;
	dint.intatr = TA_HLNG;
	dint.inthdr = (FP)rp2040_irq_dispatch;
	er = tk_def_int(num, &dint);
	irq_registration_error = er;
	if (er < E_OK) {
		exclusive_handlers[num] = NULL;
		NVIC_ICER0 = 1u << num;
		tm_printf((UB *)"ERROR tk_def_int for IRQ %u: %d\n", num, er);
	}
}

__attribute__((weak)) void irq_set_enabled(uint num, bool enabled)
{
	if (num >= RP2040_IRQ_COUNT) {
		tm_printf((UB *)"ERROR irq_set_enabled: invalid IRQ %u\n", num);
		return;
	}
	if (enabled) {
		NVIC_ISER0 = 1u << num;
	} else {
		NVIC_ICER0 = 1u << num;
	}
}

#endif
