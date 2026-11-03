#ifndef HOST_TEST_HARDWARE_IRQ_H
#define HOST_TEST_HARDWARE_IRQ_H
#include <pico.h>
#define USBCTRL_IRQ 5u
typedef void (*irq_handler_t)(void);
#endif
