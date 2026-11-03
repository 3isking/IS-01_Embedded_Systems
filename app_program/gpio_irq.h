#ifndef APP_GPIO_IRQ_H
#define APP_GPIO_IRQ_H
/* Include app.h first. Registration is task-only on processor 1/core 0.
 * Startup is serialised by the ultrasonic owner (or standalone calibration).
 * Callbacks must inspect/clear only their own GPIO edge bits. */
typedef void (*AppGpioHandler)(UINT intno);
ER app_gpio_irq_register(AppGpioHandler handler);
/* Bounded capture-only handler, serviced before handlers which call the
 * kernel (e.g. Echo completion). Must not call kernel APIs or log from ISR. */
ER app_gpio_irq_register_capture(AppGpioHandler handler);
UINT app_gpio_irq_priority(void); /* actual NVIC readback, call on core 0 */
#endif
