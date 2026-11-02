#ifndef APP_GPIO_IRQ_H
#define APP_GPIO_IRQ_H
/* Include app.h first. Registration is task-only on processor 1/core 0.
 * Startup is serialised by the ultrasonic owner (or standalone calibration).
 * Callbacks must inspect/clear only their own GPIO edge bits. */
typedef void (*AppGpioHandler)(UINT intno);
ER app_gpio_irq_register(AppGpioHandler handler);
#endif
