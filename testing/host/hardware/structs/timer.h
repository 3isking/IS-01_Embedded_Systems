#ifndef HOST_TEST_HARDWARE_TIMER_H
#define HOST_TEST_HARDWARE_TIMER_H
#include <stdint.h>
typedef struct { volatile uint32_t timerawl; } timer_hw_t;
extern timer_hw_t host_timer;
#define timer_hw (&host_timer)
#endif
