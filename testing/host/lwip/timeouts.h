#ifndef HOST_TEST_TIMEOUTS_H
#define HOST_TEST_TIMEOUTS_H
void sys_timeout(unsigned int ms, void (*callback)(void *), void *arg);
void sys_untimeout(void (*callback)(void *), void *arg);
#endif
