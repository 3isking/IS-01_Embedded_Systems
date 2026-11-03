#ifndef HOST_TEST_IP_ADDR_H
#define HOST_TEST_IP_ADDR_H
#include "apps/mqtt.h"
#define IPADDR_TYPE_V4 0
#define IP_SET_TYPE(address, kind) ((void)(address), (void)(kind))
#define ip_2_ip4(address) (address)
int ip4addr_aton(const char *text, ip_addr_t *address);
#endif
