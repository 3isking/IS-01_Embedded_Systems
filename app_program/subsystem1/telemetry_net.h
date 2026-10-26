#ifndef TELEMETRY_NET_H
#define TELEMETRY_NET_H
/* Plain C hand-over used only inside the kernel WiFi task (no tkernel.h). */
/* Worst-case status JSON (every %u/%d at maximum width) is 417 bytes + NUL;
 * tools/test_robot.sh checks this bound because tm_sprintf is unbounded. */
#define TELEM_JSON_MAX 448
int telem_net_status_json(char *buf, int max);
int telem_net_event_json(char *buf, int max);
void telem_net_connected(int connected);
#endif
