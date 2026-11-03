#ifndef TELEMETRY_NET_H
#define TELEMETRY_NET_H
/* Plain C hand-over: formatting in the low-priority status task, packet
 * consumption/publishing ONLY in the owning WiFi task (no tkernel.h here). */
/* tools/test_robot.sh checks that worst-case status JSON (every %u/%d at
 * maximum width, plus NUL) fits this bound because tm_sprintf is unbounded. */
#define TELEM_JSON_MAX 512
#define TELEM_EVENT_JSON_MAX 128
#define TELEM_STATUS_PERIOD_MS 200u
void telem_net_prepare(void); /* low-priority task only */
void telem_net_publish_failed(void); /* network owner only */
unsigned int telem_net_clock_us(void);
/* Nonblocking copy of an already formatted packet; 0 if none is pending. */
int telem_net_status_json(char *buf, int max);
int telem_net_event_json(char *buf, int max);
void telem_net_connected(int connected);
#endif
