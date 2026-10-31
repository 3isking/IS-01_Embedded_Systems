#ifndef TELEMETRY_NET_H
#define TELEMETRY_NET_H
/* Plain C hand-over used only inside the kernel WiFi task (no tkernel.h). */
/* Worst-case status JSON (every %u/%d at maximum width) is 417 bytes + NUL;
 * tools/test_robot.sh checks this bound because tm_sprintf is unbounded. */
#define TELEM_JSON_MAX 448
int telem_net_status_json(char *buf, int max);
int telem_net_event_json(char *buf, int max);
int telem_net_barcode(char *buf, int max); /* plain decoded text, length returned */
void telem_net_connected(int connected);
/* Raw serial text chunks, not JSON or necessarily whole lines. WiFi task
 * alone peeks/consumes; consume only after mqtt_publish accepts the chunk. */
#define TELEM_NET_LOG_CHUNK 256
int telem_net_log_peek(char *buf, int max);
int telem_net_log_consume(int size); /* 0: retry consume before publishing more */
#endif
