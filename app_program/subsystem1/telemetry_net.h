#ifndef TELEMETRY_NET_H
#define TELEMETRY_NET_H
/* Plain C hand-over: formatting in the low-priority status task, packet
 * consumption/publishing ONLY in the owning WiFi task (no tkernel.h here). */
/* tools/test_robot.sh checks that worst-case status JSON (every %u/%d at
 * maximum width, plus NUL) fits this bound because tm_sprintf is unbounded. */
#define TELEM_JSON_MAX 640
#define TELEM_EVENT_JSON_MAX 128
#define TELEM_BARCODE_JSON_MAX 512
#define TELEM_BARCODE_ADC_JSON_MAX 512
#define TELEM_BARCODE_DECODE_JSON_MAX 512
/* Raw ADC packets formatted, and published, per 200 ms tick. The robot makes
 * 5 a second; 3 per tick drains a backlog (e.g. everything captured while
 * WiFi was still joining) at 10 a second net. */
#define TELEM_BARCODE_ADC_PER_TICK 3
/* Decoder batches: at most ~5 a second while crossing bars, 2 per tick. */
#define TELEM_BARCODE_DECODE_PER_TICK 2
#define TELEM_STATUS_PERIOD_MS 200u
void telem_net_prepare(void); /* low-priority task only */
void telem_net_publish_failed(void); /* network owner only */
unsigned int telem_net_clock_us(void);
/* Nonblocking copy of an already formatted packet; 0 if none is pending. */
int telem_net_status_json(char *buf, int max);
int telem_net_event_json(char *buf, int max);
int telem_net_barcode(char *buf, int max); /* raw timing JSON, length returned */
int telem_net_barcode_adc(char *buf, int max); /* raw GP28 ADC JSON, length returned */
int telem_net_barcode_decode(char *buf, int max); /* robot's own bars/frames JSON */
void telem_net_connected(int connected);
/* Raw serial text chunks, not JSON or necessarily whole lines. WiFi task
 * alone peeks/consumes; consume only after mqtt_publish accepts the chunk. */
#define TELEM_NET_LOG_CHUNK 256
int telem_net_log_peek(char *buf, int max);
int telem_net_log_consume(int size); /* 0: retry consume before publishing more */
#endif
