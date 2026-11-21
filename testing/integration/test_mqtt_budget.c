#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <tm/tmonitor.h>
#include <lwip/apps/mqtt.h>
#include "../../app_program/subsystem1/telemetry_net.h"
static mqtt_client_t fake_client = {1};
static unsigned attempts, failures, event_takes, status_len, event_len, event_count;
static unsigned fail_at, cost_us, now_us, armed, formats;
static unsigned raw_len, raw_count, raw_takes;
static unsigned adc_len, adc_count, adc_takes;
static unsigned decode_len, decode_count, decode_takes;
static char first_byte[16];
mqtt_client_t *mqtt_client_new(void) { return &fake_client; }
int mqtt_client_is_connected(mqtt_client_t *c) { return c && c->connected; }
err_t mqtt_publish(mqtt_client_t *c, const char *topic, const void *payload,
                   u16_t len, u8_t qos, u8_t retain, mqtt_request_cb_t cb, void *arg)
{
    (void)c; (void)topic; (void)qos; (void)retain; (void)cb; (void)arg;
    assert(len > 0 && attempts < 16);
    first_byte[attempts++] = ((const char *)payload)[0];
    now_us += cost_us;
    return attempts == fail_at ? ERR_MEM : ERR_OK;
}
err_t mqtt_client_connect(mqtt_client_t *c, const ip_addr_t *address, u16_t port,
    void (*cb)(mqtt_client_t *, void *, mqtt_connection_status_t), void *arg,
    const struct mqtt_connect_client_info_t *info)
{
    (void)c; (void)address; (void)port; (void)cb; (void)arg; (void)info; return ERR_OK;
}
int ip4addr_aton(const char *text, ip_addr_t *address) { (void)text; (void)address; return 1; }
void sys_timeout(unsigned ms, void (*cb)(void *), void *arg)
{
    (void)cb; (void)arg; assert(ms > 0); ++armed;
}
void sys_untimeout(void (*cb)(void *), void *arg) { (void)cb; (void)arg; }
INT tm_printf(const UB *fmt, ...) { (void)fmt; ++formats; return 0; }
INT tm_sprintf(UB *out, const UB *fmt, ...)
{
    va_list ap; va_start(ap, fmt);
    int len = vsprintf((char *)out, (const char *)fmt, ap);
    va_end(ap); ++formats; return len;
}
void telem_net_connected(int connected) { (void)connected; }
void telem_net_publish_failed(void) { ++failures; }
unsigned int telem_net_clock_us(void) { return now_us++; }
int telem_net_status_json(char *buf, int max)
{
    assert(status_len < (unsigned)max);
    memset(buf, 'S', status_len); return (int)status_len;
}
int telem_net_event_json(char *buf, int max)
{
    ++event_takes;
    if (!event_count) return 0;
    --event_count;
    assert(event_len < (unsigned)max);
    memset(buf, 'A' + (int)event_count, event_len); return (int)event_len;
}
int telem_net_barcode(char *buf, int max)
{
    if (!raw_count) return 0;
    assert(raw_len < (unsigned)max);
    --raw_count; ++raw_takes;
    memset(buf, 'R', raw_len);
    return (int)raw_len;
}
int telem_net_barcode_adc(char *buf, int max)
{
    if (!adc_count) return 0;
    assert(adc_len < (unsigned)max);
    --adc_count; ++adc_takes;
    memset(buf, 'D', adc_len);
    return (int)adc_len;
}
int telem_net_barcode_decode(char *buf, int max)
{
    if (!decode_count) return 0;
    assert(decode_len < (unsigned)max);
    --decode_count; ++decode_takes;
    memset(buf, 'B', decode_len);
    return (int)decode_len;
}
int telem_net_log_peek(char *buf, int max) { (void)buf; (void)max; return 0; }
int telem_net_log_consume(int size) { (void)size; return 1; }
/* Publish-only: no mqtt_subscribe/mqtt_set_inpub_callback stubs exist, so
 * this test stops linking if the client ever subscribes to anything. */
#include "../../lib/liblwip/sysdepend/pico_rp2040/mqtt_utk.c"
int main(void)
{
    client = &fake_client;
    status_len = 300; event_len = 70; event_count = 4;
    telem_timeout(NULL);
    assert(attempts == 5 && failures == 0 && event_count == 0);
    assert(formats == 0 && armed == 1);

    /* Full transport: exactly one attempt, no event draining or busy retry. */
    attempts = 0; fail_at = 1; event_count = 2;
    telem_timeout(NULL);
    assert(attempts == 1 && event_count == 2 && failures == 1);

    /* Retain one failed event and retry its bytes before consuming the next. */
    attempts = 0; fail_at = 2;
    telem_timeout(NULL);
    assert(attempts == 2 && event_count == 1 && failures == 2);
    char failed = first_byte[1];
    attempts = 0; fail_at = 0;
    telem_timeout(NULL);
    assert(first_byte[1] == failed && event_count == 0);

    /* Byte cap defers a packet without losing it. */
    attempts = 0; status_len = 400; event_len = 100; event_count = 4;
    telem_timeout(NULL);
    assert(attempts == 4 && event_count == 0);
    attempts = 0; status_len = 0;
    telem_timeout(NULL);
    assert(attempts == 1); /* retained fourth event */

    /* Slow publish: budget is checked before attempting additional work. */
    attempts = 0; status_len = 300; cost_us = 600; event_count = 3;
    unsigned takes = event_takes;
    telem_timeout(NULL);
    assert(attempts == 1 && event_takes == takes && event_count == 3);
    assert(runtime_publish.work_max_us >= 600);
    /* Raw timing packets obey time/byte caps and retry identical bytes. */
    attempts = 0; event_count = 0; raw_len = 250; raw_count = 1;
    telem_timeout(NULL); /* cost still 600us: do not even drain raw queue */
    assert(attempts == 1 && raw_takes == 0 && raw_count == 1);
    attempts = 0; cost_us = 0; fail_at = 2;
    telem_timeout(NULL);
    assert(attempts == 2 && first_byte[1] == 'R' && raw_takes == 1);
    attempts = 0; fail_at = 0;
    telem_timeout(NULL);
    assert(attempts == 2 && first_byte[1] == 'R' && raw_takes == 1);
    attempts = 0; status_len = 511; raw_len = 300; raw_count = 1;
    telem_timeout(NULL);
    assert(attempts == 1 && raw_takes == 2); /* pending, over byte cap */
    attempts = 0; status_len = 0;
    telem_timeout(NULL);
    assert(attempts == 1 && first_byte[0] == 'R' && raw_takes == 2);

    /* Raw ADC: at most TELEM_BARCODE_ADC_PER_TICK per tick, after status,
     * outside the 768-byte cap (511 + 3 * 400 bytes would exceed it). */
    _Static_assert(TELEM_BARCODE_ADC_PER_TICK == 3, "update the counts below");
    attempts = 0; status_len = 511; adc_len = 400; adc_count = 4;
    telem_timeout(NULL);
    assert(attempts == 4 && first_byte[0] == 'S' && first_byte[1] == 'D' &&
           first_byte[3] == 'D' && adc_takes == 3 && adc_count == 1);
    /* A rejected packet is retried unchanged, not re-taken or lost. */
    attempts = 0; status_len = 0; fail_at = 1;
    unsigned failed_before = failures;
    telem_timeout(NULL);
    assert(attempts == 1 && adc_takes == 4 && failures == failed_before + 1);
    attempts = 0; fail_at = 0;
    telem_timeout(NULL);
    assert(attempts == 1 && first_byte[0] == 'D' && adc_takes == 4);
    /* Slow publishes (cyw43 SPI: 1-4 ms each on the robot) skip events but
     * NOT raw ADC, which the 500 us budget used to starve. */
    attempts = 0; status_len = 300; cost_us = 2000; adc_count = 3; event_count = 1;
    takes = event_takes;
    telem_timeout(NULL);
    assert(attempts == 4 && first_byte[0] == 'S' && first_byte[1] == 'D' &&
           first_byte[3] == 'D' && adc_takes == 7 && adc_count == 0);
    assert(event_takes == takes && event_count == 1);
    cost_us = 0; event_count = 0;

    /* The robot's decoder results: right after status, before raw timings,
     * at most TELEM_BARCODE_DECODE_PER_TICK per tick, outside the byte cap. */
    _Static_assert(TELEM_BARCODE_DECODE_PER_TICK == 2, "update the counts below");
    attempts = 0; status_len = 600; decode_len = 450; decode_count = 3; raw_len = 200; raw_count = 1;
    telem_timeout(NULL);
    assert(attempts == 3 && first_byte[0] == 'S' && first_byte[1] == 'B' && first_byte[2] == 'B');
    assert(decode_takes == 2 && decode_count == 1); /* raw taken, but waits for the 768-byte cap */
    attempts = 0; status_len = 0;
    telem_timeout(NULL);
    assert(attempts == 2 && first_byte[0] == 'B' && first_byte[1] == 'R' && decode_count == 0);
    /* A rejected decoder packet is retried unchanged, and nothing else goes. */
    attempts = 0; decode_count = 1; raw_count = 1; fail_at = 1;
    failed_before = failures;
    telem_timeout(NULL);
    assert(attempts == 1 && decode_takes == 4 && raw_count == 1 && failures == failed_before + 1);
    attempts = 0; fail_at = 0;
    telem_timeout(NULL);
    assert(attempts == 2 && first_byte[0] == 'B' && first_byte[1] == 'R' && decode_takes == 4);
    assert(formats == 0);
    puts("MQTT budget passed (publish-only, no formatting, retained decoder/events/raw timings/ADC, caps).");
    return 0;
}
