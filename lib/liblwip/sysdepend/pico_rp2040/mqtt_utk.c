/*
 *	mqtt_utk.c
 *	MQTT client wiring for micro T-Kernel (RP2040, NO_SYS=1)
 *
 *	Runs entirely on the single processor-1-owned task that already owns
 *	the CYW43439 and the rest of lwIP (docs/RELEASE.md safety rule 6):
 *	cyw43_utk_task() (cyw43_utk.c) calls mqtt_utk_start() once, the first
 *	time it observes CYW43_LINK_UP. mqtt.c's own keepalive/ping/retry
 *	timers, and the heartbeat below, both ride the same sys_check_timeouts()
 *	polling that task already does for DHCP and TCP -- nothing extra runs
 *	on any other task or core.
 *
 *	Normal builds are publish-only. A junction-test image can receive one
 *	bounded test request; the motor task alone decides whether to accept it.
 *
 *	This file does not include tk/tkernel.h or any pico-sdk/cyw43 header
 *	(unlike cyw43_utk.c and sys_arch.c), so it isn't subject to either
 *	file's size_t workaround -- tm/tmonitor.h alone is namespace-safe here.
 */

#include "lwip/apps/mqtt.h"
#include "lwip/ip_addr.h"
#include "lwip/timeouts.h"
#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#include "wifi_secrets.example.h"
#endif
#include "mqtt_utk.h"
#include <tm/tmonitor.h>
#include "../../../../app_program/subsystem1/telemetry_net.h"
#include "../../../../app_program/runtime_stats.h"
#include "../../../../app_program/robot_config.h"
#if ROBOT_MANUAL_JUNCTION_AVAILABLE
#include "../../../../app_program/subsystem2/junction_manual.h"
#include <stdbool.h>
#include <string.h>
#endif

#if defined(MQTT_USERNAME) && defined(MQTT_PASSWORD)
#define MQTT_HAS_LOGIN 1
#else
#define MQTT_HAS_LOGIN 0
#endif

#define MQTT_UTK_HEARTBEAT_MS   1000	/* 1 Hz heartbeat */
#define MQTT_UTK_KEEPALIVE_S    60
#define MQTT_UTK_RETRY_MS       3000

/* Telemetry (Buddy 1): published from this task every 200 ms */
#define MQTT_UTK_TELEM_MS       TELEM_STATUS_PERIOD_MS
#define MQTT_UTK_TELEM_EVT_MAX  4
#define MQTT_UTK_TELEM_BYTES    768u
#define MQTT_UTK_TELEM_WORK_US  500u /* checked between publishes, not a hard WCET */
#define TOPIC_TELEM             "robot/IS01/telemetry"
#define TOPIC_EVENT             "robot/IS01/event"
#define TOPIC_LOG               "robot/IS01/log"
#define TOPIC_BARCODE           "robot/IS01/barcode/raw"
#define TOPIC_BARCODE_ADC       "robot/IS01/barcode/adc"
#define MQTT_UTK_LOG_MAX        2 /* bounded work; status/events go first */
/* Raw GP28 ADC: one ~400-byte packet per 200 ms, more to drain a backlog. Not
 * in MQTT_UTK_TELEM_BYTES, so it never displaces status, timings or events. */
#define MQTT_UTK_ADC_MAX        TELEM_BARCODE_ADC_PER_TICK

static mqtt_client_t	*client;
static ip_addr_t	broker_addr;
static u8_t		connecting;

static void heartbeat_timeout(void *arg);
static void telem_timeout(void *arg);

static void publish_done_cb(void *arg, err_t result)
{
	(void)arg;
	if(result != ERR_OK) {
		telem_net_publish_failed(); /* never print from a network callback */
	}
}

static void heartbeat_timeout(void *arg)
{
	static unsigned int	count = 0;
	UB			payload[48];
	int			len;

	(void)arg;

	if(mqtt_client_is_connected(client)) {
		len = tm_sprintf(payload, (const UB*)"hb %u", count++);
		if (mqtt_publish(client, MQTT_TOPIC, payload, (u16_t)len,
				 0 /* qos */, 0 /* retain */,
				 publish_done_cb, NULL) != ERR_OK)
			telem_net_publish_failed();
	}

	/* Re-arms itself every call -- mqtt.c's connection callback (below)
	 * only starts this chain once, on the transition into MQTT_CONNECT_
	 * ACCEPTED, so there is exactly one heartbeat chain alive at a time. */
	sys_timeout(MQTT_UTK_HEARTBEAT_MS, heartbeat_timeout, NULL);
}

/* Network owner only: copy prepared packets, then publish a bounded burst.
 * No RobotState mutex or JSON formatting. Keep at most one failed event for
 * the next tick; status is replaceable. Backpressure never triggers a spin. */
static void telem_timeout(void *arg)
{
	char buf[TELEM_JSON_MAX];
	static char pending_event[TELEM_EVENT_JSON_MAX];
	static int pending_len;
	static char barcode_pending[TELEM_BARCODE_JSON_MAX];
	static int barcode_length, log_pending_consume;
	static char adc_pending[TELEM_BARCODE_ADC_JSON_MAX];
	static int adc_length;
	unsigned int start = telem_net_clock_us(), bytes = 0;
	int len;
	(void)arg;
	runtime_begin(&runtime_publish, start, 0);
	if(mqtt_client_is_connected(client)) {
		len = telem_net_status_json(buf, (int)sizeof(buf));
		if(len > 0) {
			if (mqtt_publish(client, TOPIC_TELEM, buf, (u16_t)len,
					 0, 0, publish_done_cb, NULL) != ERR_OK) {
				telem_net_publish_failed();
				goto finished; /* full transport: defer events too */
			}
			bytes += (unsigned int)len;
		}
		/* Raw timings before events/logs, within the same byte/work budget.
		 * Keep a rejected packet unchanged for the next tick. */
		if (telem_net_clock_us() - start < MQTT_UTK_TELEM_WORK_US) {
			if (!barcode_length)
				barcode_length = telem_net_barcode(barcode_pending, sizeof(barcode_pending));
			if (barcode_length > 0 &&
			    bytes + (unsigned int)barcode_length <= MQTT_UTK_TELEM_BYTES) {
				if (mqtt_publish(client, TOPIC_BARCODE, barcode_pending, (u16_t)barcode_length,
				                0, 0, publish_done_cb, NULL) != ERR_OK) {
					telem_net_publish_failed();
					goto finished;
				}
				bytes += (unsigned int)barcode_length;
				barcode_length = 0;
			}
		}
		for (int n = 0; n < MQTT_UTK_TELEM_EVT_MAX; ++n) {
			if (telem_net_clock_us() - start >= MQTT_UTK_TELEM_WORK_US) break;
			if (!pending_len)
				pending_len = telem_net_event_json(pending_event, sizeof(pending_event));
			if (!pending_len || bytes + (unsigned int)pending_len > MQTT_UTK_TELEM_BYTES)
				break;
			if (mqtt_publish(client, TOPIC_EVENT, pending_event, (u16_t)pending_len,
					 0, 0, publish_done_cb, NULL) != ERR_OK) {
				telem_net_publish_failed();
				break;
			}
			bytes += (unsigned int)pending_len;
			pending_len = 0;
		}
		/* Raw ADC after events, bounded by count and transport, NOT by the
		 * work budget: on the robot one status publish alone takes 1-4 ms
		 * (cyw43 SPI), so a 500 us gate skipped ADC on most ticks and about
		 * half of the batches were dropped. Logs are not budgeted either.
		 * Keep a rejected packet unchanged for the next tick. */
		for (int n = 0; n < MQTT_UTK_ADC_MAX; ++n) {
			if (!adc_length)
				adc_length = telem_net_barcode_adc(adc_pending, sizeof(adc_pending));
			if (adc_length <= 0) break;
			if (mqtt_publish(client, TOPIC_BARCODE_ADC, adc_pending, (u16_t)adc_length,
					 0, 0, publish_done_cb, NULL) != ERR_OK) {
				telem_net_publish_failed();
				break;
			}
			adc_length = 0;
		}
		/* Best-effort serial mirror. On output-ring backpressure retain the
		 * chunk for next tick. No completion callback that prints errors:
		 * logging a log-publish failure would feed the console back to itself. */
		for(int n = 0; n < MQTT_UTK_LOG_MAX; n++) {
			if(log_pending_consume) {
				if(!telem_net_log_consume(log_pending_consume)) break;
				log_pending_consume = 0;
			}
			len = telem_net_log_peek(buf, TELEM_NET_LOG_CHUNK);
			if(len <= 0) break;
			if(mqtt_publish(client, TOPIC_LOG, buf, (u16_t)len,
					0 /* qos */, 0 /* retain */, NULL, NULL) != ERR_OK)
				break;
			log_pending_consume = len;
		}
	}
finished:
	runtime_end(&runtime_publish, start, telem_net_clock_us());

	sys_timeout(MQTT_UTK_TELEM_MS, telem_timeout, NULL);
}

static void retry_timeout(void *arg)
{
	(void)arg;
	connecting = 0;
	mqtt_utk_start();
}

#if ROBOT_MANUAL_JUNCTION_AVAILABLE
static uint8_t manual_payload[JUNCTION_MANUAL_BYTES];
static unsigned manual_used;
static bool manual_accept;

static void manual_publish_begin(void *arg, const char *topic, u32_t length)
{
	(void)arg;
	manual_used = 0;
	manual_accept = junction_manual_session() && length == sizeof(manual_payload) &&
	                !strcmp(topic, JUNCTION_MANUAL_TOPIC);
}

static void manual_publish_data(void *arg, const u8_t *data, u16_t length, u8_t flags)
{
	(void)arg;
	if (!manual_accept || length > sizeof(manual_payload) - manual_used) {
		manual_accept = false;
		return;
	}
	if (length) memcpy(manual_payload + manual_used, data, length);
	manual_used += length;
	if (flags & MQTT_DATA_FLAG_LAST) {
		manual_accept = false;
		if (manual_used == sizeof(manual_payload)) junction_manual_receive(manual_payload);
	}
}

static void manual_subscribed(void *arg, err_t result)
{
	(void)arg;
	/* Refresh on every successful subscription. Old/retained messages will
	 * not know this session. Authorization is the broker ACL, not this ID. */
	if (result == ERR_OK) junction_manual_set_session(LWIP_RAND());
}

static void manual_subscribe(mqtt_client_t *c)
{
#if MQTT_HAS_LOGIN
	const char *user = MQTT_USERNAME, *password = MQTT_PASSWORD;
	if (user[0] && password[0]) {
		mqtt_set_inpub_callback(c, manual_publish_begin, manual_publish_data, NULL);
		if (mqtt_subscribe(c, JUNCTION_MANUAL_TOPIC, 0, manual_subscribed, NULL) != ERR_OK)
			telem_net_publish_failed();
		return;
	}
#else
	(void)c;
	(void)manual_publish_begin;
	(void)manual_publish_data;
	(void)manual_subscribed;
#endif
	tm_printf((UB*)"mqtt: junction test locked: configure MQTT_USERNAME and MQTT_PASSWORD\n");
}
#endif

static void connection_cb(mqtt_client_t *c, void *arg, mqtt_connection_status_t status)
{
	(void)arg;
#if ROBOT_MANUAL_JUNCTION_AVAILABLE
	junction_manual_set_session(0);
	manual_accept = false;
#else
	(void)c;
#endif

	if(status == MQTT_CONNECT_ACCEPTED) {
		/* No longer *connecting* -- clear the guard so that if this
		 * connection later drops, the poll loop's mqtt_utk_start() call
		 * is allowed to reconnect. Leaving it set would wedge the client
		 * permanently after the first disconnect. */
		connecting = 0;

		tm_printf((UB*)"mqtt: connected to " MQTT_BROKER_IP "\n");

		telem_net_connected(1);
#if ROBOT_MANUAL_JUNCTION_AVAILABLE
		manual_subscribe(c);
#endif

		/* Drop any chain left over from a previous connection before
		 * arming a new one. Each reconnect would otherwise add another
		 * self-perpetuating heartbeat, and every one of them holds a
		 * MEMP_SYS_TIMEOUT slot until the pool is exhausted. */
		sys_untimeout(retry_timeout, NULL);
		sys_untimeout(heartbeat_timeout, NULL);
		sys_timeout(MQTT_UTK_HEARTBEAT_MS, heartbeat_timeout, NULL);

		/* Telemetry chain: same drop-then-arm pattern as the heartbeat */
		sys_untimeout(telem_timeout, NULL);
		sys_timeout(MQTT_UTK_TELEM_MS, telem_timeout, NULL);
	} else {
		/* mqtt_client_connect() reconnects on its own for a dropped
		 * keepalive; a rejected/never-established connection does not
		 * retry itself, so do that here -- on a delay, so a broker
		 * that keeps rejecting (e.g. bad client ID) can't turn this
		 * into a tight reconnect loop. */
		telem_net_connected(0);
		tm_printf((UB*)"mqtt: connection status %d, retrying in %ds\n",
			  (int)status, MQTT_UTK_RETRY_MS / 1000);
		sys_untimeout(retry_timeout, NULL);
		sys_timeout(MQTT_UTK_RETRY_MS, retry_timeout, NULL);
	}
}

void mqtt_utk_start(void)
{
	struct mqtt_connect_client_info_t	client_info = {0};
	err_t					err;

	if(connecting || (client != NULL && mqtt_client_is_connected(client))) {
		return;
	}

	if(client == NULL) {
		client = mqtt_client_new();
		if(client == NULL) {
			tm_printf((UB*)"mqtt: mqtt_client_new() failed\n");
			return;
		}
	}

	if(!ip4addr_aton(MQTT_BROKER_IP, ip_2_ip4(&broker_addr))) {
		tm_printf((UB*)"mqtt: bad MQTT_BROKER_IP\n");
		return;
	}
	IP_SET_TYPE(&broker_addr, IPADDR_TYPE_V4);

	client_info.client_id = MQTT_CLIENT_ID;
	client_info.keep_alive = MQTT_UTK_KEEPALIVE_S;
#if MQTT_HAS_LOGIN
	client_info.client_user = MQTT_USERNAME;
	client_info.client_pass = MQTT_PASSWORD;
#endif

	connecting = 1;
	err = mqtt_client_connect(client, &broker_addr, MQTT_BROKER_PORT,
				  connection_cb, NULL, &client_info);
	if(err != ERR_OK) {
		tm_printf((UB*)"mqtt: mqtt_client_connect() failed, err=%d\n", (int)err);
		connecting = 0;
	}
}
