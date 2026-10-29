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
 *	Integration: publish-only telemetry; inbound subscriptions are disabled.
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

#define MQTT_UTK_HEARTBEAT_MS   1000	/* 1 Hz heartbeat */
#define MQTT_UTK_KEEPALIVE_S    60
#define MQTT_UTK_RETRY_MS       3000

/* Telemetry (Buddy 1): published from this task every 200 ms */
#define MQTT_UTK_TELEM_MS       200	/* 5 Hz */
#define MQTT_UTK_TELEM_EVT_MAX  4	/* events per tick, keeps this task short */
#define TOPIC_TELEM             "robot/IS01/telemetry"
#define TOPIC_EVENT             "robot/IS01/event"

static mqtt_client_t	*client;
static ip_addr_t	broker_addr;
static u8_t		connecting;

static void heartbeat_timeout(void *arg);
static void telem_timeout(void *arg);

static void publish_done_cb(void *arg, err_t result)
{
	(void)arg;
	if(result != ERR_OK) {
		tm_printf((UB*)"mqtt: publish failed, err=%d\n", (int)result);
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
		tm_printf((UB*)"mqtt: TX [" MQTT_TOPIC "] \"%s\"\n", payload);
		(void)mqtt_publish(client, MQTT_TOPIC, payload, (u16_t)len,
				   0 /* qos */, 0 /* retain */,
				   publish_done_cb, NULL);
	}

	/* Re-arms itself every call -- mqtt.c's connection callback (below)
	 * only starts this chain once, on the transition into MQTT_CONNECT_
	 * ACCEPTED, so there is exactly one heartbeat chain alive at a time. */
	sys_timeout(MQTT_UTK_HEARTBEAT_MS, heartbeat_timeout, NULL);
}

/* Telemetry: one status snapshot + up to MQTT_UTK_TELEM_EVT_MAX queued
 * events per tick. The JSON comes from telemetry.c (telemetry_net.h), so
 * this file still needs no tk/tkernel.h. Re-arms itself like the heartbeat. */
static void telem_timeout(void *arg)
{
	char	buf[TELEM_JSON_MAX];
	int	len;
	int	n = 0;

	(void)arg;

	telem_net_connected(mqtt_client_is_connected(client));
	if(mqtt_client_is_connected(client)) {
		len = telem_net_status_json(buf, (int)sizeof(buf));
		if(len > 0) {
			(void)mqtt_publish(client, TOPIC_TELEM, buf, (u16_t)len,
					   0 /* qos */, 0 /* retain */,
					   publish_done_cb, NULL);
		}
		while(n < MQTT_UTK_TELEM_EVT_MAX
		      && (len = telem_net_event_json(buf, (int)sizeof(buf))) > 0) {
			(void)mqtt_publish(client, TOPIC_EVENT, buf, (u16_t)len,
					   0 /* qos */, 0 /* retain */,
					   publish_done_cb, NULL);
			n++;
		}
	}

	sys_timeout(MQTT_UTK_TELEM_MS, telem_timeout, NULL);
}

static void retry_timeout(void *arg)
{
	(void)arg;
	connecting = 0;
	mqtt_utk_start();
}

static void connection_cb(mqtt_client_t *c, void *arg, mqtt_connection_status_t status)
{
	(void)c;
	(void)arg;

	if(status == MQTT_CONNECT_ACCEPTED) {
		/* No longer *connecting* -- clear the guard so that if this
		 * connection later drops, the poll loop's mqtt_utk_start() call
		 * is allowed to reconnect. Leaving it set would wedge the client
		 * permanently after the first disconnect. */
		connecting = 0;

		tm_printf((UB*)"mqtt: connected to " MQTT_BROKER_IP "\n");

		/* Outbound only (FR1/A3): no subscription, so no MQTT message can
		 * become a navigation or steering command during a run. */
		telem_net_connected(1);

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

	connecting = 1;
	err = mqtt_client_connect(client, &broker_addr, MQTT_BROKER_PORT,
				  connection_cb, NULL, &client_info);
	if(err != ERR_OK) {
		tm_printf((UB*)"mqtt: mqtt_client_connect() failed, err=%d\n", (int)err);
		connecting = 0;
	}
}
