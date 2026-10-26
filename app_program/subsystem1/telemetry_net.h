/*
 *	telemetry_net.h
 *	Telemetry -> MQTT hand-over. Included ONLY by mqtt_utk.c (and telemetry.c).
 *
 *	Plain C types on purpose: mqtt_utk.c must not include tk/tkernel.h.
 *	Both functions run inside the WiFi service task (cyw43_utk_task).
 *	Each writes JSON into buf and returns its length, or 0 if nothing to send.
 */

#ifndef TELEMETRY_NET_H
#define TELEMETRY_NET_H

int telem_net_status_json(char *buf, int max);
int telem_net_event_json(char *buf, int max);

#endif /* TELEMETRY_NET_H */
