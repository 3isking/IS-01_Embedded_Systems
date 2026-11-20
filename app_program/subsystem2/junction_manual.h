#ifndef JUNCTION_MANUAL_H
#define JUNCTION_MANUAL_H
#include <stdint.h>

/* Private test downlink. The session identifies the current subscription;
 * stamp is the robot uptime in the dashboard's last live status, not UTC.
 * Wire: 8 lowercase hex digits each (session, stamp, id), then action 0..4.
 * The session prevents replay across reconnects, not authentication. */
#define JUNCTION_MANUAL_TOPIC "is01-test/IS01/junction"
#define JUNCTION_MANUAL_BYTES 25u
#define JUNCTION_MANUAL_FRESH_MS 1500u

typedef struct { uint32_t session, stamp, id; uint8_t action; } JunctionRequest;
enum { MANUAL_NO_RESULT, MANUAL_QUEUED, MANUAL_CLEARED, MANUAL_REJECTED };

int junction_manual_init(void);                      /* application startup */
void junction_manual_set_session(uint32_t session);  /* MQTT owner only */
uint32_t junction_manual_session(void);
void junction_manual_receive(const uint8_t *data);   /* exactly JUNCTION_MANUAL_BYTES */
JunctionRequest junction_manual_take(void);          /* motor task only, at most one */
#endif
