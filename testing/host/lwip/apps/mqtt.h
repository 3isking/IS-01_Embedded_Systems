#ifndef HOST_TEST_MQTT_H
#define HOST_TEST_MQTT_H
#include <stdint.h>
typedef uint8_t u8_t;
typedef uint16_t u16_t;
typedef uint32_t u32_t;
typedef int err_t;
#define ERR_OK 0
#define ERR_MEM (-1)
typedef struct { int connected; } mqtt_client_t;
typedef struct { uint32_t addr; } ip_addr_t;
typedef int mqtt_connection_status_t;
#define MQTT_CONNECT_ACCEPTED 0
struct mqtt_connect_client_info_t {
    const char *client_id, *client_user, *client_pass;
    unsigned keep_alive;
};
typedef void (*mqtt_request_cb_t)(void *, err_t);
typedef void (*mqtt_incoming_publish_cb_t)(void *, const char *, u32_t);
typedef void (*mqtt_incoming_data_cb_t)(void *, const u8_t *, u16_t, u8_t);
#define MQTT_DATA_FLAG_LAST 1
void mqtt_set_inpub_callback(mqtt_client_t *, mqtt_incoming_publish_cb_t, mqtt_incoming_data_cb_t, void *);
err_t mqtt_subscribe(mqtt_client_t *, const char *, u8_t, mqtt_request_cb_t, void *);
mqtt_client_t *mqtt_client_new(void);
int mqtt_client_is_connected(mqtt_client_t *client);
err_t mqtt_publish(mqtt_client_t *client, const char *topic, const void *payload,
                   u16_t len, u8_t qos, u8_t retain, mqtt_request_cb_t cb, void *arg);
err_t mqtt_client_connect(mqtt_client_t *client, const ip_addr_t *address, u16_t port,
    void (*cb)(mqtt_client_t *, void *, mqtt_connection_status_t), void *arg,
    const struct mqtt_connect_client_info_t *info);
#endif
