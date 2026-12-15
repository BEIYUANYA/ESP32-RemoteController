#ifndef MQTT_CFG_H
#define MQTT_CFG_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MQTT_CFG_PATH       "/sdcard/config/mqtt/mqtt.cfg"
#define MQTT_MAX_BROKERS    8
#define MQTT_NAME_LEN       20
#define MQTT_HOST_LEN       64
#define MQTT_ID_LEN         32
#define MQTT_USER_LEN       32
#define MQTT_PASS_LEN       32
#define MQTT_TOPIC_LEN      64

typedef enum {
    MQTT_STATE_DISCONNECTED = 0,
    MQTT_STATE_CONNECTING,
    MQTT_STATE_CONNECTED,
    MQTT_STATE_FAILED,
} mqtt_state_t;

typedef struct {
    char    name[MQTT_NAME_LEN];
    char    protocol[8];
    char    host[MQTT_HOST_LEN];
    uint16_t port;
    char    client_id[MQTT_ID_LEN];
    char    username[MQTT_USER_LEN];
    char    password[MQTT_PASS_LEN];
    char    topic_pub[MQTT_TOPIC_LEN];
    char    topic_sub[MQTT_TOPIC_LEN];
    uint8_t qos_pub;
    uint8_t qos_sub;
    uint16_t keepalive;
    uint8_t clean_session;
} mqtt_broker_t;

esp_err_t mqtt_cfg_init(void);
esp_err_t mqtt_cfg_reload(void);

int mqtt_cfg_broker_count(void);
const mqtt_broker_t *mqtt_cfg_broker(int idx);

int mqtt_cfg_current_index(void);
mqtt_state_t mqtt_cfg_state(void);

esp_err_t mqtt_cfg_select(int idx);
esp_err_t mqtt_cfg_connect(int idx);
esp_err_t mqtt_cfg_disconnect(void);

esp_err_t mqtt_cfg_publish(const char *topic, const void *data, int len,
                           int qos, bool retain);

#ifdef __cplusplus
}
#endif

#endif