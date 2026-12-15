#include "mqtt_cfg.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <errno.h>

#include "esp_log.h"
#include "mqtt_client.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MQTT_CFG";
#define NVS_NS      "mqtt_cfg"
#define NVS_KEY_IDX "last_idx"

static mqtt_broker_t s_brokers[MQTT_MAX_BROKERS];
static int           s_count = 0;
static int           s_selected = -1;
static esp_mqtt_client_handle_t s_client = NULL;
static mqtt_state_t  s_state = MQTT_STATE_DISCONNECTED;

static void trim_tail(char *s)
{
    size_t n = strlen(s);
    while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r' ||
                     s[n - 1] == ' '  || s[n - 1] == '\t')) {
        s[--n] = '\0';
    }
}

static void trim_head(char *s)
{
    while (*s == ' ' || *s == '\t') {
        memmove(s, s + 1, strlen(s));
    }
}

static void copy_field(char *dst, size_t dstsz, const char *src)
{
    dst[0] = '\0';
    if (src == NULL) return;
    while (*src == ' ' || *src == '\t') src++;
    strncpy(dst, src, dstsz - 1);
    dst[dstsz - 1] = '\0';
    char *end = dst + strlen(dst);
    while (end > dst && (end[-1] == ' ' || end[-1] == '\t')) *--end = '\0';
}

static void make_client_id(char *out, size_t outsz)
{
    uint8_t mac[6];
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
        snprintf(out, outsz, "esp32_remote_%02x%02x%02x",
                 mac[3], mac[4], mac[5]);
    } else {
        snprintf(out, outsz, "esp32_remote");
    }
}

static void parse_line(char *line)
{
    if (s_count >= MQTT_MAX_BROKERS) return;

    char *fields[13] = { NULL };
    int n = 0;
    char *p = line;
    while (p != NULL && n < 13) {
        char *tab = strchr(p, '\t');
        if (tab != NULL) *tab = '\0';
        trim_head(p);
        trim_tail(p);
        if (strlen(p) > 0) {
            fields[n++] = p;
        } else if (n > 0) {
            n++;
        }
        if (tab != NULL) p = tab + 1;
        else break;
    }

    if (n < 3) return;

    mqtt_broker_t *b = &s_brokers[s_count];
    memset(b, 0, sizeof(*b));

    copy_field(b->name, MQTT_NAME_LEN,    fields[0]);
    copy_field(b->protocol, sizeof(b->protocol), fields[1]);
    copy_field(b->host, MQTT_HOST_LEN,    fields[2]);

    if (fields[3])   b->port           = (uint16_t)atoi(fields[3]);
    if (fields[4])   copy_field(b->client_id, MQTT_ID_LEN, fields[4]);
    if (fields[5])   copy_field(b->username, MQTT_USER_LEN, fields[5]);
    if (fields[6])   copy_field(b->password, MQTT_PASS_LEN, fields[6]);
    if (fields[7])   copy_field(b->topic_pub, MQTT_TOPIC_LEN, fields[7]);
    if (fields[8])   copy_field(b->topic_sub, MQTT_TOPIC_LEN, fields[8]);
    if (fields[9])   b->qos_pub        = (uint8_t)atoi(fields[9]);
    if (fields[10])  b->qos_sub        = (uint8_t)atoi(fields[10]);
    if (fields[11])  b->keepalive      = (uint16_t)atoi(fields[11]);
    if (fields[12])  b->clean_session  = (uint8_t)atoi(fields[12]);

    if (b->port == 0) {
        if (strcmp(b->protocol, "ssl") == 0 || strcmp(b->protocol, "wss") == 0) b->port = 8883;
        else if (strcmp(b->protocol, "ws") == 0) b->port = 8083;
        else b->port = 1883;
    }
    if (b->qos_pub > 2) b->qos_pub = 0;
    if (b->qos_sub > 2) b->qos_sub = 1;
    if (b->keepalive == 0) b->keepalive = 120;
    if (b->clean_session > 1) b->clean_session = 1;
    if (b->client_id[0] == '\0') make_client_id(b->client_id, sizeof(b->client_id));

    if (b->name[0] == '\0') snprintf(b->name, sizeof(b->name), "broker_%d", s_count + 1);

    ESP_LOGI(TAG, "broker[%d]: %s %s://%s:%d id=%s pub=%s sub=%s",
             s_count, b->name, b->protocol, b->host, b->port,
             b->client_id, b->topic_pub[0] ? b->topic_pub : "-",
             b->topic_sub[0] ? b->topic_sub : "-");

    s_count++;
}

esp_err_t mqtt_cfg_reload(void)
{
    s_count = 0;
    s_selected = -1;

    FILE *f = fopen(MQTT_CFG_PATH, "r");
    if (f == NULL) {
        ESP_LOGW(TAG, "%s not found, no MQTT broker", MQTT_CFG_PATH);
        return ESP_ERR_NOT_FOUND;
    }

    char line[256];
    while (fgets(line, sizeof(line), f)) {
        char *p = line;
        trim_head(p);
        if (p[0] == '\0' || p[0] == '#') continue;
        parse_line(p);
    }
    fclose(f);

    ESP_LOGI(TAG, "loaded %d broker(s) from SD", s_count);
    return ESP_OK;
}

static int nvs_load_idx(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return -1;
    int32_t idx = -1;
    esp_err_t r = nvs_get_i32(h, NVS_KEY_IDX, &idx);
    nvs_close(h);
    if (r != ESP_OK || idx < 0) return -1;
    return (int)idx;
}

static void nvs_save_idx(int idx)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, NVS_KEY_IDX, (int32_t)idx);
    nvs_commit(h);
    nvs_close(h);
}

esp_err_t mqtt_cfg_init(void)
{
    esp_err_t r = mqtt_cfg_reload();
    if (r != ESP_OK || s_count == 0) {
        return r;
    }
    int last = nvs_load_idx();
    if (last >= 0 && last < s_count) {
        s_selected = last;
        ESP_LOGI(TAG, "NVS last idx=%d (%s)", last, s_brokers[last].name);
    } else {
        s_selected = 0;
        nvs_save_idx(0);
        ESP_LOGI(TAG, "default idx=0 (%s)", s_brokers[0].name);
    }
    return ESP_OK;
}

int mqtt_cfg_broker_count(void)
{
    return s_count;
}

const mqtt_broker_t *mqtt_cfg_broker(int idx)
{
    if (idx < 0 || idx >= s_count) return NULL;
    return &s_brokers[idx];
}

int mqtt_cfg_current_index(void)
{
    return s_selected;
}

mqtt_state_t mqtt_cfg_state(void)
{
    return s_state;
}

esp_err_t mqtt_cfg_select(int idx)
{
    if (idx < 0 || idx >= s_count) return ESP_ERR_INVALID_ARG;
    s_selected = idx;
    nvs_save_idx(idx);
    ESP_LOGI(TAG, "select broker[%d] %s", idx, s_brokers[idx].name);
    return ESP_OK;
}

static void mqtt_event_handler(void *arg, esp_event_base_t base,
                                int32_t id, void *event_data)
{
    (void)arg;
    (void)base;
    esp_mqtt_event_handle_t ev = (esp_mqtt_event_handle_t)event_data;
    if (ev == NULL) return;

    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
        s_state = MQTT_STATE_CONNECTED;
        ESP_LOGI(TAG, "MQTT connected");
        if (s_selected >= 0 && s_brokers[s_selected].topic_sub[0]) {
            int qos = s_brokers[s_selected].qos_sub;
            esp_mqtt_client_subscribe(s_client, s_brokers[s_selected].topic_sub, qos);
            ESP_LOGI(TAG, "subscribed %s qos=%d", s_brokers[s_selected].topic_sub, qos);
        }
        break;
    case MQTT_EVENT_DISCONNECTED:
        if (s_state != MQTT_STATE_CONNECTED) {
            s_state = MQTT_STATE_FAILED;
            ESP_LOGW(TAG, "MQTT connect failed (disconnected before established)");
        } else {
            s_state = MQTT_STATE_DISCONNECTED;
            ESP_LOGW(TAG, "MQTT disconnected");
        }
        break;
    case MQTT_EVENT_ERROR:
        if (s_state == MQTT_STATE_CONNECTING) {
            s_state = MQTT_STATE_FAILED;
            ESP_LOGW(TAG, "MQTT error during connecting");
        } else {
            ESP_LOGW(TAG, "MQTT error");
        }
        break;
    case MQTT_EVENT_SUBSCRIBED:
        ESP_LOGI(TAG, "MQTT subscribed ok");
        break;
    case MQTT_EVENT_DATA:
        ESP_LOGI(TAG, "MQTT RX topic=%s len=%d",
                 ev->topic ? ev->topic : "-", ev->data_len);
        break;
    default:
        break;
    }
}

static void client_stop_and_destroy(void)
{
    if (s_client != NULL) {
        esp_mqtt_client_unregister_event(s_client, MQTT_EVENT_ANY, mqtt_event_handler);
        esp_mqtt_client_stop(s_client);
        esp_mqtt_client_destroy(s_client);
        s_client = NULL;
    }
    s_state = MQTT_STATE_DISCONNECTED;
}

esp_err_t mqtt_cfg_disconnect(void)
{
    if (s_client == NULL) return ESP_OK;
    ESP_LOGI(TAG, "disconnect MQTT");
    client_stop_and_destroy();
    return ESP_OK;
}

esp_err_t mqtt_cfg_connect(int idx)
{
    ESP_LOGI(TAG, "mqtt_cfg_connect(idx=%d s_count=%d s_client=%p)", idx, s_count, s_client);
    if (idx < 0 || idx >= s_count) { ESP_LOGW(TAG, "idx invalid"); return ESP_ERR_INVALID_ARG; }
    if (s_client != NULL) client_stop_and_destroy();

    const mqtt_broker_t *b = &s_brokers[idx];

    esp_mqtt_client_config_t cfg = { 0 };

    char uri[128];
    char scheme[16];
    if (strcmp(b->protocol, "tcp") == 0) strcpy(scheme, "mqtt");
    else if (strcmp(b->protocol, "ssl") == 0) strcpy(scheme, "mqtts");
    else strcpy(scheme, b->protocol);

    snprintf(uri, sizeof(uri), "%s://%s:%u",
             scheme, b->host, (unsigned)b->port);
    cfg.broker.address.uri = uri;

    cfg.credentials.client_id = b->client_id;
    if (b->username[0]) cfg.credentials.username = b->username;
    if (b->password[0]) cfg.credentials.authentication.password = b->password;

    cfg.session.keepalive = b->keepalive;
    cfg.session.disable_clean_session = !b->clean_session;

    s_client = esp_mqtt_client_init(&cfg);
    if (s_client == NULL) {
        ESP_LOGE(TAG, "esp_mqtt_client_init failed");
        s_state = MQTT_STATE_FAILED;
        return ESP_FAIL;
    }

    esp_mqtt_client_register_event(s_client, MQTT_EVENT_ANY,
                                    mqtt_event_handler, NULL);

    ESP_LOGI(TAG, "MQTT start -> %s (%s)", b->name, uri);
    s_state = MQTT_STATE_CONNECTING;
    esp_err_t r = esp_mqtt_client_start(s_client);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "esp_mqtt_client_start failed: 0x%x", r);
        client_stop_and_destroy();
        return r;
    }

    s_selected = idx;
    nvs_save_idx(idx);
    return ESP_OK;
}

esp_err_t mqtt_cfg_publish(const char *topic, const void *data, int len,
                           int qos, bool retain)
{
    if (s_client == NULL) return ESP_ERR_INVALID_STATE;
    if (topic == NULL || topic[0] == '\0') return ESP_ERR_INVALID_ARG;
    int r = esp_mqtt_client_publish(s_client, topic, (const char *)data,
                                     len, qos, retain);
    if (r < 0) return ESP_FAIL;
    return ESP_OK;
}