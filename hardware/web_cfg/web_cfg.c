/**
 * @file web_cfg.c
 * @brief AP 热点配置模式：AP 启动 + HTTP server 路由 + JSON 配置读写
 *
 * API（单页前端调）：
 *   GET  /              → 配置页 HTML
 *   GET  /api/config    → 全部配置 JSON
 *   POST /api/config    → 按 JSON 字段修改（分块）
 *   GET  /api/status    → 只读状态 JSON
 *   POST /api/wifi/scan → 扫描 AP 列表
 *   POST /api/reboot    → 重启
 */
#include "web_cfg.h"
#include "attitude_pub.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <errno.h>
#include <dirent.h>

#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_random.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "wifi_link.h"
#include "mqtt_cfg.h"
#include "mail_cfg.h"
#include "at24c02.h"
#include "power_mgmt.h"
#include "bt_remote_cfg.h"
#include "sd3078.h"
#include "usb_msc.h"
#ifndef FW_VERSION
#define FW_VERSION "77"
#endif
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "WEB_CFG";

#define NVS_NS               "webcfg"
#define NVS_KEY_MODE         "mode"
#define NVS_KEY_PASS         "ap_pass"
#define NVS_KEY_NET          "net_mode"
#define NVS_KEY_LOGINPASS    "pass"
#define NVS_KEY_APIP         "ap_ip"

#define WIFI_CFG_PATH        "/sdcard/config/wifi/wifi.cfg"
#define WIFI_LAST_PATH       "/sdcard/config/wifi/wifi_last"
#define BUZZER_CFG_PATH      "/sdcard/config/buzzer/buzzer.txt"

static httpd_handle_t s_httpd = NULL;
static esp_netif_t   *s_ap_netif = NULL;
static bool           s_ap_started = false;
static char           s_ap_ssid[32] = "";
static char           s_ap_pass[65] = WEB_CFG_DEFAULT_PASS;
static char           s_ip_str[20] = WEB_CFG_IP_ADDR;
static char           s_sta_ssid[64] = "";
static bool           s_sta_connected = false;
static esp_netif_t   *s_sta_netif = NULL;

/* ================================================================
 *  联网方式（AP 热点 / STA 同网）
 * ================================================================ */
web_cfg_net_t web_cfg_get_net_mode(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, NVS_KEY_NET, &v);
        nvs_close(h);
    }
    return (v == 1) ? WEB_CFG_NET_STA : WEB_CFG_NET_AP;
}

void web_cfg_set_net_mode(web_cfg_net_t mode)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, NVS_KEY_NET, mode == WEB_CFG_NET_STA ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "webcfg net mode -> %s", mode == WEB_CFG_NET_STA ? "STA" : "AP");
}

/* ================================================================
 *  网页登录密码：8 位 uint8，存 NVS webcfg/pass
 *  默认 00 00 00 00 00 00 00 00
 * ================================================================ */
void web_cfg_pass_get(uint8_t out[WEB_CFG_PASS_LEN])
{
    memset(out, 0, WEB_CFG_PASS_LEN);
    nvs_handle_t h;
    size_t len = WEB_CFG_PASS_LEN;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_blob(h, NVS_KEY_LOGINPASS, out, &len);
        nvs_close(h);
    }
}

esp_err_t web_cfg_pass_set(const uint8_t in[WEB_CFG_PASS_LEN])
{
    if (in == NULL) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return ESP_FAIL;
    esp_err_t r = nvs_set_blob(h, NVS_KEY_LOGINPASS, in, WEB_CFG_PASS_LEN);
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "login pass updated: %02X%02X%02X%02X",
             in[0], in[1], in[2], in[3]);
    return r;
}

const char *web_cfg_sta_ssid(void) { return s_sta_ssid; }

const char *web_cfg_ip_str(void) { return s_ip_str; }
bool web_cfg_sta_connected(void) { return s_sta_connected; }

static void webcfg_get_got_ip(const ip_event_got_ip_t *e)
{
    if (e) {
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&e->ip_info.ip));
        s_sta_connected = true;
        ESP_LOGI(TAG, "STA got IP: %s -> http://%s", s_ip_str, s_ip_str);
    }
}

/* ================================================================
 *  NVS 辅助
 * ================================================================ */
static uint8_t nvs_get_mode_raw(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, NVS_KEY_MODE, &v);
        nvs_close(h);
    }
    return v;
}

bool web_cfg_mode_requested(void)
{
    return nvs_get_mode_raw() == 1;
}

void web_cfg_set_mode(bool on)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, NVS_KEY_MODE, on ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
    if (on) {
        /* 与 U 盘模式互斥 */
        usb_msc_set_pc_mode(false);
    }
    ESP_LOGI(TAG, "webcfg mode -> %d", on ? 1 : 0);
}

static void ap_pass_load(void)
{
    nvs_handle_t h;
    size_t len = sizeof(s_ap_pass);
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_str(h, NVS_KEY_PASS, s_ap_pass, &len) != ESP_OK ||
            strlen(s_ap_pass) < 8) {
            strcpy(s_ap_pass, WEB_CFG_DEFAULT_PASS);
        }
        nvs_close(h);
    } else {
        strcpy(s_ap_pass, WEB_CFG_DEFAULT_PASS);
    }
}

esp_err_t web_cfg_set_ap_pass(const char *pass)
{
    if (pass == NULL || strlen(pass) < 8 || strlen(pass) > 63) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return ESP_FAIL;
    nvs_set_str(h, NVS_KEY_PASS, pass);
    nvs_commit(h);
    nvs_close(h);
    return ESP_OK;
}

/* AP 热点网段 IP（默认 192.168.4.1）。改后需重启生效。
 * 只接受 192.168.x.y / 10.x.x.x / 172.16-31.x.x 的基本校验（a.b.c.1 形态） */
const char *web_cfg_get_ap_ip(void)
{
    static char ip[20] = WEB_CFG_IP_ADDR;
    nvs_handle_t h;
    size_t len = sizeof(ip);
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_str(h, NVS_KEY_APIP, ip, &len) != ESP_OK || ip[0] == '\0') {
            strcpy(ip, WEB_CFG_IP_ADDR);
        }
        nvs_close(h);
    }
    return ip;
}

esp_err_t web_cfg_set_ap_ip(const char *addr)
{
    if (addr == NULL || strlen(addr) < 7 || strlen(addr) > 15) return ESP_ERR_INVALID_ARG;
    /* 简单格式校验：四段数字，每段 0~255 */
    int a, b, c, d;
    char tail;
    if (sscanf(addr, "%d.%d.%d.%d%c", &a, &b, &c, &d, &tail) != 4) return ESP_ERR_INVALID_ARG;
    if (a < 0 || a > 255 || b < 0 || b > 255 || c < 0 || c > 255 || d < 0 || d > 255)
        return ESP_ERR_INVALID_ARG;
    if (d != 1) return ESP_ERR_INVALID_ARG;   /* AP 网关一般是网段 .1 */
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return ESP_FAIL;
    nvs_set_str(h, NVS_KEY_APIP, addr);
    nvs_commit(h);
    nvs_close(h);
    return ESP_OK;
}

const char *web_cfg_ap_ssid(void)
{
    if (s_ap_ssid[0] == '\0') {
        uint8_t mac[6] = {0};
        esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
        snprintf(s_ap_ssid, sizeof(s_ap_ssid), WEB_CFG_SSID_PREFIX "%02X%02X",
                 mac[4], mac[5]);
    }
    return s_ap_ssid;
}

const char *web_cfg_ap_pass(void)
{
    if (s_ap_pass[0] == '\0') ap_pass_load();
    return s_ap_pass;
}

int web_cfg_client_count(void)
{
    wifi_sta_list_t list;
    if (esp_wifi_ap_get_sta_list(&list) != ESP_OK) return 0;
    return list.num;
}

/* ================================================================
 *  AP 启动
 * ================================================================ */
static int wifi_cfg_read_rows(char out[][2][64], int max);

static void webcfg_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)data;
    if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_AP_STACONNECTED) {
            ESP_LOGI(TAG, "client connected");
        } else if (id == WIFI_EVENT_AP_STADISCONNECTED) {
            ESP_LOGI(TAG, "client disconnected");
        } else if (id == WIFI_EVENT_STA_START) {

            esp_wifi_connect();
        } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            s_sta_connected = false;
            ESP_LOGW(TAG, "STA 断开，重试连接");
            esp_wifi_connect();
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = (const ip_event_got_ip_t *)data;
        webcfg_get_got_ip(e);
    }
}

/* STA 同网：从 wifi.cfg 取上次热点(wifi_last) 或表里第一个热点 */
static esp_err_t sta_start(void)
{
    if (s_sta_connected) return ESP_OK;

    esp_err_t r = esp_netif_init();
    if (r != ESP_OK && r != ESP_ERR_INVALID_STATE) return r;
    r = esp_event_loop_create_default();
    if (r != ESP_OK && r != ESP_ERR_INVALID_STATE) return r;

    if (s_sta_netif == NULL) {
        s_sta_netif = esp_netif_create_default_wifi_sta();
        if (s_sta_netif == NULL) return ESP_FAIL;
    }

    wifi_init_config_t icfg = WIFI_INIT_CONFIG_DEFAULT();
    r = esp_wifi_init(&icfg);
    if (r != ESP_OK && r != ESP_ERR_WIFI_INIT_STATE) {
        ESP_LOGE(TAG, "esp_wifi_init: %s", esp_err_to_name(r));
        return r;
    }
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_mode(WIFI_MODE_STA);

    /* 读 wifi.cfg 选目标热点：优先 wifi_last */
    static char rows[16][2][64];
    int n = wifi_cfg_read_rows(rows, 16);
    int pick = -1;
    char last[64] = "";
    FILE *lf = fopen(WIFI_LAST_PATH, "r");
    if (lf) {
        if (fgets(last, sizeof(last), lf)) {
            char *nl = strpbrk(last, "\r\n");
            if (nl) *nl = '\0';
        }
        fclose(lf);
    }
    for (int i = 0; i < n; i++) {
        if (last[0] && strcmp(rows[i][0], last) == 0) { pick = i; break; }
    }
    if (pick < 0 && n > 0) pick = 0;
    if (pick < 0) {
        ESP_LOGE(TAG, "STA: wifi.cfg 为空，无法连接");
        return ESP_ERR_NOT_FOUND;
    }

    wifi_config_t wcfg;
    memset(&wcfg, 0, sizeof(wcfg));
    strncpy((char *)wcfg.sta.ssid, rows[pick][0], sizeof(wcfg.sta.ssid));
    strncpy((char *)wcfg.sta.password, rows[pick][1], sizeof(wcfg.sta.password));
    strncpy(s_sta_ssid, rows[pick][0], sizeof(s_sta_ssid) - 1);
    if (strlen(rows[pick][1]) == 0) wcfg.sta.threshold.authmode = WIFI_AUTH_OPEN;

    r = esp_wifi_set_config(WIFI_IF_STA, &wcfg);
    ESP_LOGI(TAG, "STA set_config ret=%s ssid=[%s] passlen=%u", esp_err_to_name(r), rows[pick][0], (unsigned)strlen(rows[pick][1]));
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "set_config sta: %s", esp_err_to_name(r));
        return r;
    }
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                        &webcfg_wifi_event, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                        &webcfg_wifi_event, NULL, NULL);
    r = esp_wifi_start();
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_start sta: %s", esp_err_to_name(r));
        return r;
    }
    s_ap_started = true;   /* 复用“已起”标记 */
    ESP_LOGI(TAG, "STA start: SSID=%s", rows[pick][0]);
    return ESP_OK;
}

static esp_err_t ap_start(void)
{
    if (s_ap_started) return ESP_OK;

    /* SSID：ESP-RC-<MAC后4位> */
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_ap_ssid, sizeof(s_ap_ssid), WEB_CFG_SSID_PREFIX "%02X%02X",
             mac[4], mac[5]);
    ap_pass_load();

    esp_err_t r = esp_netif_init();
    if (r != ESP_OK && r != ESP_ERR_INVALID_STATE) return r;
    r = esp_event_loop_create_default();
    if (r != ESP_OK && r != ESP_ERR_INVALID_STATE) return r;

    if (s_ap_netif == NULL) {
        s_ap_netif = esp_netif_create_default_wifi_ap();
        if (s_ap_netif == NULL) return ESP_FAIL;
    }

    /* 应用 NVS 里配置的 AP 网段 IP（默认 192.168.4.1） */
    {
        const char *apip = web_cfg_get_ap_ip();
        strncpy(s_ip_str, apip, sizeof(s_ip_str) - 1);
        s_ip_str[sizeof(s_ip_str) - 1] = '\0';
        esp_netif_ip_info_t ipinfo;
        memset(&ipinfo, 0, sizeof(ipinfo));
        bool ok = (esp_netif_str_to_ip4(apip, &ipinfo.ip) == ESP_OK);
        if (ok) {
            esp_netif_str_to_ip4("255.255.255.0", &ipinfo.netmask);
            ipinfo.gw = ipinfo.ip;
            esp_netif_dhcps_stop(s_ap_netif);
            esp_netif_set_ip_info(s_ap_netif, &ipinfo);
            esp_netif_dhcps_start(s_ap_netif);
            ESP_LOGI(TAG, "AP IP set to %s", apip);
        } else {
            ESP_LOGW(TAG, "AP IP 配置无效(%s)，用默认 " WEB_CFG_IP_ADDR, apip);
        }
    }

    wifi_init_config_t icfg = WIFI_INIT_CONFIG_DEFAULT();
    r = esp_wifi_init(&icfg);
    if (r != ESP_OK && r != ESP_ERR_WIFI_INIT_STATE) {
        ESP_LOGE(TAG, "esp_wifi_init: %s", esp_err_to_name(r));
        return r;
    }
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    esp_wifi_set_mode(WIFI_MODE_AP);

    wifi_config_t wcfg;
    memset(&wcfg, 0, sizeof(wcfg));
    strncpy((char *)wcfg.ap.ssid, s_ap_ssid, sizeof(wcfg.ap.ssid) - 1);
    wcfg.ap.ssid_len = (uint8_t)strlen(s_ap_ssid);
    wcfg.ap.channel = 1;
    wcfg.ap.max_connection = 4;
    wcfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    strncpy((char *)wcfg.ap.password, s_ap_pass, sizeof(wcfg.ap.password) - 1);
    if (strlen(s_ap_pass) == 0) wcfg.ap.authmode = WIFI_AUTH_OPEN;

    r = esp_wifi_set_config(WIFI_IF_AP, &wcfg);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "set_config: %s", esp_err_to_name(r));
        return r;
    }
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                        &webcfg_wifi_event, NULL, NULL);
    r = esp_wifi_start();
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_start: %s", esp_err_to_name(r));
        return r;
    }
    s_ap_started = true;
    ESP_LOGI(TAG, "AP started: SSID=%s pass=%s IP=" WEB_CFG_IP_ADDR,
             s_ap_ssid, s_ap_pass);
    return ESP_OK;
}

/* ================================================================
 *  配置读写（SD cfg + EEPROM）
 * ================================================================ */

/* ---- wifi.cfg：SSID<TAB>密码 ---- */
static int wifi_cfg_read_rows(char out[][2][64], int max)
{
    int n = 0;
    FILE *f = fopen(WIFI_CFG_PATH, "r");
    if (f == NULL) return 0;
    char line[160];
    while (n < max && fgets(line, sizeof(line), f)) {
        char *p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '\0' || *p == '#') continue;
        char *nl = strpbrk(p, "\r\n");
        if (nl) *nl = '\0';
        char *sep = strpbrk(p, "\t|");
        if (sep) {
            *sep = '\0';
            snprintf(out[n][0], 64, "%.63s", p);
            snprintf(out[n][1], 64, "%.63s", sep + 1);
        } else {
            snprintf(out[n][0], 64, "%.63s", p);
            out[n][1][0] = '\0';
        }
        n++;
    }
    fclose(f);
    return n;
}

static void wifi_cfg_write_rows(char rows[][2][64], int n)
{
    mkdir("/sdcard/config/wifi", 0777);
    FILE *f = fopen(WIFI_CFG_PATH, "w");
    if (f == NULL) return;
    fprintf(f, "# WiFi 热点表\n");
    for (int i = 0; i < n; i++) {
        fprintf(f, "%s\t%s\n", rows[i][0], rows[i][1]);
    }
    fclose(f);
}

/* ---- 命令行参数解析 ---- */
static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/* 把一个转义序列解码写入 out（返回写入字节数，不写 '\0'） */
static int json_unescape_one(const char **pp, char *out, size_t outsz)
{
    const char *p = *pp;
    if (*p != '\\' || p[1] == '\0') { out[0] = *p; (*pp)++; return 1; }
    p++;
    switch (*p) {
    case 'n': out[0] = '\n'; *pp = p + 1; return 1;
    case 'r': out[0] = '\r'; *pp = p + 1; return 1;
    case 't': out[0] = '\t'; *pp = p + 1; return 1;
    case 'b': out[0] = '\b'; *pp = p + 1; return 1;
    case 'f': out[0] = '\f'; *pp = p + 1; return 1;
    case 'u': {
        int h0 = hexval(p[1]), h1 = hexval(p[2]), h2 = hexval(p[3]), h3 = hexval(p[4]);
        if (h0 < 0 || h1 < 0 || h2 < 0 || h3 < 0) { out[0] = 'u'; *pp = p + 1; return 1; }
        unsigned cp = (unsigned)((h0 << 12) | (h1 << 8) | (h2 << 4) | h3);
        *pp = p + 5;
        if (cp < 0x80) {
            if (outsz < 1) return 0;
            out[0] = (char)cp;
            return 1;
        } else if (cp < 0x800) {
            if (outsz < 2) return 0;
            out[0] = (char)(0xC0 | (cp >> 6));
            out[1] = (char)(0x80 | (cp & 0x3F));
            return 2;
        } else {
            if (outsz < 3) return 0;
            out[0] = (char)(0xE0 | (cp >> 12));
            out[1] = (char)(0x80 | ((cp >> 6) & 0x3F));
            out[2] = (char)(0x80 | (cp & 0x3F));
            return 3;
        }
    }
    default:
        out[0] = *p;          /* \" \\ \/ 等 */
        *pp = p + 1;
        return 1;
    }
}

int web_cfg_json_parse(char *body, const char *key, char *out, size_t outsz)
{
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    char *p = strstr(body, pat);
    if (p == NULL) return 0;
    p = strchr(p + strlen(pat), ':');
    if (p == NULL) return 0;
    p++;
    while (*p == ' ' || *p == '\t') p++;
    if (*p == '"') {
        p++;
        size_t i = 0;
        while (*p && *p != '"' && i + 1 < outsz) {
            int k = json_unescape_one((const char **)&p, out + i, outsz - i - 1);
            if (k <= 0) break;
            i += (size_t)k;
        }
        out[i] = '\0';
    } else {
        size_t i = 0;
        while (*p && *p != ',' && *p != '}' && *p != '\r' && *p != '\n' &&
               i + 1 < outsz) {
            out[i++] = *p++;
        }
        out[i] = '\0';
    }
    return 1;
}

/* ================================================================
 *  JSON 读取 GET /api/config
 * ================================================================ */
static int json_escape(char *dst, size_t dstsz, const char *src)
{
    size_t o = 0;
    for (const char *p = src; *p && o + 6 < dstsz; p++) {
        if (*p == '"' || *p == '\\') { dst[o++] = '\\'; dst[o++] = *p; }
        else if (*p == '\n') { dst[o++] = '\\'; dst[o++] = 'n'; }
        else if (*p == '\r') { dst[o++] = '\\'; dst[o++] = 'r'; }
        else dst[o++] = *p;
    }
    dst[o] = '\0';
    return (int)o;
}

/* 响应缓冲：放静态区，避免 HTTP 任务栈溢 */
static char s_resp[4096];

static void build_config_json(void)
{
    int off = 0;
    off += snprintf(s_resp + off, sizeof(s_resp) - off, "{");

    /* 蜂鸣器（EEPROM 0x88/0x90） */
    uint8_t b1[8] = {0}, b2[8] = {0};
    uint16_t dq = 700, aq = 4500, hz = 2000;
    uint8_t vol = 100, mode = 0;
    if (at24c02_read(0x88, b1, 8) == ESP_OK &&
        (uint16_t)(b1[0] | (b1[1] << 8)) == 0x5A42) {
        dq = (uint16_t)(b1[4] | (b1[5] << 8));
        aq = (uint16_t)(b1[6] | (b1[7] << 8));
    }
    if (at24c02_read(0x90, b2, 8) == ESP_OK) {
        hz = (uint16_t)(b2[0] | (b2[1] << 8));
        vol = b2[2];
        mode = b2[3];
    }
    off += snprintf(s_resp + off, sizeof(s_resp) - off,
        "\"buzzer\":{\"volume\":%u,\"tone_hz\":%u,\"dq_hz\":%u,\"aq_hz\":%u,\"mode\":%u},",
        (unsigned)vol, (unsigned)hz, (unsigned)dq, (unsigned)aq, (unsigned)mode);

    /* 开关块 0x20 + 背光/蓝牙/开机音乐 */
    uint8_t sw[8] = {0};
    uint8_t bl = 80, bt_on = 1, beep_on = 1, boot_mu_on = 0, boot_mu_idx = 0;
    if (at24c02_read(0x20, sw, 8) == ESP_OK) {
        bl = sw[3];
        bt_on = sw[4];
        beep_on = sw[5];
        boot_mu_on = sw[7] & 0x7F;
        boot_mu_idx = (sw[7] & 0x7F) ? (sw[7] & 0x7F) - 1 : 0;
    }
    off += snprintf(s_resp + off, sizeof(s_resp) - off,
        "\"backlight\":%u,\"bt_on\":%u,\"beep_on\":%u,\"boot_music_on\":%u,\"boot_music_idx\":%u,",
        (unsigned)bl, (unsigned)bt_on, (unsigned)beep_on,
        (unsigned)(boot_mu_on ? 1 : 0), (unsigned)boot_mu_idx);

    /* 2.4G（EEPROM 0x18） */
    uint8_t rf[8] = {0};
    if (at24c02_read(0x18, rf, 8) == ESP_OK) {
        off += snprintf(s_resp + off, sizeof(s_resp) - off,
            "\"rf24\":{\"channel\":%u,\"pa\":%u,\"retry\":%u,\"delay\":%u,\"pipe\":%u},",
            (unsigned)rf[2], (unsigned)rf[3], (unsigned)rf[4],
            (unsigned)(rf[5] | rf[6] << 8), (unsigned)rf[7]);
    }

    /* 电源（power_mgmt_cfg 结构） */
    const power_cfg_t *pc = power_mgmt_cfg();
    off += snprintf(s_resp + off, sizeof(s_resp) - off,
        "\"power\":{\"full_mv\":%u,\"empty_mv\":%u,\"low_mv\":%u,\"low_alarm\":%u,\"sleep_idx\":%u},",
        (unsigned)pc->full_mv, (unsigned)pc->empty_mv, (unsigned)pc->low_mv,
        (unsigned)(pc->low_alarm ? 1 : 0), (unsigned)pc->sleep_idx);

    /* WiFi 热点表 */
    static char rows[16][2][64];
    int wn = wifi_cfg_read_rows(rows, 16);
    off += snprintf(s_resp + off, sizeof(s_resp) - off, "\"wifi\":[");
    for (int i = 0; i < wn && off < (int)sizeof(s_resp) - 200; i++) {
        char e1[128], e2[128];
        json_escape(e1, sizeof(e1), rows[i][0]);
        json_escape(e2, sizeof(e2), rows[i][1]);
        off += snprintf(s_resp + off, sizeof(s_resp) - off,
            "%s{\"ssid\":\"%s\",\"pass\":\"%s\"}", i ? "," : "", e1, e2);
    }
    off += snprintf(s_resp + off, sizeof(s_resp) - off, "],");

    /* MQTT brokers（网页要能编辑，全部字段都返回） */
    off += snprintf(s_resp + off, sizeof(s_resp) - off, "\"mqtt\":[");
    int mn = mqtt_cfg_broker_count();
    for (int i = 0; i < mn && off < (int)sizeof(s_resp) - 1100; i++) {
        const mqtt_broker_t *b = mqtt_cfg_broker(i);
        if (!b) break;
        char e[1024];
        char s1[64], s2[32], s3[128], s4[64], s5[64], s6[64], s7[128], s8[128];
        json_escape(s1, sizeof(s1), b->name);
        json_escape(s2, sizeof(s2), b->protocol);
        json_escape(s3, sizeof(s3), b->host);
        json_escape(s4, sizeof(s4), b->client_id);
        json_escape(s5, sizeof(s5), b->username);
        json_escape(s6, sizeof(s6), b->password);
        json_escape(s7, sizeof(s7), b->topic_pub);
        json_escape(s8, sizeof(s8), b->topic_sub);
        snprintf(e, sizeof(e),
                 "{\"name\":\"%s\",\"protocol\":\"%s\",\"host\":\"%s\",\"port\":%u,"
                 "\"client_id\":\"%s\",\"username\":\"%s\",\"password\":\"%s\","
                 "\"topic_pub\":\"%s\",\"topic_sub\":\"%s\","
                 "\"qos_pub\":%u,\"qos_sub\":%u,\"keepalive\":%u,\"clean_session\":%u}",
                 s1, s2, s3, (unsigned)b->port, s4, s5, s6, s7, s8,
                 (unsigned)b->qos_pub, (unsigned)b->qos_sub,
                 (unsigned)b->keepalive, (unsigned)b->clean_session);
        off += snprintf(s_resp + off, sizeof(s_resp) - off, "%s%s", i ? "," : "", e);
    }
    off += snprintf(s_resp + off, sizeof(s_resp) - off, "],");

    /* 邮件（不返回授权码，只给 has_pass） */
    const mail_cfg_t *m = mail_cfg_get();
    char ehost[128], euser[128], efrom[128], eto[128], esub[128];
    json_escape(ehost, sizeof(ehost), m->smtp_host);
    json_escape(euser, sizeof(euser), m->smtp_user);
    json_escape(efrom, sizeof(efrom), m->from);
    json_escape(eto, sizeof(eto), m->to);
    json_escape(esub, sizeof(esub), m->subject);
    off += snprintf(s_resp + off, sizeof(s_resp) - off,
        "\"mail\":{\"enabled\":%u,\"host\":\"%s\",\"port\":%u,\"user\":\"%s\","
        "\"has_pass\":%u,\"from\":\"%s\",\"to\":\"%s\",\"subject\":\"%s\","
        "\"send_on_boot\":%u},",
        (unsigned)(m->enabled ? 1 : 0), ehost, (unsigned)m->smtp_port,
        euser, (unsigned)(mail_cfg_has_pass() ? 1 : 0), efrom, eto, esub,
        (unsigned)(m->send_on_boot ? 1 : 0));

    /* 蓝牙参数（bt_remote.cfg） */
    bt_remote_cfg_t bc;
    bt_remote_cfg_load(&bc);
    off += snprintf(s_resp + off, sizeof(s_resp) - off,
        "\"bt\":{\"name_suffix\":%u,\"tx_power\":%d,\"interval\":%u,\"auto_conn\":%u},",
        (unsigned)bc.name_suffix, (int)bc.tx_power, (unsigned)bc.interval_idx,
        (unsigned)bc.auto_conn);

    /* WiFi 总开关（EEPROM 0x08）+ AP 热点名/密码 + 开机次数 */
    uint8_t wb[8] = {0};
    uint8_t wifi_on = 1;
    if (at24c02_read(0x08, wb, 8) == ESP_OK) wifi_on = wb[2] ? 1 : 0;
    char eap[80];
    json_escape(eap, sizeof(eap), web_cfg_ap_pass());
    char eapip[24];
    json_escape(eapip, sizeof(eapip), web_cfg_get_ap_ip());
    off += snprintf(s_resp + off, sizeof(s_resp) - off,
        "\"wifi_on\":%u,\"ap_ssid\":\"%s\",\"ap_pass\":\"%s\",\"ap_ip\":\"%s\","
        "\"boot_count\":%u,\"fw_temp_ok\":1,",
        (unsigned)wifi_on, web_cfg_ap_ssid() ? web_cfg_ap_ssid() : "",
        eap, eapip, (unsigned)at24c02_boot_count());

    /* WS2812 预设：运行时值（这里没有对外 getter，返回 0） */
    off += snprintf(s_resp + off, sizeof(s_resp) - off, "\"rgb_preset\":0}");

    ESP_LOGI(TAG, "config json %d bytes", off);
}

/* ================================================================
 *  HTTP 处理器
 * ================================================================ */

/* 读 body（最多 4KB） */
static char s_reqbody[4096];
static int read_body(httpd_req_t *req)
{
    int len = req->content_len;
    if (len <= 0) return 0;
    if (len >= (int)sizeof(s_reqbody)) len = (int)sizeof(s_reqbody) - 1;
    int off = 0;
    while (off < len) {
        int r = httpd_req_recv(req, s_reqbody + off, len - off);
        if (r <= 0) break;
        off += r;
    }
    s_reqbody[off] = '\0';
    return off;
}

#define WEB_CFG_HTML_PATH  "/sdcard/config/web/index.html"
#define WEB_CFG_COOKIE     "wcauth"

/* 会话：登录成功随机生成一个 8 位 hex token，放在 cookie 里；重启失效。
 * 只支持单会话（ESP 网页配置场景够用）。 */
static char s_session[16] = "";

static bool session_check(httpd_req_t *req)
{
    if (s_session[0] == '\0') return false;
    size_t len = httpd_req_get_hdr_value_len(req, "Cookie");
    if (len == 0 || len > 256) return false;
    char buf[260];
    if (httpd_req_get_hdr_value_str(req, "Cookie", buf, sizeof(buf)) != ESP_OK)
        return false;
    /* 在 Cookie 里找 "wcauth=<token>" */
    char key[32];
    snprintf(key, sizeof(key), "wcauth=%s", s_session);
    return strstr(buf, key) != NULL;
}

static void session_new(void)
{
    snprintf(s_session, sizeof(s_session), "%08lx",
             (unsigned long)(esp_random() & 0xFFFFFFFFu));
}

/* 未登录：页面类返回 401（网页 JS 会跳登录），API 类返回 401 JSON */
static esp_err_t require_login(httpd_req_t *req)
{
    if (session_check(req)) return ESP_OK;
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, "{\"ok\":false,\"need_login\":true}", HTTPD_RESP_USE_STRLEN);
    return ESP_FAIL;
}

/* ---- POST /api/login：{"pass":"0000000000000000"} 或 {"pass":[0,0,...] } ---- */
static esp_err_t h_login(httpd_req_t *req)
{
    int n = read_body(req);
    if (n <= 0) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_send(req, "{\"ok\":false}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    uint8_t want[WEB_CFG_PASS_LEN];
    web_cfg_pass_get(want);
    uint8_t got[WEB_CFG_PASS_LEN];
    memset(got, 0xFF, sizeof(got));
    bool has = false;
    char v[64];
    if (web_cfg_json_parse(s_reqbody, "pass", v, sizeof(v))) {
        /* 接受 8 位 hex 字符串（4 字节），或 "00 00 .." 带空格格式 */
        char hex[32];
        int k = 0;
        for (int i = 0; v[i] && k < WEB_CFG_PASS_LEN * 2; i++) {
            if ((v[i] >= '0' && v[i] <= '9') || (v[i] >= 'a' && v[i] <= 'f') ||
                (v[i] >= 'A' && v[i] <= 'F')) hex[k++] = v[i];
        }
        if (k == WEB_CFG_PASS_LEN * 2) {
            for (int i = 0; i < WEB_CFG_PASS_LEN; i++) {
                char b[3] = { hex[i * 2], hex[i * 2 + 1], 0 };
                got[i] = (uint8_t)strtoul(b, NULL, 16);
            }
            has = true;
        }
    } else {
        /* 数组形式 "pass":[0,0,0,0,0,0,0,0] */
        char *p = strstr(s_reqbody, "\"pass\"");
        p = p ? strchr(p, '[') : NULL;
        if (p) {
            p++;
            int k = 0;
            while (*p && k < WEB_CFG_PASS_LEN) {
                while (*p == ' ' || *p == ',') p++;
                if ((*p >= '0' && *p <= '9') || (*p >= 'a' && *p <= 'f') ||
                    (*p >= 'A' && *p <= 'F')) {
                    char *end = NULL;
                    got[k++] = (uint8_t)strtoul(p, &end, 16);
                    if (end == p) break;
                    p = end;
                } else if (*p == ']') break;
                else break;
            }
            has = (k == WEB_CFG_PASS_LEN);
        }
    }
    if (has && memcmp(got, want, WEB_CFG_PASS_LEN) == 0) {
        session_new();
        char ck[64];
        snprintf(ck, sizeof(ck), "wcauth=%s; Path=/; Max-Age=86400", s_session);
        httpd_resp_set_hdr(req, "Set-Cookie", ck);
        httpd_resp_set_type(req, "application/json; charset=utf-8");
        httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, "{\"ok\":false}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* ---- POST /api/logout ---- */
static esp_err_t h_logout(httpd_req_t *req)
{
    s_session[0] = '\0';
    httpd_resp_set_hdr(req, "Set-Cookie", "wcauth=; Path=/; Max-Age=0");
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* 页面放 SD 卡（/sdcard/config/web/index.html），改页面不用重烧固件；
 * 读不到就退回固件内置的 JSON 风格旧页。每次请求都读卡，文件小无所谓。 */
static esp_err_t h_index(httpd_req_t *req)
{
    extern const char web_cfg_html[];
    extern const size_t web_cfg_html_len;

    FILE *f = fopen(WEB_CFG_HTML_PATH, "r");
    if (f != NULL) {
        fseek(f, 0, SEEK_END);
        long sz = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (sz > 0 && sz < 64 * 1024) {
            httpd_resp_set_type(req, "text/html; charset=utf-8");
            char buf[1024];
            size_t n;
            while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
                if (httpd_resp_send_chunk(req, buf, (ssize_t)n) != ESP_OK) break;
            }
            httpd_resp_send_chunk(req, NULL, 0);
            fclose(f);
            return ESP_OK;
        }
        fclose(f);
    }
    /* fallback：固件内置旧页 */
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_send(req, web_cfg_html, web_cfg_html_len);
    return ESP_OK;
}

static esp_err_t h_config_get(httpd_req_t *req)
{
    if (require_login(req) != ESP_OK) return ESP_OK;
    build_config_json();
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, s_resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t h_config_post(httpd_req_t *req)
{
    if (require_login(req) != ESP_OK) return ESP_OK;
    int n = read_body(req);
    if (n <= 0) {
        httpd_resp_send(req, "{}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    char v[128];

    /* ---- 蜂鸣器 ---- */
    if (strstr(s_reqbody, "\"buzzer\"")) {
        uint8_t b1[8] = {0}, b2[8] = {0};
        if (at24c02_read(0x88, b1, 8) != ESP_OK) memset(b1, 0, sizeof(b1));
        if (at24c02_read(0x90, b2, 8) != ESP_OK) memset(b2, 0, sizeof(b2));
        b1[0] = 0x42; b1[1] = 0x5A; b1[2] = 1;
        if (web_cfg_json_parse(s_reqbody, "dq_hz", v, sizeof(v))) {
            uint16_t x = (uint16_t)atoi(v);
            if (x >= 100 && x <= 8000) { b1[4] = x & 0xFF; b1[5] = x >> 8; }
        }
        if (web_cfg_json_parse(s_reqbody, "aq_hz", v, sizeof(v))) {
            uint16_t x = (uint16_t)atoi(v);
            if (x >= 100 && x <= 8000) { b1[6] = x & 0xFF; b1[7] = x >> 8; }
        }
        if (web_cfg_json_parse(s_reqbody, "tone_hz", v, sizeof(v))) {
            uint16_t x = (uint16_t)atoi(v);
            if (x >= 100 && x <= 8000) { b2[0] = x & 0xFF; b2[1] = x >> 8; }
        }
        if (web_cfg_json_parse(s_reqbody, "volume", v, sizeof(v))) {
            int x = atoi(v);
            if (x < 0) x = 0;
            if (x > 100) x = 100;
            b2[2] = (uint8_t)x;
        }
        if (web_cfg_json_parse(s_reqbody, "mode", v, sizeof(v))) {
            b2[3] = (uint8_t)(atoi(v) ? 1 : 0);
        }
        uint8_t crc = 0xA5;
        for (int i = 4; i < 8; i++) crc ^= b1[i];
        b1[3] = crc;
        at24c02_write(0x88, b1, 8);
        at24c02_write(0x90, b2, 8);
    }

    /* ---- 开关块 0x20：背光/蓝牙/开机音乐 ---- */
    if (strstr(s_reqbody, "\"backlight\"") || strstr(s_reqbody, "\"bt_on\"") ||
        strstr(s_reqbody, "\"boot_music")) {
        uint8_t sw[8] = {0};
        if (at24c02_read(0x20, sw, 8) != ESP_OK) memset(sw, 0, sizeof(sw));
        if (web_cfg_json_parse(s_reqbody, "backlight", v, sizeof(v))) {
            int x = atoi(v);
            if (x < 4) x = 4;
            if (x > 100) x = 100;
            sw[3] = (uint8_t)x;
        }
        if (web_cfg_json_parse(s_reqbody, "bt_on", v, sizeof(v)))
            sw[4] = atoi(v) ? 1 : 0;
        if (web_cfg_json_parse(s_reqbody, "boot_music_on", v, sizeof(v))) {
            uint8_t cur = sw[7] & 0x7F;
            sw[7] = (uint8_t)((sw[7] & 0x80) | (atoi(v) ? (cur ? cur : 1) : 0));
        }
        if (web_cfg_json_parse(s_reqbody, "boot_music_idx", v, sizeof(v))) {
            int x = atoi(v);
            if (x < 0) x = 0;
            if (x > 98) x = 98;
            sw[7] = (uint8_t)((sw[7] & 0x80) | (x + 1));
        }
        uint8_t crc = 0xA5;
        for (int i = 3; i < 8; i++) crc ^= sw[i];
        sw[2] = crc;
        at24c02_write(0x20, sw, 8);
    }

    /* ---- WiFi 总开关（EEPROM 0x08 页：magic(2)+enabled(1)+保留(5)） ---- */
    if (strstr(s_reqbody, "\"wifi_on\"") && web_cfg_json_parse(s_reqbody, "wifi_on", v, sizeof(v))) {
        uint8_t wb[8] = {0};
        if (at24c02_read(0x08, wb, 8) != ESP_OK) memset(wb, 0, sizeof(wb));
        wb[0] = 0x46; wb[1] = 0x57;    /* 'WF' magic 小端（与 wifi_link 一致） */
        wb[2] = atoi(v) ? 1 : 0;
        at24c02_write(0x08, wb, 8);
        wifi_link_set_enabled(atoi(v) != 0);
    }

    /* ---- AP 热点密码（NVS webcfg/ap_pass） ---- */
    if (web_cfg_json_parse(s_reqbody, "ap_pass", v, sizeof(v))) {
        if (strlen(v) >= 8 && strlen(v) <= 63) web_cfg_set_ap_pass(v);
    }

    /* ---- AP 网段 IP（NVS webcfg/ap_ip，重启生效） ---- */
    if (web_cfg_json_parse(s_reqbody, "ap_ip", v, sizeof(v))) {
        web_cfg_set_ap_ip(v);
    }

    /* ---- 开机次数清零 ---- */
    if (web_cfg_json_parse(s_reqbody, "reset_boot_count", v, sizeof(v)) && atoi(v)) {
        at24c02_reset_boot_count();
    }

    /* ---- 2.4G（0x18） ---- */
    if (strstr(s_reqbody, "\"rf24\"")) {
        uint8_t rf[8] = {0};
        if (at24c02_read(0x18, rf, 8) != ESP_OK) memset(rf, 0, sizeof(rf));
        if (web_cfg_json_parse(s_reqbody, "channel", v, sizeof(v))) rf[2] = (uint8_t)atoi(v);
        if (web_cfg_json_parse(s_reqbody, "pa", v, sizeof(v))) rf[3] = (uint8_t)atoi(v);
        if (web_cfg_json_parse(s_reqbody, "retry", v, sizeof(v))) rf[4] = (uint8_t)atoi(v);
        if (web_cfg_json_parse(s_reqbody, "delay", v, sizeof(v))) {
            uint16_t x = (uint16_t)atoi(v);
            rf[5] = x & 0xFF; rf[6] = x >> 8;
        }
        if (web_cfg_json_parse(s_reqbody, "pipe", v, sizeof(v))) rf[7] = (uint8_t)atoi(v);
        at24c02_write(0x18, rf, 8);
    }

    /* ---- 电源（power_mgmt setter） ---- */
    if (strstr(s_reqbody, "\"power\"")) {
        if (web_cfg_json_parse(s_reqbody, "full_mv", v, sizeof(v)))
            power_mgmt_set_full_mv((uint16_t)atoi(v));
        if (web_cfg_json_parse(s_reqbody, "empty_mv", v, sizeof(v)))
            power_mgmt_set_empty_mv((uint16_t)atoi(v));
        if (web_cfg_json_parse(s_reqbody, "low_mv", v, sizeof(v)))
            power_mgmt_set_low_mv((uint16_t)atoi(v));
        if (web_cfg_json_parse(s_reqbody, "low_alarm", v, sizeof(v)))
            power_mgmt_set_low_alarm(atoi(v) ? true : false);
        if (web_cfg_json_parse(s_reqbody, "sleep_idx", v, sizeof(v))) {
            int x = atoi(v);
            if (x < 0) x = 0;
            if (x >= POWER_SLEEP_GEARS) x = POWER_SLEEP_GEARS - 1;
            power_mgmt_set_sleep_idx((uint8_t)x);
        }
        power_mgmt_save_cfg();
    }

    /* ---- WiFi 热点表（整表替换） ----
     * body: {"wifi":[{"ssid":"a","pass":"b"},{"ssid":"c","pass":""}]}
     * 逐对象解析：每个 { ... } 里的 "ssid" 和可选 "pass"。 */
    if (strstr(s_reqbody, "\"wifi\"")) {
        static char rows[16][2][64];
        int n = 0;
        char *p = strstr(s_reqbody, "\"wifi\"");
        p = p ? strchr(p, '[') : NULL;
        if (p) {
            p++;
            while (*p && n < 16) {
                char *ob = strchr(p, '{');
                if (ob == NULL) break;
                char *oe = strchr(ob, '}');
                if (oe == NULL) break;
                /* 拷出对象到临时串，便于用同一 JSON 解析 */
                size_t olen = (size_t)(oe - ob + 1);
                if (olen >= 300) olen = 299;
                char obj[300];
                memcpy(obj, ob, olen);
                obj[olen] = '\0';
                rows[n][0][0] = '\0';
                rows[n][1][0] = '\0';
                char v[80];
                if (web_cfg_json_parse(obj, "ssid", v, sizeof(v)) && v[0]) {
                    strncpy(rows[n][0], v, 63);
                    rows[n][0][63] = '\0';
                    if (web_cfg_json_parse(obj, "pass", v, sizeof(v))) {
                        strncpy(rows[n][1], v, 63);
                        rows[n][1][63] = '\0';
                    }
                    n++;
                }
                p = oe + 1;
            }
        }
        /* 允许清空整表：{"wifi":[]} → n==0 也要写 */
        if (strstr(s_reqbody, "\"wifi\"") && strchr(strstr(s_reqbody, "\"wifi\""), '[')) {
            wifi_cfg_write_rows(rows, n);
        }
        wifi_link_ap_reload();
    }

    /* ---- MQTT broker 列表（整表替换） ----
     * body: {"mqtt":[{"name":..,"protocol":..,"host":..,"port":..,"client_id":..,
     *   "username":..,"password":..,"topic_pub":..,"topic_sub":..,
     *   "qos_pub":..,"qos_sub":..,"keepalive":..,"clean_session":..}, ...]}
     * 写 /sdcard/config/mqtt/mqtt.cfg（13 个 Tab 字段），写入后 reload。 */
    if (strstr(s_reqbody, "\"mqtt\"")) {
        static char rows[8][13][128];
        int n = 0;
        char *p = strstr(s_reqbody, "\"mqtt\"");
        p = p ? strchr(p, '[') : NULL;
        if (p) {
            p++;
            while (*p && n < 8) {
                char *ob = strchr(p, '{');
                if (ob == NULL) break;
                char *oe = strchr(ob, '}');
                if (oe == NULL) break;
                size_t olen = (size_t)(oe - ob + 1);
                if (olen >= 1200) olen = 1199;
                char obj[1200];
                memcpy(obj, ob, olen);
                obj[olen] = '\0';
                char v[256];
                memset(rows[n], 0, sizeof(rows[n]));
                /* name / protocol / host */
                if (!web_cfg_json_parse(obj, "name", v, sizeof(v)) || !v[0])
                    snprintf(v, sizeof(v), "broker_%d", n + 1);
                strncpy(rows[n][0], v, 31);
                if (web_cfg_json_parse(obj, "protocol", v, sizeof(v)) && v[0])
                    strncpy(rows[n][1], v, 7);
                else
                    strncpy(rows[n][1], "tcp", 7);
                if (!web_cfg_json_parse(obj, "host", v, sizeof(v)) || !v[0]) {
                    p = oe + 1;
                    continue;    /* 没有 host 的条目丢掉 */
                }
                strncpy(rows[n][2], v, 63);
                if (web_cfg_json_parse(obj, "port", v, sizeof(v)))
                    snprintf(rows[n][3], 127, "%u", (unsigned)atoi(v));
                if (web_cfg_json_parse(obj, "client_id", v, sizeof(v)))
                    strncpy(rows[n][4], v, 31);
                if (web_cfg_json_parse(obj, "username", v, sizeof(v)))
                    strncpy(rows[n][5], v, 31);
                if (web_cfg_json_parse(obj, "password", v, sizeof(v)))
                    strncpy(rows[n][6], v, 31);
                if (web_cfg_json_parse(obj, "topic_pub", v, sizeof(v)))
                    strncpy(rows[n][7], v, 63);
                if (web_cfg_json_parse(obj, "topic_sub", v, sizeof(v)))
                    strncpy(rows[n][8], v, 63);
                if (web_cfg_json_parse(obj, "qos_pub", v, sizeof(v)))
                    snprintf(rows[n][9], 127, "%u", (unsigned)atoi(v));
                if (web_cfg_json_parse(obj, "qos_sub", v, sizeof(v)))
                    snprintf(rows[n][10], 127, "%u", (unsigned)atoi(v));
                if (web_cfg_json_parse(obj, "keepalive", v, sizeof(v)))
                    snprintf(rows[n][11], 127, "%u", (unsigned)atoi(v));
                if (web_cfg_json_parse(obj, "clean_session", v, sizeof(v)))
                    snprintf(rows[n][12], 127, "%u", (unsigned)atoi(v));
                n++;
                p = oe + 1;
            }
        }
        /* 写文件（空表也写） */
        mkdir("/sdcard/config/mqtt", 0777);
        FILE *mf = fopen(MQTT_CFG_PATH, "w");
        if (mf) {
            fprintf(mf, "# MQTT Broker 列表（网页配置生成）\n");
            for (int i = 0; i < n; i++) {
                fprintf(mf, "%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n",
                        rows[i][0], rows[i][1], rows[i][2], rows[i][3],
                        rows[i][4], rows[i][5], rows[i][6], rows[i][7],
                        rows[i][8], rows[i][9], rows[i][10], rows[i][11],
                        rows[i][12]);
            }
            fclose(mf);
        }
        mqtt_cfg_reload();
    }

    /* ---- 邮件 ---- */
    if (strstr(s_reqbody, "\"mail\"")) {
        const mail_cfg_t *m = mail_cfg_get();
        (void)m;
        if (web_cfg_json_parse(s_reqbody, "enabled", v, sizeof(v)))
            mail_cfg_set_enabled(atoi(v) != 0);
        if (web_cfg_json_parse(s_reqbody, "host", v, sizeof(v)))
            mail_cfg_set_field(MAIL_FIELD_HOST, v);
        if (web_cfg_json_parse(s_reqbody, "port", v, sizeof(v)))
            mail_cfg_set_field(MAIL_FIELD_PORT, v);
        if (web_cfg_json_parse(s_reqbody, "user", v, sizeof(v)))
            mail_cfg_set_field(MAIL_FIELD_USER, v);
        if (web_cfg_json_parse(s_reqbody, "pass", v, sizeof(v)) && v[0])
            mail_cfg_set_field(MAIL_FIELD_PASS, v);
        if (web_cfg_json_parse(s_reqbody, "from", v, sizeof(v)))
            mail_cfg_set_field(MAIL_FIELD_FROM, v);
        if (web_cfg_json_parse(s_reqbody, "to", v, sizeof(v)))
            mail_cfg_set_field(MAIL_FIELD_TO, v);
        if (web_cfg_json_parse(s_reqbody, "subject", v, sizeof(v)))
            mail_cfg_set_field(MAIL_FIELD_SUBJECT, v);
    }

    /* ---- 蓝牙参数 ---- */
    if (strstr(s_reqbody, "\"bt\"")) {
        bt_remote_cfg_t bc;
        bt_remote_cfg_load(&bc);
        if (web_cfg_json_parse(s_reqbody, "name_suffix", v, sizeof(v)))
            bc.name_suffix = (uint8_t)atoi(v);
        if (web_cfg_json_parse(s_reqbody, "tx_power", v, sizeof(v)))
            bc.tx_power = (int8_t)atoi(v);
        if (web_cfg_json_parse(s_reqbody, "interval", v, sizeof(v)))
            bc.interval_idx = (uint8_t)atoi(v);
        if (web_cfg_json_parse(s_reqbody, "auto_conn", v, sizeof(v)))
            bc.auto_conn = (uint8_t)(atoi(v) ? 1 : 0);
        bt_remote_cfg_save(&bc);
    }

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* ---- GET /api/status ---- */
static void build_status_json(void)
{
    uint16_t boot = (uint16_t)at24c02_boot_count();
    web_cfg_net_t nm = web_cfg_get_net_mode();
    int wifi_st;
    if (nm == WEB_CFG_NET_STA)
        wifi_st = s_sta_connected ? 3 : 2;   /* 3=已连 2=连接中 */
    else
        wifi_st = 3;                          /* AP 热点已起 */
    int mqtt_st = (int)mqtt_cfg_state();
    int64_t up = esp_timer_get_time() / 1000000;
    sd3078_time_t rt;
    bool has_rt = (sd3078_read_time(&rt) == ESP_OK);
    attitude_snapshot_t snap;
    bool has_att = attitude_get(&snap) && snap.valid;
    snprintf(s_resp, sizeof(s_resp),
        "{\"fw\":\"%s\",\"boot_count\":%u,\"uptime_s\":%lld,\"wifi_state\":%d,"
        "\"mqtt_state\":%d,\"control_active\":0,\"rtc\":\"%04d-%02d-%02d %02d:%02d:%02d\","
        "\"free_heap\":%u,\"ap_clients\":%d,\"net_mode\":\"%s\",\"ip\":\"%s\","
        "\"sta_connected\":%s,\"temp_c\":%.1f,\"pitch\":%.1f,\"roll\":%.1f,"
        "\"yaw\":%.1f,\"attValid\":%s}",
        FW_VERSION, (unsigned)boot, (long long)up, wifi_st, mqtt_st,
        has_rt ? rt.year : 0, has_rt ? rt.month : 0, has_rt ? rt.day : 0,
        has_rt ? rt.hour : 0, has_rt ? rt.minute : 0, has_rt ? rt.second : 0,
        (unsigned)esp_get_free_heap_size(), web_cfg_client_count(),
        nm == WEB_CFG_NET_STA ? "STA" : "AP", web_cfg_ip_str(),
        (nm == WEB_CFG_NET_STA && s_sta_connected) ? "true" : "false",
        has_att ? snap.temp_c : 0.0f, has_att ? snap.pitch : 0.0f,
        has_att ? snap.roll : 0.0f, has_att ? snap.yaw : 0.0f,
        has_att ? "true" : "false");
}

static esp_err_t h_status(httpd_req_t *req)
{
    if (require_login(req) != ESP_OK) return ESP_OK;
    build_status_json();
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, s_resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* ---- POST /api/wifi/scan ---- */
static esp_err_t h_wifi_scan(httpd_req_t *req)
{
    if (require_login(req) != ESP_OK) return ESP_OK;
    wifi_scan_config_t sc = { .ssid = NULL, .bssid = NULL, .channel = 0,
                              .show_hidden = false };
    esp_wifi_scan_start(&sc, true);
    uint16_t num = 20;
    wifi_ap_record_t recs[20];
    esp_wifi_scan_get_ap_num(&num);
    if (num > 20) num = 20;
    esp_wifi_scan_get_ap_records(&num, recs);
    int off = snprintf(s_resp, sizeof(s_resp), "[");
    bool first = true;
    for (int i = 0; i < num && off < (int)sizeof(s_resp) - 160; i++) {
        char e[128];
        json_escape(e, sizeof(e), (char *)recs[i].ssid);
        /* 同名 SSID 只保留信号最强的那个（避免多 AP 重复显示） */
        bool dup = false;
        for (int j = 0; j < i; j++) {
            if (strcmp((char *)recs[i].ssid, (char *)recs[j].ssid) == 0 &&
                recs[j].rssi >= recs[i].rssi) { dup = true; break; }
        }
        if (dup) continue;
        off += snprintf(s_resp + off, sizeof(s_resp) - off,
            "%s{\"ssid\":\"%s\",\"rssi\":%d}", first ? "" : ",",
            e, (int)recs[i].rssi);
        first = false;
    }
    snprintf(s_resp + off, sizeof(s_resp) - off, "]");
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, s_resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* ---- POST /api/reboot ---- */
static esp_err_t h_reboot(httpd_req_t *req)
{
    if (require_login(req) != ESP_OK) return ESP_OK;
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
    return ESP_OK;
}

#define PUSHME_CFG_PATH   "/sdcard/config/mqtt/pushme.cfg"
#define PUSHME_DEFAULT_SRV "https://push.i-i.me"

static char s_pushme_key[64] = "";
static char s_pushme_srv[128] = PUSHME_DEFAULT_SRV;
static char s_pushme_title[64] = "ESP32遥控器";
static char s_pushme_content[128] = "";
static char s_pushme_type[16] = "text";

/* ---- POST /api/pushme/config：改 pushme.cfg（push_key/server/title/content/type） ---- */
static esp_err_t h_pushme_config(httpd_req_t *req)
{
    if (require_login(req) != ESP_OK) return ESP_OK;
    int n = read_body(req);
    if (n <= 0) {
        httpd_resp_set_type(req, "application/json; charset=utf-8");
        httpd_resp_send(req, "{\"ok\":false}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    char v[128];
    if (web_cfg_json_parse(s_reqbody, "push_key", v, sizeof(v))) {
        strncpy(s_pushme_key, v, sizeof(s_pushme_key) - 1);
        s_pushme_key[sizeof(s_pushme_key) - 1] = '\0';
    }
    if (web_cfg_json_parse(s_reqbody, "server", v, sizeof(v)) && v[0]) {
        strncpy(s_pushme_srv, v, sizeof(s_pushme_srv) - 1);
        s_pushme_srv[sizeof(s_pushme_srv) - 1] = '\0';
    }
    if (web_cfg_json_parse(s_reqbody, "title", v, sizeof(v))) {
        strncpy(s_pushme_title, v, sizeof(s_pushme_title) - 1);
        s_pushme_title[sizeof(s_pushme_title) - 1] = '\0';
    }
    if (web_cfg_json_parse(s_reqbody, "content", v, sizeof(v))) {
        strncpy(s_pushme_content, v, sizeof(s_pushme_content) - 1);
        s_pushme_content[sizeof(s_pushme_content) - 1] = '\0';
    }
    if (web_cfg_json_parse(s_reqbody, "type", v, sizeof(v)) && v[0]) {
        strncpy(s_pushme_type, v, sizeof(s_pushme_type) - 1);
        s_pushme_type[sizeof(s_pushme_type) - 1] = '\0';
    }
    mkdir("/sdcard/config/mqtt", 0777);
    FILE *f = fopen(PUSHME_CFG_PATH, "w");
    if (f) {
        fprintf(f, "# PushMe 推送配置（网页写入）\n");
        fprintf(f, "push_key=%s\n", s_pushme_key);
        fprintf(f, "server=%s\n", s_pushme_srv);
        fprintf(f, "title=%s\n", s_pushme_title);
        fprintf(f, "content=%s\n", s_pushme_content);
        fprintf(f, "type=%s\n", s_pushme_type);
        fclose(f);
    }
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* ---- POST /api/pushme/test：发送一条 PushMe 测试推送 ---- */
static esp_err_t h_pushme_test(httpd_req_t *req)
{
    if (require_login(req) != ESP_OK) return ESP_OK;
    esp_err_t r = web_cfg_pushme_send(NULL, NULL);
    char buf[64];
    snprintf(buf, sizeof(buf), "{\"ok\":%s}", r == ESP_OK ? "true" : "false");
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, buf, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* ================================================================
 *  PushMe 推送：读 /sdcard/config/mqtt/pushme.cfg + HTTP POST 到服务器
 * ================================================================ */

static void pushme_trim(char *s)
{
    size_t n = strlen(s);
    while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r' ||
                     s[n - 1] == ' ' || s[n - 1] == '\t')) s[--n] = '\0';
    char *p = s;
    while (*p == ' ' || *p == '\t') p++;
    if (p != s) memmove(s, p, strlen(p) + 1);
}

esp_err_t web_cfg_pushme_load(void)
{
    s_pushme_key[0] = '\0';
    strncpy(s_pushme_srv, PUSHME_DEFAULT_SRV, sizeof(s_pushme_srv) - 1);
    strncpy(s_pushme_title, "ESP32遥控器", sizeof(s_pushme_title) - 1);
    s_pushme_content[0] = '\0';
    strncpy(s_pushme_type, "text", sizeof(s_pushme_type) - 1);

    FILE *f = fopen(PUSHME_CFG_PATH, "r");
    if (f == NULL) {
        ESP_LOGW(TAG, "pushme.cfg 不存在");
        return ESP_ERR_NOT_FOUND;
    }
    char line[256];
    bool first = true;
    while (fgets(line, sizeof(line), f)) {
        char *p = line;
        if (first) {
            if ((unsigned char)p[0] == 0xEF && (unsigned char)p[1] == 0xBB &&
                (unsigned char)p[2] == 0xBF) p += 3;
            first = false;
        }
        pushme_trim(p);
        if (*p == '\0' || *p == '#') continue;
        char *eq = strchr(p, '=');
        if (!eq) continue;
        *eq = '\0';
        char *k = p;
        char *val = eq + 1;
        pushme_trim(k);
        pushme_trim(val);
        if (strcmp(k, "push_key") == 0) {
            strncpy(s_pushme_key, val, sizeof(s_pushme_key) - 1);
            s_pushme_key[sizeof(s_pushme_key) - 1] = '\0';
        } else if (strcmp(k, "server") == 0 && val[0]) {
            strncpy(s_pushme_srv, val, sizeof(s_pushme_srv) - 1);
            s_pushme_srv[sizeof(s_pushme_srv) - 1] = '\0';
        } else if (strcmp(k, "title") == 0) {
            strncpy(s_pushme_title, val, sizeof(s_pushme_title) - 1);
            s_pushme_title[sizeof(s_pushme_title) - 1] = '\0';
        } else if (strcmp(k, "content") == 0) {
            strncpy(s_pushme_content, val, sizeof(s_pushme_content) - 1);
            s_pushme_content[sizeof(s_pushme_content) - 1] = '\0';
        } else if (strcmp(k, "type") == 0 && val[0]) {
            strncpy(s_pushme_type, val, sizeof(s_pushme_type) - 1);
            s_pushme_type[sizeof(s_pushme_type) - 1] = '\0';
        }
    }
    fclose(f);
    ESP_LOGI(TAG, "pushme 已加载：key=%s server=%s title=%s type=%s",
             s_pushme_key[0] ? "已设置" : "(空)", s_pushme_srv, s_pushme_title,
             s_pushme_type);
    return s_pushme_key[0] ? ESP_OK : ESP_ERR_NOT_FOUND;
}

const char *web_cfg_pushme_key(void)
{
    return s_pushme_key;
}

/* ---- GET /api/pushme/config：读 pushme.cfg 各字段（不返回给未登录者） ---- */
static esp_err_t h_pushme_get(httpd_req_t *req)
{
    if (require_login(req) != ESP_OK) return ESP_OK;
    /* 优先用内存里已加载的；没加载过就读一遍 */
    if (s_pushme_key[0] == '\0') web_cfg_pushme_load();
    char ekey[128], esrv[192], etitle[128], econtent[256], etype[32];
    json_escape(ekey, sizeof(ekey), s_pushme_key);
    json_escape(esrv, sizeof(esrv), s_pushme_srv);
    json_escape(etitle, sizeof(etitle), s_pushme_title);
    json_escape(econtent, sizeof(econtent), s_pushme_content);
    json_escape(etype, sizeof(etype), s_pushme_type);
    snprintf(s_resp, sizeof(s_resp),
             "{\"push_key\":\"%s\",\"server\":\"%s\",\"title\":\"%s\","
             "\"content\":\"%s\",\"type\":\"%s\"}",
             ekey, esrv, etitle, econtent, etype);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, s_resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* ---- GET /api/pass：读当前网页登录密码（4 字节 hex），需已登录 ---- */
static esp_err_t h_pass_get(httpd_req_t *req)
{
    if (require_login(req) != ESP_OK) return ESP_OK;
    uint8_t p[WEB_CFG_PASS_LEN];
    web_cfg_pass_get(p);
    snprintf(s_resp, sizeof(s_resp),
             "{\"pass\":\"%02X%02X%02X%02X\"}", p[0], p[1], p[2], p[3]);
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, s_resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* ---- POST /api/pass：改网页登录密码 {"pass":"00010000"}（8 位 hex） ---- */
static esp_err_t h_pass_set(httpd_req_t *req)
{
    if (require_login(req) != ESP_OK) return ESP_OK;
    int n = read_body(req);
    if (n <= 0) {
        httpd_resp_send(req, "{\"ok\":false}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    char v[32];
    bool ok = false;
    if (web_cfg_json_parse(s_reqbody, "pass", v, sizeof(v))) {
        char hex[16];
        int k = 0;
        for (int i = 0; v[i] && k < WEB_CFG_PASS_LEN * 2; i++) {
            if ((v[i] >= '0' && v[i] <= '9') || (v[i] >= 'a' && v[i] <= 'f') ||
                (v[i] >= 'A' && v[i] <= 'F')) hex[k++] = v[i];
        }
        if (k == WEB_CFG_PASS_LEN * 2) {
            uint8_t p[WEB_CFG_PASS_LEN];
            for (int i = 0; i < WEB_CFG_PASS_LEN; i++) {
                char b[3] = { hex[i * 2], hex[i * 2 + 1], 0 };
                p[i] = (uint8_t)strtoul(b, NULL, 16);
            }
            ok = (web_cfg_pass_set(p) == ESP_OK);
        }
    }
    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_send(req, ok ? "{\"ok\":true}" : "{\"ok\":false}",
                    HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

/* URL 编码（application/x-www-form-urlencoded） */
static void url_encode(char *dst, size_t dstsz, const char *src)
{
    size_t o = 0;
    for (const unsigned char *p = (const unsigned char *)src; *p && o + 4 < dstsz; p++) {
        if ((*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z') ||
            (*p >= '0' && *p <= '9') || *p == '-' || *p == '_' ||
            *p == '.' || *p == '~') {
            dst[o++] = (char)*p;
        } else {
            snprintf(dst + o, 4, "%%%02X", *p);
            o += 3;
        }
    }
    dst[o] = '\0';
}

/* 发一条 PushMe 推送。title/content 传 NULL 则用配置里的。阻塞（约几百 ms~几秒）。 */
esp_err_t web_cfg_pushme_send(const char *title, const char *content)
{
    if (s_pushme_key[0] == '\0') {
        web_cfg_pushme_load();
        if (s_pushme_key[0] == '\0') return ESP_ERR_INVALID_STATE;
    }
    const char *t = (title && title[0]) ? title : s_pushme_title;

    /* 内容：优先用显式传的 content；其次用 pushme.cfg 的 content；
     * 都为空则自动生成「温度 + 姿态」。 */
    char auto_body[160];
    const char *use_content = (content && content[0]) ? content : s_pushme_content;
    if (!use_content[0]) {
        attitude_snapshot_t snap;
        if (attitude_get(&snap) && snap.valid) {
            snprintf(auto_body, sizeof(auto_body),
                     "温度 %.1f℃\n俯仰 %.1f  横滚 %.1f  偏航 %.1f",
                     snap.temp_c, snap.pitch, snap.roll, snap.yaw);
        } else {
            snprintf(auto_body, sizeof(auto_body), "（IMU 无姿态数据）");
        }
        use_content = auto_body;
    }

    char body[768];
    char ekey[256], etitle[256], econtent[768], etype[32];
    url_encode(ekey, sizeof(ekey), s_pushme_key);
    url_encode(etitle, sizeof(etitle), t);
    url_encode(econtent, sizeof(econtent), use_content);
    url_encode(etype, sizeof(etype), s_pushme_type);

    int n = snprintf(body, sizeof(body),
                     "push_key=%s&title=%s&content=%s&type=%s",
                     ekey, etitle, econtent, etype);
    if (n <= 0 || n >= (int)sizeof(body)) return ESP_FAIL;

    char url[192];
    snprintf(url, sizeof(url), "%s", s_pushme_srv);
    size_t ul = strlen(url);
    if (ul == 0) return ESP_ERR_INVALID_ARG;
    if (url[ul - 1] == '/') url[ul - 1] = '\0';

    esp_http_client_config_t cfg = {0};
    cfg.url = url;
    cfg.method = HTTP_METHOD_POST;
    cfg.timeout_ms = 8000;
    cfg.buffer_size = 1024;
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.disable_auto_redirect = false;

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (!client) return ESP_FAIL;
    esp_http_client_set_header(client, "Content-Type",
                               "application/x-www-form-urlencoded");
    esp_http_client_set_post_field(client, body, n);
    esp_err_t err = esp_http_client_perform(client);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "PushMe HTTP 失败: %s", esp_err_to_name(err));
        esp_http_client_cleanup(client);
        return err;
    }
    int status = esp_http_client_get_status_code(client);
    char resp[128] = "";
    if (status == 200) {
        int rd = esp_http_client_read_response(client, resp, sizeof(resp) - 1);
        if (rd > 0) resp[rd] = '\0';
    }
    esp_http_client_cleanup(client);
    ESP_LOGI(TAG, "PushMe 推送 status=%d resp=%s", status, resp);
    return (status >= 200 && status < 300) ? ESP_OK : ESP_FAIL;
}

/* ================================================================
 *  HTTP server 启动
 * ================================================================ */
esp_err_t web_cfg_start(void)
{
    if (s_httpd != NULL) return ESP_OK;

    esp_err_t r;
    if (web_cfg_get_net_mode() == WEB_CFG_NET_STA) {
        r = sta_start();
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "STA start failed: %s", esp_err_to_name(r));
            /* 回退 AP，保证网页总能用 */
            r = ap_start();
            if (r != ESP_OK) return r;
        }
    } else {
        r = ap_start();
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "AP start failed: %s", esp_err_to_name(r));
            return r;
        }
    }

    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.server_port = 80;
    hc.stack_size = 8192;
    hc.max_uri_handlers = 24;
    hc.lru_purge_enable = true;
    r = httpd_start(&s_httpd, &hc);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start: %s", esp_err_to_name(r));
        return r;
    }

    httpd_uri_t u;
    memset(&u, 0, sizeof(u));
    u.method = HTTP_GET;  u.uri = "/";        u.handler = h_index;      httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_GET;  u.uri = "/api/config"; u.handler = h_config_get; httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_POST; u.uri = "/api/config"; u.handler = h_config_post; httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_GET;  u.uri = "/api/status"; u.handler = h_status;    httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_POST; u.uri = "/api/wifi/scan"; u.handler = h_wifi_scan; httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_POST; u.uri = "/api/reboot"; u.handler = h_reboot;    httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_POST; u.uri = "/api/login";  u.handler = h_login;     httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_POST; u.uri = "/api/pushme/test"; u.handler = h_pushme_test; httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_GET;  u.uri = "/api/pushme/config"; u.handler = h_pushme_get; httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_GET;  u.uri = "/api/pass";        u.handler = h_pass_get;   httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_POST; u.uri = "/api/pass";        u.handler = h_pass_set;   httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_POST; u.uri = "/api/pushme/config"; u.handler = h_pushme_config; httpd_register_uri_handler(s_httpd, &u);
    u.method = HTTP_POST; u.uri = "/api/logout"; u.handler = h_logout;    httpd_register_uri_handler(s_httpd, &u);

    ESP_LOGI(TAG, "web config server started (net_mode=%s, http://%s)", web_cfg_get_net_mode() == WEB_CFG_NET_STA ? "STA" : "AP", web_cfg_ip_str());
    return ESP_OK;
}

void web_cfg_stop(void)
{
    if (s_httpd != NULL) {
        httpd_stop(s_httpd);
        s_httpd = NULL;
    }
    if (s_ap_started) {
        esp_wifi_stop();
        s_ap_started = false;
    }
}
