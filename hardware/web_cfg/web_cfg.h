/**
 * @file web_cfg.h
 * @brief 网页配置模式：AP 热点 / STA 同网 两种联网方式 + HTTP 配置网页
 *
 * 与 U 盘模式对称：
 *   - 设置 → 网页配置 → 确认 → 写 NVS webcfg/mode=1（同时清 usbdisk/pcmode）
 *     → esp_restart()
 *   - 开机读 NVS，若 webcfg/mode=1：不起 MQTT/mail/蓝牙，只起 HTTP 配置服务
 *   - 联网方式（NVS webcfg/net_mode）：
 *       0 = AP 热点（默认）：手机连 ESP-RC-xxxx ，浏览器打开 http://192.168.4.1
 *       1 = STA 同网：连 wifi.cfg 里的热点（或 wifi_last），和电脑同一个路由器，
 *           浏览器打开 http://<遥控器IP>（屏幕会显示 IP）
 *   - 长按 L 下 3 秒：清 webcfg/mode → esp_restart() 回普通模式
 */
#ifndef WEB_CFG_H
#define WEB_CFG_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WEB_CFG_SSID_PREFIX   "ESP-RC-"
#define WEB_CFG_DEFAULT_PASS  "12345678"
#define WEB_CFG_IP_ADDR       "192.168.4.1"

/** 联网方式：0=AP 热点 1=STA 同网 */
typedef enum {
    WEB_CFG_NET_AP = 0,
    WEB_CFG_NET_STA = 1,
} web_cfg_net_t;

/** 下一次开机进网页配置模式？（NVS webcfg/mode==1） */
bool web_cfg_mode_requested(void);

/** 设置下一次开机的网页配置模式（写 NVS；同时清 U 盘标志，互斥） */
void web_cfg_set_mode(bool on);

/** 当前联网方式 */
web_cfg_net_t web_cfg_get_net_mode(void);

/** 设置联网方式（写 NVS，重启后生效） */
void web_cfg_set_net_mode(web_cfg_net_t mode);

/** 当前 AP 热点名（ESP-RC-<MAC后4位>） */
const char *web_cfg_ap_ssid(void);

/** 当前 AP 密码（NVS webcfg/ap_pass 覆盖，默认 12345678） */
const char *web_cfg_ap_pass(void);

/** 设置 AP 密码（保存 NVS，重启后生效） */
esp_err_t web_cfg_set_ap_pass(const char *pass);

/** AP 热点网段 IP（默认 192.168.4.1），存 NVS webcfg/ap_ip，重启生效 */
const char *web_cfg_get_ap_ip(void);
esp_err_t web_cfg_set_ap_ip(const char *ip);

/* ---------------- 网页登录密码（4 位 uint8 十六进制） ----------------
 * 默认 00 00 00 00；存 NVS webcfg/pass（4 字节）。
 * 进入网页配置页（GET /）后需要输入这 4 位密码才能访问配置。 */
#define WEB_CFG_PASS_LEN 4
void web_cfg_pass_get(uint8_t out[WEB_CFG_PASS_LEN]);
esp_err_t web_cfg_pass_set(const uint8_t in[WEB_CFG_PASS_LEN]);

/** 起 AP/STA + HTTP server（端口 80）。在 main.c 的网页配置模式分支调用 */
esp_err_t web_cfg_start(void);

/** 停 HTTP server + WiFi */
void web_cfg_stop(void);

/** 已连接的客户端数（AP 模式下） */
int web_cfg_client_count(void);

/** 当前可访问的网页地址字符串（AP 模式 192.168.4.1；STA 模式拿到 IP 后填） */
const char *web_cfg_ip_str(void);

/** STA 模式当前连接的 SSID（没连上返回 ""） */
const char *web_cfg_sta_ssid(void);

/** STA 模式下是否已经连上并拿到 IP */
bool web_cfg_sta_connected(void);

/* ---------------- PushMe 推送（手机端接收通知） ----------------
 * 配置在 /sdcard/config/mqtt/pushme.cfg：push_key / server / title / content / type
 * web_cfg_pushme_load() 读配置；web_cfg_pushme_send() 用 HTTP POST 发一条测试推送。
 * 返回 ESP_OK 表示服务器收到（HTTP 200）。 */
esp_err_t web_cfg_pushme_load(void);
const char *web_cfg_pushme_key(void);
esp_err_t web_cfg_pushme_send(const char *title, const char *content);

#ifdef __cplusplus
}
#endif

#endif
