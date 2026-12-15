/**
 * @file wifi_link.h
 * @brief WiFi STA 唯一所有者：开关持久化 + SD 卡热点表 + 自动重连
 *
 * 设计要点（和 BLE 那套 ble_link 思路一致）：
 *   - **开关存在 AT24C02（EEPROM）**，和有没有进 WIFI 页面完全无关：
 *     开机读出来是「开」就直接起来连上次的 SSID。
 *   - **热点清单存在 SD 卡** `/sdcard/config/wifi/wifi.cfg`，文本可手改：
 *
 *         # 每行一个热点：SSID<TAB>密码   （TAB 或 | 都行）
 *         # 密码留空表示开放网络；# 开头是注释
 *         home_2.4g<TAB>12345678
 *         office|abcdefgh
 *
 *   - **上次连上的 SSID 存 `/sdcard/config/wifi/wifi_last`**（一行文本），
 *     下次开机 / 每次打开开关都自动去连它。
 *   - 关掉开关是彻底 `esp_wifi_stop()`，不留射频常驻；
 *     打开时 `esp_wifi_start()` + 连上次的 AP。
 */
#ifndef WIFI_LINK_H
#define WIFI_LINK_H

#include "esp_err.h"
#include <stdbool.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 和界面一一对应的状态（界面只认这 5 个） */
typedef enum {
    WIFI_ST_OFF = 0,    /* 开关是关的 */
    WIFI_ST_IDLE,       /* 开着，但没有可连的热点（SD 表空 / 没记住上次） */
    WIFI_ST_CONNECTING, /* 正在连 / 断线重试中 */
    WIFI_ST_CONNECTED,  /* 已连上并拿到 IP */
    WIFI_ST_FAIL,       /* 连不上（重试用完），等人再点一次 */
} wifi_state_t;

/**
 * @brief 开机调用：从 EEPROM 读开关状态，开着的直接起来连上次的 SSID
 *
 * 依赖 at24c02_init() 已经跑过；SD 没挂上也能跑（只是没有热点表）。
 */
esp_err_t wifi_link_boot(void);

/* ---------------- 开关 ---------------- */
bool wifi_link_enabled(void);
/** 开 / 关 WiFi，并把状态写回 EEPROM；开的时候会自动去连上次的 SSID */
esp_err_t wifi_link_set_enabled(bool on);

/* ---------------- 状态查询（界面用） ---------------- */
wifi_state_t wifi_link_state(void);
/** 当前已连上的 SSID；没连上返回 ""（永远非 NULL） */
const char *wifi_link_cur_ssid(void);
/** 记住的「上次连的」SSID；没有返回 "" */
const char *wifi_link_last_ssid(void);

/* ---------------- 网络时间（SNTP） ---------------- */
/** 是否已经通过网络对过时（而且 WiFi 现在是连着的） */
bool wifi_link_clock_ready(void);

/** 取当前本地时间（UTC+8）；没对时 / 没连上返回 false，*out 不动 */
bool wifi_link_clock_now(struct tm *out);

/**
 * @brief UI 每帧调一次即可：收尾 SNTP（对时成功或超时后停掉，不再周期轮询）
 *
 * 只是清理内部状态，没有网络操作，随时可调。
 */
void wifi_link_clock_poll(void);

/* ---------------- 大致地理位置（IP 定位） ----------------
 * 注意：界面已删除地理位置显示，wifi_link.c 里 GEO_ENABLE=0，
 * 定位任务不再启动，下面两个接口目前恒为 false / 空串。保留仅为兼容。 */
/**
 * @brief 已经拿到位置文本了吗（当前恒为 false）
 */
bool wifi_link_geo_ready(void);

/**
 * @brief 位置文本，例如 "广东省深圳市"；没拿到返回 ""（永远非 NULL）
 *
 * 城市级精度（IP 定位的极限），国内服务优先，取不到再走海外服务。
 */
const char *wifi_link_geo_text(void);

/* ---------------- SD 卡热点表 ---------------- */
/** 重新从 SD 读一遍（进页面时调一次，USB 改完文件不用重启） */
void wifi_link_ap_reload(void);
int wifi_link_ap_count(void);

/** 上次 reload 的结果：0=一个表文件都没找到 1=有文件但没有有效行 2=读到了 */
int wifi_link_ap_status(void);
/** 第 i 个热点名；i 越界返回 "" */
const char *wifi_link_ap_ssid(int i);
/** 该热点在表里是不是「开放网络」（没写密码） */
bool wifi_link_ap_open(int i);

/**
 * @brief 连到表里第 i 个热点，并把它记成「上次」
 *
 * 开关是关的时候会先把 WiFi 开起来。表里没有这个下标就返回 ESP_ERR_INVALID_ARG。
 */
esp_err_t wifi_link_connect_index(int i);

#ifdef __cplusplus
}
#endif

#endif /* WIFI_LINK_H */
