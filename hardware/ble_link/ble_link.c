/**
 * @file ble_link.c
 * @brief BLE 协议栈唯一所有者：controller + Bluedroid + GAP 多路派发
 */
#include "ble_link.h"

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_bt_device.h"
#include "esp_gap_ble_api.h"

#define TAG "BLE_LINK"

static bool             s_inited;
static esp_gap_ble_cb_t s_subs[BLE_LINK_GAP_SUBS];

/* 当前身份用的本机地址（public 或派生的随机静态地址） */
static ble_link_role_t  s_role = BLE_LINK_ROLE_PUBLIC;
static bool             s_own_random;
static uint8_t          s_own_addr[6];
static char             s_own_mac[18];

static void mac_to_str(const uint8_t *bda, char *out)
{
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
}

/** Bluedroid 只允许一个 GAP 回调，这里转发给所有订阅者 */
static void gap_dispatch(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    for (int i = 0; i < BLE_LINK_GAP_SUBS; i++) {
        if (s_subs[i]) {
            s_subs[i](event, param);
        }
    }
}

esp_err_t ble_link_init(void)
{
    if (s_inited) {
        return ESP_OK;
    }

    esp_err_t ret;

    /* 只用 BLE：把经典蓝牙的预留内存交还堆，内部 RAM 宽裕了，
     * 广播/ACL 缓冲分配失败（连接偶尔连不上）的概率明显下降。
     * 已经在 enable 之前调用过返回错误，忽略即可。 */
    esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);

    esp_bt_controller_config_t cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "蓝牙控制器初始化失败：%s", esp_err_to_name(ret));
        return ret;
    }
    ret = esp_bt_controller_enable(ESP_BT_MODE_BLE);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "蓝牙控制器使能失败：%s", esp_err_to_name(ret));
        return ret;
    }
    ret = esp_bluedroid_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "蓝牙协议栈初始化失败：%s", esp_err_to_name(ret));
        return ret;
    }
    ret = esp_bluedroid_enable();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "蓝牙协议栈使能失败：%s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_ble_gap_register_callback(gap_dispatch);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "注册 GAP 回调失败：%s", esp_err_to_name(ret));
        return ret;
    }

    s_inited = true;
    ESP_LOGI(TAG, "蓝牙协议栈就绪（控制器 + 协议栈）");
    return ESP_OK;
}

bool ble_link_ready(void)
{
    return s_inited;
}

esp_err_t ble_link_gap_register(esp_gap_ble_cb_t cb)
{
    if (cb == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    for (int i = 0; i < BLE_LINK_GAP_SUBS; i++) {
        if (s_subs[i] == cb) {
            return ESP_OK;
        }
    }
    for (int i = 0; i < BLE_LINK_GAP_SUBS; i++) {
        if (s_subs[i] == NULL) {
            s_subs[i] = cb;
            return ESP_OK;
        }
    }
    ESP_LOGE(TAG, "GAP 槽位用完了（最多 %d 个）", BLE_LINK_GAP_SUBS);
    return ESP_ERR_NO_MEM;
}

esp_err_t ble_link_set_role(ble_link_role_t role)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint8_t *base = esp_bt_dev_get_address();
    if (base == NULL) {
        return ESP_FAIL;
    }

    s_role = role;

    if (role == BLE_LINK_ROLE_PUBLIC) {
        /* 沿用芯片出厂 public MAC */
        s_own_random = false;
        memcpy(s_own_addr, base, 6);
        mac_to_str(s_own_addr, s_own_mac);
        ESP_LOGI(TAG, "身份=public %s", s_own_mac);
        return ESP_OK;
    }

    /* 换地址前必须停广播，否则 set_rand_addr 会被拒 */
    esp_ble_gap_stop_advertising();

    /* 由 public MAC + 角色号派生一个固定的静态随机地址：
     *   最高两位必须是 0b11（静态随机地址的强制格式），每次都算出同样的值，
     *   配对信息不会因为重启失效。
     *
     * 注意字节序：Bluedroid 的 BD_ADDR 是**显示顺序**（addr[0] 就是
     * "AA:BB:.." 里的 AA），协议栈校验的也是 addr[0] 的高两位。
     * 以前改的是 addr[5]，Espressif 常见的 24:/30:/7c: 开头 MAC 会被判非法，
     * set_rand_addr 静默失败 → 广播根本起不来。 */
    uint8_t a[6];
    a[0] = (uint8_t)(((base[0] ^ 0x3C ^ (role * 7)) & 0x3F) | 0xC0);
    a[1] = (uint8_t)(base[1] ^ 0x5A);
    a[2] = (uint8_t)(base[2] ^ 0x11);
    a[3] = (uint8_t)(base[3] ^ (0x96 + role * 0x21));
    a[4] = (uint8_t)(base[4] ^ 0xC3);
    a[5] = (uint8_t)(base[5] ^ 0x5E);

    esp_err_t ret = esp_ble_gap_set_rand_addr(a);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "设置随机地址失败：%s", esp_err_to_name(ret));
        return ret;
    }

    s_own_random = true;
    memcpy(s_own_addr, a, 6);
    mac_to_str(s_own_addr, s_own_mac);
    ESP_LOGI(TAG, "身份=%s random %s",
             (role == BLE_LINK_ROLE_RC_ADV) ? "蓝牙遥控(广播)"
           : (role == BLE_LINK_ROLE_REMOTE) ? "蓝牙遥控(扫描)"
           : "上位机", s_own_mac);
    return ESP_OK;
}

uint8_t ble_link_own_addr_type(void)
{
    return s_own_random ? BLE_ADDR_TYPE_RANDOM : BLE_ADDR_TYPE_PUBLIC;
}

const char *ble_link_own_mac_str(void)
{
    if (s_own_mac[0] != '\0') {
        return s_own_mac;
    }
    const uint8_t *base = esp_bt_dev_get_address();
    if (base != NULL) {
        mac_to_str(base, s_own_mac);
        return s_own_mac;
    }
    /* 协议栈还没初始化时没有 MAC；返回空串而不是 NULL，
     * 调用方 snprintf("%s", ...) 才不会崩。 */
    return "--";
}

esp_err_t ble_link_local_name(const char *name)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_ble_gap_set_device_name(name);
}

esp_err_t ble_link_tx_power(int8_t dbm)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    /* -12..9 dBm，每 3dBm 一档：ESP_PWR_LVL_N12(0) … ESP_PWR_LVL_P9(7) */
    int idx = (dbm + 12) / 3;
    if (idx < 0) idx = 0;
    if (idx > 7) idx = 7;

    esp_err_t ret = esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, (esp_power_level_t)idx);
    if (ret == ESP_OK) {
        ret = esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV, (esp_power_level_t)idx);
    }
    if (ret == ESP_OK) {
        /* 扫描响应也要一起设，否则对方主动扫描时拿到的还是旧功率 */
        (void)esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_SCAN, (esp_power_level_t)idx);
    }
    ESP_LOGI(TAG, "BLE TX 功率设为 %d dBm (level=%d) ret=%s",
             (int)dbm, idx, esp_err_to_name(ret));
    return ret;
}

esp_err_t ble_link_conn_params(const esp_bd_addr_t bda, uint16_t min_ms, uint16_t max_ms)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_ble_conn_update_params_t p;
    memset(&p, 0, sizeof(p));
    memcpy(p.bda, bda, sizeof(esp_bd_addr_t));
    p.min_int = (uint16_t)(min_ms * 100 / 125);   /* ms → 1.25ms 单位 */
    p.max_int = (uint16_t)(max_ms * 100 / 125);
    if (p.min_int < 6) p.min_int = 6;
    if (p.max_int < p.min_int) p.max_int = p.min_int;
    p.latency = 0;
    p.timeout = 2000;                              /* 20s */
    return esp_ble_gap_update_conn_params(&p);
}

int ble_link_bond_count(void)
{
    if (!s_inited) {
        return 0;
    }
    return esp_ble_get_bond_device_num();
}

esp_err_t ble_link_forget_peers(int *out_removed)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    int num = esp_ble_get_bond_device_num();
    if (num <= 0) {
        if (out_removed) *out_removed = 0;
        return ESP_OK;
    }
    if (num > 15) num = 15;
    esp_ble_bond_dev_t list[15];
    int got = num;
    esp_err_t ret = esp_ble_get_bond_device_list(&got, list);
    if (ret != ESP_OK) {
        return ret;
    }
    int removed = 0;
    for (int i = 0; i < got; i++) {
        if (esp_ble_remove_bond_device(list[i].bd_addr) == ESP_OK) {
            removed++;
        }
    }
    if (out_removed) *out_removed = removed;
    ESP_LOGI(TAG, "已删除配对 %d/%d 个", removed, got);
    return ESP_OK;
}