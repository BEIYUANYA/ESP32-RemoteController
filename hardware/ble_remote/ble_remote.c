/**
 * @file ble_remote.c
 * @brief 蓝牙遥控：GATTC 主机（扫描列表 → 连接 → 发现服务 → 订阅 → 发送）
 *
 * 支持两类串口服务：
 *   1. NUS  (Nordic UART Service)：6E400001-...，RX ...0002 / TX ...0003
 *   2. FFE0 (HM-10 / HC-08 默认)：FFE0，特征 FFE1
 * 选特征不按 UUID 写死，而是按属性挑「可写」和「可 notify」的那两个，
 * 这样两类服务走同一段发现代码。
 */
#include "ble_remote.h"

#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_gap_ble_api.h"
#include "esp_gattc_api.h"
#include "esp_gatt_defs.h"
#include "ble_link.h"

#define TAG "BLE_REMOTE"

#define APP_ID          0x55
#define CONNECT_TIMEOUT_US  (10 * 1000 * 1000)
#define BACKOFF_STEP_US     (1000 * 1000)
#define BACKOFF_MAX_US      (8000 * 1000)

/* NUS 服务 128 位 UUID（小端） */
static const uint8_t nus_svc_uuid128[16] = {
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0x00,
    0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e,
};

static bool                 s_registered;     /* GAP/GATTC 回调 + app 已注册 */
static bool                 s_active;         /* 页面在 */
static esp_gatt_if_t        s_gattc_if = 0xFF;
static uint16_t             s_conn_id;
static uint16_t             s_rx_handle;
static uint16_t             s_tx_handle;
static uint16_t             s_cccd_handle;
static uint16_t             s_svc_start;
static uint16_t             s_svc_end;
static bool                 s_svc_found;
static ble_remote_state_t   s_state;
static int64_t              s_deadline;
static uint32_t             s_backoff_us;

static bt_remote_cfg_t      s_cfg;

static ble_remote_dev_t     s_scan[BLE_REMOTE_SCAN_MAX];
static int                  s_scan_cnt;

static char                 s_peer_name[BLE_REMOTE_NAME_LEN];
static uint8_t              s_peer_addr[6];
static bool                 s_peer_valid;

/* 对端 notify 过来的遥控帧（12 字节，和 2.4G 帧同构），UI 用它显示对方的值 */
#define RC_RX_LEN BLE_REMOTE_FRAME_LEN
static uint8_t              s_last_rx[RC_RX_LEN];
static bool                 s_last_rx_valid;
static int64_t              s_last_rx_us;

/* 连接参数：来自设置页 */
static void apply_radio_cfg(void)
{
    ble_link_tx_power(s_cfg.tx_power);
}

static void scan_params_set(void)
{
    esp_ble_scan_params_t sp;
    memset(&sp, 0, sizeof(sp));
    sp.scan_type          = BLE_SCAN_TYPE_ACTIVE;
    sp.own_addr_type      = ble_link_own_addr_type();   /* 遥控身份用随机地址 */
    sp.scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL;
    sp.scan_interval      = 0x60;
    sp.scan_window        = 0x30;
    sp.scan_duplicate     = BLE_SCAN_DUPLICATE_DISABLE;
    esp_ble_gap_set_scan_params(&sp);
}

static void start_scan(void)
{
    if (!s_active) return;
    s_scan_cnt = 0;
    s_state = BLE_REMOTE_SCANNING;
    s_deadline = 0;
    scan_params_set();
    ESP_LOGI(TAG, "开始扫描");
}

static void schedule_backoff(void)
{
    s_state = BLE_REMOTE_BACKOFF;
    s_deadline = esp_timer_get_time() + s_backoff_us;
    ESP_LOGI(TAG, "%u ms 后重连", (unsigned)(s_backoff_us / 1000));
    s_backoff_us *= 2;
    if (s_backoff_us > BACKOFF_MAX_US) s_backoff_us = BACKOFF_MAX_US;
}

static void do_connect(uint8_t type, const uint8_t addr[6]);

static void try_reconnect(void)
{
    if (s_cfg.last_valid) {
        do_connect(s_cfg.last_type, s_cfg.last_addr);
    } else {
        start_scan();
    }
}

static void do_connect(uint8_t type, const uint8_t addr[6])
{
    if (!s_active) return;
    if (s_gattc_if == 0xFF) {
        /* GATTC app 还没注册完，下一帧再试 */
        s_state = BLE_REMOTE_CONNECTING;
        s_deadline = esp_timer_get_time() + 500 * 1000;
        memcpy(s_cfg.last_addr, addr, 6);
        return;
    }
    esp_ble_gap_stop_scanning();
    s_state = BLE_REMOTE_CONNECTING;
    s_deadline = esp_timer_get_time() + CONNECT_TIMEOUT_US;
    s_svc_found = false;
    s_rx_handle = 0;
    s_tx_handle = 0;
    s_cccd_handle = 0;
    ESP_LOGI(TAG, "正在连接 %02X:%02X:%02X:%02X:%02X:%02X（%u）",
             addr[0], addr[1], addr[2], addr[3], addr[4], addr[5], type);
    esp_err_t ret = esp_ble_gattc_open(s_gattc_if, (uint8_t *)addr,
                                       (esp_ble_addr_type_t)type, true);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "发起连接失败：%s", esp_err_to_name(ret));
        schedule_backoff();
    }
}

/* ---------------- 服务/特征发现 ---------------- */

static void discover_chars(void)
{
    esp_gattc_char_elem_t chars[24];
    uint16_t cnt = 24;
    esp_gatt_status_t st = esp_ble_gattc_get_all_char(s_gattc_if, s_conn_id,
                                                      s_svc_start, s_svc_end,
                                                      chars, &cnt, 0);
    if (st != ESP_GATT_OK) {
        ESP_LOGW(TAG, "获取全部特征值 状态=%d", st);
        s_state = BLE_REMOTE_ERROR;
        return;
    }
    for (uint16_t i = 0; i < cnt; i++) {
        uint16_t props = chars[i].properties;
        if ((props & (ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR)) &&
            s_rx_handle == 0) {
            s_rx_handle = chars[i].char_handle;
        }
        if ((props & (ESP_GATT_CHAR_PROP_BIT_NOTIFY | ESP_GATT_CHAR_PROP_BIT_INDICATE)) &&
            s_tx_handle == 0) {
            s_tx_handle = chars[i].char_handle;
        }
    }
    ESP_LOGI(TAG, "特征值：接收=0x%04X 发送=0x%04X", s_rx_handle, s_tx_handle);

    if (s_rx_handle == 0) {
        ESP_LOGW(TAG, "对方没有可写特征值，发不出去");
        s_state = BLE_REMOTE_ERROR;
        return;
    }
    if (s_tx_handle == 0) {
        /* 能写不能收也算可用（单向遥控） */
        s_state = BLE_REMOTE_READY;
        s_deadline = 0;
        return;
    }
    esp_ble_gattc_register_for_notify(s_gattc_if, s_peer_addr, s_tx_handle);
}

static void mark_ready(void)
{
    s_state = BLE_REMOTE_READY;
    s_deadline = 0;
    s_backoff_us = BACKOFF_STEP_US;
    s_peer_valid = true;
    memcpy(s_peer_addr, s_cfg.last_addr, 6);
    if (s_peer_name[0] == '\0') {
        /* 扫描时没拿到名字，用地址当名字 */
        snprintf(s_peer_name, sizeof(s_peer_name), "%02X%02X%02X%02X%02X%02X",
                 s_peer_addr[0], s_peer_addr[1], s_peer_addr[2],
                 s_peer_addr[3], s_peer_addr[4], s_peer_addr[5]);
    }
    bt_remote_cfg_set_last(&s_cfg, s_peer_name, s_cfg.last_addr, s_cfg.last_type);
    ESP_LOGI(TAG, "已就绪，对端=%s", s_peer_name);
}

/* ---------------- GAP ---------------- */

static void add_scan_result(const uint8_t bda[6], uint8_t type,
                            const char *name, int8_t rssi)
{
    for (int i = 0; i < s_scan_cnt; i++) {
        if (memcmp(s_scan[i].bda, bda, 6) == 0) {
            s_scan[i].rssi = rssi;
            if (name && name[0] && s_scan[i].name[0] == '\0') {
                snprintf(s_scan[i].name, sizeof(s_scan[i].name), "%s", name);
            }
            return;
        }
    }
    if (s_scan_cnt >= BLE_REMOTE_SCAN_MAX) return;
    ble_remote_dev_t *d = &s_scan[s_scan_cnt++];
    memcpy(d->bda, bda, 6);
    d->addr_type = type;
    d->rssi = rssi;
    snprintf(d->name, sizeof(d->name), "%s", (name && name[0]) ? name : "");
    ESP_LOGI(TAG, "扫描到：%02X:%02X:%02X:%02X:%02X:%02X \"%s\" 信号=%d",
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5], d->name, rssi);
}

static void remote_gap_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
        if (s_state == BLE_REMOTE_SCANNING) {
            esp_ble_gap_start_scanning(0);   /* 0 = 一直扫，直到用户选设备 */
        }
        break;

    case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
        if (param->scan_start_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGW(TAG, "扫描启动失败：%d", param->scan_start_cmpl.status);
            s_state = BLE_REMOTE_ERROR;
        }
        break;

    case ESP_GAP_BLE_SCAN_RESULT_EVT: {
        esp_ble_gap_cb_param_t *p = param;
        if (p->scan_rst.search_evt != ESP_GAP_SEARCH_INQ_RES_EVT) break;

        uint8_t adv_len = p->scan_rst.adv_data_len;
        uint8_t rsp_len = p->scan_rst.scan_rsp_len;
        uint8_t len = 0;
        const char *name = NULL;

        name = (const char *)esp_ble_resolve_adv_data(
            p->scan_rst.ble_adv, ESP_BLE_AD_TYPE_NAME_CMPL, &len);
        if (name == NULL) {
            name = (const char *)esp_ble_resolve_adv_data(
                p->scan_rst.ble_adv, ESP_BLE_AD_TYPE_NAME_SHORT, &len);
        }
        if (name == NULL && adv_len > 0 && rsp_len > 0) {
            name = (const char *)esp_ble_resolve_adv_data(
                p->scan_rst.ble_adv + adv_len, ESP_BLE_AD_TYPE_NAME_CMPL, &len);
            if (name == NULL) {
                name = (const char *)esp_ble_resolve_adv_data(
                    p->scan_rst.ble_adv + adv_len, ESP_BLE_AD_TYPE_NAME_SHORT, &len);
            }
        }

        add_scan_result(p->scan_rst.bda, p->scan_rst.ble_addr_type,
                        name, p->scan_rst.rssi);
        break;
    }
    default:
        break;
    }
}

/* ---------------- GATTC ---------------- */

static void remote_gattc_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                 esp_ble_gattc_cb_param_t *param)
{
    switch (event) {
    case ESP_GATTC_REG_EVT:
        if (param->reg.status == ESP_GATT_OK) {
            s_gattc_if = gattc_if;
            ESP_LOGI(TAG, "GATT 客户端已注册，接口=%d", gattc_if);
        } else {
            ESP_LOGE(TAG, "GATT 客户端注册失败：%d", param->reg.status);
            s_state = BLE_REMOTE_ERROR;
        }
        break;

    case ESP_GATTC_OPEN_EVT:
        if (param->open.status == ESP_GATT_OK) {
            s_conn_id = param->open.conn_id;
            memcpy(s_peer_addr, param->open.remote_bda, 6);
            s_state = BLE_REMOTE_CONNECTING;
            s_deadline = esp_timer_get_time() + CONNECT_TIMEOUT_US;
            ble_link_conn_params(param->open.remote_bda,
                                 bt_remote_cfg_interval_ms(&s_cfg),
                                 bt_remote_cfg_interval_ms(&s_cfg));
            esp_ble_gattc_search_service(s_gattc_if, s_conn_id, NULL);
            ESP_LOGI(TAG, "已连接 conn_id=%d，正在找服务", s_conn_id);
        } else {
            ESP_LOGW(TAG, "连接失败：%d", param->open.status);
            schedule_backoff();
        }
        break;

    case ESP_GATTC_SEARCH_RES_EVT: {
        esp_bt_uuid_t *u = &param->search_res.srvc_id.uuid;
        bool match = false;
        if (u->len == ESP_UUID_LEN_16 && u->uuid.uuid16 == 0xFFE0) {
            match = true;
        } else if (u->len == ESP_UUID_LEN_128 &&
                   memcmp(u->uuid.uuid128, nus_svc_uuid128, 16) == 0) {
            match = true;
        }
        if (match) {
            s_svc_found = true;
            s_svc_start = param->search_res.start_handle;
            s_svc_end   = param->search_res.end_handle;
            ESP_LOGI(TAG, "找到服务 %s，句柄 0x%04X..0x%04X",
                     u->len == ESP_UUID_LEN_16 ? "FFE0" : "NUS",
                     s_svc_start, s_svc_end);
        }
        break;
    }

    case ESP_GATTC_SEARCH_CMPL_EVT:
        if (!s_svc_found) {
            ESP_LOGW(TAG, "对方没有 NUS/FFE0 服务");
            s_state = BLE_REMOTE_ERROR;
            esp_ble_gattc_close(s_gattc_if, s_conn_id);
        } else {
            discover_chars();
        }
        break;

    case ESP_GATTC_REG_FOR_NOTIFY_EVT:
        if (param->reg_for_notify.status == ESP_GATT_OK) {
            esp_bt_uuid_t cccd_uuid;
            cccd_uuid.len = ESP_UUID_LEN_16;
            cccd_uuid.uuid.uuid16 = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
            esp_gattc_descr_elem_t descr;
            uint16_t cnt = 1;
            esp_gatt_status_t st = esp_ble_gattc_get_descr_by_char_handle(
                s_gattc_if, s_conn_id, param->reg_for_notify.handle,
                cccd_uuid, &descr, &cnt);
            if (st == ESP_GATT_OK && cnt > 0) {
                uint8_t val[2] = { 0x01, 0x00 };   /* notify on */
                s_cccd_handle = descr.handle;
                esp_ble_gattc_write_char_descr(s_gattc_if, s_conn_id, s_cccd_handle,
                                               sizeof(val), val,
                                               ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
            } else {
                ESP_LOGW(TAG, "没找到 CCCD 描述符，状态=%d", st);
                mark_ready();     /* 单向发送也够了 */
            }
        } else {
            ESP_LOGW(TAG, "注册通知失败：%d", param->reg_for_notify.status);
            mark_ready();
        }
        break;

    case ESP_GATTC_WRITE_DESCR_EVT:
        if (s_cccd_handle && param->write.handle == s_cccd_handle) {
            /* 写 CCCD 成功；失败也照样能发（只是收不到回包） */
            mark_ready();
        }
        break;

    case ESP_GATTC_DISCONNECT_EVT:
        ESP_LOGW(TAG, "连接断开，原因=0x%x", param->disconnect.reason);
        s_conn_id = 0;
        s_rx_handle = 0;
        s_tx_handle = 0;
        s_cccd_handle = 0;
        s_svc_found = false;
        s_last_rx_valid = false;
        if (s_active) {
            if (s_cfg.auto_conn && s_cfg.last_valid) {
                schedule_backoff();
            } else {
                start_scan();
            }
        }
        break;

    case ESP_GATTC_WRITE_CHAR_EVT:
        if (param->write.status != ESP_GATT_OK) {
            ESP_LOGW(TAG, "发送结果=%d", param->write.status);
        }
        break;

    case ESP_GATTC_NOTIFY_EVT:
        /* 对端 notify 过来的数据：存最近一帧，UI 每帧取去显示 */
        if (param->notify.handle == s_tx_handle && param->notify.value_len > 0) {
            size_t n = param->notify.value_len;
            if (n > RC_RX_LEN) n = RC_RX_LEN;
            memset(s_last_rx, 0, sizeof(s_last_rx));
            memcpy(s_last_rx, param->notify.value, n);
            s_last_rx_valid = true;
            s_last_rx_us = esp_timer_get_time();
        }
        break;

    default:
        break;
    }
}

/* ---------------- 对外接口 ---------------- */

esp_err_t ble_remote_start(const bt_remote_cfg_t *cfg)
{
    if (cfg) s_cfg = *cfg;

    /* 主机的扫描身份也单独一份，和鼠标 / 广播模式互不干扰。
     * 每次进来都切一遍：上一次可能是鼠标页或广播页改过地址。 */
    {
        esp_err_t ret = ble_link_init();
        if (ret != ESP_OK) return ret;
        ble_link_set_role(BLE_LINK_ROLE_REMOTE);
    }

    if (!s_registered) {
        esp_err_t ret = ble_link_gap_register(remote_gap_handler);
        if (ret != ESP_OK) return ret;
        esp_ble_gattc_register_callback(remote_gattc_handler);
        ret = esp_ble_gattc_app_register(APP_ID);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "GATT 客户端注册失败：%s", esp_err_to_name(ret));
            return ret;
        }
        s_registered = true;
    }

    s_active = true;
    s_backoff_us = BACKOFF_STEP_US;
    s_scan_cnt = 0;
    s_peer_name[0] = '\0';
    apply_radio_cfg();

    if (s_cfg.auto_conn && s_cfg.last_valid) {
        ESP_LOGI(TAG, "自动连接上次的设备");
        do_connect(s_cfg.last_type, s_cfg.last_addr);
        if (s_state == BLE_REMOTE_CONNECTING && s_gattc_if == 0xFF) {
            /* 等 REG_EVT，poll 里会继续 */
        }
    } else {
        start_scan();
    }
    return ESP_OK;
}

void ble_remote_stop(void)
{
    s_active = false;
    if (ble_link_ready()) {
        esp_ble_gap_stop_scanning();
        if (s_conn_id) {
            esp_ble_gattc_close(s_gattc_if, s_conn_id);
        }
    }
    s_conn_id = 0;
    s_rx_handle = 0;
    s_tx_handle = 0;
    s_cccd_handle = 0;
    s_svc_found = false;
    s_state = BLE_REMOTE_IDLE;
    s_deadline = 0;
    ESP_LOGI(TAG, "已停止");
}

esp_err_t ble_remote_rescan(void)
{
    if (!s_active) return ESP_ERR_INVALID_STATE;
    if (s_conn_id) {
        esp_ble_gattc_close(s_gattc_if, s_conn_id);
    }
    start_scan();
    return ESP_OK;
}

esp_err_t ble_remote_connect_dev(const ble_remote_dev_t *dev)
{
    if (!s_active || dev == NULL) return ESP_ERR_INVALID_STATE;
    s_backoff_us = BACKOFF_STEP_US;
    snprintf(s_peer_name, sizeof(s_peer_name), "%s", dev->name);
    memcpy(s_cfg.last_addr, dev->bda, 6);
    s_cfg.last_type = dev->addr_type;
    do_connect(dev->addr_type, dev->bda);
    return ESP_OK;
}

void ble_remote_poll(void)
{
    if (!s_active) return;
    int64_t now = esp_timer_get_time();

    switch (s_state) {
    case BLE_REMOTE_CONNECTING:
        if (s_deadline && now > s_deadline) {
            ESP_LOGW(TAG, "连接超时");
            if (s_conn_id) {
                esp_ble_gattc_close(s_gattc_if, s_conn_id);
                s_conn_id = 0;
            }
            s_state = BLE_REMOTE_BACKOFF;
            s_deadline = now;   /* 立即按退避策略再来 */
            s_backoff_us = BACKOFF_STEP_US;
        }
        break;

    case BLE_REMOTE_BACKOFF:
        if (s_deadline && now >= s_deadline) {
            try_reconnect();
        }
        break;

    case BLE_REMOTE_ERROR:
        if (s_deadline && now >= s_deadline) {
            s_deadline = now + 3000 * 1000;
            if (s_cfg.auto_conn && s_cfg.last_valid) {
                do_connect(s_cfg.last_type, s_cfg.last_addr);
            } else {
                start_scan();
            }
        } else if (s_deadline == 0) {
            s_deadline = now + 3000 * 1000;
        }
        break;

    default:
        break;
    }
}

ble_remote_state_t ble_remote_state(void)
{
    return s_state;
}

const char *ble_remote_state_str(void)
{
    switch (s_state) {
    case BLE_REMOTE_SCANNING:   return "BLE SCAN";
    case BLE_REMOTE_CONNECTING: return "BLE CONN";
    case BLE_REMOTE_READY:      return "BLE READY";
    case BLE_REMOTE_BACKOFF:    return "BLE WAIT";
    case BLE_REMOTE_ERROR:      return "BLE ERR";
    default:                    return "BLE OFF";
    }
}

int ble_remote_scan_count(void)
{
    return s_scan_cnt;
}

const ble_remote_dev_t *ble_remote_scan_get(int idx)
{
    if (idx < 0 || idx >= s_scan_cnt) return NULL;
    return &s_scan[idx];
}

bool ble_remote_ready(void)
{
    return s_state == BLE_REMOTE_READY;
}

int ble_remote_send(const uint8_t *data, size_t len)
{
    if (s_state != BLE_REMOTE_READY || s_rx_handle == 0 || data == NULL || len == 0) {
        return -1;
    }
    esp_err_t ret = esp_ble_gattc_write_char(s_gattc_if, s_conn_id, s_rx_handle,
                                             (uint16_t)len, (uint8_t *)data,
                                             ESP_GATT_WRITE_TYPE_NO_RSP,
                                             ESP_GATT_AUTH_REQ_NONE);
    return ret == ESP_OK ? (int)len : -1;
}

const char *ble_remote_peer_name(void)
{
    return s_peer_valid ? s_peer_name : "";
}

const uint8_t *ble_remote_peer_addr(void)
{
    return s_peer_valid ? s_peer_addr : NULL;
}

bool ble_remote_last_rx(uint8_t out[BLE_REMOTE_FRAME_LEN], uint32_t *age_ms)
{
    if (!s_last_rx_valid) return false;
    if (out != NULL) memcpy(out, s_last_rx, BLE_REMOTE_FRAME_LEN);
    if (age_ms != NULL) {
        *age_ms = (uint32_t)((esp_timer_get_time() - s_last_rx_us) / 1000);
    }
    return true;
}