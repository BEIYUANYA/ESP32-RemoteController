/**
 * @file ble_rc.c
 * @brief 蓝牙遥控「自主广播模式」：GATTS 从机，服务 0xFFE0 / 特性 0xFFE1
 *
 * 几个刻意的选择（都是踩过的坑）：
 *
 *  1. **广播必须等 GAP 完成事件**。`esp_ble_gap_start_advertising()` 返回
 *     ESP_OK 只代表"请求排进队列了"，真正的结果在
 *     `ESP_GAP_BLE_ADV_START_COMPLETE_EVT` 里。以前不看这个事件，随机地址
 *     被栈拒时界面照样显示"广播中"，但外面根本搜不到。
 *
 *  2. **广播包手拼 raw payload**。用 esp_ble_adv_data_t 填 service_uuid_len
 *     在 IDF 上有 ESP_ERR_INVALID_ARG 的老坑；手拼还能把 0xFFE0 塞进去，
 *     nRF Connect 一打开就能看到服务。
 *
 *  3. **CREAT_ATTR_TAB_EVT 里只用一条 if / else if / else**。以前踩过
 *     用两个独立 if，导致 BAS 的创建回调误触发 HID 分支，打了一堆假警告。
 */
#include "ble_rc.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_device.h"
#include "esp_system.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ble_link.h"
#include "uart_ctrl.h"

#define DBG_UART_WRITE(buf, len) do { \
    if (len > 0) uart_write_bytes(UART_NUM_0, (buf), (len)); \
} while(0)

#define TAG "BLE_RC"

#define RC_APP_ID        0x57
#define RC_SVC_UUID      0xFFE0
#define RC_CHAR_UUID     0xFFE1     /* 数据通道（双向：PC 写控制帧，我们 notify 遥控帧） */
#define RC_LOG_CHAR_UUID 0xFFE2     /* 日志通道（仅 notify） */
#define RC_CHAR_VAL_MAX  64
#define RC_LOG_VAL_MAX   244        /* MTU-3 最大 payload（默认 23-3=20，协商后可到 244） */
#define RC_NAME_MAX      24

enum {
    RC_IDX_SVC = 0,

    RC_IDX_CHAR_DECL,       /* FFE1 特性声明 */
    RC_IDX_CHAR_VAL,        /* FFE1 特性值（数据通道） */
    RC_IDX_CHAR_CFG,        /* FFE1 CCCD */

    RC_LOG_IDX_CHAR_DECL,   /* FFE2 特性声明 */
    RC_LOG_IDX_CHAR_VAL,    /* FFE2 特性值（日志通道） */
    RC_LOG_IDX_CHAR_CFG,    /* FFE2 CCCD */

    RC_IDX_NUM
};

static const uint16_t s_primary_svc_uuid = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t s_char_decl_uuid    = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t s_cccd_uuid         = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;
static const uint16_t s_svc_uuid          = RC_SVC_UUID;
static const uint16_t s_char_uuid         = RC_CHAR_UUID;
static const uint16_t s_log_char_uuid     = RC_LOG_CHAR_UUID;
static const uint8_t  s_char_prop =
    ESP_GATT_CHAR_PROP_BIT_READ  | ESP_GATT_CHAR_PROP_BIT_WRITE |
    ESP_GATT_CHAR_PROP_BIT_WRITE_NR | ESP_GATT_CHAR_PROP_BIT_NOTIFY;
static const uint8_t  s_log_char_prop =
    ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY;

static uint8_t s_char_val[RC_CHAR_VAL_MAX];
static uint8_t s_log_val[RC_LOG_VAL_MAX];
static uint8_t s_cccd_val[2] = { 0, 0 };      /* FFE1 CCCD */
static uint8_t s_log_cccd_val[2] = { 0, 0 }; /* FFE2 CCCD */

static esp_gatts_attr_db_t s_attr_db[RC_IDX_NUM] = {
    [RC_IDX_SVC] = {
        { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_primary_svc_uuid, ESP_GATT_PERM_READ,
          ESP_UUID_LEN_16, ESP_UUID_LEN_16, (uint8_t *)&s_svc_uuid }
    },
    [RC_IDX_CHAR_DECL] = {
        { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_char_decl_uuid, ESP_GATT_PERM_READ,
          1, 1, (uint8_t *)&s_char_prop }
    },
    [RC_IDX_CHAR_VAL] = {
        { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_char_uuid,
          ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
          RC_CHAR_VAL_MAX, 0, s_char_val }
    },
    [RC_IDX_CHAR_CFG] = {
        { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_cccd_uuid,
          ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
          sizeof(uint16_t), sizeof(uint16_t), s_cccd_val }
    },
    [RC_LOG_IDX_CHAR_DECL] = {
        { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_char_decl_uuid, ESP_GATT_PERM_READ,
          1, 1, (uint8_t *)&s_log_char_prop }
    },
    [RC_LOG_IDX_CHAR_VAL] = {
        { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_log_char_uuid,
          ESP_GATT_PERM_READ,
          RC_LOG_VAL_MAX, 0, s_log_val }
    },
    [RC_LOG_IDX_CHAR_CFG] = {
        { ESP_GATT_AUTO_RSP },
        { ESP_UUID_LEN_16, (uint8_t *)&s_cccd_uuid,
          ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
          sizeof(uint16_t), sizeof(uint16_t), s_log_cccd_val }
    },
};

static esp_ble_adv_params_t s_adv_params = {
    /* 广播间隔：0x20 = 20ms，0x30 = 30ms（单位 0.625ms）。
     *
     * 原来写的是 0x00A0~0x00C8（100~200ms），实测 Windows 端 40 秒只能
     * 收到 1 个广播包、RSSI 掉到 -91，连接请求几乎必然超时——
     * 表现就是"蓝牙几乎无法使用"。
     *
     * 间隔压到 20~30ms 后包密度提升 5~10 倍，扫描能稳定看到设备，
     * 连接窗口也足够（中央设备的连接请求要正好撞上广播事件才能建立链路）。
     * 代价是功耗略高，但遥控器本来就插着 USB 用，这点功耗可以接受。 */
    .adv_int_min       = 0x0020,
    .adv_int_max       = 0x0030,
    .adv_type          = ADV_TYPE_IND,
    .own_addr_type     = BLE_ADDR_TYPE_RANDOM,
    .channel_map       = ADV_CHNL_ALL,
    .adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

static bool          s_registered;        /* GATTS app 是否注册过 */
static esp_gatt_if_t s_gatts_if = ESP_GATT_IF_NONE;
static uint16_t      s_handles[RC_IDX_NUM];
static uint16_t      s_conn_id = 0xFFFF;
static uint16_t      s_mtu = 23;
static bool          s_connected;
static bool          s_notify_on;
static bool          s_adv_wanted;
static bool          s_adv_active;
static bool          s_adv_pending;     /* 广播数据已提交，等 SET_COMPLETE 再启动 */
static uint32_t      s_adv_pending_ms;
static uint32_t      s_adv_retry_ms;
static bool          s_force_public;    /* 随机地址被栈拒时回退 public 地址 */
/* 当前期望的发射功率。adv_start() 每次重开广播都会重申一次，
 * 因为 esp_ble_tx_power_set() 对已在运行的广播不起作用。 */
static int8_t        s_radio_dbm = 0;
static bool          s_gap_registered;
static char          s_name[RC_NAME_MAX];
static char          s_peer_mac[18];
static char          s_local_mac[18];
static uint32_t      s_sent_frames;
static bool          s_log_notify_on;   /* FFE2 日志通道的 CCCD 开关 */
static volatile bool s_in_log_notify;   /* 正在 notify 日志（防重入/防 BTU_TASK 递归） */
static volatile bool s_in_bt_cb;        /* 正在 BLE GATT/GAP 回调里（禁止嵌套 notify 防死锁） */

static uint8_t  s_rx[BLE_RC_FRAME_LEN];
static bool     s_rx_valid;
static uint32_t s_rx_ms;

static void _ble_rc_log_sink(const char *buf, int len);

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void mac_to_str(const uint8_t *bda, char *out)
{
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
}

/** 拼广播包并提交（真正的 start 在 SET_COMPLETE 事件里做） */
static void adv_start(void)
{
    if (s_gatts_if == ESP_GATT_IF_NONE) return;

    esp_ble_gap_stop_advertising();

    /* 每次重新开播前都重申一次发射功率。
     * esp_ble_tx_power_set() 对「已经在跑」的广播不生效，
     * 而 ble_rc_start() 里设功率时广播往往还没起、或者已经起过一轮，
     * 结果就是用户调了功率、界面也显示了新值，射频那边还是旧的 0dBm。
     * 实测 0dBm 时手机/PC 收到 RSSI ≈ -90dBm，连接几乎必失败。 */
    ble_link_tx_power(s_radio_dbm);

    uint8_t buf[31];
    uint8_t *p = buf;

    s_adv_params.own_addr_type = s_force_public ? BLE_ADDR_TYPE_PUBLIC
                                                : ble_link_own_addr_type();

    *p++ = 0x02; *p++ = 0x01; *p++ = 0x06;      /* Flags：通用可发现 */
    *p++ = 0x02; *p++ = 0x0A; *p++ = 0x00;      /* TX Power：0 dBm */

    /* 广播包总共 31 字节：flags 3 + txpower 3 + 名字(2+n) + UUID 4，
     * 所以名字最多 19 字节，超了整包会被栈拒掉 */
    size_t n = strlen(s_name);
    if (n > 19) n = 19;
    if (n > 0) {
        *p++ = (uint8_t)(n + 1);
        *p++ = 0x09;                            /* Complete Local Name */
        memcpy(p, s_name, n);
        p += n;
    }

    *p++ = 0x03; *p++ = 0x03;                   /* 完整 16 位 UUID 列表 */
    *p++ = (uint8_t)(RC_SVC_UUID & 0xFF);
    *p++ = (uint8_t)(RC_SVC_UUID >> 8);

    /* 先提交广播数据，等 ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT 再启动。
     * 以前"提交完立刻 start"在某些编译/时序下会带着旧地址或空数据启动。 */
    esp_err_t r1 = esp_ble_gap_config_adv_data_raw(buf, (uint8_t)(p - buf));
    s_adv_pending = (r1 == ESP_OK);
    s_adv_pending_ms = now_ms();
    if (r1 != ESP_OK) {
        s_adv_active = false;
    }
    ESP_LOGI(TAG, "广播 \"%s\" 数据=%d 字节 提交=%s 地址类型=%s", s_name,
             (int)(p - buf), esp_err_to_name(r1),
             s_adv_params.own_addr_type == BLE_ADDR_TYPE_RANDOM ? "random" : "public");
}

/** GAP 事件：广播数据/启动/停止/随机地址的完成状态都在这里看 */
static void rc_gap_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    s_in_bt_cb = true;
    switch (event) {
    case ESP_GAP_BLE_SET_STATIC_RAND_ADDR_EVT:
        if (param->set_rand_addr_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(TAG, "静态随机地址被拒 status=0x%x，回退 public 地址",
                     param->set_rand_addr_cmpl.status);
            s_force_public = true;
            adv_start();
        } else {
            ESP_LOGI(TAG, "静态随机地址已生效");
        }
        break;

    case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
        if (param->adv_data_raw_cmpl.status != ESP_BT_STATUS_SUCCESS) {
            ESP_LOGE(TAG, "广播数据配置失败 status=0x%x",
                     param->adv_data_raw_cmpl.status);
            s_adv_pending = false;
            s_adv_active = false;
        } else if (s_adv_pending && !s_connected) {
            s_adv_pending = false;
            esp_err_t r = esp_ble_gap_start_advertising(&s_adv_params);
            ESP_LOGI(TAG, "广播数据就绪，启动=%s", esp_err_to_name(r));
        }
        break;

    case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
        s_adv_active = (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS);
        if (s_adv_active) {
            ESP_LOGI(TAG, "广播已启动（%s）",
                     s_adv_params.own_addr_type == BLE_ADDR_TYPE_RANDOM ? "random" : "public");
        } else {
            ESP_LOGE(TAG, "广播启动失败 status=0x%x",
                     param->adv_start_cmpl.status);
        }
        break;

    case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
        s_adv_active = false;
        break;

    default:
        break;
    }
    s_in_bt_cb = false;
}

static void rc_gatts_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                             esp_ble_gatts_cb_param_t *param)
{
    s_in_bt_cb = true;
    switch (event) {
    case ESP_GATTS_REG_EVT:
        if (param->reg.status != ESP_GATT_OK) {
            ESP_LOGE(TAG, "GATTS 注册失败 status=%d", param->reg.status);
            goto out;
        }
        s_gatts_if = gatts_if;
        ESP_LOGI(TAG, "GATTS 已注册 if=%d，正在建属性表", gatts_if);
        esp_ble_gatts_create_attr_tab(s_attr_db, gatts_if, RC_IDX_NUM, 0);
        break;

    case ESP_GATTS_CREAT_ATTR_TAB_EVT:
        if (param->add_attr_tab.status != ESP_GATT_OK) {
            ESP_LOGE(TAG, "属性表创建失败 status=0x%x", param->add_attr_tab.status);
        } else if (param->add_attr_tab.num_handle != RC_IDX_NUM) {
            ESP_LOGE(TAG, "属性表条目数 %d，期望 %d",
                     param->add_attr_tab.num_handle, RC_IDX_NUM);
        } else {
            memcpy(s_handles, param->add_attr_tab.handles, sizeof(s_handles));
            esp_ble_gatts_start_service(s_handles[RC_IDX_SVC]);
            ESP_LOGI(TAG, "属性表就绪 svc=%d char=%d cccd=%d",
                     s_handles[RC_IDX_SVC], s_handles[RC_IDX_CHAR_VAL],
                     s_handles[RC_IDX_CHAR_CFG]);
            if (s_adv_wanted) adv_start();
        }
        break;

    case ESP_GATTS_CONNECT_EVT:
        s_conn_id  = param->connect.conn_id;
        s_connected = true;
        s_notify_on = false;
        s_log_notify_on = false;
        s_mtu = 23;
        s_adv_active = false;
        mac_to_str(param->connect.remote_bda, s_peer_mac);
        esp_ble_gap_stop_advertising();
        esp_ble_gap_set_prefer_conn_params(param->connect.remote_bda,
                                           16, 32, 0, 400);
        ESP_LOGW(TAG, "对端已连接 %s (conn_id=%d)", s_peer_mac, s_conn_id);
        break;

    case ESP_GATTS_DISCONNECT_EVT: {
        uint8_t reason = param->disconnect.reason;
        char peer[18];
        strlcpy(peer, s_peer_mac, sizeof(peer));
        s_connected = false;
        s_notify_on = false;
        s_log_notify_on = false;
        s_conn_id   = 0xFFFF;
        s_peer_mac[0] = '\0';
        ESP_LOGW(TAG, "对端断开 %s，原因=0x%x", peer, reason);
        if (s_adv_wanted) adv_start();
        break;
    }

    case ESP_GATTS_MTU_EVT:
        s_mtu = param->mtu.mtu;
        ESP_LOGI(TAG, "MTU 协商为 %d", s_mtu);
        break;

    case ESP_GATTS_WRITE_EVT:
        if (param->write.handle == s_handles[RC_IDX_CHAR_CFG] && param->write.len >= 2) {
            s_notify_on = (param->write.value[0] & 0x01) != 0;
            ESP_LOGI(TAG, "对端%s FFE1 通知", s_notify_on ? "打开" : "关闭");
        } else if (param->write.handle == s_handles[RC_LOG_IDX_CHAR_CFG] && param->write.len >= 2) {
            s_log_notify_on = (param->write.value[0] & 0x01) != 0;
            ESP_LOGI(TAG, "对端%s FFE2 日志通知", s_log_notify_on ? "打开" : "关闭");
        } else if (param->write.handle == s_handles[RC_IDX_CHAR_VAL] && param->write.len > 0) {
            ESP_LOGI(TAG, "BLE WRITE FFE1 len=%d head=%02X %02X %02X %02X",
                     param->write.len,
                     param->write.value[0], param->write.value[1],
                     param->write.value[2], param->write.value[3]);
            if (param->write.len >= 2 &&
                param->write.value[0] == 0x55 && param->write.value[1] == 0xAA) {
                uart_ctrl_feed_raw(param->write.value, param->write.len);
            }
            if (param->write.len >= BLE_RC_FRAME_LEN) {
                memcpy(s_rx, param->write.value, BLE_RC_FRAME_LEN);
                s_rx_valid = true;
                s_rx_ms = (uint32_t)(esp_timer_get_time() / 1000);
            }
        }
        break;

    default:
        break;
    }
out:
    s_in_bt_cb = false;
}

esp_err_t ble_rc_start(const char *name)
{
    ESP_LOGI(TAG, "ble_rc_start called name=%s", name ? name : "(null)");
    esp_err_t ret = ble_link_init();
    ESP_LOGI(TAG, "ble_link_init ret=%d", ret);
    if (ret != ESP_OK) return ret;

    ble_link_set_role(BLE_LINK_ROLE_RC_ADV);
    ESP_LOGI(TAG, "role set");

    if (name != NULL && name[0] != '\0') {
        strncpy(s_name, name, sizeof(s_name) - 1);
        s_name[sizeof(s_name) - 1] = '\0';
        ble_link_local_name(s_name);
    } else if (s_name[0] == '\0') {
        strcpy(s_name, "ESP_1");
        ble_link_local_name(s_name);
    }
    ESP_LOGI(TAG, "name set: %s", s_name);

    /* 显示的是「广播用的」地址（随机静态地址），不是芯片 public MAC，
     * 这样信息页上看到的和对方扫到的才对得上 */
    const char *own = ble_link_own_mac_str();
    if (own != NULL) {
        strncpy(s_local_mac, own, sizeof(s_local_mac) - 1);
        s_local_mac[sizeof(s_local_mac) - 1] = '\0';
    } else {
        const uint8_t *bda = esp_bt_dev_get_address();
        if (bda != NULL) mac_to_str(bda, s_local_mac);
    }
    if (s_local_mac[0] == '\0') strcpy(s_local_mac, "??:??:??:??:??:??");

    s_adv_wanted = true;

    uart_ctrl_set_log_sink(_ble_rc_log_sink);

    /* 广播的完成状态只能从 GAP 事件里拿到（ble_hid 删掉后这里空出一个槽） */
    if (!s_gap_registered) {
        ret = ble_link_gap_register(rc_gap_handler);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "注册 GAP 回调失败：%s", esp_err_to_name(ret));
        } else {
            s_gap_registered = true;
        }
    }

    if (!s_registered) {
        ret = esp_ble_gatts_register_callback(rc_gatts_handler);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "注册 GATTS 回调失败：%s", esp_err_to_name(ret));
            return ret;
        }
        ret = esp_ble_gatts_app_register(RC_APP_ID);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "注册 GATTS 应用失败：%s", esp_err_to_name(ret));
            return ret;
        }
        s_registered = true;
        /* 属性表建好之后在 CREAT_ATTR_TAB_EVT 里自动开广播 */
        ESP_LOGI(TAG, "开始广播 \"%s\"（等属性表就绪）", s_name);
    } else if (s_handles[RC_IDX_SVC] != 0) {
        adv_start();
    }
    return ESP_OK;
}

void ble_rc_set_tx_power(int8_t dbm)
{
    s_radio_dbm = dbm;

    if (!ble_link_ready()) {
        ESP_LOGI(TAG, "记录广播功率 %d dBm（协议栈未起，开播时生效）", (int)dbm);
        return;
    }
    ble_link_tx_power(dbm);

    /* 关键：正在广播时改功率不生效，必须停播→重播。
     * ble_link_tx_power() 内部设了 DEFAULT/ADV/SCAN 三个类型，
     * 但 ADV 类型只对「下一次启动」有效。 */
    if (s_adv_wanted && !s_connected) {
        ESP_LOGI(TAG, "广播功率改为 %d dBm，重启广播使其生效", (int)dbm);
        adv_start();
    }
}

void ble_rc_ensure_adv(void)
{
    /* 断开后马上重启广播有时会被栈拒（链路还没彻底释放）。
     * 页面每帧调一下这个，没在广播就再拉起来，作为兜底。
     * 两个节流：等 SET_COMPLETE 最多 1 秒；两次重试之间至少 500ms，
     * 否则事件丢了会变成每帧提交一次广播数据。 */
    if (!s_adv_wanted || s_connected || s_adv_active) {
        return;
    }
    uint32_t now = now_ms();
    if (s_adv_pending && (uint32_t)(now - s_adv_pending_ms) < 1000) {
        return;
    }
    if ((uint32_t)(now - s_adv_retry_ms) < 500) {
        return;
    }
    s_adv_retry_ms = now;
    adv_start();
}

void ble_rc_stop(void)
{
    s_adv_wanted  = false;
    s_adv_active  = false;
    s_adv_pending = false;

    uart_ctrl_set_log_sink(NULL);

    if (s_gatts_if != ESP_GATT_IF_NONE) {
        esp_ble_gap_stop_advertising();
        if (s_connected) {
            esp_ble_gatts_close(s_gatts_if, s_conn_id);
        }
    }
    s_connected = false;
    s_notify_on = false;
    s_log_notify_on = false;
    s_conn_id   = 0xFFFF;
    s_peer_mac[0] = '\0';
    ESP_LOGI(TAG, "已停止广播");
}

bool ble_rc_connected(void)    { return s_connected; }
bool ble_rc_notify_on(void)    { return s_notify_on; }
bool ble_rc_adv_active(void)   { return s_adv_active; }
uint16_t ble_rc_mtu(void)      { return s_mtu; }
uint32_t ble_rc_sent_frames(void) { return s_sent_frames; }

const char *ble_rc_local_mac(void)
{
    return s_local_mac[0] ? s_local_mac : NULL;
}

const char *ble_rc_peer_mac(void)
{
    return s_peer_mac[0] ? s_peer_mac : NULL;
}

int ble_rc_send(const uint8_t *data, size_t len)
{
    if (!s_connected || !s_notify_on || data == NULL || len == 0) return 0;
    if (s_gatts_if == ESP_GATT_IF_NONE || s_handles[RC_IDX_CHAR_VAL] == 0) return 0;

    esp_err_t ret = esp_ble_gatts_send_indicate(s_gatts_if, s_conn_id,
                                                s_handles[RC_IDX_CHAR_VAL],
                                                (uint16_t)len, (uint8_t *)data, false);
    if (ret != ESP_OK) return 0;
    s_sent_frames++;
    return (int)len;
}

bool ble_rc_last_rx(uint8_t out[BLE_RC_FRAME_LEN], uint32_t *age_ms)
{
    if (!s_rx_valid) return false;
    if (out != NULL) memcpy(out, s_rx, BLE_RC_FRAME_LEN);
    if (age_ms != NULL) {
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
        *age_ms = now - s_rx_ms;
    }
    return true;
}

int ble_rc_log_notify(const char *buf, int len)
{
    if (!s_connected || !s_log_notify_on || buf == NULL || len <= 0) return 0;
    if (s_gatts_if == ESP_GATT_IF_NONE || s_handles[RC_LOG_IDX_CHAR_VAL] == 0) return 0;

    int mtu = (int)s_mtu - 3;
    if (mtu <= 0) mtu = 20;
    int total = 0;
    while (len > 0) {
        int chunk = len > mtu ? mtu : len;
        if (!s_connected || s_conn_id == 0xFFFF) break;
        esp_err_t ret = esp_ble_gatts_send_indicate(
            s_gatts_if, s_conn_id, s_handles[RC_LOG_IDX_CHAR_VAL],
            (uint16_t)chunk, (uint8_t *)(buf + total), false);
        if (ret != ESP_OK) break;
        total += chunk;
        len -= chunk;
    }
    return total;
}

static void _ble_rc_log_sink(const char *buf, int len)
{
    if (len <= 0) return;
    if (s_in_bt_cb || portCHECK_IF_IN_ISR()) {
        DBG_UART_WRITE(buf, len);
        return;
    }
    if (!s_connected || !s_log_notify_on) {
        DBG_UART_WRITE(buf, len);
        return;
    }
    if (s_in_log_notify) {
        DBG_UART_WRITE(buf, len);
        return;
    }
    s_in_log_notify = true;
    ble_rc_log_notify(buf, len);
    s_in_log_notify = false;
}