/**
 * @file ble_link.h
 * @brief BLE 协议栈唯一所有者（controller + Bluedroid + GAP 事件派发）
 *
 * 背景：FW31 之前每个蓝牙模块自己 init controller/bluedroid，导致第二个模块
 * （蓝牙遥控的 GATTC 主机）无法再用同一套栈。FW32 起栈只在这里初始化一次：
 *
 *   - ble_rc       → GATTS 从机 0xFFE0（自主广播）
 *   - ble_remote   → GATTC 扫描/连接（自主选择）
 *
 * 栈初始化是懒加载：开机不初始化，第一次进入蓝牙页面才调用 ble_link_init()。
 * 退出页面只停广播/扫描/断开，**不 deinit**——反复 init/deinit 会碎片化内部 RAM。
 */
#ifndef BLE_LINK_H
#define BLE_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_gap_ble_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 最多几个模块订阅 GAP 事件（ble_remote / ble_rc 各一个） */
#define BLE_LINK_GAP_SUBS   2

/**
 * @brief 初始化 BLE 栈（幂等）
 *
 * 依次完成 controller init/enable(BLE) → bluedroid init/enable → 注册 GAP 派发。
 * 重复调用直接返回 ESP_OK。
 */
esp_err_t ble_link_init(void);

/** @brief 栈是否已经初始化并可调用 GAP/GATT API */
bool ble_link_ready(void);

/**
 * @brief 注册一个 GAP 事件回调
 *
 * Bluedroid 本身只允许注册一个 GAP 回调，这里做一次多路派发。
 * 必须在 ble_link_init() 之后调用；返回 ESP_ERR_NO_MEM 表示订阅位已满。
 */
esp_err_t ble_link_gap_register(esp_gap_ble_cb_t cb);

/**
 * @brief 本机在这几个功能里扮演的 BLE 身份
 *
 * 栈只有一个、芯片的 public MAC 也只有一个，所以「蓝牙遥控」的三种身份
 * 在电脑/手机眼里本来是同一台设备——一进「自主广播模式」，Windows 会把
 * 它当成之前连过的设备自动连上来。
 *
 * 这里给每个身份分配一个**固定派生的随机静态地址**（由芯片 public MAC 算出，
 * 每次开机都一样，配对不会丢），手机/电脑就把它们当成不同的设备。
 * 不使用 BLE 的页面保持 public 地址。
 */
typedef enum {
    BLE_LINK_ROLE_PUBLIC  = 0,   /* 不用 BLE 的页面（默认）→ public 地址 */
    BLE_LINK_ROLE_RC_ADV  = 1,   /* 蓝牙遥控「自主广播」→ 随机静态地址 */
    BLE_LINK_ROLE_REMOTE  = 2,   /* 蓝牙遥控「自主选择」（GATTC）→ 随机静态地址 */
    BLE_LINK_ROLE_HOST    = 3,   /* 上位机（目前不跑 BLE，留着占位） */
} ble_link_role_t;

/**
 * @brief 切换当前身份（会改广播/扫描用的本机地址）
 * @note  内部先停广播；正在连接时调用可能失败，调用方应先断开
 */
esp_err_t ble_link_set_role(ble_link_role_t role);

/** @brief 当前身份对应的本机地址类型（BLE_ADDR_TYPE_PUBLIC / _RANDOM） */
uint8_t ble_link_own_addr_type(void);

/** @brief 当前身份的本机 MAC 字符串（"AA:BB:..."），给 UI 显示用
 *         蓝牙栈未初始化、拿不到地址时返回 "--"（不是 NULL） */
const char *ble_link_own_mac_str(void);

/** @brief 设置本机蓝牙名称（GAP device name） */
esp_err_t ble_link_local_name(const char *name);

/**
 * @brief 设置默认发射功率
 * @param dbm 允许 -12/-9/-6/-3/0/3/6/9，其他值按最接近档处理
 */
esp_err_t ble_link_tx_power(int8_t dbm);

/**
 * @brief 连接建立后请求连接间隔（主机身份调用）
 * @param min_ms/max_ms 毫秒，内部换算成 1.25ms 单位
 */
esp_err_t ble_link_conn_params(const esp_bd_addr_t bda, uint16_t min_ms, uint16_t max_ms);

/**
 * @brief 删除所有已绑定设备
 * @param out_removed 可选，返回删除数量
 */
esp_err_t ble_link_forget_peers(int *out_removed);

/**
 * @brief 返回已配对设备数（ble_link 内部保护，未初始化返回 0）
 */
int ble_link_bond_count(void);

#ifdef __cplusplus
}
#endif

#endif /* BLE_LINK_H */