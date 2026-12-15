/**
 * @file ble_rc.h
 * @brief 蓝牙遥控「自主广播模式」：本机当 BLE 从机（GATTS 服务端）
 *
 * 这里不是标准 HID，而是自己定义一个
 * HM-10 风格的串口服务（0xFFE0 服务 / 0xFFE1 特性，可写 + 可通知），
 * 这样两端都能是同一个固件：
 *
 *   甲机 ble_rc    （从机，广播）  ←── BLE ──→  乙机 ble_remote（主机，扫描连接）
 *   手机 / PC 上的 BLE 调试助手同样能连（看到 ESP_1、服务 FFE0、特性 FFE1）
 *
 * 数据帧固定 12 字节，**和 2.4G（nrf_rc）上行帧完全一样**，两种链路共用
 * 一套解析代码（nrf_rc.h 里有逐字节说明）：
 *
 *   [0] 0x59 帧头        [1] 0x01 版本      [2] seq 序号
 *   [3..6]  左X 左Y 右X 右Y（0~100）
 *   [7..8]  左旋钮 右旋钮（0~100）
 *   [9] 拨杆位 bit0..3   [10] 上方按钮位 bit0..3
 *   [11] CRC8（覆盖 [0]~[10]）
 *
 * 每 50ms 发一次（notify，走 0xFFE1）。MTU 默认 23 时最大载荷 20 字节，
 * 12 字节不用协商 MTU 也能发。
 */
#ifndef BLE_RC_H
#define BLE_RC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 遥控帧长度（与 NRF_RC_UP_LEN 一致） */
#define BLE_RC_FRAME_LEN 12

/**
 * 说明：FW72 已删除「蓝牙鼠标」页（原来的 4 字节鼠标报文模式）。
 * 现在这个 GATTS 服务只用于自主广播遥控帧和上位机控制帧。
 */
#define BLE_RC_MOUSE_LEN 4

/**
 * @brief 开始广播（栈懒加载；重复调用只是重启广播）
 * @param name 广播里的设备名，一般传 bt_remote_cfg_name() 的 "ESP_1".."ESP_9"
 */
esp_err_t ble_rc_start(const char *name);

/**
 * @brief 设置广播发射功率（-12..9 dBm），会立刻重启广播让新功率生效。
 *
 * esp_ble_tx_power_set() 对「已经在跑」的广播不起作用，所以要停播-设功率-重播。
 * 不调这个的话，界面上改了功率但射频仍是旧的 0dBm，
 * 表现为 RSSI 常年 -90dBm、连接几乎必然超时。
 */
void ble_rc_set_tx_power(int8_t dbm);

/** @brief 停广播 + 断开对端（不清 BLE 栈） */
void ble_rc_stop(void);

/** @brief 兜底：应该在广播却没在广播时重新拉起来（页面每帧调用即可） */
void ble_rc_ensure_adv(void);

bool     ble_rc_connected(void);
bool     ble_rc_notify_on(void);
bool     ble_rc_adv_active(void);
uint16_t ble_rc_mtu(void);
uint32_t ble_rc_sent_frames(void);

/** @brief 本机 BLE 地址 "AA:BB:.."（栈没起来时返回 NULL） */
const char *ble_rc_local_mac(void);
/** @brief 已连接对端的地址；没连上返回 NULL */
const char *ble_rc_peer_mac(void);

/** @brief 通知对端一帧（对端没开通知/没连上返回 0，成功返回字节数） */
int ble_rc_send(const uint8_t *data, size_t len);

/**
 * @brief 取最近一次收到的帧（对端写过来的 12 字节）
 * @param out     输出缓冲，长度 BLE_RC_FRAME_LEN
 * @param age_ms  可选，返回距收到多少毫秒
 * @return 收到过 true
 */
bool ble_rc_last_rx(uint8_t out[BLE_RC_FRAME_LEN], uint32_t *age_ms);

/** @brief 通过 BLE notify 发一段日志文本给已连接的上位机（MTU 自动分片）
 *  @return 成功发出去的字节数；没连上/没开通知返回 0 */
int ble_rc_log_notify(const char *buf, int len);

#endif /* BLE_RC_H */