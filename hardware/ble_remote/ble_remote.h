/**
 * @file ble_remote.h
 * @brief 蓝牙遥控：GATTC 主机，扫描/连接外部 BLE 串口模块（NUS 或 FFE0/FFE1）
 *
 * 注意：ESP32-S3 只有 BLE，连不了 HC-05/HC-06（经典蓝牙 SPP）。
 * 可用对端：HM-10/HC-08 等 BLE 串口模块、nRF Toolbox(UART)、另一块跑 NUS 的 ESP32。
 */
#ifndef BLE_REMOTE_H
#define BLE_REMOTE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "bt_remote_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_REMOTE_SCAN_MAX   8
#define BLE_REMOTE_NAME_LEN   24

typedef enum {
    BLE_REMOTE_IDLE = 0,
    BLE_REMOTE_SCANNING,      /* 列表页：一直在扫 */
    BLE_REMOTE_CONNECTING,    /* 已发起连接，等服务发现 */
    BLE_REMOTE_READY,         /* 已订阅 notify，可以发数据 */
    BLE_REMOTE_BACKOFF,       /* 断线后等待重连 */
    BLE_REMOTE_ERROR,
} ble_remote_state_t;

typedef struct {
    uint8_t  bda[6];
    uint8_t  addr_type;
    char     name[BLE_REMOTE_NAME_LEN];
    int8_t   rssi;
} ble_remote_dev_t;

/** 进入蓝牙遥控页：初始化栈、按配置自动重连或开始扫描 */
esp_err_t ble_remote_start(const bt_remote_cfg_t *cfg);

/** 离开蓝牙遥控页：停扫描 / 断开 / 取消重连（栈保持） */
void ble_remote_stop(void);

/** 重新开始扫描（列表页「重新扫描」） */
esp_err_t ble_remote_rescan(void);

/** 连接列表里的某个设备 */
esp_err_t ble_remote_connect_dev(const ble_remote_dev_t *dev);

/** UI 每帧调用：处理连接超时与自动重连退避 */
void ble_remote_poll(void);

ble_remote_state_t ble_remote_state(void);
const char *ble_remote_state_str(void);

int ble_remote_scan_count(void);
const ble_remote_dev_t *ble_remote_scan_get(int idx);

bool ble_remote_ready(void);

/** 发送数据（nRF 协议定稿前，UI 用递增数字占位验证链路） */
int ble_remote_send(const uint8_t *data, size_t len);

/** 当前连接对端名称/地址（未连接返回空串 / NULL） */
const char *ble_remote_peer_name(void);
const uint8_t *ble_remote_peer_addr(void);

/** 遥控帧长度（和对端 ble_rc 的 BLE_RC_FRAME_LEN 一致，12 字节） */
#define BLE_REMOTE_FRAME_LEN 12

/**
 * @brief 取最近一次 notify 过来的帧（对端发来的摇杆/按键）
 * @param out     输出缓冲，长度 BLE_REMOTE_FRAME_LEN
 * @param age_ms  可选，返回距收到多少毫秒
 * @return 收到过 true
 */
bool ble_remote_last_rx(uint8_t out[BLE_REMOTE_FRAME_LEN], uint32_t *age_ms);

#ifdef __cplusplus
}
#endif

#endif /* BLE_REMOTE_H */
