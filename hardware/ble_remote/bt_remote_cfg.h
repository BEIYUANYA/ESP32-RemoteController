/**
 * @file bt_remote_cfg.h
 * @brief 蓝牙遥控设置：存在 SD 卡 /sdcard/config/bt/bt_remote.cfg（文本格式）
 */
#ifndef BT_REMOTE_CFG_H
#define BT_REMOTE_CFG_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BT_REMOTE_CFG_PATH   "/sdcard/config/bt/bt_remote.cfg"
#define BT_REMOTE_LAST_NAME_LEN  20
/* 发射功率下限（dBm）。低于这个值的旧配置会被自动抬上来，
 * 因为 0dBm 实测 RSSI 只有 -90 左右，连接基本建立不起来。 */
#define BT_TX_POWER_MIN          9

typedef struct {
    uint8_t name_suffix;      /* 0x00..0xFF → "ESP_0xXX" */
    int8_t  tx_power;         /* -12..9 dBm */
    uint8_t interval_idx;     /* 0=7.5ms 1=15ms 2=30ms 3=50ms */
    uint8_t auto_conn;        /* 1=进页面先直连上次设备 */
    uint8_t bt_on;            /* 蓝牙总开关，存 EEPROM 0x20 buf[4]，1=开 */
    uint8_t host_en;           /* PC host connect switch, EEPROM 0x2A */
    char    last_name[BT_REMOTE_LAST_NAME_LEN];
    uint8_t last_addr[6];
    uint8_t last_type;
    uint8_t last_valid;
} bt_remote_cfg_t;

/** 默认值（叫 RC-1、0dBm、15ms、自动连接开、蓝牙开关开） */
void bt_remote_cfg_defaults(bt_remote_cfg_t *cfg);

/** 从 SD 读；文件缺失/损坏返回 ESP_ERR_NOT_FOUND 并填默认值；同时从 EEPROM 读蓝牙开关 */
esp_err_t bt_remote_cfg_load(bt_remote_cfg_t *cfg);

/** 写回 SD（目录不存在会自动建）；SD 不可用时只打日志；**不碰蓝牙开关** */
esp_err_t bt_remote_cfg_save(const bt_remote_cfg_t *cfg);

/** 记录上次连接成功的设备（已自动写盘） */
esp_err_t bt_remote_cfg_set_last(bt_remote_cfg_t *cfg, const char *name,
                                 const uint8_t addr[6], uint8_t addr_type);

/** 清除上次设备（已自动写盘） */
esp_err_t bt_remote_cfg_clear_last(bt_remote_cfg_t *cfg);

/** 蓝牙总开关：独立存取 EEPROM（SW 块 buf[4]），和 SD 配置解耦 */
void bt_remote_cfg_enable(bt_remote_cfg_t *cfg, uint8_t on);
bool bt_remote_cfg_enabled(const bt_remote_cfg_t *cfg);

void bt_remote_cfg_name(const bt_remote_cfg_t *cfg, char *buf, size_t bufsz);
uint16_t bt_remote_cfg_interval_ms(const bt_remote_cfg_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* BT_REMOTE_CFG_H */