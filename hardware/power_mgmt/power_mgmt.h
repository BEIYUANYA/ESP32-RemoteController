/**
 * @file power_mgmt.h
 * @brief 电源管理：电池电压阈值配置 + 剩余续航估算
 *
 * 配置存 AT24C02 0x68（8 字节一页，magic "PW"），
 * 续航档案存 0x70 / 0x78（magic "BE" / "BS"）。
 *
 * 估算思路参考 rtc_batt（8 字节页档案 + 限频采样 + 趋势外推），
 * 但主电池是单节锂电，按分钟级/小时级放电会话统计：
 *   - 不充电时每 60s 采一次电压（EMA 平滑），累计放电秒数；
 *   - 掉压足够时自校准「满电可用时长」；
 *   - 剩余时间 = 模型值（满电时长 × 电量）与掉压趋势外推的加权；
 *   - 充电期间暂停统计，拔线后以当前电压重建基线。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 休眠挡位：1 分 / 3 分 / 5 分 / 10 分 / 永久（0 = 不休眠） */
#define POWER_SLEEP_GEARS  5
extern const uint32_t POWER_SLEEP_MS[POWER_SLEEP_GEARS];

typedef struct {
    uint16_t full_mv;    /* 电压上限：>= 它显示 4.20V，也是电量条 100% */
    uint16_t empty_mv;   /* 电压下限：电量条 0% */
    uint16_t low_mv;     /* 低压报警阈值 */
    uint8_t  low_alarm;  /* 低压报警开关 0/1 */
    uint8_t  sleep_idx;  /* 休眠挡位 0..4 */
} power_cfg_t;

/** 读配置 + 续航档案（需先 at24c02_init） */
esp_err_t power_mgmt_init(void);

/** 当前配置（只读指针） */
const power_cfg_t *power_mgmt_cfg(void);

/** 把当前配置写回 EEPROM 0x68 */
void power_mgmt_save_cfg(void);

/* 修改配置：内部做范围和交叉校验（full 必须比 empty 高至少 100mV）。
 * 改动上下限会让电量百分比口径变化，因此会重建放电会话。 */
bool power_mgmt_set_full_mv(uint16_t mv);
bool power_mgmt_set_empty_mv(uint16_t mv);
bool power_mgmt_set_low_mv(uint16_t mv);
void power_mgmt_set_low_alarm(bool on);
void power_mgmt_set_sleep_idx(uint8_t idx);

/* SD3078 纽扣电池充电开关（0x80，magic "RC"）。默认关。 */
bool power_mgmt_rtc_charge_enabled(void);
void power_mgmt_set_rtc_charge(bool on);

/** 电量条百分比：按配置的上下限线性映射，夹 0~100 */
uint16_t power_mgmt_bar_pct(uint16_t mv);

/** 电压是否达到上限（保留接口；HOME 现在显示百分数） */
bool power_mgmt_should_display_full(uint16_t mv);

/** 是否处于低压报警状态（报警开 + 未充电 + 低于阈值） */
bool power_mgmt_is_low(uint16_t mv, bool charging);

/** 当前休眠超时（毫秒）；0 = 永久不休眠 */
uint32_t power_mgmt_sleep_ms(void);

/**
 * @brief 采样/统计入口（UI 每秒调用即可，内部 60s 限频）
 */
void power_mgmt_tick(uint16_t mv, bool charging);

/**
 * @brief 估算剩余可用时间
 * @param out_min 输出分钟数
 * @return false = 充电中（界面显示「充电中」）或数据无效
 */
bool power_mgmt_remaining_min(uint16_t mv, bool charging, uint32_t *out_min);

/** 本次开机运行秒数 */
uint32_t power_mgmt_uptime_s(void);

/**
 * @brief 低压报警是否该响（每 60 秒最多一次）
 */
bool power_mgmt_low_alarm_due(uint16_t mv, bool charging, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
