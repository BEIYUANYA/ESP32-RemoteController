/**
 * @file rtc_batt.h
 * @brief SD3078 纽扣电池（CR1220）长期寿命估算
 *
 * 记录存在 AT24C02 0x10 起的 8 字节页：
 *   0x10 magic 'BT'   0x12 最新电压(mV)
 *   0x14 初始电压(mV) 0x16 起始日（1970 起的第几天）
 *
 * 运行期每 30 分钟强制测一次 VBAT；估算同时用：
 *   1) CR1220 电压-剩余容量曲线（主模型）
 *   2) 从起始日到今天的掉压速度，外推到 2.7V（观察够久才启用）
 * 置信度按“观察天数 / 是否测到明显掉压 / 是否接近截止电压”计算。
 */
#ifndef RTC_BATT_H
#define RTC_BATT_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint16_t mv;         /**< 最新电压 mV */
    uint16_t start_mv;   /**< 建立档案时的电压 mV */
    int      days_used;  /**< 档案建立至今的天数 */
    int      remain_days;/**< 预计还能用多少天；-1 表示无法估算 */
    int      confidence; /**< 0~100，估算置信度 */
    bool     valid;      /**< 档案有效（有有效电压） */
    bool     rtc_valid;  /**< 系统时间可信（>=2024），影响天数/置信度 */
} rtc_batt_info_t;

/** 开机调用：读档案；没有档案就用当前电压建一个 */
void rtc_batt_init(void);

/** 主循环调用：每 30 分钟采样一次并落盘（不满足间隔时立即返回） */
void rtc_batt_tick(void);

/** 取估算结果（只读快照） */
void rtc_batt_get(rtc_batt_info_t *out);

/** 换了另一块电池：以当前电压为新的起点重新估算 */
void rtc_batt_new_battery(void);

/** 还是原来那块电池：保留原起点和已用天数 */
void rtc_batt_same_battery(void);

#endif /* RTC_BATT_H */
