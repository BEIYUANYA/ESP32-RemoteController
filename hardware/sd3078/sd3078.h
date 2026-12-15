/**
 * @file sd3078.h
 * @brief SD3078 高精度 RTC（I2C 0x32，内置晶振 + 温度补偿）
 *
 * 硬件：VBAT 接 CR2032 / CR1220 等纽扣电池（不可充）。
 * SD3078 内部有 3.3V 稳压充电电路，换纽扣电池后必须把 18H 写成 0x00
 * （EN_Charge=0）关闭充电，否则会对白电池强行充电。
 *
 * 时间寄存器是 BCD：00H 秒 / 01H 分 / 02H 时 / 03H 星期 / 04H 日 / 05H 月 / 06H 年。
 * 写 00H~1FH 前必须先按顺序置 WRTC1/2/3（0x10 bit7 → 0x0F bit2 → 0x0F bit7）。
 */
#ifndef SD3078_H
#define SD3078_H

#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include "esp_err.h"

/** 7-bit I2C 地址（8-bit 写 0x64 / 读 0x65） */
#define SD3078_I2C_ADDR     0x32

typedef struct {
    int year;       /**< 2000~2099 */
    int month;      /**< 1~12 */
    int day;        /**< 1~31 */
    int weekday;    /**< 1~7，芯片自定义，仅存储 */
    int hour;       /**< 0~23 */
    int minute;     /**< 0~59 */
    int second;     /**< 0~59 */
} sd3078_time_t;

/** 挂 I2C 总线并探测芯片；成功返回 ESP_OK，芯片不在返回错误 */
esp_err_t sd3078_init(void);

/** 芯片是否探测到了 */
bool sd3078_present(void);

/** 读时间；BCD 越界（芯片没电/没设过）返回 ESP_ERR_INVALID_RESPONSE */
esp_err_t sd3078_read_time(sd3078_time_t *out);

/** 写时间（BCD，24 小时制） */
esp_err_t sd3078_set_time(const sd3078_time_t *t);

/** 把当前系统时间（本地时区）写进 SD3078 */
esp_err_t sd3078_set_system_time(void);

/** 本次开机必须调用：18H = 0x82，开启 2kΩ 充电给超级电容 */
esp_err_t sd3078_enable_charge(void);

/** 纽扣电池版必须调用：18H = 0x00，关闭内部充电电路 */
esp_err_t sd3078_disable_charge(void);

/** 读 VBAT 电压（mV）：1AH[7]<<8 | 1BH，单位 10mV（读最近一次自动测量值，不阻塞） */
esp_err_t sd3078_read_vbat_mv(uint16_t *mv);

/** 强制立即测一次 VBAT（会写 19H bit4 并等待约 20ms，勿在 UI 循环里调用） */
esp_err_t sd3078_measure_vbat_now(void);

/**
 * @brief 系统时间是否有效（>= 2024 年），有效时输出本地时间
 *
 * 开机时已经用 SD3078 设置过系统时间；没联网时由系统时钟自己往后推。
 */
bool sd3078_system_time_valid(struct tm *out);

#endif /* SD3078_H */