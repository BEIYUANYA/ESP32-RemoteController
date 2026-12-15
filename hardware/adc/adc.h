/**
 * @file adc.h
 * @brief ADC1 7 通道采集（摇杆 ×4 + 旋钮 ×2 + 电池电压）
 *
 * 使用 ESP-IDF 新的 oneshot 单次采样驱动（旧 adc1_get_raw() 已弃用）。
 * ESP32-S3 有 ADC1（GPIO1~10）和 ADC2（GPIO11~20），但 **ADC2 在 WiFi 开启时
 * 不可用**，本工程 WiFi 常开，所以全部模拟量都挂 ADC1。ADC1 也已没有空余通道。
 *
 * 通道分配（按实物接线，2026-11-01 核对）：
 *   ADC1_CH_0 → GPIO1  (右摇杆 Y)
 *   ADC1_CH_1 → GPIO2  (右摇杆 X)
 *   ADC1_CH_3 → GPIO4  (电池电压，外接分压电阻)
 *   ADC1_CH_4 → GPIO5  (右旋钮)
 *   ADC1_CH_5 → GPIO6  (左摇杆 Y)
 *   ADC1_CH_6 → GPIO7  (左摇杆 X)
 *   ADC1_CH_7 → GPIO8  (左旋钮)
 *
 * ⚠️ 注意 ADC1_CH_2 (GPIO3) 没有用——GPIO3 是 Strapping 引脚！
 */
#ifndef ADC_H
#define ADC_H

#include "esp_err.h"
#include <stdint.h>

/* ---- ADC1 通道编号 → GPIO 映射 ----
 * 先按 GPIO 命名（编号是 ESP32-S3 ADC1 的硬件序号，不能随手改），
 * 再给一组语义别名。接线变了只改下面的别名，不要改 GPIO 编号。
 */
#define ADC1_CH_GPIO1   0   /* GPIO1 */
#define ADC1_CH_GPIO2   1   /* GPIO2 */
#define ADC1_CH_GPIO4   3   /* GPIO4 */
#define ADC1_CH_GPIO5   4   /* GPIO5 */
#define ADC1_CH_GPIO6   5   /* GPIO6 */
#define ADC1_CH_GPIO7   6   /* GPIO7 */
#define ADC1_CH_GPIO8   7   /* GPIO8 */

/* ---- 语义别名（唯一需要按实物接线维护的地方）---- */
#define ADC1_CH_STICK_R_Y   ADC1_CH_GPIO1   /* 右摇杆 Y */
#define ADC1_CH_STICK_R_X   ADC1_CH_GPIO2   /* 右摇杆 X */
#define ADC1_CH_BATTERY     ADC1_CH_GPIO4   /* 电池电压检测（外接分压电阻） */
#define ADC1_CH_KNOB_R      ADC1_CH_GPIO5   /* 右旋钮 */
#define ADC1_CH_STICK_L_Y   ADC1_CH_GPIO6   /* 左摇杆 Y */
#define ADC1_CH_STICK_L_X   ADC1_CH_GPIO7   /* 左摇杆 X */
#define ADC1_CH_KNOB_L      ADC1_CH_GPIO8   /* 左旋钮 */

/**
 * @brief 初始化 ADC1，配置上述 7 个通道
 *
 * 分辨率 12-bit (0~4095)，衰减 12dB（测量范围 0~3.6V，覆盖 3.3V 电源）。
 * 使用 oneshot 模式——每次 read 都是独立的单次采样，非连续扫描。
 */
esp_err_t adc_init(void);

/**
 * @brief 读取指定通道的原始 ADC 值
 * @return 0~4095 原始值，失败返回 -1
 */
int   adc_read_raw(int channel);

/**
 * @brief 读取指定通道并转换为电压 (mV)
 * @return 电压值，失败返回 -1.0f
 */
float adc_read_voltage_mv(int channel);

/**
 * @brief 读取电池电压 (V)，自动乘以分压比
 *
 * 硬件分压电阻：Vbat --- 100kΩ --- ADC引脚 --- 100kΩ --- GND（比例 2:1）
 * 等效源阻抗约 50kΩ，建议在 ADC 脚对地加 100nF，能明显稳住采样。
 *
 * @return 电池电压，失败返回 -1.0f
 */
float adc_read_battery_voltage(void);

#endif /* ADC_H */