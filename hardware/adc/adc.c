/**
 * @file adc.c
 * @brief ADC1 oneshot 单次采样实现
 *
 * 新 oneshot 驱动 vs 旧驱动的区别：
 *   - 旧：adc1_config_width() + adc1_config_channel_atten() + adc1_get_raw()
 *   - 新：adc_oneshot_new_unit() + adc_oneshot_config_channel() + adc_oneshot_read()
 * 新驱动支持多采样、插值、温度补偿，本工程只用基础单次采样。
 *
 * 采样速度：单次 adc_oneshot_read() 约 10~20μs，7 个通道轮询一遍 ~150μs，
 *   远快于摇杆采集 1ms 周期的需求。
 */
#include "adc.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_adc/adc_oneshot.h"
#include "pins.h"

static const char *TAG = "ADC";

/** oneshot 单元句柄，所有通道共用一个 */
static adc_oneshot_unit_handle_t adc1_hdl = NULL;

/* 电池分压电阻比（实际值由硬件上两个电阻决定）
 * 如果硬件是 Vbat --- R1 --- ADC --- R2 --- GND，
 * ratio = (R1+R2) / R2。本机是两个 100k，比例为 2.0。
 * 等效源阻抗约 50kΩ，建议 ADC 脚对地加 100nF。
 */
#define BATTERY_DIV_RATIO  2.0f

esp_err_t adc_init(void)
{
    /* ---- 1. 创建 oneshot 单元 ----
     * unit_id = ADC_UNIT_1，ulp_mode = DISABLE 不启用深度睡眠下的 ULP ADC。
     */
    adc_oneshot_unit_init_cfg_t init_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&init_cfg, &adc1_hdl), TAG, "new unit failed");

    /* ---- 2. 逐个配置通道 ----
     * atten = 12dB 表示输入范围 0~3.6V（衰减比 1:1），完全覆盖 3.3V 电源。
     * bitwidth = 12 位，0~4095。
     * 7 个通道一次性配好，之后按需读取。
     */
    const int channels[] = {
        ADC1_CH_STICK_L_X, ADC1_CH_STICK_L_Y,
        ADC1_CH_STICK_R_X, ADC1_CH_STICK_R_Y,
        ADC1_CH_KNOB_L,    ADC1_CH_KNOB_R,
        ADC1_CH_BATTERY,
    };
    for (int i = 0; i < sizeof(channels) / sizeof(channels[0]); i++) {
        adc_oneshot_chan_cfg_t ch_cfg = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_12,
        };
        ESP_RETURN_ON_ERROR(
            adc_oneshot_config_channel(adc1_hdl, channels[i], &ch_cfg),
            TAG, "ch%d config failed", channels[i]);
    }

    ESP_LOGI(TAG, "ADC 初始化完成（7 个通道，12 位，12dB 衰减）");
    return ESP_OK;
}

int adc_read_raw(int channel)
{
    int raw = 0;
    if (adc_oneshot_read(adc1_hdl, channel, &raw) != ESP_OK) {
        return -1;
    }
    return raw;
}

float adc_read_voltage_mv(int channel)
{
    int raw = adc_read_raw(channel);
    if (raw < 0) return -1.0f;
    return (float)raw * 3600.0f / 4096.0f;
}

float adc_read_battery_voltage(void)
{
    /* 先算 ADC 引脚电压，再乘以分压比得到电池实际电压 */
    float v = adc_read_voltage_mv(ADC1_CH_BATTERY);
    if (v < 0) return -1.0f;
    return v * BATTERY_DIV_RATIO;
}