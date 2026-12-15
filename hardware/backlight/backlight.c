#include "backlight.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/ledc.h"
#include "pins.h"

static const char *TAG = "BACKLIGHT";

#define BL_LEDC_TIMER       LEDC_TIMER_1
/* 通道必须和蜂鸣器错开！LEDC 的 channel 是全局资源：
 * 两个驱动都用 CH_0 时，后初始化的背光会把蜂鸣器的 CH_0 抢走，
 * 之后 buzzer_on/off 实际在改背光占空比 —— 表现为按一下键背光闪一下、
 * 然后被 buzzer_off() 关掉。蜂鸣器用 CH_0，背光用 CH_1。 */
#define BL_LEDC_CHANNEL     LEDC_CHANNEL_1
#define BL_LEDC_SPEED       LEDC_LOW_SPEED_MODE
#define BL_LEDC_RES         LEDC_TIMER_8_BIT
#define BL_LEDC_HZ          500     /* 100Hz 部分人会看到频闪/相机条纹，500Hz 更稳 */
#define BL_DEFAULT_PERCENT  80
/* 背光下限：再低 PWM 占空比只有几个计数，部分屏会闪/直接黑，
 * 统一夹到 4%，0 也按 4% 处理。 */
#define BL_MIN_PERCENT      4

static uint8_t s_percent = 0;

esp_err_t backlight_init(void)
{
    ledc_timer_config_t tcfg = {
        .speed_mode      = BL_LEDC_SPEED,
        .duty_resolution = BL_LEDC_RES,
        .timer_num       = BL_LEDC_TIMER,
        .freq_hz         = BL_LEDC_HZ,
        .clk_cfg         = LEDC_USE_RC_FAST_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&tcfg), TAG, "ledc timer config failed");

    ledc_channel_config_t ccfg = {
        .gpio_num     = TFT_BACKLIGHT_GPIO,
        .speed_mode   = BL_LEDC_SPEED,
        .channel      = BL_LEDC_CHANNEL,
        .intr_type    = LEDC_INTR_DISABLE,
        .timer_sel    = BL_LEDC_TIMER,
        .duty         = 0,
        .hpoint       = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ccfg), TAG, "ledc channel config failed");

    backlight_set_percent(BL_DEFAULT_PERCENT);

    ESP_LOGI(TAG, "背光初始化完成（PWM %dHz，亮度 %d%%，GPIO%d）",
             BL_LEDC_HZ, BL_DEFAULT_PERCENT, TFT_BACKLIGHT_GPIO);
    return ESP_OK;
}

void backlight_set_duty(uint8_t duty)
{
    ledc_set_duty(BL_LEDC_SPEED, BL_LEDC_CHANNEL, duty);
    ledc_update_duty(BL_LEDC_SPEED, BL_LEDC_CHANNEL);
    s_percent = (uint8_t)((uint16_t)duty * 100 / 255);
}

void backlight_set_percent(uint8_t percent)
{
    if (percent > 100) percent = 100;
    if (percent < BL_MIN_PERCENT) percent = BL_MIN_PERCENT;
    /* 向上取整：4% → duty 11 → 回读 4%，不会因为整除丢成 3%。 */
    uint8_t duty = (uint8_t)(((uint16_t)percent * 255 + 99) / 100);
    backlight_set_duty(duty);
}

uint8_t backlight_get_percent(void)
{
    return s_percent;
}