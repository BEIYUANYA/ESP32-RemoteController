/**
 * @file gpio.c
 * @brief GPIO 总线层占位实现
 *
 * 本组件故意只做占位。所有设备特定引脚（CS/DC/RES/CE/IRQ/蜂鸣器等）
 * 全部在各自设备驱动内部初始化，不再集中管理。
 *
 * 为什么这样设计？
 *   - CS/DC/RES 这些引脚和设备的时序强耦合（比如 TFT 写命令前后要拉 CS）
 *   - 把它们放在 gpio.c 会导致 gpio 组件依赖所有设备，违反内聚原则
 *   - 设备驱动自己管 → 依赖链清晰，gpio 组件可以是空的
 */
#include "gpio.h"
#include "esp_log.h"

static const char *TAG = "GPIO";

esp_err_t gpio_init(void)
{
    ESP_LOGI(TAG, "总线层就绪（各设备引脚由各自的驱动管理）");
    return ESP_OK;
}