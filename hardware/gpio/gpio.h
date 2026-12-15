/**
 * @file gpio.h
 * @brief GPIO 基础设施（空壳占位）
 *
 * ⚠️ 本组件故意只做占位——所有设备特定的 GPIO 初始化
 *   （CS/DC/RES/CE/IRQ 等）已经全部剥离到各设备驱动内部。
 *   这是"总线与设备分离"架构的核心原则：
 *
 *     GPIO 总线层 → 不管具体引脚
 *     每个设备 init() → 自己 gpio_config() 自己的引脚
 *
 *   未来如果需要做全局 GPIO 管理（比如统一设置某个按键中断），
 *   可以在这里扩展。
 */
#ifndef GPIO_H
#define GPIO_H

#include "esp_err.h"

/**
 * @brief GPIO 总线层初始化占位
 *
 * 目前只打个 log，设备引脚由各自驱动管理。
 * 调用顺序：在所有设备 init() 之前调用即可。
 */
esp_err_t gpio_init(void);

#endif /* GPIO_H */