/**
 * @file backlight.h
 * @brief TFT 屏幕背光 PWM 驱动
 *
 * 第二版新增：GPIO39 输出 LEDC PWM 调亮度。
 * LEDC TIMER1 / **CHANNEL_1**，500Hz，8bit 占空比（0~255）。
 * 蜂鸣器用 TIMER0 / CHANNEL_0；LEDC 通道是全局资源，必须错开。
 */
#ifndef BACKLIGHT_H
#define BACKLIGHT_H

#include "esp_err.h"
#include <stdint.h>

/**
 * @brief 初始化背光 PWM
 *
 * GPIO39 → LEDC TIMER1 / CHANNEL_1，500Hz，8bit。
 * 初始化后默认亮度 80%（204/255）。
 */
esp_err_t backlight_init(void);

/**
 * @brief 设置亮度（原始占空比 0~255）
 *
 * @param duty  0 = 全灭，255 = 最亮
 */
void backlight_set_duty(uint8_t duty);

/**
 * @brief 设置亮度百分比（0~100）
 *
 * @param percent  0 = 全灭，100 = 最亮
 */
void backlight_set_percent(uint8_t percent);

/** 当前亮度百分比（初始化后默认 80） */
uint8_t backlight_get_percent(void);

#endif /* BACKLIGHT_H */