/**
 * @file ws2812.h
 * @brief WS2812B (XL-5050RGBC-2812B) RGB LED 驱动 —— ESP32-S3 RMT
 *
 * 第二版新增：GPIO48 驱动板载 RGB 灯。
 * WS2812B 单线协议，800Kbps，每 LED 24bit（MSB first，G-R-B）。
 * 用 RMT 硬件外设产生精确时序，CPU 零开销。
 */
#ifndef WS2812_H
#define WS2812_H

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#define WS2812_MAX_LEDS     8
#define WS2812_GAMMA_TABLE  1

typedef struct {
    uint8_t g;
    uint8_t r;
    uint8_t b;
} ws2812_color_t;

esp_err_t ws2812_init(uint8_t num_leds);

void ws2812_set_pixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b);
void ws2812_set_all(uint8_t r, uint8_t g, uint8_t b);

esp_err_t ws2812_refresh(void);

void ws2812_clear(void);
void ws2812_deinit(void);

uint8_t ws2812_get_count(void);

#endif /* WS2812_H */