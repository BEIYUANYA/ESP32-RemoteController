/**
 * @file font.h
 * @brief SD .fnt 中文字库加载 + 渲染组件
 *
 * 文件格式规范见 hardware/ui/字库与图片文件规范.md。
 * PC 端生成工具见 python_tools/生成字库.py。
 *
 * 使用流程：
 *   font_init()  从 SD 卡加载字库：/sdcard/assets/fonts/cjk16.fnt（全量
 *                GB2312）和 cjk24.fnt（界面子集）。文件**不进固件**，
 *                也不整块读进 RAM——只抽块索引，字模用哪个读哪个。
 *                改了字库后用 python_tools/生成字库.py 重新生成，把
 *                will_SD/assets/fonts 下的 .fnt 拷到卡上即可，不用重烧固件。
 *   font_draw_utf8(x, y, "无线设置", fc, bc, 16)  画 UTF-8 字符串
 *   ASCII 字符（0x21-0x7E）仍走 tft_show_char()，不进 .fnt 查找
 */
#ifndef FONT_H
#define FONT_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#define FONT_PATH_16  "/sdcard/assets/fonts/cjk16.fnt"
#define FONT_PATH_24  "/sdcard/assets/fonts/cjk24.fnt"

esp_err_t font_init(void);

/**
 * @brief 关掉字库文件（进 U 盘页把 SD 交给电脑之前调用）
 *
 * 之后 font_init() 可以重新打开。关闭后 font_is_loaded() 为 false，
 * 中文会画成 '?'，所以调用方应先把要显示的内容画完。
 */
void font_suspend(void);

esp_err_t font_status(void);

bool font_is_loaded(uint8_t sizey);

uint16_t font_text_width(const char *str, uint8_t sizey);

void font_draw_utf8(uint16_t x, uint16_t y, const char *str,
                    uint16_t fc, uint16_t bc, uint8_t sizey);

#endif /* FONT_H */