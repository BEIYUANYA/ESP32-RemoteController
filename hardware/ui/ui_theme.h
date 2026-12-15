/**
 * @file ui_theme.h
 * @brief TFT 界面配色总表（改颜色只改这一个文件）
 *
 * 颜色统一写成 24 位十六进制 0xRRGGBB（和 #RRGGBB 一一对应，只是 C 里用 0x 前缀），
 * 由 UI_RGB() 在编译期折算成屏幕用的 RGB565。
 * 改颜色时直接改 0x 后面 6 位，注释里写的就是这个颜色的中文含义。
 *
 * 分类：
 *   1. 背景与框架      底色、面板、边框、未激活描边、文字
 *   2. 顶部圆点        4 个顶部按键的松开/按下
 *   3. 滑块            轨道 + 数值渐变（0% / 50% / 100% 三个锚点）
 *   4. 拨杆            向上 / 向下
 *   5. 摇杆            外框、十字线、旋钮圆点
 *   6. 实体按键        8 个按键的松开/按下
 *   7. 进度条          按住时长渐变（0% / 50% / 100% 三个锚点）
 *
 * 同名颜色在不同控件里故意分开定义——想单独调某一个控件时互不影响。
 */
#ifndef UI_THEME_H
#define UI_THEME_H

#include <stdint.h>

/**
 * 24 位 0xRRGGBB → RGB565（屏幕原生格式），纯位运算，编译期常量。
 * 用法：UI_RGB(0x161A30)
 */
#define UI_RGB(hex)                     \
    ((uint16_t)((((uint32_t)(hex) >> 19) & 0x1F) << 11 | \
                (((uint32_t)(hex) >> 10) & 0x3F) << 5  | \
                (((uint32_t)(hex) >>  3) & 0x1F)))

/* ================================================================
 *  1. 背景与框架
 * ================================================================ */

#define UI_COLOR_BG             UI_RGB(0x080A18)    /* 整屏背景：深蓝黑 #080A18 */
#define UI_COLOR_PANEL          UI_RGB(0x161A30)    /* 控件内底：深蓝 #161A30 */
#define UI_COLOR_FRAME          UI_RGB(0x465A7D)    /* 边框/十字线：灰蓝 #465A7D */
#define UI_COLOR_IDLE           UI_RGB(0x5F7396)    /* 未激活描边：中蓝灰 #5F7396 */
#define UI_COLOR_TEXT           UI_RGB(0xFFFFFF)    /* 小号标签文字：白（原来 #829BBE 太灰） */
#define UI_COLOR_DIM            UI_RGB(0x829BBE)    /* 进度条下面的调试行等次要文字 */
#define UI_COLOR_VALUE          UI_RGB(0xFFFFFF)    /* 数值/表头/选中高亮：白 */
#define UI_COLOR_BATTERY_FILL   UI_RGB(0x50C8FF)    /* 电池填充：青 */
#define UI_COLOR_BATTERY_LOW    UI_RGB(0xFF5A46)    /* 电池低电压：橙红 */

/* ================================================================
 *  2. 顶部四个圆点
 * ================================================================ */

#define UI_COLOR_PRESS          UI_RGB(0x00DC78)    /* 按下：亮绿 #00DC78 */
#define UI_COLOR_RELEASE        UI_COLOR_BG                     /* 松开：填背景色，等于挖空 */

/* ================================================================
 *  3. 滑块（电位器数值条）
 * ================================================================ */

#define UI_COLOR_SLIDER_0       UI_RGB(0x005AFF)    /* 填充 0%：蓝 #005AFF */
#define UI_COLOR_SLIDER_50      UI_RGB(0x00DC8C)    /* 填充 50%：青绿 #00DC8C */
#define UI_COLOR_SLIDER_100     UI_RGB(0xFF3C28)    /* 填充 100%：红 #FF3C28 */

/* ================================================================
 *  4. 拨杆
 * ================================================================ */

#define UI_COLOR_LEVER_UP       UI_RGB(0x50C8FF)    /* 向上拨（上半实心）：青 #50C8FF */
#define UI_COLOR_LEVER_DOWN     UI_RGB(0xFF9628)    /* 向下拨（下半实心）：橙 #FF9628 */

/* ================================================================
 *  5. 摇杆
 * ================================================================ */

#define UI_COLOR_JOY_FRAME      UI_COLOR_FRAME  /* 摇杆外框：跟随边框色 */
#define UI_COLOR_JOY_CROSS      UI_COLOR_FRAME  /* 摇杆十字线：跟随边框色 */
#define UI_COLOR_KNOB           UI_RGB(0x78EBFF)    /* 摇杆位置圆点：亮青 #78EBFF */

/* ================================================================
 *  6. 实体按键（底部 8 个）
 * ================================================================ */

#define UI_COLOR_KEY_PRESS      UI_RGB(0xFF5A46)    /* 按下：橙红 #FF5A46 */
#define UI_COLOR_KEY_RELEASE    UI_COLOR_BG /* 松开：填背景色 */

/* ================================================================
 *  7. 按住时长进度条
 * ================================================================ */

#define UI_COLOR_BAR_0          UI_RGB(0x28E63C)    /* 0%（刚开始按）：绿 #28E63C */
#define UI_COLOR_BAR_50         UI_RGB(0xFFE632)    /* 50%（按了一半）：黄 #FFE632 */
#define UI_COLOR_BAR_100        UI_RGB(0xFF3228)    /* 100%（按满 3 秒）：红 #FF3228 */

/* ================================================================
 *  8. 电池电压动态配色（3 锚点平滑渐变：红→黄→绿）
 *     电压从低到高连续渐变，无硬切换；滞回 ±mV 防边界抖动。
 *     锚点：<=3300 红  →  3600 黄  →  >=4100 绿
 * ================================================================ */

#define UI_COLOR_BATTERY_RED    UI_RGB(0xFF3228)    /* <=3.3V：危险红 */
#define UI_COLOR_BATTERY_YELLOW UI_RGB(0xFFE632)    /* 3.6V：中间黄 */
#define UI_COLOR_BATTERY_GREEN  UI_RGB(0x00DC78)    /* >=4.1V：满电绿 */

#define UI_BATTERY_MV_RED       3300
#define UI_BATTERY_MV_YELLOW    3600
#define UI_BATTERY_MV_GREEN     4100
#define UI_BATTERY_HYSTERESIS   30      /* 滞回 ±mV */

/* 充电闪电：插着 USB（VBUS 有 5V）时画在电池框内电压左边 */
#define UI_COLOR_BATTERY_CHARGE UI_RGB(0xFFE632)    /* 充电闪电：黄 #FFE632 */

/* ================================================================
 *  9. 温度动态配色（4 段渐变，ui.c 里 temp_color() 用）
 *     BMI160 片上温度典型范围 20~60C：
 *       <=28C 蓝 凉快    28~42C 绿 正常    42~55C 橙 偏热    >=55C 红 过热
 * ================================================================ */

#define UI_COLOR_TEMP_COOL      UI_RGB(0x50C8FF)    /* <=28C：凉快蓝 */
#define UI_COLOR_TEMP_OK        UI_RGB(0x00DC78)    /* 28~42C：正常绿 */
#define UI_COLOR_TEMP_WARN      UI_RGB(0xFFE632)    /* 42~55C：偏热黄 */
#define UI_COLOR_TEMP_HOT       UI_RGB(0xFF3228)    /* >=55C：过热红 */

#define UI_TEMP_CRIT_C          28
#define UI_TEMP_WARN_C          42
#define UI_TEMP_HOT_C           55
#define UI_TEMP_HYSTERESIS_C    2       /* 温度颜色切换滞回 ±°C */

#endif /* UI_THEME_H */