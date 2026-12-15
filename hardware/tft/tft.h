/**
 * @file tft.h
 * @brief ST7789 TFT 彩屏驱动（SPI，1.9 寸 170x320，自带 CS/DC/RES）
 *
 * 移植自 模块资料/YK_BY0611/hardware 的中景园电子例程（lcd_init.c + lcd.c），
 * 把 STM32 HAL 的 HAL_SPI_Transmit 换成 ESP-IDF 的 spi_master，
 * 并把例程里"每个像素一次 SPI 传输"的写法改成按行/按块批量传输。
 *
 * 硬件连接（引脚定义见 hardware/pins.h）：
 *   SPI2 总线：MOSI=GPIO11  SCK=GPIO12  MISO=GPIO13（由 spi_init() 初始化）
 *   CS  = GPIO18   片选（低有效），本组件自己管
 *   DC  = GPIO21   数据/命令选择（低=命令，高=数据），本组件自己管
 *   RES = GPIO47   硬件复位（低有效），本组件自己管
 *   BLK = GPIO39（第二版改 PWM 调光，由 backlight 组件控制）
 *
 * 屏参（ST7789，原生 240x320 玻璃，可视区 170x320 居中，故有 35 像素偏移）：
 *   旋转 0/1：170 x 320（竖屏）   X 偏移 35，**默认用旋转 0**
 *   旋转 2/3：320 x 170（横屏）   Y 偏移 35
 *
 * 颜色是 RGB565：高字节先发。可用 TFT_RGB565(r,g,b) 从 24 位色转换。
 */
#ifndef TFT_H
#define TFT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/spi_master.h"

/* ---------------- 屏幕尺寸上限（用于静态缓冲区） ---------------- */
#define TFT_MAX_WIDTH       320
#define TFT_MAX_HEIGHT      320
#define TFT_MIN_FONT_SIZE   12      /* 支持的字号：12/16/24/32，字宽 = 字号/2 */
#define TFT_MAX_FONT_SIZE   32

/* ---------------- 通用调色板（RGB565） ----------------
 * 驱动层的基础色，只给自检画面、临时调试用。
 * 界面主题色（默认界面的全部配色）在 hardware/ui/ui_theme.h，改界面颜色去那里改。
 */
#define TFT_WHITE           0xFFFF      /* 白 */
#define TFT_BLACK           0x0000      /* 黑 */
#define TFT_BLUE            0x001F      /* 蓝 */
#define TFT_BRED            0xF81F      /* 品红（源码沿用的旧名字） */
#define TFT_GRED            0xFFE0      /* 黄（源码沿用的旧名字） */
#define TFT_GBLUE           0x07FF      /* 青（源码沿用的旧名字） */
#define TFT_RED             0xF800      /* 红 */
#define TFT_MAGENTA         0xF81F      /* 品红 */
#define TFT_GREEN           0x07E0      /* 绿 */
#define TFT_CYAN            0x7FFF      /* 青 */
#define TFT_YELLOW          0xFFE0      /* 黄 */
#define TFT_BROWN           0xBC40      /* 棕 */
#define TFT_BRRED           0xFC07      /* 砖红 */
#define TFT_GRAY            0x8430      /* 灰 */
#define TFT_DARKBLUE        0x01CF      /* 深蓝 */
#define TFT_LIGHTBLUE       0x7D7C      /* 浅蓝 */
#define TFT_GRAYBLUE        0x5458      /* 灰蓝 */
#define TFT_LIGHTGREEN      0x841F      /* 浅绿 */
#define TFT_LGRAY           0xC618      /* 浅灰 */
#define TFT_LGRAYBLUE       0xA651      /* 浅灰蓝 */
#define TFT_LBBLUE          0x2B12      /* 淡蓝 */

/** 24 位 RGB 转 16 位 RGB565 */
#define TFT_RGB565(r, g, b) ((((r) >> 3) << 11) | (((g) >> 2) << 5) | ((b) >> 3))

/* ---------------- 初始化 ---------------- */

/**
 * @brief 初始化 TFT：配 CS/DC/RES → 挂 SPI 设备 → 硬复位 → 写 ST7789 初始化序列
 *
 * 结束后自动设成竖屏（旋转 0，170x320）并清屏为黑色。
 * 依赖：SPI 总线必须先初始化（spi_init(SPI2_HOST)）。
 */
esp_err_t tft_init(void);

/**
 * @brief 设置显示方向
 * @param rotation 0=竖屏 170x320，1=竖屏翻转，2=横屏 320x170，3=横屏翻转
 *
 * 会重新写 MADCTL 并清屏（偏移量随方向变化）。
 */
esp_err_t tft_set_rotation(uint8_t rotation);

/** 当前显示宽度（随旋转变化） */
uint16_t tft_width(void);
/** 当前显示高度（随旋转变化） */
uint16_t tft_height(void);

/* ---------------- 帧缓存（可选，PSRAM） ----------------
 *
 * 打开后所有 tft_* 绘制函数不再直接写屏，而是先画进一块 170x320x2 = 106KB
 * 的 PSRAM 帧缓存，由 tft_fb_flush() 一次性把**脏矩形**推到屏上。
 * 这样"清屏 + 重画"在同一块内存里完成，屏上不会出现清完还没画好的空白帧。
 *
 * 用法（UI 已经这么用了）：
 *   tft_init() → tft_fb_init() → 正常画 → 每帧末尾 tft_fb_flush()
 * 分配失败（没有 PSRAM）时自动退回原来的直写模式，行为不变。
 * ---------------- */

/** 分配帧缓存并清成背景色；失败返回错误并保持直写模式 */
esp_err_t tft_fb_init(void);

/** 帧缓存是否可用 */
bool tft_fb_ready(void);

/** 只清缓存（不立刻刷屏），脏区记为全屏 */
void tft_fb_clear(uint16_t color);

/** 把自上次 flush 以来画过的区域推到屏上；没有脏区就什么都不做 */
void tft_fb_flush(void);

/**
 * @brief 重新发送 INVON（0x21）
 *
 * 这块 IPS 面板偶发整屏反色（深蓝底变米白、绿色变粉红）。INVON 是显示级
 * 状态，重复发送是幂等的：已经反显时再发一次不会改变画面。UI 任务可以
 * 隔几秒调一次，把面板意外丢状态后的颜色拉回来。
 */
void tft_inv_on(void);

/**
 * @brief 取帧缓存原始指针（只在 tft_fb_ready()=true 时有意义）
 * @param out_w 输出当前屏宽（可为 NULL）
 * @param out_h 输出当前屏高（可为 NULL）
 * @return 帧缓存指针，像素是 RGB565 大端，逐行从上到下、从左到右排列
 *
 * 典型用途：截屏 / 直接读取屏幕像素做图像处理。
 * 只读！调用者不要改内容。调用前最好 tft_fb_flush() 确保内容已经和屏同步。
 */
const uint16_t *tft_fb_get(uint16_t *out_w, uint16_t *out_h);

/* ---------------- 底层写接口（一般不用直接调） ---------------- */

/** 写 1 字节命令（DC=0，CS 包裹一次传输） */
void tft_write_cmd(uint8_t cmd);
/** 写 1 字节数据（DC=1） */
void tft_write_data(uint8_t data);
/** 写 1 个像素（2 字节，高字节先发） */
void tft_write_color(uint16_t color);
/** 写一段数据缓冲区（DC=1，长度单位字节） */
void tft_write_buffer(const uint8_t *buf, size_t len);

/* ---------------- 图形 ---------------- */

/** 设显存窗口（坐标已含旋转偏移），末尾停在 0x2C 等待像素数据 */
void tft_set_window(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2);

/**
 * @brief 区域填充（坐标左闭右开，和例程 LCD_Fill 一致）
 * @param xsta,ysta 起始坐标
 * @param xend,yend 结束坐标（不含）
 */
void tft_fill(uint16_t xsta, uint16_t ysta, uint16_t xend, uint16_t yend, uint16_t color);

/** 整屏填充 */
void tft_fill_screen(uint16_t color);

/**
 * @brief 直接写 SPI 填充矩形，**完全不碰帧缓存**
 *
 * 用于截屏进度条等"只在屏幕上显示、不希望出现在帧缓存里"的覆盖层。
 * 坐标闭区间。
 */
void tft_fill_direct(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color);

/**
 * @brief 直接写 SPI 把 RGB565 大端 buffer 推到指定矩形区域，**完全不碰帧缓存**
 *
 * 恢复被进度条覆盖的那块原始画面时用：从帧缓存读原始数据，
 * 再用本函数直接 SPI 写回去。buffer 长度必须等于 (x2-x1+1)*(y2-y1+1)*2。
 */
void tft_write_buf_direct(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,
                          const uint16_t *rgb565_be);

/**
 * @brief 直接 SPI 画水平进度条，**完全不碰帧缓存**
 *
 * 用于截屏进度条、临时上传/下载进度等"只在屏上显示、不希望进帧缓存"的覆盖层。
 * 每次画都会先涂 bg_color 背景再画 fg_color 已填充部分（pct=0 就是纯背景）。
 *
 * @param x1,y1,x2,y2 进度条区域坐标（闭区间）
 * @param pct 进度 0~100（>100 钳成 100）
 * @param fg_color 已填充部分颜色（RGB565）
 * @param bg_color 背景颜色（RGB565）
 */
void tft_progress_bar_direct(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,
                              uint16_t pct, uint16_t fg_color, uint16_t bg_color);

/**
 * @brief 从帧缓存恢复被直接 SPI 覆盖的那块区域
 *
 * tft_progress_bar_direct() 画的进度条不进帧缓存，结束后用本函数把原始画面
 * 直接 SPI 写回去，屏幕就和没画过进度条一样。
 *
 * @param x1,y1,x2,y2 要恢复的区域（闭区间，必须和画进度条时用的坐标一致）
 * @param fb          帧缓存指针（tft_fb_get() 返回值）
 */
void tft_progress_bar_restore(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,
                               const uint16_t *fb);

/** 填充矩形（坐标**闭区间**，和 `tft_draw_rect` 一致；`tft_fill` 是左闭右开） */
void tft_fill_rect(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color);

/** 填充实心圆（内部用扫描线，半径 r） */
void tft_fill_circle(uint16_t x0, uint16_t y0, uint8_t r, uint16_t color);

/** 画点 */
void tft_draw_point(uint16_t x, uint16_t y, uint16_t color);
/** 画线（Bresenham） */
void tft_draw_line(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color);
/** 画矩形边框 */
void tft_draw_rect(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color);
/** 画圆（空心，半径 r） */
void tft_draw_circle(uint16_t x0, uint16_t y0, uint8_t r, uint16_t color);

/* ---------------- 文字 ---------------- */

/**
 * @brief 显示一个 ASCII 字符
 * @param x,y   左上角坐标
 * @param ch    字符（0x20~0x7E）
 * @param fc    前景色
 * @param bc    背景色（mode=1 时忽略）
 * @param sizey 字号 12/16/24/32，字宽 = sizey/2
 * @param mode  0=非叠加（填充背景），1=叠加（只画前景，背景透出）
 */
/**
 * @brief 画一个上下颠倒的 ASCII 字符（旋转 180°）
 *
 * 只给蓝牙鼠标页的滚轮图标用：正向 A / 倒着的 A 分别表示 L_UP / L_DOWN。
 * 逐像素画（mode 固定 0，前景+背景都写），字号只支持 12/16/24/32。
 */
void tft_show_char_rot180(uint16_t x, uint16_t y, char ch,
                          uint16_t fc, uint16_t bc, uint8_t sizey);

void tft_show_char(uint16_t x, uint16_t y, char ch,
                   uint16_t fc, uint16_t bc, uint8_t sizey, uint8_t mode);

/** 显示字符串（遇到 '\0' 结束，字宽 = sizey/2） */
void tft_show_string(uint16_t x, uint16_t y, const char *str,
                     uint16_t fc, uint16_t bc, uint8_t sizey, uint8_t mode);

/** 显示整数（len 位，高位 0 用空格代替） */
void tft_show_int(uint16_t x, uint16_t y, uint32_t num, uint8_t len,
                  uint16_t fc, uint16_t bc, uint8_t sizey);

/** 显示两位小数（len 位含 2 位小数） */
void tft_show_float(uint16_t x, uint16_t y, float num, uint8_t len,
                    uint16_t fc, uint16_t bc, uint8_t sizey);

/**
 * @brief 显示 RGB565 图片
 * @param x,y          左上角坐标
 * @param length       水平像素数
 * @param width        垂直像素数
 * @param pic          数据（大端，每像素 2 字节，逐行排列）
 *
 * 图片数组格式：用 Image2Lcd 之类工具导出 16 位 RGB565、高位在前、水平扫描。
 */
void tft_show_picture(uint16_t x, uint16_t y, uint16_t length, uint16_t width,
                      const uint8_t *pic);

#endif /* TFT_H */