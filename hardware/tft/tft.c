/**
 * @file tft.c
 * @brief ST7789 TFT 彩屏驱动实现（SPI2，170x320）
 *
 * 移植说明（对比 模块资料/YK_BY0611/hardware/lcd_init.c + lcd.c）：
 *   - HAL_SPI_Transmit(&hspi1, ...)  → spi_device_polling_transmit(tft_dev, ...)
 *   - 位带式的 GPIO 操作宏          → gpio_set_level()
 *   - HAL_Delay()                   → vTaskDelay()
 *   - LCD_WR_DATA(每像素 2 字节一发) → 按行/按块组包，一次传输几百字节
 *
 * SPI 参数：Mode 0（CPOL=0, CPHA=0），20MHz。
 * FW26 曾把时钟提到 40MHz 并改用 DMA，实测**时好时坏**（偶发整屏反色/
 * 画面错乱），FW28 回滚：时钟降到 20MHz，全部传输走轮询，不再用 DMA。
 * 这里不再追求总线上限，稳定性优先——靠下面 push_color 的大块组包
 * 把驱动调用次数压下来，速度已经够用。
 *
 * CS 用软件控制（spics_io_num = -1），因为 DC 引脚要和片选配合切换命令/数据。
 * 一次连续像素流（填充、画图、字符的一行）期间 CS 保持低电平，减少翻转开销。
 */
#include "tft.h"
#include "tft_font.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pins.h"
#include "spi.h"

static const char *TAG = "TFT";

/** SPI 时钟。ST7789 支持到 40MHz，ESP32-S3 SPI2 DMA 实测稳定 */
#define TFT_SPI_CLOCK_HZ    (40 * 1000 * 1000)

/** 单次 SPI 传输上限（与 SPI_MAX_TRANSFER_SZ 保持一致，4096） */
#define TFT_TX_CHUNK        4096

/** 纯色填充用的发送缓冲。静态数组，不放栈上（4096 字节栈会顶爆任务栈） */
static uint8_t s_fill_buf[TFT_TX_CHUNK] __attribute__((aligned(4)));

/** 上电默认方向：0=竖屏 170x320（比原来的横屏逆时针转 90°） */
#define TFT_DEFAULT_ROTATION 0

/* ---------------- ST7789 寄存器 ---------------- */
#define ST7789_SWRESET      0x01
#define ST7789_SLPOUT       0x11
#define ST7789_NORON        0x13
#define ST7789_INVON        0x21
#define ST7789_DISPON       0x29
#define ST7789_CASET        0x2A
#define ST7789_RASET        0x2B
#define ST7789_RAMWR        0x2C
#define ST7789_MADCTL       0x36
#define ST7789_COLMOD       0x3A

/* MADCTL 位：MY(0x80) MX(0x40) MV(0x20) ML(0x10) RGB(0x08) MH(0x04) */
#define MADCTL_PORTRAIT     0x00
#define MADCTL_PORTRAIT_FLIP 0xC0
#define MADCTL_LANDSCAPE    0x70
#define MADCTL_LANDSCAPE_FLIP 0xA0

/** 四种方向对应的几何参数（原生 240x320 玻璃，可视 170x320 居中） */
static const struct {
    uint8_t  madctl;
    uint16_t width;
    uint16_t height;
    int16_t  x_offset;
    int16_t  y_offset;
} s_geometry[4] = {
    { MADCTL_PORTRAIT,       170, 320, 35,  0 },   /* 0 竖屏 */
    { MADCTL_PORTRAIT_FLIP,  170, 320, 35,  0 },   /* 1 竖屏翻转 */
    { MADCTL_LANDSCAPE,      320, 170,  0, 35 },   /* 2 横屏（默认） */
    { MADCTL_LANDSCAPE_FLIP, 320, 170,  0, 35 },   /* 3 横屏翻转 */
};

/** SPI 设备句柄 */
static spi_device_handle_t s_dev = NULL;

/** 当前几何状态（默认竖屏，MADCTL 0x00） */
static uint8_t  s_rotation = 0;
static uint16_t s_width    = 170;
static uint16_t s_height   = 320;
static int16_t  s_x_offset = 35;
static int16_t  s_y_offset = 0;

/* ================================================================
 *  帧缓存
 *
 *  一块 RGB565 全屏缓存（170x320 = 106KB），放在 PSRAM。
 *  绘制函数全部先写到这里，tft_fb_flush() 再把脏矩形整块推给面板。
 *  没开缓存（或 PSRAM 分配失败）时所有分支都走原来的直写 SPI 路径。
 *
 *  模拟 ST7789 的写指针：tft_set_window() 设窗口并把指针归位，之后每次
 *  写像素指针右移，越过右边界回到下一行行首，越过底边回到窗口左上角
 *  （和面板 RAMWR 的自动换行行为一致，所以字符/图片的现有画法不用改）。
 * ================================================================ */
static uint16_t *s_fb = NULL;
static bool      s_fb_on = false;

static uint16_t  s_fb_win_x1, s_fb_win_y1, s_fb_win_x2, s_fb_win_y2;
static uint16_t  s_fb_cx, s_fb_cy;

/* 脏矩形，闭区间；x1 > x2 表示没有脏区 */
static int s_dirty_x1 = 0;
static int s_dirty_y1 = 0;
static int s_dirty_x2 = -1;
static int s_dirty_y2 = -1;

static void dirty_reset(void)
{
    s_dirty_x1 =  s_width;
    s_dirty_y1 =  s_height;
    s_dirty_x2 = -1;
    s_dirty_y2 = -1;
}

static inline void dirty_mark(int x1, int y1, int x2, int y2)
{
    if (x1 < 0) x1 = 0;
    if (y1 < 0) y1 = 0;
    if (x2 >= s_width)  x2 = s_width - 1;
    if (y2 >= s_height) y2 = s_height - 1;
    if (x1 > x2 || y1 > y2) return;
    if (x1 < s_dirty_x1) s_dirty_x1 = x1;
    if (y1 < s_dirty_y1) s_dirty_y1 = y1;
    if (x2 > s_dirty_x2) s_dirty_x2 = x2;
    if (y2 > s_dirty_y2) s_dirty_y2 = y2;
}

/* ================================================================
 *  底层：引脚电平 / SPI 传输
 * ================================================================ */

static inline void cs_low(void)  { gpio_set_level(TFT_CS_GPIO, 0); }
static inline void cs_high(void) { gpio_set_level(TFT_CS_GPIO, 1); }
static inline void dc_cmd(void)  { gpio_set_level(TFT_DC_GPIO, 0); }
static inline void dc_data(void) { gpio_set_level(TFT_DC_GPIO, 1); }

/**
 * @brief 原始传输，调用者自己管 CS/DC
 *
 * DMA 同步发送（spi_device_transmit）。queue_size=1 时行为等同同步，
 * 但数据通道走 DMA，CPU 不用自旋等 SPI 寄存器。
 */
static void tft_send(const uint8_t *buf, size_t len)
{
    while (len > 0) {
        size_t n = len > TFT_TX_CHUNK ? TFT_TX_CHUNK : len;
        spi_transaction_t t = {
            .length    = n * 8,     /* length 单位是 bit */
            .tx_buffer = buf,
            /* 帧缓存（以及图标缓存）都在 PSRAM 里。不给这个标志的话，
             * SPI 驱动会认为 buffer 不可 DMA，于是每次事务都从**内部 RAM**
             * 临时 malloc 一块中转缓冲（spi_master 的 setup_dma_priv_buffer）。
             * 内部 RAM 本来就只剩二十几 KB，被 WiFi/BLE 压得很紧，
             * 频繁刷屏就会偶发分配失败：
             *     E spi_master: setup_dma_priv_buffer: Failed to allocate priv RX buffer
             * 然后 nrf24 的下一次 SPI 传输拿到空描述符 → LoadProhibited panic。
             * 加上 SPI_TRANS_DMA_USE_PSRAM 后，驱动直接从 PSRAM 走 DMA，不占内部 RAM。
             * 注意 tft_send 也会传栈上的小 buffer（1~4 字节命令），
             * 这时标志无害：驱动只在 esp_ptr_external_ram() 为真时才看它。 */
            .flags     = SPI_TRANS_DMA_USE_PSRAM,
        };
        spi_device_transmit(s_dev, &t);
        buf += n;
        len -= n;
    }
}

void tft_write_cmd(uint8_t cmd)
{
    dc_cmd();
    cs_low();
    tft_send(&cmd, 1);
    cs_high();
    dc_data();                  /* 恢复数据模式，和例程一致 */
}

void tft_write_data(uint8_t data)
{
    dc_data();
    cs_low();
    tft_send(&data, 1);
    cs_high();
}

/* 下面三个是"直写面板"的原始实现，帧缓存打开后由上层 tft_* 包装函数
 * 改走缓存；flush 时也要用它们把缓存内容推回面板，所以保留独立名字。 */

static void panel_write_color(uint16_t color)
{
    uint8_t buf[2] = { (uint8_t)(color >> 8), (uint8_t)(color & 0xFF) };
    dc_data();
    cs_low();
    tft_send(buf, 2);
    cs_high();
}

static void panel_write_buffer(const uint8_t *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }
    dc_data();
    cs_low();
    tft_send(buf, len);
    cs_high();
}

/* ================================================================
 *  初始化
 * ================================================================ */

/** ST7789 上电初始化序列（来自例程 LCD_Init） */
static void st7789_init_sequence(void)
{
    tft_write_cmd(ST7789_SLPOUT);       /* 退出睡眠 */
    vTaskDelay(pdMS_TO_TICKS(120));

    /* 0x36 MADCTL 由 tft_set_rotation() 统一写 */

    tft_write_cmd(ST7789_COLMOD);       /* 接口像素格式：16bit RGB565 */
    tft_write_data(0x05);

    tft_write_cmd(0xB2);                /* Porch setting */
    tft_write_data(0x0C); tft_write_data(0x0C); tft_write_data(0x00);
    tft_write_data(0x33); tft_write_data(0x33);

    tft_write_cmd(0xB7); tft_write_data(0x35);      /* Gate control */
    tft_write_cmd(0xBB); tft_write_data(0x1A);      /* VCOM */
    tft_write_cmd(0xC0); tft_write_data(0x2C);      /* LCM control */
    tft_write_cmd(0xC2); tft_write_data(0x01);      /* VDV/VRH enable */
    tft_write_cmd(0xC3); tft_write_data(0x0B);      /* VRH */
    tft_write_cmd(0xC4); tft_write_data(0x20);      /* VDV */
    tft_write_cmd(0xC6); tft_write_data(0x0F);      /* 60Hz 帧率 */
    tft_write_cmd(0xD0); tft_write_data(0xA4); tft_write_data(0xA1);  /* Power control */

    tft_write_cmd(ST7789_INVON);        /* 反显（这块屏 IPS 需要） */

    /* 正极性 Gamma */
    tft_write_cmd(0xE0);
    {
        static const uint8_t gamma_pos[14] = {
            0xF0, 0x00, 0x04, 0x04, 0x04, 0x05, 0x29,
            0x33, 0x3E, 0x38, 0x12, 0x12, 0x28, 0x30,
        };
        for (size_t i = 0; i < sizeof(gamma_pos); i++) {
            tft_write_data(gamma_pos[i]);
        }
    }

    /* 负极性 Gamma */
    tft_write_cmd(0xE1);
    {
        static const uint8_t gamma_neg[14] = {
            0xF0, 0x07, 0x0A, 0x0D, 0x0B, 0x07, 0x28,
            0x33, 0x3E, 0x36, 0x14, 0x14, 0x29, 0x32,
        };
        for (size_t i = 0; i < sizeof(gamma_neg); i++) {
            tft_write_data(gamma_neg[i]);
        }
    }

    tft_write_cmd(ST7789_DISPON);       /* 开显示 */
}

esp_err_t tft_init(void)
{
    /* ---- 1. CS/DC/RES 三个 GPIO 归本组件管 ---- */
    gpio_config_t io_conf = {
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
        .pin_bit_mask = (1ULL << TFT_CS_GPIO) |
                        (1ULL << TFT_DC_GPIO) |
                        (1ULL << TFT_RES_GPIO),
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io_conf), TAG, "gpio config failed");

    /* CS=1 不选中，DC=1 数据模式，RES=1 不复位 */
    cs_high();
    dc_data();
    gpio_set_level(TFT_RES_GPIO, 1);

    /* ---- 2. 挂 SPI 设备（CS 由软件控制，所以 spics_io_num = -1） ---- */
    if (s_dev == NULL) {
        spi_device_interface_config_t dev_cfg = {
            .clock_speed_hz = TFT_SPI_CLOCK_HZ,
            .mode           = 0,        /* CPOL=0, CPHA=0 */
            .spics_io_num   = -1,
            .queue_size     = 1,        /* 只用 polling 模式 */
        };
        ESP_RETURN_ON_ERROR(
            spi_bus_add_device(SPI_BUS_HOST, &dev_cfg, &s_dev),
            TAG, "spi device add failed");
    }

    /* ---- 3. 硬复位：RES 拉低 30ms 再拉高，等 100ms 稳定 ---- */
    gpio_set_level(TFT_RES_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(30));
    gpio_set_level(TFT_RES_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(100));

    /* ---- 4. 写初始化序列 ---- */
    tft_write_cmd(ST7789_SWRESET);
    vTaskDelay(pdMS_TO_TICKS(120));
    st7789_init_sequence();

    /* ---- 5. 默认竖屏（170x320，相对横屏逆时针转 90°）并清屏 ---- */
    ESP_RETURN_ON_ERROR(tft_set_rotation(TFT_DEFAULT_ROTATION), TAG, "set rotation failed");

    /* ---- 6. 反显再补一条 ----
     * 这块 IPS 屏必须 INVON 才是正色。初始化序列里已经发过一次；FW26
     * （40MHz + DMA）时出现过偶发的**整屏反色**（深蓝底 #080A18 变米白、
     * 亮绿 #00DC78 变粉红），说明那条命令有可能被面板漏掉。FW28 已经
     * 把总线退回 20MHz + 轮询，这条补发保留，当作廉价的保险：
     * 反显是显示级状态，补发之后连 GRAM 里已有的画面也会一起翻正。 */
    vTaskDelay(pdMS_TO_TICKS(10));
    tft_write_cmd(ST7789_INVON);
    ESP_LOGI(TAG, "首帧之后重新打开反色（INVON）");

    ESP_LOGI(TAG, "屏幕初始化完成（片选=%d 数据=%d 复位=%d，%ux%u，%dMHz）",
             TFT_CS_GPIO, TFT_DC_GPIO, TFT_RES_GPIO,
             s_width, s_height, TFT_SPI_CLOCK_HZ / 1000000);
    return ESP_OK;
}

void tft_inv_on(void)
{
    if (s_dev == NULL) {
        return;
    }
    tft_write_cmd(ST7789_INVON);
}

esp_err_t tft_set_rotation(uint8_t rotation)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (rotation > 3) {
        return ESP_ERR_INVALID_ARG;
    }

    s_rotation = rotation;
    s_width    = s_geometry[rotation].width;
    s_height   = s_geometry[rotation].height;
    s_x_offset = s_geometry[rotation].x_offset;
    s_y_offset = s_geometry[rotation].y_offset;

    tft_write_cmd(ST7789_MADCTL);
    tft_write_data(s_geometry[rotation].madctl);

    tft_fill_screen(TFT_BLACK);
    return ESP_OK;
}

uint16_t tft_width(void)
{
    return s_width;
}

uint16_t tft_height(void)
{
    return s_height;
}

/* ================================================================
 *  显存窗口 / 像素流
 * ================================================================ */

static void panel_set_window(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
    uint16_t xs = (uint16_t)(x1 + s_x_offset);
    uint16_t xe = (uint16_t)(x2 + s_x_offset);
    uint16_t ys = (uint16_t)(y1 + s_y_offset);
    uint16_t ye = (uint16_t)(y2 + s_y_offset);

    tft_write_cmd(ST7789_CASET);
    tft_write_data((uint8_t)(xs >> 8)); tft_write_data((uint8_t)(xs & 0xFF));
    tft_write_data((uint8_t)(xe >> 8)); tft_write_data((uint8_t)(xe & 0xFF));

    tft_write_cmd(ST7789_RASET);
    tft_write_data((uint8_t)(ys >> 8)); tft_write_data((uint8_t)(ys & 0xFF));
    tft_write_data((uint8_t)(ye >> 8)); tft_write_data((uint8_t)(ye & 0xFF));

    tft_write_cmd(ST7789_RAMWR);
}

/**
 * @brief 连续 push 同样的颜色 count 次（窗口由调用者先设好）
 *
 * CS 整个过程保持低电平。缓冲是整个 TFT_TX_CHUNK（4096 字节 = 2048 像素），
 * 一屏 170x320 只要 27 次传输；原来每次只发 64 像素（128 字节），刷一屏
 * 要 850 次驱动调用，每调用的锁/寄存器配置开销加起来就很可观了。
 * 注意：这里保留大块组包，但传输本身是轮询（不用 DMA）——见 tft_send。
 */
static void panel_push_color(uint16_t color, uint32_t count)
{
    if (s_dev == NULL) {
        return;
    }
    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)(color & 0xFF);
    for (size_t i = 0; i < sizeof(s_fill_buf); i += 2) {
        s_fill_buf[i]     = hi;
        s_fill_buf[i + 1] = lo;
    }

    dc_data();
    cs_low();
    uint32_t left = count * 2;                  /* 还要发多少字节 */
    while (left > 0) {
        size_t n = left > sizeof(s_fill_buf) ? sizeof(s_fill_buf) : (size_t)left;
        spi_transaction_t t = {
            .length    = n * 8,
            .tx_buffer = s_fill_buf,
        };
        spi_device_transmit(s_dev, &t);
        left -= (uint32_t)n;
    }
    cs_high();
}

/* ================================================================
 *  帧缓存：写指针 + 绘制入口
 * ================================================================ */

/** 缓存写指针右移一格（越过窗口右边界换到下一行，越过底边回到左上角） */
static inline void fb_advance(void)
{
    if (++s_fb_cx > s_fb_win_x2) {
        s_fb_cx = s_fb_win_x1;
        if (++s_fb_cy > s_fb_win_y2) {
            s_fb_cy = s_fb_win_y1;
        }
    }
}

/** 往缓存的写指针处放一个像素 */
static inline void fb_put(uint16_t color)
{
    if (s_fb_cx < s_width && s_fb_cy < s_height) {
        s_fb[(uint32_t)s_fb_cy * s_width + s_fb_cx] = color;
        dirty_mark(s_fb_cx, s_fb_cy, s_fb_cx, s_fb_cy);
    }
    fb_advance();
}

/** 连续 count 个同色像素 */
static void fb_fill_color(uint16_t color, uint32_t count)
{
    while (count--) {
        fb_put(color);
    }
}

/** 连续的字节流（大端 RGB565）写进缓存 */
static void fb_write_bytes(const uint8_t *buf, size_t len)
{
    for (size_t i = 0; i + 1 < len; i += 2) {
        fb_put((uint16_t)(((uint16_t)buf[i] << 8) | buf[i + 1]));
    }
}

/** 缓存里填一块矩形（闭区间），顺带标脏 */
static void fb_fill_rect(int x1, int y1, int x2, int y2, uint16_t color)
{
    if (x1 < 0) x1 = 0;
    if (y1 < 0) y1 = 0;
    if (x2 >= s_width)  x2 = s_width - 1;
    if (y2 >= s_height) y2 = s_height - 1;
    if (x1 > x2 || y1 > y2) return;

    for (int y = y1; y <= y2; y++) {
        uint16_t *row = &s_fb[(uint32_t)y * s_width + x1];
        for (int x = x1; x <= x2; x++) {
            *row++ = color;
        }
    }
    dirty_mark(x1, y1, x2, y2);
}

/* ---------------- 对外绘制入口（按模式分流） ---------------- */

void tft_set_window(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
    if (s_fb_on) {
        s_fb_win_x1 = s_fb_cx = x1;
        s_fb_win_y1 = s_fb_cy = y1;
        s_fb_win_x2 = x2;
        s_fb_win_y2 = y2;
        return;
    }
    panel_set_window(x1, y1, x2, y2);
}

void tft_write_color(uint16_t color)
{
    if (s_fb_on) {
        fb_put(color);
        return;
    }
    panel_write_color(color);
}

void tft_write_buffer(const uint8_t *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }
    if (s_fb_on) {
        fb_write_bytes(buf, len);
        return;
    }
    panel_write_buffer(buf, len);
}

/** 连续 push 同样的颜色（窗口由调用者先设好） */
static void push_color(uint16_t color, uint32_t count)
{
    if (s_fb_on) {
        fb_fill_color(color, count);
        return;
    }
    panel_push_color(color, count);
}

/* ================================================================
 *  帧缓存对外接口
 * ================================================================ */

esp_err_t tft_fb_init(void)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_fb_on) {
        return ESP_OK;
    }

    size_t bytes = (size_t)s_width * s_height * sizeof(uint16_t);
    /* 先用 PSRAM：106KB 不可能从内部 RAM 里拿得出来 */
    s_fb = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_fb == NULL) {
        ESP_LOGW(TAG, "PSRAM 申请不到显存（%u 字节），改成直接刷屏", (unsigned)bytes);
        return ESP_ERR_NO_MEM;
    }
    if (((uintptr_t)s_fb & 3) != 0) {
        /* heap_caps_malloc 至少 4 字节对齐，这里只是保险 */
        heap_caps_free(s_fb);
        s_fb = NULL;
        return ESP_ERR_NOT_SUPPORTED;
    }

    s_fb_on = true;
    tft_fb_clear(TFT_BLACK);
    ESP_LOGI(TAG, "显存已启用：%ux%u，%u KB，放在 PSRAM 里", s_width, s_height,
             (unsigned)(bytes / 1024));
    return ESP_OK;
}

bool tft_fb_ready(void)
{
    return s_fb_on;
}

const uint16_t *tft_fb_get(uint16_t *out_w, uint16_t *out_h)
{
    if (out_w) *out_w = s_width;
    if (out_h) *out_h = s_height;
    return s_fb;
}

void tft_fb_clear(uint16_t color)
{
    if (!s_fb_on) {
        tft_fill_screen(color);
        return;
    }
    fb_fill_rect(0, 0, (int)s_width - 1, (int)s_height - 1, color);
}

void tft_fb_flush(void)
{
    if (!s_fb_on || s_dev == NULL) {
        return;
    }
    if (s_dirty_x2 < s_dirty_x1 || s_dirty_y2 < s_dirty_y1) {
        return;                                     /* 没有脏区 */
    }

    int x1 = s_dirty_x1, y1 = s_dirty_y1;
    int x2 = s_dirty_x2, y2 = s_dirty_y2;
    dirty_reset();

    /* 快路径：脏区横向占满整屏时，缓存里这块是连续的，可以一次设窗口
     * 按 4096 字节分块发完（切页就是这种情况，27 次传输搞定整屏；
     * 按行发要 320 次窗口设置）。 */
    if (x1 == 0 && x2 == (int)s_width - 1) {
        panel_set_window(0, (uint16_t)y1, (uint16_t)x2, (uint16_t)y2);
        const uint16_t *src = &s_fb[(uint32_t)y1 * s_width];
        size_t total = (size_t)(y2 - y1 + 1) * s_width * 2;
        while (total > 0) {
            size_t n = total > sizeof(s_fill_buf) ? sizeof(s_fill_buf) : total;
            for (size_t i = 0; i < n; i += 2) {
                uint16_t c = src[i / 2];
                s_fill_buf[i]     = (uint8_t)(c >> 8);
                s_fill_buf[i + 1] = (uint8_t)(c & 0xFF);
            }
            panel_write_buffer(s_fill_buf, n);
            src   += n / 2;
            total -= n;
        }
        return;
    }

    /* 一行一行推：缓存里一行只有其中一段是脏的，整行发会多发很多
     * 无用数据；改成"命中行的脏段"后每次只发真正变过的像素。
     * 一行最多 170*2 = 340 字节，正好塞进 s_fill_buf 一次发完。 */
    for (int y = y1; y <= y2; y++) {
        const uint16_t *src = &s_fb[(uint32_t)y * s_width + x1];
        size_t n = (size_t)(x2 - x1 + 1) * 2;
        for (size_t i = 0; i < n; i += 2) {
            uint16_t c = src[i / 2];
            s_fill_buf[i]     = (uint8_t)(c >> 8);
            s_fill_buf[i + 1] = (uint8_t)(c & 0xFF);
        }
        panel_set_window((uint16_t)x1, (uint16_t)y, (uint16_t)x2, (uint16_t)y);
        panel_write_buffer(s_fill_buf, n);
    }
}

void tft_fill(uint16_t xsta, uint16_t ysta, uint16_t xend, uint16_t yend, uint16_t color)
{
    if (s_dev == NULL) {
        return;
    }
    if (s_fb_on) {
        /* 闭区间内部用 xend-1；这里入参是左闭右开，转成闭区间交给 fb */
        if (xend <= xsta || yend <= ysta) {
            return;
        }
        fb_fill_rect(xsta, ysta, (int)xend - 1, (int)yend - 1, color);
        return;
    }
    /* 裁剪到屏幕范围（例程没有裁剪，越界会写飞） */
    if (xsta >= s_width || ysta >= s_height) {
        return;
    }
    if (xend > s_width)  xend = s_width;
    if (yend > s_height) yend = s_height;
    if (xend <= xsta || yend <= ysta) {
        return;
    }

    tft_set_window(xsta, ysta, (uint16_t)(xend - 1), (uint16_t)(yend - 1));
    push_color(color, (uint32_t)(xend - xsta) * (yend - ysta));
}

void tft_fill_screen(uint16_t color)
{
    tft_fill(0, 0, s_width, s_height, color);
}

void tft_fill_direct(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color)
{
    if (s_dev == NULL) return;
    if (x1 >= s_width || y1 >= s_height) return;
    if (x2 >= s_width)  x2 = (uint16_t)(s_width - 1);
    if (y2 >= s_height) y2 = (uint16_t)(s_height - 1);
    if (x2 < x1 || y2 < y1) return;
    panel_set_window(x1, y1, x2, y2);
    panel_push_color(color, (uint32_t)(x2 - x1 + 1) * (y2 - y1 + 1));
}

void tft_write_buf_direct(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,
                          const uint16_t *rgb565_be)
{
    if (s_dev == NULL || rgb565_be == NULL) return;
    if (x1 >= s_width || y1 >= s_height) return;
    if (x2 >= s_width)  x2 = (uint16_t)(s_width - 1);
    if (y2 >= s_height) y2 = (uint16_t)(s_height - 1);
    if (x2 < x1 || y2 < y1) return;
    panel_set_window(x1, y1, x2, y2);
    uint32_t total = (uint32_t)(x2 - x1 + 1) * (y2 - y1 + 1) * 2;
    const uint8_t *src = (const uint8_t *)rgb565_be;
    panel_write_buffer(src, total);
}

void tft_progress_bar_direct(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,
                              uint16_t pct, uint16_t fg_color, uint16_t bg_color)
{
    if (pct > 100) pct = 100;
    tft_fill_direct(x1, y1, x2, y2, bg_color);
    if (pct == 0) return;
    uint16_t w = (uint16_t)(x2 - x1 + 1);
    uint16_t filled = (uint16_t)((uint32_t)w * pct / 100);
    if (filled == 0) filled = 1;
    if (filled > w) filled = w;
    tft_fill_direct(x1, y1, (uint16_t)(x1 + filled - 1), y2, fg_color);
}

void tft_progress_bar_restore(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2,
                               const uint16_t *fb)
{
    if (!fb || !tft_fb_ready()) return;
    uint16_t w = (uint16_t)(x2 - x1 + 1);
    uint16_t h = (uint16_t)(y2 - y1 + 1);
    uint32_t total_pixels = (uint32_t)w * h;
    uint8_t swap_buf[(uint32_t)total_pixels * 2];
    const uint16_t *row_start = fb + (uint32_t)y1 * tft_width() + x1;
    for (uint16_t row = 0; row < h; row++) {
        const uint16_t *src = row_start + (uint32_t)row * tft_width();
        uint8_t *dst = swap_buf + (uint32_t)row * w * 2;
        for (uint16_t col = 0; col < w; col++) {
            uint16_t c = src[col];
            dst[col * 2]     = (uint8_t)(c >> 8);
            dst[col * 2 + 1] = (uint8_t)(c & 0xFF);
        }
    }
    panel_set_window(x1, y1, x2, y2);
    panel_write_buffer(swap_buf, total_pixels * 2);
}

void tft_fill_rect(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color)
{
    /* 闭区间 → 左闭右开 */
    tft_fill(x1, y1, (uint16_t)(x2 + 1), (uint16_t)(y2 + 1), color);
}

void tft_fill_circle(uint16_t x0, uint16_t y0, uint8_t r, uint16_t color)
{
    if (s_dev == NULL) {
        return;
    }
    int rr = (int)r * (int)r;

    /* 逐行扫描：每行半宽 dx = floor(sqrt(r^2 - dy^2))，用整数开方避免 float */
    for (int dy = -(int)r; dy <= (int)r; dy++) {
        int rem = rr - dy * dy;
        int dx  = 0;
        while ((dx + 1) * (dx + 1) <= rem) {
            dx++;
        }

        int cy = (int)y0 + dy;
        int xa = (int)x0 - dx;
        int xb = (int)x0 + dx;
        if (cy < 0 || cy >= s_height || xb < 0 || xa >= s_width) {
            continue;
        }
        if (xa < 0) xa = 0;
        if (xb >= s_width) xb = s_width - 1;

        tft_fill((uint16_t)xa, (uint16_t)cy, (uint16_t)(xb + 1), (uint16_t)(cy + 1), color);
    }
}

void tft_draw_point(uint16_t x, uint16_t y, uint16_t color)
{
    if (s_dev == NULL || x >= s_width || y >= s_height) {
        return;
    }
    tft_set_window(x, y, x, y);
    tft_write_color(color);
}

void tft_draw_line(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color)
{
    int delta_x = (int)x2 - (int)x1;
    int delta_y = (int)y2 - (int)y1;
    int incx = (delta_x > 0) ? 1 : ((delta_x == 0) ? 0 : -1);
    int incy = (delta_y > 0) ? 1 : ((delta_y == 0) ? 0 : -1);
    int xerr  = 0;
    int yerr  = 0;
    int x     = x1;
    int y     = y1;

    if (delta_x < 0) delta_x = -delta_x;
    if (delta_y < 0) delta_y = -delta_y;

    int distance = (delta_x > delta_y) ? delta_x : delta_y;

    for (int t = 0; t < distance + 1; t++) {
        tft_draw_point((uint16_t)x, (uint16_t)y, color);
        xerr += delta_x;
        yerr += delta_y;
        if (xerr > distance) {
            xerr -= distance;
            x += incx;
        }
        if (yerr > distance) {
            yerr -= distance;
            y += incy;
        }
    }
}

void tft_draw_rect(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t color)
{
    tft_draw_line(x1, y1, x2, y1, color);
    tft_draw_line(x1, y1, x1, y2, color);
    tft_draw_line(x1, y2, x2, y2, color);
    tft_draw_line(x2, y1, x2, y2, color);
}

void tft_draw_circle(uint16_t x0, uint16_t y0, uint8_t r, uint16_t color)
{
    int a = 0;
    int b = r;

    while (a <= b) {
        tft_draw_point(x0 - b, y0 - a, color);
        tft_draw_point(x0 + b, y0 - a, color);
        tft_draw_point(x0 - a, y0 + b, color);
        tft_draw_point(x0 - a, y0 - b, color);
        tft_draw_point(x0 + b, y0 + a, color);
        tft_draw_point(x0 + a, y0 - b, color);
        tft_draw_point(x0 + a, y0 + b, color);
        tft_draw_point(x0 - b, y0 + a, color);
        a++;
        if ((a * a + b * b) > (r * r)) {
            b--;
        }
    }
}

/* ================================================================
 *  文字
 * ================================================================ */

/** 按字号取字库指针 + 每字符字节数 + 每行字节数 */
static const unsigned char *font_lookup(char ch,
                                        uint8_t sizey,
                                        uint16_t *glyph_bytes,
                                        uint8_t *bytes_per_row)
{
    if (ch < ' ' || ch > '~') {
        ch = ' ';
    }
    uint8_t idx = (uint8_t)(ch - ' ');

    switch (sizey) {
    case 12:
        *glyph_bytes  = sizeof(ascii_1206[0]);
        *bytes_per_row = 1;                     /* 字宽 6，1 字节/行 */
        return ascii_1206[idx];
    case 16:
        *glyph_bytes  = sizeof(ascii_1608[0]);
        *bytes_per_row = 1;                     /* 字宽 8 */
        return ascii_1608[idx];
    case 24:
        *glyph_bytes  = sizeof(ascii_2412[0]);
        *bytes_per_row = 2;                     /* 字宽 12 */
        return ascii_2412[idx];
    case 32:
        *glyph_bytes  = sizeof(ascii_3216[0]);
        *bytes_per_row = 2;                     /* 字宽 16 */
        return ascii_3216[idx];
    default:
        return NULL;
    }
}

void tft_show_char(uint16_t x, uint16_t y, char ch,
                   uint16_t fc, uint16_t bc, uint8_t sizey, uint8_t mode)
{
    uint16_t glyph_bytes;
    uint8_t  bytes_per_row;
    const unsigned char *glyph = font_lookup(ch, sizey, &glyph_bytes, &bytes_per_row);
    if (glyph == NULL || s_dev == NULL) {
        return;
    }

    uint8_t sizex = (uint8_t)(sizey / 2);
    uint8_t rowbuf[2 * TFT_MAX_FONT_SIZE / 2];     /* 最宽 16 像素 = 32 字节 */

    /* 逐行渲染：字库每个字节是同一行里连续的 8 个像素（低位在左） */
    for (uint8_t row = 0; row < sizey; row++) {
        if (y + row >= s_height) {
            break;
        }

        const unsigned char *line = glyph + (uint16_t)row * bytes_per_row;

        if (mode == 0) {
            /* 非叠加：整行一次性推出去，前景/背景都写 */
            for (uint8_t col = 0; col < sizex; col++) {
                uint8_t byte = line[col / 8];
                uint16_t color = (byte & (1u << (col % 8))) ? fc : bc;
                rowbuf[col * 2]     = (uint8_t)(color >> 8);
                rowbuf[col * 2 + 1] = (uint8_t)(color & 0xFF);
            }
            if (x + sizex > s_width) {
                continue;
            }
            tft_set_window(x, (uint16_t)(y + row),
                           (uint16_t)(x + sizex - 1), (uint16_t)(y + row));
            tft_write_buffer(rowbuf, (size_t)sizex * 2);
        } else {
            /* 叠加：只把连续点亮的片段推出去，背景不动 */
            uint8_t col = 0;
            while (col < sizex) {
                uint8_t byte = line[col / 8];
                if ((byte & (1u << (col % 8))) == 0) {
                    col++;
                    continue;
                }
                uint8_t start = col;
                while (col < sizex && (line[col / 8] & (1u << (col % 8)))) {
                    col++;
                }
                if (x + col > s_width) {
                    break;
                }
                tft_set_window((uint16_t)(x + start), (uint16_t)(y + row),
                               (uint16_t)(x + col - 1), (uint16_t)(y + row));
                push_color(fc, (uint32_t)(col - start));
            }
        }
    }
}

void tft_show_char_rot180(uint16_t x, uint16_t y, char ch,
                          uint16_t fc, uint16_t bc, uint8_t sizey)
{
    uint16_t glyph_bytes;
    uint8_t  bytes_per_row;
    const unsigned char *glyph = font_lookup(ch, sizey, &glyph_bytes, &bytes_per_row);
    if (glyph == NULL || s_dev == NULL) {
        return;
    }

    uint8_t sizex = (uint8_t)(sizey / 2);

    for (uint8_t row = 0; row < sizey; row++) {
        uint16_t py = (uint16_t)(y + (sizey - 1 - row));
        if (py >= s_height) {
            continue;
        }
        const unsigned char *line = glyph + (uint16_t)row * bytes_per_row;
        for (uint8_t col = 0; col < sizex; col++) {
            uint16_t px = (uint16_t)(x + (sizex - 1 - col));
            if (px >= s_width) {
                continue;
            }
            uint8_t byte = line[col / 8];
            uint16_t color = (byte & (1u << (col % 8))) ? fc : bc;
            tft_draw_point(px, py, color);
        }
    }
}

void tft_show_string(uint16_t x, uint16_t y, const char *str,
                     uint16_t fc, uint16_t bc, uint8_t sizey, uint8_t mode)
{
    if (str == NULL) {
        return;
    }
    while (*str != '\0') {
        tft_show_char(x, y, *str, fc, bc, sizey, mode);
        x = (uint16_t)(x + sizey / 2);
        str++;
    }
}

/** m 的 n 次方 */
static uint32_t mypow(uint8_t m, uint8_t n)
{
    uint32_t result = 1;
    while (n--) {
        result *= m;
    }
    return result;
}

void tft_show_int(uint16_t x, uint16_t y, uint32_t num, uint8_t len,
                  uint16_t fc, uint16_t bc, uint8_t sizey)
{
    uint8_t enshow = 0;
    uint8_t sizex  = (uint8_t)(sizey / 2);

    for (uint8_t t = 0; t < len; t++) {
        uint8_t temp = (uint8_t)((num / mypow(10, (uint8_t)(len - t - 1))) % 10);
        if (enshow == 0 && t < (len - 1)) {
            if (temp == 0) {
                tft_show_char((uint16_t)(x + t * sizex), y, ' ', fc, bc, sizey, 0);
                continue;
            }
            enshow = 1;
        }
        tft_show_char((uint16_t)(x + t * sizex), y, (char)(temp + '0'), fc, bc, sizey, 0);
    }
}

void tft_show_float(uint16_t x, uint16_t y, float num, uint8_t len,
                    uint16_t fc, uint16_t bc, uint8_t sizey)
{
    uint8_t  sizex = (uint8_t)(sizey / 2);
    uint32_t num1  = (uint32_t)(num * 100);

    for (uint8_t t = 0; t < len; t++) {
        uint8_t temp = (uint8_t)((num1 / mypow(10, (uint8_t)(len - t - 1))) % 10);
        if (t == (uint8_t)(len - 2)) {
            tft_show_char((uint16_t)(x + (uint16_t)(len - 2) * sizex), y, '.',
                          fc, bc, sizey, 0);
            t++;
            len += 1;
        }
        tft_show_char((uint16_t)(x + t * sizex), y, (char)(temp + '0'), fc, bc, sizey, 0);
    }
}

void tft_show_picture(uint16_t x, uint16_t y, uint16_t length, uint16_t width,
                      const uint8_t *pic)
{
    if (pic == NULL || s_dev == NULL) {
        return;
    }
    if (x >= s_width || y >= s_height) {
        return;
    }
    if (x + length > s_width)  length = (uint16_t)(s_width - x);
    if (y + width > s_height)  width  = (uint16_t)(s_height - y);

    tft_set_window(x, y, (uint16_t)(x + length - 1), (uint16_t)(y + width - 1));

    /* 整幅图一次推完（内部分块），比例程逐像素快两个数量级 */
    tft_write_buffer(pic, (size_t)length * width * 2);
}