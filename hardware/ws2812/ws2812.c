#include "ws2812.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "pins.h"
#include <stdlib.h>
#include <string.h>

static const char *TAG = "WS2812";

#define WS2812_CLK_HZ       80 * 1000 * 1000
#define TICK_NS(ns)         ((uint32_t)((ns) * (WS2812_CLK_HZ / 1000000000.0)))

#define BIT1_HIGH_TICKS     TICK_NS(550)
#define BIT1_LOW_TICKS      TICK_NS(550)
#define BIT0_HIGH_TICKS     TICK_NS(400)
#define BIT0_LOW_TICKS      TICK_NS(850)
#define RESET_LOW_TICKS     TICK_NS(60000)

typedef struct {
    rmt_channel_handle_t tx_chan;
    rmt_encoder_handle_t  copy_enc;
    ws2812_color_t       *pixels;
    rmt_symbol_word_t    *symbols;
    uint8_t               num_leds;
    bool                  inited;
} ws2812_ctx_t;

static ws2812_ctx_t s_ctx = {0};

static inline rmt_symbol_word_t make_sym(uint32_t d0, bool l0, uint32_t d1, bool l1)
{
    rmt_symbol_word_t s;
    s.level0 = l0 ? 1 : 0;
    s.duration0 = d0;
    s.level1 = l1 ? 1 : 0;
    s.duration1 = d1;
    return s;
}

static void encode_bit(rmt_symbol_word_t *sym, bool bit)
{
    if (bit) {
        *sym = make_sym(BIT1_HIGH_TICKS, true, BIT1_LOW_TICKS, false);
    } else {
        *sym = make_sym(BIT0_HIGH_TICKS, true, BIT0_LOW_TICKS, false);
    }
}

esp_err_t ws2812_init(uint8_t num_leds)
{
    if (num_leds == 0 || num_leds > WS2812_MAX_LEDS) {
        ESP_LOGE(TAG, "LED 数量 %d 超出范围 1~%d", num_leds, WS2812_MAX_LEDS);
        return ESP_ERR_INVALID_ARG;
    }
    if (s_ctx.inited) {
        ESP_LOGW(TAG, "已经初始化过了");
        return ESP_OK;
    }

    rmt_tx_channel_config_t tcfg = {
        .gpio_num        = WS2812_GPIO,
        .clk_src         = RMT_CLK_SRC_DEFAULT,
        .resolution_hz   = WS2812_CLK_HZ,
        .mem_block_symbols = 64,
        .trans_queue_depth = 1,
        .flags.io_loop_back = false,
        .flags.invert_out   = false,
        .flags.with_dma     = false,
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tcfg, &s_ctx.tx_chan), TAG, "rmt tx new failed");
    ESP_RETURN_ON_ERROR(rmt_enable(s_ctx.tx_chan), TAG, "rmt enable failed");

    rmt_copy_encoder_config_t ecfg = {};
    ESP_RETURN_ON_ERROR(rmt_new_copy_encoder(&ecfg, &s_ctx.copy_enc), TAG, "copy encoder failed");

    size_t pixel_bytes = sizeof(ws2812_color_t) * num_leds;
    s_ctx.pixels = malloc(pixel_bytes);
    if (!s_ctx.pixels) {
        ESP_LOGE(TAG, "像素缓存申请失败");
        rmt_del_channel(s_ctx.tx_chan);
        return ESP_ERR_NO_MEM;
    }

    size_t sym_count = (size_t)num_leds * 24 + 1;
    s_ctx.symbols = malloc(sizeof(rmt_symbol_word_t) * sym_count);
    if (!s_ctx.symbols) {
        ESP_LOGE(TAG, "symbols 缓存申请失败");
        free(s_ctx.pixels);
        rmt_del_channel(s_ctx.tx_chan);
        return ESP_ERR_NO_MEM;
    }

    s_ctx.num_leds = num_leds;
    memset(s_ctx.pixels, 0, pixel_bytes);
    s_ctx.inited = true;

    ws2812_clear();
    ws2812_refresh();

    ESP_LOGI(TAG, "WS2812B 初始化完成（GPIO%d，%d 颗 LED）", WS2812_GPIO, num_leds);
    return ESP_OK;
}

static void build_symbols(void)
{
    size_t idx = 0;
    for (uint8_t i = 0; i < s_ctx.num_leds; i++) {
        uint8_t b[3] = {s_ctx.pixels[i].g, s_ctx.pixels[i].r, s_ctx.pixels[i].b};
        for (int byte = 0; byte < 3; byte++) {
            for (int bit = 7; bit >= 0; bit--) {
                encode_bit(&s_ctx.symbols[idx++], (b[byte] >> bit) & 1);
            }
        }
    }
    s_ctx.symbols[idx++] = make_sym(RESET_LOW_TICKS, false, 0, false);
}

esp_err_t ws2812_refresh(void)
{
    if (!s_ctx.inited) return ESP_ERR_INVALID_STATE;

    build_symbols();

    rmt_transmit_config_t tcfg = {
        .loop_count = 0,
        .flags.eot_level = 0,
    };
    esp_err_t err = rmt_transmit(s_ctx.tx_chan, s_ctx.copy_enc,
                                 s_ctx.symbols,
                                 sizeof(rmt_symbol_word_t) * ((size_t)s_ctx.num_leds * 24 + 1),
                                 &tcfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_transmit 失败: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

void ws2812_set_pixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if (index >= s_ctx.num_leds || !s_ctx.inited) return;
    s_ctx.pixels[index].r = r;
    s_ctx.pixels[index].g = g;
    s_ctx.pixels[index].b = b;
}

void ws2812_set_all(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_ctx.inited) return;
    for (uint8_t i = 0; i < s_ctx.num_leds; i++) {
        s_ctx.pixels[i].r = r;
        s_ctx.pixels[i].g = g;
        s_ctx.pixels[i].b = b;
    }
}

void ws2812_clear(void)
{
    ws2812_set_all(0, 0, 0);
}

void ws2812_deinit(void)
{
    if (!s_ctx.inited) return;
    ws2812_clear();
    ws2812_refresh();
    if (s_ctx.copy_enc) rmt_del_encoder(s_ctx.copy_enc);
    if (s_ctx.tx_chan)  rmt_del_channel(s_ctx.tx_chan);
    free(s_ctx.pixels);
    free(s_ctx.symbols);
    memset(&s_ctx, 0, sizeof(s_ctx));
}

uint8_t ws2812_get_count(void)
{
    return s_ctx.num_leds;
}