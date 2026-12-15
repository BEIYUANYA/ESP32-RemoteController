/**
 * @file uart_ctrl.c
 * @brief UART0 协议解析 + 上位机遥控注入
 *
 * 由于 CONFIG_ESP_CONSOLE_NONE=y，应用层自己接管 UART0：
 *   TX (GPIO43) -- 输出 ESP_LOG 日志
 *   RX (GPIO44) -- 接收上位机控制协议帧
 */
#include "uart_ctrl.h"
#include "tft.h"
#include "at24c02.h"
#include "sd3078.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include <stdarg.h>
#include <string.h>
#include <stdio.h>
#include <sys/stat.h>
#include <time.h>

#define TAG "UART_CTRL"
#define UART_PORT        UART_NUM_0
#define UART_TX_PIN      GPIO_NUM_43
#define UART_RX_PIN      GPIO_NUM_44
#define UART_BAUD        115200
#define RX_BUF_SIZE      256
/* 截屏会在本任务里 fopen/fwrite 108KB BMP + strftime，3KB 栈会溢出重启；
 * 给到 8KB，工具截屏和 8 键截屏都走这个大栈。 */
#define UC_TASK_STACK    8192
/* 只解析串口帧，不需要抢 UI/按键的 CPU：降到 3，避免和 ui_task(4) 抢核心 */
#define UC_TASK_PRIO     3
#define UART_TX_BUF_SIZE 2048   /* 日志先入环形缓冲，避免 uart_write_bytes 阻塞调用者 */

/* 截屏标志要在日志函数之前声明：截屏的 108.8KB 像素流传输约 9 秒，
 * 这期间任何 ESP_LOG（心跳每 5 秒一条）都会把文本塞进像素流，
 * PC 端按字节读图就会整体错位。截屏期间直接丢弃日志。 */
static volatile bool     s_dumping;

static volatile uint8_t  s_mode     = UC_MODE_EXIT;
static volatile bool     s_active   = false;
static bool              s_keys[8]  = { false };
static int16_t           s_joy_pct[2][2] = { { 50, 50 }, { 50, 50 } };
/* MODE=AUX 补充输入：顶部按键/拨杆/旋钮。
 * s_aux_valid 必须由 AUX 帧置位——控制模式刚进来还没收到 AUX 时，
 * UI 用中立值，而不是沿用上一次会话的旧状态。 */
static bool              s_top[4]  = { false };
static bool              s_lever[4] = { false };
static int16_t           s_knob_pct[2] = { 50, 50 };
static volatile bool     s_aux_valid = false;
static volatile bool     s_msg_pulse = false;

static volatile uart_ctrl_log_sink_t s_log_sink;

/* UI 任务消费的一条命令（GOTO/SET） */
static portMUX_TYPE s_cmd_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t  s_cmd_type = UC_CMD_NONE;
static volatile uint8_t  s_cmd_arg;
static volatile uint16_t s_cmd_val;
static volatile bool     s_cmd_pending;

static void uc_post_command(uint8_t type, uint8_t arg, uint16_t val)
{
    portENTER_CRITICAL(&s_cmd_mux);
    s_cmd_type = type;
    s_cmd_arg = arg;
    s_cmd_val = val;
    s_cmd_pending = true;
    portEXIT_CRITICAL(&s_cmd_mux);
}

bool uart_ctrl_take_command(uint8_t *cmd, uint8_t *arg, uint16_t *value)
{
    bool got = false;
    portENTER_CRITICAL(&s_cmd_mux);
    if (s_cmd_pending) {
        if (cmd) *cmd = s_cmd_type;
        if (arg) *arg = s_cmd_arg;
        if (value) *value = s_cmd_val;
        s_cmd_pending = false;
        got = true;
    }
    portEXIT_CRITICAL(&s_cmd_mux);
    return got;
}

static int uc_log_vprintf(const char *fmt, va_list args)
{
    char buf[256];
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    if (n > 0 && !s_dumping) {
        int send = n < (int)sizeof(buf) ? n : (int)sizeof(buf);
        uart_write_bytes(UART_PORT, buf, send);
        if (s_log_sink && !portCHECK_IF_IN_ISR()) s_log_sink(buf, send);
    }
    return n;
}

static void uc_reset(void)
{
    s_mode = UC_MODE_EXIT;
    s_active = false;
    memset(s_keys, 0, sizeof(s_keys));
    s_joy_pct[0][0] = s_joy_pct[0][1] = 50;
    s_joy_pct[1][0] = s_joy_pct[1][1] = 50;
    memset(s_top, 0, sizeof(s_top));
    memset(s_lever, 0, sizeof(s_lever));
    s_knob_pct[0] = s_knob_pct[1] = 50;
    s_aux_valid = false;
}

/* BMP 写：s_fb RGB565 → BMP 24 位 RGB（最兼容，所有查看器都认识）。
 * 高为负表示从上到下，省得倒行。每行 4 字节对齐。 */
static bool uc_dump_to_bmp(const char *path, const uint16_t *fb,
                           uint16_t w, uint16_t h)
{
    FILE *f = fopen(path, "wb");
    if (!f) {
        ESP_LOGW(TAG, "screenshot: fopen 失败 %s", path);
        return false;
    }

    uint32_t row_bytes = (uint32_t)w * 3;
    uint32_t row_pad   = (4 - (row_bytes & 3)) & 3;
    uint32_t px_size   = (row_bytes + row_pad) * h;
    uint32_t file_size = 54 + px_size;

    uint8_t hdr[54] = {
        'B', 'M',
        (uint8_t)(file_size), (uint8_t)(file_size >> 8),
        (uint8_t)(file_size >> 16), (uint8_t)(file_size >> 24),
        0, 0, 0, 0, 54, 0, 0, 0, 40, 0, 0, 0,
        (uint8_t)(w), (uint8_t)(w >> 8), (uint8_t)(w >> 16), (uint8_t)(w >> 24),
        (uint8_t)((int32_t)-h), (uint8_t)((int32_t)-h >> 8),
        (uint8_t)((int32_t)-h >> 16), (uint8_t)((int32_t)-h >> 24),
        1, 0, 24, 0, 0, 0, 0, 0,
        (uint8_t)(px_size), (uint8_t)(px_size >> 8),
        (uint8_t)(px_size >> 16), (uint8_t)(px_size >> 24),
        0x13, 0x0B, 0, 0, 0x13, 0x0B, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    };
    if (fwrite(hdr, 1, 54, f) != 54) { fclose(f); return false; }

    uint8_t *row_tmp = (uint8_t *)malloc(row_bytes + row_pad);
    if (!row_tmp) { fclose(f); return false; }
    memset(row_tmp, 0, row_pad);

    for (uint16_t y = 0; y < h; y++) {
        const uint16_t *src = &fb[(uint32_t)y * w];
        uint8_t *dst = row_tmp;
        for (uint16_t x = 0; x < w; x++) {
            uint16_t p = src[x];
            uint8_t r5 = (uint8_t)(p >> 11);
            uint8_t g6 = (uint8_t)((p >> 5) & 0x3F);
            uint8_t b5 = (uint8_t)(p & 0x1F);
            uint8_t r = (uint8_t)((r5 << 3) | (r5 >> 2));
            uint8_t g = (uint8_t)((g6 << 2) | (g6 >> 4));
            uint8_t b = (uint8_t)((b5 << 3) | (b5 >> 2));
            *dst++ = b;
            *dst++ = g;
            *dst++ = r;
        }
        fwrite(row_tmp, 1, row_bytes + row_pad, f);
    }
    free(row_tmp);
    fclose(f);
    return true;
}

static volatile bool s_ui_busy;

bool uart_ctrl_is_dumping(void) { return s_dumping; }
void uart_ctrl_set_ui_busy(bool busy) { s_ui_busy = busy; }

void uart_ctrl_screen_dump(void)
{
    /* 串口命令和 8 键组合键可能同时触发，只允许一个截屏在跑 */
    if (s_dumping) return;
    s_dumping = true;
    /* 如果有一次重绘正在进行（详情页每秒刷一次，读字库要走 SD，可能几百 ms），
     * 等它画完再拷快照，否则会截到"清屏了但只画了一半"的中间状态。 */
    for (int i = 0; i < 600 && s_ui_busy; i++) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    vTaskDelay(pdMS_TO_TICKS(10));
    /* 把已经排队的旧日志发完，再开始写 SCREENSHOT 头和像素流 */
    uart_wait_tx_done(UART_PORT, pdMS_TO_TICKS(100));

    uint16_t w = 0, h = 0;
    const uint16_t *fb = tft_fb_get(&w, &h);
    if (!fb || w == 0 || h == 0) {
        uart_write_bytes(UART_PORT, "SCREENSHOT_FAIL no_fb\r\n", 23);
        ESP_LOGW(TAG, "SCREENSHOT_FAIL: 帧缓存不可用");
        s_dumping = false;
        return;
    }

    uint32_t total = (uint32_t)w * h * 2;

    /* 先整体拷一份快照再慢慢发。以前直接从实时帧缓存发 108KB（约 9 秒），
     * 这期间 UI 每 1 秒把详情区清空重画一次，发到一半的行就被清掉/重画，
     * 电脑上看到的就是缺字、重影、颜色错块。拷贝只要几毫秒，之后 UI 随便刷。 */
    uint16_t *snap = (uint16_t *)heap_caps_malloc(total, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!snap) snap = (uint16_t *)heap_caps_malloc(total, MALLOC_CAP_8BIT);
    const uint16_t *src_fb = fb;
    if (snap) {
        memcpy(snap, fb, total);
        src_fb = snap;
    }

    /* 不再从截屏任务里直接写 TFT/刷屏：会和 UI 任务的 SPI 传输抢总线，
     * 之前表现为截完图就重启。只读帧缓存 + UART + SD，完全不碰面板。 */
    mkdir("/sdcard/screenshots", 0755);
    char bmp_path[96];
    time_t now = time(NULL);
    struct tm tm_;
    localtime_r(&now, &tm_);
    strftime(bmp_path, sizeof(bmp_path),
             "/sdcard/screenshots/scr_%Y%m%d_%H%M%S.bmp", &tm_);

    char head[96];
    int n = snprintf(head, sizeof(head),
                     "SCREENSHOT %u %u %lu path=%s\r\n",
                     w, h, (unsigned long)total, bmp_path);
    int send_len = (n > 0 && (size_t)n < sizeof(head)) ? n : (int)sizeof(head) - 1;
    uart_write_bytes(UART_PORT, head, send_len);

    /* 3) UART 分块发（快照 → PC） */
    const uint8_t *raw = (const uint8_t *)src_fb;
    uint32_t left = total;
    while (left > 0) {
        uint32_t chunk = left > 4096 ? 4096 : left;
        uart_write_bytes(UART_PORT, raw, chunk);
        raw += chunk;
        left -= chunk;
    }

    /* 4) SD 写 BMP（快照 → SD 卡） */
    bool sd_ok = uc_dump_to_bmp(bmp_path, src_fb, w, h);

    uart_write_bytes(UART_PORT, "\r\nSCREENSHOT_DONE\r\n", 18);

    ESP_LOGI(TAG, "screenshot: %ux%u %lu字节 sd=%d snap=%d %s",
             w, h, (unsigned long)total, sd_ok ? 1 : 0, snap ? 1 : 0, bmp_path);

    if (snap) free(snap);
    s_dumping = false;
}

/* ---- 查询：回复一行 "QUERY 名称=值"，不进入控制模式也能用 ---- */
static const char *uc_reset_reason_str(esp_reset_reason_t rr)
{
    switch (rr) {
    case ESP_RST_POWERON:   return "poweron";
    case ESP_RST_SW:        return "sw";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int_wdt";
    case ESP_RST_TASK_WDT:  return "task_wdt";
    case ESP_RST_WDT:       return "wdt";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_DEEPSLEEP: return "deep_sleep";
    case ESP_RST_USB:       return "usb";
    default:                return "unknown";
    }
}

static void uc_reply(const char *fmt, ...)
{
    char buf[128];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof(buf) - 3) n = (int)sizeof(buf) - 3;
    uart_write_bytes(UART_PORT, buf, n);
    uart_write_bytes(UART_PORT, "\r\n", 2);
    if (s_log_sink) {
        buf[n] = '\r'; buf[n+1] = '\n'; buf[n+2] = '\0';
        s_log_sink(buf, n + 2);
    }
}

static bool uc_handle_query(uint8_t id)
{
    switch (id) {
    case UC_QUERY_BOOT_COUNT:
        uc_reply("QUERY boot_count=%lu", (unsigned long)at24c02_boot_count());
        return true;
    case UC_QUERY_UPTIME_S:
        uc_reply("QUERY uptime_s=%lld", (long long)(esp_timer_get_time() / 1000000));
        return true;
    case UC_QUERY_RESET_REASON:
        uc_reply("QUERY reset_reason=%s", uc_reset_reason_str(esp_reset_reason()));
        return true;
    case UC_QUERY_FREE_HEAP:
        uc_reply("QUERY free_heap=%lu", (unsigned long)esp_get_free_heap_size());
        return true;
    case UC_QUERY_MIN_FREE_HEAP:
        uc_reply("QUERY min_free_heap=%lu",
                 (unsigned long)esp_get_minimum_free_heap_size());
        return true;
    case UC_QUERY_RTC_TIME: {
        sd3078_time_t t;
        if (sd3078_read_time(&t) == ESP_OK) {
            uc_reply("QUERY rtc_time=%04d-%02d-%02d %02d:%02d:%02d",
                     t.year, t.month, t.day, t.hour, t.minute, t.second);
        } else {
            uc_reply("QUERY rtc_time=invalid");
        }
        return true;
    }
    case UC_QUERY_CONTROL_ACTIVE:
        uc_reply("QUERY control_active=%d", s_active ? 1 : 0);
        return true;
    case UC_QUERY_SD_MOUNTED: {
        struct stat st;
        uc_reply("QUERY sd_mounted=%d", stat("/sdcard", &st) == 0 ? 1 : 0);
        return true;
    }
    default:
        uc_reply("QUERY error=unknown_id_%u", (unsigned)id);
        return false;
    }
}

static uint8_t uc_checksum(const uint8_t *buf, int len)
{
    uint8_t sum = 0;
    for (int i = 0; i < len; i++) sum = (uint8_t)(sum + buf[i]);
    return sum;
}

static bool uc_parse_frame(const uint8_t *f)
{
    if (f[0] != UC_FRAME_HEAD1 || f[1] != UC_FRAME_HEAD2) return false;
    if (f[UC_FRAME_LEN - 1] != UC_FRAME_TAIL) return false;
    if (f[12] != uc_checksum(f, 12)) return false;

    uint8_t mode = f[2];
    bool need_pulse = true;
    switch (mode) {
    case UC_MODE_ENTER: {
        bool was_active = s_active;
        if (!was_active) {
            ESP_LOGI(TAG, "上位机请求进入控制模式");
        }
        s_mode = UC_MODE_RUN;
        s_active = true;
        if (!was_active) {
            /* 新会话先从「还没收到 AUX」开始，UI 顶上/拨杆/旋钮回中立，
             * 避免沿用上一次控制会话残留的值。已经是控制模式时不重置，
             * 工具可以把 ENTER 当「会话心跳」反复发。 */
            s_aux_valid = false;
        }
        /* 只有从普通模式切进来才闪一下；重复 ENTER 不再闪灯 */
        need_pulse = !was_active;
        break;
    }
    case UC_MODE_RUN:
        if (!s_active) return false;
        /* RUN 是 20Hz 连续帧，不能每帧都闪灯，否则黄灯会一直抖 */
        need_pulse = false;
        break;
    case UC_MODE_EXIT:
        ESP_LOGI(TAG, "上位机请求退出控制模式");
        uc_reset();
        need_pulse = false;
        goto out_pulse;
    case UC_MODE_RESET:
        if (!s_active) return false;
        if (f[3] == 1) {
            ESP_LOGI(TAG, "上位机请求复位到 HOME");
            uc_post_command(UC_CMD_GOTO, 0, 0);
            goto out_pulse;
        }
        ESP_LOGW(TAG, "上位机请求重启 ESP");
        vTaskDelay(pdMS_TO_TICKS(20));
        esp_restart();
        return true;
    case UC_MODE_GOTO:
        if (!s_active) return false;
        ESP_LOGI(TAG, "上位机跳转：页面=%u item=%u",
                 f[3], (unsigned)(f[4] | (f[5] << 8)));
        uc_post_command(UC_CMD_GOTO, f[3], (uint16_t)(f[4] | (f[5] << 8)));
        goto out_pulse;
    case UC_MODE_SET:
        if (!s_active) return false;
        ESP_LOGI(TAG, "上位机修改参数：id=%u value=%u",
                 f[3], (unsigned)(f[4] | (f[5] << 8)));
        uc_post_command(UC_CMD_SET, f[3], (uint16_t)(f[4] | (f[5] << 8)));
        goto out_pulse;
    case UC_MODE_DUMP:
        /* 截屏命令：不需要先 enter 控制模式，方便调试 */
        ESP_LOGI(TAG, "上位机请求截屏");
        uart_ctrl_screen_dump();
        return true;
    case UC_MODE_QUERY:
        /* 查询参数：同样不需要 enter，直接回一行文本 */
        return uc_handle_query(f[3]);
    case UC_MODE_AUX: {
        if (!s_active) return false;
        uint8_t ab = f[3];
        for (int i = 0; i < 4; i++) {
            s_top[i]   = ((ab >> i) & 1) != 0;        /* bit0~3 顶部圆 */
            s_lever[i] = ((ab >> (4 + i)) & 1) != 0;  /* bit4~7 拨杆向上 */
        }
        s_knob_pct[0] = (int16_t)(f[4] | (f[5] << 8));
        s_knob_pct[1] = (int16_t)(f[6] | (f[7] << 8));
        for (int i = 0; i < 2; i++) {
            if (s_knob_pct[i] < 0)        s_knob_pct[i] = 0;
            else if (s_knob_pct[i] > 100) s_knob_pct[i] = 100;
        }
        s_aux_valid = true;
        /* 不闪灯：AUX 和 RUN 一样是 20Hz 持续帧 */
        need_pulse = false;
        goto out_pulse;
    }
    default:
        ESP_LOGW(TAG, "未知 MODE=0x%02X，忽略", mode);
        return false;
    }

    uint8_t kb = f[3];
    for (int i = 0; i < 8; i++) {
        s_keys[i] = (kb >> i) & 1;
    }

    s_joy_pct[0][0] = (int16_t)(f[4] | (f[5] << 8));
    s_joy_pct[0][1] = (int16_t)(f[6] | (f[7] << 8));
    s_joy_pct[1][0] = (int16_t)(f[8] | (f[9] << 8));
    s_joy_pct[1][1] = (int16_t)(f[10] | (f[11] << 8));

    for (int i = 0; i < 2; i++)
        for (int a = 0; a < 2; a++)
            if (s_joy_pct[i][a] < 0)   s_joy_pct[i][a] = 0;
            else if (s_joy_pct[i][a] > 100) s_joy_pct[i][a] = 100;

out_pulse:
    if (need_pulse) s_msg_pulse = true;
    return true;
}

static bool uc_ext_pick(uint8_t out[UC_FRAME_LEN]);

static void uc_rx_task(void *arg)
{
    (void)arg;
    uint8_t buf[RX_BUF_SIZE];
    uint8_t frame[UC_FRAME_LEN];
    uint8_t shift = 0;

    ESP_LOGI(TAG, "RX task started, waiting for 0x55 0xAA ...");

    while (1) {
        int n = uart_read_bytes(UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(100));
        if (n > 0) {
            for (int i = 0; i < n; i++) {
                uint8_t b = buf[i];
                if (shift == 0) {
                    if (b == UC_FRAME_HEAD1) {
                        frame[0] = b;
                        shift = 1;
                    }
                } else if (shift == 1) {
                    if (b == UC_FRAME_HEAD2) {
                        frame[1] = b;
                        shift = 2;
                    } else if (b == UC_FRAME_HEAD1) {
                        frame[0] = b;
                        shift = 1;
                    } else {
                        shift = 0;
                    }
                } else {
                    frame[shift++] = b;
                    if (shift >= UC_FRAME_LEN) {
                        uc_parse_frame(frame);
                        shift = 0;
                    }
                }
            }
        }
        /* 消费外部通道（BLE/TCP）的待处理帧 */
        uint8_t ext[UC_FRAME_LEN];
        while (uc_ext_pick(ext)) {
            uc_parse_frame(ext);
        }
    }
}

esp_err_t uart_ctrl_init(void)
{
    uc_reset();

    uart_config_t cfg = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err;
    err = uart_param_config(UART_PORT, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config fail: 0x%x", err);
        return err;
    }

    err = uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin fail: 0x%x", err);
        return err;
    }

    err = uart_driver_install(UART_PORT, RX_BUF_SIZE * 2, UART_TX_BUF_SIZE, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install fail: 0x%x", err);
        return err;
    }

    esp_log_set_vprintf(uc_log_vprintf);
    ESP_LOGI(TAG, "UART0 驱动安装完成，日志已重定向");

    BaseType_t ok = xTaskCreatePinnedToCore(uc_rx_task, "uc_rx",
                                            UC_TASK_STACK, NULL,
                                            UC_TASK_PRIO, NULL, 0);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "failed to create RX task");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "uart_ctrl init OK (RX on GPIO%d)", UART_RX_PIN);
    return ESP_OK;
}

bool uart_ctrl_is_active(void)        { return s_active; }
uint8_t uart_ctrl_get_mode(void)      { return s_mode; }

bool uart_ctrl_get_keys(bool out_keys[8])
{
    if (!s_active) return false;
    for (int i = 0; i < 8; i++) out_keys[i] = s_keys[i];
    return true;
}

bool uart_ctrl_get_joy_pct(int16_t out_pct[2][2])
{
    if (!s_active) return false;
    for (int i = 0; i < 2; i++)
        for (int a = 0; a < 2; a++)
            out_pct[i][a] = s_joy_pct[i][a];
    return true;
}

bool uart_ctrl_get_aux(bool out_top[4], bool out_lever[4],
                       int16_t out_knob_pct[2])
{
    if (!s_active || !s_aux_valid) return false;
    for (int i = 0; i < 4; i++) {
        out_top[i]   = s_top[i];
        out_lever[i] = s_lever[i];
    }
    out_knob_pct[0] = s_knob_pct[0];
    out_knob_pct[1] = s_knob_pct[1];
    return true;
}

bool uart_ctrl_pop_msg_pulse(void)
{
    bool v = s_msg_pulse;
    s_msg_pulse = false;
    return v;
}

void uart_ctrl_set_log_sink(uart_ctrl_log_sink_t sink)
{
    s_log_sink = sink;
}

/* 外部通道（BLE/TCP）喂数据：维护独立的帧同步状态机，
 * 线程安全（portMUX 保护），和 UART RX task 互不干扰
 *
 * 关键设计：feed_raw 不在调用者上下文（可能是 BLE 回调/ISR）直接调
 * uc_parse_frame，而是把完整帧存到 s_ext_frame 并设 s_ext_pending，
 * 由 uc_rx_task 主循环消费。这样 QUERY 等命令在普通 FreeRTOS 任务
 * 上下文执行，_ble_rc_log_sink 不会被 s_in_bt_cb 拦截。 */
static portMUX_TYPE s_ext_mux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t  s_ext_frame[UC_FRAME_LEN];
static uint8_t  s_ext_shift;
static volatile bool s_ext_pending;

static bool uc_ext_pick(uint8_t out[UC_FRAME_LEN])
{
    bool got = false;
    portENTER_CRITICAL(&s_ext_mux);
    if (s_ext_pending) {
        memcpy(out, s_ext_frame, UC_FRAME_LEN);
        s_ext_pending = false;
        got = true;
    }
    portEXIT_CRITICAL(&s_ext_mux);
    return got;
}

void uart_ctrl_feed_raw(const uint8_t *data, int len)
{
    if (data == NULL || len <= 0) return;
    portENTER_CRITICAL(&s_ext_mux);
    for (int i = 0; i < len; i++) {
        uint8_t b = data[i];
        if (s_ext_shift == 0) {
            if (b == UC_FRAME_HEAD1) {
                s_ext_frame[0] = b;
                s_ext_shift = 1;
            }
        } else if (s_ext_shift == 1) {
            if (b == UC_FRAME_HEAD2) {
                s_ext_frame[1] = b;
                s_ext_shift = 2;
            } else if (b == UC_FRAME_HEAD1) {
                s_ext_frame[0] = b;
                s_ext_shift = 1;
            } else {
                s_ext_shift = 0;
            }
        } else {
            s_ext_frame[s_ext_shift++] = b;
            if (s_ext_shift >= UC_FRAME_LEN) {
                s_ext_pending = true;
                s_ext_shift = 0;
            }
        }
    }
    portEXIT_CRITICAL(&s_ext_mux);
}