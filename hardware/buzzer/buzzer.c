#include "buzzer.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pins.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>

static const char *TAG = "BUZZER";

/* GPIO40 实测：TIMER0/CH0 只出几个脉冲就恒高，改用 TIMER2/CH2 后
 * 100Hz / 50% 方波正常，所以蜂鸣器固定用 TIMER2 / CHANNEL_2。
 * 背光用 TIMER1 / CH1，两者互不干扰。 */
#define BUZZER_LEDC_TIMER   LEDC_TIMER_2
#define BUZZER_LEDC_CHANNEL LEDC_CHANNEL_2
#define BUZZER_LEDC_SPEED   LEDC_LOW_SPEED_MODE
#define BUZZER_LEDC_RES     LEDC_TIMER_8_BIT
#define BUZZER_DEFAULT_HZ   2000

/* 曲谱播放（实现在文件后半段） */
static void         melody_task(void *arg);
static TaskHandle_t s_melody_task;

/* 音量 = PWM 占空比 0~255（8 位分辨率）。
 * 无源蜂鸣器靠方波基波驱动：50%（128）基波幅度最大、最响；
 * 往下降占空比基波幅度变小 → 音量变小（超过 50% 不再变响，仍是方波）。
 * 默认 128（满音量）。buzzer_on() 用它，所以按键音 / 输入提示音 /
 * 开机音乐全部跟随同一个音量。
 *
 * 映射采用平方律（duty = 128 * pct^2 / 100^2）：人耳对响度是对数感知，
 * 线性占空比在低音量段变化不明显；平方律让每一格（5%）听感更均匀。
 * 同时保留 1..127（0=静音），不会出现 0% 反而最大声的情况。 */
static uint8_t s_buzzer_duty = 128;

void buzzer_set_volume(uint8_t pct)
{
    if (pct > 100) pct = 100;
    if (pct == 0) {
        s_buzzer_duty = 0;          /* 0% = 真静音（占空比 0） */
        return;
    }
    uint32_t d = (uint32_t)pct * pct * 128u / 10000u;
    if (d == 0) d = 1;
    if (d > 128) d = 128;
    s_buzzer_duty = (uint8_t)d;
}

uint8_t buzzer_get_volume(void)
{
    if (s_buzzer_duty == 0) return 0;
    /* 反算平方律；四舍五入 */
    uint32_t p = 0;
    while (p < 100) {
        uint32_t d = (uint32_t)(p + 1) * (p + 1) * 128u / 10000u;
        if (d == 0) d = 1;
        if (d > 128) d = 128;
        if (d > s_buzzer_duty) break;
        p++;
    }
    return (uint8_t)p;
}

esp_err_t buzzer_init(void)
{
    ledc_timer_config_t tcfg = {
        .speed_mode      = BUZZER_LEDC_SPEED,
        .duty_resolution = BUZZER_LEDC_RES,
        .timer_num       = BUZZER_LEDC_TIMER,
        .freq_hz         = BUZZER_DEFAULT_HZ,
        .clk_cfg         = LEDC_USE_RC_FAST_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&tcfg), TAG, "ledc timer config failed");

    ledc_channel_config_t ccfg = {
        .gpio_num     = BUZZER_GPIO,
        .speed_mode   = BUZZER_LEDC_SPEED,
        .channel      = BUZZER_LEDC_CHANNEL,
        .intr_type    = LEDC_INTR_DISABLE,
        .timer_sel    = BUZZER_LEDC_TIMER,
        .duty         = 0,
        .hpoint       = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ccfg), TAG, "ledc channel config failed");

    /* 曲谱播放任务：平时挂在通知上不动，播曲子的才被叫醒 */
    if (s_melody_task == NULL) {
        if (xTaskCreate(melody_task, "buzzer_melody", 3072, NULL, 3,
                        &s_melody_task) != pdPASS) {
            ESP_LOGW(TAG, "曲谱任务创建失败，只能发单音");
            s_melody_task = NULL;
        }
    }

    ESP_LOGI(TAG, "蜂鸣器初始化完成（PWM %dHz，占空比 0~255，GPIO%d）", BUZZER_DEFAULT_HZ, BUZZER_GPIO);
    return ESP_OK;
}

void buzzer_on(void)
{
    /* 注意：0% 音量（s_buzzer_duty == 0）必须是真正的静音（占空比 0），
     * 不能用 `? : 128` 回退到满音量 —— 之前就是这么写的，导致音量调到 0%
     * 反而变成 100% 满音量，声音很大。 */
    ledc_set_duty(BUZZER_LEDC_SPEED, BUZZER_LEDC_CHANNEL, s_buzzer_duty);
    ledc_update_duty(BUZZER_LEDC_SPEED, BUZZER_LEDC_CHANNEL);
}

void buzzer_off(void)
{
    ledc_set_duty(BUZZER_LEDC_SPEED, BUZZER_LEDC_CHANNEL, 0);
    ledc_update_duty(BUZZER_LEDC_SPEED, BUZZER_LEDC_CHANNEL);
}

void buzzer_set_duty(uint8_t duty)
{
    ledc_set_duty(BUZZER_LEDC_SPEED, BUZZER_LEDC_CHANNEL, duty);
    ledc_update_duty(BUZZER_LEDC_SPEED, BUZZER_LEDC_CHANNEL);
}

void buzzer_beep(uint32_t ms)
{
    buzzer_on();
    vTaskDelay(pdMS_TO_TICKS(ms));
    buzzer_off();
}

void buzzer_set_freq(uint32_t hz)
{
    if (hz < 100)  hz = 100;
    if (hz > 8000) hz = 8000;
    ledc_set_freq(BUZZER_LEDC_SPEED, BUZZER_LEDC_TIMER, hz);
}

uint32_t buzzer_debug_freq(void)
{
    return ledc_get_freq(BUZZER_LEDC_SPEED, BUZZER_LEDC_TIMER);
}

uint32_t buzzer_debug_duty(void)
{
    return ledc_get_duty(BUZZER_LEDC_SPEED, BUZZER_LEDC_CHANNEL);
}

/* ================================================================
 *  曲谱播放
 * ================================================================ */

static buzzer_note_t s_melody[BUZZER_MELODY_MAX];
static size_t         s_melody_n = 0;
static volatile bool  s_melody_on = false;      /* 任务要不要继续往下走 */
/* 每换一首就 +1。任务跑完一首时如果代数变了，说明这中间已经换歌了，
 * 就不能再写 s_melody_on = false，否则会把刚点的新歌一起摁死 */
static volatile uint32_t s_melody_gen = 0;
static volatile uint32_t s_melody_limit_ms = 0;   /* 0 = 放完整首 */

void buzzer_melody_set_limit(uint32_t ms)
{
    s_melody_limit_ms = ms;
}

static void melody_task(void *arg)
{
    (void)arg;

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint32_t gen   = s_melody_gen;
        uint32_t limit = s_melody_limit_ms;
        uint32_t done  = 0;                 /* 已经放了多少毫秒 */

        for (size_t i = 0; i < s_melody_n && s_melody_on && s_melody_gen == gen; i++) {
            const buzzer_note_t *nt = &s_melody[i];

            if (limit != 0 && done >= limit) {
                ESP_LOGI(TAG, "曲谱到达 %u 毫秒上限，停", (unsigned)limit);
                break;
            }

            if (nt->hz > 0) {
                buzzer_set_freq(nt->hz);
                buzzer_on();
            }
            vTaskDelay(pdMS_TO_TICKS(nt->ms));
            buzzer_off();
            done += nt->ms;

            /* 音符之间留一点空隙，不然连着的两个同音会黏成一个长音 */
            if (nt->hz > 0 && s_melody_on && s_melody_gen == gen) {
                vTaskDelay(pdMS_TO_TICKS(12));
                done += 12;
            }
        }

        if (s_melody_gen == gen) {
            buzzer_off();
            s_melody_on = false;
        }
    }
}

esp_err_t buzzer_melody_play(const buzzer_note_t *notes, size_t count)
{
    if (notes == NULL || count == 0) return ESP_ERR_INVALID_ARG;
    if (s_melody_task == NULL) return ESP_ERR_INVALID_STATE;

    if (count > BUZZER_MELODY_MAX) count = BUZZER_MELODY_MAX;

    /* 先喊停，再改内容：正在跑的那一轮看到代数变了就退出来 */
    s_melody_on = false;
    s_melody_gen++;
    memcpy(s_melody, notes, count * sizeof(buzzer_note_t));
    s_melody_n = count;
    s_melody_on = true;

    xTaskNotifyGive(s_melody_task);
    return ESP_OK;
}

void buzzer_melody_stop(void)
{
    s_melody_on = false;
    s_melody_gen++;
}

bool buzzer_melody_busy(void)
{
    return s_melody_on;
}

/** "C#5" / "Db5" / "R" -> Hz；R 返回 0；看不懂返回 -1 */
static int note_name_to_hz(const char *s)
{
    if (s == NULL || s[0] == '\0') return -1;

    char c = (char)toupper((unsigned char)s[0]);
    if (c == 'R') return 0;             /* 休止符 */

    int base;
    switch (c) {
        case 'C': base = 0;  break;
        case 'D': base = 2;  break;
        case 'E': base = 4;  break;
        case 'F': base = 5;  break;
        case 'G': base = 7;  break;
        case 'A': base = 9;  break;
        case 'B': base = 11; break;
        default:  return -1;
    }

    int i = 1;
    int semi = base;
    while (s[i] == '#' || s[i] == 'b' || s[i] == 'B') {
        semi += (s[i] == '#') ? 1 : -1;
        i++;
    }

    int oct = atoi(s + i);
    if (oct < 0 || oct > 8) return -1;

    int midi = semi + (oct + 1) * 12;   /* C4 = 60，A4 = 69 = 440Hz */
    float f = 440.0f * powf(2.0f, (float)(midi - 69) / 12.0f);
    if (f < 100.0f)  f = 100.0f;
    if (f > 8000.0f) f = 8000.0f;
    return (int)(f + 0.5f);
}

esp_err_t buzzer_melody_play_file(const char *path)
{
    return buzzer_melody_play_file_ex(path, NULL);
}

esp_err_t buzzer_melody_play_file_ex(const char *path, uint32_t *out_ms)
{
    FILE *f = fopen(path, "r");
    if (f == NULL) return ESP_ERR_NOT_FOUND;

    static buzzer_note_t buf[BUZZER_MELODY_MAX];
    size_t   n = 0;
    uint32_t total_ms = 0;
    char     line[64];

    while (n < BUZZER_MELODY_MAX && fgets(line, sizeof(line), f) != NULL) {
        char *p = line;
        while (*p == ' ' || *p == '\t') p++;
        if (*p == '\0' || *p == '\n' || *p == '\r' || *p == '#') continue;

        char name[8] = {0};
        int  ms = 0;
        if (sscanf(p, "%7s %d", name, &ms) != 2) continue;

        int hz = note_name_to_hz(name);
        if (hz < 0) continue;
        if (ms < 20)   ms = 20;
        if (ms > 2000) ms = 2000;

        buf[n].hz = (uint16_t)hz;
        buf[n].ms = (uint16_t)ms;
        n++;
        total_ms += (uint32_t)ms;
    }
    fclose(f);

    if (n == 0) return ESP_ERR_INVALID_SIZE;

    if (out_ms != NULL) *out_ms = total_ms;

    ESP_LOGI(TAG, "曲谱：%s 共 %u 个音符，%u 毫秒，开始播放",
             path, (unsigned)n, (unsigned)total_ms);
    return buzzer_melody_play(buf, n);
}