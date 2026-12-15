/**
 * @file buzzer.h
 * @brief 无源蜂鸣器 PWM 驱动
 *
 * 硬件：无源蜂鸣器 + NPN/MOS 三极管驱动，GPIO40 输出 PWM。
 * 频率范围 100~8000Hz，默认 2000Hz（人耳最敏感）。
 *
 * 无源 vs 有源：
 *   - 有源蜂鸣器内部有振荡器，给直流就响，不能变频
 *   - 无源蜂鸣器需要 PWM 驱动（本工程方案），能调频率/音调
 *   硬件电路兼容：三极管驱动电路通吃两种蜂鸣器，只需换软件
 */
#ifndef BUZZER_H
#define BUZZER_H

#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

/**
 * @brief 初始化蜂鸣器 PWM
 *
 * 配置 GPIO40 为 LEDC PWM 输出（定时器2 / 通道2 / 8bit / 2000Hz）。
 */
esp_err_t buzzer_init(void);

/** 蜂鸣器响（PWM 50% 占空比） */
void buzzer_on(void);

/** 蜂鸣器停（占空比 0） */
void buzzer_off(void);

/**
 * @brief 直接设置 PWM 占空比
 *
 * @param duty  0~255，对应 0%~100%
 */
void buzzer_set_duty(uint8_t duty);

/** 音量 0~100%（映射到 PWM 占空比 0~128，50% 以上不再变响） */
void buzzer_set_volume(uint8_t pct);
uint8_t buzzer_get_volume(void);

/**
 * @brief 蜂鸣器响一段指定时间（阻塞式）
 *
 * @param ms  响的毫秒数
 */
void buzzer_beep(uint32_t ms);

/**
 * @brief 设置蜂鸣器频率
 *
 * @param hz  频率 100~8000Hz，超出范围自动夹紧
 */
void buzzer_set_freq(uint32_t hz);

/** 诊断用：读回 LEDC 定时器当前频率 / 通道当前占空比 */
uint32_t buzzer_debug_freq(void);
uint32_t buzzer_debug_duty(void);

/* ----------------------------------------------------------------
 *  曲谱播放
 *
 *  无源蜂鸣器只能发一个单音的方波，所以"声音文件"不是 wav/mp3，
 *  而是一串「音名 + 时长」。文件格式见 buzzer_melody_play_file()。
 * ---------------------------------------------------------------- */

/** 一个音符：hz = 0 表示休止符 */
typedef struct {
    uint16_t hz;
    uint16_t ms;
} buzzer_note_t;

/** 一次最多播多少音符（4 字节一条，1024 条 = 4KB，够放一分多钟） */
#define BUZZER_MELODY_MAX   1024

/**
 * @brief 非阻塞播放一段内存里的曲谱（调用即返回，后台任务逐音播放）
 *
 * 正在播别的曲子时会直接打断，换成这一首。
 *
 * @return ESP_OK / ESP_ERR_INVALID_ARG（没音符）/ ESP_ERR_INVALID_STATE（任务没起来）
 */
esp_err_t buzzer_melody_play(const buzzer_note_t *notes, size_t count);

/**
 * @brief 从文本文件读曲谱并播放
 *
 * 文件格式（UTF-8 或纯 ASCII，每行一个音符，# 开头是注释）：
 *
 *     # 音名  时长(毫秒)
 *     E5 120
 *     E5 120
 *     R  120        # R = 休止符
 *     C#5 200       # 带升号；降号写 Db5
 *
 * 音名范围 C0~B8，实际会夹到蜂鸣器能响的 100~8000Hz。
 * 时长夹到 20~2000ms。超过 BUZZER_MELODY_MAX 个音符的部分丢掉。
 *
 * @return ESP_OK / ESP_ERR_NOT_FOUND（文件打不开）/ ESP_ERR_INVALID_SIZE（一个音符都没解析出来）
 */
esp_err_t buzzer_melody_play_file(const char *path);

/**
 * @brief 同上，顺便把这首曲子总共多长（毫秒）带出来，界面上显示用
 *
 * @param out_ms  解析出来的总时长，可以为 NULL
 */
esp_err_t buzzer_melody_play_file_ex(const char *path, uint32_t *out_ms);

/**
 * @brief 限制后面每首曲子最多响多少毫秒（0 = 不限制，放完整首）
 *
 * 开机音乐只想听个开场，用这个掐在 3 秒。设了就一直是这个值，
 * 试听整首之前记得再调一次 0。
 */
void buzzer_melody_set_limit(uint32_t ms);

/** 还在一首曲子里没播完 */
bool buzzer_melody_busy(void);

/** 立刻停（正在响的那一下也停） */
void buzzer_melody_stop(void);

#endif /* BUZZER_H */