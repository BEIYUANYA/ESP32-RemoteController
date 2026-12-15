/**
 * @file logfile.h
 * @brief 把 ESP_LOG 的输出同时落一份到 SD 卡（每次开机一个 .log）
 *
 * 文件名：`<开机次数>_年月日_时分.log`
 *   - 开机时板子没有 RTC，时间约定从 2000-01-01 00:00:00 起算，
 *     所以没联网时文件就叫 `15_20000101_0000.log`；
 *   - SNTP 对时成功后 logfile_poll() 把文件名改成真实时间，
 *     例如 `15_20261031_1259.log`。
 *
 * 每行前面带墙钟时间戳 `YYYY-MM-DD HH:MM:SS `：没联网时按
 * 2000-01-01 00:00:00 + 开机时长走，对时后自动换成真实时间。
 *
 * 开机早期的日志（SD 还没挂上）先缓存在 RAM 里，建好文件后一次性补写。
 */
#ifndef LOGFILE_H
#define LOGFILE_H

#include <stdint.h>
#include <time.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** app_main 一开始就调：接管 ESP_LOG，此时日志先进 RAM 缓存 */
void logfile_install(void);

/** SD 卡挂载成功后调：建 /sdcard/logs 目录和本次开机的 .log，回放缓存 */
void logfile_begin(uint32_t boot_count);

/** UI 主循环每帧调一次：第一次拿到网络时间后把文件名改成 月日_时分 */
void logfile_poll(void);

/**
 * 关掉日志文件（保留 RAM 缓存，logfile_resume() 时补写）。
 *
 * 现在 U 盘模式是"开机二选一"，进该模式时 app_main 根本不会调 logfile_begin()，
 * 所以这两个接口目前没有调用者；保留给"运行期临时关日志"的场景用。
 */
void logfile_suspend(void);

/** 重新打开日志文件并补写暂停期间的缓存 */
void logfile_resume(void);

/** 当前日志文件路径；还没建好返回 ""（永远非 NULL） */
const char *logfile_path(void);

/**
 * @brief 删掉 /sdcard/logs 下的所有日志，然后用新的开机次数重开一个
 *
 * 「设置 → 清除开机次数」会连日志一起清，免得旧日志的数字对不上。
 * @return ESP_OK 表示新文件已经建好（哪怕一个旧文件都没删到）
 */
esp_err_t logfile_clear_all(uint32_t boot_count);

#ifdef __cplusplus
}
#endif

#endif /* LOGFILE_H */
