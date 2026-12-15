/**
 * @file fwupdate.h
 * @brief 从 SD 卡升级固件（U 盘放 bin → 开机提示 → 写进另一个 app 分区）
 *
 * 流程：
 *   设置 → USB DISK，L上 重启进 U 盘模式 → 电脑上把 build/ESP_yaokongqi.bin
 *   拷到 <卡>/firmware/ → 长按 L下 3 秒重启回普通模式 → 开机扫到这个 .bin
 *   就停在提示页，L上 确认后写进 ota_0 / ota_1 里当前没在跑的那个，
 *   esp_ota_set_boot_partition() 之后重启即可跑新固件。
 *
 * 分区表必须有 otadata + ota_0 + ota_1（见根目录 partitions.csv），
 * 所以第一次要串口烧录，之后才能走这条路。
 */
#ifndef FWUPDATE_H
#define FWUPDATE_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/** 卡上的固件目录，和 assets / config 并列 */
#define FWUPDATE_DIR  "/sdcard/firmware"

typedef struct {
    char     path[96];      /* 完整路径，改名时还要在后面拼 ".done" */
    char     name[64];      /* 文件名（给屏幕显示用） */
    char     version[33];   /* 镜像里 app 描述带的项目版本 */
    char     date[17];      /* 镜像的编译日期，如 "Nov  1 2026" */
    char     time[17];      /* 镜像的编译时间，如 "20:31:05" */
    uint32_t size;          /* 字节数 */
} fwupdate_info_t;

/**
 * @brief 扫卡上有没有待升级的固件
 *
 * 只看 FWUPDATE_DIR 里第一个 *.bin；会校验镜像头（0xE9 魔数 + app 描述
 * 魔数 + 项目名和当前固件一致），校验不过的当作没有。
 *
 * @param out 找到时填好
 * @return true = 找到且能用
 */
bool fwupdate_scan(fwupdate_info_t *out);

/**
 * @brief 把固件写进「另一个」app 分区并设为下次启动分区
 *
 * 同步阻塞（约 1.7MB，几秒）。progress 每写一块回调一次，pct 是 0~100。
 *
 * @return ESP_OK 表示写完 + 整包校验通过 + 启动分区已切好；此时调用方
 *         应该改名（fwupdate_mark_done）并重启。
 */
esp_err_t fwupdate_apply(const fwupdate_info_t *info,
                         void (*progress)(int pct, void *arg), void *arg);

/**
 * @brief 升级成功后把文件改名成 <name>.done，下次开机不再提示
 */
esp_err_t fwupdate_mark_done(const fwupdate_info_t *info);

#endif /* FWUPDATE_H */
