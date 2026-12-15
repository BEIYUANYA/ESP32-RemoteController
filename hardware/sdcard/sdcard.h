/**
 * @file sdcard.h
 * @brief SD 卡 SDMMC 底层 + FATFS 挂载（两种模式互斥）
 *
 * 本组件提供两种独立的初始化路径，根据上层是否需要 USB MSC 来选：
 *
 *   路径 A —— USB MSC 模式（推荐）：
 *     sdcard_init_raw()  →  只初始化 SDMMC 硬件层
 *     usb_msc_init(card) →  tinyusb MSC 接管 FATFS + USB 驱动
 *     优点：插 Type-C 变 U 盘
 *
 *   路径 B —— 纯 FATFS 模式（无 USB MSC）：
 *     sdcard_mount_fatfs("/sdcard", &card)  → 一体化，内部自己 init SDMMC + 挂 FATFS
 *     简单粗暴，不需要 tinyusb
 *
 *  两个路径**不能同时用**——FATFS 只能有一个管理者。
 */
#ifndef SDCARD_H
#define SDCARD_H

#include "esp_err.h"
#include "driver/sdmmc_host.h"
#include "sdmmc_cmd.h"

/**
 * @brief 只初始化 SDMMC 底层硬件，不挂载 FATFS
 *
 * 适用于 USB MSC 模式：上层 usb_msc_init() 会接管 FATFS。
 *
 * @param out_card  输出的 SD 卡句柄（caller 负责后续传递）
 * @return ESP_OK 成功，其他失败
 */
esp_err_t sdcard_init_raw(sdmmc_card_t **out_card);

/**
 * @brief 一体化初始化：SDMMC + FATFS 自动挂载
 *
 * 适用于不需要 USB MSC 的场景。内部调用 esp_vfs_fat_sdmmc_mount()，
 * 会自己 init SDMMC 主机和 slot，外部不用再调 sdcard_init_raw()。
 *
 * @param mount_point  挂载路径，如 "/sdcard"
 * @param out_card     可选，输出卡句柄（不需要可传 NULL）
 * @return ESP_OK 成功，其他失败
 */
esp_err_t sdcard_mount_fatfs(const char *mount_point, sdmmc_card_t **out_card);

#endif /* SDCARD_H */