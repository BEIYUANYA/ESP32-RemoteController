/**
 * @file usb_msc.h
 * @brief USB 设备：只保留「U 盘模式」（MSC），USB CDC 已移除
 *
 * 日志/下载统一走 UART0 + CH340K，常驻不受复位影响。
 * 原生 USB（GPIO19/20）只在 U 盘模式下枚举成一个 MSC 设备。
 *
 * ⚠️ 运行期切换挂载点（MOUNT_APP ↔ MOUNT_USB）**已经废弃**，原因是死锁：
 *   esp_tinyusb 的 MSC 读回调不管当前挂在谁身上，都会拿 storage->mux_lock
 *   去读 SD 卡。电脑只要在探测这个卷（Windows 开机/插入时必做），就在和
 *   FatFs 抢同一根 SDMMC 总线，实测 READ(10) 30 秒超时；这时应用再调
 *   tinyusb_msc_set_storage_mount_point() 会 xSemaphoreTake(..., portMAX_DELAY)
 *   等同一个锁，UI 任务、日志、心跳全部卡死 —— 表现就是「进 U 盘页没反应，
 *   串口也不再出任何数据」。
 *
 * 现在改成**两种开机模式**，二选一，运行期不再切：
 *
 *   普通模式（默认）：**完全不装 TinyUSB**，
 *      SD 卡用 esp_vfs_fat 直接挂到 /sdcard，电脑在原生 USB 口上什么设备都看不到，
 *      也就没有任何 SCSI 探测去打搅 SD 卡。日志走 UART0/CH340。
 *
 *   U 盘模式：开机时读 NVS 里的标志，枚举成 **MSC-only** 设备并直接挂在电脑上，
 *      应用侧没有 /sdcard（字库/图标/日志都读不到），电脑能读写整张卡。
 *
 * 切换方式：UI 里设置标志 → esp_restart()，重启后就是另一个模式。
 * 用户感知是"进U盘页会重启一次"，换来的是不会再死锁、不会再写坏卡。
 */
#ifndef USB_MSC_H
#define USB_MSC_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/** /sdcard 是 tinyusb MSC 挂载 FATFS 的默认路径 */
#define USB_MSC_MOUNT_POINT  "/sdcard"

/** 按 NVS 里的标志启动：普通模式（/sdcard，无 USB）或 U 盘模式（MSC 交给电脑） */
esp_err_t usb_msc_start(void);

/** 本次开机是不是 U 盘模式（SD 卡在电脑手里，应用没有 /sdcard） */
bool usb_msc_is_usb_visible(void);

/** /sdcard 是否可用（普通模式且卡挂载成功） */
bool usb_msc_is_active(void);

bool usb_msc_is_started(void);

/** 卡容量 MB（两种模式下都取得到，读 CSD） */
uint32_t usb_msc_capacity_mb(void);

/** 下一次开机进 U 盘模式？/ 设置下一次开机的模式（写 NVS，需要重启生效） */
bool usb_msc_pc_mode_requested(void);
void usb_msc_set_pc_mode(bool on);

#endif /* USB_MSC_H */