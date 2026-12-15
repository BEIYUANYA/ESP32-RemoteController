/**
 * @file w25q64.h
 * @brief W25Q64 SPI Flash 驱动（SPI，内部管 CS GPIO）
 *
 * ⚠️ 第二版硬件已删除 W25Q64，本组件已从根 CMakeLists 移除、不参与构建。
 *    保留仅为历史参考；GPIO17 现为空闲。`W25Q64_CS_GPIO` 已不在 pins.h 中定义，
 *    若重新启用本组件，需自行补回引脚宏。
 *
 * 硬件连接：
 *   SPI2 总线（MOSI/SCK/MISO）由 spi_init() 初始化
 *   CS = GPIO17   片选（低有效），本组件自己管
 *
 * W25Q64 是 64Mbit（8MB）SPI NOR Flash，四线 SPI，
 *   标准时钟 40MHz，支持 Dual/Quad 模式（本驱动只用标准四线）。
 *   擦除粒度：扇区 4KB / 块 32KB / 块 64KB / 整片。
 *   写入粒度：页 256 字节（不能跨页自动翻页）。
 */
#ifndef W25Q64_H
#define W25Q64_H

#include "esp_err.h"
#include <stdint.h>

/**
 * @brief 初始化 W25Q64
 *
 * 配置 CS GPIO 为输出（初始高电平），挂载 SPI2 上的设备（40MHz, MODE 0）。
 * 依赖：SPI 总线必须先初始化（spi_init()）。
 */
esp_err_t w25q64_init(void);

/**
 * @brief 读取 JEDEC ID（制造商 + 设备型号）
 *
 * @param out  输出 24-bit JEDEC ID：[23:16]=制造商ID, [15:8]=内存类型, [7:0]=容量
 *   W25Q64FVSIG = 0xEF4017
 */
esp_err_t w25q64_read_jedec_id(uint32_t *out);

/**
 * @brief 从 Flash 读取数据
 * @param addr  24-bit 起始地址
 * @param buf   输出缓冲区
 * @param len   读取长度
 */
esp_err_t w25q64_read(uint32_t addr, uint8_t *buf, size_t len);

/**
 * @brief 页编程（最大 256 字节，不能跨页）
 * @param addr  24-bit 起始地址（必须是页对齐：addr % 256 == 0）
 * @param data  要写入的数据
 * @param len   写入长度（≤ 256）
 */
esp_err_t w25q64_page_program(uint32_t addr, const uint8_t *data, size_t len);

/**
 * @brief 扇区擦除（4KB）
 * @param addr  24-bit 起始地址（必须扇区对齐：addr % 4096 == 0）
 */
esp_err_t w25q64_sector_erase(uint32_t addr);

#endif /* W25Q64_H */