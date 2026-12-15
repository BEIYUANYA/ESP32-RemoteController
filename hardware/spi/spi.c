/**
 * @file spi.c
 * @brief SPI2 主机总线实现
 *
 * 使用 ESP-IDF spi_master 驱动。
 * MOSI/MISO/SCK 三根线接硬件 SPI2 控制器，CS/DC/RES 等外设特定引脚
 * 全部留给设备驱动自己配置（spics_io_num = -1 表示驱动不管 CS）。
 *
 * quadwp_io_num / quadhd_io_num = -1 表示不支持 Quad SPI 模式，
 * 本工程的 SPI 外设（TFT、nRF24、W25Q64）都是标准 SPI，不需要 Quad。
 *
 * SPI_DMA_CH_AUTO 让驱动自动分配 DMA 通道，SPI2 有自己独立的 DMA，
 * 和其他外设不冲突。
 */
#include "spi.h"
#include "esp_log.h"
#include "esp_check.h"
#include "pins.h"

static const char *TAG = "SPI";

esp_err_t spi_init(spi_host_device_t host)
{
    /* ---- SPI 总线配置 ----
     * max_transfer_sz = 4096 是 DMA 一次能处理的最大字节数，
     *   显示屏刷一行可能超过 4KB，驱动会自动分片。
     * quadwp/quadhd = -1 表示不启用 Quad SPI（本工程所有外设都是单线 SPI）。
     */
    spi_bus_config_t buscfg = {
        .mosi_io_num = SPI_MOSI_GPIO,
        .miso_io_num = SPI_MISO_GPIO,
        .sclk_io_num = SPI_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = SPI_MAX_TRANSFER_SZ,
    };

    /* ---- 初始化总线 ----
     * spi_bus_initialize() 会配置 GPIO + 启动 SPI 控制器 + 分配 DMA。
     * 后续设备通过 spi_bus_add_device() 挂到这条总线上。
     */
    ESP_RETURN_ON_ERROR(
        spi_bus_initialize(host, &buscfg, SPI_DMA_CH_AUTO),
        TAG, "bus init failed");

    ESP_LOGI(TAG, "SPI 初始化完成（MOSI=%d，MISO=%d，SCK=%d）",
             SPI_MOSI_GPIO, SPI_MISO_GPIO, SPI_SCK_GPIO);
    return ESP_OK;
}