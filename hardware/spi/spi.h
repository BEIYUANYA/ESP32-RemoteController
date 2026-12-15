/**
 * @file spi.h
 * @brief SPI2 主机总线初始化
 *
 * 本组件只管**总线**初始化（MOSI/MISO/SCK 三根线）。
 * 设备驱动（TFT / nRF24 / W25Q64）自己调用 spi_bus_add_device() 挂载，
 *   它们的 CS/DC/RES 等 GPIO 也由各设备驱动自行配置。
 *
 * 这是"总线与设备分离"原则的体现——总线只管 MOSI/MISO/SCK，
 *   其他所有外设特定引脚都在设备驱动内部处理。
 */
#ifndef SPI_H
#define SPI_H

#include "esp_err.h"
#include "driver/spi_master.h"

/** 使用硬件 SPI2（SPI2_HOST），ESP32-S3 有 SPI2/SPI3 两个控制器 */
#define SPI_BUS_HOST        SPI2_HOST

/** 最大单次传输长度 4KB。
 *  这个值直接决定 SPI 驱动每次事务要向内部 RAM 申请多大的 DMA 私有缓冲
 *  （spi_master 的 setup_priv_desc() 会按 max_transfer_sz 申请 RX/TX）。
 *  原来是 8192，内部 RAM 被压紧时（页面/缓存占满）会偶发
 *  `E spi_master: setup_dma_priv_buffer: Failed to allocate priv RX buffer`，
 *  nrf24 的 spi_device_polling_transmit 拿到空描述符直接 panic 重启。
 *  降到 4096 后需求减半，内部 RAM 余量足够，传输变慢可忽略（TFT 分块同步降到 4KB）。 */
#define SPI_MAX_TRANSFER_SZ 4096

/**
 * @brief 初始化 SPI 主机总线
 *
 * MOSI=GPIO11, MISO=GPIO13, SCK=GPIO12，DMA 通道自动分配。
 *
 * @param host  要初始化的 SPI 控制器，通常传 SPI2_HOST
 * @return ESP_OK 成功，其他失败
 */
esp_err_t spi_init(spi_host_device_t host);

#endif /* SPI_H */