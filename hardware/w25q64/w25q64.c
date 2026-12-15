/**
 * @file w25q64.c
 * @brief W25Q64 SPI Flash 实现
 *
 * 本文件目前只完成硬件初始化，读写/擦除命令留作 TODO。
 * W25Q64 的命令集（常用）：
 *   0x9F  JEDEC ID
 *   0x03  读数据
 *   0x02  页编程（256 字节）
 *   0x20  扇区擦除（4KB）
 *   0x52  块擦除（32KB）
 *   0xD8  块擦除（64KB）
 *   0xC7  整片擦除
 *   0x06  写使能（每次写/擦前必须先写使能）
 *   0x05  读状态寄存器（bit0=BUSY，写完擦完要等 BUSY=0）
 *
 * Flash 写入规则：
 *   - 只能从 1 写到 0，要先擦除才能把 0 变回 1
 *   - 擦除以扇区为单位（4KB），擦除后整片全 0xFF
 *   - 写之前必须先 0x06 写使能，写完自动关闭
 */
#include "w25q64.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "pins.h"
#include "spi.h"

static const char *TAG = "W25Q64";

/** SPI 设备句柄 */
static spi_device_handle_t flash_dev = NULL;

esp_err_t w25q64_init(void)
{
    /* ---- 1. 配置 CS GPIO ----
     * CS 是 W25Q64 专属，本组件自己管。
     *   CS 低有效，空闲时必须拉高。
     */
    gpio_config_t io_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
        .pin_bit_mask = (1ULL << W25Q64_CS_GPIO),
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io_conf), TAG, "gpio config failed");

    gpio_set_level(W25Q64_CS_GPIO, 1);

    /* ---- 2. 挂载 SPI 设备 ----
     * W25Q64 SPI MODE 0（CPOL=0, CPHA=0），标准 40MHz。
     *   某些批次的 W25Q64 40MHz 下不稳定，可以降到 26MHz。
     */
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = 40 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    ESP_RETURN_ON_ERROR(
        spi_bus_add_device(SPI_BUS_HOST, &dev_cfg, &flash_dev),
        TAG, "spi device add failed");

    ESP_LOGI(TAG, "W25Q64 初始化完成（片选=%d，40MHz）", W25Q64_CS_GPIO);
    return ESP_OK;
}

esp_err_t w25q64_read_jedec_id(uint32_t *out)
{
    /* TODO: 发 0x9F 命令，读 3 字节 JEDEC ID */
    *out = 0;
    return ESP_OK;
}

esp_err_t w25q64_read(uint32_t addr, uint8_t *buf, size_t len)
{
    /* TODO: 发 0x03 命令 + 24-bit 地址，然后读 len 字节 */
    return ESP_OK;
}

esp_err_t w25q64_page_program(uint32_t addr, const uint8_t *data, size_t len)
{
    /* TODO: 0x06 写使能 → 0x02 + 地址 + 数据 → 等 BUSY=0 */
    return ESP_OK;
}

esp_err_t w25q64_sector_erase(uint32_t addr)
{
    /* TODO: 0x06 写使能 → 0x20 + 地址 → 等 BUSY=0（典型耗时 50ms） */
    return ESP_OK;
}