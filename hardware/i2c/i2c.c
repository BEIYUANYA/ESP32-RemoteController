/**
 * @file i2c.c
 * @brief I2C 主机总线实现
 *
 * 使用 ESP-IDF 5.x 的新 i2c_master 驱动（旧 i2c_master_driver.h 已弃用）。
 * 相比旧驱动，新驱动把"总线"和"设备"分离更清晰：
 *   - i2c_new_master_bus()       → 初始化总线（SDA/SCL 引脚、时钟源）
 *   - i2c_master_bus_add_device() → 挂载具体设备（地址、频率）
 *
 * 这样一条 I2C 总线可以挂多个设备，每个设备独立指定频率。
 */
#include "i2c.h"
#include "esp_log.h"
#include "esp_check.h"
#include "pins.h"

static const char *TAG = "I2C";

/** 全局总线句柄，i2c_get_bus() 返回这个 */
static i2c_master_bus_handle_t s_bus = NULL;

esp_err_t i2c_init(void)
{
    /* 重复调用保护 */
    if (s_bus != NULL) {
        ESP_LOGW(TAG, "总线已经初始化过了，跳过");
        return ESP_OK;
    }

    /* ---- 总线配置 ----
     * clk_source = I2C_CLK_SRC_DEFAULT 让驱动自动选合适的时钟源；
     * glitch_ignore_cnt = 7 是 glitch 滤波器能滤除的最小脉冲宽度，
     *   I2C 标准要求 <300ns 的毛刺要被滤掉，7 个 APB 周期约 200ns。
     * flags.enable_internal_pullup = true 启用内部上拉，
     *   省掉外部 4.7kΩ 上拉电阻（但线长 >10cm 或多设备时建议外部补）。
     */
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = I2C_BUS_NUM,
        .sda_io_num        = I2C_SDA_GPIO,
        .scl_io_num        = I2C_SCL_GPIO,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority     = 0,
        .trans_queue_depth = 0,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_bus), TAG, "new master bus failed");

    ESP_LOGI(TAG, "I2C 初始化完成（SDA=%d，SCL=%d，使用新版 i2c_master 驱动）",
             I2C_SDA_GPIO, I2C_SCL_GPIO);
    return ESP_OK;
}

i2c_master_bus_handle_t i2c_get_bus(void)
{
    return s_bus;
}