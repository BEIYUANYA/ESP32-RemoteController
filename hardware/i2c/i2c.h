/**
 * @file i2c.h
 * @brief I2C 主机总线初始化（新 i2c_master 驱动）
 *
 * 本组件只管**总线**初始化，不挂载任何设备。
 * 设备驱动（AT24C02 / BMI160 / PCA9555 等）自己通过 i2c_get_bus()
 * 拿到 bus 句柄后，调用 i2c_master_bus_add_device() 自行挂载。
 *
 * 设计理由：新 I2C 驱动中，设备频率是**每个设备单独指定**的，
 *   总线本身没有全局频率，所以总线组件只负责打开 SDA/SCL。
 */
#ifndef I2C_H
#define I2C_H

#include "esp_err.h"
#include "driver/i2c_master.h"

/** 使用 I2C_NUM_0，ESP32-S3 默认只有一个硬件 I2C 控制器 */
#define I2C_BUS_NUM         I2C_NUM_0

/**
 * 总线默认参考频率，给各设备驱动（AT24C02 / PCA9555）当参数用。
 * BMI160/IMU 类设备通常只跑 100kHz，由它们自己在 add_device 时指定。
 */
#define I2C_BUS_FREQ_HZ     400000

/**
 * @brief 初始化 I2C 主机总线
 *
 * SDA=GPIO9, SCL=GPIO10，启用内部上拉，支持 glitch 过滤。
 * 重复调用只打印警告不重新初始化。
 *
 * @return ESP_OK 成功，其他失败
 */
esp_err_t i2c_init(void);

/**
 * @brief 获取已初始化的 I2C master bus 句柄
 *
 * 设备驱动需要拿 bus 句柄自己挂载（i2c_master_bus_add_device），
 * 所以总线组件必须把句柄暴露出来。未初始化时返回 NULL。
 */
i2c_master_bus_handle_t i2c_get_bus(void);

#endif /* I2C_H */