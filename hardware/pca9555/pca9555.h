/**
 * @file pca9555.h
 * @brief PCA9555 16-bit I/O 扩展器驱动（I2C，地址 0x20）
 *
 * PCA9555 提供 16 个额外 GPIO（PA0~PA7 + PB0~PB7），通过 I2C 控制。
 *   每个端口可独立配置方向（输入/输出）、输出电平、输入极性。
 *   典型用途：扩展按键输入、LED 输出、模拟开关等。
 *
 *   地址 0x20（A0=A1=A2=GND），可通过硬件地址脚改 0x20~0x27。
 *
 *   寄存器映射：
 *     0x00 Input port 0  (PA 输入状态，只读)
 *     0x01 Input port 1  (PB 输入状态，只读)
 *     0x02 Output port 0 (PA 输出锁存，读/写)
 *     0x03 Output port 1 (PB 输出锁存，读/写)
 *     0x04 Polarity inversion 0
 *     0x05 Polarity inversion 1
 *     0x06 Configuration 0 (方向，1=输入 0=输出)
 *     0x07 Configuration 1
 *
 * 按键：遥控器左右两侧各 4 个，共 8 个，外部上拉，按下为低电平：
 *   左侧  L_LEFT=P04/PA4  L_UP=P05/PA5  L_DOWN=P06/PA6  L_RIGHT=P07/PA7
 *   右侧  R_LEFT=P10/PB0  R_DOWN=P11/PB1  R_UP=P12/PB2  R_RIGHT=P13/PB3
 *   驱动内部 10ms 轮询 + 30ms 消抖，按下瞬间打印一行日志。
 */
#ifndef PCA9555_H
#define PCA9555_H

#include "esp_err.h"
#include <stdint.h>

/** PCA9555 的 7-bit I2C 地址（A0=A1=A2=GND） */
#define PCA9555_I2C_ADDR    0x20
#define PCA9555_I2C_BUS     I2C_NUM_0

/** 端口编号 */
#define PCA9555_PORT_0   0   /* PA0~PA7 */
#define PCA9555_PORT_1   1   /* PB0~PB7 */

/**
 * @brief 初始化 PCA9555：挂载 I2C 设备，全部 16 脚配置为输入
 *
 * 依赖：I2C 总线必须先初始化（i2c_init()）。
 */
esp_err_t pca9555_init(void);

/** 写端口输出寄存器（port: 0/1） */
esp_err_t pca9555_write_port(uint8_t port, uint8_t val);
/** 读端口输入寄存器（port: 0/1） */
esp_err_t pca9555_read_port(uint8_t port, uint8_t *out);
/** 配置端口方向（1=输入，0=输出） */
esp_err_t pca9555_set_direction(uint8_t port, uint8_t dir_mask);

/**
 * @brief 一次读出 16 个引脚状态
 *
 * @param[out] state bit0~7 = PA0~PA7，bit8~15 = PB0~PB7（1=高，0=低）
 */
esp_err_t pca9555_read_inputs(uint16_t *state);

/**
 * @brief 启动按键扫描任务（10ms 轮询，30ms 消抖）
 *
 * 按下（电平由高变低）瞬间打印一行日志：
 *   I (12345) PCA9555: KEY PA4 PRESSED (PA=0xEF PB=0xFF)
 */
esp_err_t pca9555_key_scan_start(void);

#endif /* PCA9555_H */
