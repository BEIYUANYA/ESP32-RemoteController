/**
 * @file bmi160.h
 * @brief BMI160 六轴 IMU（加速度计 + 陀螺仪）ESP-IDF 驱动接口
 *
 * 基于 ESP-IDF 5.x driver/i2c_master.h 重写。
 * BMI160 通过 I²C 与主机通信，地址由 SA0/SDO 脚决定：
 *   SA0/SDO = GND    -> 0x68   (默认)
 *   SA0/SDO = VDDIO  -> 0x69
 * 方向就是「接地取小地址」，和 BMP280 的 0x76/0x77 是同一套规则。
 * 拿不准时不必猜：main() 会先试 0x69 再试 0x68，成功的那条会打印
 * "Found BMI160 at 0xXX"。
 *
 * 用法：
 *     bmi160_handle_t imu = bmi160_init(bus, 0x69);   地址也可能是 0x68
 *     if (imu) {
 *         bmi160_set_accel_range(imu, BMI160_ACCEL_RANGE_8G);
 *         bmi160_set_gyro_range (imu, BMI160_GYRO_RANGE_1000DPS);
 *         while (1) {
 *             float ax, ay, az, gx, gy, gz;
 *             bmi160_read_accel_g  (imu, &ax, &ay, &az);
 *             bmi160_read_gyro_dps (imu, &gx, &gy, &gz);
 *             vTaskDelay(pdMS_TO_TICKS(10));
 *         }
 *     }
 */

#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** BMI160 设备句柄，不透明类型 */
typedef struct bmi160_dev_s *bmi160_handle_t;

/** 加速度计量程配置。
 *
 *  ★ 枚举值就是 ACC_RANGE(0x41) 的**原始寄存器编码**，不是灵敏度数组下标。
 *    数据手册 §2.11.12 只定义了四个合法值 0b0011 / 0b0101 / 0b1000 / 0b1100，
 *    并明确写着 **"all other settings → 2g range"**：写别的值不报错、
 *    ERR_REG 也不置位，芯片只是静默用 ±2g 跑。
 *
 *    所以「写 8g、却按 8g 的系数换算」是一种**完全静默**的故障：
 *    I²C 正常、CHIP_ID 正常、ERR_REG 为 0，只是所有加速度读数偏小 4 倍
 *    （静止时模长显示 0.25 g 而不是 1 g）。本工程踩过这个坑。 */
typedef enum {
    BMI160_ACCEL_RANGE_2G  = 0x03,   /**< ±2g  , 16384 LSB/g */
    BMI160_ACCEL_RANGE_4G  = 0x05,   /**< ±4g  ,  8192 LSB/g */
    BMI160_ACCEL_RANGE_8G  = 0x08,   /**< ±8g  ,  4096 LSB/g */
    BMI160_ACCEL_RANGE_16G = 0x0C,   /**< ±16g ,  2048 LSB/g */
} bmi160_accel_range_t;

/** 陀螺仪量程配置。
 *
 *  ★ 同理，枚举值就是 GYR_RANGE(0x43) 的原始编码：0b000=±2000°/s … 0b100=±125°/s。
 *    注意**量程越大、编码越小**，顺序与直觉相反 —— 这是最容易被写成
 *    「按 125/250/500/1000/2000 顺次编号」的地方。那样写的话，想选 1000°/s
 *    实际写入 0x03 = ±250°/s，而换算仍按 1000°/s 除，读数整体**偏大 4 倍**。
 *    本工程同时踩到了这个和上面那个，正好互相掩盖了一部分。 */
typedef enum {
    BMI160_GYRO_RANGE_2000DPS = 0x00,   /**< ±2000°/s , 16.4 LSB/°/s */
    BMI160_GYRO_RANGE_1000DPS = 0x01,   /**< ±1000°/s , 32.8 LSB/°/s */
    BMI160_GYRO_RANGE_500DPS  = 0x02,   /**< ±500°/s  , 65.6 LSB/°/s */
    BMI160_GYRO_RANGE_250DPS  = 0x03,   /**< ±250°/s  , 131.2 LSB/°/s */
    BMI160_GYRO_RANGE_125DPS  = 0x04,   /**< ±125°/s  , 262.4 LSB/°/s */
} bmi160_gyro_range_t;

/** 测量模式 CMD 寄存器值 */
#define BMI160_CMD_SOFT_RESET    0xB6
#define BMI160_CMD_ACCEL_NORMAL  0x11
#define BMI160_CMD_ACCEL_SUSP    0x10
#define BMI160_CMD_GYRO_NORMAL   0x15
#define BMI160_CMD_GYRO_SUSP     0x14

/** 默认配置：8g + 1000°/s + 高 ODR */
#define BMI160_DEFAULT_ACCEL_RANGE  BMI160_ACCEL_RANGE_8G
#define BMI160_DEFAULT_GYRO_RANGE   BMI160_GYRO_RANGE_1000DPS

/* CONF 寄存器格式：[7:4] = bwp（带宽 / 滤波模式），[3:0] = odr（输出数据率）
 * acc_bwp / gyr_bwp: 0=OSR4  1=OSR2  2=NORMAL
 * acc_odr: 0x06=25Hz … 0x0A=400Hz  0x0B=800Hz  0x0C=1600Hz
 * gyr_odr: 0x06=25Hz … 0x0A=400Hz  0x0B=800Hz  0x0C=1600Hz  0x0D=3200Hz
 *
 * ★ ODR 与 BW **不是随便配的**。Bosch 官方 SensorAPI 里有个专门的错误码
 *   BMI160_E_ACCEL_ODR_BW_INVALID，就是用来拒绝非法组合的；数据手册也写明
 *   「配置寄存器里的非法设置会让 ERR_REG 置位，**且数据寄存器内容未定义**」。
 *
 *   本工程原来用的是 acc_bwp=OSR4 + acc_odr=1600 Hz（0x0C）。实测现象是
 *   **陀螺仪读数完全正常、加速度计三轴却恒在 0 附近**（模长约 0.02 g，
 *   而静止刚体的加速度模长只能是 1 g）—— 正是「数据未定义」的样子。
 *   改成 NORMAL 滤波模式后恢复正常。
 *
 *   教训：配置值能写进寄存器、且不报错，不等于组合合法。判据是 ERR_REG。
 *   400 Hz 对上层 100 Hz 的读取节奏有 4 倍余量，够用。 */
#define BMI160_DEFAULT_ACCEL_CONF   0x2A   /* acc_bwp=NORMAL, acc_odr=400 Hz */
#define BMI160_DEFAULT_GYRO_CONF    0x2A   /* gyr_bwp=NORMAL, gyr_odr=400 Hz */

/* ---------------------------------------------------------------
 * 数据寄存器地址自检
 * -------------------------------------------------------------
 * 数据手册（含本目录下的规格书）写明 0x0C~0x11 是加速度计、0x12~0x17 是陀螺仪。
 * 但本工程这块板子的实测结果**恰好相反**：
 *
 *   0x12~0x17 的六字节，按 ±2g 换算 → (0.02, 0.03, -1.00) g，模长 1.007 g
 *   0x0C~0x11 的六字节，按 ±250°/s 换算 → 各轴都在 ±2 °/s 以内
 *
 * 取多帧分别算平均模长，0x12 那组稳定在 1 g 附近（四次独立采样分别得到
 * 1.039 / 1.008 / 1.011 / 1.007 g），0x0C 那组稳定在 0 附近。静止刚体的
 * 加速度模长**只能是 1 g**，陀螺仪静止时也只能是 0 —— 这个判据与寄存器
 * 地址无关，所以它比数据手册的断言更可信。
 *
 * 因此初始化时做一次自检，实测哪组像重力就把哪组当加速度计，结果写进句柄
 * 并打印出来。这样即使是标准布局的 BMI160 也不会受影响（自检会选回 0x0C）。
 *
 * 设为 0 可跳过自检、强制使用数据手册的布局。
 */
#define BMI160_AUTO_DETECT_DATA_MAP  1

/* ---------------------------------------------------------------
 * 公共 API
 * ------------------------------------------------------------- */

/**
 * @brief 初始化 BMI160 并注册到指定的 I²C master bus
 *
 * 内部流程：软复位 → 等复位完成 → 挂起 ACC/GYRO →
 * 配置默认量程和 ODR → 恢复普通模式。
 * I²C bus 本身由调用方初始化（一个 bus 上可以挂多个设备）。
 *
 * @param bus       已初始化的 I²C master bus 句柄
 * @param addr_7bit 7-bit I²C 地址，通常是 0x69（SA0=GND）或 0x68（SA0=3V3）
 * @return 设备句柄，失败返回 NULL
 */
bmi160_handle_t bmi160_init(i2c_master_bus_handle_t bus, uint8_t addr_7bit);

/**
 * @brief 从 bus 中移除 BMI160 设备并释放内存
 */
void bmi160_deinit(bmi160_handle_t imu);

/** 返回本工程第一个创建的 BMI160 句柄（通常也是唯一一个）；还没 init 返回 NULL */
bmi160_handle_t bmi160_get_handle(void);

/** 实际探测到的 7 位 I2C 地址（0x68/0x69）；句柄为空返回 0 */
uint8_t bmi160_get_addr(bmi160_handle_t imu);

/** 设置加速度计量程 */
esp_err_t bmi160_set_accel_range(bmi160_handle_t imu, bmi160_accel_range_t range);

/** 设置陀螺仪量程 */
esp_err_t bmi160_set_gyro_range(bmi160_handle_t imu, bmi160_gyro_range_t range);

/**
 * @brief 设置加速度计输出数据率和带宽
 * @param odr_bw 组合值，格式 [7:4]=BW, [3:0]=ODR
 */
esp_err_t bmi160_set_accel_conf(bmi160_handle_t imu, uint8_t odr_bw);

/** 设置陀螺仪输出数据率和带宽 */
esp_err_t bmi160_set_gyro_conf(bmi160_handle_t imu, uint8_t odr_bw);

/** 软复位整个芯片（需要 150ms 恢复） */
esp_err_t bmi160_soft_reset(bmi160_handle_t imu);

/**
 * @brief 读取错误寄存器 ERR_REG (0x02)，0 表示当前无错误
 *
 * 芯片**不会**在配置非法时返回 I²C 错误——它只是把 ERR_REG 置位，然后让
 * 数据寄存器输出未定义的内容。所以「能读到 CHIP_ID」并不代表配置合法，
 * 排查「读数明显不对」时应当先看这里。
 */
esp_err_t bmi160_read_err_reg(bmi160_handle_t imu, uint8_t *err);

/**
 * @brief 读取电源管理状态 PMU_STATUS (0x03)
 *
 * 位域（数据手册 §2.4）：[7:6]=mag、[5:4]=acc、[1:0]=gyr，
 * 每个 2-bit 字段 0=suspend、1=normal、2=low power、3=fast start-up。
 * 想知道「加速度计到底有没有在跑」时看 [5:4]。
 */
esp_err_t bmi160_read_pmu_status(bmi160_handle_t imu, uint8_t *status);

/** 读取原始加速度数据 */
esp_err_t bmi160_read_accel_raw(bmi160_handle_t imu, int16_t *ax, int16_t *ay, int16_t *az);

/** 读取原始陀螺仪数据 */
esp_err_t bmi160_read_gyro_raw(bmi160_handle_t imu, int16_t *gx, int16_t *gy, int16_t *gz);

/** 读取加速度并转换为物理单位 g */
esp_err_t bmi160_read_accel_g(bmi160_handle_t imu, float *ax_g, float *ay_g, float *az_g);

/** 读取角速度并转换为物理单位 °/s */
esp_err_t bmi160_read_gyro_dps(bmi160_handle_t imu, float *gx_dps, float *gy_dps, float *gz_dps);

/**
 * @brief 读取芯片内部温度（单位 °C）
 *
 * 灵敏度 512 LSB/°C，偏置 23 °C，分辨率约 0.002 °C。
 * 注意这是**芯片结温**，不是环境温度：静止时通常比室温高几度，
 * 不能当温度计用，只适合做温漂参考。
 */
esp_err_t bmi160_read_temperature(bmi160_handle_t imu, float *temp_c);

#ifdef __cplusplus
}
#endif