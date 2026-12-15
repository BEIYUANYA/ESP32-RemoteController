/**
 * @file bmi160.c
 * @brief BMI160 六轴 IMU ESP-IDF 5.x 驱动实现
 *
 * BMI160 寄存器布局（本目录 BMI160_规格书.pdf，Rev 0.8；章节号以该版为准）：
 *   0x00  CHIP_ID       返回 0xD1                              §2.11.1
 *   0x02  ERR_REG       错误标志，读到 0 才算配置合法            §2.11.2
 *   0x03  PMU_STATUS    各级电源状态，[5:4]=acc [1:0]=gyr        §2.11.3
 *   0x04~0x17 DATA      20 字节数据区：0x0C~0x11 acc、0x12~0x17 gyr
 *                       注意本板实测这两段是反的，见 bmi160.h 的说明
 *   0x20~0x21 TEMP             (2 bytes, 1/512 °C/LSB, 偏置 23 °C) §2.11.8
 *   0x40  ACC_CONF            [7]=acc_us [6:4]=acc_bwp [3:0]=acc_odr  §2.11.11
 *   0x41  ACC_RANGE           [3:0]=acc_range（只有 4 个合法值！）   §2.11.12
 *   0x42  GYRO_CONF           [6:4]=gyr_bwp [3:0]=gyr_odr            §2.11.13
 *   0x43  GYRO_RANGE          [2:0]=gyr_range                       §2.11.14
 *   0x7E  CMD                 写命令（软复位、挂起、恢复等）
 *
 * LSB 换算系数（数据手册 §1.3）：
 *   ±2g=16384, ±4g=8192, ±8g=4096, ±16g=2048 LSB/g
 *   ±125=262.4, ±250=131.2, ±500=65.6, ±1000=32.8, ±2000=16.4 LSB/°/s
 *   温度：512 LSB/°C，偏置 23 °C（§2.5.7）
 */

#include "bmi160.h"
#include "esp_check.h"       /* ESP_RETURN_ON_FALSE / ESP_RETURN_ON_ERROR */
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>            /* sqrtf / fabsf：自检要算模长 */
#include <stdlib.h>
#include <string.h>

static const char *TAG = "BMI160";

/** 单次 I²C 事务超时（毫秒）。绝不要用 -1（无限等待）：
 *  总线被拉低或器件掉线时会让整个任务永久卡死。 */
#define BMI160_I2C_TIMEOUT_MS    100

/** I²C 时钟频率。
 *
 *  本板 I²C0 的上拉是 R45/R46 = 10 kΩ。按 NXP UM10204 对上升沿的限制
 *  （400 kHz Fast-mode 要求 tr ≤ 300 ns，Rp(max) = tr / (0.8473 × Cb)）：
 *      Cb = 50 pF  → Rp(max) ≈ 7.1 kΩ
 *      Cb = 100 pF → Rp(max) ≈ 3.5 kΩ
 *  10 kΩ 只有总线电容 ≲35 pF（走线极短）时才满足 400 kHz，而杜邦线接出来的
 *  板子很容易超。上拉偏弱不会稳定失败，而是表现为偶发 NACK / 超时，
 *  最典型的是「开机扫描扫得到 0x68，随后初始化读 CHIP_ID 却超时」——
 *  因为扫描用的是 100 kHz，而设备句柄跑 400 kHz。
 *
 *  本工程每 100 ms 才读一次（12 字节 ≈ 900 µs），100 kHz 带宽绰绰有余，
 *  所以这里退到标准模式。若以后确实需要高速率采样，请先把上拉换到
 *  2.2~4.7 kΩ，再把这个值改成 400000。 */
#define BMI160_I2C_SPEED_HZ      100000

/* ---------------------------------------------------------------
 * BMI160 内部寄存器地址
 * ------------------------------------------------------------- */
#define BMI160_REG_CHIP_ID       0x00
/* 数据手册 §2.11.4 的标称布局。本板实测两段互换，初始化时会自检纠正，
 * 所以下面这两个宏只是「数据手册怎么说」，不是运行期实际用的地址。 */
#define BMI160_REG_ACCEL_X_L     0x0C
#define BMI160_REG_GYRO_X_L      0x12
#define BMI160_REG_TEMP_L        0x20
#define BMI160_REG_ACCEL_CONF    0x40
#define BMI160_REG_ACCEL_RANGE   0x41
#define BMI160_REG_GYRO_CONF     0x42
#define BMI160_REG_GYRO_RANGE    0x43
#define BMI160_REG_ERR_REG       0x02
#define BMI160_REG_PMU_STATUS    0x03
#define BMI160_REG_STATUS        0x1B
#define BMI160_REG_CMD           0x7E

#define BMI160_EXPECTED_CHIP_ID  0xD1

/** STATUS[7] = drdy_acc, STATUS[6] = drdy_gyr, STATUS[4] = cmd_rdy */
#define BMI160_STATUS_CMD_RDY    (1 << 4)

/**
 * 量程 → LSB 换算系数。
 *
 * 用 switch 而不是数组查表：量程的枚举值就是寄存器编码（2g=0x03、8g=0x08…），
 * 稀疏且不连续，拿去当下标必然越界；而按「灵敏度序号」排序的数组又容易被
 * 误当成寄存器值写回寄存器 —— 那正是本工程踩过的坑（见 bmi160.h 的枚举注释）。
 * switch 把「编码 → 系数」的对应关系写成显式的一张表，两边不会走散。
 *
 * 陀螺仪前三档容易记错：BMI160 的标定灵敏度是 262.4 / 131.2 / 65.6 LSB/°/s，
 * 而不是某些其它 IMU 惯用的 260 / 130 / 65。写错了角度积分会差 0.8% 左右。
 *
 * 非法取值要和芯片行为保持一致，否则换算又会对不上：ACC_RANGE 的非法值
 * 芯片回落到 ±2g（数据手册原文 "all other settings → 2g range"），
 * 所以 default 分支返回 16384。
 */
static float accel_lsb_per_g(bmi160_accel_range_t r)
{
    switch (r) {
    case BMI160_ACCEL_RANGE_4G:  return 8192.0f;
    case BMI160_ACCEL_RANGE_8G:  return 4096.0f;
    case BMI160_ACCEL_RANGE_16G: return 2048.0f;
    case BMI160_ACCEL_RANGE_2G:
    default:                     return 16384.0f;   /* 芯片对非法值也走这档 */
    }
}

static float gyro_lsb_per_dps(bmi160_gyro_range_t r)
{
    switch (r) {
    case BMI160_GYRO_RANGE_2000DPS: return 16.4f;
    case BMI160_GYRO_RANGE_1000DPS: return 32.8f;
    case BMI160_GYRO_RANGE_500DPS:  return 65.6f;
    case BMI160_GYRO_RANGE_125DPS:  return 262.4f;
    case BMI160_GYRO_RANGE_250DPS:
    default:                        return 131.2f;  /* 保留编码，取个折中默认 */
    }
}

/** 量程的「人类可读」值，仅用于打印 */
static int accel_range_g(bmi160_accel_range_t r)
{
    switch (r) {
    case BMI160_ACCEL_RANGE_4G:  return 4;
    case BMI160_ACCEL_RANGE_8G:  return 8;
    case BMI160_ACCEL_RANGE_16G: return 16;
    case BMI160_ACCEL_RANGE_2G:
    default:                     return 2;
    }
}

static int gyro_range_dps(bmi160_gyro_range_t r)
{
    switch (r) {
    case BMI160_GYRO_RANGE_2000DPS: return 2000;
    case BMI160_GYRO_RANGE_1000DPS: return 1000;
    case BMI160_GYRO_RANGE_500DPS:  return 500;
    case BMI160_GYRO_RANGE_125DPS:  return 125;
    case BMI160_GYRO_RANGE_250DPS:
    default:                        return 250;
    }
}

/* ---------------------------------------------------------------
 * 不透明设备结构
 * ------------------------------------------------------------- */
struct bmi160_dev_s {
    i2c_master_dev_handle_t dev;
    uint8_t                 addr;            /* 实际探测到的 7 位地址（0x68/0x69） */
    bmi160_accel_range_t    accel_range;     /* 缓存量程，换算时直接用 */
    bmi160_gyro_range_t     gyro_range;
    /* 实测出的数据寄存器起始地址（初始化自检后确定，可能不是数据手册的布局） */
    uint8_t                 accel_reg;
    uint8_t                 gyro_reg;
};

/* ---------------------------------------------------------------
 * 底层 I²C 读写封装
 * ------------------------------------------------------------- */
static esp_err_t reg_write(bmi160_handle_t imu, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(imu->dev, buf, 2, BMI160_I2C_TIMEOUT_MS);
}

/**
 * @brief 读若干字节寄存器。
 *
 * 必须用 i2c_master_transmit_receive()：它在写完寄存器地址后发**重复起始位**
 * 直接读，整个「定地址 + 读数据」是一次原子事务。
 *
 * 原来的写法是 transmit() 再 receive() 两次调用，中间插了 STOP + START。
 * BMI160 大多数情况能容忍，但这是两个独立事务，期间总线可能被同总线上的
 * 其它器件（本工程还有 PCA9685）或中断插入，属于不该有的时序缝隙。
 */
static esp_err_t reg_read(bmi160_handle_t imu, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(imu->dev, &reg, 1, data, len, BMI160_I2C_TIMEOUT_MS);
}

/**
 * @brief 写 CMD 寄存器，并先等待芯片可以接受新命令。
 *
 * 数据手册 §2.17.7 要求：写 CMD 前必须确认 STATUS.cmd_rdy (bit4) 为 1，
 * 否则上一条命令尚未执行完，新命令会被**静默丢弃**。
 *
 * 这里连续发 ACCEL_SUSP / GYRO_SUSP（以及后面的 ACCEL_NORMAL / GYRO_NORMAL）时，
 * 两次写之间只隔几十微秒，很容易丢掉第二条。丢掉 GYRO_NORMAL 的现象是
 * 陀螺仪读数恒为 0，且没有任何报错——这类问题极难定位，所以这里老老实实轮询。
 */
static esp_err_t cmd_write(bmi160_handle_t imu, uint8_t cmd)
{
    uint8_t status = 0;

    for (int i = 0; i < 20; i++) {            /* 最多等 ~20ms */
        esp_err_t err = reg_read(imu, BMI160_REG_STATUS, &status, 1);
        if (err != ESP_OK) {
            return err;
        }
        if (status & BMI160_STATUS_CMD_RDY) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (!(status & BMI160_STATUS_CMD_RDY)) {
        ESP_LOGW(TAG, "cmd_rdy 未置位，仍强行写入命令 0x%02X", cmd);
    }
    return reg_write(imu, BMI160_REG_CMD, cmd);
}

/* ---------------------------------------------------------------
 * 状态自检
 * ------------------------------------------------------------- */

/** PMU_STATUS 里每个 2-bit 电源状态字段 → 可读字符串 */
static const char *pmu_mode_str(uint8_t mode)
{
    switch (mode) {
    case 0:  return "挂起";
    case 1:  return "正常";
    case 2:  return "低功耗";
    case 3:  return "快速启动";
    default: return "?";
    }
}

esp_err_t bmi160_read_err_reg(bmi160_handle_t imu, uint8_t *err)
{
    ESP_RETURN_ON_FALSE(imu && err, ESP_ERR_INVALID_ARG, TAG, "参数无效");
    return reg_read(imu, BMI160_REG_ERR_REG, err, 1);
}

esp_err_t bmi160_read_pmu_status(bmi160_handle_t imu, uint8_t *status)
{
    ESP_RETURN_ON_FALSE(imu && status, ESP_ERR_INVALID_ARG, TAG, "参数无效");
    return reg_read(imu, BMI160_REG_PMU_STATUS, status, 1);
}

/* ---------------------------------------------------------------
 * 数据寄存器布局自检
 * ------------------------------------------------------------- */
/* read_axes 的实现在文件后半部分；这里要提前用它，先声明。 */
static esp_err_t read_axes(bmi160_handle_t imu, uint8_t start_reg,
                           int16_t *x, int16_t *y, int16_t *z);

#define BMI160_DETECT_SAMPLES   12
#define BMI160_DETECT_DELAY_MS  5

/** 判定哪一组六字节数据寄存器装的是加速度计。
 *
 *  判据只有一条：**静止刚体的加速度模长恒为 1 g**。陀螺仪静止时三轴趋近 0，
 *  换算成 g 之后模长也趋近 0，两者差着一个数量级，不存在模糊地带。
 *
 *  这个判据和寄存器地址无关，所以它比「数据手册说 0x0C 是加速度计」更接近事实：
 *  手册描述的是标准芯片，而手上这块板子（正品与否未知）实测是反的。
 *
 *  @param accel_reg  输出：实测的加速度计起始寄存器
 *  @param gyro_reg   输出：实测的陀螺仪起始寄存器
 *  @return ESP_OK 判定成功；ESP_ERR_NOT_FOUND 两组都不像重力（板子在剧烈运动，
 *          或加速度计确实坏了），此时调用方应沿用数据手册布局。
 */
static esp_err_t detect_data_map(bmi160_handle_t imu, uint8_t *accel_reg, uint8_t *gyro_reg)
{
    const uint8_t cand[2] = { BMI160_REG_ACCEL_X_L, BMI160_REG_GYRO_X_L };
    float mag[2] = { 0.0f, 0.0f };
    const float lsb = accel_lsb_per_g(imu->accel_range);
    int n = 0;

    for (int i = 0; i < BMI160_DETECT_SAMPLES; i++) {
        for (int c = 0; c < 2; c++) {
            int16_t x, y, z;
            esp_err_t err = read_axes(imu, cand[c], &x, &y, &z);
            if (err != ESP_OK) {
                return err;
            }
            mag[c] += sqrtf((float)x * x + (float)y * y + (float)z * z) / lsb;
        }
        n++;
        vTaskDelay(pdMS_TO_TICKS(BMI160_DETECT_DELAY_MS));
    }
    for (int c = 0; c < 2; c++) {
        mag[c] /= (float)n;
    }

    float d0 = fabsf(mag[0] - 1.0f);
    float d1 = fabsf(mag[1] - 1.0f);
    int pick = (d0 <= d1) ? 0 : 1;

    /* 阈值取得很松（±0.30 g）：只要求「明显更像重力」，不要求精确 —— 自检时
     * 手可能还扶着板子，读数本来就不会是标准的 1.000 g。 */
    if (fminf(d0, d1) > 0.30f) {
        ESP_LOGW(TAG, "布局自检不确定：0x%02X 组 %.3f g、0x%02X 组 %.3f g，均不像 1 g",
                 cand[0], mag[0], cand[1], mag[1]);
        return ESP_ERR_NOT_FOUND;
    }

    *accel_reg = cand[pick];
    *gyro_reg  = cand[1 - pick];
    ESP_LOGI(TAG, "布局自检：0x%02X 组 %.3f g、0x%02X 组 %.3f g → accel@0x%02X gyr@0x%02X",
             cand[0], mag[0], cand[1], mag[1], *accel_reg, *gyro_reg);
    if (*accel_reg != BMI160_REG_ACCEL_X_L) {
        ESP_LOGW(TAG, "本板数据寄存器与数据手册相反（手册：accel@0x0C），已按实测纠正");
    }
    return ESP_OK;
}

/* ---------------------------------------------------------------
 * 初始化
 * ------------------------------------------------------------- */
static bmi160_handle_t s_first_handle = NULL;

bmi160_handle_t bmi160_init(i2c_master_bus_handle_t bus, uint8_t addr_7bit)
{
    bmi160_handle_t imu = (bmi160_handle_t)calloc(1, sizeof(*imu));
    if (!imu) {
        ESP_LOGE(TAG, "calloc 失败");
        return NULL;
    }
    imu->addr = addr_7bit;

    /* 注册到 I²C bus。速率见 BMI160_I2C_SPEED_HZ 的说明（10 kΩ 上拉 → 100 kHz） */
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr_7bit,
        .scl_speed_hz    = BMI160_I2C_SPEED_HZ,
    };
    /* 变量名必须叫 ret：ESP_GOTO_ON_ERROR 宏内部写的就是 `ret = ...`，
     * 改名成别的（比如 err）会直接编译报错 'ret' undeclared。 */
    esp_err_t ret = i2c_master_bus_add_device(bus, &dev_cfg, &imu->dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "add_device 失败: %s", esp_err_to_name(ret));
        free(imu);
        return NULL;
    }

    /* 读 CHIP_ID 验证通信 —— 必须返回 0xD1 */
    uint8_t chip_id = 0;
    ret = reg_read(imu, BMI160_REG_CHIP_ID, &chip_id, 1);
    if (ret != ESP_OK || chip_id != BMI160_EXPECTED_CHIP_ID) {
        ESP_LOGE(TAG, "CHIP_ID 为 0x%02X，期望 0x%02X", chip_id, BMI160_EXPECTED_CHIP_ID);
        goto fail;
    }
    ESP_LOGI(TAG, "在 0x%02X 找到 BMI160", addr_7bit);

    /* 软复位。复位完成后 ACC/GYRO 自动回到 SUSPEND 状态 */
    ESP_GOTO_ON_ERROR(cmd_write(imu, BMI160_CMD_SOFT_RESET), fail, TAG, "软复位失败");
    vTaskDelay(pdMS_TO_TICKS(150));

    /* 改量程/ODR 必须在 SUSPEND 下做，否则配置可能不生效。
     * 这两条命令相隔很近，全靠 cmd_write 里的 cmd_rdy 轮询保证不被丢掉。 */
    ESP_GOTO_ON_ERROR(cmd_write(imu, BMI160_CMD_ACCEL_SUSP), fail, TAG, "加速度计挂起失败");
    ESP_GOTO_ON_ERROR(cmd_write(imu, BMI160_CMD_GYRO_SUSP),  fail, TAG, "陀螺仪挂起失败");

    imu->accel_range = BMI160_DEFAULT_ACCEL_RANGE;
    imu->gyro_range  = BMI160_DEFAULT_GYRO_RANGE;
    /* 先按数据手册布局，稍后由自检覆盖 */
    imu->accel_reg   = BMI160_REG_ACCEL_X_L;
    imu->gyro_reg    = BMI160_REG_GYRO_X_L;

    ESP_GOTO_ON_ERROR(reg_write(imu, BMI160_REG_ACCEL_RANGE, (uint8_t)imu->accel_range), fail, TAG, "设置加速度计量程失败");
    ESP_GOTO_ON_ERROR(reg_write(imu, BMI160_REG_GYRO_RANGE,  (uint8_t)imu->gyro_range),  fail, TAG, "设置陀螺仪量程失败");
    ESP_GOTO_ON_ERROR(reg_write(imu, BMI160_REG_ACCEL_CONF,  BMI160_DEFAULT_ACCEL_CONF), fail, TAG, "设置加速度计配置失败");
    ESP_GOTO_ON_ERROR(reg_write(imu, BMI160_REG_GYRO_CONF,   BMI160_DEFAULT_GYRO_CONF),  fail, TAG, "设置陀螺仪配置失败");

    /* 恢复 NORMAL 模式。陀螺仪从 SUSPEND 启动到输出有效数据约需 80ms
     * （数据手册 §2.12.2），原来只等 50ms 偏紧，这里放宽到 100ms。 */
    ESP_GOTO_ON_ERROR(cmd_write(imu, BMI160_CMD_ACCEL_NORMAL), fail, TAG, "加速度计切 normal 失败");
    ESP_GOTO_ON_ERROR(cmd_write(imu, BMI160_CMD_GYRO_NORMAL),  fail, TAG, "陀螺仪切 normal 失败");
    vTaskDelay(pdMS_TO_TICKS(100));

    /* 配置后的自检。这两条是排查「读数明显不对」时最该先看的东西：
     *   PMU_STATUS[5:4] 直接回答「加速度计有没有真的在跑」——若它还停在
     *     suspend，数据寄存器就是死的，读出来恒定不变；
     *   ERR_REG 非 0 说明芯片拒绝了某个配置组合（例如 acc_us=0 却把
     *     acc_bwp 设成 OSR4），此时数据寄存器内容未定义，而 I²C 不会报错。
     *
     * 但要记住这两个都正常**也不代表读数就是对的**：量程编码写错、数据
     * 寄存器读错地址，两者都不会让 ERR_REG 置位。本工程两种情况都遇到过，
     * 详见 bmi160.h 里的枚举注释与布局自检说明。 */
    uint8_t err = 0, pmu = 0;
    if (bmi160_read_err_reg(imu, &err) == ESP_OK &&
        bmi160_read_pmu_status(imu, &pmu) == ESP_OK) {
        ESP_LOGI(TAG, "状态：PMU_STATUS=0x%02X（acc=%s, gyr=%s），ERR_REG=0x%02X",
                 pmu, pmu_mode_str((pmu >> 4) & 0x03), pmu_mode_str(pmu & 0x03), err);
        if (err != 0) {
            ESP_LOGE(TAG, "ERR_REG 非 0：芯片拒绝了当前配置，数据寄存器内容未定义");
        }
        if (((pmu >> 4) & 0x03) != 0x01) {
            ESP_LOGW(TAG, "加速度计不在 normal 模式，读数可能恒定不变");
        }
        if ((pmu & 0x03) != 0x01) {
            ESP_LOGW(TAG, "陀螺仪不在 normal 模式，读数可能恒定不变");
        }
    }

#if BMI160_AUTO_DETECT_DATA_MAP
    /* 数据寄存器布局自检。必须在 NORMAL 模式且数据稳定之后做，否则读到的是
     * 复位后的死值。判定失败时保持数据手册布局并告警，不影响后续使用。 */
    uint8_t areg = 0, greg = 0;
    if (detect_data_map(imu, &areg, &greg) == ESP_OK) {
        imu->accel_reg = areg;
        imu->gyro_reg  = greg;
    }
#endif

    ESP_LOGI(TAG, "初始化完成：加速度计 ±%dg @%.0f LSB/g，陀螺仪 ±%d dps @%.0f LSB/dps",
             accel_range_g(imu->accel_range), accel_lsb_per_g(imu->accel_range),
             gyro_range_dps(imu->gyro_range), gyro_lsb_per_dps(imu->gyro_range));
    if (!s_first_handle) s_first_handle = imu;
    return imu;

fail:
    i2c_master_bus_rm_device(imu->dev);
    free(imu);
    return NULL;
}

void bmi160_deinit(bmi160_handle_t imu)
{
    if (!imu) return;
    if (s_first_handle == imu) s_first_handle = NULL;
    i2c_master_bus_rm_device(imu->dev);
    free(imu);
}

bmi160_handle_t bmi160_get_handle(void)
{
    return s_first_handle;
}

uint8_t bmi160_get_addr(bmi160_handle_t imu)
{
    return imu ? imu->addr : 0;
}

/* ---------------------------------------------------------------
 * 量程 / ODR 配置
 * ------------------------------------------------------------- */
esp_err_t bmi160_set_accel_range(bmi160_handle_t imu, bmi160_accel_range_t range)
{
    ESP_RETURN_ON_FALSE(imu, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");
    imu->accel_range = range;
    return reg_write(imu, BMI160_REG_ACCEL_RANGE, (uint8_t)range);
}

esp_err_t bmi160_set_gyro_range(bmi160_handle_t imu, bmi160_gyro_range_t range)
{
    ESP_RETURN_ON_FALSE(imu, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");
    imu->gyro_range = range;
    return reg_write(imu, BMI160_REG_GYRO_RANGE, (uint8_t)range);
}

esp_err_t bmi160_set_accel_conf(bmi160_handle_t imu, uint8_t odr_bw)
{
    ESP_RETURN_ON_FALSE(imu, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");
    return reg_write(imu, BMI160_REG_ACCEL_CONF, odr_bw);
}

esp_err_t bmi160_set_gyro_conf(bmi160_handle_t imu, uint8_t odr_bw)
{
    ESP_RETURN_ON_FALSE(imu, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");
    return reg_write(imu, BMI160_REG_GYRO_CONF, odr_bw);
}

esp_err_t bmi160_soft_reset(bmi160_handle_t imu)
{
    ESP_RETURN_ON_FALSE(imu, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");
    /* 走 cmd_write()：CMD 寄存器同样受 cmd_rdy 约束，直接写可能被静默丢弃
     * （README「CMD 寄存器写入前必须轮询 cmd_rdy」一节）。 */
    esp_err_t err = cmd_write(imu, BMI160_CMD_SOFT_RESET);
    vTaskDelay(pdMS_TO_TICKS(150));
    return err;
}

/* ---------------------------------------------------------------
 * 原始数据读取（BMI160 little-endian，低字节在前）
 * ------------------------------------------------------------- */
static esp_err_t read_axes(bmi160_handle_t imu, uint8_t start_reg, int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t raw[6];
    esp_err_t err = reg_read(imu, start_reg, raw, 6);
    if (err != ESP_OK) return err;
    *x = (int16_t)(raw[0] | (raw[1] << 8));
    *y = (int16_t)(raw[2] | (raw[3] << 8));
    *z = (int16_t)(raw[4] | (raw[5] << 8));
    return ESP_OK;
}

esp_err_t bmi160_read_accel_raw(bmi160_handle_t imu, int16_t *ax, int16_t *ay, int16_t *az)
{
    ESP_RETURN_ON_FALSE(imu && ax && ay && az, ESP_ERR_INVALID_ARG, TAG, "参数无效");
    return read_axes(imu, imu->accel_reg, ax, ay, az);
}

esp_err_t bmi160_read_gyro_raw(bmi160_handle_t imu, int16_t *gx, int16_t *gy, int16_t *gz)
{
    ESP_RETURN_ON_FALSE(imu && gx && gy && gz, ESP_ERR_INVALID_ARG, TAG, "参数无效");
    return read_axes(imu, imu->gyro_reg, gx, gy, gz);
}

/* ---------------------------------------------------------------
 * 物理单位换算（用缓存的量程做除法，省一次寄存器读取）
 * ------------------------------------------------------------- */
esp_err_t bmi160_read_accel_g(bmi160_handle_t imu, float *ax_g, float *ay_g, float *az_g)
{
    ESP_RETURN_ON_FALSE(imu, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");
    int16_t x, y, z;
    ESP_RETURN_ON_ERROR(bmi160_read_accel_raw(imu, &x, &y, &z), TAG, "读取加速度计原始值失败");
    float lsb = accel_lsb_per_g(imu->accel_range);
    *ax_g = x / lsb;
    *ay_g = y / lsb;
    *az_g = z / lsb;
    return ESP_OK;
}

esp_err_t bmi160_read_gyro_dps(bmi160_handle_t imu, float *gx_dps, float *gy_dps, float *gz_dps)
{
    ESP_RETURN_ON_FALSE(imu, ESP_ERR_INVALID_ARG, TAG, "句柄为 NULL");
    int16_t x, y, z;
    ESP_RETURN_ON_ERROR(bmi160_read_gyro_raw(imu, &x, &y, &z), TAG, "读取陀螺仪原始值失败");
    float lsb = gyro_lsb_per_dps(imu->gyro_range);
    *gx_dps = x / lsb;
    *gy_dps = y / lsb;
    *gz_dps = z / lsb;
    return ESP_OK;
}

esp_err_t bmi160_read_temperature(bmi160_handle_t imu, float *temp_c)
{
    ESP_RETURN_ON_FALSE(imu && temp_c, ESP_ERR_INVALID_ARG, TAG, "参数无效");
    uint8_t raw[2];
    esp_err_t err = reg_read(imu, BMI160_REG_TEMP_L, raw, 2);
    if (err != ESP_OK) return err;
    int16_t t_raw = (int16_t)(raw[0] | (raw[1] << 8));
    /* 数据手册 §2.5.7：灵敏度 512 LSB/°C，偏置 23 °C
     *     T = t_raw / 512 + 23
     * 注意别写成 /32768*100：那是把系数放大 1.5625 倍的错误版本，
     * 在 23 °C 附近偏差为零、越远离越大（0 °C 时读数会偏到 -13 °C），
     * 室温下随手一测反而看不出问题。 */
    *temp_c = t_raw / 512.0f + 23.0f;
    return ESP_OK;
}