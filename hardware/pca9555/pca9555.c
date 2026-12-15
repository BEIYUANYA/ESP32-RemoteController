/**
 * @file pca9555.c
 * @brief PCA9555 16-bit I/O 扩展器实现 + 按键扫描
 *
 * PCA9555 的 I2C 通信：
 *   写寄存器：START → 0x20(addr+W) → 寄存器地址 → 数据 → STOP
 *   读寄存器：START → 0x20(addr+W) → 寄存器地址 → RESTART → 0x21(addr+R) → 读 → STOP
 *
 * 所有 16 个引脚（PA0~7, PB0~7）共享同一个 I2C 设备，
 *   通过寄存器地址区分 PA 和 PB。
 *
 * 按键接法：外部上拉，按下接地（读到 0）。
 *   扫描任务 10ms 轮询一次，连续 3 次读到同一个电平才认账（30ms 消抖）。
 */
#include "pca9555.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c.h"

static const char *TAG = "PCA9555";

/* PCA9555 寄存器地址 */
#define REG_INPUT_0     0x00
#define REG_INPUT_1     0x01
#define REG_OUTPUT_0    0x02
#define REG_OUTPUT_1    0x03
#define REG_CONFIG_0    0x06
#define REG_CONFIG_1    0x07

/* 按键扫描参数 */
#define KEY_POLL_MS         10      /* 轮询周期 */
#define KEY_DEBOUNCE_CNT    3       /* 连续 3 次一致 = 30ms 消抖 */

/** I2C 设备句柄 */
static i2c_master_dev_handle_t s_dev = NULL;

/**
 * 按键表：遥控器左右两侧各 4 个按键，上下左右排列。
 * 引脚编号是 PCA9555 模块丝印（P04 = PA4，P10 = PB0）。
 *
 *   左手侧                右手侧
 *     L_UP   = P05/PA5      R_UP   = P12/PB2
 *     L_LEFT = P04/PA4      R_LEFT = P10/PB0
 *     L_DOWN = P06/PA6      R_DOWN = P11/PB1
 *     L_RIGHT= P07/PA7      R_RIGHT= P13/PB3
 *
 * 注意左右两张表的物理顺序不一样，别按索引套。
 */
typedef struct {
    uint8_t port;       /* 0=PA, 1=PB */
    uint8_t bit;        /* 0~7 */
    const char *name;
} key_desc_t;

static const key_desc_t s_keys[] = {
    /* 左：P04/P05/P06/P07 = PA4/PA5/PA6/PA7 */
    { PCA9555_PORT_0, 4, "L_LEFT  (P04/PA4)" },
    { PCA9555_PORT_0, 5, "L_UP    (P05/PA5)" },
    { PCA9555_PORT_0, 6, "L_DOWN  (P06/PA6)" },
    { PCA9555_PORT_0, 7, "L_RIGHT (P07/PA7)" },
    /* 右：P10/P11/P12/P13 = PB0/PB1/PB2/PB3 */
    { PCA9555_PORT_1, 0, "R_LEFT  (P10/PB0)" },
    { PCA9555_PORT_1, 1, "R_DOWN  (P11/PB1)" },
    { PCA9555_PORT_1, 2, "R_UP    (P12/PB2)" },
    { PCA9555_PORT_1, 3, "R_RIGHT (P13/PB3)" },
};

#define KEY_COUNT   (sizeof(s_keys) / sizeof(s_keys[0]))

/* ---------------- 底层寄存器访问 ---------------- */

static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), 100);
}

static esp_err_t reg_read(uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, val, 1, 100);
}

/* ---------------- 对外 API ---------------- */

esp_err_t pca9555_init(void)
{
    i2c_master_bus_handle_t bus = i2c_get_bus();
    if (bus == NULL) {
        ESP_LOGE(TAG, "I2C 总线没起来");
        return ESP_ERR_INVALID_STATE;
    }

    /* ---- 挂载 I2C 设备 ---- */
    if (s_dev == NULL) {
        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address  = PCA9555_I2C_ADDR,
            .scl_speed_hz    = 400000,
        };
        ESP_RETURN_ON_ERROR(
            i2c_master_bus_add_device(bus, &dev_cfg, &s_dev),
            TAG, "i2c add device failed");
    }

    /* ---- 全部 16 脚配置为输入（配置寄存器写 1 = 输入） ---- */
    ESP_RETURN_ON_ERROR(reg_write(REG_CONFIG_0, 0xFF), TAG, "config port0 failed");
    ESP_RETURN_ON_ERROR(reg_write(REG_CONFIG_1, 0xFF), TAG, "config port1 failed");

    /* ---- 读一次输入寄存器确认芯片在线 ---- */
    uint8_t p0 = 0, p1 = 0;
    ESP_RETURN_ON_ERROR(reg_read(REG_INPUT_0, &p0), TAG, "read port0 failed");
    ESP_RETURN_ON_ERROR(reg_read(REG_INPUT_1, &p1), TAG, "read port1 failed");

    ESP_LOGI(TAG, "初始化完成（地址=0x%02X，全部设成输入，PA=0x%02X PB=0x%02X）",
             PCA9555_I2C_ADDR, p0, p1);
    return ESP_OK;
}

esp_err_t pca9555_write_port(uint8_t port, uint8_t val)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return reg_write(port == PCA9555_PORT_0 ? REG_OUTPUT_0 : REG_OUTPUT_1, val);
}

esp_err_t pca9555_read_port(uint8_t port, uint8_t *out)
{
    if (s_dev == NULL || out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    return reg_read(port == PCA9555_PORT_0 ? REG_INPUT_0 : REG_INPUT_1, out);
}

esp_err_t pca9555_set_direction(uint8_t port, uint8_t dir_mask)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return reg_write(port == PCA9555_PORT_0 ? REG_CONFIG_0 : REG_CONFIG_1, dir_mask);
}

esp_err_t pca9555_read_inputs(uint16_t *state)
{
    if (s_dev == NULL || state == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t p0 = 0, p1 = 0;
    ESP_RETURN_ON_ERROR(reg_read(REG_INPUT_0, &p0), TAG, "read port0 failed");
    ESP_RETURN_ON_ERROR(reg_read(REG_INPUT_1, &p1), TAG, "read port1 failed");
    *state = (uint16_t)p0 | ((uint16_t)p1 << 8);
    return ESP_OK;
}

/* ---------------- 按键扫描任务 ---------------- */

static void key_scan_task(void *arg)
{
    bool     stable_pressed[KEY_COUNT] = { false };
    uint8_t  low_cnt[KEY_COUNT]        = { 0 };
    uint8_t  high_cnt[KEY_COUNT]       = { 0 };

    while (1) {
        uint16_t state;
        if (pca9555_read_inputs(&state) == ESP_OK) {
            uint8_t p0 = (uint8_t)(state & 0xFF);
            uint8_t p1 = (uint8_t)(state >> 8);

            for (size_t i = 0; i < KEY_COUNT; i++) {
                uint8_t idx = (uint8_t)(s_keys[i].port * 8 + s_keys[i].bit);
                bool raw_low = (((state >> idx) & 0x1) == 0);   /* 0 = 按下 */

                if (raw_low) {
                    if (low_cnt[i] < KEY_DEBOUNCE_CNT) {
                        low_cnt[i]++;
                    }
                    high_cnt[i] = 0;
                    if (low_cnt[i] >= KEY_DEBOUNCE_CNT && !stable_pressed[i]) {
                        stable_pressed[i] = true;
                        ESP_LOGI(TAG, "按键 %s 按下（PA=0x%02X PB=0x%02X）",
                                 s_keys[i].name, p0, p1);
                    }
                } else {
                    if (high_cnt[i] < KEY_DEBOUNCE_CNT) {
                        high_cnt[i]++;
                    }
                    low_cnt[i] = 0;
                    if (high_cnt[i] >= KEY_DEBOUNCE_CNT) {
                        stable_pressed[i] = false;
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(KEY_POLL_MS));
    }
}

esp_err_t pca9555_key_scan_start(void)
{
    if (s_dev == NULL) {
        ESP_LOGE(TAG, "请先调用 pca9555_init()");
        return ESP_ERR_INVALID_STATE;
    }
    if (xTaskCreate(key_scan_task, "pca9555_keys", 3072, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "按键扫描任务创建失败");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "按键扫描已启动（%u 个键，每 %dms 扫一次，消抖 %dms）",
             (unsigned)KEY_COUNT, KEY_POLL_MS, KEY_POLL_MS * KEY_DEBOUNCE_CNT);
    return ESP_OK;
}
