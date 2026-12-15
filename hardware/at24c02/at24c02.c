#include "at24c02.h"
#include "i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <limits.h>

#define TAG "AT24C02"
#define DEV_ADDR 0x50
#define BOOT_COUNT_ADDR 0x00
#define BOOT_MAGIC 0xA5A5A5A5

/* 一页 8 字节；写周期最大 10ms（见 AT24C02说明.md） */
#define AT24C02_PAGE        8
#define AT24C02_READY_MS    30      /* 等写周期完成的上限，10ms 的 3 倍余量 */

static i2c_master_dev_handle_t s_dev = NULL;
static uint32_t s_boot_count = 0;
static bool s_available = false;

esp_err_t at24c02_init(void)
{
    i2c_master_bus_handle_t bus = i2c_get_bus();
    if (!bus) {
        ESP_LOGE(TAG, "i2c bus not ready");
        return ESP_ERR_INVALID_STATE;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = DEV_ADDR,
        .scl_speed_hz = 100000,
    };

    esp_err_t err = i2c_master_bus_add_device(bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add device failed: 0x%x", err);
        return err;
    }

    /* 开机第一次读必须确认稳定：I2C 刚上电/上次写周期没走完时可能瞬时空读
     * （全 0xFF 或全 0x00）。以前把这种值当“空白 EEPROM”，随后写入
     * magic+1，把累计开机次数直接覆盖成 1。连读两次一致才采信。 */
    uint8_t buf[8] = {0};
    uint8_t chk[8] = {0};
    bool stable = false;
    for (int i = 0; i < 5; i++) {
        err = at24c02_read(0, buf, 8);
        if (err == ESP_OK && at24c02_read(0, chk, 8) == ESP_OK &&
            memcmp(buf, chk, 8) == 0) {
            stable = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (!stable) {
        ESP_LOGW(TAG, "read failed/unstable — EEPROM not present, boot count disabled");
        s_available = false;
        s_boot_count = 0;
        return ESP_OK;
    }

    if (buf[0] == 0xFF && buf[1] == 0xFF) {
        ESP_LOGI(TAG, "blank EEPROM, first boot");
        s_available = true;
        s_boot_count = 0;
        return ESP_OK;
    }

    uint32_t magic;
    memcpy(&magic, buf, 4);
    memcpy(&s_boot_count, buf + 4, 4);

    if (magic != BOOT_MAGIC) {
        ESP_LOGW(TAG, "no magic (got 0x%08lx), reset boot count", (unsigned long)magic);
        s_boot_count = 0;
    } else {
        ESP_LOGI(TAG, "boot count from EEPROM: %lu", (unsigned long)s_boot_count);
    }
    s_available = true;
    return ESP_OK;
}

esp_err_t at24c02_read(uint16_t addr, uint8_t *buf, size_t len)
{
    if (!s_dev) return ESP_ERR_INVALID_STATE;
    uint8_t reg = (uint8_t)(addr & 0xFF);
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, len, 100);
}

/* 芯片在内部写周期（最大 10ms）里不回 ACK。发一次起始+地址，有 ACK 就是写完了。
 * 这比「大概延 5ms」靠谱得多，也不依赖 tick 频率。 */
static bool eeprom_ready(void)
{
    uint8_t reg = 0, dummy = 0;
    return i2c_master_transmit_receive(s_dev, &reg, 1, &dummy, 1, 20) == ESP_OK;
}

static void eeprom_wait_ready(void)
{
    int64_t t0 = esp_timer_get_time();
    while ((esp_timer_get_time() - t0) < (int64_t)AT24C02_READY_MS * 1000) {
        if (eeprom_ready()) return;
        vTaskDelay(1);              /* HZ=100 ⇒ 1 tick = 10ms */
    }
    ESP_LOGW(TAG, "等写周期超时（%d ms）", AT24C02_READY_MS);
}

/* 注意：AT24C02 的页是 8 字节，一次写**不能跨页**——地址计数器到页尾会自动
 * 绕回本页页首，超出的字节会覆盖本页前面的数据。调用方要自己保证
 * 「起始地址 + len」落在同一页内（例如整块 8 字节从页首开始写）。
 *
 * 这里顺便把历史上最坑的一个坑填了：原来的收尾是 vTaskDelay(pdMS_TO_TICKS(5))，
 * 而 CONFIG_FREERTOS_HZ=100 ⇒ pdMS_TO_TICKS(5)==0 ⇒ 等于没延时。calib_save()
 * 连写 7 页，第 2 页起全部撞在上一页的写周期里被 NACK，下次开机 CRC 不过就
 * 回默认值——这就是「校准值、蜂鸣器设置经常掉」的根因。 */
esp_err_t at24c02_write(uint16_t addr, const uint8_t *buf, size_t len)
{
    if (!s_dev || buf == NULL) return ESP_ERR_INVALID_STATE;
    if (len == 0) return ESP_OK;
    if (len > AT24C02_PAGE) {
        ESP_LOGE(TAG, "写 0x%02X 长 %u 超过一页，拒绝", (unsigned)addr, (unsigned)len);
        return ESP_ERR_INVALID_SIZE;
    }
    if ((addr % AT24C02_PAGE) + len > AT24C02_PAGE) {
        ESP_LOGE(TAG, "写 0x%02X 长 %u 会跨页（页内偏移 %u），拒绝",
                 (unsigned)addr, (unsigned)len, (unsigned)(addr % AT24C02_PAGE));
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t packet[AT24C02_PAGE + 1];
    packet[0] = (uint8_t)(addr & 0xFF);
    memcpy(packet + 1, buf, len);

    /* 上一笔的写周期没走完就发下一笔必被 NACK，先等它清掉 */
    eeprom_wait_ready();

    for (int attempt = 0; attempt < 2; attempt++) {
        esp_err_t ret = i2c_master_transmit(s_dev, packet, len + 1, 200);
        if (ret == ESP_OK) {
            eeprom_wait_ready();
            uint8_t chk[AT24C02_PAGE] = { 0 };
            if (at24c02_read(addr, chk, len) == ESP_OK && memcmp(chk, buf, len) == 0) {
                return ESP_OK;
            }
            ESP_LOGW(TAG, "写 0x%02X 回读不符（第 %d 次）", (unsigned)addr, attempt + 1);
        } else {
            ESP_LOGW(TAG, "写 0x%02X 失败 0x%x（第 %d 次）",
                     (unsigned)addr, ret, attempt + 1);
        }
        eeprom_wait_ready();
        vTaskDelay(1);
    }

    ESP_LOGE(TAG, "写 0x%02X 最终失败，数据没存进去", (unsigned)addr);
    return ESP_FAIL;
}

static void at24c02_increment_boot(void)
{
    if (s_boot_count < UINT32_MAX) {
        s_boot_count++;
    }
    ESP_LOGI(TAG, "boot count -> %lu", (unsigned long)s_boot_count);

    if (!s_available) {
        ESP_LOGW(TAG, "EEPROM not available, boot count NOT saved");
        return;
    }

    uint8_t buf[8];
    uint32_t magic = BOOT_MAGIC;
    memcpy(buf, &magic, 4);
    memcpy(buf + 4, &s_boot_count, 4);
    esp_err_t err = at24c02_write(0, buf, 8);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "save boot count failed: 0x%x", err);
        s_available = false;
    }
}

esp_err_t at24c02_reset_boot_count(void)
{
    s_boot_count = 0;
    ESP_LOGI(TAG, "boot count RESET to 0");

    if (!s_available) {
        ESP_LOGW(TAG, "EEPROM not available, boot count reset NOT saved");
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t buf[8];
    uint32_t magic = BOOT_MAGIC;
    uint32_t zero = 0;
    memcpy(buf, &magic, 4);
    memcpy(buf + 4, &zero, 4);
    esp_err_t err = at24c02_write(0, buf, 8);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "reset boot count failed: 0x%x", err);
        return err;
    }
    return ESP_OK;
}

uint32_t at24c02_boot_count(void)
{
    static bool incremented = false;
    if (!incremented) {
        at24c02_increment_boot();
        incremented = true;
    }
    return s_boot_count;
}