/**
 * @file sd3078.c
 * @brief SD3078 RTC 驱动（I2C 0x32）
 */
#include "sd3078.h"

#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "i2c.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "SD3078";

/* 时间寄存器 */
#define REG_SEC     0x00
#define REG_MIN     0x01
#define REG_HOUR    0x02
#define REG_WEEK    0x03
#define REG_DAY     0x04
#define REG_MONTH   0x05
#define REG_YEAR    0x06

/* 控制/充电/电池电压 */
#define REG_CTRL1   0x0F
#define REG_CTRL2   0x10
#define REG_CTRL4   0x19
#define REG_CHARGE  0x18
#define REG_BAT_H   0x1A
#define REG_BAT_L   0x1B

#define KEY_WRITE1  0x80
#define KEY_WRITE2  0x04
#define KEY_WRITE3  0x80

#define CHARGE_2K   0x82    /* EN_Charge=1 + 2kΩ 限流 */
#define CHARGE_OFF  0x00    /* EN_Charge=0，纽扣电池必须关 */

static i2c_master_dev_handle_t s_dev;
static bool s_present;

static uint8_t bin2bcd(int v)
{
    return (uint8_t)(((v / 10) << 4) | (v % 10));
}

static int bcd2bin(uint8_t v)
{
    return (v >> 4) * 10 + (v & 0x0F);
}

static esp_err_t reg_read(uint8_t reg, uint8_t *buf, size_t len)
{
    if (s_dev == NULL) return ESP_ERR_INVALID_STATE;
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, len, 100);
}

static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    if (s_dev == NULL) return ESP_ERR_INVALID_STATE;
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), 100);
}

static esp_err_t reg_write_buf(uint8_t reg, const uint8_t *data, size_t len)
{
    if (s_dev == NULL) return ESP_ERR_INVALID_STATE;
    if (len > 7) return ESP_ERR_INVALID_ARG;
    uint8_t buf[8];
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    return i2c_master_transmit(s_dev, buf, len + 1, 100);
}

/* 置 WRTC1 → WRTC2 → WRTC3，写 00H~1FH 前必须做 */
static esp_err_t reg_unlock(void)
{
    uint8_t v;
    ESP_RETURN_ON_ERROR(reg_read(REG_CTRL2, &v, 1), TAG, "read ctrl2");
    ESP_RETURN_ON_ERROR(reg_write(REG_CTRL2, (uint8_t)(v | KEY_WRITE1)), TAG, "wrtc1");

    ESP_RETURN_ON_ERROR(reg_read(REG_CTRL1, &v, 1), TAG, "read ctrl1");
    ESP_RETURN_ON_ERROR(reg_write(REG_CTRL1, (uint8_t)(v | KEY_WRITE2)), TAG, "wrtc2");

    ESP_RETURN_ON_ERROR(reg_read(REG_CTRL1, &v, 1), TAG, "read ctrl1");
    ESP_RETURN_ON_ERROR(reg_write(REG_CTRL1, (uint8_t)(v | KEY_WRITE3)), TAG, "wrtc3");
    return ESP_OK;
}

/* 反序清 WRTC2 → WRTC3 → WRTC1 */
static esp_err_t reg_lock(void)
{
    uint8_t v;
    ESP_RETURN_ON_ERROR(reg_read(REG_CTRL1, &v, 1), TAG, "read ctrl1");
    ESP_RETURN_ON_ERROR(reg_write(REG_CTRL1, (uint8_t)(v & ~KEY_WRITE2)), TAG, "wrtc2 off");

    ESP_RETURN_ON_ERROR(reg_read(REG_CTRL1, &v, 1), TAG, "read ctrl1");
    ESP_RETURN_ON_ERROR(reg_write(REG_CTRL1, (uint8_t)(v & ~KEY_WRITE3)), TAG, "wrtc3 off");

    ESP_RETURN_ON_ERROR(reg_read(REG_CTRL2, &v, 1), TAG, "read ctrl2");
    ESP_RETURN_ON_ERROR(reg_write(REG_CTRL2, (uint8_t)(v & ~KEY_WRITE1)), TAG, "wrtc1 off");
    return ESP_OK;
}

esp_err_t sd3078_init(void)
{
    if (s_dev != NULL) {
        return s_present ? ESP_OK : ESP_ERR_NOT_FOUND;
    }

    i2c_master_bus_handle_t bus = i2c_get_bus();
    if (bus == NULL) {
        ESP_LOGE(TAG, "I2C 总线未初始化");
        return ESP_ERR_INVALID_STATE;
    }

    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = SD3078_I2C_ADDR,
        .scl_speed_hz    = 100000,      /* 400k 时偶发读失败，降到 100k */
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add_device 失败: 0x%x", err);
        s_dev = NULL;
        return err;
    }

    uint8_t sec = 0;
    err = reg_read(REG_SEC, &sec, 1);
    s_present = (err == ESP_OK);
    if (!s_present) {
        ESP_LOGE(TAG, "0x%02X 无应答 (0x%x)，RTC 不可用", SD3078_I2C_ADDR, err);
        return err;
    }

    ESP_LOGI(TAG, "在 0x%02X 找到 SD3078", SD3078_I2C_ADDR);
    return ESP_OK;
}

bool sd3078_present(void)
{
    return s_present;
}

esp_err_t sd3078_read_time(sd3078_time_t *out)
{
    if (!s_present || out == NULL) return ESP_ERR_INVALID_STATE;

    uint8_t b[7];
    ESP_RETURN_ON_ERROR(reg_read(REG_SEC, b, sizeof(b)), TAG, "read time");

    int sec  = bcd2bin((uint8_t)(b[0] & 0x7F));
    int min  = bcd2bin((uint8_t)(b[1] & 0x7F));
    int hour = bcd2bin((uint8_t)(b[2] & 0x3F));
    int week = b[3] & 0x07;
    int day  = bcd2bin((uint8_t)(b[4] & 0x3F));
    int mon  = bcd2bin((uint8_t)(b[5] & 0x1F));
    int yr   = bcd2bin(b[6]);

    if (sec > 59 || min > 59 || hour > 23 || day < 1 || day > 31 ||
        mon < 1 || mon > 12 || yr > 99) {
        ESP_LOGW(TAG, "时间寄存器无效：%02X %02X %02X %02X %02X %02X %02X",
                 b[0], b[1], b[2], b[3], b[4], b[5], b[6]);
        return ESP_ERR_INVALID_RESPONSE;
    }

    out->year    = 2000 + yr;
    out->month   = mon;
    out->day     = day;
    out->weekday = week;
    out->hour    = hour;
    out->minute  = min;
    out->second  = sec;
    return ESP_OK;
}

/* Sakamoto：返回 1=周日 ... 7=周六（芯片只存，不影响日期） */
static int weekday_of(int y, int m, int d)
{
    static const int t[] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    if (m < 3) y -= 1;
    int w = (y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7;
    return w + 1;
}

esp_err_t sd3078_set_time(const sd3078_time_t *t)
{
    if (!s_present || t == NULL) return ESP_ERR_INVALID_STATE;
    if (t->year < 2000 || t->year > 2099 || t->month < 1 || t->month > 12 ||
        t->day < 1 || t->day > 31 || t->hour > 23 || t->minute > 59 ||
        t->second > 59) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t b[7] = {
        bin2bcd(t->second),
        bin2bcd(t->minute),
        bin2bcd(t->hour),
        (uint8_t)(t->weekday ? (t->weekday & 0x07) : weekday_of(t->year, t->month, t->day)),
        bin2bcd(t->day),
        bin2bcd(t->month),
        bin2bcd(t->year - 2000),
    };

    ESP_RETURN_ON_ERROR(reg_unlock(), TAG, "unlock");
    esp_err_t err = reg_write_buf(REG_SEC, b, sizeof(b));
    esp_err_t err2 = reg_lock();
    if (err != ESP_OK) return err;
    return err2;
}

esp_err_t sd3078_set_system_time(void)
{
    time_t now = time(NULL);
    struct tm tm;
    if (localtime_r(&now, &tm) == NULL || tm.tm_year + 1900 < 2024) {
        return ESP_ERR_INVALID_STATE;
    }

    sd3078_time_t t = {
        .year    = tm.tm_year + 1900,
        .month   = tm.tm_mon + 1,
        .day     = tm.tm_mday,
        .weekday = tm.tm_wday + 1,     /* tm_wday: 0=周日 → 1=周日 */
        .hour    = tm.tm_hour,
        .minute  = tm.tm_min,
        .second  = tm.tm_sec,
    };
    return sd3078_set_time(&t);
}

esp_err_t sd3078_enable_charge(void)
{
    if (!s_present) return ESP_ERR_INVALID_STATE;

    ESP_RETURN_ON_ERROR(reg_unlock(), TAG, "unlock");
    esp_err_t err = reg_write(REG_CHARGE, CHARGE_2K);
    esp_err_t err2 = reg_lock();
    if (err != ESP_OK) return err;
    if (err2 != ESP_OK) return err2;

    uint8_t v = 0;
    if (reg_read(REG_CHARGE, &v, 1) == ESP_OK) {
        ESP_LOGI(TAG, "充电已开启：18H=0x%02X（EN_Charge=%d，限流=%s）",
                 v, (v & 0x80) ? 1 : 0,
                 (v & 0x03) == 0 ? "10k" : (v & 0x03) == 1 ? "5k" :
                 (v & 0x03) == 2 ? "2k" : "断开");
    }
    return ESP_OK;
}

esp_err_t sd3078_disable_charge(void)
{
    if (!s_present) return ESP_ERR_INVALID_STATE;

    ESP_RETURN_ON_ERROR(reg_unlock(), TAG, "unlock");
    esp_err_t err = reg_write(REG_CHARGE, CHARGE_OFF);
    esp_err_t err2 = reg_lock();
    if (err != ESP_OK) return err;
    if (err2 != ESP_OK) return err2;

    uint8_t v = 0;
    if (reg_read(REG_CHARGE, &v, 1) == ESP_OK) {
        ESP_LOGI(TAG, "充电已关闭：18H=0x%02X（纽扣电池模式，EN_Charge=%d）",
                 v, (v & 0x80) ? 1 : 0);
    }
    return ESP_OK;
}

esp_err_t sd3078_read_vbat_mv(uint16_t *mv)
{
    if (!s_present || mv == NULL) return ESP_ERR_INVALID_STATE;

    /* 不在读函数里强制触发测量：模块信息详情页每秒都会调用本函数，
     * 写 0x19 + 等 BSY 会把 UI 卡住。芯片在 VDD 模式下每 60 秒自动测一次，
     * 直接读最近一次结果即可；需要立刻测时单独调用 sd3078_measure_vbat_now()。 */
    uint8_t h = 0, l = 0;
    ESP_RETURN_ON_ERROR(reg_read(REG_BAT_H, &h, 1), TAG, "read bat h");
    ESP_RETURN_ON_ERROR(reg_read(REG_BAT_L, &l, 1), TAG, "read bat l");

    uint16_t raw = (uint16_t)(((h & 0x80) ? 0x100 : 0) | l);
    *mv = (uint16_t)(raw * 10);      /* 单位 10mV */
    return ESP_OK;
}

esp_err_t sd3078_measure_vbat_now(void)
{
    if (!s_present) return ESP_ERR_INVALID_STATE;

    uint8_t c = 0;
    ESP_RETURN_ON_ERROR(reg_read(REG_CTRL4, &c, 1), TAG, "read ctrl4");
    ESP_RETURN_ON_ERROR(reg_unlock(), TAG, "unlock");
    esp_err_t err = reg_write(REG_CTRL4, (uint8_t)(c | 0x10));
    esp_err_t err2 = reg_lock();
    if (err != ESP_OK) return err;
    if (err2 != ESP_OK) return err2;
    vTaskDelay(pdMS_TO_TICKS(20));
    return ESP_OK;
}

bool sd3078_system_time_valid(struct tm *out)
{
    time_t now = time(NULL);
    if (now < 1700000000) {          /* 2023-11，早于此视为没设过 */
        return false;
    }
    struct tm tm;
    if (localtime_r(&now, &tm) == NULL) {
        return false;
    }
    if (tm.tm_year + 1900 < 2024) {
        return false;
    }
    if (out != NULL) {
        *out = tm;
    }
    return true;
}