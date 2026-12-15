#include "rtc_batt.h"
#include "at24c02.h"
#include "sd3078.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <string.h>
#include <time.h>

static const char *TAG = "RTC_BATT";

#define BATT_REC_ADDR       0x10
#define BATT_REC_MAGIC      0x5442u     /* 'B''T'，小端 */
#define BATT_SAMPLE_MS      (30u * 60u * 1000u)
#define BATT_CUTOFF_MV      2700        /* CR1220 到 2.7V 基本没电 */
#define BATT_FULL_LIFE_DAYS 3650        /* 10 年：35mAh / 0.4µA 量级 */

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint16_t mv;
    uint16_t start_mv;
    uint16_t start_day;     /* 1970-01-01 起的第几天，uint16 够用到 2149 年 */
} batt_rec_t;

_Static_assert(sizeof(batt_rec_t) == 8, "电池记录必须正好 8 字节（一页）");

static batt_rec_t s_rec;
static bool       s_loaded = false;
static int64_t    s_last_sample_us = 0;

/* 系统时间可信才返回“第几天”，否则返回 0；避免 RTC 无效时算出荒谬的年龄 */
static uint16_t today_days(bool *valid)
{
    time_t now = time(NULL);
    struct tm tm_;
    localtime_r(&now, &tm_);
    *valid = (tm_.tm_year + 1900) >= 2024;
    if (!*valid) return 0;
    return (uint16_t)(now / 86400);
}

static bool rec_valid(const batt_rec_t *r)
{
    if (r->magic != BATT_REC_MAGIC) return false;
    if (r->mv < 1500 || r->mv > 3500) return false;
    if (r->start_mv < 1500 || r->start_mv > 3500) return false;
    return true;
}

static void rec_save(void)
{
    s_rec.magic = BATT_REC_MAGIC;
    esp_err_t err = at24c02_write(BATT_REC_ADDR, (const uint8_t *)&s_rec, sizeof(s_rec));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "电池档案写入失败: 0x%x", err);
    }
}

static bool sample_mv(uint16_t *out)
{
    if (sd3078_measure_vbat_now() != ESP_OK) return false;
    uint16_t mv = 0;
    if (sd3078_read_vbat_mv(&mv) != ESP_OK) return false;
    if (mv < 1500 || mv > 3500) return false;
    *out = mv;
    return true;
}

void rtc_batt_init(void)
{
    memset(&s_rec, 0, sizeof(s_rec));
    s_loaded = false;
    s_last_sample_us = esp_timer_get_time();

    uint8_t buf[8] = { 0 };
    if (at24c02_read(BATT_REC_ADDR, buf, sizeof(buf)) == ESP_OK) {
        batt_rec_t tmp;
        memcpy(&tmp, buf, sizeof(tmp));
        if (rec_valid(&tmp)) {
            s_rec = tmp;
            s_loaded = true;
            ESP_LOGI(TAG, "电池档案：最新=%umV 起始=%umV 起始日=%u",
                     (unsigned)s_rec.mv, (unsigned)s_rec.start_mv,
                     (unsigned)s_rec.start_day);
        }
    }

    uint16_t mv = 0;
    bool ok = sample_mv(&mv);
    bool day_valid = false;
    uint16_t today = today_days(&day_valid);

    if (!s_loaded) {
        if (ok) {
            s_rec.magic = BATT_REC_MAGIC;
            s_rec.mv = mv;
            s_rec.start_mv = mv;
            s_rec.start_day = day_valid ? today : 0;
            s_loaded = true;
            rec_save();
            ESP_LOGI(TAG, "新建电池档案：%umV，起始日=%u", (unsigned)mv,
                     (unsigned)s_rec.start_day);
        } else {
            ESP_LOGW(TAG, "电池档案无效且电压读不到，等下一次采样");
        }
        return;
    }

    /* 有档案：补上之前 RTC 无效时没记下的起始日；刷新最新电压 */
    bool mv_changed = ok && (s_rec.mv != mv);
    if (ok) s_rec.mv = mv;
    if (day_valid && (s_rec.start_day == 0 || s_rec.start_day < 15000)) {
        s_rec.start_day = today;
        rec_save();
        ESP_LOGI(TAG, "补记电池起始日=%u", (unsigned)today);
    } else if (mv_changed) {
        rec_save();
    }
}

void rtc_batt_tick(void)
{
    int64_t now = esp_timer_get_time();
    if (s_last_sample_us != 0 &&
        (now - s_last_sample_us) < (int64_t)BATT_SAMPLE_MS * 1000) {
        return;
    }
    s_last_sample_us = now;

    uint16_t mv = 0;
    if (!sample_mv(&mv)) return;

    bool day_valid = false;
    uint16_t today = today_days(&day_valid);

    bool changed = (!s_loaded) || (mv != s_rec.mv);
    if (!s_loaded) {
        s_rec.magic = BATT_REC_MAGIC;
        s_rec.start_mv = mv;
        s_rec.start_day = day_valid ? today : 0;
        s_loaded = true;
        changed = true;
    }
    s_rec.mv = mv;
    if (day_valid && (s_rec.start_day == 0 || s_rec.start_day < 15000)) {
        s_rec.start_day = today;
        changed = true;
    }
    if (changed) {
        rec_save();
        ESP_LOGI(TAG, "电池采样：%umV（起始 %umV，%u 天）",
                 (unsigned)mv, (unsigned)s_rec.start_mv,
                 (unsigned)(day_valid && today >= s_rec.start_day
                            ? today - s_rec.start_day : 0));
    }
}

/* CR1220 在极低负载下的粗略电压-容量曲线（3.3V 满，2.7V 截止） */
static int volt_to_percent(uint16_t mv)
{
    static const struct { uint16_t mv; uint8_t pct; } curve[] = {
        { 3300, 100 }, { 3250, 95 }, { 3200, 90 }, { 3150, 85 },
        { 3100, 80 },  { 3050, 70 }, { 3000, 55 }, { 2950, 40 },
        { 2900, 25 },  { 2850, 15 }, { 2800,  8 }, { 2750,  4 },
        { 2700,  2 },  { 2600,  0 },
    };
    const int n = (int)(sizeof(curve) / sizeof(curve[0]));
    if (mv >= curve[0].mv) return 100;
    if (mv <= curve[n - 1].mv) return 0;
    for (int i = 1; i < n; i++) {
        if (mv >= curve[i].mv) {
            int hi = curve[i - 1].mv, lo = curve[i].mv;
            int ph = curve[i - 1].pct, pl = curve[i].pct;
            return pl + (int)(mv - lo) * (ph - pl) / (hi - lo);
        }
    }
    return 0;
}

void rtc_batt_get(rtc_batt_info_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->remain_days = -1;

    bool day_valid = false;
    uint16_t today = today_days(&day_valid);
    out->rtc_valid = day_valid;
    if (!rec_valid(&s_rec) || s_rec.start_mv == 0) {
        out->mv = s_rec.mv;
        return;
    }

    out->valid = true;
    out->mv = s_rec.mv;
    out->start_mv = s_rec.start_mv;
    out->days_used = (day_valid && today >= s_rec.start_day && s_rec.start_day >= 15000)
                   ? (int)(today - s_rec.start_day) : 0;

    int pct = volt_to_percent(s_rec.mv);
    int model_days = BATT_FULL_LIFE_DAYS * pct / 100;

    /* 观察满 14 天且掉了 >=50mV，才用掉压速度外推；否则噪声会把结果带飞 */
    int trend_days = -1;
    if (out->days_used >= 14 && s_rec.start_mv > s_rec.mv) {
        int drop = s_rec.start_mv - s_rec.mv;
        if (drop >= 50) {
            float slope = (float)drop / (float)out->days_used;   /* mV/天 */
            if (slope > 0.0f) {
                trend_days = (int)((s_rec.mv - BATT_CUTOFF_MV) / slope);
                if (trend_days < 0) trend_days = 0;
                if (trend_days > BATT_FULL_LIFE_DAYS * 2) {
                    trend_days = BATT_FULL_LIFE_DAYS * 2;
                }
            }
        }
    }

    if (trend_days >= 0) {
        out->remain_days = (model_days * 2 + trend_days * 3) / 5;
    } else {
        out->remain_days = model_days;
    }

    int conf = 20;
    if (out->days_used > 0) {
        conf += out->days_used / 2;
        if (conf > 50) conf = 50;
    }
    if (trend_days >= 0) conf += 20;
    if (s_rec.mv <= 2900) conf += 15;
    if (s_rec.mv <= 2800) conf += 10;
    if (!day_valid) conf = 15;
    if (conf > 95) conf = 95;
    if (conf < 5) conf = 5;
    out->confidence = conf;
}

void rtc_batt_new_battery(void)
{
    uint16_t mv = 0;
    bool ok = sample_mv(&mv);
    bool day_valid = false;
    uint16_t today = today_days(&day_valid);

    if (ok) {
        s_rec.mv = mv;
        s_rec.start_mv = mv;
    } else {
        s_rec.mv = 0;
        s_rec.start_mv = 0;
    }
    s_rec.magic = BATT_REC_MAGIC;
    s_rec.start_day = day_valid ? today : 0;
    s_loaded = (s_rec.start_mv != 0);
    if (s_loaded) rec_save();
    ESP_LOGI(TAG, "更换为新电池：基线=%umV，起始日=%u",
             (unsigned)s_rec.start_mv, (unsigned)s_rec.start_day);
}

void rtc_batt_same_battery(void)
{
    if (!rec_valid(&s_rec) || s_rec.start_mv == 0) {
        rtc_batt_new_battery();
        return;
    }
    ESP_LOGI(TAG, "沿用原电池档案：起始=%umV，起始日=%u",
             (unsigned)s_rec.start_mv, (unsigned)s_rec.start_day);
}
