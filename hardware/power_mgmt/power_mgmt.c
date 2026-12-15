/**
 * @file power_mgmt.c
 * @brief 电源管理：电压阈值配置 + 主电池剩余续航估算
 */

#include "power_mgmt.h"

#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "at24c02.h"

static const char *TAG = "power_mgmt";

/* ---------------- EEPROM 地址 / 魔数 ---------------- */
#define CFG_ADDR        0x68
#define CFG_MAGIC       0x5750      /* 'P''W' 小端 */

#define EST_BE_ADDR     0x70
#define EST_BE_MAGIC    0x4542      /* 'B''E' 小端 */
#define EST_BE_VERSION  1

#define EST_BS_ADDR     0x78
#define EST_BS_MAGIC    0x5342      /* 'B''S' 小端 */

#define RTC_CHG_ADDR    0x80
#define RTC_CHG_MAGIC   0x4352      /* 'R''C' 小端 */

/* ---- RTC 纽扣电池充电总闸 ----
 *
 * 板载 CR1220 是**不可充**锂锰纽扣电池，给它充电会发热、漏液、鼓包。
 * 历史上 EEPROM 0x80 存过「充电=开」，每次开机就照着把 SD3078 的
 * 18H 配成 0x82（EN_Charge=1），这很危险。
 *
 * 现在把这个宏固定为 0：
 *   - 开机加载时，即使 EEPROM 说「开」也强制关；
 *   - power_mgmt_set_rtc_charge(true)、上位机 SET 17 1 都会被拒绝并打警告。
 * 只有**确认换成可充电电池**（如 ML1220）之后，才允许把它改成 1
 * 重新编译。改之前请务必确认电池型号。 */
#define RTC_CHG_ALLOW   0

#define SAMPLE_INTERVAL_US   (60LL * 1000 * 1000)     /* 60s 采一次 */
#define SAVE_INTERVAL_US     (30LL * 60 * 1000 * 1000) /* 30min 落盘 */
#define DEFAULT_FULL_S       (8UL * 3600)             /* 未校准时的满电兜底 8 小时 */
#define MIN_FULL_S           (1UL * 3600)
#define MAX_FULL_S           (24UL * 3600)
#define ALARM_INTERVAL_MS    60000UL

const uint32_t POWER_SLEEP_MS[POWER_SLEEP_GEARS] = {
    60UL * 1000,        /* 1 分 */
    3UL * 60 * 1000,    /* 3 分 */
    5UL * 60 * 1000,    /* 5 分 */
    10UL * 60 * 1000,   /* 10 分 */
    0,                  /* 永久 */
};

static power_cfg_t s_cfg = {
    .full_mv   = 4100,
    .empty_mv  = 3500,
    .low_mv    = 3400,
    .low_alarm = 1,
    .sleep_idx = 2,     /* 默认 5 分钟 */
};

/* ---------------- 续航档案（RAM） ---------------- */
static uint32_t s_full_s;       /* 自校准后的满电可用秒数，0 = 尚未校准 */
static uint32_t s_used_s;       /* 当前放电会话累计秒数 */
static uint16_t s_base_mv;      /* 会话起点电压 */
static uint16_t s_last_mv;      /* 上次采样电压 */
static bool     s_sess_valid;
static bool     s_was_charging;

static uint16_t s_ema_mv;
static int64_t  s_last_sample_us;
static int64_t  s_last_save_us;
static uint32_t s_last_alarm_ms;
static bool     s_alarm_valid;
static bool     s_rtc_charge;      /* SD3078 纽扣电池充电开关，默认关 */

/* ---------------- EEPROM 页校验 ---------------- */
static uint8_t page_crc(const uint8_t *b)
{
    uint8_t c = 0xA5;
    for (int i = 3; i < 8; i++) {
        c ^= b[i];
    }
    return c;
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

/* ---------------- 配置 ---------------- */
static bool cfg_range_ok(uint16_t full, uint16_t empty, uint16_t low)
{
    return full >= 3800 && full <= 4300 &&
           empty >= 3000 && empty <= 3800 &&
           low >= 3000 && low <= 3800 &&
           full >= empty + 100;   /* 防止上下限贴太近导致电量条跳变 */
}

static void cfg_load(void)
{
    uint8_t b[8];
    if (at24c02_read(CFG_ADDR, b, 8) != ESP_OK) {
        ESP_LOGW(TAG, "配置读取失败，使用默认值");
        return;
    }
    if (get_u16(b) != CFG_MAGIC || b[2] != page_crc(b)) {
        ESP_LOGI(TAG, "配置区无有效魔数，使用默认值");
        return;
    }

    uint8_t full_u  = b[3];
    uint8_t empty_u = b[4];
    uint8_t low_u   = b[5];
    uint16_t full  = (uint16_t)(full_u * 50u);
    uint16_t empty = (uint16_t)(empty_u * 50u);
    uint16_t low   = (uint16_t)(low_u * 50u);

    if (!cfg_range_ok(full, empty, low)) {
        ESP_LOGW(TAG, "配置越界（full=%u empty=%u low=%u），回默认", full, empty, low);
        return;
    }
    s_cfg.full_mv  = full;
    s_cfg.empty_mv = empty;
    s_cfg.low_mv   = low;
    s_cfg.sleep_idx = (b[6] < POWER_SLEEP_GEARS) ? b[6] : 2;
    s_cfg.low_alarm = b[7] ? 1 : 0;
}

void power_mgmt_save_cfg(void)
{
    uint8_t b[8] = {0};
    put_u16(b, CFG_MAGIC);
    b[3] = (uint8_t)(s_cfg.full_mv / 50u);
    b[4] = (uint8_t)(s_cfg.empty_mv / 50u);
    b[5] = (uint8_t)(s_cfg.low_mv / 50u);
    b[6] = s_cfg.sleep_idx;
    b[7] = s_cfg.low_alarm;
    b[2] = page_crc(b);
    if (at24c02_write(CFG_ADDR, b, 8) != ESP_OK) {
        ESP_LOGW(TAG, "配置保存失败（0x%02X）", CFG_ADDR);
    }
}

/* ---------------- 续航档案 ---------------- */
static void est_load(void)
{
    uint8_t b[8];

    s_full_s = 0;
    s_used_s = 0;
    s_base_mv = 0;
    s_last_mv = 0;
    s_sess_valid = false;
    s_was_charging = false;

    if (at24c02_read(EST_BE_ADDR, b, 8) == ESP_OK &&
        get_u16(b) == EST_BE_MAGIC && b[2] == page_crc(b)) {
        uint32_t full_min = get_u16(&b[4]);
        uint32_t used_min = get_u16(&b[6]);
        if (full_min > 0) {
            s_full_s = full_min * 60u;
            if (s_full_s < MIN_FULL_S) s_full_s = MIN_FULL_S;
            if (s_full_s > MAX_FULL_S) s_full_s = MAX_FULL_S;
        }
        s_used_s = used_min * 60u;
    }

    if (at24c02_read(EST_BS_ADDR, b, 8) == ESP_OK &&
        get_u16(b) == EST_BS_MAGIC && b[2] == page_crc(b)) {
        s_base_mv = get_u16(&b[3]);
        s_last_mv = get_u16(&b[5]);
        s_sess_valid = (b[7] & 0x01) != 0;
        s_was_charging = (b[7] & 0x02) != 0;
    }

    ESP_LOGI(TAG, "档案：full=%lus used=%lus base=%umV last=%umV sess=%d charging=%d",
             (unsigned long)s_full_s, (unsigned long)s_used_s,
             s_base_mv, s_last_mv, (int)s_sess_valid, (int)s_was_charging);
}

static void est_save(void)
{
    uint8_t b[8] = {0};

    put_u16(b, EST_BE_MAGIC);
    b[3] = EST_BE_VERSION;
    uint32_t full_min = s_full_s / 60u;
    uint32_t used_min = s_used_s / 60u;
    if (full_min > 0xFFFF) full_min = 0xFFFF;
    if (used_min > 0xFFFF) used_min = 0xFFFF;
    put_u16(&b[4], (uint16_t)full_min);
    put_u16(&b[6], (uint16_t)used_min);
    b[2] = page_crc(b);
    if (at24c02_write(EST_BE_ADDR, b, 8) != ESP_OK) {
        ESP_LOGW(TAG, "续航档案 BE 保存失败");
    }

    memset(b, 0, sizeof(b));
    put_u16(b, EST_BS_MAGIC);
    put_u16(&b[3], s_base_mv);
    put_u16(&b[5], s_last_mv);
    b[7] = (uint8_t)((s_sess_valid ? 0x01 : 0) | (s_was_charging ? 0x02 : 0));
    b[2] = page_crc(b);
    if (at24c02_write(EST_BS_ADDR, b, 8) != ESP_OK) {
        ESP_LOGW(TAG, "续航档案 BS 保存失败");
    }

    s_last_save_us = esp_timer_get_time();
}

/* ---------------- 对外接口 ---------------- */
static void rtc_chg_load(void)
{
    uint8_t b[8];
    s_rtc_charge = false;
    if (at24c02_read(RTC_CHG_ADDR, b, 8) == ESP_OK &&
        get_u16(b) == RTC_CHG_MAGIC && b[2] == page_crc(b)) {
        s_rtc_charge = (b[3] != 0);
        /* ---- 安全闸门：CR1220 是不可充纽扣电池 ----
         *
         * 板子上装的默认是 CR1220，**不可充电**。给不可充电池充电会发热、
         * 漏液甚至鼓包。之前 EEPROM 0x80 里存着「充电=开」的历史值，
         * 每次开机就照着打开 SD3078 的 18H=0x82，非常危险。
         *
         * 现在只有明确显式写过一个「确认可充」的标记才允许开启。
         * 目前一律强制关闭：要在换了可充电池之后开启，
         * 得同时改 RTC_CHG_ALLOW，等于强制留一道人工确认。 */
        if (s_rtc_charge && !RTC_CHG_ALLOW) {
            ESP_LOGW(TAG, "EEPROM 里 RTC 充电=开，但本版禁止给纽扣电池充电，"
                          "强制关闭（CR1220 不可充）");
            s_rtc_charge = false;
        }
    }
}

bool power_mgmt_rtc_charge_enabled(void)
{
    return s_rtc_charge;
}

void power_mgmt_set_rtc_charge(bool on)
{
    /* 安全闸门：默认禁止开启给纽扣电池充电。
     * 上位机 SET 17 1、或设置页里选「开」，都会被这里拦下来。 */
    if (on && !RTC_CHG_ALLOW) {
        ESP_LOGW(TAG, "拒绝开启 RTC 充电：板载 CR1220 为不可充纽扣电池，"
                      "开启可能发热/漏液。换可充电池后请改 RTC_CHG_ALLOW");
        on = false;
    }
    s_rtc_charge = on;
    uint8_t b[8] = {0};
    put_u16(b, RTC_CHG_MAGIC);
    b[3] = on ? 1 : 0;
    b[2] = page_crc(b);
    esp_err_t r = at24c02_write(RTC_CHG_ADDR, b, 8);
    ESP_LOGI(TAG, "RTC 充电设置 -> %s，写 0x%02X: %s",
             on ? "开" : "关", RTC_CHG_ADDR, esp_err_to_name(r));
}

esp_err_t power_mgmt_init(void)
{
    cfg_load();
    rtc_chg_load();
    est_load();
    s_last_sample_us = 0;
    s_last_save_us = esp_timer_get_time();
    s_alarm_valid = false;

    ESP_LOGI(TAG, "初始化：上限=%umV 下限=%umV 低报=%u(%umV) 休眠档=%u RTC充电=%d",
             s_cfg.full_mv, s_cfg.empty_mv, s_cfg.low_alarm,
             s_cfg.low_mv, s_cfg.sleep_idx, (int)s_rtc_charge);
    return ESP_OK;
}

const power_cfg_t *power_mgmt_cfg(void)
{
    return &s_cfg;
}

uint16_t power_mgmt_bar_pct(uint16_t mv)
{
    if (s_cfg.full_mv <= s_cfg.empty_mv) return 0;
    if (mv <= s_cfg.empty_mv) return 0;
    if (mv >= s_cfg.full_mv)  return 100;
    return (uint16_t)(((uint32_t)(mv - s_cfg.empty_mv) * 100u) /
                      (s_cfg.full_mv - s_cfg.empty_mv));
}

bool power_mgmt_should_display_full(uint16_t mv)
{
    return mv >= s_cfg.full_mv;
}

bool power_mgmt_is_low(uint16_t mv, bool charging)
{
    return s_cfg.low_alarm && !charging && mv < s_cfg.low_mv;
}

uint32_t power_mgmt_sleep_ms(void)
{
    if (s_cfg.sleep_idx >= POWER_SLEEP_GEARS) return POWER_SLEEP_MS[2];
    return POWER_SLEEP_MS[s_cfg.sleep_idx];
}

static void start_session(uint16_t mv)
{
    s_base_mv = mv;
    s_last_mv = mv;
    s_used_s = 0;
    s_sess_valid = true;
    s_alarm_valid = false;
    ESP_LOGI(TAG, "开始放电会话：base=%umV pct=%u%%",
             mv, power_mgmt_bar_pct(mv));
}

/** 上下限口径变了：重建放电会话，但保留已校准的满电时长 */
static void thresholds_changed(void)
{
    s_sess_valid = false;
    s_used_s = 0;
    s_base_mv = 0;
    s_last_mv = 0;
    s_ema_mv = 0;
    s_last_sample_us = 0;
    s_alarm_valid = false;
}

bool power_mgmt_set_full_mv(uint16_t mv)
{
    if (mv < 3800) mv = 3800;
    if (mv > 4300) mv = 4300;
    if (mv < s_cfg.empty_mv + 100) {
        uint16_t e = (uint16_t)(mv - 100);
        if (e < 3000) e = 3000;
        if (e >= mv) return false;
        s_cfg.empty_mv = e;
    }
    s_cfg.full_mv = mv;
    thresholds_changed();
    return true;
}

bool power_mgmt_set_empty_mv(uint16_t mv)
{
    if (mv < 3000) mv = 3000;
    if (mv > 3800) mv = 3800;
    if (mv > s_cfg.full_mv - 100) {
        uint16_t f = (uint16_t)(mv + 100);
        if (f > 4300) return false;
        s_cfg.full_mv = f;
    }
    s_cfg.empty_mv = mv;
    thresholds_changed();
    return true;
}

bool power_mgmt_set_low_mv(uint16_t mv)
{
    if (mv < 3000) mv = 3000;
    if (mv > 3800) mv = 3800;
    s_cfg.low_mv = mv;
    return true;
}

void power_mgmt_set_low_alarm(bool on)
{
    s_cfg.low_alarm = on ? 1 : 0;
}

void power_mgmt_set_sleep_idx(uint8_t idx)
{
    if (idx >= POWER_SLEEP_GEARS) idx = POWER_SLEEP_GEARS - 1;
    s_cfg.sleep_idx = idx;
}

void power_mgmt_tick(uint16_t mv, bool charging)
{
    if (mv < 2500 || mv > 4600) {
        return;
    }

    int64_t now = esp_timer_get_time();
    if (s_last_sample_us == 0) {
        /* 第一次采样：只建立基线，不累计时间 */
        s_ema_mv = mv;
        s_last_sample_us = now;
        s_was_charging = charging;

        if (charging) {
            /* 开机就在充电：作废会话并落盘，拔线后重新建基线 */
            if (s_sess_valid) {
                s_sess_valid = false;
                est_save();
            }
            s_last_mv = mv;
        } else if (!s_sess_valid) {
            start_session(mv);
            est_save();
        } else {
            /* 关机期间充过/换过电池：电压与档案差太多就重建会话 */
            int d = (int)mv - (int)s_last_mv;
            if (d < 0) d = -d;
            if (d > 40) {
                start_session(mv);
                est_save();
            } else {
                s_last_mv = mv;
            }
        }
        return;
    }

    int64_t dt_us = now - s_last_sample_us;
    if (dt_us < SAMPLE_INTERVAL_US) {
        return;
    }
    /* 长时间阻塞不把整段算进去 */
    if (dt_us > 5LL * 60 * 1000 * 1000) {
        dt_us = SAMPLE_INTERVAL_US;
    }
    s_last_sample_us = now;

    /* EMA 平滑，压掉负载造成的瞬时跌落 */
    int delta = (int)mv - (int)s_ema_mv;
    s_ema_mv = (uint16_t)((int)s_ema_mv + delta / 4);
    uint16_t ema = s_ema_mv;

    if (charging) {
        if (s_sess_valid || !s_was_charging) {
            s_sess_valid = false;
            s_was_charging = true;
            est_save();
            ESP_LOGI(TAG, "检测到充电，暂停放电统计");
        }
        s_last_mv = ema;
        return;
    }

    if (s_was_charging) {
        /* 刚拔线：以当前电压重建基线 */
        s_was_charging = false;
        start_session(ema);
        est_save();
        return;
    }

    if (!s_sess_valid) {
        start_session(ema);
        est_save();
        return;
    }

    /* 未充电但电压明显回升：离线充过电或换过电池，重建基线 */
    if ((int)ema > (int)s_last_mv + 40) {
        start_session(ema);
        est_save();
        return;
    }

    uint32_t dt_s = (uint32_t)(dt_us / 1000000);
    if (dt_s == 0) dt_s = 60;
    s_used_s += dt_s;
    s_last_mv = ema;

    /* 自校准满电可用时长：掉压 >= 30mV 且电量降 >= 3% */
    uint16_t pct = power_mgmt_bar_pct(ema);
    uint16_t base_pct = power_mgmt_bar_pct(s_base_mv);
    if (s_used_s >= 1800 && (int)s_base_mv - (int)ema >= 30 &&
        base_pct > pct + 2) {
        uint32_t observed = (uint32_t)(((uint64_t)s_used_s * 100u) /
                                       (base_pct - pct));
        if (observed < MIN_FULL_S) observed = MIN_FULL_S;
        if (observed > MAX_FULL_S) observed = MAX_FULL_S;
        if (s_full_s == 0) {
            s_full_s = observed;
        } else {
            s_full_s = (s_full_s * 3u + observed) / 4u;
        }
        ESP_LOGI(TAG, "校准满电续航：%lus（本次观测 %lus）",
                 (unsigned long)s_full_s, (unsigned long)observed);
    }

    /* 会话长到不合理（超过满电估算 1 小时）就重开，避免脏数据累积 */
    if (s_full_s > 0 && s_used_s > s_full_s + 3600u) {
        start_session(ema);
        est_save();
        return;
    }

    if (now - s_last_save_us >= SAVE_INTERVAL_US) {
        est_save();
    }
}

bool power_mgmt_remaining_min(uint16_t mv, bool charging, uint32_t *out_min)
{
    if (!out_min || charging) {
        return false;
    }
    if (mv < 2500 || mv > 4600) {
        return false;
    }

    uint16_t pct = power_mgmt_bar_pct(mv);
    uint32_t full_s = (s_full_s > 0) ? s_full_s : DEFAULT_FULL_S;
    uint32_t model_s = (uint32_t)(((uint64_t)full_s * pct) / 100u);
    uint32_t remain_s = model_s;

    /* 掉压趋势外推：只在观察够久、掉压够多时启用 */
    if (s_sess_valid && s_used_s >= 900 && s_base_mv > mv + 30) {
        uint32_t drop = (uint32_t)(s_base_mv - mv);
        uint32_t usable = (mv > s_cfg.empty_mv) ? (uint32_t)(mv - s_cfg.empty_mv) : 0;
        uint32_t trend_s = (uint32_t)(((uint64_t)s_used_s * usable) / drop);
        remain_s = (model_s * 2u + trend_s * 3u) / 5u;
    }

    if (remain_s > full_s) remain_s = full_s;
    *out_min = remain_s / 60u;
    return true;
}

uint32_t power_mgmt_uptime_s(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000000);
}

bool power_mgmt_low_alarm_due(uint16_t mv, bool charging, uint32_t now_ms)
{
    if (!power_mgmt_is_low(mv, charging)) {
        return false;
    }
    if (s_alarm_valid && (uint32_t)(now_ms - s_last_alarm_ms) < ALARM_INTERVAL_MS) {
        return false;
    }
    s_alarm_valid = true;
    s_last_alarm_ms = now_ms;
    return true;
}
