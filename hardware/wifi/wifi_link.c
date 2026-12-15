/**
 * @file wifi_link.c
 * @brief WiFi STA 唯一所有者：开关持久化 + SD 卡热点表 + 自动重连
 */
#include "wifi_link.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <time.h>
#include <sys/time.h>
#include <sys/stat.h>

#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "esp_sntp.h"
#include "esp_http_client.h"
#include "cJSON.h"
#include "gbk_table.h"      /* GB2312 -> Unicode，国内定位接口是 GBK 的 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "at24c02.h"

#define TAG "WIFI"

#define WIFI_CFG_DIR        "/sdcard/config"
#define WIFI_CFG_PATH       "/sdcard/config/wifi/wifi.cfg"
#define WIFI_LEGACY_PATH    "/sdcard/wifi.txt"     /* FW31 老模板，SSID|密码 */
#define WIFI_LAST_PATH      "/sdcard/config/wifi/wifi_last"

/* EEPROM 分区表（AT24C02 共 256 字节，页 8 字节）：
 *   0x00  开机次数   magic(4) + count(4)
 *   0x08  WiFi 开关  magic(2) + enabled(1) + 保留(5)
 *   0x18  2.4G 参数  magic(2) + cfg(6)
 *   0x20  界面开关   "SW"（蜂鸣器/音调/开机音乐，ui.c 用）
 *   0x30  摇杆校准   calib 组件 56 字节
 * 每次写都必须落在同一页内（at24c02_write 的页写约束），起始地址都按 8 对齐。
 * 注意：这一块原来也在 0x20，和 ui.c 的「SW」块抢同一页，谁后写就把对方的
 * magic 冲掉 → 存一次蜂鸣器设置就把开机音乐开关打回默认（开机又响）。
 * 现在固定用 0x08 这页，别再挪回去。 */
#define WIFI_EEPROM_ADDR    0x08
#define WIFI_EEPROM_MAGIC   0x5746u     /* "WF"，小端 */

#define AP_MAX              16
#define SSID_MAX            32
#define PASS_MAX            64

typedef struct {
    char ssid[SSID_MAX + 1];
    char pass[PASS_MAX + 1];
} wifi_ap_t;

static wifi_ap_t s_ap[AP_MAX];
static int       s_ap_cnt;
static int       s_ap_status = 0;   /* 0=文件都没找到 1=有文件但没条目 2=读到了 */
static char      s_last_ssid[SSID_MAX + 1];

static bool          s_enabled;
static bool          s_inited;
static bool          s_started;
static wifi_state_t  s_state = WIFI_ST_OFF;
static char          s_cur_ssid[SSID_MAX + 1];

static esp_netif_t          *s_netif;
static esp_timer_handle_t    s_retry_timer;
static int                   s_retry;

/* 网络对时（SNTP）策略：
 *   - 只在拿到 IP 之后才起 SNTP，WiFi 关着 / 没连着时一个包都不发；
 *   - 对上一次就停（不再周期轮询），之后靠系统 RTC 自己往后推算；
 *   - 断线重连后如果距离上次对时已经超过 CLOCK_RESYNC_US 才再去对一次，
 *     对失败也无所谓——旧的时间基准继续推算，界面照常显示。 */
#define CLOCK_RESYNC_US  (6LL * 3600 * 1000000)   /* 6 小时以上才重新对时 */
#define CLOCK_GIVEUP_US  (120LL * 1000000)        /* 一轮最多等 2 分钟 */
#define CLOCK_RETRY_US   (60LL * 1000000)         /* 一轮失败后隔 60 秒再来 */
#define CLOCK_MAX_TRIES  4                        /* 开机后最多试 4 轮 */

static bool                  s_sntp_started;
static bool                  s_sntp_stop_pending;
static volatile bool         s_time_synced;
static int64_t               s_last_sync_us;      /* 上次对时成功的时刻 */
static int64_t               s_sntp_start_us;     /* 这一轮 SNTP 起来的时刻 */
static int                   s_sntp_tries;        /* 已经起过几轮 */
static int64_t               s_sntp_retry_at_us;  /* 下一轮的重试时刻，0 = 不重试 */

/* ================================================================
 *  网络时间
 * ================================================================ */

/** SNTP 同步成功回调（在 lwIP 的事件任务里跑） */
static void sntp_sync_cb(struct timeval *tv)
{
    (void)tv;
    s_time_synced   = true;
    s_last_sync_us  = esp_timer_get_time();
    /* 不能在本任务里直接 esp_sntp_stop()（会删掉自己），交给 clock_service() */
    s_sntp_stop_pending = true;
    time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    ESP_LOGI(TAG, "SNTP 已对时：%04d-%02d-%02d %02d:%02d:%02d",
             tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
             tm.tm_hour, tm.tm_min, tm.tm_sec);
    s_sntp_tries       = 0;
    s_sntp_retry_at_us = 0;
}

static void clock_start(void)
{
    if (s_sntp_started) {
        return;
    }
    s_sntp_started  = true;
    s_sntp_start_us = esp_timer_get_time();
    s_sntp_tries++;

    /* 本地时区固定 UTC+8（中国没有夏令时，写死 CST-8 最省事） */
    setenv("TZ", "CST-8", 1);
    tzset();

    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    /* 国内服务器优先，连不上再走公共池。
     * 第 0 个直接给 IP：刚拿到 IP 那几秒 DNS 经常还没就绪，按域名解析会直接失败，
     * 用 IP 就绕开这一步。（CONFIG_LWIP_SNTP_MAX_SERVERS 必须是 4，
     * 默认值 1 的话后面的服务器根本不会被查询——这就是"时间有时对得上有时对不上"
     * 的主因：唯一那台丢了包/解析失败，这次开机就再也对不上。） */
    esp_sntp_setservername(0, "203.107.6.88");      /* ntp.aliyun.com 的 A 记录 */
    esp_sntp_setservername(1, "ntp.aliyun.com");
    esp_sntp_setservername(2, "cn.pool.ntp.org");
    esp_sntp_setservername(3, "pool.ntp.org");
    esp_sntp_set_time_sync_notification_cb(sntp_sync_cb);
    /* 默认的同步间隔是 1 小时：第一个包一发出去就被丢（刚拿到 IP 时 ARP/DNS
     * 还没就绪是常事），下一次要等 1 小时，等于这次开机永远对不上。
     * 这里改成 15 秒（lwIP 下限），2 分钟里能发好几轮，成功率明显不一样。 */
    esp_sntp_set_sync_interval(15000);
    esp_sntp_init();
    ESP_LOGI(TAG, "SNTP 已启动（第 %d 轮），等这次对时结果", s_sntp_tries);
}

/** 拿到 IP 时调：刚对过时就完全不碰网络，靠本地推算 */
static void clock_maybe_sync(void)
{
    if (s_time_synced && s_last_sync_us != 0 &&
        esp_timer_get_time() - s_last_sync_us < CLOCK_RESYNC_US) {
        ESP_LOGI(TAG, "距离上次对时不到 6 小时，不重新对时");
        return;
    }
    clock_start();
}

/** 停止 SNTP 的延迟处理（在 UI 任务上下文里跑，可以安全 stop） */
static void clock_service(void)
{
    if (s_sntp_stop_pending) {
        s_sntp_stop_pending = false;
        if (s_sntp_started) {
            esp_sntp_stop();
            s_sntp_started = false;
            ESP_LOGI(TAG, "对时结束，后面靠本地时间推算");
        }
        return;
    }

    int64_t now = esp_timer_get_time();

    /* 上一轮超时了：连着 WiFi 的话隔 60 秒再起一轮，最多 CLOCK_MAX_TRIES 轮 */
    if (s_sntp_retry_at_us != 0 && now >= s_sntp_retry_at_us) {
        s_sntp_retry_at_us = 0;
        if (s_state == WIFI_ST_CONNECTED && !s_time_synced) {
            clock_start();
            return;
        }
    }

    if (s_sntp_started && !s_time_synced && now - s_sntp_start_us > CLOCK_GIVEUP_US) {
        esp_sntp_stop();
        s_sntp_started = false;
        if (s_state == WIFI_ST_CONNECTED && s_sntp_tries < CLOCK_MAX_TRIES) {
            s_sntp_retry_at_us = now + CLOCK_RETRY_US;
            ESP_LOGW(TAG, "对时超时（第 %d 轮），60 秒后重试", s_sntp_tries);
        } else {
            ESP_LOGW(TAG, "对时超时，放弃（时间先不显示）");
        }
    }
}

bool wifi_link_clock_ready(void)
{
    /* 纯查询，**不能**在这里调 clock_service()：
     * 本函数会被日志钩子（logfile_vprintf → now_tm）在任意任务里调用，
     * 包括 lwIP 的 tcpip 任务（SNTP 回调打印“SNTP 已对时”就是在那跑）。
     * clock_service() 会调 esp_sntp_stop() → tcpip_callback()，
     * 在 tcpip 任务里往自己的邮箱 post，极端情况下会把网络任务卡死。
     * 停 SNTP / 超时处理统一交给 UI 任务每帧调用的 wifi_link_clock_poll()。 */
    return s_time_synced && s_state == WIFI_ST_CONNECTED;
}

void wifi_link_clock_poll(void)
{
    clock_service();
}

bool wifi_link_clock_now(struct tm *out)
{
    if (out == NULL || !wifi_link_clock_ready()) {
        return false;
    }
    time_t now = time(NULL);
    localtime_r(&now, out);
    return true;
}

/* ================================================================
 *  IP 定位（城市级）
 *
 *  板子没有 GPS，只能走「公网出口 IP → 城市」这条路：连上 WiFi 后发一个
 *  HTTP GET（不走 TLS，省内存），返回里带省市名。精度到城市，误差几十
 *  公里——这是 IP 定位本身的天花板，不是实现问题；手机热点 / 代理出口
 *  会落到运营商网关所在城市。
 *
 *  请求放在独立任务里跑（6 秒超时 × 最多 3 个源），不占 UI 线程。
 *  结果只存 RAM：每次开机查一次，失败冷却 10 分钟再试。
 * ================================================================ */
/* 地理位置显示已从界面删除；这里直接关掉 IP 定位请求，省流量和任务 */
#define GEO_ENABLE        0

#define GEO_TEXT_MAX      40
#define GEO_BUF_MAX       2048
#define GEO_TIMEOUT_MS    6000
#define GEO_RETRY_US      (10LL * 60 * 1000000)    /* 失败后 10 分钟内不再试 */
#define GEO_STALE_US      (12LL * 3600 * 1000000)  /* 超过 12 小时重新查 */

static char          s_geo[GEO_TEXT_MAX + 1];
static volatile bool s_geo_ready;
static volatile bool s_geo_busy;
static int64_t       s_geo_try_us;      /* 上次失败的时刻 */
static int64_t       s_geo_ok_us;       /* 上次成功的时刻 */

bool wifi_link_geo_ready(void)
{
    return s_geo_ready;
}

const char *wifi_link_geo_text(void)
{
    return s_geo;
}

/** UTF-8 合法性检查：用来看返回是不是被服务器按 GBK 发了（那样会花屏） */
static bool geo_utf8_valid(const char *s)
{
    const unsigned char *p = (const unsigned char *)s;
    while (*p) {
        int need;
        if (*p < 0x80)            need = 0;
        else if ((*p & 0xE0) == 0xC0) need = 1;
        else if ((*p & 0xF0) == 0xE0) need = 2;
        else if ((*p & 0xF8) == 0xF0) need = 3;
        else return false;
        p++;
        for (int i = 0; i < need; i++) {
            if ((*p & 0xC0) != 0x80) return false;
            p++;
        }
    }
    return true;
}

/** 按 UTF-8 字符边界截断到不超过 n-1 字节 */
static void geo_copy(char *dst, size_t n, const char *src, size_t len)
{
    size_t cut = (len < n - 1) ? len : n - 1;
    while (cut > 0 && ((unsigned char)src[cut] & 0xC0) == 0x80) {
        cut--;                          /* 别把一个汉字劈两半 */
    }
    memcpy(dst, src, cut);
    dst[cut] = '\0';
}

/** 拼出显示用的位置文本：国内「省+市」，国外「城市, 国家」 */
static bool geo_join(const char *country, const char *region, const char *city,
                     char *out, size_t n)
{
    char tmp[96];
    tmp[0] = '\0';

    bool cn = (country && (strstr(country, "中国") != NULL ||
                           strcmp(country, "China") == 0));

    if (cn) {
        const char *r = region ? region : "";
        const char *c = city ? city : "";
        /* 直辖市省=市（"北京市"+"北京市"），别重复 */
        if (c[0] && r[0] && strcmp(r, c) == 0) {
            snprintf(tmp, sizeof(tmp), "%s", c);
        } else {
            snprintf(tmp, sizeof(tmp), "%s%s", r, c);
        }
        if (tmp[0] == '\0' && country) {
            snprintf(tmp, sizeof(tmp), "%s", country);
        }
    } else if (city && city[0] && country && country[0]) {
        snprintf(tmp, sizeof(tmp), "%s, %s", city, country);   /* ASCII，16 号能画 */
    } else if (country && country[0]) {
        snprintf(tmp, sizeof(tmp), "%s", country);
    }

    if (tmp[0] == '\0') {
        return false;
    }
    geo_copy(out, n, tmp, strlen(tmp));
    return out[0] != '\0';
}

/** 一次 HTTP GET，把响应正文读进 dst（最多 n-1 字节）；返回读到的字节数 */
static int geo_http_get(const char *url, char *dst, size_t n)
{
    esp_http_client_config_t cfg = {
        .url        = url,
        .timeout_ms = GEO_TIMEOUT_MS,
        .buffer_size = 512,
    };
    esp_http_client_handle_t h = esp_http_client_init(&cfg);
    if (h == NULL) {
        return -1;
    }

    /* 这些接口对没 UA 的请求偶尔直接 403 */
    esp_http_client_set_header(h, "User-Agent", "Mozilla/5.0 (ESP32)");
    esp_http_client_set_header(h, "Accept", "application/json, text/plain, */*");

    int ret = -1;
    if (esp_http_client_open(h, 0) == ESP_OK) {
        esp_http_client_fetch_headers(h);
        if (esp_http_client_get_status_code(h) == 200) {
            size_t got = 0;
            while (got + 1 < n) {
                int r = esp_http_client_read(h, dst + got, (int)(n - 1 - got));
                if (r <= 0) break;
                got += (size_t)r;
            }
            dst[got] = '\0';
            ret = (int)got;
        }
        esp_http_client_close(h);
    }
    esp_http_client_cleanup(h);
    return ret;
}

/**
 * GB2312 双字节 → UTF-8（国内定位接口都按 GBK 发中文，屏幕字库却是 Unicode
 * 索引；不转就会花屏/问号）。表在 gbk_table.h 里，只占 Flash。
 * 遇到 GB2312 以外的字节返回 false，调用方换下一个源。
 */
static bool geo_gbk_to_utf8(const char *src, size_t len, char *out, size_t n)
{
    size_t o = 0;
    for (size_t i = 0; i < len; ) {
        unsigned char c = (unsigned char)src[i];
        uint32_t cp;
        if (c < 0x80) {
            cp = c;
            i++;
        } else if (c >= 0xA1 && c <= 0xF7 && i + 1 < len) {
            unsigned char c2 = (unsigned char)src[i + 1];
            if (c2 < 0xA1 || c2 > 0xFE) {
                return false;
            }
            cp = s_gbk_uni[(c - 0xA1) * GBK_TABLE_COLS + (c2 - 0xA1)];
            if (cp == 0) {
                return false;
            }
            i += 2;
        } else {
            return false;
        }

        size_t need = (cp < 0x80) ? 1 : (cp < 0x800) ? 2 : 3;
        if (o + need >= n) {
            break;
        }
        if (need == 1) {
            out[o++] = (char)cp;
        } else if (need == 2) {
            out[o++] = (char)(0xC0 | (cp >> 6));
            out[o++] = (char)(0x80 | (cp & 0x3F));
        } else {
            out[o++] = (char)(0xE0 | (cp >> 12));
            out[o++] = (char)(0x80 | ((cp >> 6) & 0x3F));
            out[o++] = (char)(0x80 | (cp & 0x3F));
        }
    }
    out[o] = '\0';
    return o > 0;
}

/** 搜狐 cityjson：var returnCitySN = {"cname": "广东省深圳市", ...}（GBK 或 UTF-8） */
static bool geo_parse_sohu(const char *body, char *out, size_t n)
{
    const char *p = strstr(body, "\"cname\"");
    if (p == NULL) return false;
    p = strchr(p, ':');
    if (p == NULL) return false;
    p++;
    while (*p == ' ') p++;
    if (*p != '"') return false;
    p++;
    const char *e = strchr(p, '"');
    if (e == NULL || e == p) return false;

    char raw[128];
    size_t len = (size_t)(e - p);
    if (len >= sizeof(raw)) len = sizeof(raw) - 1;
    memcpy(raw, p, len);
    raw[len] = '\0';

    char u8[GEO_TEXT_MAX * 3 + 1];
    const char *txt = raw;
    if (!geo_utf8_valid(raw)) {
        if (!geo_gbk_to_utf8(raw, len, u8, sizeof(u8))) return false;
        txt = u8;
    }

    if (txt[0] == '\0') return false;
    /* 内网/未知的情况给了也没意义 */
    if (strstr(txt, "未知") || strstr(txt, "局域网") || strstr(txt, "内网")) return false;

    geo_copy(out, n, txt, strlen(txt));
    return out[0] != '\0';
}

/** ipip.net 文本：当前 IP：1.2.3.4  来自于：中国 山东 青岛  移动（UTF-8 或 GBK） */
static bool geo_parse_ipip(const char *body, char *out, size_t n)
{
    char u8[256];
    const char *txt = body;
    if (!geo_utf8_valid(body)) {
        if (!geo_gbk_to_utf8(body, strlen(body), u8, sizeof(u8))) return false;
        txt = u8;
    }

    const char *p = strstr(txt, "来自于：");
    if (p == NULL) return false;
    p += strlen("来自于：");
    while (*p == ' ') p++;

    const char *e = strchr(p, '\n');
    if (e == NULL) e = p + strlen(p);
    while (e > p && (e[-1] == ' ' || e[-1] == '\r')) e--;

    char tmp[GEO_TEXT_MAX * 3 + 1];
    size_t len = (size_t)(e - p);
    if (len >= sizeof(tmp)) len = sizeof(tmp) - 1;
    memcpy(tmp, p, len);
    tmp[len] = '\0';
    if (tmp[0] == '\0') return false;

    /* 格式是「国家 省 市  运营商」，运营商和前面用两个空格隔开，
     * 屏幕第三行只放得下省市，把它连同后面的东西一起砍掉。
     * 用"以空格分隔的第 4 段"判断，单空格双空格都能处理。 */
    int fields = 0;
    bool prev_space = true;
    for (char *q = tmp; *q; q++) {
        if (*q == ' ') {
            prev_space = true;
            continue;
        }
        if (prev_space) {
            fields++;
            if (fields == 4) {          /* 第 4 段开始 = 运营商，从这里截断 */
                char *end = q;
                while (end > tmp && end[-1] == ' ') end--;
                *end = '\0';
                break;
            }
            prev_space = false;
        }
    }
    if (tmp[0] == '\0') return false;

    geo_copy(out, n, tmp, strlen(tmp));
    return out[0] != '\0';
}

/** ip-api.com：{"status":"success","country":"中国","regionName":"广东省","city":"深圳市"} */
static bool geo_parse_ipapi(const char *body, char *out, size_t n)
{
    cJSON *root = cJSON_Parse(body);
    if (root == NULL) return false;

    bool ok = false;
    const cJSON *st = cJSON_GetObjectItemCaseSensitive(root, "status");
    if (cJSON_IsString(st) && strcmp(st->valuestring, "success") == 0) {
        const cJSON *c  = cJSON_GetObjectItemCaseSensitive(root, "country");
        const cJSON *r  = cJSON_GetObjectItemCaseSensitive(root, "regionName");
        const cJSON *ci = cJSON_GetObjectItemCaseSensitive(root, "city");
        ok = geo_join(cJSON_IsString(c) ? c->valuestring : NULL,
                      cJSON_IsString(r) ? r->valuestring : NULL,
                      cJSON_IsString(ci) ? ci->valuestring : NULL, out, n);
    }
    cJSON_Delete(root);
    return ok;
}


/** 后台任务：按顺序试几个源，拿到就收工 */
static void geo_task(void *arg)
{
    (void)arg;
    char *body = malloc(GEO_BUF_MAX);
    char out[GEO_TEXT_MAX + 1];
    out[0] = '\0';

    if (body != NULL) {
        static const struct {
            const char *url;
            bool (*parse)(const char *, char *, size_t);
        } src[] = {
            /* ipip 的库最准（实测同一出口 IP：ipip 给青岛，ip-api 给济南），排第一 */
            { "http://myip.ipip.net", &geo_parse_ipip },
            { "http://pv.sohu.com/cityjson?ie=utf-8", &geo_parse_sohu },
            { "http://ip-api.com/json/?lang=zh-CN&fields=status,country,regionName,city",
              &geo_parse_ipapi },
        };

        for (size_t i = 0; i < sizeof(src) / sizeof(src[0]); i++) {
            int n = geo_http_get(src[i].url, body, GEO_BUF_MAX);
            if (n <= 0) {
                ESP_LOGW(TAG, "定位源 %u 无响应 (%d)", (unsigned)i + 1, n);
                continue;
            }
            if (src[i].parse(body, out, sizeof(out))) {
                ESP_LOGI(TAG, "IP 定位成功（源 %u）：%s", (unsigned)i + 1, out);
                break;
            }
            ESP_LOGW(TAG, "定位源 %u 返回看不懂/不完整，换下一个", (unsigned)i + 1);
            ESP_LOGW(TAG, "  响应开头: %.64s", body);   /* 排查用：看到原文才知道是编码还是格式 */
        }
        free(body);
    }

    int64_t now = esp_timer_get_time();
    if (out[0] != '\0') {
        snprintf(s_geo, sizeof(s_geo), "%s", out);
        s_geo_ready  = true;
        s_geo_ok_us  = now;
    } else {
        s_geo_try_us = now;
        ESP_LOGW(TAG, "IP 定位没拿到结果，10 分钟后再试");
    }
    s_geo_busy = false;
    vTaskDelete(NULL);
}

/** 拿到 IP 之后调：该查就起一个任务去查 */
static void geo_maybe_start(void)
{
#if !GEO_ENABLE
    return;
#endif
    if (s_geo_busy) {
        return;
    }
    int64_t now = esp_timer_get_time();
    if (s_geo_ready) {
        if (now - s_geo_ok_us < GEO_STALE_US) {
            return;
        }
    } else if (s_geo_try_us != 0 && now - s_geo_try_us < GEO_RETRY_US) {
        return;
    }

    s_geo_busy = true;
    if (xTaskCreate(geo_task, "geo_ip", 6144, NULL, 3, NULL) != pdPASS) {
        s_geo_busy  = false;
        s_geo_try_us = now;
        ESP_LOGW(TAG, "定位任务创建失败");
    }
}

#define WIFI_RETRY_MAX      8           /* 断线自动重试次数，用完就停在 FAIL */
#define WIFI_RETRY_MS       3000

/* ================================================================
 *  EEPROM：只存一个开关
 * ================================================================ */
static void wifi_flag_load(void)
{
    uint8_t buf[8] = {0};
    uint16_t magic = 0;

    if (at24c02_read(WIFI_EEPROM_ADDR, buf, sizeof(buf)) != ESP_OK) {
        s_enabled = false;
        return;
    }
    memcpy(&magic, buf, 2);
    if (magic != WIFI_EEPROM_MAGIC) {
        /* 第一次烧这版固件 / EEPROM 是空白：默认关 */
        s_enabled = false;
        return;
    }
    /* 只认 0 / 1，别的值（写一半断电）当关处理 */
    s_enabled = (buf[2] == 1);
    ESP_LOGI(TAG, "开关(EEPROM) = %s", s_enabled ? "开" : "关");
}

static void wifi_flag_save(void)
{
    uint8_t buf[8] = {0};
    uint16_t magic = WIFI_EEPROM_MAGIC;
    memcpy(buf, &magic, 2);
    buf[2] = s_enabled ? 1 : 0;
    esp_err_t r = at24c02_write(WIFI_EEPROM_ADDR, buf, sizeof(buf));
    if (r != ESP_OK) {
        ESP_LOGW(TAG, "开关写 EEPROM 失败: %s", esp_err_to_name(r));
    }
}

/* ================================================================
 *  SD 卡：热点表 + 上次连的 SSID
 * ================================================================ */
static char *trim(char *s)
{
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') s++;
    char *e = s + strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t' || e[-1] == '\r' || e[-1] == '\n')) {
        *--e = '\0';
    }
    return s;
}

/**
 * @brief 读一个热点表文件
 * @param opened   输出：文件是否打得开（用来区分「没有这个文件」和「文件里没条目」）
 *
 * 分隔符 **TAB 和 | 都认**（PC 上编辑时 TAB 很容易被空格/竖线代替，
 * 老模板也是 `SSID|密码`，不认的话用户会以为表是空的）。
 * SSID 里允许有普通空格，所以不拿空格当分隔符。
 * 兼容 UTF-8 BOM 和 Windows 换行。
 */
static int wifi_ap_load_file(const char *path, bool *opened)
{
    int cnt = 0;

    *opened = false;
    FILE *f = fopen(path, "r");
    if (f == NULL) {
        return 0;
    }
    *opened = true;

    char line[160];
    bool first = true;
    while (cnt < AP_MAX && fgets(line, sizeof(line), f)) {
        char *s = line;
        if (first) {
            /* 记事本存 UTF-8 会加 BOM，不跳过的话第一行认不出 '#' */
            if ((unsigned char)s[0] == 0xEF && (unsigned char)s[1] == 0xBB &&
                (unsigned char)s[2] == 0xBF) {
                s += 3;
            }
            first = false;
        }
        s = trim(s);
        if (*s == '\0' || *s == '#') continue;

        char *sep = strpbrk(s, "\t|");
        char *ssid = s;
        char *pass = "";
        if (sep) {
            *sep = '\0';
            pass = trim(sep + 1);
        }
        ssid = trim(ssid);

        if (*ssid == '\0') continue;
        snprintf(s_ap[cnt].ssid, sizeof(s_ap[cnt].ssid), "%s", ssid);
        snprintf(s_ap[cnt].pass, sizeof(s_ap[cnt].pass), "%s", pass);
        cnt++;
    }
    fclose(f);
    return cnt;
}

void wifi_link_ap_reload(void)
{
    /* 依次找：config/wifi.cfg（主格式）→ 根目录 wifi.cfg → 根目录 wifi.txt（老模板）。
     * 记一下每个文件是否存在，最后日志里说清楚到底是「文件没找到」还是
     * 「文件在但一行有效条目都没有」——不然用户只看屏幕上「SD卡无热点表」分不清。 */
    static const char *const paths[] = {
        WIFI_CFG_PATH,
        "/sdcard/wifi.cfg",
        WIFI_LEGACY_PATH,
    };
    bool any_open = false;

    s_ap_cnt = 0;
    for (size_t i = 0; i < sizeof(paths) / sizeof(paths[0]); i++) {
        bool opened = false;
        int n = wifi_ap_load_file(paths[i], &opened);
        any_open = any_open || opened;
        if (n > 0) {
            s_ap_cnt = n;
            s_ap_status = 2;
            ESP_LOGI(TAG, "热点表 %d 条 (来自 %s)", n, paths[i]);
            return;
        }
        if (opened) {
            ESP_LOGW(TAG, "%s 打开了但没有有效条目（全被注释掉 / 以 # 开头）", paths[i]);
        }
    }
    if (!any_open) {
        ESP_LOGW(TAG, "热点表文件一个都没找到（找不到 %s）", WIFI_CFG_PATH);
    }
    s_ap_status = any_open ? 1 : 0;
}

int wifi_link_ap_status(void)
{
    return s_ap_status;
}

static void wifi_last_load(void)
{
    s_last_ssid[0] = '\0';

    FILE *f = fopen(WIFI_LAST_PATH, "r");
    if (f == NULL) return;

    char line[SSID_MAX + 8];
    if (fgets(line, sizeof(line), f)) {
        snprintf(s_last_ssid, sizeof(s_last_ssid), "%s", trim(line));
    }
    fclose(f);
    ESP_LOGI(TAG, "上次热点 = \"%s\"", s_last_ssid);
}

static void wifi_last_save(const char *ssid)
{
    snprintf(s_last_ssid, sizeof(s_last_ssid), "%s", ssid ? ssid : "");

    if (mkdir(WIFI_CFG_DIR, 0777) != 0 && errno != EEXIST) {
        ESP_LOGW(TAG, "mkdir %s 失败: %s", WIFI_CFG_DIR, strerror(errno));
    }
    FILE *f = fopen(WIFI_LAST_PATH, "w");
    if (f == NULL) {
        ESP_LOGW(TAG, "写 %s 失败: %s", WIFI_LAST_PATH, strerror(errno));
        return;
    }
    fprintf(f, "%s\n", s_last_ssid);
    fclose(f);
}

/** 在表里找 SSID 的密码；找不到返回 NULL */
static const char *wifi_find_pass(const char *ssid)
{
    for (int i = 0; i < s_ap_cnt; i++) {
        if (strcmp(s_ap[i].ssid, ssid) == 0) {
            return s_ap[i].pass;
        }
    }
    return NULL;
}

/* ================================================================
 *  WiFi 驱动
 * ================================================================ */
static void wifi_retry_cb(void *arg)
{
    (void)arg;
    if (s_enabled && s_started) {
        ESP_LOGI(TAG, "重连第 %d 次", s_retry);
        esp_wifi_connect();
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;

    if (base == WIFI_EVENT) {
        switch (id) {
        case WIFI_EVENT_STA_START:
            /* 这里不放 connect：目标 SSID 由 wifi_apply_ssid() 统一配，
             * 两边都连会多出一次注定失败的连接尝试。 */
            ESP_LOGI(TAG, "STA 已启动");
            break;

        case WIFI_EVENT_STA_CONNECTED:
            ESP_LOGI(TAG, "已关联 AP，等 IP...");
            s_state = WIFI_ST_CONNECTING;
            break;

        case WIFI_EVENT_STA_DISCONNECTED: {
            const wifi_event_sta_disconnected_t *d =
                (const wifi_event_sta_disconnected_t *)data;
            s_cur_ssid[0] = '\0';

            /* 断线期间不发对时包；已经对过的旧基准继续推算 */
            if (s_sntp_started) {
                s_sntp_stop_pending = true;
            }
            s_sntp_retry_at_us = 0;     /* 断线了就别排重试，等重连后再说 */

            if (!s_enabled || !s_started) {
                s_state = WIFI_ST_OFF;
                break;
            }

            s_retry++;
            if (s_retry <= WIFI_RETRY_MAX) {
                s_state = WIFI_ST_CONNECTING;
                ESP_LOGW(TAG, "断开 (reason=%d)，%d ms 后重试 %d/%d",
                         d ? d->reason : -1, WIFI_RETRY_MS, s_retry, WIFI_RETRY_MAX);
                esp_timer_stop(s_retry_timer);
                esp_timer_start_once(s_retry_timer, WIFI_RETRY_MS * 1000);
            } else {
                s_state = WIFI_ST_FAIL;
                ESP_LOGW(TAG, "断开 (reason=%d)，重试次数用完，停在 FAIL",
                         d ? d->reason : -1);
            }
            break;
        }

        default:
            break;
        }
        return;
    }

    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = (const ip_event_got_ip_t *)data;
        if (e) {
            ESP_LOGI(TAG, "拿到 IP: " IPSTR, IP2STR(&e->ip_info.ip));
        }
        snprintf(s_cur_ssid, sizeof(s_cur_ssid), "%s", s_last_ssid);
        s_retry  = 0;
        s_state  = WIFI_ST_CONNECTED;
        clock_maybe_sync();     /* 连上才考虑对时（刚对过就跳过） */
        geo_maybe_start();      /* 顺手查一次城市级位置（查过就跳过） */
    }
}

/** 按 s_last_ssid 配好 STA 并触发连接（栈必须已经 start） */
static esp_err_t wifi_apply_ssid(void)
{
    s_retry = 0;

    if (s_last_ssid[0] == '\0') {
        ESP_LOGI(TAG, "没有上次热点，停着等用户选");
        s_state = WIFI_ST_IDLE;
        return ESP_OK;
    }

    const char *pass = wifi_find_pass(s_last_ssid);
    if (pass == NULL) {
        ESP_LOGW(TAG, "上次热点 \"%s\" 不在 SD 表里", s_last_ssid);
        s_state = WIFI_ST_IDLE;
        return ESP_OK;
    }

    /* ssid[32] / password[64] 是定长字段（32 字节满长度的 SSID 本来就不带 '\0'），
     * 所以用 memcpy 截断，不能 snprintf——编译器会报 format-truncation。 */
    wifi_config_t wc = {0};
    size_t sl = strlen(s_last_ssid);
    if (sl > sizeof(wc.sta.ssid)) sl = sizeof(wc.sta.ssid);
    memcpy(wc.sta.ssid, s_last_ssid, sl);

    size_t pl = strlen(pass);
    if (pl > sizeof(wc.sta.password)) pl = sizeof(wc.sta.password);
    memcpy(wc.sta.password, pass, pl);
    /* 阈值放最松：WPA/WPA2/WPA3 混合热点都让连，连不上是密码问题不是阈值问题 */
    wc.sta.threshold.authmode = WIFI_AUTH_OPEN;
    wc.sta.pmf_cfg.capable = true;
    wc.sta.pmf_cfg.required = false;

    esp_err_t r = esp_wifi_set_config(WIFI_IF_STA, &wc);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "set_config: %s", esp_err_to_name(r));
        s_state = WIFI_ST_FAIL;
        return r;
    }

    s_state = WIFI_ST_CONNECTING;
    esp_wifi_disconnect();      /* 没连着的时候返回错误，无所谓 */
    esp_wifi_connect();
    ESP_LOGI(TAG, "连 \"%s\" (%s)", s_last_ssid, pass[0] ? "加密" : "开放");
    return ESP_OK;
}

/** 起 STA 并连上次的 SSID */
static esp_err_t wifi_start_sta(void)
{
    /* 不在这里起 SNTP：WiFi 关着 / 连不上时不该有对时流量，
     * 等 IP_EVENT_STA_GOT_IP 里再决定要不要对时 */

    if (!s_inited) {
        esp_err_t r = esp_netif_init();
        if (r != ESP_OK && r != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "netif_init: %s", esp_err_to_name(r));
            return r;
        }
        r = esp_event_loop_create_default();
        if (r != ESP_OK && r != ESP_ERR_INVALID_STATE) {
            ESP_LOGE(TAG, "event loop: %s", esp_err_to_name(r));
            return r;
        }
        if (s_netif == NULL) {
            s_netif = esp_netif_create_default_wifi_sta();
            if (s_netif == NULL) {
                ESP_LOGE(TAG, "create netif failed");
                return ESP_FAIL;
            }
        }

        wifi_init_config_t icfg = WIFI_INIT_CONFIG_DEFAULT();
        r = esp_wifi_init(&icfg);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "esp_wifi_init: %s", esp_err_to_name(r));
            return r;
        }
        /* 配置只放 RAM：不要因为连个 WiFi 就往 NVS 里反复写 */
        esp_wifi_set_storage(WIFI_STORAGE_RAM);
        esp_wifi_set_mode(WIFI_MODE_STA);

        esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                           &wifi_event_handler, NULL, NULL);
        esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                           &wifi_event_handler, NULL, NULL);

        const esp_timer_create_args_t ta = {
            .callback = wifi_retry_cb,
            .name     = "wifi_retry",
        };
        esp_timer_create(&ta, &s_retry_timer);

        s_inited = true;
    }

    if (s_started) {
        /* 栈已经起来了（比如在页面上换了一个热点）：只换目标，不重启射频 */
        return wifi_apply_ssid();
    }

    esp_err_t r = esp_wifi_start();
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_start: %s", esp_err_to_name(r));
        return r;
    }
    s_started = true;
    return wifi_apply_ssid();
}

/* ================================================================
 *  对外接口
 * ================================================================ */
esp_err_t wifi_link_boot(void)
{
    wifi_flag_load();
    wifi_last_load();
    wifi_link_ap_reload();

    if (!s_enabled) {
        s_state = WIFI_ST_OFF;
        ESP_LOGI(TAG, "开机：WiFi 开关是关的，不自动连接");
        return ESP_OK;
    }

    /* 开机自动连「上一次连上的热点」：
     *   - 有 wifi_last 且这个 SSID 还在表里 → 直接连它；
     *   - wifi_last 没有 / 那个热点已经从 wifi.cfg 里删了 → 退一步连表里第一个，
     *     连上之后会把新的「上次」写回去，下次就跟它了。 */
    if (s_last_ssid[0] == '\0' || wifi_find_pass(s_last_ssid) == NULL) {
        if (s_ap_cnt > 0) {
            ESP_LOGI(TAG, "开机：上次的热点不可用，改用表里第一个 \"%s\"", s_ap[0].ssid);
            wifi_last_save(s_ap[0].ssid);
        } else {
            ESP_LOGW(TAG, "开机：表里一个热点都没有，WiFi 起来后停着");
        }
    } else {
        ESP_LOGI(TAG, "开机自动连接 \"%s\"", s_last_ssid);
    }

    return wifi_start_sta();
}

bool wifi_link_enabled(void)
{
    return s_enabled;
}

esp_err_t wifi_link_set_enabled(bool on)
{
    if (on == s_enabled) {
        return ESP_OK;
    }
    s_enabled = on;
    wifi_flag_save();

    if (on) {
        return wifi_start_sta();
    }

    /* 关：停射频、撤销重试，状态回到 OFF */
    s_cur_ssid[0] = '\0';
    s_state = WIFI_ST_OFF;
    s_retry = 0;
    if (s_retry_timer) {
        esp_timer_stop(s_retry_timer);
    }
    if (s_started) {
        esp_wifi_disconnect();
        esp_wifi_stop();
        s_started = false;
    }
    ESP_LOGI(TAG, "WiFi 已关闭");
    return ESP_OK;
}

wifi_state_t wifi_link_state(void)
{
    return s_state;
}

const char *wifi_link_cur_ssid(void)
{
    return s_cur_ssid;
}

const char *wifi_link_last_ssid(void)
{
    return s_last_ssid;
}

int wifi_link_ap_count(void)
{
    return s_ap_cnt;
}

const char *wifi_link_ap_ssid(int i)
{
    if (i < 0 || i >= s_ap_cnt) return "";
    return s_ap[i].ssid;
}

bool wifi_link_ap_open(int i)
{
    if (i < 0 || i >= s_ap_cnt) return false;
    return s_ap[i].pass[0] == '\0';
}

esp_err_t wifi_link_connect_index(int i)
{
    if (i < 0 || i >= s_ap_cnt) return ESP_ERR_INVALID_ARG;

    wifi_last_save(s_ap[i].ssid);
    s_retry = 0;

    if (!s_enabled) {
        s_enabled = true;
        wifi_flag_save();
    }
    return wifi_start_sta();
}
