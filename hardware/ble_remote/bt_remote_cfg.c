/**
 * @file bt_remote_cfg.c
 * @brief 蓝牙遥控设置读写
 *   name_suffix → AT24C02 0x28 (magic 'B' at 0x28, value at 0x29)
 *   蓝牙总开关 → AT24C02 0x20 buf[4]（SW 块，和 ui.c 共享）
 *   其余参数 → SD 卡 /sdcard/config/bt/bt_remote.cfg（文本格式）
 */
#include "bt_remote_cfg.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <errno.h>
#include "esp_log.h"
#include "at24c02.h"

#define TAG "BT_CFG"
#define CFG_DIR "/sdcard/config"

#define BT_EEPROM_ADDR   0x28
#define BT_EEPROM_MAGIC  'B'
#define BT_HOST_EEPROM_ADDR 0x2A
#define BT_HOST_EEPROM_MAGIC 0x48

/* SW 开关块（和 ui.c prefs_save_switches 共享同一页）
 *  buf[0..1] = "SW" magic (0x5753 小端)
 *  buf[2]    = CRC（buf[3..7] 异或 + 0xA5 种子）
 *  buf[3]    = 用户亮度
 *  buf[4]    = 蓝牙总开关 (新，FW67)
 *  buf[5]    = 蜂鸣器开关
 *  buf[6]    = 音调
 *  buf[7]    = 开机音乐
 */
#define SW_EEPROM_ADDR   0x20
#define SW_EEPROM_MAGIC  0x5753u

static uint8_t sw_state_crc_local(const uint8_t *buf)
{
    uint8_t c = 0xA5;
    for (int i = 3; i < 8; i++) c = (uint8_t)(c ^ buf[i]);
    return c;
}

static void bt_switch_load(uint8_t *out_on)
{
    uint8_t buf[8] = { 0 };
    uint16_t magic = 0;
    if (at24c02_read(SW_EEPROM_ADDR, buf, sizeof(buf)) != ESP_OK) {
        *out_on = 1;
        return;
    }
    memcpy(&magic, buf, 2);
    if (magic != SW_EEPROM_MAGIC || buf[2] != sw_state_crc_local(buf)) {
        *out_on = 1;
        return;
    }
    *out_on = (buf[4] == 1) ? 1 : 0;
    ESP_LOGI(TAG, "蓝牙开关(EEPROM 0x%02X buf[4]) = %s",
             SW_EEPROM_ADDR, *out_on ? "开" : "关");
}

static void bt_switch_save(uint8_t on)
{
    uint8_t buf[8] = { 0 };
    uint16_t magic = SW_EEPROM_MAGIC;
    memcpy(buf, &magic, 2);
    buf[2] = 0;
    buf[3] = 0;
    buf[4] = on ? 1 : 0;
    buf[5] = 0;
    buf[6] = 0;
    buf[7] = 0;

    /* 先读回来保持其他字段不变（亮度/蜂鸣器/音调/开机音乐） */
    if (at24c02_read(SW_EEPROM_ADDR, buf, sizeof(buf)) == ESP_OK) {
        memcpy(&magic, buf, 2);
        if (magic == SW_EEPROM_MAGIC && buf[2] == sw_state_crc_local(buf)) {
            buf[4] = on ? 1 : 0;
            buf[2] = sw_state_crc_local(buf);
            esp_err_t r = at24c02_write(SW_EEPROM_ADDR, buf, sizeof(buf));
            if (r == ESP_OK) {
                ESP_LOGI(TAG, "蓝牙开关写入 EEPROM 0x%02X: %s",
                         SW_EEPROM_ADDR, on ? "开" : "关");
            } else {
                ESP_LOGW(TAG, "蓝牙开关写 EEPROM 失败: 0x%x", (unsigned)r);
            }
            return;
        }
    }
    /* 读不回来或 CRC 不对：只写蓝牙开关字节，其他全部填 0 */
    buf[4] = on ? 1 : 0;
    buf[2] = sw_state_crc_local(buf);
    buf[0] = (uint8_t)(SW_EEPROM_MAGIC & 0xFF);
    buf[1] = (uint8_t)((SW_EEPROM_MAGIC >> 8) & 0xFF);
    esp_err_t r = at24c02_write(SW_EEPROM_ADDR, buf, sizeof(buf));
    if (r != ESP_OK) ESP_LOGW(TAG, "蓝牙开关写 EEPROM 失败(重建): 0x%x", (unsigned)r);
}

void bt_remote_cfg_defaults(bt_remote_cfg_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->name_suffix  = 0x01;
    /* 默认拉满发射功率（+9dBm）。
     * 原来是 0dBm，实测手机/PC 搜到的 RSSI 常年 -90dBm 左右，
     * 扫描十几次才冒一个广播包，连接请求几乎必然超时——
     * 用户体验就是"蓝牙几乎没法用"。这块板有独立天线、又是插 USB 使用，
     * 没必要为省电牺牲链路质量，默认给最大档。 */
    cfg->tx_power     = 9;
    cfg->interval_idx = 1;
    cfg->auto_conn    = 1;
        cfg->host_en      = 1;
    cfg->bt_on        = 1;
}

void bt_remote_cfg_name(const bt_remote_cfg_t *cfg, char *buf, size_t bufsz)
{
    snprintf(buf, bufsz, "ESP_0x%02X", (unsigned)cfg->name_suffix);
}

uint16_t bt_remote_cfg_interval_ms(const bt_remote_cfg_t *cfg)
{
    static const uint16_t ms[] = { 8, 15, 30, 50 };
    uint8_t i = cfg->interval_idx;
    if (i > 3) i = 1;
    return ms[i];
}

static void parse_addr(const char *s, uint8_t out[6])
{
    unsigned v[6] = { 0 };
    if (sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
        for (int i = 0; i < 6; i++) out[i] = (uint8_t)v[i];
    }
}

static void eeprom_load_name(uint8_t *out_suffix)
{
    uint8_t buf[2] = { 0xFF, 0xFF };
    if (at24c02_read(BT_EEPROM_ADDR, buf, 2) == ESP_OK && buf[0] == BT_EEPROM_MAGIC) {
        *out_suffix = buf[1];
        ESP_LOGI(TAG, "name_suffix 从 EEPROM 0x%02X 读回: ESP_0x%02X",
                 BT_EEPROM_ADDR, (unsigned)buf[1]);
    }
}

static void eeprom_save_name(uint8_t suffix)
{
    uint8_t buf[2] = { BT_EEPROM_MAGIC, suffix };
    esp_err_t r = at24c02_write(BT_EEPROM_ADDR, buf, 2);
    if (r == ESP_OK) {
        ESP_LOGI(TAG, "name_suffix 写入 EEPROM 0x%02X: ESP_0x%02X",
                 BT_EEPROM_ADDR, (unsigned)suffix);
    } else {
        ESP_LOGW(TAG, "name_suffix 写 EEPROM 失败: 0x%x", (unsigned)r);
    }
}

esp_err_t bt_remote_cfg_load(bt_remote_cfg_t *cfg)
{
    bt_remote_cfg_defaults(cfg);

    FILE *f = fopen(BT_REMOTE_CFG_PATH, "r");
    if (f != NULL) {
        char line[96];
        int ver = 0;
        while (fgets(line, sizeof(line), f)) {
            char *eq = strchr(line, '=');
            if (eq == NULL) continue;
            *eq = '\0';
            char *key = line;
            char *val = eq + 1;
            char *end = val + strlen(val);
            while (end > val && (end[-1] == '\n' || end[-1] == '\r' || end[-1] == ' ')) {
                *--end = '\0';
            }
            if (strcmp(key, "ver") == 0) {
                ver = atoi(val);
            } else if (strcmp(key, "name") == 0) {
                int n = atoi(val);
                if (n >= 0 && n <= 255) cfg->name_suffix = (uint8_t)n;
            } else if (strcmp(key, "power") == 0) {
                int p = atoi(val);
                if (p >= -12 && p <= 9) cfg->tx_power = (int8_t)p;
            } else if (strcmp(key, "interval") == 0) {
                int ms = atoi(val);
                if (ms <= 10) cfg->interval_idx = 0;
                else if (ms <= 20) cfg->interval_idx = 1;
                else if (ms <= 40) cfg->interval_idx = 2;
                else cfg->interval_idx = 3;
            } else if (strcmp(key, "auto") == 0) {
                cfg->auto_conn = (uint8_t)(atoi(val) != 0);
            } else if (strcmp(key, "last_name") == 0) {
                snprintf(cfg->last_name, sizeof(cfg->last_name), "%s", val);
            } else if (strcmp(key, "last_addr") == 0) {
                parse_addr(val, cfg->last_addr);
                cfg->last_valid = 1;
            } else if (strcmp(key, "last_type") == 0) {
                cfg->last_type = (uint8_t)atoi(val);
            }
        }
        fclose(f);
        if (ver != 1) {
            ESP_LOGW(TAG, "cfg ver=%d, keep parsed values", ver);
        }
    } else {
        ESP_LOGI(TAG, "no SD cfg (%s), use defaults + EEPROM name", strerror(errno));
    }

    /* EEPROM 里的 name_suffix 优先级最高：经常改的参数放 EEPROM 更可靠 */    {
        uint8_t hb[2] = {0xFF, 0xFF};
        if (at24c02_read(BT_HOST_EEPROM_ADDR, hb, 2) == ESP_OK && hb[0] == BT_HOST_EEPROM_MAGIC) {
            cfg->host_en = (hb[1] == 1) ? 1 : 0;
            ESP_LOGI(TAG, "host_en(EEPROM 0x%%02X) = %%s", BT_HOST_EEPROM_ADDR, cfg->host_en ? "on" : "off");
        } else {
            cfg->host_en = 1;
        }
    }


    eeprom_load_name(&cfg->name_suffix);

    /* 蓝牙总开关也从 EEPROM 读（SW 块 buf[4]） */
    bt_switch_load(&cfg->bt_on);

    /* ---- 发射功率下限保护 ----
     *
     * 这块板实测 0dBm 时手机/PC 收到的 RSSI 只有 -89~-92dBm，
     * 广播包 40 秒才出现一次，连接请求几乎必然超时——蓝牙基本不可用。
     * 而 EEPROM / SD 里可能存着历史遗留的低功率值（默认曾经是 0dBm），
     * 每次开机读回来就又把功率拉低，用户会觉得"怎么调都没用"。
     *
     * 这里强制把下限提到 BT_TX_POWER_MIN：用户仍可在设置页往上调到 +9，
     * 但不会再被旧配置拉回"几乎连不上"的状态。 */
    if (cfg->tx_power < BT_TX_POWER_MIN) {
        ESP_LOGW(TAG, "发射功率 %d dBm 偏低（旧配置），自动提到 %d dBm",
                 (int)cfg->tx_power, BT_TX_POWER_MIN);
        cfg->tx_power = BT_TX_POWER_MIN;
    }

    if (cfg->last_name[0] == '\0' && cfg->last_valid) {
        snprintf(cfg->last_name, sizeof(cfg->last_name), "?");
    }
    ESP_LOGI(TAG, "cfg loaded: name=ESP_0x%02X power=%d interval=%ums auto=%u bt_on=%u host_en=%u last=%s",
             (unsigned)cfg->name_suffix, cfg->tx_power, bt_remote_cfg_interval_ms(cfg),
             cfg->auto_conn, cfg->bt_on, cfg->host_en, cfg->last_valid ? cfg->last_name : "-");
    return ESP_OK;
}

esp_err_t bt_remote_cfg_save(const bt_remote_cfg_t *cfg)
{
    /* name_suffix 单独落 EEPROM */
    eeprom_save_name(cfg->name_suffix);



    /* host_en also to EEPROM 0x2A */
    {
        uint8_t hb[2] = { BT_HOST_EEPROM_MAGIC, cfg->host_en ? 1 : 0 };
        esp_err_t hr = at24c02_write(BT_HOST_EEPROM_ADDR, hb, 2);
        if (hr == ESP_OK) {
            ESP_LOGI(TAG, "host_en write EEPROM 0x%%02X: %%s", BT_HOST_EEPROM_ADDR, cfg->host_en ? "on" : "off");
        } else {
            ESP_LOGW(TAG, "host_en EEPROM write fail: 0x%%x", (unsigned)hr);
        }
    }
    if (mkdir(CFG_DIR, 0777) != 0 && errno != EEXIST) {
        ESP_LOGW(TAG, "mkdir %s failed: %s", CFG_DIR, strerror(errno));
    }

    FILE *f = fopen(BT_REMOTE_CFG_PATH, "w");
    if (f == NULL) {
        ESP_LOGW(TAG, "open %s for write failed: %s", BT_REMOTE_CFG_PATH, strerror(errno));
        return ESP_FAIL;
    }
    fprintf(f, "ver=1\n");
    fprintf(f, "name=%u\n", (unsigned)cfg->name_suffix);
    fprintf(f, "power=%d\n", (int)cfg->tx_power);
    fprintf(f, "interval=%u\n", (unsigned)bt_remote_cfg_interval_ms(cfg));
    fprintf(f, "auto=%u\n", (unsigned)(cfg->auto_conn ? 1 : 0));
    if (cfg->last_valid) {
        fprintf(f, "last_name=%s\n", cfg->last_name);
        fprintf(f, "last_addr=%02X:%02X:%02X:%02X:%02X:%02X\n",
                cfg->last_addr[0], cfg->last_addr[1], cfg->last_addr[2],
                cfg->last_addr[3], cfg->last_addr[4], cfg->last_addr[5]);
        fprintf(f, "last_type=%u\n", (unsigned)cfg->last_type);
    }
    fclose(f);
    ESP_LOGI(TAG, "cfg saved (SD + EEPROM name)");
    return ESP_OK;
}

esp_err_t bt_remote_cfg_set_last(bt_remote_cfg_t *cfg, const char *name,
                                 const uint8_t addr[6], uint8_t addr_type)
{
    snprintf(cfg->last_name, sizeof(cfg->last_name), "%s", name ? name : "?");
    memcpy(cfg->last_addr, addr, 6);
    cfg->last_type  = addr_type;
    cfg->last_valid = 1;
    return bt_remote_cfg_save(cfg);
}

esp_err_t bt_remote_cfg_clear_last(bt_remote_cfg_t *cfg)
{
    cfg->last_name[0] = '\0';
    memset(cfg->last_addr, 0, 6);
    cfg->last_type  = 0;
    cfg->last_valid = 0;
    return bt_remote_cfg_save(cfg);
}

/** 独立于 bt_remote_cfg_save() 的开关存取：
 *  改名称/功率等参数时不会去碰蓝牙开关的 EEPROM 块，
 *  只有 UI 上用户切换蓝牙总开关时才会落盘。 */
void bt_remote_cfg_enable(bt_remote_cfg_t *cfg, uint8_t on)
{
    if (cfg) cfg->bt_on = on ? 1 : 0;
    bt_switch_save(on);
}

bool bt_remote_cfg_enabled(const bt_remote_cfg_t *cfg)
{
    return cfg ? (cfg->bt_on != 0) : true;
}