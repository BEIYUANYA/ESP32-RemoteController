/**
 * @file mail_cfg.c
 * @brief 邮件设置解析 + SMTP 发送（纯 socket，无第三方依赖）
 *
 * 配置格式：key=value 文本，见 /sdcard/config/mail/mail.cfg。
 * SMTP：支持 465 端口直接 SSL（QQ 邮箱），也支持 25/587 明文（不加密）。
 */
#include "mail_cfg.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <time.h>
#include <sys/stat.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_tls.h"
#include "esp_crt_bundle.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "mbedtls/base64.h"

static const char *TAG = "MAIL_CFG";

static mail_cfg_t s_cfg = {
    .enabled      = false,
    .smtp_host    = "smtp.qq.com",
    .smtp_port    = 465,
    .from         = "",
    .to           = "",
    .subject      = "[ESP32遥控器]",
    .send_on_boot = false,
};

static void trim_tail(char *s)
{
    size_t n = strlen(s);
    while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r' ||
                     s[n - 1] == ' ' || s[n - 1] == '\t')) {
        s[--n] = '\0';
    }
}

static void trim_head(char *s)
{
    while (*s == ' ' || *s == '\t') {
        memmove(s, s + 1, strlen(s));
    }
}

static void copy_str(char *dst, size_t dstsz, const char *src)
{
    dst[0] = '\0';
    if (src == NULL) return;
    while (*src == ' ' || *src == '\t') src++;
    strncpy(dst, src, dstsz - 1);
    dst[dstsz - 1] = '\0';
    trim_tail(dst);
}

esp_err_t mail_cfg_load(void)
{
    memset(&s_cfg, 0, sizeof(s_cfg));
    s_cfg.enabled = false;
    s_cfg.smtp_port = 465;
    copy_str(s_cfg.smtp_host, sizeof(s_cfg.smtp_host), "smtp.qq.com");
    copy_str(s_cfg.subject, sizeof(s_cfg.subject), "[ESP32遥控器]");

    FILE *f = fopen(MAIL_CFG_PATH, "r");
    if (f == NULL) {
        ESP_LOGW(TAG, "%s not found, mail disabled", MAIL_CFG_PATH);
        return ESP_ERR_NOT_FOUND;
    }

    char line[256];
    while (fgets(line, sizeof(line), f)) {
        char *p = line;
        trim_head(p);
        trim_tail(p);
        if (p[0] == '\0' || p[0] == '#') continue;
        char *eq = strchr(p, '=');
        if (eq == NULL) continue;
        *eq = '\0';
        char *k = p;
        char *v = eq + 1;
        trim_tail(k);
        trim_head(v);
        trim_tail(v);

        if (strcmp(k, "enabled") == 0) {
            s_cfg.enabled = (atoi(v) != 0);
        } else if (strcmp(k, "smtp_host") == 0) {
            copy_str(s_cfg.smtp_host, sizeof(s_cfg.smtp_host), v);
        } else if (strcmp(k, "smtp_port") == 0) {
            int pt = atoi(v);
            if (pt > 0 && pt < 65536) s_cfg.smtp_port = (uint16_t)pt;
        } else if (strcmp(k, "smtp_user") == 0) {
            copy_str(s_cfg.smtp_user, sizeof(s_cfg.smtp_user), v);
        } else if (strcmp(k, "smtp_pass") == 0) {
            copy_str(s_cfg.smtp_pass, sizeof(s_cfg.smtp_pass), v);
        } else if (strcmp(k, "from") == 0) {
            copy_str(s_cfg.from, sizeof(s_cfg.from), v);
        } else if (strcmp(k, "to") == 0) {
            copy_str(s_cfg.to, sizeof(s_cfg.to), v);
        } else if (strcmp(k, "subject") == 0) {
            copy_str(s_cfg.subject, sizeof(s_cfg.subject), v);
        } else if (strcmp(k, "send_on_boot") == 0) {
            s_cfg.send_on_boot = (atoi(v) != 0);
        }
    }
    fclose(f);

    ESP_LOGI(TAG, "mail cfg: enabled=%d host=%s:%u user=%s from=%s to=%s onboot=%d",
             (int)s_cfg.enabled, s_cfg.smtp_host, (unsigned)s_cfg.smtp_port,
             s_cfg.smtp_user[0] ? s_cfg.smtp_user : "-",
             s_cfg.from[0] ? s_cfg.from : "-",
             s_cfg.to[0] ? s_cfg.to : "-", (int)s_cfg.send_on_boot);
    return ESP_OK;
}

const mail_cfg_t *mail_cfg_get(void)
{
    return &s_cfg;
}

bool mail_cfg_has_pass(void)
{
    return s_cfg.smtp_pass[0] != '\0';
}

bool mail_cfg_ready(void)
{
    return s_cfg.enabled && s_cfg.smtp_host[0] && s_cfg.smtp_user[0] &&
           s_cfg.smtp_pass[0] && s_cfg.to[0];
}

esp_err_t mail_cfg_set_enabled(bool on)
{
    s_cfg.enabled = on;
    return mail_cfg_save();
}

esp_err_t mail_cfg_set_field(int field, const char *value)
{
    if (value == NULL) return ESP_ERR_INVALID_ARG;
    switch ((mail_field_t)field) {
    case MAIL_FIELD_HOST:
        copy_str(s_cfg.smtp_host, sizeof(s_cfg.smtp_host), value); break;
    case MAIL_FIELD_PORT: {
        int pt = atoi(value);
        if (pt > 0 && pt < 65536) s_cfg.smtp_port = (uint16_t)pt;
        break;
    }
    case MAIL_FIELD_USER:
        copy_str(s_cfg.smtp_user, sizeof(s_cfg.smtp_user), value); break;
    case MAIL_FIELD_PASS:
        copy_str(s_cfg.smtp_pass, sizeof(s_cfg.smtp_pass), value); break;
    case MAIL_FIELD_FROM:
        copy_str(s_cfg.from, sizeof(s_cfg.from), value); break;
    case MAIL_FIELD_TO:
        copy_str(s_cfg.to, sizeof(s_cfg.to), value); break;
    case MAIL_FIELD_SUBJECT:
        copy_str(s_cfg.subject, sizeof(s_cfg.subject), value); break;
    default:
        return ESP_ERR_INVALID_ARG;
    }
    return mail_cfg_save();
}

esp_err_t mail_cfg_save(void)
{
    FILE *f = fopen(MAIL_CFG_PATH, "w");
    if (f == NULL) {
        ESP_LOGW(TAG, "open %s for write failed: %s", MAIL_CFG_PATH, strerror(errno));
        return ESP_FAIL;
    }
    fprintf(f, "# 邮件设置（FW49+）\n");
    fprintf(f, "enabled=%d\n", s_cfg.enabled ? 1 : 0);
    fprintf(f, "smtp_host=%s\n", s_cfg.smtp_host);
    fprintf(f, "smtp_port=%u\n", (unsigned)s_cfg.smtp_port);
    fprintf(f, "smtp_user=%s\n", s_cfg.smtp_user);
    fprintf(f, "smtp_pass=%s\n", s_cfg.smtp_pass);
    fprintf(f, "from=%s\n", s_cfg.from);
    fprintf(f, "to=%s\n", s_cfg.to);
    fprintf(f, "subject=%s\n", s_cfg.subject);
    fprintf(f, "send_on_boot=%d\n", s_cfg.send_on_boot ? 1 : 0);
    fclose(f);
    ESP_LOGI(TAG, "mail cfg saved (%u bytes)", (unsigned)0);
    return ESP_OK;
}

/* ================================================================
 *  SMTP 发送
 * ================================================================ */

static int smtp_write(esp_tls_t *tls, const char *s, size_t len)
{
    size_t off = 0;
    while (off < len) {
        int n = esp_tls_conn_write(tls, s + off, len - off);
        if (n <= 0) {
            if (n == 0 || errno == EAGAIN) continue;
            return -1;
        }
        off += (size_t)n;
    }
    return 0;
}

static int smtp_read_line(esp_tls_t *tls, char *out, size_t outsz)
{
    size_t n = 0;
    while (n + 1 < outsz) {
        char c;
        int r = esp_tls_conn_read(tls, &c, 1);
        if (r <= 0) return -1;
        out[n++] = c;
        if (c == '\n') break;
    }
    out[n] = '\0';
    return 0;
}

/** 读完整行并返回 3 位返回码；0 = 读失败 */
static int smtp_response(esp_tls_t *tls)
{
    char line[256];
    for (;;) {
        if (smtp_read_line(tls, line, sizeof(line)) != 0) return 0;
        if (strlen(line) >= 3 && line[3] == ' ') {
            return atoi(line);
        }
    }
}

static int smtp_cmd(esp_tls_t *tls, const char *cmd)
{
    if (smtp_write(tls, cmd, strlen(cmd)) != 0) return 0;
    return smtp_response(tls);
}

/** 发信记录：每发出一次就在 /sdcard/config/mail/sent/ 下记一个文件。
 *  文件名 <YYYYmmdd_HHMMSS>_<收件人>.txt，内容含时间/收件人/主题/正文。 */
static void mail_log_sent(const char *rcpt, const char *subj, const char *body)
{
    struct tm tm;
    time_t now = time(NULL);
    if (!localtime_r(&now, &tm)) return;
    mkdir("/sdcard/config/mail", 0777);
    mkdir("/sdcard/config/mail/sent", 0777);

    char safe_rcpt[MAIL_ADDR_LEN];
    size_t k = 0;
    for (size_t i = 0; rcpt[i] && k + 1 < sizeof(safe_rcpt); i++) {
        char c = rcpt[i];
        if (c == '@' || c == '.' || c == ',' || c == ';' || c == ' ' ||
            c == '/' || c == ':') c = '_';
        safe_rcpt[k++] = c;
    }
    safe_rcpt[k] = '\0';

    char fname[260];
    snprintf(fname, sizeof(fname), "/sdcard/config/mail/sent/%04d%02d%02d_%02d%02d%02d_%s.txt",
             tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
             tm.tm_hour, tm.tm_min, tm.tm_sec, safe_rcpt);

    FILE *f = fopen(fname, "w");
    if (f == NULL) {
        ESP_LOGW(TAG, "mail log open failed: %s", fname);
        return;
    }
    fprintf(f, "time=%04d-%02d-%02d %02d:%02d:%02d\n", tm.tm_year + 1900,
            tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
    fprintf(f, "to=%s\n", rcpt);
    fprintf(f, "subject=%s\n", subj ? subj : "");
    fprintf(f, "---\n");
    fprintf(f, "%s\n", body ? body : "");
    fclose(f);
    ESP_LOGI(TAG, "mail log saved: %s", fname);
}

static int base64_enc(const char *in, char *out, size_t outsz)
{
    size_t olen = 0;
    int r = mbedtls_base64_encode((unsigned char *)out, outsz, &olen,
                                  (const unsigned char *)in, strlen(in));
    if (r != 0) return -1;
    out[olen] = '\0';
    return 0;
}

/** 用一份静态锁确保同时只有一个 SMTP 会话（smtp 任务与 UI 手动发信） */
static volatile bool s_smtp_busy = false;

esp_err_t mail_cfg_send(const char *to, const char *subject, const char *body)
{
    const mail_cfg_t *c = &s_cfg;
    if (!mail_cfg_ready()) {
        ESP_LOGW(TAG, "mail not configured (enabled/host/user/pass/to)");
        return ESP_ERR_INVALID_STATE;
    }
    if (s_smtp_busy) {
        ESP_LOGW(TAG, "smtp busy, skip");
        return ESP_ERR_INVALID_STATE;
    }
    s_smtp_busy = true;

    const char *rcpt = (to && to[0]) ? to : c->to;
    const char *subj = (subject && subject[0]) ? subject : c->subject;
    const char *msg  = (body && body[0]) ? body : "";

    bool use_ssl = (c->smtp_port == 465);
    esp_tls_t *tls = NULL;
    esp_tls_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    if (use_ssl) {
        cfg.crt_bundle_attach = esp_crt_bundle_attach;
    } else {
        cfg.is_plain_tcp = true;
    }

    tls = esp_tls_init();
    if (tls == NULL) {
        s_smtp_busy = false;
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "SMTP connect %s:%u (%s)", c->smtp_host, (unsigned)c->smtp_port,
             use_ssl ? "ssl" : "plain");
    if (esp_tls_conn_new_sync(c->smtp_host, (int)strlen(c->smtp_host),
                              (int)c->smtp_port, &cfg, tls) <= 0) {
        ESP_LOGE(TAG, "SMTP connect failed");
        esp_tls_conn_destroy(tls);
        s_smtp_busy = false;
        return ESP_FAIL;
    }

    esp_err_t result = ESP_FAIL;
    char b64[256];

    if (smtp_response(tls) / 100 != 2) goto done;
    if (smtp_cmd(tls, "EHLO esp32\r\n") / 100 != 2) goto done;

    {
        int r = smtp_cmd(tls, "AUTH LOGIN\r\n");
        if (r / 100 != 3) {
            ESP_LOGE(TAG, "AUTH LOGIN rejected: %d", r);
            goto done;
        }
        if (base64_enc(c->smtp_user, b64, sizeof(b64)) != 0) goto done;
        {
            char line[400];
            snprintf(line, sizeof(line), "%s\r\n", b64);
            if (smtp_cmd(tls, line) / 100 != 3) {
                ESP_LOGE(TAG, "SMTP user rejected");
                goto done;
            }
        }
        if (base64_enc(c->smtp_pass, b64, sizeof(b64)) != 0) goto done;
        {
            char line[400];
            snprintf(line, sizeof(line), "%s\r\n", b64);
            if (smtp_cmd(tls, line) / 100 != 2) {
                ESP_LOGE(TAG, "SMTP auth failed (bad auth code?)");
                goto done;
            }
        }
    }

    {
        char line[512];
        snprintf(line, sizeof(line), "MAIL FROM:<%s>\r\n", c->from[0] ? c->from : c->smtp_user);
        if (smtp_cmd(tls, line) / 100 != 2) goto done;

        /* 多个收件人用逗号分隔 */
        char rcpt_buf[MAIL_ADDR_LEN];
        strncpy(rcpt_buf, rcpt, sizeof(rcpt_buf) - 1);
        rcpt_buf[sizeof(rcpt_buf) - 1] = '\0';
        char *save = NULL;
        for (char *t = strtok_r(rcpt_buf, ",;", &save); t != NULL;
             t = strtok_r(NULL, ",;", &save)) {
            while (*t == ' ') t++;
            if (*t == '\0') continue;
            snprintf(line, sizeof(line), "RCPT TO:<%s>\r\n", t);
            if (smtp_cmd(tls, line) / 100 != 2) {
                ESP_LOGE(TAG, "RCPT rejected: %s", t);
                goto done;
            }
        }
        if (smtp_cmd(tls, "DATA\r\n") / 100 != 3) goto done;

        /* 邮件头 + 正文（UTF-8 主题用 base64 编码避免非 ASCII 问题） */
        {
            char subj_b64[256];
            if (base64_enc(subj, subj_b64, sizeof(subj_b64)) != 0) {
                strncpy(subj_b64, "ESP32", sizeof(subj_b64) - 1);
            }
            char hdr[1024];
            snprintf(hdr, sizeof(hdr),
                     "From: <%s>\r\n"
                     "To: <%s>\r\n"
                     "Subject: =?UTF-8?B?%s?=\r\n"
                     "MIME-Version: 1.0\r\n"
                     "Content-Type: text/plain; charset=UTF-8\r\n"
                     "\r\n"
                     "%s\r\n"
                     ".\r\n",
                     c->from[0] ? c->from : c->smtp_user, rcpt,
                     subj_b64, msg);
            if (smtp_write(tls, hdr, strlen(hdr)) != 0) goto done;
            if (smtp_response(tls) / 100 != 2) goto done;
        }
    }

    result = ESP_OK;
    ESP_LOGI(TAG, "mail sent to %s", rcpt);
    mail_log_sent(rcpt, subj, msg);

done:
    if (smtp_cmd(tls, "QUIT\r\n") == 0) { /* 服务器可能直接断开，无所谓 */ }
    esp_tls_conn_destroy(tls);
    s_smtp_busy = false;
    return result;
}
