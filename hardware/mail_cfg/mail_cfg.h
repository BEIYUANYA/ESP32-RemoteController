/**
 * @file mail_cfg.h
 * @brief 邮件设置（读 /sdcard/config/mail/mail.cfg）
 *
 * 字段见 mail.cfg 头部注释：enabled / smtp_host / smtp_port / smtp_user /
 * smtp_pass / from / to / subject / send_on_boot。
 */
#ifndef MAIL_CFG_H
#define MAIL_CFG_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAIL_CFG_PATH       "/sdcard/config/mail/mail.cfg"
#define MAIL_HOST_LEN       64
#define MAIL_USER_LEN       64
#define MAIL_PASS_LEN       64
#define MAIL_ADDR_LEN       128
#define MAIL_SUBJ_LEN       64

typedef struct {
    bool     enabled;
    char     smtp_host[MAIL_HOST_LEN];
    uint16_t smtp_port;
    char     smtp_user[MAIL_USER_LEN];
    char     smtp_pass[MAIL_PASS_LEN];     /* 授权码；任何界面都不要显示它 */
    char     from[MAIL_ADDR_LEN];
    char     to[MAIL_ADDR_LEN];            /* 多个收件人用逗号分隔 */
    char     subject[MAIL_SUBJ_LEN];
    bool     send_on_boot;
} mail_cfg_t;

/** 读 SD 上的 mail.cfg（不存在/损坏时用内置默认值） */
esp_err_t mail_cfg_load(void);

/** 当前配置（只读指针） */
const mail_cfg_t *mail_cfg_get(void);

/** 是否配置得能发信（启用 + 主机/账号/密码/收件人都有） */
bool mail_cfg_ready(void);

/** 授权码是否已填（不返回授权码本身，只返回有没有） */
bool mail_cfg_has_pass(void);

/** 更新一项字段（供设置界面用），自动保存回 SD */
esp_err_t mail_cfg_set_field(int field, const char *value);
esp_err_t mail_cfg_set_enabled(bool on);
esp_err_t mail_cfg_save(void);

/** 字段编号（mail_cfg_set_field 用） */
typedef enum {
    MAIL_FIELD_HOST = 0,
    MAIL_FIELD_PORT,
    MAIL_FIELD_USER,
    MAIL_FIELD_PASS,
    MAIL_FIELD_FROM,
    MAIL_FIELD_TO,
    MAIL_FIELD_SUBJECT,
    MAIL_FIELD_COUNT,
} mail_field_t;

/** 发一封信。host 为空时用配置里的。返回 ESP_OK 表示服务器收下 */
esp_err_t mail_cfg_send(const char *to, const char *subject, const char *body);

#ifdef __cplusplus
}
#endif

#endif
