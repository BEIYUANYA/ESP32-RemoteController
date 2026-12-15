/**
 * @file logfile.c
 * @brief ESP_LOG → SD 卡日志文件（每次开机一个）
 *
 * 实现要点：
 *   - 用 esp_log_set_vprintf() 挂一个钩子：先原样交给 UART，再顺手写文件，
 *     所以串口看到的内容和文件里的一模一样（包括时间戳）。
 *   - SD 还没挂载时先写进 4KB 的 RAM 环形缓存，logfile_begin() 里回放。
 *   - 写文件用互斥锁 + 同任务递归保护：FATFS 出错时自己可能再打日志，
 *     递归进来会死锁，所以同一个任务在写的时候直接把新日志丢掉。
 *   - 文件超过上限（256KB）就不再写，避免把卡写满。
 *   - 每行前面加墙钟时间戳 `YYYY-MM-DD HH:MM:SS `：
 *       没联网时时钟从 2000-01-01 00:00:00 起按开机时长走（板子没有 RTC，
 *       这是"默认时间"）；SNTP 对时成功后自动换成真实时间。
 *
 * ---------------------------------------------------------------
 *  日志分级（FW46）
 * ---------------------------------------------------------------
 *  ESP_LOG 每行开头的级别字母 E/W/I/D/V 就是现成的分类，这里在**唯一**的
 *  钩子 logfile_vprintf() 里统一处理，串口和文件同时生效：
 *
 *      类别      触发           串口           SD 文件
 *      错误      E 级别         红色 ANSI      `[错误]`
 *      警告      W 级别         黄色 ANSI      `[警告]`
 *      正常      其它所有        绿色 ANSI      `[正常]`
 *
 *  串口的颜色用 ANSI 转义，idf.py monitor / 支持 ANSI 的串口工具都能显示；
 *  不支持 ANSI 的工具会看到 `[0;32m` 这样的杂字符，那时把下面
 *  LOG_CLS_ANSI 改成 0 重新编译即可，文件里的 `[正常]/[警告]/[错误]` 标签
 *  不受影响（那是纯文本，记事本和 SD 卡浏览器都认）。
 */
#include "logfile.h"

#include <dirent.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "usb_msc.h"
#include "wifi_link.h"
#include "sd3078.h"

#define LOG_DIR          "/sdcard/logs"
#define LOG_NAME_MAX     64
#define LOG_PEND_MAX     4096        /* 挂载前的 RAM 缓存 */
#define LOG_LINE_MAX     256         /* 单条日志截断长度 */
#define LOG_FILE_MAX     (256 * 1024)

/* 串口端的 ANSI 着色开关（文件端的分类标签不受它影响） */
#define LOG_CLS_ANSI     1

/* 分类标签：写进文件用，SD 卡浏览器按它上色，记事本里也一眼能看出来 */
#define LOG_TAG_NORMAL   "[正常]"
#define LOG_TAG_WARN     "[警告]"
#define LOG_TAG_ERROR    "[错误]"

/** 日志类别 */
typedef enum {
    LOG_CLS_NORMAL = 0,     /* I / D / V 以及非 ESP_LOG 的行 */
    LOG_CLS_WARN,           /* W */
    LOG_CLS_ERROR,          /* E */
} log_cls_t;

/** 按 ESP_LOG 行首的级别字母分类 */
static log_cls_t log_classify(const char *line)
{
    switch (line[0]) {
    case 'E': return LOG_CLS_ERROR;
    case 'W': return LOG_CLS_WARN;
    default:  return LOG_CLS_NORMAL;
    }
}

static const char *log_cls_tag(log_cls_t c)
{
    switch (c) {
    case LOG_CLS_ERROR: return LOG_TAG_ERROR;
    case LOG_CLS_WARN:  return LOG_TAG_WARN;
    default:            return LOG_TAG_NORMAL;
    }
}

/** 类别 → ANSI 颜色前缀；关闭着色时返回空串 */
static const char *log_cls_ansi(log_cls_t c)
{
#if LOG_CLS_ANSI
    switch (c) {
    case LOG_CLS_ERROR: return "\033[0;31m";    /* 红 */
    case LOG_CLS_WARN:  return "\033[0;33m";    /* 黄 */
    default:            return "\033[0;32m";    /* 绿 */
    }
#else
    (void)c;
    return "";
#endif
}

#if LOG_CLS_ANSI
#define LOG_ANSI_RESET   "\033[0m"
#else
#define LOG_ANSI_RESET   ""
#endif

static vprintf_like_t s_prev_vprintf;

static FILE          *s_fp;
static bool           s_ready;        /* 文件已打开，可以直写 */
static bool           s_renamed;      /* 已经改过带时间的名字 */
static bool           s_full;         /* 超过大小上限，停止写文件 */
static volatile bool  s_busy;         /* 正在改名重开，期间不收日志 */
static uint32_t       s_bytes;
static uint32_t       s_last_flush_ms;   /* 普通日志攒 200ms 再刷盘，UI 不再被每次 fflush 卡住 */
static char           s_path[LOG_NAME_MAX];
static TaskHandle_t   s_owner;        /* 正在写文件的任务（防递归） */
static SemaphoreHandle_t s_lock;

static char           s_pend[LOG_PEND_MAX];
static size_t         s_pend_len;

const char *logfile_path(void)
{
    return s_ready ? s_path : "";
}

/* ---------------------------------------------------------------- */

/**
 * 当前墙钟（本地时间，拆成 tm）
 *
 * 对过时：直接用系统时间（SNTP 已把 TZ 设成 CST-8）。
 * 没对时：板子没有 RTC，按约定从 2000-01-01 00:00:00 起算，加上开机时长。
 *   这里刻意不经过 time()/localtime()——系统时间此时还是 1970 年，
 *   走 localtime 会受时区影响跑出 08:00 这种结果，和"0 时"的约定不符。
 */
static void now_tm(struct tm *out)
{
    if (wifi_link_clock_ready() && wifi_link_clock_now(out)) {
        return;
    }
    if (sd3078_system_time_valid(out)) {
        return;
    }
    int64_t sec = esp_timer_get_time() / 1000000;
    memset(out, 0, sizeof(*out));
    out->tm_year = 100;                  /* 1900 + 100 = 2000 年 */
    out->tm_mon  = 0;                    /* 1 月 */
    out->tm_mday = 1 + (int)(sec / 86400);
    out->tm_hour = (int)((sec / 3600) % 24);
    out->tm_min  = (int)((sec / 60) % 60);
    out->tm_sec  = (int)(sec % 60);
}

/** 时间戳前缀：`2000-01-01 00:00:05 `（正好 20 字节） */
static void ts_prefix(char *buf, size_t n)
{
    struct tm tm;
    now_tm(&tm);
    snprintf(buf, n, "%04d-%02d-%02d %02d:%02d:%02d ",
             tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
             tm.tm_hour, tm.tm_min, tm.tm_sec);
}

/**
 * 截断时不要把一个 UTF-8 字符劈成两半——劈了在记事本里就是乱码。
 * 返回一个安全的长度：保证 s[0..ret) 是完整的 UTF-8。
 */
static size_t utf8_safe_len(const char *s, size_t n)
{
    for (size_t i = n; i > 0; ) {
        unsigned char c = (unsigned char)s[i - 1];
        if ((c & 0xC0) == 0x80) {           /* 续字节：往回找起始字节 */
            i--;
            continue;
        }
        size_t need = (c >= 0xF0) ? 4 : (c >= 0xE0) ? 3 : (c >= 0xC0) ? 2 : 1;
        if (i - 1 + need > n) {
            return i - 1;                   /* 这个字符不完整，整个砍掉 */
        }
        return n;
    }
    return n;
}

static void pend_append(const char *s, size_t n)
{
    if (n > sizeof(s_pend) - s_pend_len) {
        n = sizeof(s_pend) - s_pend_len;      /* 满了就丢，别覆盖 */
    }
    n = utf8_safe_len(s, n);
    if (n == 0) {
        return;
    }
    memcpy(s_pend + s_pend_len, s, n);
    s_pend_len += n;
}

/** 真正写盘：只有 s_ready 时才会走到这里 */
static void file_append(const char *s, size_t n, log_cls_t cls)
{
    /* 同一个任务重入（FATFS 出错时自己打日志）——直接丢，否则死锁 */
    if (xTaskGetCurrentTaskHandle() == s_owner) {
        return;
    }
    if (s_full || s_busy || s_fp == NULL) {
        return;
    }
    if (s_lock == NULL || xSemaphoreTake(s_lock, pdMS_TO_TICKS(20)) != pdTRUE) {
        return;
    }
    /* 拿到锁之后必须重新检查：等锁的这段时间里 logfile_poll() 可能已经
     * 改名重开（s_busy/s_fp 变了），照旧用拿锁前的判断会写坏句柄 */
    if (s_busy || s_fp == NULL) {
        xSemaphoreGive(s_lock);
        return;
    }
    s_owner = xTaskGetCurrentTaskHandle();

    if (s_bytes + n > LOG_FILE_MAX) {
        s_full = true;
        fputs("[LOGFILE] 超过 256KB，后续日志不再写入文件\n", s_fp);
        fflush(s_fp);
    } else {
        fwrite(s, 1, n, s_fp);
        s_bytes += (uint32_t)n;
        /* 警告/错误立即刷盘；普通日志攒 200ms 再刷。
         * 以前每行都 fflush，UI 任务里打一条日志就卡一次 SD 写。 */
        uint32_t now = (uint32_t)(esp_timer_get_time() / 1000);
        if (cls != LOG_CLS_NORMAL || (uint32_t)(now - s_last_flush_ms) >= 200) {
            fflush(s_fp);
            s_last_flush_ms = now;
        }
    }

    s_owner = NULL;
    xSemaphoreGive(s_lock);
}

/**
 * 写一段日志：按行拆开，每行前面补一个时间戳
 *
 * ESP_LOG 一次调用通常就是一行（末尾带 \n），但 printf 里也可能一次给多行，
 * 所以按 \n 切开逐行加，空行不加（否则文件里会多出一堆只有时间戳的行）。
 */
static void logfile_write(const char *s, size_t n, log_cls_t cls)
{
    char pre[24];
    ts_prefix(pre, sizeof(pre));
    size_t pre_n = strlen(pre);

    const char *tag   = log_cls_tag(cls);
    size_t      tag_n = strlen(tag);

    /* 时间戳 + 分类标签 + 正文拼成一块再写：每行只有一次 fwrite + fflush，
     * 否则 SD 卡写入次数翻倍（这里每行都要刷盘）。 */
    char out[40 + LOG_LINE_MAX];

    size_t i = 0;
    while (i < n) {
        const char *nl = memchr(s + i, '\n', n - i);
        size_t seg = (nl != NULL) ? (size_t)(nl - (s + i)) + 1 : n - i;

        size_t k = 0;
        if (!(seg == 1 && s[i] == '\n')) {      /* 空行只写换行，不加时间戳 */
            memcpy(out, pre, pre_n);
            k = pre_n;
            /* 分类紧跟在时间戳后面：`2000-01-01 00:00:00 [警告] W (871) ...` */
            memcpy(out + k, tag, tag_n);
            k += tag_n;
            out[k++] = ' ';
        }
        if (seg > sizeof(out) - k) {            /* 理论上不会：上游已截到 256 */
            seg = sizeof(out) - k;
        }
        memcpy(out + k, s + i, seg);
        k += seg;

        if (s_ready) {
            file_append(out, k, cls);
        } else {
            pend_append(out, k);
        }
        i += seg;
    }
}

/**
 * @brief 挂到 ESP_LOG 上的钩子：串口输出（带分级颜色）+ 文件留档（带分级标签）
 *
 * 原来的写法是「先原样交给 UART，再另外格式化一份写文件」。要加分类就得
 * 先知道级别，而级别写在格式化之后的行首，所以改成**先格式化一次**，
 * 再决定串口怎么输出：
 *   - 串口：`<ANSI 颜色>[分类] 原行<ANSI 复位>`
 *   - 文件：`时间戳 [分类] 原行`（时间戳由 logfile_write() 逐行补）
 * 两边的正文完全一致，只是前缀不同。
 */
/**
 * @brief 把已经拼好的一整行交给原来那个 vprintf
 *
 * s_prev_vprintf 是 vprintf 风格（吃 va_list），我们手里只有一个成品字符串，
 * 所以包一层可变参数函数自己造 va_list —— 不能直接拿字符串当 va_list 传。
 */
static int log_emit(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int r = s_prev_vprintf ? s_prev_vprintf(fmt, ap) : vprintf(fmt, ap);
    va_end(ap);
    return r;
}

/* 正在拼的"当前行"。
 * ESP_LOG 输出一行其实是分好几次 vprintf 的：
 *     "I (123) TAG: "   →   正文   →   "\n"
 * 逐次加标签就会变成 "[正常] I (123) wifi:[正常] 正文[正常] "。
 * 所以这里按行攒：行首那一段定级别、发颜色和标签，中间几段原样跟，
 * 攒到换行为止再整行写文件。 */
static char      s_cur[LOG_LINE_MAX];
static size_t    s_cur_n;
static log_cls_t s_cur_cls;
static SemaphoreHandle_t s_fmt_lock;    /* 递归锁：FATFS 出错自己打日志会重入 */

static int logfile_vprintf(const char *fmt, va_list ap)
{
    char frag[LOG_LINE_MAX];
    va_list cp;
    va_copy(cp, ap);
    int n = vsnprintf(frag, sizeof(frag), fmt, cp);
    va_end(cp);

    if (n <= 0) {
        /* 格式化失败（极少见）：退回原样输出，至少不丢日志 */
        return s_prev_vprintf ? s_prev_vprintf(fmt, ap) : vprintf(fmt, ap);
    }

    size_t len = (n < (int)sizeof(frag)) ? (size_t)n : sizeof(frag) - 1;
    len = utf8_safe_len(frag, len);
    frag[len] = '\0';

    /* 多个任务同时打日志时别把行拼串了；拿不到锁就退化成原样透传，
     * 宁可格式丑一点也不能卡死（这里可能是在异常路径上被调用的）。 */
    bool locked = (s_fmt_lock != NULL &&
                   xSemaphoreTakeRecursive(s_fmt_lock, pdMS_TO_TICKS(20)) == pdTRUE);

    int    ret = 0;
    size_t i   = 0;
    while (i < len) {
        const char *nl  = memchr(frag + i, '\n', len - i);
        size_t      seg = (nl != NULL) ? (size_t)(nl - (frag + i)) : (len - i);

        if (seg > 0) {
            if (s_cur_n == 0) {
                /* 行首：这一段的第一个字符就是级别字母 */
                s_cur_cls = log_classify(frag + i);
                ret += log_emit("%s%s ", log_cls_ansi(s_cur_cls),
                                log_cls_tag(s_cur_cls));
            }
            ret += log_emit("%.*s", (int)seg, frag + i);

            size_t room = sizeof(s_cur) - 1 - s_cur_n;
            size_t cb   = (seg < room) ? seg : room;
            memcpy(s_cur + s_cur_n, frag + i, cb);
            s_cur_n += cb;
        }

        if (nl == NULL) {
            i += seg;
            break;
        }

        if (s_cur_n > 0) {
            /* 行结束：复位颜色，整行带换行交给文件 */
            ret += log_emit("%s\n", LOG_ANSI_RESET);
            s_cur[s_cur_n] = '\n';
            logfile_write(s_cur, s_cur_n + 1, s_cur_cls);
            s_cur_n = 0;
        } else {
            ret += log_emit("\n");      /* 纯空行：串口换个行，文件不写 */
        }
        i += seg + 1;
    }

    if (locked) {
        xSemaphoreGiveRecursive(s_fmt_lock);
    }
    return ret;
}

void logfile_install(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }
    if (s_fmt_lock == NULL) {
        s_fmt_lock = xSemaphoreCreateRecursiveMutex();
    }
    s_prev_vprintf = esp_log_set_vprintf(logfile_vprintf);
}

/* ---------------------------------------------------------------- */

/** 文件名：<开机次数>_年月日_时分.log；连不联网都显示时间（离线时是 2000 起算的假时间） */
static void name_for(char *dst, size_t n, uint32_t boot, const struct tm *tm,
                     bool real)
{
    (void)real;
    char dt[32];
    snprintf(dt, sizeof(dt), "%04d%02d%02d_%02d%02d",
             tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
             tm->tm_hour, tm->tm_min);
    snprintf(dst, n, LOG_DIR "/%lu_%s.log", (unsigned long)boot, dt);
}

static bool open_append(void)
{
    s_fp = fopen(s_path, "a");
    if (s_fp == NULL) {
        return false;
    }
    /* 续写已有文件时把已有大小算进去（同一个开机次数不会重叠，保险起见） */
    fseek(s_fp, 0, SEEK_END);
    long sz = ftell(s_fp);
    s_bytes = (sz > 0) ? (uint32_t)sz : 0;

    /* 新文件先写 UTF-8 BOM：Windows 记事本看到 BOM 才会按 UTF-8 打开，
     * 否则中文/制表符一律当成 GBK 显示成乱码（VS Code 会自动猜，所以那边正常） */
    if (sz == 0) {
        static const char bom[3] = { (char)0xEF, (char)0xBB, (char)0xBF };
        fwrite(bom, 1, sizeof(bom), s_fp);
        fflush(s_fp);
        s_bytes = 3;
    }
    return true;
}

/* ---------------- 对时后回填早期日志的时间戳 ---------------- */

/** 行首是不是「没对时」写下的时间戳；是就把开机时长（秒）带出来 */
static bool parse_fake_ts(const char *line, int64_t *uptime_s)
{
    int y = 0, mo = 0, d = 0, h = 0, mi = 0, s = 0, used = 0;
    int got = sscanf(line, "%4d-%2d-%2d %2d:%2d:%2d %n",
                     &y, &mo, &d, &h, &mi, &s, &used);
    if (got < 6 || used < 20 || y != 2000) {
        return false;               /* 不是 2000 年开头的行：本来就是真时间 */
    }
    *uptime_s = (int64_t)(d - 1) * 86400 + h * 3600 + mi * 60 + s;
    return true;
}

/**
 * 把本次开机文件里「没对时」的时间戳换成真实时间。
 *
 * 约定：没对时的时间戳 = 2000-01-01 00:00:00 + 开机时长，所以
 *     真实时间 = 开机那一刻的墙钟 + 开机时长
 * 开机墙钟在对时那一刻倒推：boot_wall = time(NULL) - 开机秒数。
 * 精度到秒级就够（差个一两秒无所谓），所以不另做 SNTP 往返补偿。
 *
 * 调用时文件必须已经关掉（在 logfile_poll 的改名前那一段里调用）。
 * 文件上限 256KB，整份读→改→写，一次而已。
 */
static void rewrite_fake_stamps(int64_t boot_wall)
{
    char tmp[LOG_NAME_MAX + 8];
    snprintf(tmp, sizeof(tmp), "%s.tmp", s_path);

    FILE *in = fopen(s_path, "r");
    if (in == NULL) {
        return;
    }
    FILE *out = fopen(tmp, "w");
    if (out == NULL) {
        fclose(in);
        return;
    }

    /* 新文件一律带 BOM，记事本才按 UTF-8 打开 */
    static const char bom[3] = { (char)0xEF, (char)0xBB, (char)0xBF };
    fwrite(bom, 1, sizeof(bom), out);

    char line[400];
    int  fixed = 0;
    while (fgets(line, sizeof(line), in) != NULL) {
        int64_t   up = 0;
        struct tm rt;
        if (parse_fake_ts(line, &up)) {
            time_t t = (time_t)(boot_wall + up);
            if (localtime_r(&t, &rt) != NULL) {
                char nl[64];
                snprintf(nl, sizeof(nl), "%04d-%02d-%02d %02d:%02d:%02d ",
                         rt.tm_year + 1900, rt.tm_mon + 1, rt.tm_mday,
                         rt.tm_hour, rt.tm_min, rt.tm_sec);
                fputs(nl, out);
                fputs(line + 20, out);      /* 跳过旧时间戳（正好 20 字节） */
                fixed++;
                continue;
            }
        }
        fputs(line, out);
    }
    fclose(in);
    fclose(out);

    if (remove(s_path) != 0 || rename(tmp, s_path) != 0) {
        remove(tmp);
        printf("[LOGFILE] 早期日志时间回填失败，保留原文件\n");
        return;
    }
    printf("[LOGFILE] 早期日志时间已回填 %d 行\n", fixed);
}

void logfile_begin(uint32_t boot_count)
{
    if (s_ready) {
        return;
    }

    mkdir(LOG_DIR, 0777);

    struct tm tm;
    bool real = wifi_link_clock_ready() && wifi_link_clock_now(&tm);
    if (!real) {
        now_tm(&tm);
    }
    name_for(s_path, sizeof(s_path), boot_count, &tm, real);
    if (!open_append()) {
        if (!open_append()) {
            s_path[0] = '\0';
            return;
        }
    }

    s_ready = true;
    if (s_pend_len > 0) {               /* 回放挂载前缓存的开机日志 */
        file_append(s_pend, s_pend_len, LOG_CLS_NORMAL);
        s_pend_len = 0;
    }
}

void logfile_poll(void)
{
    /* U 盘模式下卡在电脑手里：/sdcard 不存在，别去改名 */
    if (usb_msc_is_usb_visible()) {
        return;
    }
    if (!s_ready || s_renamed || s_fp == NULL) {
        return;
    }

    struct tm tm;
    if (!wifi_link_clock_ready() || !wifi_link_clock_now(&tm)) {
        return;                         /* 还没对时：文件名先按 2000-01-01 起算 */
    }

    /* 开机次数就从当前文件名开头抠出来，不用另外存 */
    unsigned long boot = 0;
    const char *base = strrchr(s_path, '/');
    if (base != NULL) {
        boot = strtoul(base + 1, NULL, 10);
    }

    char want[LOG_NAME_MAX];
    name_for(want, sizeof(want), (uint32_t)boot, &tm, true);
    if (strcmp(want, s_path) == 0) {
        s_renamed = true;
        return;
    }

    /* 关 → 改名 → 用新名字重开，后续日志接着往里写。
     *
     * 必须拿 s_lock：别的任务可能正卡在 file_append() 里 fwrite，
     * 这时不打招呼就 fclose()/重开，它写的是一个已释放的 FILE*，
     * 堆一被踩坏就是 panic（实测每次 SNTP 对时后马上重启就是这个）。
     * 做法：先置 s_busy 让新来的日志直接跳过，再拿锁等正在写的那一下写完。
     * 持锁期间不能打 ESP_LOG（会走回钩子自己套自己）。 */
    s_busy = true;
    if (s_lock == NULL || xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) != pdTRUE) {
        s_busy = false;                 /* 拿不到锁：这帧不改名，下帧再试 */
        return;
    }
    fclose(s_fp);
    s_fp = NULL;

    /* 对时了：先把这次开机早些时候那些「2000-01-01」的时间戳改写成真实时间，
     * 再改名。都在持锁 + s_busy 期间做，别的任务写不进来。 */
    {
        int64_t up_now = esp_timer_get_time() / 1000000;
        rewrite_fake_stamps((int64_t)time(NULL) - up_now);
    }

    bool ok = (rename(s_path, want) == 0);
    if (ok) {
        snprintf(s_path, sizeof(s_path), "%s", want);
    }
    bool reopened = open_append();
    xSemaphoreGive(s_lock);

    s_busy = false;
    s_renamed = true;
    if (!reopened) {
        s_ready = false;
    }

    if (!ok) {
        printf("[LOGFILE] 改名失败，日志继续写在原文件\n");
    }
}

void logfile_suspend(void)
{
    if (!s_ready) {
        return;                         /* 本来就没开文件 */
    }
    /* 先关掉直写开关：这之后 logfile_write() 走 pend 缓存，
     * 不会再有线程拿到一个已经无效的 FILE* */
    s_ready = false;
    if (s_lock != NULL && xSemaphoreTake(s_lock, pdMS_TO_TICKS(100)) != pdTRUE) {
        s_fp = NULL;                    /* 拿不到锁就别硬关，宁可漏几行 */
        return;
    }
    if (s_fp != NULL) {
        fflush(s_fp);
        fclose(s_fp);
        s_fp = NULL;
    }
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
}

esp_err_t logfile_clear_all(uint32_t boot_count)
{
    /* 先停直写：这之后日志进 RAM 缓存，不会再有任务拿着要被删的 FILE* */
    s_ready = false;

    if (s_lock == NULL || xSemaphoreTake(s_lock, pdMS_TO_TICKS(500)) != pdTRUE) {
        s_ready = (s_fp != NULL);       /* 拿不到锁就保持原样，什么都没删 */
        return ESP_ERR_TIMEOUT;
    }
    if (s_fp != NULL) {
        fflush(s_fp);
        fclose(s_fp);
        s_fp = NULL;
    }
    s_busy = true;

    int removed = 0;
    DIR *d = opendir(LOG_DIR);
    char p[LOG_NAME_MAX + 260];     /* d_name 最长 255，别让 gcc 报截断 */
    if (d != NULL) {
        struct dirent *ent;
        while ((ent = readdir(d)) != NULL) {
            if (ent->d_name[0] == '.') continue;    /* . / .. */
            snprintf(p, sizeof(p), LOG_DIR "/%s", ent->d_name);
            if (unlink(p) == 0) removed++;
        }
        closedir(d);
    }

    /* 缓存里装的是刚删掉那份日志的尾巴，别补写回去 */
    s_pend_len = 0;
    s_renamed = false;
    s_full = false;
    s_bytes = 0;

    struct tm tm;
    bool real = wifi_link_clock_ready() && wifi_link_clock_now(&tm);
    if (!real) {
        now_tm(&tm);
    }
    name_for(s_path, sizeof(s_path), boot_count, &tm, real);

    s_busy = false;
    bool ok = open_append();
    s_ready = ok;
    xSemaphoreGive(s_lock);

    printf("[LOGFILE] 已清除 %d 个日志文件，新日志：%s\n", removed, s_path);
    return ok ? ESP_OK : ESP_FAIL;
}

void logfile_resume(void)
{
    if (s_ready || s_path[0] == '\0') {
        return;
    }
    if (usb_msc_is_usb_visible()) {
        return;                         /* 卡还在电脑手里，等真收回来再开 */
    }
    if (!open_append()) {
        return;                         /* 卡还没挂好：保持挂起，下次再试 */
    }
    s_ready = true;
    if (s_pend_len > 0) {
        file_append(s_pend, s_pend_len, LOG_CLS_NORMAL);
        s_pend_len = 0;
    }
}