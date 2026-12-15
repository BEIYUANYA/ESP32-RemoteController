/**
 * @file font.c
 * @brief SD 卡 .fnt 字库：按需读取 + 1bpp 渲染 + UTF-8 解码
 *
 * 内存模型（FW33 起）：**字库文件留在 SD 卡，不进固件、也不整块读进 RAM。**
 *   - 开机只打开文件、校验文件头，并把「每 64 条索引里的第一个码点」抽出来
 *     （cjk16 全量 GB2312 只要 108 条 × 4B = 432B），二分查找定位块号；
 *   - 真正的索引块（64 条 = 512B）按块读，同一块里的字反复用到时直接命中；
 *   - 字模（16 号 32B / 24 号 72B）画之前按偏移读一次，画完即丢。
 *
 * 为什么不整块加载：cjk16 全量 GB2312 6862 字，点阵区 219584B + 索引 54928B。
 * 本板 PSRAM 没初始化，内部 RAM 最大的连续块实测约 270KB，整份 274512B
 * 塞不进去；就算塞进去，BLE 栈一开就没堆了。按需读只花约 2KB。
 *
 * 文件格式：
 *   32B 头（FNT1）+ 每字 8B 索引（码点 u32, 偏移 u32，按码点升序）
 *   + 每字 stride*glyph_h 字节 1bpp 点阵（MSB 在左，逐行）
 *
 * 渲染：1bpp → RGB565 缓冲 → tft_set_window + tft_write_buffer。
 * 缓冲是 32x32 像素的静态数组（2048B），最多写字模那么大；超出可见区的先裁掉。
 */
#include "font.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "tft.h"

static const char *TAG = "FONT";

/* 索引处理粒度：64 条 = 一个 512B 扇区。块内再二分只查 RAM，不碰卡。 */
#define IDX_BLOCK_ENTRIES   64
#define IDX_BLOCK_BYTES     (IDX_BLOCK_ENTRIES * 8)

typedef struct {
    /* header */
    uint16_t version;
    uint8_t  bpp;
    uint8_t  glyph_w;
    uint8_t  glyph_h;
    uint16_t glyph_count;
    uint32_t index_off;
    uint32_t data_off;
    uint32_t first_cp;
    uint32_t last_cp;
    uint32_t stride;             /* 每行字节数 */
    uint32_t per_glyph;          /* stride * glyph_h */

    FILE    *fp;                 /* SD 上的 .fnt，开机一直开着 */
    uint8_t *mem;                /* 整个 .fnt 拷进 PSRAM，按需读字模不再碰卡 */
    uint32_t mem_size;
    uint32_t block_count;
    uint32_t *block_first;       /* 每块第一条的码点，block_count * 4B */
    uint8_t  idx_blk[IDX_BLOCK_BYTES];
    int32_t  idx_blk_no;         /* 当前缓存的是第几块，-1 = 空 */
    bool     loaded;
} font_t;

static font_t s_font16;
static font_t s_font24;
static esp_err_t s_font_err = ESP_ERR_NOT_FOUND;

/* 缺失字形警告限频：相同码点 1s 内最多打一条 */
#define MISS_LOG_MAX   16
static uint32_t s_miss_cp[MISS_LOG_MAX];
static uint32_t s_miss_last_ms[MISS_LOG_MAX];
static int s_miss_count = 0;

static void font_miss_warn(uint32_t cp, uint8_t sizey)
{
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
    for (int i = 0; i < s_miss_count; i++) {
        if (s_miss_cp[i] == cp && (now_ms - s_miss_last_ms[i]) < 1000) {
            return;
        }
    }
    ESP_LOGW(TAG, "缺字形 U+%04lX size=%u", (unsigned long)cp, sizey);
    if (s_miss_count < MISS_LOG_MAX) {
        s_miss_cp[s_miss_count] = cp;
        s_miss_last_ms[s_miss_count] = now_ms;
        s_miss_count++;
    }
}


/* 开机校验/建块索引时的读写缓冲，只在 font_open() 里用 */
static uint8_t s_io_buf[4096];

/* -------- CRC32 (IEEE 802.3, polynomial 0xEDB88320, same as zlib.crc32) -------- */

static uint32_t s_crc_table[256];
static bool s_crc_table_init = false;

static void crc32_init(void)
{
    if (s_crc_table_init) return;
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) {
            c = (c & 1) ? (0xEDB88320 ^ (c >> 1)) : (c >> 1);
        }
        s_crc_table[i] = c;
    }
    s_crc_table_init = true;
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len)
{
    crc ^= 0xFFFFFFFF;
    for (size_t i = 0; i < len; i++) {
        crc = s_crc_table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFF;
}

/* -------- Little-endian helpers (ESP32 native is LITTLE_ENDIAN) -------- */

static uint16_t le16(const uint8_t *p) { uint16_t v; memcpy(&v, p, 2); return v; }
static uint32_t le32(const uint8_t *p) { uint32_t v; memcpy(&v, p, 4); return v; }

/* ================================================================
 *  打开 + 校验（开机一次）
 * ================================================================ */

static void font_close(font_t *f)
{
    if (f->fp != NULL) {
        fclose(f->fp);
        f->fp = NULL;
    }
    free(f->block_first);
    f->block_first = NULL;
    if (f->mem != NULL) {
        heap_caps_free(f->mem);
        f->mem = NULL;
        f->mem_size = 0;
    }
    f->loaded = false;
}

/**
 * @brief 打开 .fnt，读文件头、抽块索引、做 CRC 校验
 *
 * CRC 要顺序读完整个文件（cjk16 约 274KB），SD 上大约 100~300ms，
 * 只在开机（或 SD 后挂上时）跑一次。
 */
static esp_err_t font_open(const char *path, font_t *f, const char *name)
{
    font_close(f);
    memset(f, 0, sizeof(*f));
    f->idx_blk_no = -1;

    int64_t t0 = esp_timer_get_time();

    FILE *fp = fopen(path, "rb");
    if (fp == NULL) {
        ESP_LOGW(TAG, "%s: 打不开 %s（SD 没挂上 / 没有这个文件）", name, path);
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t head[32];
    if (fread(head, 1, sizeof(head), fp) != sizeof(head) || memcmp(head, "FNT1", 4) != 0) {
        ESP_LOGE(TAG, "%s: 文件头不对（%s）", name, path);
        fclose(fp);
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t version    = le16(head + 4);
    uint8_t  bpp        = head[6];
    uint8_t  glyph_w    = head[7];
    uint8_t  glyph_h    = head[8];
    uint16_t glyph_cnt  = le16(head + 10);
    uint32_t index_off  = le32(head + 12);
    uint32_t data_off   = le32(head + 16);
    uint32_t first_cp   = le32(head + 20);
    uint32_t last_cp    = le32(head + 24);
    uint32_t crc_stored = le32(head + 28);

    if (version != 1 || bpp != 1 || glyph_w == 0 || glyph_h == 0 ||
        glyph_w > 32 || glyph_h > 32 || glyph_cnt == 0 || index_off != 32) {
        ESP_LOGE(TAG, "%s: 头字段不支持 (ver=%u bpp=%u %ux%u count=%u)",
                 name, version, bpp, glyph_w, glyph_h, glyph_cnt);
        fclose(fp);
        return ESP_ERR_NOT_SUPPORTED;
    }

    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    /* 回到索引区开头（不是文件开头！否则把 32B 文件头当成第 0 条索引读） */
    fseek(fp, (long)index_off, SEEK_SET);

    uint32_t stride    = (glyph_w + 7) / 8;
    uint32_t per_glyph = stride * glyph_h;
    uint32_t expected  = data_off + (uint32_t)glyph_cnt * per_glyph;
    if ((uint32_t)fsize != expected ||
        index_off + (uint32_t)glyph_cnt * 8 > data_off) {
        ESP_LOGE(TAG, "%s: 文件大小对不上 (%ld != %lu)", name, fsize,
                 (unsigned long)expected);
        fclose(fp);
        return ESP_ERR_INVALID_SIZE;
    }

    uint32_t blocks = (glyph_cnt + IDX_BLOCK_ENTRIES - 1) / IDX_BLOCK_ENTRIES;
    uint32_t *block_first = calloc(blocks, sizeof(uint32_t));
    if (block_first == NULL) {
        ESP_LOGE(TAG, "%s: 块索引分配失败", name);
        fclose(fp);
        return ESP_ERR_NO_MEM;
    }

    /* ---- 索引区：顺序读一遍，抽块首码点 + 校验偏移 + 算 CRC ---- */
    crc32_init();
    uint8_t head_crc[32];
    memcpy(head_crc, head, 32);
    memset(head_crc + 28, 0, 4);
    uint32_t crc_calc = crc32_update(0, head_crc, 32);

    uint32_t done = 0;
    bool ok = true;
    while (done < glyph_cnt) {
        uint32_t n = glyph_cnt - done;
        if (n > IDX_BLOCK_ENTRIES) n = IDX_BLOCK_ENTRIES;
        if (fread(s_io_buf, 1, n * 8, fp) != n * 8) { ok = false; break; }
        crc_calc = crc32_update(crc_calc, s_io_buf, n * 8);
        for (uint32_t k = 0; k < n; k++) {
            uint32_t cp  = le32(s_io_buf + k * 8);
            uint32_t off = le32(s_io_buf + k * 8 + 4);
            if (off != (done + k) * per_glyph) {
                ESP_LOGE(TAG, "%s: 第 %lu 条索引偏移不对", name,
                         (unsigned long)(done + k));
                ok = false;
                break;
            }
            if ((done + k) % IDX_BLOCK_ENTRIES == 0) {
                block_first[(done + k) / IDX_BLOCK_ENTRIES] = cp;
            }
        }
        if (!ok) break;
        done += n;
    }

    /* ---- 点阵区：流式读完算 CRC（数据本身不驻留） ---- */
    if (ok) {
        if (fseek(fp, (long)data_off, SEEK_SET) != 0) {
            ok = false;
        } else {
            uint32_t left = (uint32_t)fsize - data_off;
            while (left > 0) {
                size_t chunk = left < sizeof(s_io_buf) ? left : sizeof(s_io_buf);
                if (fread(s_io_buf, 1, chunk, fp) != chunk) { ok = false; break; }
                crc_calc = crc32_update(crc_calc, s_io_buf, chunk);
                left -= (uint32_t)chunk;
            }
        }
    }

    if (!ok) {
        ESP_LOGE(TAG, "%s: 读文件失败（索引 done=%lu/%u）", name,
                 (unsigned long)done, glyph_cnt);
        free(block_first);
        fclose(fp);
        return ESP_ERR_INVALID_STATE;
    }
    if (crc_calc != crc_stored) {
        ESP_LOGE(TAG, "%s: CRC 不对（存 0x%08X 算 0x%08X），字库文件可能没拷全",
                 name, crc_stored, crc_calc);
        free(block_first);
        fclose(fp);
        return ESP_ERR_INVALID_CRC;
    }

    f->version     = version;
    f->bpp         = bpp;
    f->glyph_w     = glyph_w;
    f->glyph_h     = glyph_h;
    f->glyph_count = glyph_cnt;
    f->index_off   = index_off;
    f->data_off    = data_off;
    f->first_cp    = first_cp;
    f->last_cp     = last_cp;
    f->stride      = stride;
    f->per_glyph   = per_glyph;
    f->fp          = fp;
    f->block_count = blocks;
    f->block_first = block_first;
    f->idx_blk_no  = -1;
    f->loaded      = true;

    /* 字库整体搬进 PSRAM：以前每个汉字都要 fseek+fread 一次 SD，
     * 一屏菜单几十个字就是几十次卡访问，切页明显发顿。 */
    if (fseek(fp, 0, SEEK_SET) == 0) {
        uint8_t *mem = heap_caps_malloc((size_t)fsize,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (mem != NULL) {
            if (fread(mem, 1, (size_t)fsize, fp) == (size_t)fsize) {
                f->mem = mem;
                f->mem_size = (uint32_t)fsize;
            } else {
                heap_caps_free(mem);
            }
        }
    }

    ESP_LOGI(TAG, "OK(%s): %s  %ux%u  count=%u  file=%ld KB  块索引=%lu B  crc=0x%08X  %lld ms",
             f->mem ? "PSRAM" : "SD", name, glyph_w, glyph_h, glyph_cnt,
             fsize / 1024, (unsigned long)blocks * 4, crc_stored,
             (long long)((esp_timer_get_time() - t0) / 1000));
    return ESP_OK;
}

/* ================================================================
 *  按需查找 + 读取
 * ================================================================ */

/** 把第 b 块索引读进缓存（块内二分只在 RAM 里做） */
static bool font_load_block(font_t *f, uint32_t b)
{
    if (f->idx_blk_no == (int32_t)b) {
        return true;
    }
    uint32_t first = b * IDX_BLOCK_ENTRIES;
    uint32_t n = f->glyph_count - first;
    if (n > IDX_BLOCK_ENTRIES) n = IDX_BLOCK_ENTRIES;
    if (f->mem != NULL) {
        uint32_t off = f->index_off + first * 8;
        if (off + n * 8 > f->mem_size) {
            f->idx_blk_no = -1;
            return false;
        }
        memcpy(f->idx_blk, f->mem + off, n * 8);
    } else if (fseek(f->fp, (long)(f->index_off + first * 8), SEEK_SET) != 0 ||
               fread(f->idx_blk, 1, n * 8, f->fp) != n * 8) {
        f->idx_blk_no = -1;
        return false;
    }
    f->idx_blk_no = (int32_t)b;
    return true;
}

/**
 * @brief 码点 → 字模序号
 *
 * 先在 RAM 里的块首码点表二分（约 7 步），再读一次 512B 索引块，
 * 块内二分（6 步）。同一块里的连续字符不会重复读卡。
 */
static bool font_find_glyph(font_t *f, uint32_t cp, uint32_t *out_idx)
{
    if (!f->loaded || cp < f->first_cp || cp > f->last_cp) {
        return false;
    }

    /* 找最后一个 block_first <= cp 的块 */
    uint32_t lo = 0, hi = f->block_count;
    while (lo < hi) {
        uint32_t mid = (lo + hi) >> 1;
        if (f->block_first[mid] <= cp) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    if (lo == 0) {
        return false;
    }
    uint32_t b = lo - 1;
    if (!font_load_block(f, b)) {
        return false;
    }

    uint32_t first = b * IDX_BLOCK_ENTRIES;
    uint32_t n = f->glyph_count - first;
    if (n > IDX_BLOCK_ENTRIES) n = IDX_BLOCK_ENTRIES;

    uint32_t l = 0, h = n;
    while (l < h) {
        uint32_t mid = (l + h) >> 1;
        uint32_t entry_cp = le32(f->idx_blk + mid * 8);
        if (entry_cp == cp) {
            *out_idx = first + mid;
            return true;
        } else if (entry_cp < cp) {
            l = mid + 1;
        } else {
            h = mid;
        }
    }
    return false;
}

/** 读一个字模到 dst（per_glyph 字节） */
static bool font_load_glyph(font_t *f, uint32_t idx, uint8_t *dst)
{
    if (f->mem != NULL) {
        uint32_t off = f->data_off + idx * f->per_glyph;
        if (off + f->per_glyph > f->mem_size) {
            return false;
        }
        memcpy(dst, f->mem + off, f->per_glyph);
        return true;
    }
    if (fseek(f->fp, (long)(f->data_off + idx * f->per_glyph), SEEK_SET) != 0) {
        return false;
    }
    return fread(dst, 1, f->per_glyph, f->fp) == f->per_glyph;
}

esp_err_t font_init(void)
{
    esp_err_t ret;

    if (!s_font16.loaded) {
        ret = font_open(FONT_PATH_16, &s_font16, "cjk16");
        if (ret != ESP_OK) {
            s_font_err = ret;
        }
    }
    if (!s_font24.loaded) {
        ret = font_open(FONT_PATH_24, &s_font24, "cjk24");
        if (ret != ESP_OK) {
            ESP_LOGI(TAG, "cjk24 没加载（可选，不影响 16 号中文）");
        }
    }

    if (s_font16.loaded || s_font24.loaded) {
        s_font_err = ESP_OK;
    }
    return ESP_OK;
}

void font_suspend(void)
{
    font_close(&s_font16);
    font_close(&s_font24);
}

esp_err_t font_status(void)
{
    return s_font_err;
}

bool font_is_loaded(uint8_t sizey)
{
    if (sizey == 24) return s_font24.loaded;
    if (sizey == 16) return s_font16.loaded;
    return false;
}

/* -------- 1bpp glyph rendering -------- */

/* RGB565 点阵缓冲：32x32 像素 = 2048 字节，静态分配。
 * 只在 ui_task 里调用（tft_write_buffer 是同步轮询发送，返回前数据已推完），
 * 所以静态缓冲不会冲突，也避免把 1KB+ 压到任务栈上。
 *
 * 注意这里存的是**字节**缓冲、高字节在前，不是 uint16_t 数组。
 * ST7789 走 16bit RGB565，SPI 上先发高字节（tft_show_char 的 rowbuf
 * 也是这么拼的）。ESP32 是小端，直接塞 uint16_t 会让每个像素高低字节
 * 反过来——白色还是白色，所以看不出问题，但深蓝的底会变成发黄的橄榄色，
 * 汉字就像贴在一块黄纸片上。 */
#define FONT_RGB_MAX_PIXELS  (32 * 32)
static uint8_t s_rgb_buf[FONT_RGB_MAX_PIXELS * 2];

static void font_render_glyph(uint16_t x, uint16_t y, uint16_t fc, uint16_t bc,
                              const uint8_t *src, uint8_t glyph_w, uint8_t glyph_h)
{
    if ((uint32_t)glyph_w * glyph_h > FONT_RGB_MAX_PIXELS) {
        return;
    }

    /* 裁剪到可见区。tft_set_window 不做边界检查（tft.c:287），坐标是 uint16_t，
     * 越界会写进 240px 玻璃的不可见区甚至绕回来，24 号字画在 y=307 / x=158
     * 就会踩到。这里先把要交给屏幕的部分裁成一个子矩形。 */
    uint16_t sw = tft_width();
    uint16_t sh = tft_height();
    if (x >= sw || y >= sh) {
        return;
    }

    uint16_t tw = glyph_w;
    uint16_t th = glyph_h;
    if ((uint32_t)x + tw > sw) tw = (uint16_t)(sw - x);
    if ((uint32_t)y + th > sh) th = (uint16_t)(sh - y);

    uint8_t stride = (uint8_t)((glyph_w + 7) / 8);

    /* 子图的按行步长是 tw 而不是 glyph_w，所以只能填左上角 tw x th 这一块。
     * 每像素写两个字节，高字节在前（和 tft_show_char 的 rowbuf 一致）。 */
    for (uint16_t row = 0; row < th; row++) {
        uint8_t *dst = &s_rgb_buf[(size_t)row * tw * 2];
        const uint8_t *srow = src + row * stride;
        for (uint16_t col = 0; col < tw; col++) {
            uint8_t bit = srow[col >> 3] & (0x80 >> (col & 7));
            uint16_t c = bit ? fc : bc;
            dst[col * 2]     = (uint8_t)(c >> 8);
            dst[col * 2 + 1] = (uint8_t)(c & 0xFF);
        }
    }

    tft_set_window(x, y, (uint16_t)(x + tw - 1), (uint16_t)(y + th - 1));
    tft_write_buffer(s_rgb_buf, (size_t)tw * th * 2);
}

/* -------- UTF-8 decode (inline, no extra lib) -------- */

static const char *utf8_next_cp(const char *s, uint32_t *cp_out, uint8_t *adv_out)
{
    uint8_t b0 = (uint8_t)s[0];
    if ((b0 & 0x80) == 0) {
        *cp_out = b0;
        *adv_out = 1;
    } else if ((b0 & 0xE0) == 0xC0) {
        *cp_out = ((b0 & 0x1F) << 6) | ((uint8_t)s[1] & 0x3F);
        *adv_out = 2;
    } else if ((b0 & 0xF0) == 0xE0) {
        *cp_out = ((b0 & 0x0F) << 12) | (((uint8_t)s[1] & 0x3F) << 6) | ((uint8_t)s[2] & 0x3F);
        *adv_out = 3;
    } else if ((b0 & 0xF8) == 0xF0) {
        *cp_out = ((b0 & 0x07) << 18) | (((uint8_t)s[1] & 0x3F) << 12)
                | (((uint8_t)s[2] & 0x3F) << 6) | ((uint8_t)s[3] & 0x3F);
        *adv_out = 4;
    } else {
        *cp_out = 0xFFFD;
        *adv_out = 1;
    }
    return s + *adv_out;
}

/* -------- Public API -------- */

void font_draw_utf8(uint16_t x, uint16_t y, const char *str,
                    uint16_t fc, uint16_t bc, uint8_t sizey)
{
    if (!str || !*str) return;
    /* 只有 16 / 24 有 .fnt 路径。其它字号（含 12）走逐字节 tft_show_char，
     * 而 tft_show_char 会把非 ASCII 字节换成空格 —— 也就是说 12 号**画不出
     * 中文**，只会留下空白。12 号只许用于纯 ASCII 文本。 */
    if (sizey != 16 && sizey != 24) {
        while (*str) {
            tft_show_char(x, y, *str, fc, bc, sizey, 0);
            x += (sizey / 2);
            str++;
        }
        return;
    }
    font_t *f = (sizey == 24) ? &s_font24 : &s_font16;

    uint8_t bits[32 * 32 / 8];      /* 最大 32x32 1bpp = 128B，放栈上 */
    if (f->per_glyph > sizeof(bits)) {
        return;
    }

    uint16_t cx = x;
    const char *p = str;
    while (*p) {
        uint32_t cp;
        uint8_t adv;
        p = utf8_next_cp(p, &cp, &adv);

        /* ASCII: always use tft_show_char, fast path */
        if (cp >= 0x20 && cp <= 0x7E) {
            tft_show_char(cx, y, (char)cp, fc, bc, sizey, 0);
            cx += (sizey / 2);
            continue;
        }

        /* CJK: 索引 + 字模都从 SD 按需读 */
        uint32_t idx;
        if (font_find_glyph(f, cp, &idx) && font_load_glyph(f, idx, bits)) {
            font_render_glyph(cx, y, fc, bc, bits, f->glyph_w, f->glyph_h);
            cx += f->glyph_w;
        } else if (sizey == 24 && s_font16.loaded &&
                   font_find_glyph(&s_font16, cp, &idx) &&
                   font_load_glyph(&s_font16, idx, bits)) {
            font_miss_warn(cp, 24);
            font_render_glyph(cx, y + 4, fc, bc, bits, 16, 16);
            cx += 16;
        } else {
            font_miss_warn(cp, sizey);
            tft_show_char(cx, y, '?', fc, bc, sizey, 0);
            cx += (sizey / 2);
        }
    }
}

uint16_t font_text_width(const char *str, uint8_t sizey)
{
    if (!str) return 0;
    if (sizey != 16 && sizey != 24) {
        uint16_t w = 0;
        while (*str) { w += (sizey / 2); str++; }
        return w;
    }
    font_t *f = (sizey == 24) ? &s_font24 : &s_font16;
    uint16_t w = 0;
    const char *p = str;
    while (*p) {
        uint32_t cp;
        uint8_t adv;
        p = utf8_next_cp(p, &cp, &adv);
        if (cp >= 0x20 && cp <= 0x7E) {
            w += (sizey / 2);
        } else {
            uint32_t idx;
            if (font_find_glyph(f, cp, &idx)) {
                w += f->glyph_w;
            } else if (sizey == 24 && s_font16.loaded &&
                       font_find_glyph(&s_font16, cp, &idx)) {
                w += 16;
            } else {
                w += (sizey / 2);
            }
        }
    }
    return w;
}