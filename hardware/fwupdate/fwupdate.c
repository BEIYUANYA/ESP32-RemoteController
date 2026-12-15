#include "fwupdate.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <dirent.h>
#include <unistd.h>

#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "sdkconfig.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "FWUPD";

/* 镜像布局（见 esp_image_format.h）：
 *   0x00  uint8  魔数 0xE9
 *   ...   段头
 *   0x20  esp_app_desc_t（magic_word / version / project_name / time / date ...）
 * 只读前 0x100 字节就够判断「这是不是一个能给本机用的 app 镜像」。 */
#define FW_IMAGE_MAGIC     0xE9
#define FW_DESC_OFFSET     0x20

/* 一次读多少写多少。必须放内部 RAM：写 flash 时缓存是关的，
 * PSRAM 里的缓冲区这时候读不到。 */
#define FW_CHUNK          4096

static bool is_bin_name(const char *nm)
{
    size_t len = strlen(nm);
    if (len < 5 || len >= 64) return false;          /* 至少 a.bin */
    return strcasecmp(nm + len - 4, ".bin") == 0;
}

bool fwupdate_scan(fwupdate_info_t *out)
{
    if (out == NULL) return false;
    memset(out, 0, sizeof(*out));

    DIR *d = opendir(FWUPDATE_DIR);
    if (d == NULL) return false;                     /* 没有这个目录就是不升级 */

    char name[64] = { 0 };
    int  count = 0;
    struct dirent *ent;
    while ((ent = readdir(d)) != NULL) {
        if (!is_bin_name(ent->d_name)) continue;
        count++;
        /* 文件名不固定，随便起；只取第一个，其余的在下面告警 */
        if (name[0] == '\0') {
            /* is_bin_name 已经保证长度 < 64，直接按实际长度搬，别用过 snprintf */
            memcpy(name, ent->d_name, strlen(ent->d_name) + 1);
        }
    }
    closedir(d);
    if (name[0] == '\0') return false;
    if (count > 1) {
        ESP_LOGW(TAG, "%s 里有 %d 个 .bin，这次先用 %s（其余的删掉）",
                 FWUPDATE_DIR, count, name);
    }

    memcpy(out->name, name, strlen(name) + 1);
    snprintf(out->path, sizeof(out->path), "%s/%s", FWUPDATE_DIR, name);

    FILE *fp = fopen(out->path, "rb");
    if (fp == NULL) {
        ESP_LOGW(TAG, "打不开 %s", out->path);
        return false;
    }

    uint8_t hdr[0x100];
    size_t  got = fread(hdr, 1, sizeof(hdr), fp);
    if (fseek(fp, 0, SEEK_END) == 0) {
        long sz = ftell(fp);
        out->size = (sz > 0) ? (uint32_t)sz : 0;
    }
    fclose(fp);

    if (got < sizeof(hdr) || hdr[0] != FW_IMAGE_MAGIC) {
        ESP_LOGW(TAG, "%s 不是 ESP app 镜像（魔数 0x%02X）", out->name, hdr[0]);
        return false;
    }

    esp_app_desc_t desc;
    memcpy(&desc, hdr + FW_DESC_OFFSET, sizeof(desc));
    if (desc.magic_word != ESP_APP_DESC_MAGIC_WORD) {
        ESP_LOGW(TAG, "%s 的 app 描述魔数不对（0x%08X）", out->name,
                 (unsigned)desc.magic_word);
        return false;
    }

    /* 项目名必须和当前固件一致：防止有人把别的工程的 bin 丢进去 */
    const esp_app_desc_t *self = esp_app_get_description();
    if (strncmp(desc.project_name, self->project_name, sizeof(desc.project_name)) != 0) {
        ESP_LOGW(TAG, "%s 是别的工程（%s），不升", out->name, desc.project_name);
        return false;
    }

    /* 和正在跑的这版比一比：用 app_elf_sha256（esptool 烧写时按 ELF 内容填进去的
     * 指纹），内容完全一样才算同一版，卡上留着装过的 .bin 不会每次开机都弹提示。
     *
     * 别拿 date/time 比！它们来自 IDF 组件 esp_app_format/esp_app_desc.c 的
     * __DATE__/__TIME__，那个 .c 只有第一次编译时才会重新编，之后连着改代码
     * 重编，日期时间一直不变 —— 新固件会被误判成「和当前一样」而拒绝升级。
     * （实测：11 月 2 日重编，desc 里还写着 Nov 1 21:53:57。） */
    const esp_partition_t *run = esp_ota_get_running_partition();
    if (run != NULL) {
        esp_app_desc_t cur;
        if (esp_partition_read(run, FW_DESC_OFFSET, &cur, sizeof(cur)) == ESP_OK &&
            cur.magic_word == ESP_APP_DESC_MAGIC_WORD &&
            memcmp(cur.app_elf_sha256, desc.app_elf_sha256,
                   CONFIG_APP_RETRIEVE_LEN_ELF_SHA) == 0) {
            ESP_LOGI(TAG, "%s 和当前固件是同一版（ELF 指纹相同），不提示升级",
                     out->name);
            return false;
        }
    }

    /* 描述里这几格不保证是 0 结尾，拷出来自己补 */
    snprintf(out->version, sizeof(out->version), "%.*s",
             (int)sizeof(desc.version), desc.version);
    snprintf(out->date, sizeof(out->date), "%.*s", (int)sizeof(desc.date), desc.date);
    snprintf(out->time, sizeof(out->time), "%.*s", (int)sizeof(desc.time), desc.time);

    ESP_LOGI(TAG, "发现固件 %s：%u 字节，版本 %s，%s %s",
             out->name, (unsigned)out->size, out->version, out->date, out->time);
    return true;
}

esp_err_t fwupdate_apply(const fwupdate_info_t *info,
                         void (*progress)(int pct, void *arg), void *arg)
{
    if (info == NULL || info->size == 0) return ESP_ERR_INVALID_ARG;

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (part == NULL) {
        ESP_LOGE(TAG, "没有可写的 app 分区（分区表缺 ota_0/ota_1？）");
        return ESP_ERR_NOT_FOUND;
    }

    if (info->size > part->size) {
        ESP_LOGE(TAG, "固件 %u 字节比分区 %u 字节还大", (unsigned)info->size,
                 (unsigned)part->size);
        return ESP_ERR_INVALID_SIZE;
    }

    FILE *fp = fopen(info->path, "rb");
    if (fp == NULL) return ESP_ERR_NOT_FOUND;

    uint8_t *buf = heap_caps_malloc(FW_CHUNK, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (buf == NULL) {
        fclose(fp);
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "写入分区 %s（0x%06X，%u 字节）", part->label,
             (unsigned)part->address, (unsigned)info->size);

    /* 这里必须是 OTA_WITH_SEQUENTIAL_WRITES，不能用 OTA_SIZE_UNKNOWN。
     * 用 OTA_SIZE_UNKNOWN（或真实长度）时 esp_ota_begin 会先把**整块分区**
     * 一次性擦掉才开始返回——3MB 分区要擦十几到几十秒，这期间屏幕上只能
     * 停在 0%，看着像卡死。顺序写模式改成在 esp_ota_write 里按 4KB 扇区
     * 边擦边写，第一块写完进度就动，也省掉擦多余空间的时间。
     * 前提：每块必须是 erase_size(4KB) 对齐地从 0 开始顺序写——下面
     * 读满一个 FW_CHUNK(4096) 再写就是为了这个。 */
    esp_ota_handle_t handle = 0;
    int64_t t0 = esp_timer_get_time();
    esp_err_t err = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin 失败：%s", esp_err_to_name(err));
        free(buf);
        fclose(fp);
        return err;
    }
    ESP_LOGI(TAG, "esp_ota_begin 完成（%lld ms），开始顺序写入",
             (long long)((esp_timer_get_time() - t0) / 1000));

    uint32_t done = 0;
    int last_pct = -1;
    while (err == ESP_OK) {
        /* 一定要凑满一块再写：顺序擦除模式是按「写到 4KB 边界就擦下一个扇区」
         * 算的，中途短读会让后面的擦除偏移对不齐，esp_partition_erase_range
         * 直接报 ESP_ERR_INVALID_ARG。只有文件末尾允许不足一块。 */
        size_t got = 0;
        while (got < FW_CHUNK) {
            size_t n = fread(buf + got, 1, FW_CHUNK - got, fp);
            if (n == 0) break;
            got += n;
        }
        if (got == 0) break;                      /* 读完 或 读失败 */

        err = esp_ota_write(handle, buf, got);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write 失败（第 %u 字节）：%s",
                     (unsigned)done, esp_err_to_name(err));
            break;
        }
        done += (uint32_t)got;

        int pct = (int)((uint64_t)done * 100 / info->size);
        if (pct > 100) pct = 100;
        if (pct != last_pct) {
            last_pct = pct;
            if (progress != NULL) progress(pct, arg);
        }

        /* 每块让一下：进度条要刷、看门狗要喂 */
        vTaskDelay(1);
    }
    ESP_LOGI(TAG, "写入阶段结束：%u 字节，用时 %lld ms", (unsigned)done,
             (long long)((esp_timer_get_time() - t0) / 1000));

    if (err == ESP_OK && ferror(fp)) {
        ESP_LOGE(TAG, "读卡出错（%u/%u 字节）", (unsigned)done, (unsigned)info->size);
        err = ESP_ERR_INVALID_STATE;
    }
    if (err == ESP_OK && done != info->size) {
        ESP_LOGE(TAG, "文件长度对不上：读到 %u，头里是 %u",
                 (unsigned)done, (unsigned)info->size);
        err = ESP_ERR_INVALID_SIZE;
    }

    free(buf);
    fclose(fp);

    if (err != ESP_OK) {
        esp_ota_abort(handle);
        return err;
    }

    /* 整包校验（段头 + 校验和）在这里做，通过才算写到可启动的一版 */
    err = esp_ota_end(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end 失败（镜像校验没过）：%s", esp_err_to_name(err));
        return err;
    }

    err = esp_ota_set_boot_partition(part);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition 失败：%s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "升级写入完成，下次从 %s 启动", part->label);
    return ESP_OK;
}

esp_err_t fwupdate_mark_done(const fwupdate_info_t *info)
{
    if (info == NULL) return ESP_ERR_INVALID_ARG;

    char done_path[sizeof(info->path) + 8];
    snprintf(done_path, sizeof(done_path), "%s.done", info->path);

    unlink(done_path);                       /* 上一次留下的同名残留先删掉 */
    if (rename(info->path, done_path) != 0) {
        /* 改名失败也不影响已经切好的启动分区，只是下次开机还会提示 */
        ESP_LOGW(TAG, "改名失败：%s -> %s", info->path, done_path);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "已改名：%s", done_path);
    return ESP_OK;
}
