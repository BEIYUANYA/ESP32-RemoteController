/**
 * @file sdcard.c
 * @brief SD 卡驱动实现（SDMMC 1-bit 模式 + FATFS）
 *
 * 使用 ESP-IDF sdmmc 组件（esp_driver_sdmmc + sdmmc）。
 * 硬件连接：SDCLK=GPIO42（串 22Ω）、CMD=GPIO38、D0=GPIO41。
 * 1-bit 模式比 4-bit 少 3 根线，速度足够（写 ~2MB/s）。
 *
 * SDMMC host 的 max_freq_khz 用 SDMMC_FREQ_DEFAULT（~20MHz），
 * 实际上卡初始化时会先降速（400kHz 识别阶段），识别成功后自动升速。
 */
#include "sdcard.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_vfs_fat.h"
#include "pins.h"

static const char *TAG = "SDCARD";

esp_err_t sdcard_init_raw(sdmmc_card_t **out_card)
{
    /* ---- 1. 配置 SDMMC 主机 ---- */
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;

    /* ---- 2. 配置 slot（1-bit 模式，D1/D2/D3 都不接） ----
     * SDMMC_SLOT_FLAG_INTERNAL_PULLUP 启用内部上拉，
     * SD CMD 和数据线在空闲时需要被拉高。
     */
    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.clk = SDMMC_CLK_GPIO;
    slot_config.cmd = SDMMC_CMD_GPIO;
    slot_config.d0  = SDMMC_D0_GPIO;
    slot_config.d1  = -1;
    slot_config.d2  = -1;
    slot_config.d3  = -1;
    /* 必须显式指定 1-bit！SDMMC_SLOT_WIDTH_DEFAULT 是 0，
     * 含义是“按最大宽度(4-bit)初始化”，驱动会去用 d1~d3 的 -1，
     * 报 Invalid GPIO number -1 导致 slot init 失败。 */
    slot_config.width = 1;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    /* ---- 3. 初始化 host + slot ---- */
    ESP_RETURN_ON_ERROR(host.init(), TAG, "host init failed");
    ESP_RETURN_ON_ERROR(
        sdmmc_host_init_slot(host.slot, &slot_config),
        TAG, "slot init failed");

    /* ---- 4. 分配卡结构体 + 识别卡 ----
     * sdmmc_card_init() 会发 CMD0/CMD8/ACMD41 完成卡识别和初始化，
     * 填充 sdmmc_card_t 的容量、类型等信息。
     */
    sdmmc_card_t *card = (sdmmc_card_t *)malloc(sizeof(sdmmc_card_t));
    if (!card) {
        ESP_LOGE(TAG, "SD 卡对象申请内存失败");
        host.deinit_p(host.slot);
        return ESP_ERR_NO_MEM;
    }

    /* 识别失败要释放卡结构体并反初始化 host：否则上层重试时
     * host.init() 会报"already initialized"，卡插好后也救不回来。 */
    {
        esp_err_t err = sdmmc_card_init(&host, card);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "SD 卡初始化失败(0x%x)：卡没插好 / 接触不良 / 卡坏了", err);
            free(card);
            host.deinit_p(host.slot);
            return err;
        }
    }

    /* 打印卡信息（容量、类型、速度级别） */
    sdmmc_card_print_info(stdout, card);

    ESP_LOGI(TAG, "SD 卡底层初始化完成（%llu MB，只起了 SDMMC，还没挂文件系统）",
             (unsigned long long)card->csd.capacity * 512 / (1024 * 1024));
    *out_card = card;
    return ESP_OK;
}

esp_err_t sdcard_mount_fatfs(const char *mount_point, sdmmc_card_t **out_card)
{
    /* ---- 1. 配置 SDMMC 主机（和 sdcard_init_raw 一样） ---- */
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;

    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.clk = SDMMC_CLK_GPIO;
    slot_config.cmd = SDMMC_CMD_GPIO;
    slot_config.d0  = SDMMC_D0_GPIO;
    slot_config.d1  = -1;
    slot_config.d2  = -1;
    slot_config.d3  = -1;
    slot_config.width = 1;   /* 同 sdcard_init_raw：显式 1-bit */
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    /* ---- 2. FATFS 挂载配置 ----
     * format_if_mount_failed = false 表示不自动格式化坏卡，
     *   防止把用户数据误擦。
     * max_files = 5 是同时打开的文件句柄数，足够一般用。
     * allocation_unit_size = 16KB 是 FAT 分配单元，SD 卡默认值。
     */
    esp_vfs_fat_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024,
    };

    /* ---- 3. 一体化挂载 ----
     * esp_vfs_fat_sdmmc_mount() 内部自动做 host.init + slot init + card init，
     * 然后把 FATFS 注册到 VFS。返回的 out_card 是识别到的卡信息，
     * 如果不关心可传 NULL。
     */
    esp_err_t ret = esp_vfs_fat_sdmmc_mount(mount_point, &host, &slot_config,
                                             &mount_config, out_card);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "文件系统挂载成功：%s", mount_point);
    }
    return ret;
}