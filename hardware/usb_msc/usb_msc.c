/**
 * @file usb_msc.c
 * @brief USB 设备：只保留虚拟 U 盘（MSC），USB CDC 已移除
 *
 * 日志/下载统一走 UART0 + CH340K，CH340 可以常驻，复位也不会掉线。
 * 原生 USB（GPIO19/20）只负责虚拟 U 盘，因此普通模式下**完全不装 TinyUSB**，
 * 电脑在原生 USB 口上什么设备都看不到，也就不会来探测 SD 卡。
 *
 * 为什么不做运行期切换：
 *   esp_tinyusb 的 tud_msc_read10_cb() 不检查当前挂载点，一律拿
 *   storage->mux_lock 去读 SD 卡。电脑只要在探测卷（Windows 每次枚举/
 *   打开盘符都会发 READ(10)），就和 FatFs 抢同一根 SDMMC 总线：
 *     E tinyusb_msc_storage: READ(10) command failed, ESP_ERR_TIMEOUT
 *   而 tinyusb_msc_set_storage_mount_point() 内部也是
 *   xSemaphoreTake(storage->mux_lock, portMAX_DELAY)，于是 UI 任务在这里
 *   永久阻塞，日志/心跳一起停 —— 「进 U 盘页没反应、串口也不出数据」。
 *
 * 现在的做法：
 *   普通模式：不装 TinyUSB。SD 卡用 esp_vfs_fat 挂 /sdcard（sdcard_mount_fatfs）。
 *   U 盘模式：开机读 NVS 标志，装 MSC-only 描述符并直接挂到 USB 上，应用没有 /sdcard。
 *   两种模式之间用 esp_restart() 切换。
 *
 * ⚠️ 普通模式下若仍看到「USB 串行设备 (COMxx)」= VID_303A PID_1001：
 *   那是芯片 ROM 的 USB-Serial-JTAG 下载口（GPIO18/19，S3 上电默认打开），
 *   不是本固件装的、也不是 Windows 缓存的幽灵设备。只要 USB 线插着它就一直挂着，
 *   整块板子可能同时有 3 个 USB 功能（S3 的 OTG 和 USB-Serial-JTAG 是两个独立 PHY）：
 *     303A:1001 MI_00  USB 串行设备 (COMxx)         ← ROM：USB-Serial-JTAG，串口监视器用它
 *     303A:1001 MI_02  USB JTAG/serial debug unit   ← ROM：JTAG 调试
 *     303A:4002        磁盘驱动器（MSC）             ← 本固件，只有 U 盘模式才有
 *   所以「COM 口一直在」根本不是 USB CDC 没删干净：
 *     · 看到 4002 盘符        → 本次开机是 U 盘模式（多半上次按了 L_UP，且已重启）
 *     · 没有 4002 但 COM 仍在 → 普通模式，COM 就是 ROM 的 JTAG 下载口
 *   它不受 CONFIG_USJ_ENABLE_USB_SERIAL_JTAG 控制（那是 IDF 驱动，固件里根本没装），
 *   Windows 里卸载也没用（ROM 每次枚举都会重新装驱动）。要它消失只能拔线，
 *   或者一次性熔断 eFuse（DIS_USB_JTAG / DIS_USB_SERIAL_JTAG，不可逆）——
 *   熔断后烧录只能走 CH340K 的 UART0 + BOOT。
 *   运行时用一次 NVS 读分辨模式（CH340 日志 / UART 控制台都能看）：
 *     [MSC] 普通模式：不装 USB …            ← 只有 ROM 的 1001，没有盘符
 *     [MSC] U 盘模式：SD 卡交给电脑 …        ← 有 4002 盘符
 */
#include "usb_msc.h"
#include "esp_log.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "tinyusb_msc.h"
#include "sdcard.h"

static const char *TAG = "USB_MSC";

#define NVS_NS   "usbdisk"
#define NVS_KEY  "pcmode"

/* ---- 自定义 USB 描述符（MSC only） ----
 * USB CDC 已移除，原生 USB 只在 U 盘模式出现，且只有一个 MSC 接口。
 * PID 0x4002 = 纯 MSC（沿用 Espressif/TinyUSB 的 PID 约定：bit0=CDC, bit1=MSC）。
 * 普通模式根本不调用 tinyusb_driver_install()，电脑在这个口上看不到任何设备。
 */
#define USB_DEV_VID         0x303A          /* Espressif */
#define USB_DEV_PID_MSC     0x4002          /* MSC only */

#define ITF_MSC             0

#define CFG_LEN_MSC         (TUD_CONFIG_DESC_LEN + TUD_MSC_DESC_LEN)

#define DEV_DESCRIPTOR(_pid) \
    { .bLength = sizeof(tusb_desc_device_t), .bDescriptorType = TUSB_DESC_DEVICE, \
      .bcdUSB = 0x0200, .bDeviceClass = TUSB_CLASS_UNSPECIFIED, .bDeviceSubClass = 0, \
      .bDeviceProtocol = 0, .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE, \
      .idVendor = USB_DEV_VID, .idProduct = _pid, .bcdDevice = 0x0100, \
      .iManufacturer = 0x01, .iProduct = 0x02, .iSerialNumber = 0x03, .bNumConfigurations = 1 }

static const tusb_desc_device_t s_dev_msc = DEV_DESCRIPTOR(USB_DEV_PID_MSC);

/* MSC only：U 盘模式 */
static const uint8_t s_cfg_msc[] = {
    TUD_CONFIG_DESCRIPTOR(1, 1, 0, CFG_LEN_MSC, TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP, 100),
    TUD_MSC_DESCRIPTOR(ITF_MSC, 0, 0x01, 0x81, 64),
};

static tinyusb_msc_storage_handle_t s_storage = NULL;
static sdmmc_card_t                *s_card    = NULL;
static bool                         s_usb_ready = false;
static bool                         s_msc_driver_ready = false;
static bool                         s_started = false;   /* usb_msc_start() 跑完 */
static bool                         s_pc_mode = false;   /* 本次开机 = U 盘模式 */

/* ---------------------------------------------------------------- */

bool usb_msc_pc_mode_requested(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    esp_err_t ret = nvs_open(NVS_NS, NVS_READONLY, &h);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open(%s) 失败 (0x%x)：没读成模式标志，按普通模式启动", NVS_NS, ret);
        return false;
    }
    ret = nvs_get_u8(h, NVS_KEY, &v);
    nvs_close(h);
    if (ret == ESP_ERR_NVS_NOT_FOUND) {
        return false;               /* 第一次开机，还没写过 */
    }
    ESP_LOGI(TAG, "NVS 模式标志 pcmode=%u%s", (unsigned)v, v == 1 ? "（U 盘模式）" : "");
    return v == 1;
}

void usb_msc_set_pc_mode(bool on)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open 失败 (0x%x)，模式标志没写进去", ret);
        return;
    }
    nvs_set_u8(h, NVS_KEY, on ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
    /* 提示语要说人话：以前只写「U 盘模式」，很多人以为已经切好了，
     * 结果电脑上 COM 口还挂着 ROM 的 USB-Serial-JTAG，被误当成「CDC 没删干净」。 */
    ESP_LOGI(TAG, "下次开机模式 = %s（L_UP 置标志，重启后生效；现在还没重启，USB 上仍是 ROM 的 303A:1001）",
             on ? "U 盘模式（L_DOWN 长按 3 秒可取消）" : "普通模式（USB 上只剩 ROM 的 303A:1001，本固件不装任何 USB 设备）");
}

/* ---------------- U 盘模式启动失败现场（写 NVS，下次开机打出来） ----------------
 * U 盘模式起不来时 USB 可能整个不工作；不过日志走 UART0/CH340，仍然看得到。
 * 还是把"走到第几步、错误码多少"存进 NVS，下次开机第一件事就打印并清掉，
 * 方便没有接串口时回溯。 */
#define NVS_KEY_STAGE  "pcstage"
#define NVS_KEY_ERR    "pcerr"

static void pc_stage_save(uint8_t stage, esp_err_t err)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_set_u8(h, NVS_KEY_STAGE, stage);
    nvs_set_i32(h, NVS_KEY_ERR, (int32_t)err);
    nvs_commit(h);
    nvs_close(h);
}

/** 开机时调用：上次 U 盘模式如果死在半路，把现场打印出来 */
static void pc_stage_report_and_clear(void)
{
    nvs_handle_t h;
    uint8_t stage = 0;
    int32_t err = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    bool has = (nvs_get_u8(h, NVS_KEY_STAGE, &stage) == ESP_OK);
    nvs_get_i32(h, NVS_KEY_ERR, &err);
    nvs_close(h);
    if (!has || stage == 0 || stage == 0xFF) {
        return;
    }
    ESP_LOGE(TAG, "上次 U 盘模式启动失败：停在阶段 %u，err=0x%x（1=卡 2=USB 3=MSC驱动 4=存储 5=OK）",
             (unsigned)stage, (unsigned)err);
    nvs_open(NVS_NS, NVS_READWRITE, &h);
    nvs_set_u8(h, NVS_KEY_STAGE, 0);
    nvs_set_i32(h, NVS_KEY_ERR, 0);
    nvs_commit(h);
    nvs_close(h);
}

/* ---------------------------------------------------------------- */

static void storage_mount_changed_cb(tinyusb_msc_storage_handle_t handle,
                                     tinyusb_msc_event_t *event, void *arg)
{
    (void)handle;
    (void)arg;
    switch (event->id) {
    case TINYUSB_MSC_EVENT_MOUNT_START:
        ESP_LOGI(TAG, "USB mount START");
        break;
    case TINYUSB_MSC_EVENT_MOUNT_COMPLETE:
        ESP_LOGI(TAG, "USB mount COMPLETE");
        break;
    case TINYUSB_MSC_EVENT_MOUNT_FAILED:
    case TINYUSB_MSC_EVENT_FORMAT_REQUIRED:
    case TINYUSB_MSC_EVENT_FORMAT_FAILED:
        ESP_LOGE(TAG, "USB mount FAILED or format issue");
        break;
    default:
        break;
    }
}

/** 装 TinyUSB 驱动（只在 U 盘模式调用，描述符是 MSC-only）
 *  普通模式完全不装 USB 设备，日志走 UART0/CH340。 */
static esp_err_t usb_driver_install(void)
{
    if (s_usb_ready) return ESP_OK;

    ESP_LOGI(TAG, "[MSC] tinyusb_driver_install (descriptor: MSC only) ...");
    tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG();
    /* 不给描述符 esp_tinyusb 会按 Kconfig 拼默认的（可能带 CDC），必须自己给 */
    tusb_cfg.descriptor.device            = &s_dev_msc;
    tusb_cfg.descriptor.full_speed_config = s_cfg_msc;
    ESP_RETURN_ON_ERROR(tinyusb_driver_install(&tusb_cfg), TAG, "tinyusb driver install failed");

    s_usb_ready = true;
    ESP_LOGI(TAG, "[MSC] USB driver ready（MSC only）");
    return ESP_OK;
}

/** 装 MSC 驱动，关掉"插拔自动切挂载点"（挂载点由我们显式决定） */
static esp_err_t msc_driver_install_once(void)
{
    if (s_msc_driver_ready) return ESP_OK;

    tinyusb_msc_driver_config_t drv_cfg = {
        .user_flags = { .auto_mount_off = 1 },
        .callback = storage_mount_changed_cb,
        .callback_arg = NULL,
    };
    esp_err_t ret = tinyusb_msc_install_driver(&drv_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "[MSC] msc driver install failed (0x%x)", ret);
        return ret;
    }
    s_msc_driver_ready = true;
    ESP_LOGI(TAG, "[MSC] msc driver ready");
    return ESP_OK;
}

/** 卡识别，失败重试一次（卡没插好时第一次常失败） */
static esp_err_t card_init_with_retry(void)
{
    if (s_card != NULL) {
        return ESP_OK;
    }
    esp_err_t ret = ESP_FAIL;
    for (int attempt = 1; attempt <= 2; attempt++) {
        ret = sdcard_init_raw(&s_card);
        if (ret == ESP_OK) {
            return ESP_OK;
        }
        ESP_LOGW(TAG, "[MSC] SD card init failed (0x%x), attempt %d/2", ret, attempt);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    ESP_LOGE(TAG, "[MSC] SD card init failed (0x%x)：卡没插好 / 接触不良 / 卡坏了", ret);
    return ret;
}

/* ---------------------------------------------------------------- */

/** 普通模式：不装 USB，SD 卡挂到 /sdcard（电脑看不到任何设备） */
static esp_err_t app_mode_start(void)
{
    ESP_LOGI(TAG, "[MSC] 普通模式：不装 USB，PC 看不到任何设备，日志走 UART0/CH340");

    esp_err_t ret = sdcard_mount_fatfs(USB_MSC_MOUNT_POINT, &s_card);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "[MSC] FATFS 挂载失败 (0x%x)：卡没插好或文件系统损坏", ret);
        return ret;
    }

    s_started = true;
    ESP_LOGI(TAG, "[MSC] 就绪：/sdcard 可用，capacity=%luMB",
             (unsigned long)usb_msc_capacity_mb());
    return ESP_OK;
}

/** U 盘模式：MSC 直接挂到 USB 上，应用侧没有 /sdcard */
static esp_err_t pc_mode_start(void)
{
    ESP_LOGI(TAG, "[MSC] U 盘模式：SD 卡交给电脑，应用没有 /sdcard");

    pc_stage_save(1, ESP_OK);
    esp_err_t ret = card_init_with_retry();
    if (ret != ESP_OK) {
        pc_stage_save(1, ret);
        return ret;
    }

    pc_stage_save(2, ESP_OK);
    ret = usb_driver_install();
    if (ret != ESP_OK) {
        pc_stage_save(2, ret);
        return ret;
    }
    pc_stage_save(3, ESP_OK);
    ret = msc_driver_install_once();
    if (ret != ESP_OK) {
        pc_stage_save(3, ret);
        return ret;
    }

    tinyusb_msc_storage_config_t storage_cfg = {
        .mount_point = TINYUSB_MSC_STORAGE_MOUNT_USB,
        .medium.card = s_card,
        .fat_fs = {
            .base_path = USB_MSC_MOUNT_POINT,
            .config = {
                .format_if_mount_failed = false,
                .max_files = 5,
                .allocation_unit_size = 16 * 1024,
            },
        },
    };
    pc_stage_save(4, ESP_OK);
    ret = tinyusb_msc_new_storage_sdmmc(&storage_cfg, &s_storage);
    if (ret != ESP_OK) {
        s_storage = NULL;
        ESP_LOGE(TAG, "[MSC] 创建 MSC 存储失败 (0x%x)", ret);
        pc_stage_save(4, ret);
        return ret;
    }
    tinyusb_msc_set_storage_callback(storage_mount_changed_cb, NULL);

    s_started = true;
    pc_stage_save(0, ESP_OK);       /* 走到这里 = 成功，清掉现场 */
    ESP_LOGI(TAG, "[MSC] U 盘已挂到电脑，capacity=%luMB（长按 L 下退出）",
             (unsigned long)usb_msc_capacity_mb());
    return ESP_OK;
}

esp_err_t usb_msc_start(void)
{
    if (s_started) {
        return ESP_OK;
    }

    pc_stage_report_and_clear();

    if (usb_msc_pc_mode_requested()) {
        s_pc_mode = true;
        esp_err_t ret = pc_mode_start();
        if (ret == ESP_OK) {
            return ESP_OK;
        }
        /* U 盘模式起不来（卡没插好/卡坏）时必须回退，否则标志一直留在 NVS 里，
         * 每次开机都在这里失败，用户既进不了 U 盘也用不了字库——彻底卡死。 */
        ESP_LOGE(TAG, "U 盘模式启动失败 (0x%x)，本次回退普通模式并清除标志", ret);
        usb_msc_set_pc_mode(false);
        s_pc_mode = false;
    }

    return app_mode_start();
}

bool usb_msc_is_started(void)
{
    return s_started;
}

bool usb_msc_is_usb_visible(void)
{
    return s_started && s_pc_mode;
}

bool usb_msc_is_active(void)
{
    /* "应用能用 /sdcard"：普通模式挂上了卡才算 */
    return s_started && !s_pc_mode && s_card != NULL;
}

uint32_t usb_msc_capacity_mb(void)
{
    if (s_card == NULL) {
        return 0;
    }
    uint64_t bytes = (uint64_t)s_card->csd.capacity * s_card->csd.sector_size;
    return (uint32_t)(bytes / (1024 * 1024));
}
