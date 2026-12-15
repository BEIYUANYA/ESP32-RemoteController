/**
 * @file main.c
 * @brief ESP32-S3 第二版遥控器应用入口（恢复完整 UI 固件）
 *
 * 初始化顺序（严格按依赖链）：
 *   1. 日志钩子 + NVS
 *   2. 总线层（gpio / adc / i2c / spi）
 *   3. EEPROM / 校准 / 蜂鸣器
 *   4. USB 模式二选一（普通模式挂 /sdcard；U 盘模式把卡交给电脑）
 *   5. 普通模式：字库、日志文件、WiFi
 *   6. I2C 设备（PCA9555 / BMI160 + 姿态任务）
 *   7. 显示链（TFT / 帧缓存 / 背光 / WS2812 / UI）
 *   8. nRF24 + 上电断电状态
 *
 * 姿态解算：IMU 100Hz 采样，Mahony 互补滤波四元数输出。
 * BMI160 地址自动探测 0x69 → 0x68。
 */
#include <stdio.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include "sdkconfig.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_psram.h"
#include "esp_heap_caps.h"
#include "esp_ota_ops.h"
#include "nvs_flash.h"

#include "gpio.h"
#include "adc.h"
#include "i2c.h"
#include "spi.h"
#include "at24c02.h"
#include "sd3078.h"
#include "rtc_batt.h"
#include "calib.h"
#include "power_mgmt.h"
#include "buzzer.h"
#include "usb_msc.h"
#include "usb_detect.h"
#include "font.h"
#include "logfile.h"
#include "wifi_link.h"
#include "mqtt_cfg.h"
#include "mail_cfg.h"
#include "web_cfg.h"
#include "pca9555.h"
#include "bmi160.h"
#include "ahrs.h"
#include "attitude_pub.h"
#include "tft.h"
#include "backlight.h"
#include "ws2812.h"
#include "ui.h"
#include "ble_rc.h"
#include "nrf24.h"
#include "firmware_version.h"
#include "uart_ctrl.h"

static const char *TAG     = "MAIN";
static const char *TAG_ATT = "ATTITUDE";

/* ---- IMU 参数 ----
 * BMI160 两个可能地址（硬件 SA0 脚决定）：
 *   SA0 = GND  → 0x69
 *   SA0 = 3V3  → 0x68
 * 初始化时按顺序试，先找到哪个用哪个。
 * 采样周期 10ms = 100Hz，Mahony 滤波合适频率。
 */
#define IMU_ADDR_PRIMARY        0x69
#define IMU_ADDR_ALT            0x68
#define IMU_SAMPLE_PERIOD_MS    10

/** 全局 BMI160 句柄，姿态解算任务用 */
static bmi160_handle_t s_imu = NULL;

/**
 * @brief 打印系统基本信息（芯片、Flash、堆）
 *
 * 只在开机打印一次，走 printf 到 UART0（CH340，复位不丢连接）。
 */
static void print_system_info(void)
{
    esp_chip_info_t chip_info;
    uint32_t flash_size;
    esp_chip_info(&chip_info);
    printf("\n====== ESP32-S3 Remote Controller Boot ======\n");
    printf("Firmware: V%s (built %s %s)\n", FW_VERSION, __DATE__, __TIME__);
    printf("Chip: %s | Cores: %d | F%02" PRIx32 " | Rev: v%d.%d\n",
           CONFIG_IDF_TARGET,
           chip_info.cores,
           (uint32_t)chip_info.features,
           chip_info.revision / 100,
           chip_info.revision % 100);
    if (esp_flash_get_size(NULL, &flash_size) == ESP_OK) {
        printf("Flash: %" PRIu32 "MB %s\n",
               flash_size / (uint32_t)(1024 * 1024),
               (chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "embedded" : "external");
    }
    if (esp_psram_is_initialized()) {
        printf("PSRAM: %" PRIu32 " bytes\n", (uint32_t)esp_psram_get_size());
    } else {
        printf("PSRAM: not initialized\n");
    }
    printf("Free heap: %" PRIu32 " bytes\n", esp_get_free_heap_size());
    printf("Reset reason: %d (%s)\n", (int)esp_reset_reason(),
           esp_reset_reason() == ESP_RST_POWERON   ? "power-on" :
           esp_reset_reason() == ESP_RST_SW        ? "software" :
           esp_reset_reason() == ESP_RST_PANIC     ? "panic"    :
           esp_reset_reason() == ESP_RST_INT_WDT   ? "int-wdt"  :
           esp_reset_reason() == ESP_RST_TASK_WDT  ? "task-wdt" :
           esp_reset_reason() == ESP_RST_WDT       ? "wdt"      :
           esp_reset_reason() == ESP_RST_BROWNOUT  ? "brownout" :
           esp_reset_reason() == ESP_RST_DEEPSLEEP ? "deepsleep":
           esp_reset_reason() == ESP_RST_USB       ? "usb"      :
                                                     "other");
    printf("====================================\n\n");
}

/**
 * @brief IMU 姿态解算任务（100Hz 循环）
 *
 * 流程：
 *   1. 初始化 Mahony AHRS
 *   2. 循环：读加速度(g) + 角速度(dps) → 更新 AHRS → 延时 10ms
 *
 * 注意：本任务运行期**不打印**任何姿态数据，避免 100Hz 刷屏。
 */
static void imu_attitude_task(void *arg)
{
    bmi160_handle_t imu = (bmi160_handle_t)arg;

    ahrs_t ahrs;
    if (ahrs_init(&ahrs) != ESP_OK) {
        ESP_LOGE(TAG_ATT, "姿态解算初始化失败，姿态任务退出");
        vTaskDelete(NULL);
        return;
    }

    float ax, ay, az;
    float gx, gy, gz;
    float temp_c = 0.0f;
    int64_t last_us = esp_timer_get_time();
    int64_t last_temp_us = 0;

    while (1) {
        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - last_us) * 1e-6f;
        last_us = now_us;

        bool ok = (bmi160_read_accel_g(imu, &ax, &ay, &az) == ESP_OK) &&
                  (bmi160_read_gyro_dps(imu, &gx, &gy, &gz) == ESP_OK);

        /* 界面上按「Yaw 归零」：请求只置标志，真正的四元数操作在本线程做，
         * 免得跨任务改 ahrs 状态把解算打断。 */
        if (attitude_take_yaw_reset()) {
            ahrs_reset_yaw(&ahrs);
            ESP_LOGI(TAG_ATT, "界面请求：航向角清零");
        }

        if (ok) {
            ahrs_sample_t sample = {
                .ax = ax, .ay = ay, .az = az,
                .gx = gx, .gy = gy, .gz = gz,
            };
            if (ahrs_update(&ahrs, &sample, dt) == ESP_OK) {
                /* 温度不用 100Hz 读：芯片内部测温更新本来就慢，
                 * 每 100 帧（1 秒）读一次，读失败就沿用上一次的值。 */
                if (now_us - last_temp_us > 1000000) {
                    last_temp_us = now_us;
                    float t;
                    if (bmi160_read_temperature(imu, &t) == ESP_OK) {
                        temp_c = t;
                    }
                }

                ahrs_euler_t e;
                if (ahrs_get_euler(&ahrs, &e) == ESP_OK) {
                    /* 本板 IMU 的贴装方向和 AHRS 约定差 90°（数据寄存器也和数据手册
                     * 相反），实测抬头/左右倾正好落在对方的轴上，所以这里对调一次；
                     * 俯仰再取反——抬头时屏幕上的 A 应该往上走。 */
                    attitude_snapshot_t snap = {
                        .pitch  = -e.roll,
                        .roll   = e.pitch,
                        .yaw    = e.yaw,
                        .temp_c = temp_c,
                        .valid  = true,
                    };
                    attitude_publish(&snap);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(IMU_SAMPLE_PERIOD_MS));
    }
}

/**
 * @brief 启动 IMU + 姿态解算任务
 *
 * BMI160 没接也不致命，只返回错误。
 */
static esp_err_t imu_attitude_start(void)
{
    i2c_master_bus_handle_t bus = i2c_get_bus();
    if (bus == NULL) {
        ESP_LOGE(TAG, "I2C 总线没起来，姿态模块无法启动");
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t addr_used = IMU_ADDR_PRIMARY;
    s_imu = bmi160_init(bus, IMU_ADDR_PRIMARY);
    if (s_imu == NULL) {
        addr_used = IMU_ADDR_ALT;
        s_imu = bmi160_init(bus, IMU_ADDR_ALT);
    }

    if (s_imu == NULL) {
        ESP_LOGE(TAG, "找不到 BMI160 传感器（0x%02X / 0x%02X 都没应答）",
                 IMU_ADDR_PRIMARY, IMU_ADDR_ALT);
        return ESP_ERR_NOT_FOUND;
    }

    if (xTaskCreate(imu_attitude_task, "imu_attitude", 4096, s_imu, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "姿态任务创建失败");
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "姿态任务已启动（地址=0x%02X，100Hz）", addr_used);
    return ESP_OK;
}

/** 初始化 NVS，处理首次烧录 / 版本变化 */
static void nvs_init_or_erase(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
}

/**
 * @brief HSV 转 RGB（h=0~359, s/v=0~255）
 *
 * 板载 WS2812 用彩虹循环：色相每拍推进，亮度和 TFT 背光一起缩放。
 */
static void hue_to_rgb(uint16_t h, uint8_t s, uint8_t v,
                       uint8_t *r, uint8_t *g, uint8_t *b)
{
    h %= 360;
    uint8_t region = (uint8_t)(h / 60);
    uint16_t rem = (uint16_t)((h - region * 60) * 255 / 60);
    uint8_t p = (uint8_t)((v * (255 - s)) / 255);
    uint8_t q = (uint8_t)((v * (255 - (s * (int)rem) / 255)) / 255);
    uint8_t t = (uint8_t)((v * (255 - (s * (255 - (int)rem)) / 255)) / 255);

    switch (region) {
    case 0:  *r = v; *g = t; *b = p; break;
    case 1:  *r = q; *g = v; *b = p; break;
    case 2:  *r = p; *g = v; *b = t; break;
    case 3:  *r = p; *g = q; *b = v; break;
    case 4:  *r = t; *g = p; *b = v; break;
    default: *r = v; *g = p; *b = q; break;
    }
}

/**
 * @brief 应用主入口
 */
void app_main(void)
{
    /* 0. 固定本地时区（RTC 里存的是北京时间，mktime/localtime 都按 CST-8） */
    setenv("TZ", "CST-8", 1);
    tzset();

    /* 1. 先装日志钩子：之后所有 ESP_LOG 都会同时进 SD 文件（建文件前先缓存在 RAM） */
    logfile_install();
    print_system_info();

    /* 2. NVS 必须在 USB 模式标志 / BLE / WiFi 之前 */
    nvs_init_or_erase();

    /* 3. 总线层 */
    ESP_ERROR_CHECK(gpio_init());
    ESP_ERROR_CHECK(adc_init());
    ESP_ERROR_CHECK(i2c_init());
    ESP_ERROR_CHECK(spi_init(SPI2_HOST));

    /* 4. EEPROM（顺便把开机次数 +1）、校准、蜂鸣器 */
    esp_err_t err = at24c02_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "AT24C02 初始化失败 (0x%x)，偏好设置将使用默认值", err);
    }
    uint32_t boot_count = at24c02_boot_count();
    ESP_LOGI(TAG, "开机次数：%" PRIu32, boot_count);

    /* 电源管理配置 + 续航档案（依赖 AT24C02） */
    power_mgmt_init();

    if (calib_init() != ESP_OK) {
        ESP_LOGW(TAG, "摇杆校准读取失败，使用默认值");
    }

    if (buzzer_init() != ESP_OK) {
        ESP_LOGW(TAG, "蜂鸣器初始化失败");
    }

    /* 4.5 SD3078 RTC：读时间 → 设置系统时钟 → 关闭内部充电（纽扣电池） */
    esp_err_t rtc_err = sd3078_init();
    if (rtc_err == ESP_OK) {
        sd3078_time_t rt;
        if (sd3078_read_time(&rt) == ESP_OK) {
            struct tm tm = {
                .tm_year = rt.year - 1900,
                .tm_mon  = rt.month - 1,
                .tm_mday = rt.day,
                .tm_hour = rt.hour,
                .tm_min  = rt.minute,
                .tm_sec  = rt.second,
                .tm_isdst = -1,
            };
            time_t t = mktime(&tm);
            if (t > 0) {
                struct timeval tv = { .tv_sec = t, .tv_usec = 0 };
                settimeofday(&tv, NULL);
                ESP_LOGI(TAG, "RTC 时间：%04d-%02d-%02d %02d:%02d:%02d",
                         rt.year, rt.month, rt.day, rt.hour, rt.minute, rt.second);
            }
        } else {
            ESP_LOGW(TAG, "RTC 时间无效（纽扣电池可能没电），等联网校时");
        }

        sd3078_measure_vbat_now();      /* 开机强制测一次，日志里能看到电池电压 */
        uint16_t vbat_mv = 0;
        if (sd3078_read_vbat_mv(&vbat_mv) == ESP_OK) {
            ESP_LOGI(TAG, "RTC 纽扣电池电压：%u mV", (unsigned)vbat_mv);
        }

        /* 充电开关由用户在「模块信息 > SD3078 > 充电」设置，默认关 */
        if (power_mgmt_rtc_charge_enabled()) {
            if (sd3078_enable_charge() == ESP_OK) {
                ESP_LOGI(TAG, "RTC 充电已开启（用户设置）");
            }
        } else {
            if (sd3078_disable_charge() == ESP_OK) {
                ESP_LOGI(TAG, "RTC 充电已关闭（纽扣电池模式，EN_Charge=0）");
            }
        }
    } else {
        ESP_LOGW(TAG, "SD3078 不可用 (0x%x)，时间只能靠联网", rtc_err);
    }

    /* RTC 纽扣电池长期档案：读 AT24C02 0x10，没有档案就用当前电压建一个 */
    rtc_batt_init();
    /* 5. USB 模式二选一：普通模式挂 /sdcard；U 盘模式把整张卡交给电脑 */
    err = usb_msc_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "USB/SD 启动失败 (0x%x)，继续启动界面", err);
    }
    bool usb_visible = usb_msc_is_usb_visible();

    /* 6. 普通模式才有的：字库、日志文件、WiFi；网页配置模式跳过 STA/MQTT/mail */
    bool webcfg = web_cfg_mode_requested();
    if (!usb_visible) {
        if (font_init() != ESP_OK) {
            ESP_LOGW(TAG, "字库加载失败，中文显示成 ?");
        }
        logfile_begin(boot_count);
        if (webcfg) {
            ESP_LOGI(TAG, "网页配置模式：跳过 WiFi STA / MQTT 连接 / mail");
            mqtt_cfg_init();    /* 只加载 SD 上的 broker 列表供网页显示/修改 */
            mail_cfg_load();    /* 网页配置页要读取/修改 mail.cfg */
        } else {
            err = wifi_link_boot();
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "WiFi 启动失败 (0x%x)", err);
            }
            mqtt_cfg_init();
            mail_cfg_load();
        }
    } else {
        ESP_LOGI(TAG, "U 盘模式：跳过字库 / 日志文件 / WiFi");
    }

    /* 7. I2C 设备 */
    if (imu_attitude_start() != ESP_OK) {
        ESP_LOGW(TAG, "姿态功能不可用（IMU 未接）");
    }

    /* PCA9555 只负责初始化；按键扫描由 ui_init() 内部的 key_task 完成 */
    if (pca9555_init() != ESP_OK) {
        ESP_LOGE(TAG, "PCA9555 初始化失败，按键不可用");
    }

    /* 8. 显示链 */
    ESP_ERROR_CHECK(tft_init());
    if (tft_fb_init() != ESP_OK) {
        ESP_LOGW(TAG, "帧缓存不可用，回退直写模式");
    }
    if (backlight_init() != ESP_OK) {
        ESP_LOGW(TAG, "背光 PWM 初始化失败");
    }

    if (ws2812_init(1) == ESP_OK) {
        /* 开机先亮蓝色，全部初始化完成后转绿色（简单状态指示）。
         * 注意 WS2812B 是 5V 供电、3.3V 数据，亮度不要拉满。 */
        ws2812_set_all(0, 0, 40);
        ws2812_refresh();
    } else {
        ESP_LOGW(TAG, "WS2812 初始化失败");
    }

    /* 9. UI 任务（按键 / 界面 / 开机音乐 / 固件升级提示都在里面） */
    ESP_ERROR_CHECK(ui_init());

    /* 9.5 UART0 控制协议 RX task（日志重定向 + 上位机控制帧解析） */
    if (uart_ctrl_init() != ESP_OK) {
        ESP_LOGW(TAG, "UART0 控制协议启动失败");
    }

    /* 9.1 网页配置模式：起 AP/STA + HTTP server（必须在 UI 后、UART0 日志就绪后） */
    if (webcfg) {
        web_cfg_pushme_load();
        err = web_cfg_start();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "网页配置模式启动失败 (0x%x)", err);
        }
        ui_webcfg_refresh();   /* STA SSID/IP 已确定，重画页面 */
    }

    /* 9.6 USB VBUS 检测（光耦方案，必须在 UART0 初始化之后才能输出日志） */
    usb_detect_init();

    /* 启动诊断：此时 UART 日志已经可用，能看到 EEPROM 里读回的设置 */
    ESP_LOGI(TAG, "电源设置：RTC充电=%d（0=关 1=开）",
             (int)power_mgmt_rtc_charge_enabled());

    /* 10. nRF24 在 UI 之后初始化，再把「开机全部外设断电」落下去 */
    err = nrf24_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nRF24 初始化失败 (0x%x)，2.4G 功能不可用", err);
    }
    ui_apply_power_state();

    /* 11. 新固件第一次跑起来就标记有效，避免回滚保护把好固件退回去 */
    err = esp_ota_mark_app_valid_cancel_rollback();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "OTA 标记有效失败 (0x%x)", err);
    }

    ESP_LOGI(TAG, "全部初始化完成");

    ws2812_set_all(0, 20, 0);
    ws2812_refresh();

    uint32_t hb = 0;
    bool rtc_synced = false;
    bool prev_ctrl_active = false;
    uint32_t flash_ticks = 0;
    bool flash_phase = false;

    /* ---- 呼吸绿灯 ----
     * 纯绿色（hue=120），一次完整呼吸（渐亮 + 渐灭 = 2 秒 / 40 拍）。
     * 呼吸亮度用三角函数做，过渡比线性更平滑——人眼对亮度感知是对数的。 */
    uint8_t  breath_tick  = 0;      /* 0..BREATH_PERIOD-1 循环 */
    #define BREATH_PERIOD   40     /* 每拍 50ms → 2 秒一次完整呼吸 */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(50));

        /* 蓝牙开关开着就一直可被搜到：广播断了这里兜底重拉 */
        ble_rc_ensure_adv();

        bool cur = uart_ctrl_is_active();
        if (cur != prev_ctrl_active) {
            prev_ctrl_active = cur;
            if (cur) {
                ESP_LOGI(TAG, "控制模式：RGB 黄色常亮 + 消息闪烁");
            } else {
                ESP_LOGI(TAG, "正常模式：RGB 呼吸绿灯（纯绿 × 2s 呼吸）");
            }
        }

        if (uart_ctrl_pop_msg_pulse()) {
            flash_ticks = 4;
            flash_phase = true;
        }

        /* 亮度跟随 TFT 背光：背光是 4~100%，RGB 满值 40 按比例缩放 */
        uint8_t bl = backlight_get_percent();
        if (bl < 4) bl = 4;
        if (bl > 100) bl = 100;
        uint8_t peak = (uint8_t)((40 * bl + 50) / 100);
        if (peak < 2) peak = 2;

        uint8_t lr, lg, lb;
        if (cur) {
            /* 上位机控制模式：黄色常亮，消息来了闪黑 */
            lr = peak; lg = peak; lb = 0;
        } else {
            /* 正常工作：呼吸绿灯（纯绿色） */
            float phase = (float)breath_tick
                        / (float)(BREATH_PERIOD - 1) * 3.14159265f;
            float ratio = sinf(phase);
            uint8_t v = (uint8_t)(peak * ratio + 0.5f);
            hue_to_rgb(120, 255, v, &lr, &lg, &lb);

            breath_tick++;
            if (breath_tick >= BREATH_PERIOD) {
                breath_tick = 0;
            }
        }

        if (flash_ticks > 0) {
            if (flash_phase) { lr = 0; lg = 0; lb = 0; }
            flash_phase = !flash_phase;
            flash_ticks--;
        }
        ws2812_set_all(lr, lg, lb);
        ws2812_refresh();

        hb++;
        if (hb % 100 != 0) continue;

        if (!rtc_synced && sd3078_present() && wifi_link_clock_ready()) {
            if (sd3078_set_system_time() == ESP_OK) {
                rtc_synced = true;
                ESP_LOGI(TAG, "已用网络时间校准 SD3078");
            }
        }

        ESP_LOGI(TAG, "alive #%" PRIu32 " | heap=%" PRIu32 " largest=%" PRIu32
                 " | sd=%d usb=%d | vbus_raw=%d",
                 hb / 100,
                 (uint32_t)esp_get_free_heap_size(),
                 (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT),
                 (int)usb_msc_is_active(),
                 (int)usb_visible,
                 usb_detect_raw());
    }
}