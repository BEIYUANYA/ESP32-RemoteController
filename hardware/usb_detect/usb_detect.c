/**
 * @file usb_detect.c
 * @brief USB VBUS 5V 电源检测（ATM3063 光耦 + 双向可控硅）
 *
 * 硬件连接（第二版）：
 *   USB VBUS(5V) ──[限流]── ATM3063 Pin1(LED+)
 *   USB GND ──────────────── ATM3063 Pin2(LED-)
 *   3.3V ──[4.7kΩ 上拉]──┬── GPIO17
 *                        └── ATM3063 Pin4/Pin3 ── GND
 *
 *   插 USB → LED 亮 → 可控硅导通 → GPIO17 被拉低 (LOW)
 *   拔掉   → LED 灭 → 可控硅需复位才关断 → 上拉回 3.3V (HIGH)
 *
 *   ⚠️ 每次读之前必须先把 GPIO17 拉低几毫秒，让可控硅电流降到
 *      保持电流以下关断；否则它会一直锁存，表现为“拔了线还是插入”。
 */

#include "usb_detect.h"
#include "pins.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include <stdio.h>

static const char *TAG = "usb_detect";

static bool s_initialized = false;

void usb_detect_reset_thyristor(void)
{
    /* 拉低至少 1ms（这里给 5ms）让可控硅的电流低于保持电流 Ih 而关断。
     * 1ms 试过仍有偶发锁存，5ms 留足余量。 */
    gpio_set_direction(USB_VBUS_DETECT_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(USB_VBUS_DETECT_GPIO, 0);
    esp_rom_delay_us(5000);

    gpio_set_direction(USB_VBUS_DETECT_GPIO, GPIO_MODE_INPUT);
    esp_rom_delay_us(500);
}

void usb_detect_init(void)
{
    if (s_initialized) return;

    gpio_config_t io_in = {
        .pin_bit_mask = (1ULL << USB_VBUS_DETECT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_in));

    s_initialized = true;

    usb_detect_reset_thyristor();
    int level = usb_detect_raw();
    bool plugged = (level == 0);

    printf("\n[USB_DETECT] GPIO%d raw=%d, plugged=%s\n",
           USB_VBUS_DETECT_GPIO, level,
           plugged ? "YES (LOW=SCR on)" : "NO (HIGH=SCR off)");

    ESP_LOGI(TAG, "VBUS detect GPIO%d raw=%d, plugged=%s",
             USB_VBUS_DETECT_GPIO, level, plugged ? "YES" : "no");
}

int usb_detect_raw(void)
{
    return gpio_get_level(USB_VBUS_DETECT_GPIO);
}

void usb_detect_debug(void)
{
    /* 只读，不改上下拉：内部上拉只有 45k，会低于可控硅保持电流，
     * 一开就把光耦状态“饿”掉，读数不可信。 */
    ESP_LOGI(TAG, "VBUS debug GPIO%d raw=%d",
             USB_VBUS_DETECT_GPIO, usb_detect_raw());
}

bool usb_detect_is_plugged(void)
{
    if (!s_initialized) usb_detect_init();

    /* 先复位可控硅，再连续采样：全部为低才算插入（LOW=光耦导通）。 */
    usb_detect_reset_thyristor();

    for (int i = 0; i < 8; i++) {
        if (gpio_get_level(USB_VBUS_DETECT_GPIO) != 0) {
            return false;
        }
        esp_rom_delay_us(200);
    }
    return true;
}
