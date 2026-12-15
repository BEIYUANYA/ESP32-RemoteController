idf_component_register(
SRCS "ui.c"
    INCLUDE_DIRS "." ".."
    REQUIRES tft font adc pca9555 usb_msc usb_detect esp_timer at24c02 sd3078 calib buzzer nrf24 nrf_rc ble_link ble_remote ble_rc wifi mqtt_cfg mail_cfg logfile ahrs fwupdate bmi160 backlight ws2812 esp_netif uart_ctrl spi_flash esp_psram rtc_batt power_mgmt web_cfg
)