idf_component_register(
SRCS "main.c"
    PRIV_REQUIRES
        spi_flash
        esp_timer
        esp_psram
        gpio adc i2c spi sdcard
        buzzer at24c02 sd3078 calib bmi160 ahrs pca9555
        tft backlight ws2812 font ui nrf24 usb_msc usb_detect
        nvs_flash wifi logfile uart_ctrl rtc_batt power_mgmt mail_cfg web_cfg
        fwupdate app_update
)
