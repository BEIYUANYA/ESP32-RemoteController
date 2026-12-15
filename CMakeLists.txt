cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/gpio"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/adc"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/i2c"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/spi"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/sdcard"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/buzzer"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/at24c02"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/sd3078"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/rtc_batt"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/power_mgmt"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/calib"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/fwupdate"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/bmi160"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/ahrs"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/pca9555"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/tft"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/font"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/ui"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/nrf24"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/nrf_rc"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/backlight"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/ws2812"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/usb_msc"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/web_cfg"
"${CMAKE_CURRENT_SOURCE_DIR}/hardware/usb_detect"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/ble_link"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/ble_rc"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/ble_remote"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/wifi"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/mqtt_cfg"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/mail_cfg"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/logfile"
    "${CMAKE_CURRENT_SOURCE_DIR}/hardware/uart_ctrl"
)

project(ESP_yaokongqi)