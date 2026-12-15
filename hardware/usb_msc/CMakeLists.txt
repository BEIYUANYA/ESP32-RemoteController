idf_component_register(
    SRCS "usb_msc.c"
    INCLUDE_DIRS "." ".."
    REQUIRES esp_driver_sdmmc sdmmc fatfs vfs sdcard nvs_flash
    PRIV_REQUIRES
)
