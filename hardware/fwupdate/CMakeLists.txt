idf_component_register(
    SRCS "fwupdate.c"
    INCLUDE_DIRS "."
    REQUIRES app_update esp_partition esp_app_format esp_timer
    PRIV_REQUIRES fatfs
)
