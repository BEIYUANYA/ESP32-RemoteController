idf_component_register(
    SRCS "sd3078.c"
    INCLUDE_DIRS "." ".."
    REQUIRES i2c esp_common
)
