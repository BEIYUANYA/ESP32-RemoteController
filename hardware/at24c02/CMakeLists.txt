idf_component_register(
    SRCS "at24c02.c"
    INCLUDE_DIRS "." ".."
    REQUIRES i2c
    PRIV_REQUIRES driver esp_timer
)