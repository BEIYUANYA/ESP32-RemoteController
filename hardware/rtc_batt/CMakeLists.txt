idf_component_register(
    SRCS "rtc_batt.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES at24c02 sd3078 esp_timer log
)
