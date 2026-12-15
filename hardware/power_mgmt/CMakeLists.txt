idf_component_register(
    SRCS "power_mgmt.c"
    INCLUDE_DIRS "."
    REQUIRES at24c02 esp_timer
)
