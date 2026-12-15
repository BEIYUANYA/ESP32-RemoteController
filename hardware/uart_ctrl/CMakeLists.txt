idf_component_register(
    SRCS "uart_ctrl.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_uart esp_driver_gpio log tft at24c02 sd3078 esp_timer
)