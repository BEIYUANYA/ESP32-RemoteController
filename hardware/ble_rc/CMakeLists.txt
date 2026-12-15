idf_component_register(
    SRCS "ble_rc.c"
    INCLUDE_DIRS "."
    REQUIRES bt ble_link uart_ctrl esp_driver_uart
)