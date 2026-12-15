idf_component_register(
    SRCS "nrf24.c"
    INCLUDE_DIRS "." ".."
    REQUIRES spi
    PRIV_REQUIRES esp_driver_gpio esp_driver_spi esp_timer esp_rom
)