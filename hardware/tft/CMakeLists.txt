idf_component_register(
    SRCS "tft.c"
    INCLUDE_DIRS "." ".."
    REQUIRES spi
    PRIV_REQUIRES esp_driver_gpio esp_driver_spi
)