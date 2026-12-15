idf_component_register(
    SRCS "nrf_rc.c"
    INCLUDE_DIRS "." ".."
    REQUIRES nrf24
    PRIV_REQUIRES esp_timer
)
