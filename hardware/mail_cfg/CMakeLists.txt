idf_component_register(
    SRCS "mail_cfg.c"
    INCLUDE_DIRS "."
    REQUIRES esp-tls mbedtls lwip esp_wifi esp_netif
)
