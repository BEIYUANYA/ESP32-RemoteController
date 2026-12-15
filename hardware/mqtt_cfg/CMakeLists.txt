idf_component_register(
    SRCS "mqtt_cfg.c"
    INCLUDE_DIRS "."
    REQUIRES mqtt esp_wifi esp_netif nvs_flash esp_event
)