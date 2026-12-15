idf_component_register(
    SRCS "wifi_link.c"
    INCLUDE_DIRS "."
    REQUIRES esp_wifi nvs_flash esp_event esp_netif esp_timer at24c02 lwip
             esp_http_client json
)
