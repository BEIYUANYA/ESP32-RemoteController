idf_component_register(
    SRCS "web_cfg.c" "web_cfg_page.c"
    INCLUDE_DIRS "."
    REQUIRES esp_http_server esp_wifi esp_netif nvs_flash esp_event esp_timer
             wifi mqtt_cfg mail_cfg at24c02 power_mgmt ble_remote sd3078
             usb_msc buzzer esp_http_client tcp_transport ahrs
)
