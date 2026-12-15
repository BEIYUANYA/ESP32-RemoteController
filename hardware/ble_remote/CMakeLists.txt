idf_component_register(
    SRCS
        "ble_remote.c"
        "bt_remote_cfg.c"
    INCLUDE_DIRS "."
    REQUIRES bt ble_link at24c02
)