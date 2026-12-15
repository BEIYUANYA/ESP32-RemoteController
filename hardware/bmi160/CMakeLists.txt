# bmi160.h 里 include 了 driver/i2c_master.h，并直接暴露 i2c_master_bus_handle_t，
# 所以 esp_driver_i2c 必须是**公开**依赖，否则依赖本组件的上层找不到该头文件。
# esp_common 只在本组件 .c 里用到（esp_check.h），放 PRIV_REQUIRES。
idf_component_register(
    SRCS "bmi160.c"
    INCLUDE_DIRS "." ".."
    REQUIRES i2c esp_driver_i2c
    PRIV_REQUIRES esp_common
)
