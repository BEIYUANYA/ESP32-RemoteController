# i2c.h 公开 include 了 driver/i2c_master.h，并暴露 i2c_master_bus_handle_t，
# 因此 esp_driver_i2c 必须是公开依赖（REQUIRES），不能写成 PRIV_REQUIRES。
idf_component_register(
    SRCS "i2c.c"
    INCLUDE_DIRS "." ".."
    REQUIRES esp_driver_i2c
    PRIV_REQUIRES esp_common
)
