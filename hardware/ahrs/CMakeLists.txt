# 纯算法组件：不依赖任何硬件驱动，输入是一帧 IMU 数据（g / °/s），
# 任何 IMU 都能用，不光是 BMI160。
#
# esp_common 必须是**公开**依赖：ahrs.h 里 include 了 esp_err.h，
# 而 API 直接返回 esp_err_t。写成 PRIV_REQUIRES 会让上层找不到 esp_err.h。
# math.h / sqrtf / atan2f 由工具链 newlib 提供，libm 在最终链接时自动带上。
idf_component_register(
    SRCS "attitude_pub.c" "ahrs.c"
    INCLUDE_DIRS "."
    REQUIRES esp_common
)
