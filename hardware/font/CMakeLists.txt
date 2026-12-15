# 字库不再打进固件：.fnt 留在 SD 卡 /assets/fonts/ 下，font.c 开机时按需读取
# （只把块索引和正在用的 512B 索引块、单字字模读进 RAM）。
# 好处：不占 app 分区；缺点：卡不在 / 文件没拷全时中文显示为 '?'。
# 生成方式见 python_tools/生成字库.py，产物在 will_SD/assets/fonts/。
idf_component_register(
    SRCS "font.c"
    INCLUDE_DIRS "."
    REQUIRES tft fatfs vfs esp_timer
)
