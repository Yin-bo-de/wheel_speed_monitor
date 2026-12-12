# 板级 I2C：OLED 与 QMC5883P 共用一条总线（IDF 依赖，不宿主机测）。
idf_component_register(
    SRCS "i2c_bus.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c esp_common log
)
