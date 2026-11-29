# SSD1306 128×64 OLED 硬件驱动（IDF 依赖，不宿主机测）。
idf_component_register(
    SRCS "ssd1306.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c esp_driver_gpio esp_common log i2c_bus
)
