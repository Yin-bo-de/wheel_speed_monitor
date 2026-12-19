# 应用层：启动、HTTP 配置/姿态 API、OTA 页面、远程日志与页面资源。
# 可复用的驱动/协议/逻辑都放在 components/，与车端 main 的组织方式一致。
idf_component_register(
    SRCS "oled_main.c" "http_portal.c" "ota_portal.c" "bench_log.c"
    INCLUDE_DIRS "."
    EMBED_FILES "www/index.html"
    REQUIRES nvs_flash esp_wifi esp_http_server json vfs
              app_update esp_partition littlefs
              oled_cfg oled_ui ssd1306 net_link attitude log_core
)
