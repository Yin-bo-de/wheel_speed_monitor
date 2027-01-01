# 网络链路：WiFi STA/AP + WebSocket 遥测收发（IDF 依赖，不宿主机测）。
idf_component_register(
    SRCS "net_wifi.c" "feed_ws.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_wifi esp_netif esp_event esp_common log
             app_cfg oled_cfg telem_frame espressif__esp_websocket_client
)
