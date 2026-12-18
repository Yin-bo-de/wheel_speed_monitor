# bench_cam.c 是逐像素拷贝/缩放热点：全局 -Os 会把 4 字节拷贝变成每字 3 次
# 函数调用（memcpy×2 + __bswapsi2），只把这个文件提到 -O2。绝对路径写法
# 确保与 idf_component_register 展开后的路径一致（EXP-20261217-05，同 tracker）。
set(BENCH_CAM_SRCS "${CMAKE_CURRENT_LIST_DIR}/bench_cam.c")
idf_component_register(
    SRCS "wheel_bench_main.c" "config_params.c" "config_store.c"
         "bench_http_server.c" ${BENCH_CAM_SRCS} "bench_cam_stream.c"
         "bench_ota.c" "bench_log.c" "bench_track.c"
    INCLUDE_DIRS "."
    EMBED_FILES "www/index.html"
    REQUIRES nvs_flash esp_wifi esp_netif esp_event esp_http_server json heap
              app_update esp_partition littlefs esp_driver_gpio esp32-camera
              telemetry wheel_speed wheel_sensor strategy servo_act servo_drv
              rc_input rc_capture camera_drv cam_rate log_core telem_frame tracker
)
set_source_files_properties(${BENCH_CAM_SRCS} PROPERTIES COMPILE_OPTIONS "-O2")
