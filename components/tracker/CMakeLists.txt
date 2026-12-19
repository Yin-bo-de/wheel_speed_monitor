# tracker 是逐像素纯算力热点：全局 -Os 为省 flash 牺牲了循环性能，只把本组件
# 提到 -O2（写法同 tests/native/CMakeLists.txt 的 set_source_files_properties）。
# 用绝对路径，确保与 idf_component_register 展开后的源文件路径一致。
set(TRACKER_SRCS
    "${CMAKE_CURRENT_LIST_DIR}/track_ref.c"
    "${CMAKE_CURRENT_LIST_DIR}/track_ncc.c"
    "${CMAKE_CURRENT_LIST_DIR}/track_detect.c"
    "${CMAKE_CURRENT_LIST_DIR}/track_ctl.c"
)
idf_component_register(
    SRCS ${TRACKER_SRCS}
    INCLUDE_DIRS "include"
    REQUIRES esp_common
)
set_source_files_properties(${TRACKER_SRCS} PROPERTIES COMPILE_OPTIONS "-O2")
