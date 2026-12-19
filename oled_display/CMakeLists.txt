cmake_minimum_required(VERSION 3.16)

# OLED 显示子项目固件版本：新模块起步 0.1.0，之后每次代码变更 +0.0.1，
# 重大变更（新增模块/配置项）+0.1.0。
set(PROJECT_VER "0.6.1")

# 工程内 components/ 按子系统拆分（app_cfg/oled_cfg/oled_ui/ssd1306/i2c_bus/net_link/attitude），
# main 只留启动、HTTP、OTA 与远程日志；共享契约 telem_frame 与日志纯逻辑
# log_core 与车端一处维护（EXTRA_COMPONENT_DIRS 可直接指向单个组件目录）。
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/../shared_components"
    "${CMAKE_CURRENT_LIST_DIR}/../components/log_core"
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(oled_display)
