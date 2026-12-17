cmake_minimum_required(VERSION 3.16)

# 页面显示的固件版本，编进 esp_app_desc_t；发版时改这里。
set(PROJECT_VER "1.11.5")

# C3 与车端共享的遥测帧契约（IMU 上行帧也在这里），一处维护。
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/shared_components")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(wheel_speed_monitor)
