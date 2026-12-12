# 显示逻辑：车速换算 + 128×64 布局渲染（纯 C，可宿主机测）。
idf_component_register(
    SRCS "speed_calc.c" "ui_render.c"
    INCLUDE_DIRS "include"
    REQUIRES telem_frame
)
