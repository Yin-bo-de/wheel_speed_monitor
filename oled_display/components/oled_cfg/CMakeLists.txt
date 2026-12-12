# 配置子系统：纯 C 配置模型（可宿主机测）+ NVS 薄封装。
idf_component_register(
    SRCS "dev_cfg.c" "dev_cfg_store.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common nvs_flash app_cfg
)
