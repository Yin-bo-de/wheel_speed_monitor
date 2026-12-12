idf_component_register(
    SRCS "track_ref.c" "track_detect.c" "track_ctl.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_common
)
