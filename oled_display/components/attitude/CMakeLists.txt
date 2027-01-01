# 姿态链路：MPU6050（默认）/ QMC5883P 驱动 + 纯 C 融合解算/校准 + 采样/上行任务。
idf_component_register(
    SRCS "qmc5883p.c" "attitude.c" "mpu6050.c" "imu_fusion.c" "attitude_link.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c esp_common log i2c_bus net_link app_cfg oled_cfg
)
