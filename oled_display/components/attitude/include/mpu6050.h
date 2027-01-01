/* mpu6050：MPU6050 六轴 IMU 驱动（IDF 依赖，不宿主机测）。
 *
 * 与 OLED、QMC5883P 共用 C3 的 I2C（SCL=GPIO6、SDA=GPIO7）。
 * 地址 0x68（AD0 低）或 0x69（AD0 高），初始化时自动探测。
 *
 * 量程选择：陀螺 ±500°/s（65.5 LSB/(°/s)），加速度 ±4g（8192 LSB/g），
 * DLPF 44Hz，采样率 200Hz（姿态任务 100Hz 读取，保证每拍都是新样本）。
 * 姿态融合在 imu_fusion.c（纯 C，可宿主机测）。
 *
 * 轴约定沿用 QMC 的安装方向：芯片 X 向右、Y 向前、Z 向上。 */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

#include "esp_err.h"

#define MPU6050_ADDR_LOW  0x68
#define MPU6050_ADDR_HIGH 0x69
#define MPU6050_GYRO_LSB_PER_DPS 65.5f  /* ±500°/s */
#define MPU6050_ACCEL_LSB_PER_G  8192.0f /* ±4g */

/* 幂等；失败可重复调用（内部会清理探测失败的设备）。 */
esp_err_t mpu6050_init(void);

/* 连续读失败后调用：释放 I2C 设备，下一次 init 重新探测地址。 */
void mpu6050_deinit(void);

/* 读一帧：角速度 °/s、加速度 g、芯片温度 °C。任一出参可为 NULL。 */
esp_err_t mpu6050_read(float gyro_dps[3], float accel_g[3], float *temp_c);

#endif /* MPU6050_H */
