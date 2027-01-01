/* attitude_link：姿态采样任务 + 快照 + WS 上行（IDF 依赖）。
 *
 * 主源由 app_cfg.h 的 APP_CFG_ATT_SOURCE 决定（不再走 menuconfig）：
 *   - MPU6050（默认）：mpu6050（I2C）→ imu_fusion（100Hz 陀螺+加速度互补滤波）
 *   - QMC5883P：qmc5883p（I2C）→ attitude（磁场向量解算）
 *   - AUTO：先试 MPU6050，失败回退 QMC5883P
 *
 * MPU6050 为主源且 APP_CFG_ATT_MAG_FUSION=1 时，磁力计作为辅助源同时在线，
 * 用 imu_fusion_set_heading() 以小权重慢修 yaw（抗漂移）；只在停稳且磁场
 * 正常、偏差合理时修正，转动中不拖 yaw；磁场被干扰或模块不在线时自动跳过，
 * 不影响陀螺主链。
 *
 * 采样积分（100Hz）与 WS 上行（25Hz，独立任务）分离，网络阻塞不会卡住积分。
 *
 * 开机先做 3 秒校准：期间快照 calibrating=true，上行帧 valid=false，
 * 车端据此把舵机放中立位。页面「一键校准」走同一个状态机。 */
#ifndef ATTITUDE_LINK_H
#define ATTITUDE_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define ATTITUDE_LINK_CALIB_MS 3000
#define ATTITUDE_LINK_PERIOD_MS 10 /* 采样/积分周期：100Hz，与 MPU6050 输出率一致 */

typedef enum {
    ATTITUDE_SOURCE_NONE = 0,
    ATTITUDE_SOURCE_MPU6050,
    ATTITUDE_SOURCE_QMC5883P,
} attitude_source_t;

typedef struct {
    attitude_source_t source;
    bool sensor_ok;       /* 传感器已初始化且近期能读到数据 */
    bool valid;           /* 姿态角可用 */
    bool calibrating;     /* 正在采集参考/零偏 */
    uint32_t calib_elapsed_ms;
    uint32_t calib_total_ms;
    float yaw_deg;        /* + 右转 */
    float pitch_deg;      /* + 前倾 */
    float roll_deg;       /* MPU6050 才有，当前不参与控制 */
    float accel_g[3];     /* MPU6050：加速度 */
    float gyro_dps[3];    /* MPU6050：角速度 */
    float gyro_bias[3];   /* MPU6050：校准得到的零偏 */
    float temp_c;         /* MPU6050：芯片温度 */
    bool mag_fusion;      /* MPU 主源时磁力计在线（校准后停稳时参与 yaw 慢修） */
    float mag[3];         /* QMC5883P：低通后的磁场，mG（融合时也填） */
    float mag_norm;       /* QMC5883P：磁场强度，mG */
    float ref[3];         /* QMC5883P：单位参考向量 */
    uint32_t samples;     /* 解算成功帧数 */
    uint32_t age_ms;      /* 距最近一次有效读数；0 = 从未读到 */
} attitude_snapshot_t;

/* 启动采样任务（内部创建锁与任务）。 */
esp_err_t attitude_link_start(void);

/* 页面读取最新快照。 */
void attitude_link_snapshot(attitude_snapshot_t *out);

/* 请求重新校准：下一拍开始 3 秒采集，期间车端舵机立即回中。 */
void attitude_link_request_calib(void);

/* 上行 IMU 帧的 yaw/pitch 方向反转开关（只影响发给 S3 的角度，
 * 快照与页面显示保持原始姿态）。 */
void attitude_link_set_invert(bool invert_yaw, bool invert_pitch);
void attitude_link_get_invert(bool *invert_yaw, bool *invert_pitch);

#endif /* ATTITUDE_LINK_H */
