/* imu_fusion：MPU6050 陀螺 + 加速度互补滤波（纯 C，宿主机可测）。
 *
 * 输出约定与 QMC 路径一致：
 *   yaw_deg   + = 向右转（陀螺 Z 轴积分，相对开机/校准零点）
 *   pitch_deg + = 向前倾（加速度计重力参考 + 陀螺短时积分）
 *
 * 为什么这样分工：
 *   - 俯仰有重力做绝对参考，长时间不漂，手抖/车体振动也能压住；
 *   - 航向没有绝对参考，只能积分陀螺，时间长了会漂；靠开机 3 秒校准
 *     估计零偏 + 页面一键校准重新归零来兜底。
 *
 * QMC5883P 融合入口：imu_fusion_set_heading() 由 attitude_link 在磁力计
 * 在线且磁场无干扰时按小权重每拍调用，用来慢修 yaw 漂移；磁力计不在线
 * 就退化成纯陀螺积分，不影响主链。 */
#ifndef IMU_FUSION_H
#define IMU_FUSION_H

#include <stdbool.h>
#include <stdint.h>

#define IMU_FUSION_CALIB_DEFAULT_MS 3000
#define IMU_FUSION_MIN_CALIB_SAMPLES 10

typedef struct {
    uint32_t t_ms;
    bool valid;
    bool calibrating;
    float yaw_deg;
    float pitch_deg;
    float roll_deg;
    float gyro_bias[3];
    uint32_t calib_elapsed_ms;
    uint32_t calib_total_ms;
    uint32_t samples;
} imu_fusion_out_t;

typedef struct {
    float gyro_bias[3];
    float yaw_deg;
    float pitch_deg;        /* 内部绝对俯仰，未减零点 */
    float roll_deg;
    float pitch_offset_deg; /* 校准姿态的俯仰，输出时减掉 */
    bool ready;
    bool calibrating;
    bool have_last;
    uint32_t calib_start_ms;
    uint32_t calib_ms;
    uint32_t last_ms;
    double gyro_sum[3];
    double accel_sum[3];
    uint32_t n;
    uint32_t samples;
} imu_fusion_t;

void imu_fusion_init(imu_fusion_t *f, uint32_t now_ms, uint32_t calib_ms);
void imu_fusion_begin_calib(imu_fusion_t *f, uint32_t now_ms);

/* 喂一帧。gyro 单位 °/s，accel 单位 g。校准期间 valid=false。 */
bool imu_fusion_update(imu_fusion_t *f, uint32_t now_ms,
                       const float gyro_dps[3], const float accel_g[3],
                       imu_fusion_out_t *out);

/* 磁力计融合入口：用绝对航向按 weight(0..1) 修正 yaw。
 * 每拍权重小（app_cfg.h 的 APP_CFG_ATT_MAG_WEIGHT），只做慢修不抢陀螺。 */
void imu_fusion_set_heading(imu_fusion_t *f, float heading_deg, float weight);

#endif /* IMU_FUSION_H */
