/* imu_fusion 实现：见头文件注释。 */
#include "imu_fusion.h"

#include <math.h>
#include <string.h>

#define IMU_RAD2DEG (180.0f / 3.14159265358979323846f)
#define IMU_ACC_TAU_S 0.25f /* 加速度计修正时间常数，50ms 一拍约 0.83 预测权重 */
#define IMU_DEADZONE_DEG 0.3f
#define IMU_MAX_DT_S 0.2f

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static float wrap180(float a)
{
    while (a > 180.0f) {
        a -= 360.0f;
    }
    while (a < -180.0f) {
        a += 360.0f;
    }
    return a;
}

/* 重力在机体系的反向投影：+pitch = 前倾（低头） */
static float accel_pitch_deg(const float a[3])
{
    float horizontal = sqrtf(a[0] * a[0] + a[2] * a[2]);
    return atan2f(-a[1], horizontal) * IMU_RAD2DEG;
}

/* +roll = 右侧下沉；当前不参与舵机控制，仅留给页面/将来 3D 用 */
static float accel_roll_deg(const float a[3])
{
    float horizontal = sqrtf(a[1] * a[1] + a[2] * a[2]);
    return atan2f(a[0], horizontal) * IMU_RAD2DEG;
}

void imu_fusion_begin_calib(imu_fusion_t *f, uint32_t now_ms)
{
    if (f == NULL) {
        return;
    }
    f->calibrating = true;
    f->ready = false;
    f->have_last = false;
    f->calib_start_ms = now_ms;
    f->n = 0;
    f->yaw_deg = 0.0f;
    f->pitch_deg = 0.0f;
    f->roll_deg = 0.0f;
    f->pitch_offset_deg = 0.0f;
    memset(f->gyro_bias, 0, sizeof(f->gyro_bias));
    memset(f->gyro_sum, 0, sizeof(f->gyro_sum));
    memset(f->accel_sum, 0, sizeof(f->accel_sum));
}

void imu_fusion_init(imu_fusion_t *f, uint32_t now_ms, uint32_t calib_ms)
{
    if (f == NULL) {
        return;
    }
    memset(f, 0, sizeof(*f));
    f->calib_ms = (calib_ms == 0) ? IMU_FUSION_CALIB_DEFAULT_MS : calib_ms;
    imu_fusion_begin_calib(f, now_ms);
}

bool imu_fusion_update(imu_fusion_t *f, uint32_t now_ms,
                       const float gyro_dps[3], const float accel_g[3],
                       imu_fusion_out_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->t_ms = now_ms;
    if (f == NULL || gyro_dps == NULL || accel_g == NULL) {
        return false;
    }
    out->calib_total_ms = f->calib_ms;
    out->calibrating = f->calibrating;

    float an2 = accel_g[0] * accel_g[0] + accel_g[1] * accel_g[1] +
                accel_g[2] * accel_g[2];
    if (!isfinite(an2) || an2 < 0.01f) {
        return false; /* 加速度模长异常，本帧丢弃 */
    }

    if (f->calibrating) {
        for (int i = 0; i < 3; i++) {
            f->gyro_sum[i] += gyro_dps[i];
            f->accel_sum[i] += accel_g[i];
        }
        f->n++;
        uint32_t elapsed = now_ms - f->calib_start_ms;
        out->calib_elapsed_ms = elapsed > f->calib_ms ? f->calib_ms : elapsed;
        if (elapsed < f->calib_ms || f->n < IMU_FUSION_MIN_CALIB_SAMPLES) {
            return true; /* 采样中，valid=false，舵机保持中立 */
        }

        float a[3];
        for (int i = 0; i < 3; i++) {
            f->gyro_bias[i] = (float)(f->gyro_sum[i] / (double)f->n);
            a[i] = (float)(f->accel_sum[i] / (double)f->n);
        }
        float pitch_abs = accel_pitch_deg(a);
        f->pitch_deg = pitch_abs;
        f->pitch_offset_deg = pitch_abs;
        f->roll_deg = accel_roll_deg(a);
        f->yaw_deg = 0.0f;
        f->ready = true;
        f->calibrating = false;
        f->have_last = true;
        f->last_ms = now_ms;
        out->calibrating = false;
        out->calib_elapsed_ms = f->calib_ms;
    }

    if (!f->ready) {
        return true;
    }

    float dt = 0.0f;
    if (f->have_last) {
        uint32_t dms = now_ms - f->last_ms;
        if (dms > 0 && dms <= (uint32_t)(IMU_MAX_DT_S * 1000.0f)) {
            dt = (float)dms / 1000.0f;
        }
    }
    f->have_last = true;
    f->last_ms = now_ms;

    float gx = gyro_dps[0] - f->gyro_bias[0];
    float gy = gyro_dps[1] - f->gyro_bias[1];
    float gz = gyro_dps[2] - f->gyro_bias[2];

    float pitch_acc = accel_pitch_deg(accel_g);
    float roll_acc = accel_roll_deg(accel_g);

    if (dt > 0.0f) {
        /* 右转 = 绕 +Z 负方向，所以 gz 取负 */
        f->yaw_deg = wrap180(f->yaw_deg - gz * dt);

        float pitch_pred = f->pitch_deg - gx * dt;
        float roll_pred = f->roll_deg + gy * dt;
        float alpha = 1.0f - dt / (IMU_ACC_TAU_S + dt);
        f->pitch_deg = alpha * pitch_pred + (1.0f - alpha) * pitch_acc;
        f->roll_deg = alpha * roll_pred + (1.0f - alpha) * roll_acc;
    } else {
        /* 时间戳没推进（或间隔过大）：只做少量加速度修正，不积角度 */
        f->pitch_deg += 0.2f * (pitch_acc - f->pitch_deg);
        f->roll_deg += 0.2f * (roll_acc - f->roll_deg);
    }

    out->yaw_deg = wrap180(f->yaw_deg);
    out->pitch_deg = clampf(f->pitch_deg - f->pitch_offset_deg, -90.0f, 90.0f);
    out->roll_deg = f->roll_deg;
    if (fabsf(out->yaw_deg) < IMU_DEADZONE_DEG) {
        out->yaw_deg = 0.0f;
    }
    if (fabsf(out->pitch_deg) < IMU_DEADZONE_DEG) {
        out->pitch_deg = 0.0f;
    }
    memcpy(out->gyro_bias, f->gyro_bias, sizeof(out->gyro_bias));
    out->valid = true;
    out->samples = ++f->samples;
    return true;
}

void imu_fusion_set_heading(imu_fusion_t *f, float heading_deg, float weight)
{
    if (f == NULL || !f->ready) {
        return;
    }
    weight = clampf(weight, 0.0f, 1.0f);
    float err = wrap180(heading_deg - f->yaw_deg);
    f->yaw_deg = wrap180(f->yaw_deg + weight * err);
}
