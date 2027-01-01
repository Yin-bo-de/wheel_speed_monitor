/* imu_fusion 实现：见头文件注释。 */
#include "imu_fusion.h"

#include <math.h>
#include <string.h>

#define IMU_RAD2DEG (180.0f / 3.14159265358979323846f)
#define IMU_ACC_TAU_S 0.25f /* 加速度计修正时间常数，10ms 一拍预测权重约 0.96 */
#define IMU_DEADZONE_DEG 0.3f
#define IMU_MAX_DT_S 0.2f

/* 停稳零偏慢跟踪：开机 3 秒标定挡不住温升/上电后的零偏变化，停着也会慢慢
 * 漂。陀螺低通残差小于阈值且加速度模长接近 1g 连续 400ms 后，用低通角速度
 * 反推零偏（时间常数 2.5s）。阈值只吸收慢残差（含上电时没拿稳导致标定偏了
 * 1-2dps 的情况），正常转身远大于它，不会被当成零偏吃掉。 */
#define IMU_STILL_GYRO_DPS 2.0f
#define IMU_STILL_ACC_TOL_G 0.06f
#define IMU_STILL_HOLD_MS 400u
#define IMU_BIAS_TAU_S 2.5f
#define IMU_GYRO_LP_TAU_S 0.2f
/* 加速度模长偏离校准基准超过此值认为有线性加速度/晃动，暂不拿它修
 * 俯仰/横滚，避免手部加速把错误重力方向灌进 yaw 投影。 */
#define IMU_ACC_TRUST_TOL_G 0.08f
/* 校准窗口内的运动门控：有人为转动/晃动就丢弃已采样本重新计时，
 * 避免把运动平均进零偏（手动校准时最容易踩）。 */
#define IMU_CALIB_MOTION_SAMPLES 10u
#define IMU_CALIB_MOTION_GYRO_DPS 1.5f
#define IMU_CALIB_MOTION_ACC_G 0.08f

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

/* +roll = 右侧下沉；之前符号与陀螺 Y 轴相反，两个修正项互相打架 */
static float accel_roll_deg(const float a[3])
{
    float horizontal = sqrtf(a[1] * a[1] + a[2] * a[2]);
    return atan2f(-a[0], horizontal) * IMU_RAD2DEG;
}

/* 由融合后的绝对俯仰/横滚算"世界竖直方向在本体系的投影"：
 *   pitch 前倾 p、横滚右侧下沉 r 时，up = [-sin r cos p, -sin p, cos r cos p]。
 * 水平时是 [0,0,1]，倾斜时用它点乘三轴角速度得到绕竖直轴的航向角速度，
 * 不会只积 gz 而少一个 cos(tilt)。不再直接用加速度低通：手部线性加速度
 * 会把 up 带偏，而陀螺 X/Y 零偏又很大，投影误差会把零偏漏进 yaw。 */
static void up_from_angles(float pitch_deg, float roll_deg, float u[3])
{
    const float d2r = 3.14159265358979323846f / 180.0f;
    float p = pitch_deg * d2r;
    float r = roll_deg * d2r;
    float cp = cosf(p);
    float sp = sinf(p);
    float cr = cosf(r);
    float sr = sinf(r);
    u[0] = -sr * cp;
    u[1] = -sp;
    u[2] = cr * cp;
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
    f->roll_offset_deg = 0.0f;
    memset(f->gyro_bias, 0, sizeof(f->gyro_bias));
    memset(f->gyro_sum, 0, sizeof(f->gyro_sum));
    memset(f->accel_sum, 0, sizeof(f->accel_sum));
    memset(f->gyro_lp, 0, sizeof(f->gyro_lp));
    f->acc_norm_lp = 1.0f;
    f->acc_norm_ref = 1.0f;
    f->up_lp[0] = 0.0f;
    f->up_lp[1] = 0.0f;
    f->up_lp[2] = 1.0f;
    f->still_ms = 0;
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
        /* 校准窗口内检测到明显转动/晃动：丢弃已采样本重新计时。手动校准
         * 时按手机/拿稳前最容易混进运动，把运动平均进零偏后停着也会一直漂。 */
        if (f->n >= IMU_CALIB_MOTION_SAMPLES) {
            float gmean[3];
            float amean[3];
            for (int i = 0; i < 3; i++) {
                gmean[i] = (float)(f->gyro_sum[i] / (double)f->n);
                amean[i] = (float)(f->accel_sum[i] / (double)f->n);
            }
            bool moving = false;
            for (int i = 0; i < 3; i++) {
                if (fabsf(gyro_dps[i] - gmean[i]) > IMU_CALIB_MOTION_GYRO_DPS ||
                    fabsf(accel_g[i] - amean[i]) > IMU_CALIB_MOTION_ACC_G) {
                    moving = true;
                }
            }
            if (moving) {
                memset(f->gyro_sum, 0, sizeof(f->gyro_sum));
                memset(f->accel_sum, 0, sizeof(f->accel_sum));
                f->n = 0;
                f->calib_start_ms = now_ms;
                out->calib_elapsed_ms = 0;
                return true;
            }
        }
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
        f->roll_offset_deg = f->roll_deg;
        f->yaw_deg = 0.0f;
        f->ready = true;
        f->calibrating = false;
        f->have_last = true;
        f->last_ms = now_ms;
        float acc_norm = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        f->acc_norm_ref = (acc_norm > 0.01f) ? acc_norm : 1.0f;
        f->acc_norm_lp = f->acc_norm_ref;
        up_from_angles(f->pitch_deg, f->roll_deg, f->up_lp);
        memcpy(f->gyro_lp, f->gyro_bias, sizeof(f->gyro_lp));
        f->still_ms = 0;
        out->calibrating = false;
        out->calib_elapsed_ms = f->calib_ms;
    }

    if (!f->ready) {
        return true;
    }

    float dt = 0.0f;
    if (f->have_last) {
        uint32_t dms = now_ms - f->last_ms;
        if (dms > 0) {
            /* 任务偶发被长操作拖住时仍用上限内的最新样本积分一段，别把
             * 这段转动整段丢掉（超过 200ms 的缺口无法还原，至少保住 0.2s） */
            uint32_t max_ms = (uint32_t)(IMU_MAX_DT_S * 1000.0f);
            if (dms > max_ms) {
                dms = max_ms;
            }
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
    float acc_norm = sqrtf(an2);
    bool acc_trust = fabsf(acc_norm - f->acc_norm_ref) < IMU_ACC_TRUST_TOL_G;

    if (dt > 0.0f) {
        float pitch_pred = f->pitch_deg - gx * dt;
        float roll_pred = f->roll_deg + gy * dt;
        if (acc_trust) {
            float alpha = 1.0f - dt / (IMU_ACC_TAU_S + dt);
            f->pitch_deg = alpha * pitch_pred + (1.0f - alpha) * pitch_acc;
            f->roll_deg = alpha * roll_pred + (1.0f - alpha) * roll_acc;
        } else {
            /* 手部线性加速度/晃动：只信陀螺短时积分，不用被污染的加速度 */
            f->pitch_deg = pitch_pred;
            f->roll_deg = roll_pred;
        }

        /* 用融合后的俯仰/横滚算重力方向，再把三轴角速度投到竖直轴上；
         * 右转 = 绕世界 +Z 负方向，取负积分 */
        up_from_angles(f->pitch_deg, f->roll_deg, f->up_lp);
        float yaw_rate = gx * f->up_lp[0] + gy * f->up_lp[1] +
                         gz * f->up_lp[2];
        f->yaw_deg = wrap180(f->yaw_deg - yaw_rate * dt);

        /* 停稳时慢跟踪零偏：未转动时低通残差就是零偏的缓慢变化 */
        float klp = dt / (IMU_GYRO_LP_TAU_S + dt);
        for (int i = 0; i < 3; i++) {
            f->gyro_lp[i] += klp * (gyro_dps[i] - f->gyro_lp[i]);
        }
        f->acc_norm_lp += klp * (acc_norm - f->acc_norm_lp);
        float max_res = 0.0f;
        for (int i = 0; i < 3; i++) {
            float r = fabsf(f->gyro_lp[i] - f->gyro_bias[i]);
            if (r > max_res) {
                max_res = r;
            }
        }
        bool still = max_res < IMU_STILL_GYRO_DPS &&
                     fabsf(f->acc_norm_lp - f->acc_norm_ref) < IMU_STILL_ACC_TOL_G;
        if (!still) {
            f->still_ms = 0;
        } else {
            uint32_t dms = (uint32_t)(dt * 1000.0f + 0.5f);
            if (f->still_ms < IMU_STILL_HOLD_MS + 1000u) {
                f->still_ms += dms;
            }
            if (f->still_ms >= IMU_STILL_HOLD_MS) {
                float kb = dt / (IMU_BIAS_TAU_S + dt);
                for (int i = 0; i < 3; i++) {
                    f->gyro_bias[i] += kb * (f->gyro_lp[i] - f->gyro_bias[i]);
                }
            }
        }
    } else {
        /* 时间戳没推进：只做少量加速度修正，不积角度 */
        if (acc_trust) {
            f->pitch_deg += 0.2f * (pitch_acc - f->pitch_deg);
            f->roll_deg += 0.2f * (roll_acc - f->roll_deg);
        }
    }

    out->yaw_deg = wrap180(f->yaw_deg);
    out->pitch_deg = clampf(f->pitch_deg - f->pitch_offset_deg, -90.0f, 90.0f);
    out->roll_deg = clampf(f->roll_deg - f->roll_offset_deg, -90.0f, 90.0f);
    if (fabsf(out->yaw_deg) < IMU_DEADZONE_DEG) {
        out->yaw_deg = 0.0f;
    }
    if (fabsf(out->pitch_deg) < IMU_DEADZONE_DEG) {
        out->pitch_deg = 0.0f;
    }
    if (fabsf(out->roll_deg) < IMU_DEADZONE_DEG) {
        out->roll_deg = 0.0f;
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
