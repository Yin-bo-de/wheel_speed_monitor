/* attitude 实现：见头文件注释。 */
#include "attitude.h"

#include <math.h>
#include <string.h>

#define ATT_PI 3.14159265358979323846f
#define ATT_DEG (180.0f / ATT_PI)
#define ATT_LP_ALPHA 0.35f       /* 50ms 一帧，时间常数约 110ms */
#define ATT_ANGLE_ALPHA 0.40f    /* 角度再做一层平滑，抑制解算抖动 */
#define ATT_DEADZONE_DEG 0.3f
#define ATT_MAX_ITER 12
#define ATT_EPS 1e-4f
#define ATT_MIN_NORM2 1e-6f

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

static bool normalize(float v[ATTITUDE_AXIS_COUNT])
{
    float n2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if (!isfinite(n2) || n2 < ATT_MIN_NORM2) {
        return false;
    }
    float inv = 1.0f / sqrtf(n2);
    v[0] *= inv;
    v[1] *= inv;
    v[2] *= inv;
    return true;
}

/* R_x(p) · R_z(y) · m */
static void rotate_forward(const float m[ATTITUDE_AXIS_COUNT], float y, float p,
                           float out[ATTITUDE_AXIS_COUNT])
{
    float cy = cosf(y);
    float sy = sinf(y);
    float x1 = cy * m[0] - sy * m[1];
    float y1 = sy * m[0] + cy * m[1];
    float z1 = m[2];
    float cp = cosf(p);
    float sp = sinf(p);
    out[0] = x1;
    out[1] = cp * y1 - sp * z1;
    out[2] = sp * y1 + cp * z1;
}

static float residual(const float m[ATTITUDE_AXIS_COUNT],
                      const float m0[ATTITUDE_AXIS_COUNT], float y, float p,
                      float f[ATTITUDE_AXIS_COUNT])
{
    float r[ATTITUDE_AXIS_COUNT];
    rotate_forward(m, y, p, r);
    float e = 0.0f;
    for (int i = 0; i < ATTITUDE_AXIS_COUNT; i++) {
        f[i] = r[i] - m0[i];
        e += f[i] * f[i];
    }
    return e;
}

/* 解 R_x(p) R_z(y) m = m0，返回弧度（yaw 绕 Z，pitch 绕 X）。
 *
 * 单个磁场向量本身存在镜像解：把机身俯仰 -74° 左右再转另一个 yaw，也能转到
 * 同一方向。从 0 起算在 ±150° 以外会跳进镜像解（同时原代码 y 被钳在
 * ±2rad≈±114.6°，大角度根本到不了）。用上一帧的角度作初值，连续旋转就能
 * 沿正确分支跟过整个 ±180°；解算结果再折回 (-π, π]。 */
static void solve_angles(const float m0_in[ATTITUDE_AXIS_COUNT],
                         const float m_in[ATTITUDE_AXIS_COUNT],
                         float y_hint_rad, float p_hint_rad,
                         float *yaw_rad, float *pitch_rad)
{
    float m0[ATTITUDE_AXIS_COUNT];
    float m[ATTITUDE_AXIS_COUNT];
    memcpy(m0, m0_in, sizeof(m0));
    memcpy(m, m_in, sizeof(m));
    if (!normalize(m0) || !normalize(m)) {
        *yaw_rad = 0.0f;
        *pitch_rad = 0.0f;
        return;
    }

    float y = y_hint_rad;
    float p = clampf(p_hint_rad, -1.6f, 1.6f);
    float f[ATTITUDE_AXIS_COUNT];
    for (int iter = 0; iter < ATT_MAX_ITER; iter++) {
        float err = residual(m, m0, y, p, f);
        if (err < 1e-10f) {
            break;
        }

        /* 数值雅可比：3×2 */
        float fy[ATTITUDE_AXIS_COUNT];
        float fp[ATTITUDE_AXIS_COUNT];
        residual(m, m0, y + ATT_EPS, p, fy);
        residual(m, m0, y, p + ATT_EPS, fp);
        for (int i = 0; i < ATTITUDE_AXIS_COUNT; i++) {
            fy[i] = (fy[i] - f[i]) / ATT_EPS;
            fp[i] = (fp[i] - f[i]) / ATT_EPS;
        }

        float a11 = 0.0f, a12 = 0.0f, a22 = 0.0f;
        float b1 = 0.0f, b2 = 0.0f;
        for (int i = 0; i < ATTITUDE_AXIS_COUNT; i++) {
            a11 += fy[i] * fy[i];
            a12 += fy[i] * fp[i];
            a22 += fp[i] * fp[i];
            b1 -= fy[i] * f[i];
            b2 -= fp[i] * f[i];
        }
        float det = a11 * a22 - a12 * a12;
        if (fabsf(det) < 1e-12f) {
            break; /* 退化：磁场轴与旋转轴重合，解不出来就保持当前值 */
        }
        float dy = (b1 * a22 - b2 * a12) / det;
        float dp = (a11 * b2 - a12 * b1) / det;
        /* 限步长：初始点离真值远时防止一步跳到镜像解 */
        y += clampf(dy, -0.5f, 0.5f);
        p += clampf(dp, -0.5f, 0.5f);
        p = clampf(p, -1.6f, 1.6f);
        if (fabsf(dy) + fabsf(dp) < 1e-5f) {
            break;
        }
    }
    /* 不在迭代中夹 y：跨 ±180° 时解会越过 ±π，最后统一折回 */
    while (y > ATT_PI) {
        y -= 2.0f * ATT_PI;
    }
    while (y < -ATT_PI) {
        y += 2.0f * ATT_PI;
    }
    *yaw_rad = y;
    *pitch_rad = p;
}

/* 用已知俯仰/横滚把参考磁场转到"当前机身系若 yaw=0"的预测方向，再取
 * 预测方向与实测方向的水平夹角作为 yaw。模型与单测一致：
 *   m = R_z(yaw) · R_x(pitch) · R_y(-roll) · m0
 * 这样只需 MPU 提供相对校准姿态的 pitch/roll，磁场不再解俯仰，倾斜时也
 * 不会跳镜像分支。 */
float attitude_mag_yaw_deg(const float ref[ATTITUDE_AXIS_COUNT],
                           const float mag[ATTITUDE_AXIS_COUNT],
                           float pitch_deg, float roll_deg)
{
    if (ref == NULL || mag == NULL) {
        return 0.0f;
    }
    float m0[ATTITUDE_AXIS_COUNT];
    float m[ATTITUDE_AXIS_COUNT];
    memcpy(m0, ref, sizeof(m0));
    memcpy(m, mag, sizeof(m));
    if (!normalize(m0) || !normalize(m)) {
        return 0.0f;
    }

    float p = pitch_deg * (ATT_PI / 180.0f);
    float r = roll_deg * (ATT_PI / 180.0f);
    float cr = cosf(r);
    float sr = sinf(r);
    float cp = cosf(p);
    float sp = sinf(p);

    /* v = R_x(pitch) · R_y(-roll) · m0 */
    float x1 = cr * m0[0] - sr * m0[2];
    float y1 = m0[1];
    float z1 = sr * m0[0] + cr * m0[2];
    float vx = x1;
    float vy = cp * y1 - sp * z1;

    float cross = vx * m[1] - vy * m[0];
    float dot = vx * m[0] + vy * m[1];
    if (fabsf(cross) + fabsf(dot) < ATT_MIN_NORM2) {
        return 0.0f;
    }
    return atan2f(cross, dot) * ATT_DEG;
}

void attitude_begin_calib(attitude_t *a, uint32_t now_ms)
{
    if (a == NULL) {
        return;
    }
    a->calibrating = true;
    a->ready = false;
    a->have_angle = false;
    a->calib_start_ms = now_ms;
    a->n = 0;
    a->yaw_deg = 0.0f;
    a->pitch_deg = 0.0f;
    memset(a->sum, 0, sizeof(a->sum));
    a->lp_init = false; /* 重新从当前姿态建滤波基线 */
}

void attitude_init(attitude_t *a, uint32_t now_ms, uint32_t calib_ms)
{
    if (a == NULL) {
        return;
    }
    memset(a, 0, sizeof(*a));
    a->calib_ms = (calib_ms == 0) ? ATTITUDE_CALIB_DEFAULT_MS : calib_ms;
    a->ref[2] = 1.0f;
    attitude_begin_calib(a, now_ms);
}

bool attitude_update(attitude_t *a, uint32_t now_ms,
                     const float mag[ATTITUDE_AXIS_COUNT], attitude_out_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->t_ms = now_ms;
    if (a == NULL || mag == NULL) {
        return false;
    }
    out->calib_total_ms = a->calib_ms;
    out->calibrating = a->calibrating;

    float n2 = mag[0] * mag[0] + mag[1] * mag[1] + mag[2] * mag[2];
    if (!isfinite(n2) || n2 < ATT_MIN_NORM2) {
        return false;
    }

    /* 低通：磁力计噪声不小，直接解算会让舵机抖 */
    if (!a->lp_init) {
        memcpy(a->lp, mag, sizeof(a->lp));
        a->lp_init = true;
    } else {
        for (int i = 0; i < ATTITUDE_AXIS_COUNT; i++) {
            a->lp[i] += ATT_LP_ALPHA * (mag[i] - a->lp[i]);
        }
    }
    out->mag_norm = sqrtf(a->lp[0] * a->lp[0] + a->lp[1] * a->lp[1] +
                          a->lp[2] * a->lp[2]);
    memcpy(out->mag, a->lp, sizeof(out->mag));

    if (a->calibrating) {
        /* 参考取原始样本平均：低通有启动偏差，平均窗口越长越准 */
        for (int i = 0; i < ATTITUDE_AXIS_COUNT; i++) {
            a->sum[i] += mag[i];
        }
        a->n++;
        uint32_t elapsed = now_ms - a->calib_start_ms;
        out->calib_elapsed_ms = elapsed > a->calib_ms ? a->calib_ms : elapsed;

        if (elapsed < a->calib_ms || a->n < ATTITUDE_MIN_CALIB_SAMPLES) {
            return true; /* 采样中，valid=false，车端保持中立位 */
        }

        float ref[ATTITUDE_AXIS_COUNT];
        for (int i = 0; i < ATTITUDE_AXIS_COUNT; i++) {
            ref[i] = a->sum[i] / (float)a->n;
        }
        if (!normalize(ref)) {
            /* 采样期间数据退化：重新开一段窗口，别拿坏参考跑 */
            attitude_begin_calib(a, now_ms);
            out->calibrating = true;
            return false;
        }
        memcpy(a->ref, ref, sizeof(a->ref));
        a->calibrating = false;
        a->ready = true;
        a->have_angle = false; /* 新参考下从零开始平滑 */
        out->calibrating = false;
        out->calib_elapsed_ms = a->calib_ms;
    }

    if (!a->ready) {
        return true;
    }

    float m[ATTITUDE_AXIS_COUNT];
    memcpy(m, a->lp, sizeof(m));
    float y_hint = 0.0f;
    float p_hint = 0.0f;
    if (a->have_angle) {
        y_hint = -a->yaw_deg * (ATT_PI / 180.0f);
        p_hint = -a->pitch_deg * (ATT_PI / 180.0f);
    }
    float yaw_rad, pitch_rad;
    solve_angles(a->ref, m, y_hint, p_hint, &yaw_rad, &pitch_rad);

    /* 解出的 y 是绕 +Z 的右旋角，+ 为左转；p 绕 +X，+ 为抬头。
     * 换成页面/车端的约定：+ 右转、+ 前倾。 */
    float yaw = wrap180(-yaw_rad * ATT_DEG);
    float pitch = -pitch_rad * ATT_DEG;
    pitch = clampf(pitch, -90.0f, 90.0f);

    if (a->have_angle) {
        /* 跨 ±180° 时按最短路径平滑，否则会绕远路转一整圈 */
        a->yaw_deg = wrap180(a->yaw_deg +
                             ATT_ANGLE_ALPHA * wrap180(yaw - a->yaw_deg));
        a->pitch_deg += ATT_ANGLE_ALPHA * (pitch - a->pitch_deg);
    } else {
        a->yaw_deg = yaw;
        a->pitch_deg = pitch;
        a->have_angle = true;
    }

    out->yaw_deg = fabsf(a->yaw_deg) < ATT_DEADZONE_DEG ? 0.0f : a->yaw_deg;
    out->pitch_deg = fabsf(a->pitch_deg) < ATT_DEADZONE_DEG ? 0.0f : a->pitch_deg;
    out->valid = true;
    out->samples = ++a->samples;
    memcpy(out->ref, a->ref, sizeof(out->ref));
    return true;
}
