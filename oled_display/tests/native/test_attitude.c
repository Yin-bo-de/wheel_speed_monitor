/* attitude 单测：用已知旋转生成磁场向量，验证解算与校准状态机。
 *
 * 生成公式（与 attitude.c 的模型互逆）：
 *   m = R_z(yaw_right) · R_x(pitch_fwd) · m0
 * 其中 +yaw 右转、+pitch 前倾，正是页面/车端的输出约定。 */
#include <math.h>
#include <string.h>

#include "attitude.h"
#include "unity.h"
#include "unity_runner.h"

#define PI_F 3.14159265358979323846f

void setUp(void) {}
void tearDown(void) {}

/* 固定一个非轴向的参考磁场：三轴都有分量，两个旋转都可观测 */
static const float M0[3] = {3200.0f, 1800.0f, -2400.0f};

static void rotated_mag(float yaw_right, float pitch_fwd, float out[3])
{
    float yr = yaw_right * PI_F / 180.0f;
    float pr = pitch_fwd * PI_F / 180.0f;
    /* 先 R_x(pitch_fwd) */
    float x1 = M0[0];
    float y1 = cosf(pr) * M0[1] - sinf(pr) * M0[2];
    float z1 = sinf(pr) * M0[1] + cosf(pr) * M0[2];
    /* 再 R_z(yaw_right) */
    out[0] = cosf(yr) * x1 - sinf(yr) * y1;
    out[1] = sinf(yr) * x1 + cosf(yr) * y1;
    out[2] = z1;
}

/* 喂满 3 秒校准，再喂若干帧让滤波/角度平滑收敛 */
static void calibrate(attitude_t *a, uint32_t *t)
{
    attitude_out_t out;
    for (int i = 0; i <= 60; i++) {
        attitude_update(a, *t, M0, &out);
        *t += 50;
    }
    TEST_ASSERT_TRUE(out.valid);
}

static void settle(attitude_t *a, uint32_t *t, const float mag[3],
                   attitude_out_t *out)
{
    for (int i = 0; i < 80; i++) {
        attitude_update(a, *t, mag, out);
        *t += 50;
    }
}

static void test_calibration_zeroes_attitude(void)
{
    attitude_t a;
    uint32_t t = 0;
    attitude_init(&a, t, 3000);
    attitude_out_t out;

    /* 校准期间不能输出有效角 */
    attitude_update(&a, t, M0, &out);
    TEST_ASSERT_TRUE(out.calibrating);
    TEST_ASSERT_FALSE(out.valid);

    calibrate(&a, &t);
    settle(&a, &t, M0, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, out.pitch_deg);
    TEST_ASSERT_TRUE(out.samples > 60);
}

static void test_yaw_right(void)
{
    attitude_t a;
    uint32_t t = 0;
    attitude_init(&a, t, 3000);
    calibrate(&a, &t);

    float m[3];
    rotated_mag(35.0f, 0.0f, m);
    attitude_out_t out;
    settle(&a, &t, m, &out);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 35.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, out.pitch_deg);
}

static void test_pitch_forward(void)
{
    attitude_t a;
    uint32_t t = 0;
    attitude_init(&a, t, 3000);
    calibrate(&a, &t);

    float m[3];
    rotated_mag(0.0f, 20.0f, m);
    attitude_out_t out;
    settle(&a, &t, m, &out);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 20.0f, out.pitch_deg);
}

static void test_combined_rotation(void)
{
    attitude_t a;
    uint32_t t = 0;
    attitude_init(&a, t, 3000);
    calibrate(&a, &t);

    float m[3];
    rotated_mag(30.0f, -15.0f, m);
    attitude_out_t out;
    settle(&a, &t, m, &out);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 30.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, -15.0f, out.pitch_deg);
}

static void test_invalid_mag(void)
{
    attitude_t a;
    uint32_t t = 0;
    attitude_init(&a, t, 3000);
    attitude_out_t out;
    float zero[3] = {0.0f, 0.0f, 0.0f};
    TEST_ASSERT_FALSE(attitude_update(&a, t, zero, &out));
    TEST_ASSERT_FALSE(out.valid);
    TEST_ASSERT_FALSE(attitude_update(&a, t, NULL, &out));
    TEST_ASSERT_FALSE(out.valid);
}

static void test_recalibrate_at_angle(void)
{
    attitude_t a;
    uint32_t t = 0;
    attitude_init(&a, t, 3000);
    calibrate(&a, &t);

    /* 在偏转姿态下重新校准：新参考即位，角度应回零 */
    float m[3];
    rotated_mag(25.0f, 10.0f, m);
    attitude_begin_calib(&a, t);
    attitude_out_t out;
    for (int i = 0; i <= 60; i++) {
        attitude_update(&a, t, m, &out);
        t += 50;
    }
    TEST_ASSERT_FALSE(out.calibrating);
    settle(&a, &t, m, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, out.pitch_deg);
}

static float wrap180f(float a)
{
    while (a > 180.0f) {
        a -= 360.0f;
    }
    while (a < -180.0f) {
        a += 360.0f;
    }
    return a;
}

/* 连续转一整圈：经过 114°、150° 和 ±180° 都不能跳镜像解 */
static void test_yaw_full_turn_tracking(void)
{
    attitude_t a;
    uint32_t t = 0;
    attitude_init(&a, t, 3000);
    calibrate(&a, &t);

    attitude_out_t out;
    float m[3];
    float max_err = 0.0f;
    float max_pitch = 0.0f;
    /* 50ms 一帧、每帧右转 3°（60°/s），120 帧转满 360° */
    for (int i = 1; i <= 120; i++) {
        float true_yaw = wrap180f(3.0f * (float)i);
        rotated_mag(true_yaw, 0.0f, m);
        attitude_update(&a, t, m, &out);
        t += 50;
        /* 磁力计低通 + 角度平滑在 60°/s 下约 10° 稳态滞后，属既有滤波设计 */
        float err = fabsf(wrap180f(out.yaw_deg - true_yaw));
        if (err > max_err) {
            max_err = err;
        }
        if (fabsf(out.pitch_deg) > max_pitch) {
            max_pitch = fabsf(out.pitch_deg);
        }
    }
    TEST_ASSERT_TRUE(max_err < 12.0f);
    TEST_ASSERT_TRUE(max_pitch < 3.0f);
    /* 停下来后应回到起点，而不是卡在镜像解 */
    rotated_mag(0.0f, 0.0f, m);
    settle(&a, &t, m, &out);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, out.pitch_deg);
}

/* 已知俯仰/横滚时的磁航向：m = R_z(yaw) R_x(pitch) R_y(-roll) m0 */
static void rotated_mag_full(float yaw_right, float pitch_fwd, float roll_right,
                             float out[3])
{
    float yr = yaw_right * PI_F / 180.0f;
    float pr = pitch_fwd * PI_F / 180.0f;
    float rr = roll_right * PI_F / 180.0f;
    /* R_y(-roll) */
    float cr = cosf(rr);
    float sr = sinf(rr);
    float x1 = cr * M0[0] - sr * M0[2];
    float y1 = M0[1];
    float z1 = sr * M0[0] + cr * M0[2];
    /* R_x(pitch) */
    float cp = cosf(pr);
    float sp = sinf(pr);
    float x2 = x1;
    float y2 = cp * y1 - sp * z1;
    float z2 = sp * y1 + cp * z1;
    /* R_z(yaw) */
    float cy = cosf(yr);
    float sy = sinf(yr);
    out[0] = cy * x2 - sy * y2;
    out[1] = sy * x2 + cy * y2;
    out[2] = z2;
}

static void test_mag_yaw_with_mpu_tilt(void)
{
    static const struct {
        float yaw, pitch, roll;
    } cases[] = {
        {0.0f, 0.0f, 0.0f},    {35.0f, 0.0f, 0.0f},   {0.0f, 20.0f, 0.0f},
        {0.0f, 0.0f, 10.0f},   {30.0f, 20.0f, 10.0f}, {-70.0f, -15.0f, -8.0f},
        {120.0f, 10.0f, 5.0f},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        float m[3];
        rotated_mag_full(cases[i].yaw, cases[i].pitch, cases[i].roll, m);
        float yaw = attitude_mag_yaw_deg(M0, m, cases[i].pitch, cases[i].roll);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, wrap180f(yaw - cases[i].yaw));
    }
}

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_calibration_zeroes_attitude,
                        "test_calibration_zeroes_attitude", __LINE__);
    UnityDefaultTestRun(test_yaw_right, "test_yaw_right", __LINE__);
    UnityDefaultTestRun(test_pitch_forward, "test_pitch_forward", __LINE__);
    UnityDefaultTestRun(test_combined_rotation, "test_combined_rotation", __LINE__);
    UnityDefaultTestRun(test_invalid_mag, "test_invalid_mag", __LINE__);
    UnityDefaultTestRun(test_recalibrate_at_angle, "test_recalibrate_at_angle",
                        __LINE__);
    UnityDefaultTestRun(test_yaw_full_turn_tracking,
                        "test_yaw_full_turn_tracking", __LINE__);
    UnityDefaultTestRun(test_mag_yaw_with_mpu_tilt, "test_mag_yaw_with_mpu_tilt",
                        __LINE__);
)
