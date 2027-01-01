/* imu_fusion 单测：用合成陀螺/加速度验证零偏校准、航向积分、俯仰融合。 */
#include <math.h>
#include <string.h>

#include "imu_fusion.h"
#include "unity.h"
#include "unity_runner.h"

#define PI_F 3.14159265358979323846f

void setUp(void) {}
void tearDown(void) {}

static const float LEVEL[3] = {0.0f, 0.0f, 1.0f};

static void accel_for_pitch(float pitch_deg, float out[3])
{
    /* +pitch = 前倾：重力在机体系里表现为 y 负、z 正 */
    float p = pitch_deg * PI_F / 180.0f;
    out[0] = 0.0f;
    out[1] = -sinf(p);
    out[2] = cosf(p);
}

/* 喂满 3 秒校准；返回时 t 已推进到 3050ms */
static void calibrate(imu_fusion_t *f, uint32_t *t, const float gyro[3],
                      const float accel[3], imu_fusion_out_t *out)
{
    for (int i = 0; i <= 60; i++) {
        imu_fusion_update(f, *t, gyro, accel, out);
        *t += 50;
    }
    TEST_ASSERT_TRUE(out->valid);
}

static void settle(imu_fusion_t *f, uint32_t *t, const float gyro[3],
                   const float accel[3], int n, imu_fusion_out_t *out)
{
    for (int i = 0; i < n; i++) {
        imu_fusion_update(f, *t, gyro, accel, out);
        *t += 50;
    }
}

/* 100Hz（10ms）喂数：与固件真实采样率一致 */
static void calibrate_100hz(imu_fusion_t *f, uint32_t *t, const float accel[3],
                            imu_fusion_out_t *out)
{
    float zero[3] = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i <= 300; i++) {
        imu_fusion_update(f, *t, zero, accel, out);
        *t += 10;
    }
    TEST_ASSERT_TRUE(out->valid);
}

static void test_calibration_zeros_and_bias(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);

    float gyro[3] = {1.0f, -2.0f, 3.0f}; /* 故意给一个零偏 */
    imu_fusion_out_t out;
    imu_fusion_update(&f, t, gyro, LEVEL, &out);
    TEST_ASSERT_TRUE(out.calibrating);
    TEST_ASSERT_FALSE(out.valid);

    calibrate(&f, &t, gyro, LEVEL, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, out.pitch_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, out.gyro_bias[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -2.0f, out.gyro_bias[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f, out.gyro_bias[2]);

    /* 零偏扣掉后，静止再走 2 秒不应漂 */
    settle(&f, &t, gyro, LEVEL, 40, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 0.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.3f, 0.0f, out.pitch_deg);
}

static void test_yaw_right_integration(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    float zero[3] = {0.0f, 0.0f, 0.0f};
    imu_fusion_out_t out;
    calibrate(&f, &t, zero, LEVEL, &out);

    /* 右转 = 绕 Z 负方向 90°/s，持续 1 秒 → yaw +90° */
    float gyro[3] = {0.0f, 0.0f, -90.0f};
    settle(&f, &t, gyro, LEVEL, 20, &out);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 90.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, out.pitch_deg);
}

static void test_pitch_tracks_accel(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    float zero[3] = {0.0f, 0.0f, 0.0f};
    imu_fusion_out_t out;
    calibrate(&f, &t, zero, LEVEL, &out);

    float accel[3];
    accel_for_pitch(20.0f, accel);
    settle(&f, &t, zero, accel, 80, &out);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 20.0f, out.pitch_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, out.yaw_deg);
}

static void test_recalibrate_at_tilt(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    float zero[3] = {0.0f, 0.0f, 0.0f};
    imu_fusion_out_t out;
    calibrate(&f, &t, zero, LEVEL, &out);

    float accel[3];
    accel_for_pitch(15.0f, accel);
    imu_fusion_begin_calib(&f, t);
    for (int i = 0; i <= 60; i++) {
        imu_fusion_update(&f, t, zero, accel, &out);
        t += 50;
    }
    TEST_ASSERT_FALSE(out.calibrating);
    settle(&f, &t, zero, accel, 40, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, out.pitch_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, out.yaw_deg);
}

static void test_heading_correction_hook(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    float zero[3] = {0.0f, 0.0f, 0.0f};
    imu_fusion_out_t out;
    calibrate(&f, &t, zero, LEVEL, &out);

    /* QMC 融合入口：权重 1 直接对齐，权重 0.5 走一半 */
    imu_fusion_set_heading(&f, 40.0f, 1.0f);
    settle(&f, &t, zero, LEVEL, 1, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 40.0f, out.yaw_deg);

    imu_fusion_set_heading(&f, 20.0f, 0.5f);
    settle(&f, &t, zero, LEVEL, 1, &out);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 30.0f, out.yaw_deg);
}

static void test_invalid_input(void)
{
    imu_fusion_t f;
    imu_fusion_init(&f, 0, 3000);
    imu_fusion_out_t out;
    TEST_ASSERT_FALSE(imu_fusion_update(&f, 0, NULL, LEVEL, &out));
    TEST_ASSERT_FALSE(out.valid);

    float zero[3] = {0.0f, 0.0f, 0.0f};
    TEST_ASSERT_FALSE(imu_fusion_update(&f, 0, zero, zero, &out));
    TEST_ASSERT_FALSE(out.valid);
}

/* 100Hz 采样 + 变速转动：积分应吻合理想积分（20Hz 采样会丢中间样本） */
static void test_yaw_100hz_variable_rate(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    imu_fusion_out_t out;
    calibrate_100hz(&f, &t, LEVEL, &out);

    double expected = 0.0;
    for (int i = 0; i < 200; i++) {
        float ts = (float)i * 0.01f;
        float rate = 60.0f + 40.0f * sinf(2.0f * PI_F * 0.5f * ts);
        float gyro[3] = {0.0f, 0.0f, -rate}; /* 右转取负 */
        imu_fusion_update(&f, t, gyro, LEVEL, &out);
        expected += (double)rate * 0.01;
        t += 10;
    }
    TEST_ASSERT_FLOAT_WITHIN(1.5f, (float)expected, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, out.pitch_deg);
}

/* 板子倾斜时只积 gz 会少 cos(tilt)；投影到重力竖直轴后应转满 */
static void test_yaw_tilt_compensation(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    imu_fusion_out_t out;

    float accel[3];
    accel_for_pitch(30.0f, accel);
    calibrate_100hz(&f, &t, accel, &out);

    /* 前倾 30° 时 up 在本体系 = [0, -0.5, 0.866]；绕世界竖直轴 90°/s 右转 */
    float gyro[3] = {0.0f, 90.0f * sinf(30.0f * PI_F / 180.0f),
                     -90.0f * cosf(30.0f * PI_F / 180.0f)};
    for (int i = 0; i < 100; i++) {
        imu_fusion_update(&f, t, gyro, accel, &out);
        t += 10;
    }
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 90.0f, out.yaw_deg);
}

/* 温升导致零偏缓慢变化：停稳时应被慢跟踪吃掉，航向漂移有界并收住 */
static void test_still_bias_tracking(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    imu_fusion_out_t out;
    calibrate_100hz(&f, &t, LEVEL, &out);

    float gyro[3] = {0.0f, 0.0f, 0.6f}; /* 温升后 z 轴多出 0.6°/s */
    for (int i = 0; i < 1000; i++) {
        imu_fusion_update(&f, t, gyro, LEVEL, &out);
        t += 10;
    }
    float yaw_10s = out.yaw_deg;
    float bias_10s = out.gyro_bias[2];
    for (int i = 0; i < 1000; i++) {
        imu_fusion_update(&f, t, gyro, LEVEL, &out);
        t += 10;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.08f, 0.6f, bias_10s);
    TEST_ASSERT_TRUE(fabsf(yaw_10s) < 2.5f);
    TEST_ASSERT_TRUE(fabsf(out.yaw_deg - yaw_10s) < 0.05f);
}

/* 正常转动不能被当成零偏吃掉 */
static void test_motion_not_absorbed_as_bias(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    imu_fusion_out_t out;
    calibrate_100hz(&f, &t, LEVEL, &out);

    float gyro[3] = {0.0f, 0.0f, -30.0f};
    for (int i = 0; i < 200; i++) {
        imu_fusion_update(&f, t, gyro, LEVEL, &out);
        t += 10;
    }
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 60.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, out.gyro_bias[2]);
}

/* 加速度计比例偏 10% 时，静止检测应拿校准基准比较，仍能跟踪零偏 */
static void test_accel_scale_does_not_block_still_bias(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    imu_fusion_out_t out;
    const float accel[3] = {0.0f, 0.0f, 0.9f};
    calibrate_100hz(&f, &t, accel, &out);

    float gyro[3] = {0.0f, 0.0f, 0.6f};
    for (int i = 0; i < 1000; i++) {
        imu_fusion_update(&f, t, gyro, accel, &out);
        t += 10;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.08f, 0.6f, out.gyro_bias[2]);
    TEST_ASSERT_TRUE(fabsf(out.yaw_deg) < 3.0f);
}

/* 校准窗口内有人为转动：丢弃已采样本重新计时，不能把运动平均进零偏 */
static void test_calibration_restarts_on_motion(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    imu_fusion_out_t out;
    float zero[3] = {0.0f, 0.0f, 0.0f};

    for (int i = 0; i < 100; i++) { /* 1s 静止 */
        imu_fusion_update(&f, t, zero, LEVEL, &out);
        t += 10;
    }
    float spin[3] = {0.0f, 0.0f, -30.0f};
    for (int i = 0; i < 100; i++) { /* 1s 转动：窗口应反复重置 */
        imu_fusion_update(&f, t, spin, LEVEL, &out);
        t += 10;
        TEST_ASSERT_TRUE(out.calibrating);
    }
    for (int i = 0; i < 301; i++) { /* 转完停稳 3s 才应完成 */
        imu_fusion_update(&f, t, zero, LEVEL, &out);
        t += 10;
    }
    TEST_ASSERT_FALSE(out.calibrating);
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, out.gyro_bias[2]);
}

/* 线性加速度（模长偏离校准基准）不修俯仰，避免手部晃动把错误重力灌进 yaw */
static void test_accel_correction_gated_on_linear_accel(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    imu_fusion_out_t out;
    calibrate_100hz(&f, &t, LEVEL, &out);

    float zero[3] = {0.0f, 0.0f, 0.0f};
    float accel[3];
    accel_for_pitch(20.0f, accel);
    float shaken[3] = {accel[0] * 1.3f, accel[1] * 1.3f, accel[2] * 1.3f};
    for (int i = 0; i < 100; i++) { /* 1s 1.3g 方向偏 20° */
        imu_fusion_update(&f, t, zero, shaken, &out);
        t += 10;
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, out.pitch_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, out.yaw_deg);

    for (int i = 0; i < 100; i++) { /* 恢复 1g：正常重力修正应生效 */
        imu_fusion_update(&f, t, zero, accel, &out);
        t += 10;
    }
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 20.0f, out.pitch_deg);
}

/* 任务被拖住 >200ms：用上限 0.2s 的最新样本积分，不把整段转动丢掉 */
static void test_large_dt_clamped_not_dropped(void)
{
    imu_fusion_t f;
    uint32_t t = 0;
    imu_fusion_init(&f, t, 3000);
    imu_fusion_out_t out;
    calibrate_100hz(&f, &t, LEVEL, &out);

    float gyro[3] = {0.0f, 0.0f, -90.0f};
    t += 500; /* 模拟任务被阻塞 500ms */
    imu_fusion_update(&f, t, gyro, LEVEL, &out);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 18.0f, out.yaw_deg);
}

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_calibration_zeros_and_bias,
                        "test_calibration_zeros_and_bias", __LINE__);
    UnityDefaultTestRun(test_yaw_right_integration, "test_yaw_right_integration",
                        __LINE__);
    UnityDefaultTestRun(test_pitch_tracks_accel, "test_pitch_tracks_accel", __LINE__);
    UnityDefaultTestRun(test_recalibrate_at_tilt, "test_recalibrate_at_tilt", __LINE__);
    UnityDefaultTestRun(test_heading_correction_hook,
                        "test_heading_correction_hook", __LINE__);
    UnityDefaultTestRun(test_invalid_input, "test_invalid_input", __LINE__);
    UnityDefaultTestRun(test_yaw_100hz_variable_rate,
                        "test_yaw_100hz_variable_rate", __LINE__);
    UnityDefaultTestRun(test_yaw_tilt_compensation,
                        "test_yaw_tilt_compensation", __LINE__);
    UnityDefaultTestRun(test_still_bias_tracking, "test_still_bias_tracking",
                        __LINE__);
    UnityDefaultTestRun(test_motion_not_absorbed_as_bias,
                        "test_motion_not_absorbed_as_bias", __LINE__);
    UnityDefaultTestRun(test_accel_scale_does_not_block_still_bias,
                        "test_accel_scale_does_not_block_still_bias", __LINE__);
    UnityDefaultTestRun(test_calibration_restarts_on_motion,
                        "test_calibration_restarts_on_motion", __LINE__);
    UnityDefaultTestRun(test_accel_correction_gated_on_linear_accel,
                        "test_accel_correction_gated_on_linear_accel", __LINE__);
    UnityDefaultTestRun(test_large_dt_clamped_not_dropped,
                        "test_large_dt_clamped_not_dropped", __LINE__);
)
