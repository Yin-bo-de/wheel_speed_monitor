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
)
