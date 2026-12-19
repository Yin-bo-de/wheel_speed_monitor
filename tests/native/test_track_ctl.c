/* track_ctl 行为测试：死区、符号约定、速率/角度限幅、丢失保持、闭环收敛。 */
#include "unity.h"
#include "unity_runner.h"
#include "track_ctl.h"

#include <math.h>
#include <string.h>

#define FW 320
#define FH 240
#define DEG2RAD 0.017453292519943295f

void setUp(void) {}
void tearDown(void) {}

static track_result_t make_res(float cx, float cy)
{
    track_result_t r;
    memset(&r, 0, sizeof(r));
    r.state = TRACK_STATE_TRACK;
    r.valid = true;
    r.cx = cx;
    r.cy = cy;
    r.w = 40.0f;
    r.h = 40.0f;
    r.score = 0.8f;
    r.ncc = 0.9f;
    r.hist = 0.9f;
    return r;
}

/* 1. 死区内目标角不动 */
static void test_deadband_holds(void)
{
    track_ctl_cfg_t cfg;
    track_ctl_default_cfg(&cfg);
    cfg.deadband_px = 10.0f;

    track_ctl_t c;
    track_ctl_reset(&c, 3.0f, -2.0f);
    track_ctl_out_t out;
    uint32_t now = 1000;

    /* 偏右 5px、偏下 5px：都在死区内 */
    track_result_t r = make_res(FW / 2.0f + 5.0f, FH / 2.0f + 5.0f);
    for (int i = 0; i < 10; i++) {
        track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
        now += 33;
        TEST_ASSERT_TRUE(out.active);
        TEST_ASSERT_FALSE(out.holding);
        TEST_ASSERT_EQUAL_FLOAT(3.0f, out.yaw_deg);
        TEST_ASSERT_EQUAL_FLOAT(-2.0f, out.pitch_deg);
    }

    /* 偏左 5px、偏上 5px：同样不动 */
    r = make_res(FW / 2.0f - 5.0f, FH / 2.0f - 5.0f);
    for (int i = 0; i < 10; i++) {
        track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
        now += 33;
        TEST_ASSERT_EQUAL_FLOAT(3.0f, out.yaw_deg);
        TEST_ASSERT_EQUAL_FLOAT(-2.0f, out.pitch_deg);
    }

    /* 出了死区才动 */
    r = make_res(FW / 2.0f + 20.0f, FH / 2.0f);
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    TEST_ASSERT_TRUE(out.yaw_deg > 3.0f);
    TEST_ASSERT_EQUAL_FLOAT(-2.0f, out.pitch_deg);
}

/* 2. 符号约定：目标偏右 → yaw 增大；偏下 → pitch 增大；反之减小 */
static void test_sign_convention(void)
{
    track_ctl_cfg_t cfg;
    track_ctl_default_cfg(&cfg);
    cfg.deadband_px = 0.0f;

    track_ctl_t c;
    track_ctl_out_t out;
    uint32_t now = 1000;

    track_ctl_reset(&c, 0.0f, 0.0f);
    track_result_t r = make_res(FW / 2.0f + 80.0f, FH / 2.0f + 60.0f);
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out); /* 预热 */
    now += 33;
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    TEST_ASSERT_TRUE(out.yaw_deg > 0.0f);
    TEST_ASSERT_TRUE(out.pitch_deg > 0.0f);

    track_ctl_reset(&c, 0.0f, 0.0f);
    r = make_res(FW / 2.0f - 80.0f, FH / 2.0f - 60.0f);
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    now += 33;
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    TEST_ASSERT_TRUE(out.yaw_deg < 0.0f);
    TEST_ASSERT_TRUE(out.pitch_deg < 0.0f);

    /* 误差大小：atan2(80, f) ，f = 160/tan(30°) ≈ 277.1 */
    const float f_px = (FW / 2.0f) / tanf(cfg.fov_h_deg * 0.5f * DEG2RAD);
    track_ctl_reset(&c, 0.0f, 0.0f);
    r = make_res(FW / 2.0f + 80.0f, FH / 2.0f);
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    now += 33;
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    const float err_deg = atan2f(80.0f, f_px) * 57.29577951308232f;
    /* 误差不变 → 导数项为 0，单拍增量 = kp * err * dt */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, cfg.kp * err_deg * 0.033f, out.yaw_deg);
}

/* 3. 速率限制：单拍增量不超过 max_rate * dt */
static void test_rate_limit(void)
{
    track_ctl_cfg_t cfg;
    track_ctl_default_cfg(&cfg);
    cfg.deadband_px = 0.0f;
    cfg.max_rate_dps = 30.0f;
    cfg.max_angle_deg = 1000.0f;

    track_ctl_t c;
    track_ctl_out_t out;
    uint32_t now = 1000;
    track_ctl_reset(&c, 0.0f, 0.0f);

    /* 误差很大（偏到画面边上），kp 项远超速率上限 */
    track_result_t r = make_res(FW - 2.0f, FH - 2.0f);
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    now += 33;
    float prev_yaw = out.yaw_deg;
    float prev_pitch = out.pitch_deg;
    float last_step = 0.0f;
    for (int i = 0; i < 20; i++) {
        track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
        now += 33;
        TEST_ASSERT_TRUE(fabsf(out.yaw_deg - prev_yaw) <= cfg.max_rate_dps * 0.033f + 1e-3f);
        TEST_ASSERT_TRUE(fabsf(out.pitch_deg - prev_pitch) <= cfg.max_rate_dps * 0.033f + 1e-3f);
        last_step = out.yaw_deg - prev_yaw;
        prev_yaw = out.yaw_deg;
        prev_pitch = out.pitch_deg;
    }
    /* 确实顶到了上限：最后一拍正好走满 max_rate * dt */
    TEST_ASSERT_FLOAT_WITHIN(0.01f, cfg.max_rate_dps * 0.033f, last_step);
}

/* 4. 角度限幅 */
static void test_angle_limit(void)
{
    track_ctl_cfg_t cfg;
    track_ctl_default_cfg(&cfg);
    cfg.deadband_px = 0.0f;
    cfg.max_angle_deg = 5.0f;

    track_ctl_t c;
    track_ctl_out_t out;
    uint32_t now = 1000;
    track_ctl_reset(&c, 0.0f, 0.0f);

    track_result_t r = make_res(FW - 2.0f, 2.0f);
    for (int i = 0; i < 200; i++) {
        track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
        now += 33;
        TEST_ASSERT_TRUE(out.yaw_deg <= 5.0f + 1e-4f);
        TEST_ASSERT_TRUE(out.pitch_deg >= -5.0f - 1e-4f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.0f, out.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -5.0f, out.pitch_deg);
}

/* 5. 丢失：holding 且目标角保持不变（不归零）；恢复后继续动 */
static void test_hold_when_lost(void)
{
    track_ctl_cfg_t cfg;
    track_ctl_default_cfg(&cfg);
    cfg.deadband_px = 0.0f;

    track_ctl_t c;
    track_ctl_out_t out;
    uint32_t now = 1000;
    track_ctl_reset(&c, 0.0f, 0.0f);

    track_result_t r = make_res(FW / 2.0f + 80.0f, FH / 2.0f + 60.0f);
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    now += 33;
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    now += 33;
    const float yaw = out.yaw_deg;
    const float pitch = out.pitch_deg;
    TEST_ASSERT_TRUE(yaw > 0.0f);

    /* 跟踪结果无效 */
    r.valid = false;
    for (int i = 0; i < 10; i++) {
        track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
        now += 33;
        TEST_ASSERT_TRUE(out.holding);
        TEST_ASSERT_FALSE(out.active);
        TEST_ASSERT_EQUAL_FLOAT(yaw, out.yaw_deg);
        TEST_ASSERT_EQUAL_FLOAT(pitch, out.pitch_deg);
    }

    /* res 为空 */
    track_ctl_update(&c, &cfg, NULL, FW, FH, now, &out);
    now += 33;
    TEST_ASSERT_TRUE(out.holding);
    TEST_ASSERT_EQUAL_FLOAT(yaw, out.yaw_deg);

    /* 综合分语义下 valid=true 但单项 score 很低仍是合法结果：
     * 不按 score 二次否决，必须 active；丢失清 primed 后第一帧只预热，
     * 第二帧角度就要动 */
    r.valid = true;
    r.score = 0.05f;
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    TEST_ASSERT_TRUE(out.active);
    TEST_ASSERT_FALSE(out.holding);
    TEST_ASSERT_EQUAL_FLOAT(yaw, out.yaw_deg); /* 预热拍不跳 */
    now += 33;
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    TEST_ASSERT_TRUE(out.active);
    TEST_ASSERT_FALSE(out.holding);
    TEST_ASSERT_TRUE(out.yaw_deg > yaw);
}

/* 6. reset 后第一次有效结果只做导数预热；空指针不崩 */
static void test_prime_after_reset(void)
{
    track_ctl_cfg_t cfg;
    track_ctl_default_cfg(&cfg);
    cfg.deadband_px = 0.0f;

    track_ctl_t c;
    track_ctl_out_t out;
    track_ctl_reset(&c, 7.0f, -3.0f);
    TEST_ASSERT_FALSE(c.primed);

    track_result_t r = make_res(FW / 2.0f + 100.0f, FH / 2.0f + 100.0f);
    track_ctl_update(&c, &cfg, &r, FW, FH, 1000, &out);
    TEST_ASSERT_TRUE(c.primed);
    TEST_ASSERT_TRUE(out.active);
    TEST_ASSERT_EQUAL_FLOAT(7.0f, out.yaw_deg);
    TEST_ASSERT_EQUAL_FLOAT(-3.0f, out.pitch_deg);

    track_ctl_update(&c, &cfg, &r, FW, FH, 1033, &out);
    TEST_ASSERT_TRUE(out.yaw_deg > 7.0f);

    track_ctl_reset(NULL, 0.0f, 0.0f);
    track_ctl_default_cfg(NULL);
    track_ctl_update(NULL, &cfg, &r, FW, FH, 1000, &out);
    track_ctl_update(&c, NULL, &r, FW, FH, 1000, &out);
    track_ctl_update(&c, &cfg, &r, FW, FH, 1000, NULL);
}

/* 7. 闭环：云台按目标角转动后物体回到画面中心，目标角收敛到物体方位 */
static void test_closed_loop_converges(void)
{
    track_ctl_cfg_t cfg;
    track_ctl_default_cfg(&cfg);
    cfg.deadband_px = 2.0f;
    cfg.max_angle_deg = 80.0f;

    const float f_px = (FW / 2.0f) / tanf(cfg.fov_h_deg * 0.5f * DEG2RAD);
    const float obj_yaw = 22.0f;    /* 物体在车体右前方 22° */
    const float obj_pitch = -10.0f; /* 上方 10°（下视为正） */

    float gim_yaw = 0.0f;
    float gim_pitch = 0.0f;
    track_ctl_t c;
    track_ctl_reset(&c, 0.0f, 0.0f);

    uint32_t now = 0;
    track_ctl_out_t out;
    memset(&out, 0, sizeof(out));
    for (int i = 0; i < 400; i++) {
        /* 云台转过的角度把物体带回中心：像素偏移 = f * tan(方位差) */
        float dx = f_px * tanf((obj_yaw - gim_yaw) * DEG2RAD);
        float dy = f_px * tanf((obj_pitch - gim_pitch) * DEG2RAD);
        track_result_t r = make_res(FW / 2.0f + dx, FH / 2.0f + dy);
        track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
        /* 舵机一阶跟随目标角 */
        gim_yaw += (out.yaw_deg - gim_yaw) * 0.5f;
        gim_pitch += (out.pitch_deg - gim_pitch) * 0.5f;
        now += 33;
    }

    TEST_ASSERT_TRUE(out.active);
    TEST_ASSERT_FALSE(out.holding);
    TEST_ASSERT_TRUE(fabsf(out.yaw_deg - obj_yaw) < 0.6f);
    TEST_ASSERT_TRUE(fabsf(out.pitch_deg - obj_pitch) < 0.6f);
    TEST_ASSERT_TRUE(fabsf(gim_yaw - obj_yaw) < 0.6f);
    TEST_ASSERT_TRUE(fabsf(gim_pitch - obj_pitch) < 0.6f);

    /* 画面里物体也回到了死区以内 */
    float dx = f_px * tanf((obj_yaw - gim_yaw) * DEG2RAD);
    float dy = f_px * tanf((obj_pitch - gim_pitch) * DEG2RAD);
    TEST_ASSERT_TRUE(fabsf(dx) <= cfg.deadband_px + 0.5f);
    TEST_ASSERT_TRUE(fabsf(dy) <= cfg.deadband_px + 0.5f);
}

/* 8. 死区按 320 宽画面基准换算：frame_w=640 时 deadband_px=6 等效 12px
 *    （dx=10 不动、dx=14 动）；QVGA 下仍是 6px（dx=5 不动、dx=7 动）。 */
static void test_deadband_scaled_for_vga(void)
{
    track_ctl_cfg_t cfg;
    track_ctl_default_cfg(&cfg);
    cfg.deadband_px = 6.0f;

    track_ctl_t c;
    track_ctl_out_t out;
    uint32_t now = 1000;
    track_ctl_reset(&c, 0.0f, 0.0f);

    /* VGA：dx=10 在 12px 死区内（QVGA 下 10 > 6 会动） */
    track_result_t r = make_res(640.0f / 2.0f + 10.0f, 480.0f / 2.0f);
    for (int i = 0; i < 4; i++) {
        track_ctl_update(&c, &cfg, &r, 640, 480, now, &out);
        now += 33;
        TEST_ASSERT_TRUE(out.active);
        TEST_ASSERT_FALSE(out.holding);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.yaw_deg);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.pitch_deg);
    }
    /* dx=14 出死区才动 */
    r = make_res(640.0f / 2.0f + 14.0f, 480.0f / 2.0f);
    track_ctl_update(&c, &cfg, &r, 640, 480, now, &out);
    TEST_ASSERT_TRUE(out.yaw_deg > 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.pitch_deg);

    /* QVGA：deadband=6 原样，dx=5 不动、dx=7 动 */
    track_ctl_reset(&c, 0.0f, 0.0f);
    now = 1000;
    r = make_res(FW / 2.0f + 5.0f, FH / 2.0f);
    for (int i = 0; i < 4; i++) {
        track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
        now += 33;
        TEST_ASSERT_EQUAL_FLOAT(0.0f, out.yaw_deg);
    }
    r = make_res(FW / 2.0f + 7.0f, FH / 2.0f);
    track_ctl_update(&c, &cfg, &r, FW, FH, now, &out);
    TEST_ASSERT_TRUE(out.yaw_deg > 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.pitch_deg);
}

/* 9. 同一归一化偏移在 320×240 与 640×480 下产生相同角度误差与积分增量：
 *    f_px 与 dx 同乘 2，atan2 角度不变（fov 公式复核）。 */
static void test_same_angle_qvga_vga(void)
{
    track_ctl_cfg_t cfg;
    track_ctl_default_cfg(&cfg);
    cfg.deadband_px = 6.0f; /* 320 基准：320 下 6px、640 下 12px，同一角度死区 */

    track_ctl_t cq;
    track_ctl_t cv;
    track_ctl_out_t oq;
    track_ctl_out_t ov;
    track_ctl_reset(&cq, 0.0f, 0.0f);
    track_ctl_reset(&cv, 0.0f, 0.0f);

    /* 同一归一化偏移：中心右 40/下 20 @QVGA = 右 80/下 40 @VGA */
    track_result_t rq = make_res(FW / 2.0f + 40.0f, FH / 2.0f + 20.0f);
    track_result_t rv = make_res(640.0f / 2.0f + 80.0f, 480.0f / 2.0f + 40.0f);

    uint32_t now = 1000;
    for (int i = 0; i < 2; i++) { /* 预热拍 + 积分拍 */
        track_ctl_update(&cq, &cfg, &rq, FW, FH, now, &oq);
        track_ctl_update(&cv, &cfg, &rv, 640, 480, now, &ov);
        now += 33;
        TEST_ASSERT_EQUAL_INT((int)oq.active, (int)ov.active);
        TEST_ASSERT_EQUAL_INT((int)oq.holding, (int)ov.holding);
        TEST_ASSERT_FLOAT_WITHIN(0.001f, oq.yaw_deg, ov.yaw_deg);
        TEST_ASSERT_FLOAT_WITHIN(0.001f, oq.pitch_deg, ov.pitch_deg);
    }
    TEST_ASSERT_TRUE(ov.yaw_deg > 0.0f);
    TEST_ASSERT_TRUE(ov.pitch_deg > 0.0f);

    /* 与理论单拍增量比对：误差不变 → 导数项 0，增量 = kp * err * dt */
    const float f_px = (FW / 2.0f) / tanf(cfg.fov_h_deg * 0.5f * DEG2RAD);
    const float err_yaw = atan2f(40.0f, f_px) * 57.29577951308232f;
    const float err_pitch = atan2f(20.0f, f_px) * 57.29577951308232f;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, cfg.kp * err_yaw * 0.033f, ov.yaw_deg);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, cfg.kp * err_pitch * 0.033f, ov.pitch_deg);
}

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_deadband_holds, "test_deadband_holds", __LINE__);
    UnityDefaultTestRun(test_sign_convention, "test_sign_convention", __LINE__);
    UnityDefaultTestRun(test_rate_limit, "test_rate_limit", __LINE__);
    UnityDefaultTestRun(test_angle_limit, "test_angle_limit", __LINE__);
    UnityDefaultTestRun(test_hold_when_lost, "test_hold_when_lost", __LINE__);
    UnityDefaultTestRun(test_prime_after_reset, "test_prime_after_reset", __LINE__);
    UnityDefaultTestRun(test_closed_loop_converges, "test_closed_loop_converges", __LINE__);
    UnityDefaultTestRun(test_deadband_scaled_for_vga, "test_deadband_scaled_for_vga", __LINE__);
    UnityDefaultTestRun(test_same_angle_qvga_vga, "test_same_angle_qvga_vga", __LINE__);
)
