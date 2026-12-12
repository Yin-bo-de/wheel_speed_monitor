/*
 * strategy_render 测试：舵机 JSON 块的字段完整性、三态 phase 字符串、
 * 两档脉宽回显、数值格式、缓冲不足、确定性。
 */
#include <string.h>

#include "unity.h"
#include "unity_runner.h"
#include "strategy_render.h"

/* Unity 2.6 没有 assert_contains，提供本地助手 */
static void assert_contains(const char *haystack, const char *needle)
{
    if (strstr(haystack, needle) == NULL) {
        TEST_FAIL_MESSAGE(needle);
    }
}

void setUp(void) {}
void tearDown(void) {}

static servo_render_state_t rs;

static void fresh(void)
{
    memset(&rs, 0, sizeof(rs));
    strategy_config_default(&rs.cfg);
    rs.src = "sim";
    rs.effective_mode = STRATEGY_MODE_AUTO;
    rs.mode_src = "cfg";
    rs.sim = true;
    rs.sim_speed_us_s = 3000;
    for (int i = 0; i < STRATEGY_SERVO_COUNT; i++) {
        rs.ch[i].enabled = true;
        rs.ch[i].target_us = 1500;
        rs.ch[i].cur_us = 1500.0f;
        rs.ch[i].reached = true;
        rs.ch[i].phase = STRATEGY_PHASE_IDLE;
    }
}

/* 1. 必需字段齐全 */
static void test_all_required_fields(void)
{
    fresh();
    char buf[1024];
    size_t used = 0;
    TEST_ASSERT_EQUAL_INT(ESP_OK, servo_render_block(&rs, buf, sizeof(buf), &used));
    assert_contains(buf, "\"type\":\"servo\"");
    assert_contains(buf, "\"src\":\"sim\"");
    assert_contains(buf, "\"mode\":\"auto\"");
    assert_contains(buf, "\"mode_src\":\"cfg\"");
    assert_contains(buf, "\"servos\":[");
    assert_contains(buf, "\"cfg\":{");
    assert_contains(buf, "\"i\":0");
    assert_contains(buf, "\"phase\":\"idle\"");
    assert_contains(buf, "\"hold_ms\":");
    assert_contains(buf, "\"ratio\":");
    assert_contains(buf, "\"slip_left\":");
    assert_contains(buf, "\"target_us\":");
    assert_contains(buf, "\"cur_us\":");
    assert_contains(buf, "\"reached\":");
    /* cfg 回显：两档脉宽前后各一组 */
    assert_contains(buf, "\"sim\":true");
    assert_contains(buf, "\"unlock_us\":[1500,1500]");
    assert_contains(buf, "\"lock_us\":[2000,2000]");
    assert_contains(buf, "\"manual_us\":[");
    assert_contains(buf, "\"engage\":0.30");
    assert_contains(buf, "\"min_rpm\":10.0");
    assert_contains(buf, "\"confirm_ms\":3000");
    assert_contains(buf, "\"hold_ms\":3000");
    assert_contains(buf, "\"hold_max_ms\":30000");
    assert_contains(buf, "\"probe_ms\":2000");
    assert_contains(buf, "\"sim_speed\":3000");
    assert_contains(buf, "\"gate_speed\":60.0");
    assert_contains(buf, "\"gate_delta\":40.0");
    assert_contains(buf, "\"gate_stable_ms\":300");
    assert_contains(buf, "\"manual_gate\":true");
}

/* 2. 四态 phase 各自渲染成对应字符串 */
static void test_phase_strings(void)
{
    fresh();
    char buf[1024];
    size_t used = 0;

    rs.ch[0].phase = STRATEGY_PHASE_LOCKED;
    rs.ch[0].hold_ms = 6000;
    rs.ch[1].phase = STRATEGY_PHASE_PENDING_SYNC;
    servo_render_block(&rs, buf, sizeof(buf), &used);
    assert_contains(buf, "\"i\":0,\"en\":true,\"phase\":\"locked\",\"hold_ms\":6000");
    assert_contains(buf, "\"i\":1,\"en\":true,\"phase\":\"pending_sync\"");

    TEST_ASSERT_EQUAL_STRING("idle", strategy_phase_name(STRATEGY_PHASE_IDLE));
    TEST_ASSERT_EQUAL_STRING("locked", strategy_phase_name(STRATEGY_PHASE_LOCKED));
    TEST_ASSERT_EQUAL_STRING("probe", strategy_phase_name(STRATEGY_PHASE_PROBE));
    TEST_ASSERT_EQUAL_STRING("pending_sync", strategy_phase_name(STRATEGY_PHASE_PENDING_SYNC));
}

/* 3. 每通道的两档脉宽独立回显：前轴换一组，后轴不动；闸门回显同字段口径 */
static void test_two_detents_echo_per_channel(void)
{
    fresh();
    rs.cfg.unlock_us[0] = 1180;
    rs.cfg.lock_us[0] = 2120;
    rs.cfg.lock_max_delta_rpm = 50.0f;
    rs.cfg.manual_gate_enable = false;
    char buf[1024];
    size_t used = 0;
    servo_render_block(&rs, buf, sizeof(buf), &used);
    assert_contains(buf, "\"unlock_us\":[1180,1500]");
    assert_contains(buf, "\"lock_us\":[2120,2000]");
    assert_contains(buf, "\"gate_delta\":50.0");
    assert_contains(buf, "\"manual_gate\":false");
}

/* 4. 打滑诊断字段透出 */
static void test_slip_diagnostics(void)
{
    fresh();
    rs.ch[0].ratio = 0.7f;
    rs.ch[0].slip_fast_left = true;
    rs.ch[0].reached = false;
    char buf[1024];
    size_t used = 0;
    servo_render_block(&rs, buf, sizeof(buf), &used);
    assert_contains(buf, "\"ratio\":0.70");
    assert_contains(buf, "\"slip_left\":true");
    assert_contains(buf, "\"reached\":false");
}

/* 5. LEDC 源与手动模式回显 */
static void test_ledc_and_manual_echo(void)
{
    fresh();
    rs.src = "ledc";
    rs.sim = false;
    rs.cfg.mode = STRATEGY_MODE_MANUAL;
    rs.effective_mode = STRATEGY_MODE_MANUAL;
    char buf[1024];
    size_t used = 0;
    servo_render_block(&rs, buf, sizeof(buf), &used);
    assert_contains(buf, "\"src\":\"ledc\"");
    assert_contains(buf, "\"mode\":\"manual\"");
    assert_contains(buf, "\"sim\":false");
}

/* 5b. 生效模式与配置模式不同（遥控接管）：顶层报生效值，cfg 段仍报配置值。
 * 设置页的自动/手动单选读的是 cfg 段，跟着遥控变会让表单自己跳。 */
static void test_effective_mode_differs_from_cfg(void)
{
    fresh();
    rs.effective_mode = STRATEGY_MODE_MANUAL; /* 遥控判定为手动 */
    rs.mode_src = "rc";
    rs.cfg.mode = STRATEGY_MODE_AUTO;         /* 设置页配置仍是自动 */
    char buf[1024];
    size_t used = 0;
    servo_render_block(&rs, buf, sizeof(buf), &used);
    assert_contains(buf, "\"mode\":\"manual\",\"mode_src\":\"rc\"");
    assert_contains(buf, "\"mode\":\"auto\",\"engage\":");

    rs.effective_mode = STRATEGY_MODE_AUTO;
    rs.mode_src = "cfg";
    rs.cfg.mode = STRATEGY_MODE_MANUAL;
    servo_render_block(&rs, buf, sizeof(buf), &used);
    assert_contains(buf, "\"mode\":\"auto\",\"mode_src\":\"cfg\"");
    assert_contains(buf, "\"mode\":\"manual\",\"engage\":");
}

/* 6. 缓冲不足返回错误码 */
static void test_buffer_too_small(void)
{
    fresh();
    char tiny[16];
    size_t used = 0;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_SIZE, servo_render_block(&rs, tiny, sizeof(tiny), &used));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, servo_render_block(NULL, tiny, sizeof(tiny), &used));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, servo_render_block(&rs, NULL, sizeof(tiny), &used));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, servo_render_block(&rs, tiny, sizeof(tiny), NULL));
}

/* 7. 同一快照两次渲染字节一致 */
static void test_deterministic(void)
{
    fresh();
    rs.ch[1].phase = STRATEGY_PHASE_LOCKED;
    rs.ch[1].hold_ms = 12000;
    rs.ch[1].ratio = 0.42f;
    char b1[1024], b2[1024];
    size_t u1 = 0, u2 = 0;
    servo_render_block(&rs, b1, sizeof(b1), &u1);
    servo_render_block(&rs, b2, sizeof(b2), &u2);
    TEST_ASSERT_EQUAL_INT(u1, u2);
    TEST_ASSERT_EQUAL_STRING(b1, b2);
}

/* 8. 整块长度在遥测块缓冲（1024）之内 */
static void test_block_fits_budget(void)
{
    fresh();
    char buf[1024];
    size_t used = 0;
    TEST_ASSERT_EQUAL_INT(ESP_OK, servo_render_block(&rs, buf, sizeof(buf), &used));
    TEST_ASSERT_TRUE(used < 900);
}

/* 9. 自控舵机块：反转/中立位/指令/到达各字段独立，src 如实回显 */
static void test_servo_auto_block(void)
{
    servo_auto_render_state_t a;
    memset(&a, 0, sizeof(a));
    a.src = "ledc";
    a.sim = false;
    a.ch[0].invert = false;
    a.ch[0].neutral_us = 1500;
    a.ch[0].target_us = 1500;
    a.ch[0].cur_us = 1500.0f;
    a.ch[0].reached = true;
    a.ch[1].invert = true;
    a.ch[1].neutral_us = 1400;
    a.ch[1].target_us = 1600;
    a.ch[1].cur_us = 1550.5f;
    a.ch[1].reached = false;

    char buf[1024];
    size_t used = 0;
    TEST_ASSERT_EQUAL_INT(ESP_OK, servo_auto_render_block(&a, buf, sizeof(buf), &used));
    assert_contains(buf, "\"type\":\"servo_auto\"");
    assert_contains(buf, "\"src\":\"ledc\",\"sim\":false");
    assert_contains(buf, "\"i\":0,\"invert\":false,\"neutral_us\":1500,\"target_us\":1500");
    assert_contains(buf, "\"i\":1,\"invert\":true,\"neutral_us\":1400,\"target_us\":1600");
    assert_contains(buf, "\"cur_us\":1550.5,\"reached\":false");
    TEST_ASSERT_TRUE(used < 300);

    /* 模拟模型在跑时 src 报 sim，模拟开关同步 */
    a.src = "sim";
    a.sim = true;
    servo_auto_render_block(&a, buf, sizeof(buf), &used);
    assert_contains(buf, "\"src\":\"sim\",\"sim\":true");

    char tiny[16];
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_SIZE,
                          servo_auto_render_block(&a, tiny, sizeof(tiny), &used));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG,
                          servo_auto_render_block(NULL, buf, sizeof(buf), &used));
}

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_all_required_fields, "test_all_required_fields", __LINE__);
    UnityDefaultTestRun(test_phase_strings, "test_phase_strings", __LINE__);
    UnityDefaultTestRun(test_two_detents_echo_per_channel, "test_two_detents_echo_per_channel", __LINE__);
    UnityDefaultTestRun(test_slip_diagnostics, "test_slip_diagnostics", __LINE__);
    UnityDefaultTestRun(test_ledc_and_manual_echo, "test_ledc_and_manual_echo", __LINE__);
    UnityDefaultTestRun(test_effective_mode_differs_from_cfg, "test_effective_mode_differs_from_cfg", __LINE__);
    UnityDefaultTestRun(test_buffer_too_small, "test_buffer_too_small", __LINE__);
    UnityDefaultTestRun(test_deterministic, "test_deterministic", __LINE__);
    UnityDefaultTestRun(test_block_fits_budget, "test_block_fits_budget", __LINE__);
    UnityDefaultTestRun(test_servo_auto_block, "test_servo_auto_block", __LINE__);
)
