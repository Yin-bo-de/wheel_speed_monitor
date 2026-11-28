/* config_params 行为测试：默认值、边界校验、逐字段判定、打包往返、版本号。 */
#include <string.h>
#include "unity.h"
#include "unity_runner.h"
#include "config_params.h"

void setUp(void) {}
void tearDown(void) {}

/* 1. 默认值：磁铁 1、轮径 105mm、alpha 0.3、4 轮全启用、模拟关、去抖关 */
static void test_defaults(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);
    TEST_ASSERT_EQUAL_INT(1, cfg.magnets);
    TEST_ASSERT_EQUAL_INT(105, cfg.wheel_diam_mm);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.3f, cfg.alpha);
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT_TRUE(cfg.wheel_enabled[i]);
    }
    TEST_ASSERT_FALSE(cfg.sim_on);
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, cfg.sim_rpm[i]);
    }
    TEST_ASSERT_EQUAL_INT(0, cfg.debounce_ms);
    /* 齿轮比默认按本车装法：前 2.0（半轴侧、门桥 2:1 之前），后 1.0 */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, cfg.gear_ratio[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, cfg.gear_ratio[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, cfg.gear_ratio[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, cfg.gear_ratio[3]);
}

/* 2. 合法边界接受、非法拒绝 */
static void test_bounds(void)
{
    cfg_params_t cfg = {0};

    cfg.magnets = 1;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "magnets"));
    cfg.magnets = 16;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "magnets"));
    cfg.magnets = 0;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "magnets"));
    cfg.magnets = 17;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "magnets"));

    cfg.wheel_diam_mm = 10;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "diam"));
    cfg.wheel_diam_mm = 300;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "diam"));
    cfg.wheel_diam_mm = 9;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "diam"));
    cfg.wheel_diam_mm = 301;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "diam"));

    cfg.alpha = 0.05f;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "alpha"));
    cfg.alpha = 1.0f;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "alpha"));
    cfg.alpha = 0.0f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "alpha"));
    cfg.alpha = 1.01f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "alpha"));

    cfg.gear_ratio[0] = 2.0f;
    cfg.gear_ratio[1] = 1.0f;
    cfg.gear_ratio[2] = 1.0f;
    cfg.gear_ratio[3] = 1.0f;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "gear_ratio"));
    cfg.gear_ratio[1] = 0.1f;
    cfg.gear_ratio[2] = 20.0f;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "gear_ratio"));
    cfg.gear_ratio[3] = 0.0f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "gear_ratio"));
    cfg.gear_ratio[3] = 1.0f;
    cfg.gear_ratio[2] = 20.1f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "gear_ratio"));
}

/* 3. 逐字段判定：多字段输入时各字段独立判定并报告非法字段（命令层决定整条拒绝） */
static void test_per_field_validation(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);

    /* magnets=99、diam=0、alpha=0.5 → 逐个鉴 */
    cfg.magnets = 99;
    cfg.wheel_diam_mm = 0;
    cfg.alpha = 0.5f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "magnets"));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "diam"));
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "alpha"));
    /* 未知字段名不报错（命令层自己处理忽略） */
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "unknown_field"));
}

/* 4. 打包→解包往返一致（含启用位图） */
static void test_pack_unpack_roundtrip(void)
{
    cfg_params_t a, b;
    cfg_params_default(&a);
    a.magnets = 4;
    a.wheel_diam_mm = 250;
    a.alpha = 0.8f;
    a.wheel_enabled[0] = false;
    a.wheel_enabled[2] = false;
    a.sim_on = true;
    a.sim_rpm[3] = 1234.5f;
    a.debounce_ms = 20;
    a.gear_ratio[0] = 2.08f;
    a.gear_ratio[3] = 0.5f;

    uint8_t blob[CFG_PARAMS_BLOB_SIZE];
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_pack(&a, blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, sizeof(blob), &b));

    TEST_ASSERT_EQUAL_INT(a.magnets, b.magnets);
    TEST_ASSERT_EQUAL_INT(a.wheel_diam_mm, b.wheel_diam_mm);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, a.alpha, b.alpha);
    for (int i = 0; i < 4; i++) {
        TEST_ASSERT_EQUAL_INT(a.wheel_enabled[i], b.wheel_enabled[i]);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, a.sim_rpm[i], b.sim_rpm[i]);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, a.gear_ratio[i], b.gear_ratio[i]);
    }
    TEST_ASSERT_EQUAL_INT(a.sim_on, b.sim_on);
    TEST_ASSERT_EQUAL_INT(a.debounce_ms, b.debounce_ms);
}

/* 5. blob 版本号字段存在（v2 迁移预留） */
static void test_blob_version_field(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);
    uint8_t blob[CFG_PARAMS_BLOB_SIZE];
    cfg_params_pack(&cfg, blob, sizeof(blob));
    /* 版本字段在 blob 头部：前 1 字节 = 版本（v1 = 1） */
    TEST_ASSERT_EQUAL_INT(CFG_PARAMS_BLOB_VERSION, blob[0]);
}

/* 6. 舵机默认值：两档脉宽前后各一组 */
static void test_servo_defaults(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);
    TEST_ASSERT_TRUE(cfg.servo_sim);
    for (int i = 0; i < CFG_SERVO_COUNT; i++) {
        TEST_ASSERT_TRUE(cfg.servo_en[i]);
        TEST_ASSERT_EQUAL_INT(1500, cfg.servo_unlock_us[i]);
        TEST_ASSERT_EQUAL_INT(2000, cfg.servo_lock_us[i]);
        TEST_ASSERT_EQUAL_INT(1500, cfg.servo_manual_us[i]);
    }
    TEST_ASSERT_EQUAL_INT(CFG_SERVO_MODE_AUTO, cfg.servo_mode);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.30f, cfg.slip_engage_ratio);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 10.0f, cfg.slip_min_rpm);
    TEST_ASSERT_EQUAL_INT(3000, cfg.slip_confirm_ms);
    TEST_ASSERT_EQUAL_INT(3000, cfg.lock_hold_ms);
    TEST_ASSERT_EQUAL_INT(30000, cfg.lock_hold_max_ms);
    TEST_ASSERT_EQUAL_INT(2000, cfg.probe_window_ms);
    TEST_ASSERT_EQUAL_INT(3000, cfg.servo_sim_speed_us_s);
}

/* 7. 两档脉宽逐通道判边界：越界即拒；一个通道非法不掩盖另一个通道的合法值 */
static void test_servo_pulse_bounds(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);

    cfg.servo_unlock_us[0] = CFG_SERVO_US_MIN;
    cfg.servo_unlock_us[1] = CFG_SERVO_US_MAX;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "servo_unlock_us"));

    cfg.servo_unlock_us[1] = CFG_SERVO_US_MIN - 1; /* 后轴越下限 */
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "servo_unlock_us"));

    cfg.servo_lock_us[0] = CFG_SERVO_US_MAX + 1; /* 前轴越上限 */
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "servo_lock_us"));
    cfg.servo_lock_us[0] = 1800;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "servo_lock_us"));

    /* 两档相同是允许的：该轴锁定时不动，调 PWM 链路时正是要这个 */
    cfg.servo_lock_us[0] = cfg.servo_unlock_us[0];
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "servo_lock_us"));

    /* 手动目标与两档同量程、同判法 */
    cfg.servo_manual_us[1] = CFG_SERVO_US_MAX + 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "servo_manual_us"));
    cfg.servo_manual_us[1] = CFG_SERVO_US_MAX;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "servo_manual_us"));
}

/* 8. 锁定策略与打滑判定参数边界 */
static void test_lock_policy_bounds(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);

    cfg.lock_hold_ms = 200;
    cfg.lock_hold_max_ms = 200;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "lock_hold_ms"));
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "lock_hold_max_ms"));
    cfg.lock_hold_ms = 199;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "lock_hold_ms"));

    cfg.lock_hold_ms = 3000;
    cfg.lock_hold_max_ms = 2999; /* 上限低于初始 → 翻倍无意义 */
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "lock_hold_max_ms"));

    cfg.probe_window_ms = 200;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "probe_window_ms"));
    cfg.probe_window_ms = 199;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "probe_window_ms"));
    cfg.probe_window_ms = 10001;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "probe_window_ms"));

    cfg.slip_engage_ratio = 1.0f;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "slip_engage_ratio"));
    cfg.slip_engage_ratio = 0.04f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "slip_engage_ratio"));

    cfg.slip_min_rpm = 0.0f;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "slip_min_rpm"));
    cfg.slip_min_rpm = 2001.0f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "slip_min_rpm"));

    cfg.slip_confirm_ms = 0; /* 0 = 立即锁，保留旧行为 */
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "slip_confirm_ms"));
    cfg.slip_confirm_ms = 60000;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "slip_confirm_ms"));
    cfg.slip_confirm_ms = 60001;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "slip_confirm_ms"));

    cfg.servo_sim_speed_us_s = 100;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "servo_sim_speed_us_s"));
    cfg.servo_sim_speed_us_s = 99;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "servo_sim_speed_us_s"));

    cfg.servo_mode = CFG_SERVO_MODE_MANUAL;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "servo_mode"));
    cfg.servo_mode = 2;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "servo_mode"));
}

/* 9. v3 打包往返：舵机字段全量保真，前后两组两档脉宽互不串位 */
static void test_pack_unpack_v3_roundtrip(void)
{
    cfg_params_t a, b;
    cfg_params_default(&a);
    a.servo_sim = false;
    a.servo_en[1] = false;
    a.servo_unlock_us[0] = 1450;
    a.servo_unlock_us[1] = 1550;
    a.servo_lock_us[0] = 2200;
    a.servo_lock_us[1] = 800; /* 后轴装反：锁定去下限那一端 */
    a.servo_mode = CFG_SERVO_MODE_MANUAL;
    a.servo_manual_us[0] = 1700;
    a.servo_manual_us[1] = 1300;
    a.slip_engage_ratio = 0.42f;
    a.slip_min_rpm = 25.0f;
    a.lock_hold_ms = 4500;
    a.lock_hold_max_ms = 12000;
    a.probe_window_ms = 2500;
    a.servo_sim_speed_us_s = 800;

    uint8_t blob[CFG_PARAMS_BLOB_SIZE];
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_pack(&a, blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_INT(CFG_PARAMS_BLOB_VERSION, blob[0]);
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, sizeof(blob), &b));

    TEST_ASSERT_EQUAL_INT(a.servo_sim, b.servo_sim);
    TEST_ASSERT_EQUAL_INT(a.servo_en[0], b.servo_en[0]);
    TEST_ASSERT_EQUAL_INT(a.servo_en[1], b.servo_en[1]);
    for (int i = 0; i < CFG_SERVO_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT(a.servo_unlock_us[i], b.servo_unlock_us[i]);
        TEST_ASSERT_EQUAL_INT(a.servo_lock_us[i], b.servo_lock_us[i]);
    }
    TEST_ASSERT_EQUAL_INT(a.servo_mode, b.servo_mode);
    TEST_ASSERT_EQUAL_INT(a.servo_manual_us[0], b.servo_manual_us[0]);
    TEST_ASSERT_EQUAL_INT(a.servo_manual_us[1], b.servo_manual_us[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, a.slip_engage_ratio, b.slip_engage_ratio);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, a.slip_min_rpm, b.slip_min_rpm);
    TEST_ASSERT_EQUAL_INT(a.lock_hold_ms, b.lock_hold_ms);
    TEST_ASSERT_EQUAL_INT(a.lock_hold_max_ms, b.lock_hold_max_ms);
    TEST_ASSERT_EQUAL_INT(a.probe_window_ms, b.probe_window_ms);
    TEST_ASSERT_EQUAL_INT(a.servo_sim_speed_us_s, b.servo_sim_speed_us_s);
}

/* 按一期（v1）布局手工拼一条 32 字节 blob。刻意不复用打包代码——
 * 迁移测试要的是一个独立于当前实现的"旧固件写下的字节流"。 */
static void build_v1_blob(uint8_t buf[32])
{
    memset(buf, 0, 32);
    buf[0] = 1; /* v1 版本号 */
    buf[1] = 6; /* magnets */
    uint32_t diam = 180;
    memcpy(buf + 2, &diam, 4);
    float alpha = 0.55f;
    memcpy(buf + 6, &alpha, 4);
    buf[10] = 0x05; /* 位图：轮 0、轮 2 启用 */
    buf[11] = 1;    /* sim_on */
    float sr[4] = {10.0f, 20.0f, 30.0f, 40.0f};
    memcpy(buf + 12, sr, 16);
    uint32_t deb = 25;
    memcpy(buf + 28, &deb, 4);
}

/* 10. v1 blob 迁移：旧字段照常解出，新字段取默认值而非零值（升级不丢配置） */
static void test_v1_blob_migrates(void)
{
    uint8_t v1[32];
    build_v1_blob(v1);

    cfg_params_t cfg;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(v1, sizeof(v1), &cfg));

    TEST_ASSERT_EQUAL_INT(6, cfg.magnets);
    TEST_ASSERT_EQUAL_INT(180, cfg.wheel_diam_mm);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.55f, cfg.alpha);
    TEST_ASSERT_TRUE(cfg.wheel_enabled[0]);
    TEST_ASSERT_FALSE(cfg.wheel_enabled[1]);
    TEST_ASSERT_TRUE(cfg.wheel_enabled[2]);
    TEST_ASSERT_FALSE(cfg.wheel_enabled[3]);
    TEST_ASSERT_TRUE(cfg.sim_on);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 30.0f, cfg.sim_rpm[2]);
    TEST_ASSERT_EQUAL_INT(25, cfg.debounce_ms);
    /* v8 字段取默认（前 2.0 / 后 1.0），不是零值 */
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, cfg.gear_ratio[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, cfg.gear_ratio[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, cfg.gear_ratio[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, cfg.gear_ratio[3]);

    cfg_params_t def;
    cfg_params_default(&def);
    for (int i = 0; i < CFG_SERVO_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT(def.servo_unlock_us[i], cfg.servo_unlock_us[i]);
        TEST_ASSERT_EQUAL_INT(def.servo_lock_us[i], cfg.servo_lock_us[i]);
    }
    TEST_ASSERT_EQUAL_INT(def.lock_hold_ms, cfg.lock_hold_ms);
    TEST_ASSERT_EQUAL_INT(def.lock_hold_max_ms, cfg.lock_hold_max_ms);
    TEST_ASSERT_EQUAL_INT(def.probe_window_ms, cfg.probe_window_ms);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, def.slip_engage_ratio, cfg.slip_engage_ratio);
    TEST_ASSERT_EQUAL_INT(def.servo_mode, cfg.servo_mode);
    TEST_ASSERT_TRUE(cfg.servo_sim);
}

/* 按二期（v2）布局手工拼一条 72 字节 blob：共享的 min/center/max + invert 位图。
 * 同样刻意不复用打包代码——要的是"旧固件写下的字节流"。 */
static void build_v2_blob(uint8_t buf[72])
{
    memset(buf, 0, 72);
    buf[0] = 2;    /* v2 版本号 */
    buf[32] = 1;   /* servo_sim */
    buf[33] = 0x03; /* 位图：两通道都使能 */
    buf[34] = (uint8_t)(CFG_SERVO_MODE_MANUAL | (0x02 << 4)); /* 低 4 位模式，高 4 位 invert */
    uint16_t min_us = 800, center_us = 1450, max_us = 2200;
    memcpy(buf + 35, &min_us, 2);
    memcpy(buf + 37, &center_us, 2);
    memcpy(buf + 39, &max_us, 2);
    uint16_t manual[2] = {1700, 1300};
    memcpy(buf + 41, manual, 4);
    float engage = 0.42f, min_rpm = 25.0f;
    memcpy(buf + 45, &engage, 4);
    memcpy(buf + 49, &min_rpm, 4);
    uint32_t hold = 4500, hold_max = 12000, probe = 2500, speed = 800;
    memcpy(buf + 53, &hold, 4);
    memcpy(buf + 57, &hold_max, 4);
    memcpy(buf + 61, &probe, 4);
    memcpy(buf + 65, &speed, 4);
}

/* 11. v2 blob 迁移成两档：旧的共享量程换算规则 = 中位作解锁档、
 * invert 决定锁定档去哪一端。换算前后行为必须逐位等价，升级不用重新标定。 */
static void test_v2_blob_migrates_to_two_detents(void)
{
    uint8_t v2[72];
    build_v2_blob(v2);

    cfg_params_t cfg;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(v2, sizeof(v2), &cfg));

    for (int i = 0; i < CFG_SERVO_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT(1450, cfg.servo_unlock_us[i]); /* 旧中位 */
    }
    TEST_ASSERT_EQUAL_INT(2200, cfg.servo_lock_us[0]); /* 未反向 → 去上限 */
    TEST_ASSERT_EQUAL_INT(800, cfg.servo_lock_us[1]);  /* 反向 → 去下限 */

    /* 同段其余字段照常解出，不受迁移影响 */
    TEST_ASSERT_EQUAL_INT(1700, cfg.servo_manual_us[0]);
    TEST_ASSERT_EQUAL_INT(1300, cfg.servo_manual_us[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.42f, cfg.slip_engage_ratio);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 25.0f, cfg.slip_min_rpm);
    TEST_ASSERT_EQUAL_INT(4500, cfg.lock_hold_ms);
    TEST_ASSERT_EQUAL_INT(12000, cfg.lock_hold_max_ms);
    TEST_ASSERT_EQUAL_INT(2500, cfg.probe_window_ms);
    TEST_ASSERT_EQUAL_INT(800, cfg.servo_sim_speed_us_s);
    TEST_ASSERT_EQUAL_INT(CFG_SERVO_MODE_MANUAL, cfg.servo_mode);
    TEST_ASSERT_TRUE(cfg.servo_sim);
    TEST_ASSERT_TRUE(cfg.servo_en[0]);
    TEST_ASSERT_TRUE(cfg.servo_en[1]);
}

/* 12. 长度不足与未知版本拒绝；各版旧 blob 的合法长度仍照收 */
static void test_unpack_rejects_bad_len_and_version(void)
{
    cfg_params_t cfg;
    uint8_t blob[CFG_PARAMS_BLOB_SIZE];
    cfg_params_default(&cfg);
    cfg_params_pack(&cfg, blob, sizeof(blob));

    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, CFG_PARAMS_BLOB_SIZE - 1, &cfg));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, 0, &cfg));

    blob[0] = 0;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_VERSION, cfg_params_unpack(blob, sizeof(blob), &cfg));
    blob[0] = 10; /* 比当前版本（v9）更新 → 认不出来，拒绝 */
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_VERSION, cfg_params_unpack(blob, sizeof(blob), &cfg));

    /* v1 版本号但只有 31 字节：残缺，拒绝 */
    blob[0] = 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, 31, &cfg));
    /* v1 版本号 + 32 字节：旧固件写下的正是这个形态，必须能解 */
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, 32, &cfg));

    /* v2 同理：71 字节残缺拒绝，72 字节照收 */
    blob[0] = 2;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, 71, &cfg));
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, 72, &cfg));

    /* v3：75 字节残缺拒绝，76 字节照收（遥控字段随后取默认） */
    blob[0] = 3;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, 75, &cfg));
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, 76, &cfg));

    /* v4：83 字节残缺拒绝，84 字节照收（摄像头字段随后取默认） */
    blob[0] = 4;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, 83, &cfg));
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, 84, &cfg));

    /* v5：91 字节残缺拒绝，92 字节照收（确认期字段随后取默认） */
    blob[0] = 5;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, 91, &cfg));
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, 92, &cfg));

    /* v6：95 字节残缺拒绝，96 字节照收 */
    blob[0] = 6;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, 95, &cfg));
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, 96, &cfg));

    /* v7：111 字节残缺拒绝，112 字节照收 */
    blob[0] = 7;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, 111, &cfg));
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, 112, &cfg));

    /* v8：127 字节残缺拒绝，128 字节照收（自控舵机字段随后取默认） */
    blob[0] = 8;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, 127, &cfg));
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, 128, &cfg));

    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(NULL, sizeof(blob), &cfg));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_unpack(blob, sizeof(blob), NULL));
}

/* 13. 打包缓冲不足与空指针 */
static void test_pack_guards(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);
    uint8_t blob[CFG_PARAMS_BLOB_SIZE];
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG,
                          cfg_params_pack(&cfg, blob, CFG_PARAMS_BLOB_SIZE - 1));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_pack(NULL, blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_pack(&cfg, NULL, sizeof(blob)));
}

/* 按三期（v3）布局手工拼一条 76 字节 blob：每通道两档脉宽。
 * 同样刻意不复用打包代码——要的是"旧固件写下的字节流"。 */
static void build_v3_blob(uint8_t buf[76])
{
    memset(buf, 0, 76);
    buf[0] = 3;     /* v3 版本号 */
    buf[32] = 0;    /* servo_sim = false（走 LEDC） */
    buf[33] = 0x01; /* 位图：只启用前轴 */
    buf[34] = CFG_SERVO_MODE_MANUAL;
    uint16_t unlock[2] = {1450, 1550};
    uint16_t lock[2] = {2200, 800};
    uint16_t manual[2] = {1700, 1300};
    memcpy(buf + 35, unlock, 4);
    memcpy(buf + 39, lock, 4);
    memcpy(buf + 43, manual, 4);
    float engage = 0.42f, min_rpm = 25.0f;
    memcpy(buf + 47, &engage, 4);
    memcpy(buf + 51, &min_rpm, 4);
    uint32_t hold = 4500, hold_max = 12000, probe = 2500, speed = 800;
    memcpy(buf + 55, &hold, 4);
    memcpy(buf + 59, &hold_max, 4);
    memcpy(buf + 63, &probe, 4);
    memcpy(buf + 67, &speed, 4);
}

/* 14. v3 blob 迁移：舵机字段原样解出，遥控字段取默认（升级不丢配置也不误开遥控） */
static void test_v3_blob_migrates(void)
{
    uint8_t v3[76];
    build_v3_blob(v3);

    cfg_params_t cfg;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(v3, sizeof(v3), &cfg));

    TEST_ASSERT_EQUAL_INT(1450, cfg.servo_unlock_us[0]);
    TEST_ASSERT_EQUAL_INT(1550, cfg.servo_unlock_us[1]);
    TEST_ASSERT_EQUAL_INT(2200, cfg.servo_lock_us[0]);
    TEST_ASSERT_EQUAL_INT(800, cfg.servo_lock_us[1]);
    TEST_ASSERT_EQUAL_INT(1700, cfg.servo_manual_us[0]);
    TEST_ASSERT_EQUAL_INT(CFG_SERVO_MODE_MANUAL, cfg.servo_mode);
    TEST_ASSERT_FALSE(cfg.servo_sim);
    TEST_ASSERT_TRUE(cfg.servo_en[0]);
    TEST_ASSERT_FALSE(cfg.servo_en[1]);

    cfg_params_t def;
    cfg_params_default(&def);
    TEST_ASSERT_EQUAL_INT(def.rc_sim, cfg.rc_sim);
    for (int i = 0; i < CFG_RC_CH_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT(def.rc_sim_us[i], cfg.rc_sim_us[i]);
    }
}

/* 15. 遥控字段默认值：模拟关，模式通道落在自动区 */
static void test_rc_defaults(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);
    TEST_ASSERT_FALSE(cfg.rc_sim);
    TEST_ASSERT_EQUAL_INT(1000, cfg.rc_sim_us[0]); /* 自动区：开模拟不改现状 */
    TEST_ASSERT_EQUAL_INT(1500, cfg.rc_sim_us[1]);
    TEST_ASSERT_EQUAL_INT(1500, cfg.rc_sim_us[2]);
}

/* 16. 三路模拟脉宽逐元素判边界（与舵机脉宽同量程） */
static void test_rc_sim_us_bounds(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);

    cfg.rc_sim_us[0] = CFG_SERVO_US_MIN;
    cfg.rc_sim_us[1] = CFG_SERVO_US_MAX;
    cfg.rc_sim_us[2] = 1500;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "rc_sim_us"));

    cfg.rc_sim_us[2] = CFG_SERVO_US_MIN - 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "rc_sim_us"));
    cfg.rc_sim_us[2] = CFG_SERVO_US_MAX + 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "rc_sim_us"));
    cfg.rc_sim_us[2] = 1500;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "rc_sim_us"));
}

/* 17. v4 往返：遥控三路互不串位，v3 段字段同时保真 */
static void test_pack_unpack_v4_roundtrip(void)
{
    cfg_params_t a, b;
    cfg_params_default(&a);
    a.rc_sim = true;
    a.rc_sim_us[0] = 1750;
    a.rc_sim_us[1] = 1200;
    a.rc_sim_us[2] = 2400;
    a.servo_lock_us[1] = 900;
    a.lock_hold_ms = 4500;

    uint8_t blob[CFG_PARAMS_BLOB_SIZE];
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_pack(&a, blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_INT(CFG_PARAMS_BLOB_VERSION, blob[0]);
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, sizeof(blob), &b));

    TEST_ASSERT_TRUE(b.rc_sim);
    TEST_ASSERT_EQUAL_INT(1750, b.rc_sim_us[0]);
    TEST_ASSERT_EQUAL_INT(1200, b.rc_sim_us[1]);
    TEST_ASSERT_EQUAL_INT(2400, b.rc_sim_us[2]);
    /* v3 段跟着一起保真：新段没有挤掉旧段的偏移 */
    TEST_ASSERT_EQUAL_INT(900, b.servo_lock_us[1]);
    TEST_ASSERT_EQUAL_INT(4500, b.lock_hold_ms);
}

/* 18. 摄像头默认值：按需启动、QVGA、quality 12、15fps、叠加全开 */
static void test_cam_defaults(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);
    TEST_ASSERT_EQUAL_INT(CFG_CAM_POLICY_ON_DEMAND, cfg.cam_policy);
    TEST_ASSERT_EQUAL_INT(CFG_CAM_RES_QVGA, cfg.cam_res);
    TEST_ASSERT_EQUAL_INT(12, cfg.cam_quality);
    TEST_ASSERT_EQUAL_INT(15, cfg.cam_fps_cap);
    TEST_ASSERT_EQUAL_INT(CFG_CAM_OVERLAY_ALL, cfg.overlay_mask);
}

/* 19. 摄像头字段边界：策略/分辨率枚举、画质与帧率范围、叠加位图未知位 */
static void test_cam_bounds(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);

    for (uint32_t p = 0; p <= CFG_CAM_POLICY_ALWAYS; p++) {
        cfg.cam_policy = p;
        TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "cam_policy"));
    }
    cfg.cam_policy = CFG_CAM_POLICY_ALWAYS + 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "cam_policy"));

    for (uint32_t r = 0; r <= CFG_CAM_RES_SVGA; r++) {
        cfg.cam_res = r;
        TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "cam_res"));
    }
    cfg.cam_res = CFG_CAM_RES_SVGA + 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "cam_res"));

    cfg.cam_quality = CFG_CAM_QUALITY_MIN;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "cam_quality"));
    cfg.cam_quality = CFG_CAM_QUALITY_MAX;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "cam_quality"));
    cfg.cam_quality = CFG_CAM_QUALITY_MIN - 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "cam_quality"));
    cfg.cam_quality = CFG_CAM_QUALITY_MAX + 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "cam_quality"));

    cfg.cam_fps_cap = CFG_CAM_FPS_MIN;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "cam_fps_cap"));
    cfg.cam_fps_cap = CFG_CAM_FPS_MAX;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "cam_fps_cap"));
    cfg.cam_fps_cap = CFG_CAM_FPS_MIN - 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "cam_fps_cap"));
    cfg.cam_fps_cap = CFG_CAM_FPS_MAX + 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "cam_fps_cap"));

    cfg.overlay_mask = 0;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "overlay_mask"));
    cfg.overlay_mask = CFG_CAM_OVERLAY_ALL;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "overlay_mask"));
    cfg.overlay_mask = 1u << 4; /* 未定义的第五位 */
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "overlay_mask"));
    cfg.overlay_mask = 0x80000000u;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "overlay_mask"));
}

/* 20. v5 往返：摄像头字段与前面各段全部保真，新段不挤旧偏移 */
static void test_pack_unpack_v5_roundtrip(void)
{
    cfg_params_t a, b;
    cfg_params_default(&a);
    a.cam_policy = CFG_CAM_POLICY_ALWAYS;
    a.cam_res = CFG_CAM_RES_SVGA;
    a.cam_quality = 7;
    a.cam_fps_cap = 22;
    a.overlay_mask = CFG_CAM_OVERLAY_WHEELS | CFG_CAM_OVERLAY_SYS;
    a.rc_sim = true;
    a.rc_sim_us[2] = 2100;
    a.servo_lock_us[1] = 900;
    a.slip_confirm_ms = 4500;

    uint8_t blob[CFG_PARAMS_BLOB_SIZE];
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_pack(&a, blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_INT(CFG_PARAMS_BLOB_VERSION, blob[0]);
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, sizeof(blob), &b));

    TEST_ASSERT_EQUAL_INT(a.cam_policy, b.cam_policy);
    TEST_ASSERT_EQUAL_INT(a.cam_res, b.cam_res);
    TEST_ASSERT_EQUAL_INT(a.cam_quality, b.cam_quality);
    TEST_ASSERT_EQUAL_INT(a.cam_fps_cap, b.cam_fps_cap);
    TEST_ASSERT_EQUAL_INT(a.overlay_mask, b.overlay_mask);
    TEST_ASSERT_TRUE(b.rc_sim);
    TEST_ASSERT_EQUAL_INT(2100, b.rc_sim_us[2]);
    TEST_ASSERT_EQUAL_INT(900, b.servo_lock_us[1]);
    TEST_ASSERT_EQUAL_INT(4500, b.slip_confirm_ms);
}

/* 按四期（v4）布局手工拼一条 84 字节 blob：遥控段照旧，尾部没有摄像头段。
 * 同样不复用打包代码，模拟旧固件写下的真实字节流。 */
static void build_v4_blob(uint8_t buf[84])
{
    memset(buf, 0, 84);
    buf[0] = 4;     /* v4 版本号 */
    buf[32] = 1;    /* servo_sim */
    buf[33] = 0x03; /* 两轴使能 */
    buf[34] = CFG_SERVO_MODE_AUTO;
    uint16_t unlock[2] = {1500, 1500};
    uint16_t lock[2] = {2000, 2000};
    uint16_t manual[2] = {1500, 1500};
    memcpy(buf + 35, unlock, 4);
    memcpy(buf + 39, lock, 4);
    memcpy(buf + 43, manual, 4);
    float engage = 0.30f, min_rpm = 10.0f;
    memcpy(buf + 47, &engage, 4);
    memcpy(buf + 51, &min_rpm, 4);
    uint32_t hold = 3000, hold_max = 30000, probe = 2000, speed = 3000;
    memcpy(buf + 55, &hold, 4);
    memcpy(buf + 59, &hold_max, 4);
    memcpy(buf + 63, &probe, 4);
    memcpy(buf + 67, &speed, 4);
    buf[76] = 1; /* rc_sim */
    uint16_t sim[3] = {1000, 1600, 1400};
    memcpy(buf + 77, sim, 6);
}

/* 21. v4 blob 迁移：旧字段原样解出，摄像头字段取默认（按需、QVGA、12、15、全开） */
static void test_v4_blob_migrates_to_camera_defaults(void)
{
    uint8_t v4[84];
    build_v4_blob(v4);

    cfg_params_t cfg;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(v4, sizeof(v4), &cfg));

    TEST_ASSERT_TRUE(cfg.rc_sim);
    TEST_ASSERT_EQUAL_INT(1000, cfg.rc_sim_us[0]);
    TEST_ASSERT_EQUAL_INT(1600, cfg.rc_sim_us[1]);
    TEST_ASSERT_EQUAL_INT(1400, cfg.rc_sim_us[2]);
    TEST_ASSERT_EQUAL_INT(2000, cfg.servo_lock_us[0]);

    cfg_params_t def;
    cfg_params_default(&def);
    TEST_ASSERT_EQUAL_INT(def.cam_policy, cfg.cam_policy);
    TEST_ASSERT_EQUAL_INT(def.cam_res, cfg.cam_res);
    TEST_ASSERT_EQUAL_INT(def.cam_quality, cfg.cam_quality);
    TEST_ASSERT_EQUAL_INT(def.cam_fps_cap, cfg.cam_fps_cap);
    TEST_ASSERT_EQUAL_INT(def.overlay_mask, cfg.overlay_mask);
    TEST_ASSERT_EQUAL_INT(def.slip_confirm_ms, cfg.slip_confirm_ms);
}

/* 按五期（v5）布局手工拼一条 92 字节 blob：尾部是摄像头段，没有确认期字段。
 * 同样不复用打包代码，模拟旧固件写下的真实字节流。 */
static void build_v5_blob(uint8_t buf[92])
{
    memset(buf, 0, 92);
    buf[0] = 5;     /* v5 版本号 */
    buf[32] = 1;    /* servo_sim */
    buf[33] = 0x03; /* 两轴使能 */
    buf[34] = CFG_SERVO_MODE_AUTO;
    uint16_t unlock[2] = {1500, 1500};
    uint16_t lock[2] = {2000, 2000};
    uint16_t manual[2] = {1500, 1500};
    memcpy(buf + 35, unlock, 4);
    memcpy(buf + 39, lock, 4);
    memcpy(buf + 43, manual, 4);
    float engage = 0.30f, min_rpm = 10.0f;
    memcpy(buf + 47, &engage, 4);
    memcpy(buf + 51, &min_rpm, 4);
    uint32_t hold = 3000, hold_max = 30000, probe = 2000, speed = 3000;
    memcpy(buf + 55, &hold, 4);
    memcpy(buf + 59, &hold_max, 4);
    memcpy(buf + 63, &probe, 4);
    memcpy(buf + 67, &speed, 4);
    buf[76] = 1; /* rc_sim */
    uint16_t sim[3] = {1000, 1600, 1400};
    memcpy(buf + 77, sim, 6);
    buf[84] = CFG_CAM_POLICY_ALWAYS;
    buf[85] = CFG_CAM_RES_SVGA;
    buf[86] = 7;
    buf[87] = 22;
    uint32_t overlay = CFG_CAM_OVERLAY_WHEELS | CFG_CAM_OVERLAY_SYS;
    memcpy(buf + 88, &overlay, 4);
}

/* 22. v5 blob 迁移：摄像头字段原样解出，确认期取默认 3000ms 而不是 0（0=立即锁） */
static void test_v5_blob_migrates_to_default_confirm(void)
{
    uint8_t v5[92];
    build_v5_blob(v5);

    cfg_params_t cfg;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(v5, sizeof(v5), &cfg));

    TEST_ASSERT_EQUAL_INT(CFG_CAM_POLICY_ALWAYS, cfg.cam_policy);
    TEST_ASSERT_EQUAL_INT(CFG_CAM_RES_SVGA, cfg.cam_res);
    TEST_ASSERT_EQUAL_INT(7, cfg.cam_quality);
    TEST_ASSERT_EQUAL_INT(22, cfg.cam_fps_cap);
    TEST_ASSERT_EQUAL_INT(CFG_CAM_OVERLAY_WHEELS | CFG_CAM_OVERLAY_SYS, cfg.overlay_mask);
    TEST_ASSERT_TRUE(cfg.rc_sim);
    TEST_ASSERT_EQUAL_INT(1400, cfg.rc_sim_us[2]);

    cfg_params_t def;
    cfg_params_default(&def);
    TEST_ASSERT_EQUAL_INT(3000, cfg.slip_confirm_ms);
    TEST_ASSERT_EQUAL_INT(def.slip_confirm_ms, cfg.slip_confirm_ms);
}

/* 23. 打牙防护闸门默认值：车速 60、速差 40、稳定期 300ms、手动闸门开 */
static void test_gate_defaults(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 60.0f, cfg.lock_max_speed_rpm);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 40.0f, cfg.lock_max_delta_rpm);
    TEST_ASSERT_EQUAL_INT(300, cfg.lock_sync_stable_ms);
    TEST_ASSERT_TRUE(cfg.manual_gate_enable);
}

/* 24. 闸门字段边界：两闸门 0~2000（0 = 永不满足，调试位），稳定期 0~5000（0 = 立即） */
static void test_gate_bounds(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);

    cfg.lock_max_speed_rpm = 0.0f;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "lock_max_speed_rpm"));
    cfg.lock_max_speed_rpm = 2000.0f;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "lock_max_speed_rpm"));
    cfg.lock_max_speed_rpm = -0.5f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "lock_max_speed_rpm"));
    cfg.lock_max_speed_rpm = 2000.5f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "lock_max_speed_rpm"));

    cfg.lock_max_delta_rpm = 0.0f;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "lock_max_delta_rpm"));
    cfg.lock_max_delta_rpm = 2000.0f;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "lock_max_delta_rpm"));
    cfg.lock_max_delta_rpm = -1.0f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "lock_max_delta_rpm"));
    cfg.lock_max_delta_rpm = 2001.0f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "lock_max_delta_rpm"));

    cfg.lock_sync_stable_ms = 0;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "lock_sync_stable_ms"));
    cfg.lock_sync_stable_ms = 5000;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "lock_sync_stable_ms"));
    cfg.lock_sync_stable_ms = 5001;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "lock_sync_stable_ms"));
}

/* 25. v7 往返：闸门三字段与手动开关全量保真，前面各段字段不串位 */
static void test_pack_unpack_v7_roundtrip(void)
{
    cfg_params_t a, b;
    cfg_params_default(&a);
    a.lock_max_speed_rpm = 120.5f;
    a.lock_max_delta_rpm = 35.0f;
    a.lock_sync_stable_ms = 450;
    a.manual_gate_enable = false;
    a.slip_confirm_ms = 2500;
    a.servo_lock_us[1] = 900;

    uint8_t blob[CFG_PARAMS_BLOB_SIZE];
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_pack(&a, blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_INT(CFG_PARAMS_BLOB_VERSION, blob[0]);
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, sizeof(blob), &b));

    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 120.5f, b.lock_max_speed_rpm);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 35.0f, b.lock_max_delta_rpm);
    TEST_ASSERT_EQUAL_INT(450, b.lock_sync_stable_ms);
    TEST_ASSERT_FALSE(b.manual_gate_enable);
    TEST_ASSERT_EQUAL_INT(2500, b.slip_confirm_ms);
    TEST_ASSERT_EQUAL_INT(900, b.servo_lock_us[1]);
}

/* 按六期（v6）布局手工拼一条 96 字节 blob：尾部是确认期字段，没有闸门段。
 * 同样不复用打包代码，模拟旧固件写下的真实字节流。 */
static void build_v6_blob(uint8_t buf[96])
{
    memset(buf, 0, 96);
    buf[0] = 6;     /* v6 版本号 */
    buf[32] = 1;    /* servo_sim */
    buf[33] = 0x03; /* 两轴使能 */
    buf[34] = CFG_SERVO_MODE_AUTO;
    uint16_t unlock[2] = {1500, 1500};
    uint16_t lock[2] = {2000, 2000};
    uint16_t manual[2] = {1500, 1500};
    memcpy(buf + 35, unlock, 4);
    memcpy(buf + 39, lock, 4);
    memcpy(buf + 43, manual, 4);
    float engage = 0.30f, min_rpm = 10.0f;
    memcpy(buf + 47, &engage, 4);
    memcpy(buf + 51, &min_rpm, 4);
    uint32_t hold = 3000, hold_max = 30000, probe = 2000, speed = 3000;
    memcpy(buf + 55, &hold, 4);
    memcpy(buf + 59, &hold_max, 4);
    memcpy(buf + 63, &probe, 4);
    memcpy(buf + 67, &speed, 4);
    buf[76] = 1; /* rc_sim */
    uint16_t sim[3] = {1000, 1600, 1400};
    memcpy(buf + 77, sim, 6);
    buf[84] = CFG_CAM_POLICY_ALWAYS;
    buf[85] = CFG_CAM_RES_SVGA;
    buf[86] = 7;
    buf[87] = 22;
    uint32_t overlay = CFG_CAM_OVERLAY_WHEELS | CFG_CAM_OVERLAY_SYS;
    memcpy(buf + 88, &overlay, 4);
    uint32_t confirm = 2500;
    memcpy(buf + 92, &confirm, 4);
}

/* 26. v6 blob 迁移：确认期原样解出，闸门三字段与手动开关取默认（升级不丢旧配置） */
static void test_v6_blob_migrates_to_gate_defaults(void)
{
    uint8_t v6[96];
    build_v6_blob(v6);

    cfg_params_t cfg;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(v6, sizeof(v6), &cfg));

    TEST_ASSERT_EQUAL_INT(2500, cfg.slip_confirm_ms);
    TEST_ASSERT_EQUAL_INT(2000, cfg.servo_lock_us[0]);
    TEST_ASSERT_EQUAL_INT(CFG_CAM_POLICY_ALWAYS, cfg.cam_policy);
    TEST_ASSERT_EQUAL_INT(1400, cfg.rc_sim_us[2]);

    cfg_params_t def;
    cfg_params_default(&def);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, def.lock_max_speed_rpm, cfg.lock_max_speed_rpm);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, def.lock_max_delta_rpm, cfg.lock_max_delta_rpm);
    TEST_ASSERT_EQUAL_INT(def.lock_sync_stable_ms, cfg.lock_sync_stable_ms);
    TEST_ASSERT_EQUAL_INT(def.manual_gate_enable, cfg.manual_gate_enable);
}

/* 27. 自控舵机默认值：走 LEDC、不反转、中立位 1500 */
static void test_servo_auto_defaults(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);
    TEST_ASSERT_FALSE(cfg.servo_auto_sim);
    for (int i = 0; i < CFG_SERVO_AUTO_COUNT; i++) {
        TEST_ASSERT_FALSE(cfg.servo_auto_invert[i]);
        TEST_ASSERT_EQUAL_INT(1500, cfg.servo_auto_neutral_us[i]);
    }
}

/* 28. 中立位边界 1000~2000 逐通道判：一路越界不掩盖另一路的合法值 */
static void test_servo_auto_bounds(void)
{
    cfg_params_t cfg;
    cfg_params_default(&cfg);

    cfg.servo_auto_neutral_us[0] = CFG_SERVO_AUTO_US_MIN;
    cfg.servo_auto_neutral_us[1] = CFG_SERVO_AUTO_US_MAX;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "servo_auto_neutral_us"));

    cfg.servo_auto_neutral_us[1] = CFG_SERVO_AUTO_US_MIN - 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "servo_auto_neutral_us"));
    cfg.servo_auto_neutral_us[1] = 1500;
    cfg.servo_auto_neutral_us[0] = CFG_SERVO_AUTO_US_MAX + 1;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, cfg_params_validate(&cfg, "servo_auto_neutral_us"));
    cfg.servo_auto_neutral_us[0] = 1500;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_validate(&cfg, "servo_auto_neutral_us"));
}

/* 29. v9 往返：自控舵机三组字段保真，前面各段不串位 */
static void test_pack_unpack_v9_roundtrip(void)
{
    cfg_params_t a, b;
    cfg_params_default(&a);
    a.servo_auto_sim = true;
    a.servo_auto_invert[0] = true;
    a.servo_auto_invert[1] = false;
    a.servo_auto_neutral_us[0] = 1430;
    a.servo_auto_neutral_us[1] = 1620;
    a.gear_ratio[2] = 1.5f;
    a.servo_lock_us[1] = 900;

    uint8_t blob[CFG_PARAMS_BLOB_SIZE];
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_pack(&a, blob, sizeof(blob)));
    TEST_ASSERT_EQUAL_INT(CFG_PARAMS_BLOB_VERSION, blob[0]);
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(blob, sizeof(blob), &b));

    TEST_ASSERT_TRUE(b.servo_auto_sim);
    TEST_ASSERT_TRUE(b.servo_auto_invert[0]);
    TEST_ASSERT_FALSE(b.servo_auto_invert[1]);
    TEST_ASSERT_EQUAL_INT(1430, b.servo_auto_neutral_us[0]);
    TEST_ASSERT_EQUAL_INT(1620, b.servo_auto_neutral_us[1]);
    /* 旧段跟着一起保真：新段没有挤掉旧段的偏移 */
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.5f, b.gear_ratio[2]);
    TEST_ASSERT_EQUAL_INT(900, b.servo_lock_us[1]);
}

/* 按八期（v8）布局手工拼一条 128 字节 blob：尾部是齿轮比，没有自控舵机段。
 * 同样不复用打包代码，模拟旧固件写下的真实字节流。 */
static void build_v8_blob(uint8_t buf[128])
{
    memset(buf, 0, 128);
    buf[0] = 8;     /* v8 版本号 */
    buf[32] = 1;    /* servo_sim */
    buf[33] = 0x03; /* 两轴使能 */
    buf[34] = CFG_SERVO_MODE_AUTO;
    uint16_t unlock[2] = {1500, 1500};
    uint16_t lock[2] = {2000, 2000};
    uint16_t manual[2] = {1500, 1500};
    memcpy(buf + 35, unlock, 4);
    memcpy(buf + 39, lock, 4);
    memcpy(buf + 43, manual, 4);
    float engage = 0.30f, min_rpm = 10.0f;
    memcpy(buf + 47, &engage, 4);
    memcpy(buf + 51, &min_rpm, 4);
    uint32_t hold = 3000, hold_max = 30000, probe = 2000, speed = 3000;
    memcpy(buf + 55, &hold, 4);
    memcpy(buf + 59, &hold_max, 4);
    memcpy(buf + 63, &probe, 4);
    memcpy(buf + 67, &speed, 4);
    buf[76] = 0; /* rc_sim */
    uint16_t sim[3] = {1000, 1500, 1500};
    memcpy(buf + 77, sim, 6);
    buf[84] = CFG_CAM_POLICY_ON_DEMAND;
    buf[85] = CFG_CAM_RES_QVGA;
    buf[86] = 12;
    buf[87] = 15;
    uint32_t overlay = CFG_CAM_OVERLAY_ALL;
    memcpy(buf + 88, &overlay, 4);
    uint32_t confirm = 3000;
    memcpy(buf + 92, &confirm, 4);
    float gate_speed = 60.0f, gate_delta = 40.0f;
    memcpy(buf + 96, &gate_speed, 4);
    memcpy(buf + 100, &gate_delta, 4);
    uint32_t stable = 300;
    memcpy(buf + 104, &stable, 4);
    buf[108] = 1; /* manual_gate_enable */
    float gear[4] = {2.0f, 2.0f, 1.0f, 1.0f};
    memcpy(buf + 112, gear, 16);
}

/* 30. v8 blob 迁移：旧字段原样解出，自控舵机取默认（LEDC、不反转、1500） */
static void test_v8_blob_migrates_to_auto_defaults(void)
{
    uint8_t v8[128];
    build_v8_blob(v8);

    cfg_params_t cfg;
    TEST_ASSERT_EQUAL_INT(ESP_OK, cfg_params_unpack(v8, sizeof(v8), &cfg));

    TEST_ASSERT_EQUAL_INT(2000, cfg.servo_lock_us[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f, cfg.gear_ratio[2]);

    cfg_params_t def;
    cfg_params_default(&def);
    TEST_ASSERT_EQUAL_INT(def.servo_auto_sim, cfg.servo_auto_sim);
    for (int i = 0; i < CFG_SERVO_AUTO_COUNT; i++) {
        TEST_ASSERT_EQUAL_INT(def.servo_auto_invert[i], cfg.servo_auto_invert[i]);
        TEST_ASSERT_EQUAL_INT(def.servo_auto_neutral_us[i], cfg.servo_auto_neutral_us[i]);
    }
}

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_defaults, "test_defaults", __LINE__);
    UnityDefaultTestRun(test_bounds, "test_bounds", __LINE__);
    UnityDefaultTestRun(test_per_field_validation, "test_per_field_validation", __LINE__);
    UnityDefaultTestRun(test_pack_unpack_roundtrip, "test_pack_unpack_roundtrip", __LINE__);
    UnityDefaultTestRun(test_blob_version_field, "test_blob_version_field", __LINE__);
    UnityDefaultTestRun(test_servo_defaults, "test_servo_defaults", __LINE__);
    UnityDefaultTestRun(test_servo_pulse_bounds, "test_servo_pulse_bounds", __LINE__);
    UnityDefaultTestRun(test_lock_policy_bounds, "test_lock_policy_bounds", __LINE__);
    UnityDefaultTestRun(test_pack_unpack_v3_roundtrip, "test_pack_unpack_v3_roundtrip", __LINE__);
    UnityDefaultTestRun(test_v1_blob_migrates, "test_v1_blob_migrates", __LINE__);
    UnityDefaultTestRun(test_v2_blob_migrates_to_two_detents, "test_v2_blob_migrates_to_two_detents", __LINE__);
    UnityDefaultTestRun(test_v3_blob_migrates, "test_v3_blob_migrates", __LINE__);
    UnityDefaultTestRun(test_rc_defaults, "test_rc_defaults", __LINE__);
    UnityDefaultTestRun(test_rc_sim_us_bounds, "test_rc_sim_us_bounds", __LINE__);
    UnityDefaultTestRun(test_pack_unpack_v4_roundtrip, "test_pack_unpack_v4_roundtrip", __LINE__);
    UnityDefaultTestRun(test_cam_defaults, "test_cam_defaults", __LINE__);
    UnityDefaultTestRun(test_cam_bounds, "test_cam_bounds", __LINE__);
    UnityDefaultTestRun(test_pack_unpack_v5_roundtrip, "test_pack_unpack_v5_roundtrip", __LINE__);
    UnityDefaultTestRun(test_v4_blob_migrates_to_camera_defaults, "test_v4_blob_migrates_to_camera_defaults", __LINE__);
    UnityDefaultTestRun(test_v5_blob_migrates_to_default_confirm, "test_v5_blob_migrates_to_default_confirm", __LINE__);
    UnityDefaultTestRun(test_unpack_rejects_bad_len_and_version, "test_unpack_rejects_bad_len_and_version", __LINE__);
    UnityDefaultTestRun(test_gate_defaults, "test_gate_defaults", __LINE__);
    UnityDefaultTestRun(test_gate_bounds, "test_gate_bounds", __LINE__);
    UnityDefaultTestRun(test_pack_unpack_v7_roundtrip, "test_pack_unpack_v7_roundtrip", __LINE__);
    UnityDefaultTestRun(test_v6_blob_migrates_to_gate_defaults, "test_v6_blob_migrates_to_gate_defaults", __LINE__);
    UnityDefaultTestRun(test_servo_auto_defaults, "test_servo_auto_defaults", __LINE__);
    UnityDefaultTestRun(test_servo_auto_bounds, "test_servo_auto_bounds", __LINE__);
    UnityDefaultTestRun(test_pack_unpack_v9_roundtrip, "test_pack_unpack_v9_roundtrip", __LINE__);
    UnityDefaultTestRun(test_v8_blob_migrates_to_auto_defaults, "test_v8_blob_migrates_to_auto_defaults", __LINE__);
    UnityDefaultTestRun(test_pack_guards, "test_pack_guards", __LINE__);
)
