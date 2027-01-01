/* ui_render 单测：黄蓝双色屏布局分区（四角轮速/模式/车速/差速/底部提示/
 * 断开标记/开机小页面）出图。 */
#include <string.h>

#include "unity.h"
#include "unity_runner.h"
#include "ui_render.h"

void setUp(void) {}
void tearDown(void) {}

static int count_pixels(const uint8_t fb[UI_FB_SIZE], int x0, int y0,
                        int x1, int y1)
{
    int n = 0;
    for (int y = y0; y <= y1; y++) {
        for (int x = x0; x <= x1; x++) {
            if (ui_fb_get_pixel(fb, x, y)) {
                n++;
            }
        }
    }
    return n;
}

static ui_view_t view_ok(void)
{
    ui_view_t v;
    memset(&v, 0, sizeof(v));
    v.speed_valid = true;
    v.speed_kmh = 42.0f;
    v.mode_valid = true;
    v.mode_auto = true;
    v.phase[0] = TELEM_PHASE_LOCKED;
    v.phase[1] = TELEM_PHASE_IDLE;
    v.phase_en[0] = true;
    v.phase_en[1] = true;
    return v;
}

static int max_lit_x(const uint8_t fb[UI_FB_SIZE], int y0, int y1)
{
    int mx = -1;
    for (int y = y0; y <= y1; y++) {
        for (int x = 0; x < UI_FB_W; x++) {
            if (ui_fb_get_pixel(fb, x, y) && x > mx) {
                mx = x;
            }
        }
    }
    return mx;
}

static int min_lit_x(const uint8_t fb[UI_FB_SIZE], int x0, int x1,
                     int y0, int y1)
{
    int mn = -1;
    for (int y = y0; y <= y1; y++) {
        for (int x = x0; x <= x1; x++) {
            if (ui_fb_get_pixel(fb, x, y) && (mn < 0 || x < mn)) {
                mn = x;
            }
        }
    }
    return mn;
}

static void test_main_layout(void)
{
    static uint8_t fb[UI_FB_SIZE];
    ui_view_t v = view_ok();
    ui_render_main(&v, fb);

    /* 中上模式行居中画在黄色区 y=8..14："MODE AUTO" 宽 53px，x=37..89 */
    TEST_ASSERT_EQUAL_INT(37, min_lit_x(fb, 0, UI_FB_W - 1, 8, 14));
    TEST_ASSERT_EQUAL_INT(89, max_lit_x(fb, 8, 14));
    TEST_ASSERT_TRUE(count_pixels(fb, 37, 8, 89, 14) > 50);

    /* 中央车速块：42 加 km/h 整体水平居中，墨迹 x=34..93、落在蓝色区 y=17..37 */
    TEST_ASSERT_EQUAL_INT(34, min_lit_x(fb, 0, UI_FB_W - 1, 17, 37));
    TEST_ASSERT_EQUAL_INT(93, max_lit_x(fb, 17, 37));
    TEST_ASSERT_TRUE(count_pixels(fb, 34, 17, 66, 37) > 50); /* 数字 */
    TEST_ASSERT_TRUE(count_pixels(fb, 71, 31, 93, 37) > 5);  /* 单位 */

    /* 中下差速行居中："F: LOCK" x=43..83，"R: UNLOCK" x=37..89 */
    TEST_ASSERT_EQUAL_INT(43, min_lit_x(fb, 0, UI_FB_W - 1, 40, 46));
    TEST_ASSERT_EQUAL_INT(83, max_lit_x(fb, 40, 46));
    TEST_ASSERT_EQUAL_INT(37, min_lit_x(fb, 0, UI_FB_W - 1, 49, 55));
    TEST_ASSERT_EQUAL_INT(89, max_lit_x(fb, 49, 55));
}

static void test_main_yellow_blue_gap(void)
{
    static uint8_t fb[UI_FB_SIZE];
    ui_view_t v = view_ok();
    ui_render_main(&v, fb);

    /* y=15、y=16 是黄蓝分界隔离带，两行整行无像素 */
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb, 0, 15, 127, 15));
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb, 0, 16, 127, 16));
    /* 黄色区内容（四角上轮速 + 模式行）只到 y=14 */
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 0, 127, 14) > 50);
    /* 车速大字完全落在蓝色区 y=17..37 */
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 17, 127, 37) > 50);
}

/* 分别启用一个轮时，变化像素只落在对应角落，其余区域保持不变；
 * 禁用轮仍画 "--" 出图 */
static void test_main_corner_wheels_map(void)
{
    static const int rx0[TELEM_WHEEL_COUNT] = {0, 87, 0, 87};
    static const int rx1[TELEM_WHEEL_COUNT] = {40, 127, 40, 127};
    static const int ry0[TELEM_WHEEL_COUNT] = {0, 0, 57, 57};
    static const int ry1[TELEM_WHEEL_COUNT] = {6, 6, 63, 63};
    static uint8_t fb_base[UI_FB_SIZE], fb[UI_FB_SIZE];

    ui_view_t v = view_ok(); /* 四轮默认禁用 */
    ui_render_main(&v, fb_base);

    /* 禁用轮显示 "--"，四个角落都出图 */
    for (int i = 0; i < TELEM_WHEEL_COUNT; i++) {
        TEST_ASSERT_TRUE(count_pixels(fb_base, rx0[i], ry0[i],
                                      rx1[i], ry1[i]) > 5);
    }

    for (int i = 0; i < TELEM_WHEEL_COUNT; i++) {
        v = view_ok();
        v.wheel_en[i] = true;
        v.wheel_rpm[i] = 123.0f;
        ui_render_main(&v, fb);

        int changed = 0;
        for (int y = 0; y < UI_FB_H; y++) {
            for (int x = 0; x < UI_FB_W; x++) {
                if (ui_fb_get_pixel(fb_base, x, y) !=
                    ui_fb_get_pixel(fb, x, y)) {
                    changed++;
                    TEST_ASSERT_TRUE(x >= rx0[i] && x <= rx1[i] &&
                                     y >= ry0[i] && y <= ry1[i]);
                }
            }
        }
        TEST_ASSERT_TRUE(changed > 0); /* 启用后与 "--" 不同 */
    }
}

static void test_main_no_speed_shows_dash(void)
{
    static uint8_t fb[UI_FB_SIZE];
    ui_view_t v = view_ok();
    v.speed_valid = false;
    ui_render_main(&v, fb);
    /* "--" 字模也出图，但像素量明显少于三位数字 */
    int dashes = count_pixels(fb, 34, 17, 66, 37);
    TEST_ASSERT_TRUE(dashes > 10);

    v.speed_valid = true;
    v.speed_kmh = 42.0f;
    ui_render_main(&v, fb);
    TEST_ASSERT_TRUE(count_pixels(fb, 34, 17, 66, 37) > dashes);
}

static void test_disconnected_marker(void)
{
    static uint8_t fb[UI_FB_SIZE];
    memset(fb, 0xFF, sizeof(fb)); /* 先弄脏，确保清屏 */
    ui_render_disconnected(NULL, fb);

    /* 边框两条横线 + 两条竖线 */
    TEST_ASSERT_EQUAL_INT(122, count_pixels(fb, 3, 18, 124, 18));
    TEST_ASSERT_EQUAL_INT(122, count_pixels(fb, 3, 45, 124, 45));
    TEST_ASSERT_EQUAL_INT(28, count_pixels(fb, 3, 18, 3, 45));
    /* 框外清干净 */
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb, 0, 0, 127, 17));
    /* 中央有字 */
    TEST_ASSERT_TRUE(count_pixels(fb, 20, 24, 110, 40) > 30);
}

static void test_info_page_lines(void)
{
    static uint8_t fb[UI_FB_SIZE];
    ui_info_t info = {
        .ip = "192.168.2.10",
        .version = "0.1.0",
        .ap_ssid = "oled-setup",
        .ap_ip = "192.168.7.1",
        .diam_mm = 66.0f,
        .disconnect_ms = 2000,
        .calib = {.state = UI_CALIB_NONE, .pct = 0},
    };
    ui_render_info(&info, fb);
    /* 五行信息各自出图 */
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 4, 127, 10) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 16, 127, 22) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 28, 127, 34) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 40, 127, 46) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 52, 127, 58) > 5);
}

static void test_pixel_bounds(void)
{
    static uint8_t fb[UI_FB_SIZE];
    memset(fb, 0xFF, sizeof(fb));
    TEST_ASSERT_TRUE(ui_fb_get_pixel(fb, 0, 0));
    TEST_ASSERT_TRUE(ui_fb_get_pixel(fb, 127, 63));
    TEST_ASSERT_FALSE(ui_fb_get_pixel(fb, -1, 0));
    TEST_ASSERT_FALSE(ui_fb_get_pixel(fb, 128, 0));
    TEST_ASSERT_FALSE(ui_fb_get_pixel(fb, 0, 64));
}

static ui_view_t view_manual(uint16_t target)
{
    ui_view_t v;
    memset(&v, 0, sizeof(v));
    v.speed_valid = true;
    v.speed_kmh = 30.0f;
    v.mode_valid = true;
    v.mode_auto = false;
    v.has_servo_cmd = true;
    v.phase[0] = TELEM_PHASE_IDLE;
    v.phase_en[0] = true;
    v.diff_target_us[0] = target;
    v.diff_unlock_us[0] = 1100;
    v.diff_lock_us[0] = 1900;
    return v;
}

/* 手动模式下 phase 恒 idle，锁定显示靠指令落点（±20µs），
 * 与车端网页的锁定位/解锁位判定同一约定 */
static void test_manual_lock_cmd_shows_lock(void)
{
    static uint8_t fb_lock[UI_FB_SIZE], fb_unlock[UI_FB_SIZE];
    ui_view_t v = view_manual(1895); /* 锁定档 ±20µs 内 */
    ui_render_main(&v, fb_lock);
    v = view_manual(1100); /* 解锁档 */
    ui_render_main(&v, fb_unlock);

    /* 前差速行居中："F: LOCK" 宽 41px（x=43..83），
     * "F: UNLOCK" 宽 53px（x=37..89） */
    TEST_ASSERT_EQUAL_INT(43, min_lit_x(fb_lock, 0, UI_FB_W - 1, 40, 46));
    TEST_ASSERT_EQUAL_INT(83, max_lit_x(fb_lock, 40, 46));
    TEST_ASSERT_EQUAL_INT(37, min_lit_x(fb_unlock, 0, UI_FB_W - 1, 40, 46));
    TEST_ASSERT_EQUAL_INT(89, max_lit_x(fb_unlock, 40, 46));
    TEST_ASSERT_TRUE(memcmp(fb_lock, fb_unlock, UI_FB_SIZE) != 0);
}

/* 打牙防护扣住锁止命令（pending_sync）时先显示 WAIT，不被落点判定盖掉 */
static void test_manual_pending_sync_wins(void)
{
    static uint8_t fb_lock[UI_FB_SIZE], fb_unlock[UI_FB_SIZE], fb_idle[UI_FB_SIZE];
    ui_view_t v = view_manual(1895);
    v.phase[0] = TELEM_PHASE_PENDING_SYNC;
    ui_render_main(&v, fb_lock);
    v = view_manual(1100); /* 指令落解锁档也一样：pending_sync 优先 */
    v.phase[0] = TELEM_PHASE_PENDING_SYNC;
    ui_render_main(&v, fb_unlock);

    TEST_ASSERT_EQUAL_MEMORY(fb_lock, fb_unlock, UI_FB_SIZE);
    v = view_manual(1895);
    ui_render_main(&v, fb_idle);
    TEST_ASSERT_TRUE(memcmp(fb_lock, fb_idle, UI_FB_SIZE) != 0);
}

/* 底部中间互斥显示：正常 "RPM"（x=55..71），IMU 故障改 "IMU ERR"（x=43..83），
 * 前 57 行与底部两角轮速像素保持不变 */
static void test_main_imu_fault_banner(void)
{
    static uint8_t fb_ok[UI_FB_SIZE], fb_fault[UI_FB_SIZE];
    ui_view_t v = view_ok();
    ui_render_main(&v, fb_ok);

    /* 无故障：底部中间显示 "RPM"，落在 x=55..71、y=57..63 */
    TEST_ASSERT_TRUE(count_pixels(fb_ok, 55, 57, 71, 63) > 5);
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb_ok, 41, 57, 54, 63));
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb_ok, 72, 57, 86, 63));
    /* 底部两角轮速 "--" 照常出图 */
    TEST_ASSERT_TRUE(count_pixels(fb_ok, 0, 57, 40, 63) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb_ok, 87, 57, 127, 63) > 5);

    v.imu_fault = true;
    ui_render_main(&v, fb_fault);
    /* 故障：同一位置改为 "IMU ERR"，落在 x=43..83 */
    TEST_ASSERT_TRUE(count_pixels(fb_fault, 43, 57, 83, 63) > 5);
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb_fault, 41, 57, 42, 63));
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb_fault, 84, 57, 86, 63));

    /* 前 57 行（y=0..56）与无故障时一致：前 7 个 page 逐字节相同，
     * y=56 整行无像素 */
    TEST_ASSERT_EQUAL_MEMORY(fb_ok, fb_fault, 7 * UI_FB_W);
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb_ok, 0, 56, 127, 56));
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb_fault, 0, 56, 127, 56));
    for (int y = 0; y <= 56; y++) {
        for (int x = 0; x < UI_FB_W; x++) {
            TEST_ASSERT_EQUAL_INT(ui_fb_get_pixel(fb_ok, x, y),
                                  ui_fb_get_pixel(fb_fault, x, y));
        }
    }
    /* 底部两角轮速像素不变 */
    for (int y = 57; y <= 63; y++) {
        for (int x = 0; x < UI_FB_W; x++) {
            if (x <= 40 || x >= 87) {
                TEST_ASSERT_EQUAL_INT(ui_fb_get_pixel(fb_ok, x, y),
                                      ui_fb_get_pixel(fb_fault, x, y));
            }
        }
    }
}

/* 主视图校准中：临时占用 MODE 行（y=8..14），18 字符宽 107px 居中
 * x=10..116，个位数 pct 与两位数位置一致；其余区域不动 */
static void test_main_calib_busy_line(void)
{
    static uint8_t fb_base[UI_FB_SIZE], fb[UI_FB_SIZE];
    ui_view_t v = view_ok();
    ui_render_main(&v, fb_base);

    v.calib.state = UI_CALIB_BUSY;
    v.calib.pct = 5;
    ui_render_main(&v, fb);
    TEST_ASSERT_EQUAL_INT(10, min_lit_x(fb, 0, UI_FB_W - 1, 8, 14));
    TEST_ASSERT_EQUAL_INT(116, max_lit_x(fb, 8, 14));
    TEST_ASSERT_TRUE(count_pixels(fb, 10, 8, 116, 14) > 80);
    /* 黄蓝隔离带与 y=56 仍为空 */
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb, 0, 15, 127, 15));
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb, 0, 16, 127, 16));
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb, 0, 56, 127, 56));
    /* 底部 RPM 仍在，y=16 以下（车速/差速/四角轮速/RPM）与基线逐字节一致 */
    TEST_ASSERT_TRUE(count_pixels(fb, 55, 57, 71, 63) > 5);
    TEST_ASSERT_EQUAL_MEMORY(fb_base + 2 * UI_FB_W, fb + 2 * UI_FB_W,
                             UI_FB_SIZE - 2 * UI_FB_W);

    /* 两位数进度位置不变 */
    v.calib.pct = 62;
    ui_render_main(&v, fb);
    TEST_ASSERT_EQUAL_INT(10, min_lit_x(fb, 0, UI_FB_W - 1, 8, 14));
    TEST_ASSERT_EQUAL_INT(116, max_lit_x(fb, 8, 14));
}

/* 主视图校准完成：同位置显示 "CAL OK"，宽 35px 居中 x=46..80 */
static void test_main_calib_ok_line(void)
{
    static uint8_t fb[UI_FB_SIZE];
    ui_view_t v = view_ok();
    v.calib.state = UI_CALIB_OK;
    ui_render_main(&v, fb);
    TEST_ASSERT_EQUAL_INT(46, min_lit_x(fb, 0, UI_FB_W - 1, 8, 14));
    TEST_ASSERT_EQUAL_INT(80, max_lit_x(fb, 8, 14));
    TEST_ASSERT_TRUE(count_pixels(fb, 46, 8, 80, 14) > 10);
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb, 0, 15, 127, 15));
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb, 0, 16, 127, 16));
}

/* 传感器故障优先：imu_fault=true 时即使 calib=BUSY/OK 也不显示 CAL，
 * MODE 行与底部 IMU ERR 保持在原位置，整帧与无校准故障画面逐字节一致 */
static void test_main_calib_imu_fault_priority(void)
{
    static uint8_t fb_none[UI_FB_SIZE], fb_busy[UI_FB_SIZE], fb_ok[UI_FB_SIZE];
    ui_view_t v = view_ok();
    v.imu_fault = true;
    ui_render_main(&v, fb_none);

    v.calib.state = UI_CALIB_BUSY;
    v.calib.pct = 62;
    ui_render_main(&v, fb_busy);
    TEST_ASSERT_EQUAL_MEMORY(fb_none, fb_busy, UI_FB_SIZE);

    v.calib.state = UI_CALIB_OK;
    ui_render_main(&v, fb_ok);
    TEST_ASSERT_EQUAL_MEMORY(fb_none, fb_ok, UI_FB_SIZE);

    /* MODE AUTO 行仍在 x=37..89，底部是 IMU ERR x=43..83 */
    TEST_ASSERT_EQUAL_INT(37, min_lit_x(fb_busy, 0, UI_FB_W - 1, 8, 14));
    TEST_ASSERT_EQUAL_INT(89, max_lit_x(fb_busy, 8, 14));
    TEST_ASSERT_TRUE(count_pixels(fb_busy, 43, 57, 83, 63) > 5);
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb_busy, 41, 57, 42, 63));
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb_busy, 84, 57, 86, 63));
}

/* 信息页校准行：BUSY 左对齐 x=0..106，OK 左对齐 x=0..34，
 * 其它行照常出图 */
static void test_info_calib_line(void)
{
    static uint8_t fb[UI_FB_SIZE];
    ui_info_t info = {
        .ip = "192.168.2.10",
        .version = "0.1.0",
        .ap_ssid = "oled-setup",
        .ap_ip = "192.168.7.1",
        .diam_mm = 66.0f,
        .disconnect_ms = 2000,
        .calib = {.state = UI_CALIB_BUSY, .pct = 62},
    };
    ui_render_info(&info, fb);
    TEST_ASSERT_EQUAL_INT(0, min_lit_x(fb, 0, UI_FB_W - 1, 40, 46));
    TEST_ASSERT_EQUAL_INT(106, max_lit_x(fb, 40, 46));
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 4, 127, 10) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 16, 127, 22) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 28, 127, 34) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 52, 127, 58) > 5);

    info.calib.state = UI_CALIB_OK;
    info.calib.pct = 0;
    ui_render_info(&info, fb);
    TEST_ASSERT_EQUAL_INT(0, min_lit_x(fb, 0, UI_FB_W - 1, 40, 46));
    TEST_ASSERT_EQUAL_INT(34, max_lit_x(fb, 40, 46));
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 4, 127, 10) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 16, 127, 22) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 28, 127, 34) > 5);
    TEST_ASSERT_TRUE(count_pixels(fb, 0, 52, 127, 58) > 5);
}

/* 断线画面：带校准时在断线框下方 y=54..60 居中画校准行；
 * 传 NULL/NONE 时该区域为空且画面与 baseline 一致 */
static void test_disconnected_calib_line(void)
{
    static uint8_t fb_cal[UI_FB_SIZE], fb_ok[UI_FB_SIZE];
    static uint8_t fb_none[UI_FB_SIZE], fb_none2[UI_FB_SIZE];

    ui_calib_t calib = {.state = UI_CALIB_BUSY, .pct = 62};
    ui_render_disconnected(&calib, fb_cal);
    TEST_ASSERT_EQUAL_INT(122, count_pixels(fb_cal, 3, 18, 124, 18));
    TEST_ASSERT_EQUAL_INT(10, min_lit_x(fb_cal, 0, UI_FB_W - 1, 54, 60));
    TEST_ASSERT_EQUAL_INT(116, max_lit_x(fb_cal, 54, 60));
    TEST_ASSERT_TRUE(count_pixels(fb_cal, 10, 54, 116, 60) > 50);

    ui_calib_t ok = {.state = UI_CALIB_OK, .pct = 0};
    ui_render_disconnected(&ok, fb_ok);
    TEST_ASSERT_EQUAL_INT(46, min_lit_x(fb_ok, 0, UI_FB_W - 1, 54, 60));
    TEST_ASSERT_EQUAL_INT(80, max_lit_x(fb_ok, 54, 60));

    ui_calib_t none = {.state = UI_CALIB_NONE, .pct = 0};
    ui_render_disconnected(NULL, fb_none);
    ui_render_disconnected(&none, fb_none2);
    TEST_ASSERT_EQUAL_MEMORY(fb_none, fb_none2, UI_FB_SIZE);
    TEST_ASSERT_EQUAL_INT(0, count_pixels(fb_none, 0, 54, 127, 63));
}

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_main_layout, "test_main_layout", __LINE__);
    UnityDefaultTestRun(test_main_yellow_blue_gap, "test_main_yellow_blue_gap", __LINE__);
    UnityDefaultTestRun(test_main_corner_wheels_map, "test_main_corner_wheels_map", __LINE__);
    UnityDefaultTestRun(test_main_no_speed_shows_dash, "test_main_no_speed_shows_dash", __LINE__);
    UnityDefaultTestRun(test_disconnected_marker, "test_disconnected_marker", __LINE__);
    UnityDefaultTestRun(test_info_page_lines, "test_info_page_lines", __LINE__);
    UnityDefaultTestRun(test_pixel_bounds, "test_pixel_bounds", __LINE__);
    UnityDefaultTestRun(test_manual_lock_cmd_shows_lock, "test_manual_lock_cmd_shows_lock", __LINE__);
    UnityDefaultTestRun(test_manual_pending_sync_wins, "test_manual_pending_sync_wins", __LINE__);
    UnityDefaultTestRun(test_main_imu_fault_banner, "test_main_imu_fault_banner", __LINE__);
    UnityDefaultTestRun(test_main_calib_busy_line, "test_main_calib_busy_line", __LINE__);
    UnityDefaultTestRun(test_main_calib_ok_line, "test_main_calib_ok_line", __LINE__);
    UnityDefaultTestRun(test_main_calib_imu_fault_priority, "test_main_calib_imu_fault_priority", __LINE__);
    UnityDefaultTestRun(test_info_calib_line, "test_info_calib_line", __LINE__);
    UnityDefaultTestRun(test_disconnected_calib_line, "test_disconnected_calib_line", __LINE__);
)
