/* track_detect 行为测试：状态机、定位精度、尺度、干扰物、丢失、参数校验、单帧耗时。 */
#define _POSIX_C_SOURCE 200809L

#include "unity.h"
#include "unity_runner.h"
#include "track_detect.h"
#include "track_ref.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define FW 320
#define FH 240
#define FRAME_BYTES (FW * FH * 2)
#define REF_W 48
#define REF_H 48
#define REF_BYTES (REF_W * REF_H * 2)

void setUp(void) {}
void tearDown(void) {}

typedef struct {
    void        *mem;
    track_ctx_t *ctx;
    track_ref_t  ref;
} fixture_t;

static uint8_t s_frame[FRAME_BYTES];
static uint8_t s_ref_img[REF_BYTES];

static uint16_t pack565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)((uint16_t)((r >> 3) << 11) | (uint16_t)((g >> 2) << 5) | (uint16_t)(b >> 3));
}

static void put_px(uint8_t *img, int w, int x, int y, uint16_t px)
{
    uint8_t *p = img + ((size_t)y * (size_t)w + (size_t)x) * 2u;
    p[0] = (uint8_t)(px & 0xFFu);
    p[1] = (uint8_t)(px >> 8);
}

static uint16_t get_px(const uint8_t *img, int w, int x, int y)
{
    const uint8_t *p = img + ((size_t)y * (size_t)w + (size_t)x) * 2u;
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* 灰色背景上的红色带白条小球。 */
static void make_ball(uint8_t *img)
{
    for (int y = 0; y < REF_H; y++) {
        for (int x = 0; x < REF_W; x++) {
            int dx = x - 23;
            int dy = y - 23;
            uint16_t px = pack565(118, 118, 118);
            if (dx * dx + dy * dy <= 18 * 18) {
                bool stripe = (y >= 16 && y < 20) || (y >= 27 && y < 31);
                px = stripe ? pack565(245, 245, 245) : pack565(215, 30, 30);
            }
            put_px(img, REF_W, x, y, px);
        }
    }
}

/* 中等灰带轻微纹理。 */
static void fill_bg(void)
{
    for (int y = 0; y < FH; y++) {
        for (int x = 0; x < FW; x++) {
            int v = 112 + ((x * 7 + y * 13) % 9) - 4;
            put_px(s_frame, FW, x, y, pack565((uint8_t)v, (uint8_t)v, (uint8_t)v));
        }
    }
}

/* 把参考图最近邻缩放后画在 (x,y,w,h)。 */
static void draw_target(int x, int y, int w, int h)
{
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            int sx = i * REF_W / w;
            int sy = j * REF_H / h;
            put_px(s_frame, FW, x + i, y + j, get_px(s_ref_img, REF_W, sx, sy));
        }
    }
}

/* 同色（同样的红）但纹理不同的干扰物：竖黑条。 */
static void draw_distractor(int x, int y, int w, int h)
{
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            uint16_t px = ((i / 3) & 1) ? pack565(25, 25, 25) : pack565(215, 30, 30);
            put_px(s_frame, FW, x + i, y + j, px);
        }
    }
}

static void fixture_init(fixture_t *f)
{
    size_t sz = track_ctx_size(FW, FH);
    f->mem = malloc(sz);
    TEST_ASSERT_NOT_NULL(f->mem);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_init(f->mem, sz, FW, FH, NULL));
    f->ctx = (track_ctx_t *)f->mem;
    make_ball(s_ref_img);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(s_ref_img, REF_W, REF_H, &f->ref));
}

/* 与 fixture_init 相同，但先把整个工作区（含 patch 区）填成 fill 再
 * track_init：用来验证 patch 行尾 padding 的残留内容不影响输出。 */
static void fixture_init_filled(fixture_t *f, uint8_t fill)
{
    size_t sz = track_ctx_size(FW, FH);
    TEST_ASSERT_TRUE(sz > 0);
    f->mem = malloc(sz);
    TEST_ASSERT_NOT_NULL(f->mem);
    memset(f->mem, fill, sz);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_init(f->mem, sz, FW, FH, NULL));
    f->ctx = (track_ctx_t *)f->mem;
    make_ball(s_ref_img);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(s_ref_img, REF_W, REF_H, &f->ref));
}

static void fixture_free(fixture_t *f)
{
    free(f->mem);
    f->mem = NULL;
    f->ctx = NULL;
}

static void process(fixture_t *f, uint32_t seq, uint32_t now_ms, track_result_t *res)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_process(f->ctx, s_frame, FW, FH, seq, now_ms, res));
}

static double now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e6 + (double)ts.tv_nsec / 1e3;
}

/* 假时钟：每次调用推进固定步长，相邻两次取值的差就是步长。 */
typedef struct {
    uint32_t now;
    uint32_t step;
} fake_clock_t;

static uint32_t fake_clock_us(void *user)
{
    fake_clock_t *c = (fake_clock_t *)user;
    const uint32_t t = c->now;
    c->now += c->step;
    return t;
}

/* 1. 没有参考图：IDLE，不碰像素，序号原样回填、proc_us 不动 */
static void test_idle_without_ref(void)
{
    fixture_t f;
    fixture_init(&f);
    fill_bg();

    track_result_t res;
    memset(&res, 0, sizeof(res));
    res.proc_us = 12345;
    process(&f, 0xDEADBEEFu, 1000, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_IDLE, res.state);
    TEST_ASSERT_FALSE(res.valid);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, res.cx);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, res.cy);
    TEST_ASSERT_EQUAL_UINT32(0xDEADBEEFu, res.seq);
    TEST_ASSERT_EQUAL_UINT32(12345, res.proc_us);
    fixture_free(&f);
}

/* 2. SEARCH 找到目标，连续 lock_frames 帧命中后进入 TRACK */
static void test_search_then_lock(void)
{
    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    fill_bg();
    draw_target(120, 70, 48, 48);
    const float exp_cx = 144.0f;
    const float exp_cy = 94.0f;

    track_result_t res;
    process(&f, 1, 1000, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    TEST_ASSERT_FALSE(res.valid);
    TEST_ASSERT_EQUAL_UINT32(1, res.seq);
    TEST_ASSERT_TRUE(fabsf(res.cx - exp_cx) <= 8.0f);
    TEST_ASSERT_TRUE(fabsf(res.cy - exp_cy) <= 8.0f);
    TEST_ASSERT_TRUE(res.score > 0.3f);
    TEST_ASSERT_TRUE(res.ncc > 0.55f);
    TEST_ASSERT_TRUE(res.hist > 0.6f);

    process(&f, 2, 1033, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    TEST_ASSERT_FALSE(res.valid);

    process(&f, 3, 1066, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    TEST_ASSERT_TRUE(res.valid);
    TEST_ASSERT_EQUAL_UINT32(0, res.lost_frames);
    TEST_ASSERT_TRUE(fabsf(res.cx - exp_cx) <= 8.0f);
    TEST_ASSERT_TRUE(fabsf(res.cy - exp_cy) <= 8.0f);
    /* 框尺寸也对上了参考图的构图（目标就是参考图原尺寸） */
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 48.0f, res.w);
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 48.0f, res.h);
    fixture_free(&f);
}

/* 3. 目标每帧移动 4px：连续 30 帧保持 TRACK，速度符号正确 */
static void test_tracks_moving_target(void)
{
    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    int x = 40;
    int y = 40;
    uint32_t now = 1000;
    track_result_t res;
    fill_bg();
    draw_target(x, y, 48, 48);
    for (uint32_t i = 0; i < 3; i++) {
        process(&f, i, now, &res);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);

    for (uint32_t i = 0; i < 30; i++) {
        x += 4;
        y += 2;
        fill_bg();
        draw_target(x, y, 48, 48);
        process(&f, 3 + i, now, &res);
        now += 33;
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
        TEST_ASSERT_TRUE(res.valid);
        TEST_ASSERT_TRUE(res.w >= 16.0f);
        TEST_ASSERT_TRUE(res.vx > 0.0f);
        TEST_ASSERT_TRUE(res.vy > 0.0f);
        TEST_ASSERT_TRUE(fabsf(res.cx - (float)(x + 24)) <= 12.0f);
        TEST_ASSERT_TRUE(fabsf(res.cy - (float)(y + 24)) <= 12.0f);
    }
    /* 4px / 33ms ≈ 121 px/s，2px / 33ms ≈ 61 px/s */
    TEST_ASSERT_FLOAT_WITHIN(60.0f, 121.0f, res.vx);
    TEST_ASSERT_FLOAT_WITHIN(40.0f, 61.0f, res.vy);
    fixture_free(&f);
}

/* 4. 目标缩小到 0.7 倍、放大到 1.4 倍仍能找到 */
static void test_finds_scaled_target(void)
{
    const int sizes[2] = { 34, 67 };
    for (int k = 0; k < 2; k++) {
        fixture_t f;
        fixture_init(&f);
        TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

        fill_bg();
        draw_target(90, 80, sizes[k], sizes[k]);
        const float exp_cx = 90.0f + (float)sizes[k] * 0.5f;
        const float exp_cy = 80.0f + (float)sizes[k] * 0.5f;

        track_result_t res;
        process(&f, 1, 1000, &res);
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
        TEST_ASSERT_TRUE(fabsf(res.cx - exp_cx) <= 8.0f);
        TEST_ASSERT_TRUE(fabsf(res.cy - exp_cy) <= 8.0f);

        process(&f, 2, 1033, &res);
        process(&f, 3, 1066, &res);
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
        TEST_ASSERT_TRUE(fabsf(res.cx - exp_cx) <= 8.0f);
        TEST_ASSERT_TRUE(fabsf(res.cy - exp_cy) <= 8.0f);
        fixture_free(&f);
    }
}

/* 5. 同色但纹理不同的干扰物在 SEARCH 态被拒绝；真目标在场时锁真目标 */
static void test_same_color_distractor_rejected(void)
{
    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    track_result_t res;
    for (uint32_t i = 0; i < 8; i++) {
        fill_bg();
        draw_distractor(200, 140, 60, 60);
        process(&f, i, 1000 + 33u * i, &res);
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
        TEST_ASSERT_FALSE(res.valid);
    }

    fill_bg();
    draw_distractor(200, 140, 60, 60);
    draw_target(60, 40, 48, 48);
    for (uint32_t i = 0; i < 3; i++) {
        process(&f, 100 + i, 2000 + 33u * i, &res);
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    TEST_ASSERT_TRUE(fabsf(res.cx - 84.0f) <= 8.0f);
    TEST_ASSERT_TRUE(fabsf(res.cy - 64.0f) <= 8.0f);
    fixture_free(&f);
}

/* 6. 目标消失：先 LOST（保留上一框、不驱动云台），宽限期满退回 SEARCH */
static void test_lost_then_search(void)
{
    track_cfg_t cfg;
    track_default_cfg(&cfg);

    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    uint32_t now = 1000;
    track_result_t res;
    fill_bg();
    draw_target(100, 60, 48, 48);
    for (uint32_t i = 0; i < cfg.lock_frames; i++) {
        process(&f, i, now, &res);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    const float last_cx = res.cx;
    const float last_cy = res.cy;

    fill_bg();
    process(&f, 100, now, &res);
    now += 33;
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_LOST, res.state);
    TEST_ASSERT_FALSE(res.valid);
    TEST_ASSERT_EQUAL_UINT32(1, res.lost_frames);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, last_cx, res.cx);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, last_cy, res.cy);

    for (uint32_t i = 1; i + 1 < cfg.lost_grace; i++) {
        process(&f, 100 + i, now, &res);
        now += 33;
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_LOST, res.state);
        TEST_ASSERT_FALSE(res.valid);
        TEST_ASSERT_FLOAT_WITHIN(1.0f, last_cx, res.cx);
    }

    process(&f, 200, now, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    TEST_ASSERT_FALSE(res.valid);
    TEST_ASSERT_EQUAL_UINT32(0, res.lost_frames);
    fixture_free(&f);
}

/* 7. 丢失期间目标重新出现：直接回到 TRACK，不必重新锁定 */
static void test_reacquire_within_grace(void)
{
    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    uint32_t now = 1000;
    track_result_t res;
    fill_bg();
    draw_target(100, 60, 48, 48);
    for (uint32_t i = 0; i < 3; i++) {
        process(&f, i, now, &res);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);

    fill_bg();
    process(&f, 10, now, &res);
    now += 33;
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_LOST, res.state);

    draw_target(100, 60, 48, 48);
    process(&f, 11, now, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    TEST_ASSERT_TRUE(res.valid);
    TEST_ASSERT_EQUAL_UINT32(0, res.lost_frames);
    TEST_ASSERT_TRUE(fabsf(res.cx - 124.0f) <= 8.0f);
    fixture_free(&f);
}

/* 8. 换参考图回到 SEARCH，清参考图回到 IDLE */
static void test_set_and_clear_ref(void)
{
    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    uint32_t now = 1000;
    track_result_t res;
    fill_bg();
    draw_target(100, 60, 48, 48);
    for (uint32_t i = 0; i < 3; i++) {
        process(&f, i, now, &res);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);

    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));
    process(&f, 10, now, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    TEST_ASSERT_FALSE(res.valid);

    track_clear_ref(f.ctx);
    process(&f, 11, now, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_IDLE, res.state);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, res.cx);
    fixture_free(&f);
}

/* 9. ctx 大小与参数校验 */
static void test_ctx_and_args(void)
{
    const size_t sz = track_ctx_size(FW, FH);
    TEST_ASSERT_TRUE(sz > 0);
    TEST_ASSERT_TRUE(sz < 256u * 1024u);
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)track_ctx_size(0, FH));
    TEST_ASSERT_EQUAL_UINT32(0, (uint32_t)track_ctx_size(FW, 16));

    void *mem = malloc(sz);
    TEST_ASSERT_NOT_NULL(mem);
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_init(NULL, sz, FW, FH, NULL));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_SIZE, track_init(mem, sz - 1u, FW, FH, NULL));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_init(mem, sz, 0, FH, NULL));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_init(mem, sz, 16, 16, NULL));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_init(mem, sz, FW, FH, NULL));

    track_ctx_t *ctx = (track_ctx_t *)mem;
    track_result_t res;
    fill_bg();
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_process(NULL, s_frame, FW, FH, 1, 0, &res));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_process(ctx, NULL, FW, FH, 1, 0, &res));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_process(ctx, s_frame, FW, FH, 1, 0, NULL));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_process(ctx, s_frame, 160, 120, 1, 0, &res));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_set_ref(ctx, NULL));

    track_ref_t bad;
    memset(&bad, 0, sizeof(bad));
    bad.w = 8;
    bad.h = 8;
    bad.aspect = 1.0f;
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_set_ref(ctx, &bad));

    /* 下面这些只要求不崩 */
    track_clear_ref(NULL);
    track_set_cfg(NULL, NULL);
    track_set_cfg(ctx, NULL);
    track_default_cfg(NULL);

    free(mem);
}

/* 10. 单帧耗时预算：320×240 在宿主机上 ≤ 3ms（S3 上 ≤ 30ms 的代理指标） */
static void test_frame_budget(void)
{
    const int rounds = 50;
    fixture_t f;
    fixture_init(&f);

    track_cfg_t cfg;
    track_default_cfg(&cfg);
    cfg.lock_frames = 255; /* 一直停在 SEARCH：全图多尺度扫描 + 位置/尺度细化，最重的一条路径 */
    track_set_cfg(f.ctx, &cfg);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    track_result_t res;
    fill_bg();
    draw_target(120, 70, 48, 48);
    double best = 1e9;
    double sum = 0.0;
    for (int i = 0; i < rounds; i++) {
        double t0 = now_us();
        process(&f, (uint32_t)i, 1000u + 33u * (uint32_t)i, &res);
        double dt = now_us() - t0;
        if (dt < best) {
            best = dt;
        }
        sum += dt;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    printf("track_process 320x240 SEARCH(命中): min %.3f ms, avg %.3f ms\n", best / 1000.0, sum / rounds / 1000.0);
    TEST_ASSERT_TRUE(best <= 3000.0);

    /* 空场景的 SEARCH：只有全图扫描，没有细化。 */
    fill_bg();
    best = 1e9;
    sum = 0.0;
    for (int i = 0; i < rounds; i++) {
        double t0 = now_us();
        process(&f, 100u + (uint32_t)i, 3000u + 33u * (uint32_t)i, &res);
        double dt = now_us() - t0;
        if (dt < best) {
            best = dt;
        }
        sum += dt;
    }
    printf("track_process 320x240 SEARCH(空):   min %.3f ms, avg %.3f ms\n", best / 1000.0, sum / rounds / 1000.0);
    TEST_ASSERT_TRUE(best <= 3000.0);

    /* TRACK 态：只在预测位置附近搜。 */
    track_default_cfg(&cfg);
    track_set_cfg(f.ctx, &cfg);
    fill_bg();
    draw_target(120, 70, 48, 48);
    for (uint32_t i = 0; i < 3; i++) {
        process(&f, i, 5000u + 33u * i, &res);
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    best = 1e9;
    sum = 0.0;
    for (int i = 0; i < rounds; i++) {
        double t0 = now_us();
        process(&f, 10u + (uint32_t)i, 5100u + 33u * (uint32_t)i, &res);
        double dt = now_us() - t0;
        if (dt < best) {
            best = dt;
        }
        sum += dt;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    printf("track_process 320x240 TRACK:        min %.3f ms, avg %.3f ms\n", best / 1000.0, sum / rounds / 1000.0);
    TEST_ASSERT_TRUE(best <= 3000.0);
    fixture_free(&f);
}

/* 11. 静止目标的框尺寸不应逐帧缩水（尺度搜索的棘轮：每帧都"更小一点"更好） */
static void test_static_target_scale_stable(void)
{
    const int sizes[2] = { 48, 20 };
    for (int k = 0; k < 2; k++) {
        fixture_t f;
        fixture_init(&f);
        TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

        uint32_t now = 1000;
        track_result_t res;
        fill_bg();
        draw_target(100, 60, sizes[k], sizes[k]);
        for (uint32_t i = 0; i < 3; i++) {
            process(&f, i, now, &res);
            now += 33;
        }
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
        const float w0 = res.w;
        const float h0 = res.h;

        for (uint32_t i = 0; i < 40; i++) {
            process(&f, 10 + i, now, &res);
            now += 33;
            TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
        }
        printf("static scale %dpx: %.1fx%.1f -> %.1fx%.1f\n",
               sizes[k], w0, h0, res.w, res.h);
        TEST_ASSERT_FLOAT_WITHIN(6.0f, w0, res.w);
        TEST_ASSERT_FLOAT_WITHIN(6.0f, h0, res.h);
        fixture_free(&f);
    }
}

/* 12. 分阶段耗时：注入假时钟时按阶段累加；不注入或 IDLE 路径全为 0 */
static void test_profiler_stage_times(void)
{
    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));
    fill_bg();
    draw_target(120, 70, 48, 48);

    track_result_t res;
    memset(&res, 0, sizeof(res));
    /* 不注入时钟：计时字段全 0，但 refine 计数照常统计（预算测试依赖它） */
    process(&f, 1, 1000, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    TEST_ASSERT_EQUAL_UINT32(0, res.prof_integ_us);
    TEST_ASSERT_EQUAL_UINT32(0, res.prof_coarse_us);
    TEST_ASSERT_EQUAL_UINT32(0, res.prof_verify_us);
    TEST_ASSERT_EQUAL_UINT32(0, res.prof_refine_us);
    TEST_ASSERT_TRUE(res.prof_refine_calls >= 1);
    TEST_ASSERT_TRUE(res.prof_refine_calls <= 2);

    /* 注入假时钟：每个被计时的阶段恰好跨一次时钟调用（差值 = step），
     * verify 按每次 verify_cand 累加，refine 按每次 refine_local 累加。 */
    fake_clock_t clk = { 0, 100 };
    track_set_clock(f.ctx, fake_clock_us, &clk);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));
    process(&f, 2, 1033, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    TEST_ASSERT_EQUAL_UINT32(100, res.prof_integ_us);
    TEST_ASSERT_EQUAL_UINT32(100, res.prof_coarse_us);
    TEST_ASSERT_EQUAL_UINT32(0, res.prof_verify_us % 100);
    TEST_ASSERT_EQUAL_UINT32(100u * res.prof_refine_calls, res.prof_refine_us);
    TEST_ASSERT_TRUE(res.prof_refine_calls >= 1);
    TEST_ASSERT_TRUE(res.prof_refine_calls <= 2);
    /* 至少一次初步验证 + 每次细化后各一次验证 */
    TEST_ASSERT_TRUE(res.prof_verify_us >= 100u * (res.prof_refine_calls + 1u));
    fixture_free(&f);

    /* IDLE（无参考图）提前返回：即使有时钟，计时与计数也必须清零，
     * 不能把上一次留在 out 里的值带出去。 */
    fixture_t idle;
    fixture_init(&idle);
    fake_clock_t idle_clk = { 0, 100 };
    track_set_clock(idle.ctx, fake_clock_us, &idle_clk);
    fill_bg();
    memset(&res, 0xFF, sizeof(res));
    res.proc_us = 777;
    process(&idle, 3, 2000, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_IDLE, res.state);
    TEST_ASSERT_EQUAL_UINT32(0, res.prof_integ_us);
    TEST_ASSERT_EQUAL_UINT32(0, res.prof_coarse_us);
    TEST_ASSERT_EQUAL_UINT32(0, res.prof_verify_us);
    TEST_ASSERT_EQUAL_UINT32(0, res.prof_refine_us);
    TEST_ASSERT_EQUAL_UINT32(0, res.prof_refine_calls);
    TEST_ASSERT_EQUAL_UINT32(777, res.proc_us);
    fixture_free(&idle);
}

/* 非方形参考图（32x48，宽高比 2:3）：红底 + 两道水平白条 + 一道竖白条。 */
#define REF_TALL_W 32
#define REF_TALL_H 48
#define REF_TALL_BYTES (REF_TALL_W * REF_TALL_H * 2)

static uint8_t s_ref_tall[REF_TALL_BYTES];

static void make_tall_ref(uint8_t *img, int rw, int rh)
{
    const int s1a = rh * 16 / 48;
    const int s1b = rh * 20 / 48;
    const int s2a = rh * 27 / 48;
    const int s2b = rh * 31 / 48;
    const int vxa = rw * 6 / 32;
    const int vxb = rw * 11 / 32;
    for (int y = 0; y < rh; y++) {
        for (int x = 0; x < rw; x++) {
            bool stripe = (y >= s1a && y < s1b) || (y >= s2a && y < s2b) ||
                          (x >= vxa && x < vxb);
            uint16_t px = stripe ? pack565(245, 245, 245) : pack565(215, 30, 30);
            put_px(img, rw, x, y, px);
        }
    }
}

/* 把任意尺寸参考图最近邻缩放后画在 (x,y,w,h)。 */
static void draw_ref_target(const uint8_t *ref, int rw, int rh, int x, int y, int w, int h)
{
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            int sx = i * rw / w;
            int sy = j * rh / h;
            put_px(s_frame, FW, x + i, y + j, get_px(ref, rw, sx, sy));
        }
    }
}

static void fixture_init_with_ref(fixture_t *f, const uint8_t *img, int rw, int rh)
{
    size_t sz = track_ctx_size(FW, FH);
    f->mem = malloc(sz);
    TEST_ASSERT_NOT_NULL(f->mem);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_init(f->mem, sz, FW, FH, NULL));
    f->ctx = (track_ctx_t *)f->mem;
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(img, (uint16_t)rw, (uint16_t)rh, &f->ref));
}

/* 14. 非方形目标静止跟踪 40 帧：框尺寸不漂移、宽度不跌破 min_box_px、
 *     宽高比锚定参考图的 2:3（不再被候选自身的漂移比例逐帧放大）。 */
static void test_nonsquare_static_scale_stable(void)
{
    const int sizes[2][2] = { { 16, 26 }, { 20, 30 } };
    make_tall_ref(s_ref_tall, REF_TALL_W, REF_TALL_H);
    for (int k = 0; k < 2; k++) {
        fixture_t f;
        fixture_init_with_ref(&f, s_ref_tall, REF_TALL_W, REF_TALL_H);
        TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));
        const float ref_aspect = f.ref.aspect;

        uint32_t now = 1000;
        track_result_t res;
        fill_bg();
        draw_ref_target(s_ref_tall, REF_TALL_W, REF_TALL_H, 100, 60, sizes[k][0], sizes[k][1]);
        for (uint32_t i = 0; i < 3; i++) {
            process(&f, i, now, &res);
            now += 33;
        }
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
        const float w0 = res.w;
        const float h0 = res.h;
        float min_w = w0;
        float max_w = w0;
        float min_h = h0;
        float max_h = h0;

        for (uint32_t i = 0; i < 40; i++) {
            process(&f, 10 + i, now, &res);
            now += 33;
            TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
            /* 宽度必须在配置的 [min_box_px, max_box_px] = [16,160] 内 */
            TEST_ASSERT_TRUE(res.w >= 16.0f);
            TEST_ASSERT_TRUE(res.w <= 160.0f);
            /* 容差 0.10：允许半分辨率取整带来的 ±1px 偏差（2:3 比例下
             * 16x24 取整误差约 0.04），但不能继承漂掉的目标比例。 */
            TEST_ASSERT_TRUE(fabsf(res.w / res.h - ref_aspect) <= 0.10f);
            if (res.w < min_w) {
                min_w = res.w;
            }
            if (res.w > max_w) {
                max_w = res.w;
            }
            if (res.h < min_h) {
                min_h = res.h;
            }
            if (res.h > max_h) {
                max_h = res.h;
            }
        }
        printf("nonsquare static %dx%d: %.1fx%.1f -> %.1fx%.1f (range w %.1f..%.1f h %.1f..%.1f aspect %.3f)\n",
               sizes[k][0], sizes[k][1], w0, h0, res.w, res.h, min_w, max_w, min_h, max_h,
               res.w / res.h);
        /* 40 帧内尺寸不能漂移（极差宽 ≤6px、高 ≤8px，只允许锁定后的
         * 尺度收敛过渡）：旧实现宽夹在 16 时高会逐帧爬到 55。 */
        TEST_ASSERT_TRUE(max_w - min_w <= 6.0f);
        TEST_ASSERT_TRUE(max_h - min_h <= 8.0f);
        TEST_ASSERT_FLOAT_WITHIN(4.0f, w0, res.w);
        TEST_ASSERT_FLOAT_WITHIN(6.0f, h0, res.h);
        fixture_free(&f);
    }
}

/* 13. 细化预算：SEARCH 最多 2 个候选、TRACK/LOST 最多 1 个；
 *     预算内首个候选没过能落到下一个候选 */
static void test_refine_budget(void)
{
    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    track_result_t res;
    /* 两处同色干扰物都不可能通过验证，但颜色均值能过 score 门限：
     * 第一个细化失败后预算内还能落到第二个（SEARCH 预算 2）。 */
    fill_bg();
    draw_distractor(30, 30, 60, 60);
    draw_distractor(210, 140, 60, 60);
    process(&f, 1, 1000, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    /* 两个候选都过 score 门限、都细化失败：预算 2 被用满，证明首个候选
     * 不成时会落到后续候选，而不会在第一个上停住。 */
    TEST_ASSERT_EQUAL_UINT32(2, res.prof_refine_calls);

    /* 目标与干扰物同场：目标预估分最高，细化通过后立即停止，
     * SEARCH 预算 2 只花 1 次。 */
    fill_bg();
    draw_target(120, 70, 48, 48);
    draw_distractor(200, 140, 60, 60);
    process(&f, 2, 1033, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    TEST_ASSERT_EQUAL_UINT32(1, res.prof_refine_calls);
    process(&f, 3, 1066, &res);
    process(&f, 4, 1099, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);

    /* TRACK 态预算 1：稳定跟踪帧最多一次细化 */
    process(&f, 5, 1132, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    TEST_ASSERT_TRUE(res.prof_refine_calls <= 1);

    /* 目标消失进入 LOST：同样最多一次细化 */
    fill_bg();
    process(&f, 6, 1165, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_LOST, res.state);
    TEST_ASSERT_TRUE(res.prof_refine_calls <= 1);

    fixture_free(&f);
}

/* 15. 同帧两个一样的强目标：ratio test 判歧义，SEARCH 连续多帧不锁定；
 *     移除一个后能正常锁定 */
static void test_ambiguous_targets_not_locked(void)
{
    track_cfg_t cfg;
    track_default_cfg(&cfg);

    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    uint32_t now = 1000;
    track_result_t res;
    for (uint32_t i = 0; i < (uint32_t)cfg.lock_frames + 3u; i++) {
        fill_bg();
        draw_target(60, 40, 48, 48);
        draw_target(200, 140, 48, 48);
        process(&f, i, now, &res);
        now += 33;
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
        TEST_ASSERT_FALSE(res.valid);
        /* 歧义帧仍上报 best 的三项分数供日志排查 */
        TEST_ASSERT_TRUE(res.ncc > 0.0f);
    }

    /* 移除一个目标后，单目标场景应正常经过 lock_frames 帧锁定 */
    for (uint32_t i = 0; i < cfg.lock_frames; i++) {
        fill_bg();
        draw_target(60, 40, 48, 48);
        process(&f, 100u + i, now, &res);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    TEST_ASSERT_TRUE(res.valid);
    TEST_ASSERT_TRUE(fabsf(res.cx - 84.0f) <= 8.0f);
    TEST_ASSERT_TRUE(fabsf(res.cy - 64.0f) <= 8.0f);
    fixture_free(&f);
}

/* 16. SEARCH 连续命中但每帧位置跳得很远（不一致）：不累计锁定；
 *     位置稳定后正常锁定 */
static void test_jumping_hits_do_not_lock(void)
{
    track_cfg_t cfg;
    track_default_cfg(&cfg);
    const int pos[4][2] = { { 20, 20 }, { 220, 20 }, { 20, 150 }, { 220, 150 } };

    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    uint32_t now = 1000;
    track_result_t res;
    for (uint32_t i = 0; i < (uint32_t)cfg.lock_frames + 3u; i++) {
        const int *p = pos[i % 4u];
        fill_bg();
        draw_target(p[0], p[1], 48, 48);
        process(&f, i, now, &res);
        now += 33;
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
        TEST_ASSERT_FALSE(res.valid);
    }

    /* 位置稳定后重新累计连续命中 */
    for (uint32_t i = 0; i < cfg.lock_frames; i++) {
        fill_bg();
        draw_target(100, 60, 48, 48);
        process(&f, 100u + i, now, &res);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    TEST_ASSERT_TRUE(res.valid);
    TEST_ASSERT_TRUE(fabsf(res.cx - 124.0f) <= 8.0f);
    TEST_ASSERT_TRUE(fabsf(res.cy - 84.0f) <= 8.0f);
    fixture_free(&f);
}

/* 17. TRACK 态目标单帧跳到局部搜索窗内远处（残差 > 一个框尺寸）：
 *     运动残差门控拒绝，进 LOST 而不是跟过去 */
static void test_motion_jump_rejected(void)
{
    fixture_t f;
    fixture_init(&f);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    uint32_t now = 1000;
    track_result_t res;
    fill_bg();
    draw_target(100, 60, 48, 48);
    for (uint32_t i = 0; i < 3; i++) {
        process(&f, i, now, &res);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    TEST_ASSERT_TRUE(res.valid);

    /* 中心 (124,84) -> (188,84)：跳 64px，仍在局部搜索窗（约 ±72px）内，
     * 但超过 max(1×48, 24)=48px 的残差门限 */
    fill_bg();
    draw_target(164, 60, 48, 48);
    process(&f, 10, now, &res);
    now += 33;
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_LOST, res.state);
    TEST_ASSERT_FALSE(res.valid);
    TEST_ASSERT_EQUAL_UINT32(1, res.lost_frames);
    fixture_free(&f);
}

/* 18. 综合分补偿：ncc 高、score 略低于基准门限（各硬下限之上），
 *     旧全与逻辑会因 score 不过拒掉，新综合分应能锁定并继续跟踪 */
static void test_combo_compensates_low_score(void)
{
    track_cfg_t cfg;
    track_default_cfg(&cfg);
    /* 真实目标在当前参考图下 score≈0.386、ncc≈1.0、hist≈0.99：
     * 把 score 基准门限抬到 0.45，score 单项不过但硬下限(.225)过，且
     * combo(≈0.84) >= combo_thr(0.25*0.45+0.45*0.55+0.30*0.60=0.54)。 */
    cfg.score_thr = 0.45f;
    cfg.score_thr_track = 0.45f;

    fixture_t f;
    fixture_init(&f);
    track_set_cfg(f.ctx, &cfg);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    uint32_t now = 1000;
    track_result_t res;
    fill_bg();
    draw_target(120, 70, 48, 48);
    for (uint32_t i = 0; i < cfg.lock_frames; i++) {
        process(&f, i, now, &res);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    TEST_ASSERT_TRUE(res.valid);
    TEST_ASSERT_TRUE(res.score < cfg.score_thr);
    TEST_ASSERT_TRUE(res.score >= cfg.score_thr * 0.5f);
    TEST_ASSERT_TRUE(res.ncc > cfg.ncc_thr);
    TEST_ASSERT_TRUE(res.hist > cfg.hist_thr);

    for (uint32_t i = 0; i < 5; i++) {
        process(&f, 20u + i, now, &res);
        now += 33;
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
        TEST_ASSERT_TRUE(res.valid);
    }
    fixture_free(&f);
}

/* ---- M1b：细化 ROI 缓存用例 ---- */

/* 逐字段比对缓存开/关两路的输出：逐点同源，除诊断计数外应完全一致。 */
static void assert_result_equivalent(const track_result_t *a, const track_result_t *b)
{
    TEST_ASSERT_EQUAL_INT((int)a->state, (int)b->state);
    TEST_ASSERT_TRUE(a->valid == b->valid);
    TEST_ASSERT_TRUE(fabsf(a->cx - b->cx) <= 1e-5f);
    TEST_ASSERT_TRUE(fabsf(a->cy - b->cy) <= 1e-5f);
    TEST_ASSERT_TRUE(fabsf(a->w - b->w) <= 1e-5f);
    TEST_ASSERT_TRUE(fabsf(a->h - b->h) <= 1e-5f);
    TEST_ASSERT_TRUE(fabsf(a->score - b->score) <= 1e-5f);
    TEST_ASSERT_TRUE(fabsf(a->ncc - b->ncc) <= 1e-5f);
    TEST_ASSERT_TRUE(fabsf(a->hist - b->hist) <= 1e-5f);
    TEST_ASSERT_EQUAL_UINT32(a->prof_refine_calls, b->prof_refine_calls);
}

/* 19. ROI 缓存等价性：同一帧序列（静止 + 移动，覆盖 SEARCH→TRACK）下，
 *     开/关缓存的每帧输出一致；开缓存时 prof_roi_calls >0，关缓存恒 0。 */
static void test_roi_cache_equivalence(void)
{
    fixture_t fa;
    fixture_t fb;
    fixture_init(&fa);
    fixture_init(&fb);
    uint8_t *buf = malloc(12288);
    TEST_ASSERT_NOT_NULL(buf);
    track_set_roi_cache(fa.ctx, buf, 12288);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fa.ctx, &fa.ref));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fb.ctx, &fb.ref));

    uint32_t now = 1000;
    uint32_t roi_hits = 0;
    track_result_t ra;
    track_result_t rb;

    /* 静止 6 帧：前 3 帧在 SEARCH 锁定，后 3 帧在 TRACK 稳态 */
    fill_bg();
    draw_target(120, 70, 48, 48);
    for (uint32_t i = 0; i < 6; i++) {
        process(&fa, i, now, &ra);
        process(&fb, i, now, &rb);
        now += 33;
        assert_result_equivalent(&ra, &rb);
        TEST_ASSERT_EQUAL_UINT32(0, rb.prof_roi_calls);
        roi_hits += ra.prof_roi_calls;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, ra.state);

    /* 移动目标 10 帧：每帧位移 (4, 2)，走局部搜索 + 细化 */
    int x = 120;
    int y = 70;
    for (uint32_t i = 0; i < 10; i++) {
        x += 4;
        y += 2;
        fill_bg();
        draw_target(x, y, 48, 48);
        process(&fa, 10u + i, now, &ra);
        process(&fb, 10u + i, now, &rb);
        now += 33;
        assert_result_equivalent(&ra, &rb);
        TEST_ASSERT_EQUAL_UINT32(0, rb.prof_roi_calls);
        roi_hits += ra.prof_roi_calls;
    }
    TEST_ASSERT_TRUE(roi_hits > 0);

    free(buf);
    fixture_free(&fa);
    fixture_free(&fb);
}

/* 20. 缓冲区装不下典型 ROI：roi_prepare 直接失效，全程回退原帧路径，
 *     命中计数恒为 0，输出与无缓存完全一致。 */
static void test_roi_cache_small_buffer_fallback(void)
{
    fixture_t fa;
    fixture_t fb;
    fixture_init(&fa);
    fixture_init(&fb);
    uint8_t small[64];
    track_set_roi_cache(fa.ctx, small, sizeof(small));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fa.ctx, &fa.ref));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fb.ctx, &fb.ref));

    fill_bg();
    draw_target(100, 60, 48, 48);
    uint32_t now = 1000;
    track_result_t ra;
    track_result_t rb;
    for (uint32_t i = 0; i < 6; i++) {
        process(&fa, i, now, &ra);
        process(&fb, i, now, &rb);
        now += 33;
        assert_result_equivalent(&ra, &rb);
        TEST_ASSERT_EQUAL_UINT32(0, ra.prof_roi_calls);
        TEST_ASSERT_EQUAL_UINT32(0, rb.prof_roi_calls);
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, ra.state);
    fixture_free(&fa);
    fixture_free(&fb);
}

/* 21. 贴边与缩放目标：ROI 被帧边界裁剪、或细化后段尺度放大越出初始 ROI，
 *     逐调用包围盒回退必须保证输出与无缓存完全一致。 */
static void test_roi_cache_edge_and_scale_fallback(void)
{
    static const struct {
        int x, y, sz;
    } scenes[] = {
        { 0, 0, 48 },                 /* 贴左上边缘 */
        { FW - 48, FH - 48, 48 },     /* 贴右下边缘 */
        { 120, 70, 34 },              /* 缩小目标 0.7x */
        { 100, 60, 67 },              /* 放大目标 1.4x */
    };
    uint32_t total_hits = 0;

    for (size_t s = 0; s < sizeof(scenes) / sizeof(scenes[0]); s++) {
        fixture_t fa;
        fixture_t fb;
        fixture_init(&fa);
        fixture_init(&fb);
        uint8_t *buf = malloc(12288);
        TEST_ASSERT_NOT_NULL(buf);
        track_set_roi_cache(fa.ctx, buf, 12288);
        TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fa.ctx, &fa.ref));
        TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fb.ctx, &fb.ref));

        fill_bg();
        draw_target(scenes[s].x, scenes[s].y, scenes[s].sz, scenes[s].sz);
        uint32_t now = 1000;
        track_result_t ra;
        track_result_t rb;
        for (uint32_t i = 0; i < 6; i++) {
            process(&fa, i, now, &ra);
            process(&fb, i, now, &rb);
            now += 33;
            assert_result_equivalent(&ra, &rb);
            TEST_ASSERT_EQUAL_UINT32(0, rb.prof_roi_calls);
            total_hits += ra.prof_roi_calls;
        }
        free(buf);
        fixture_free(&fa);
        fixture_free(&fb);
    }
    TEST_ASSERT_TRUE(total_hits > 0);
}

/* 22. 关闭接口与参数容错：NULL/0 字节关闭后与从未设置一致且不命中；
 *     track_set_roi_cache(NULL,...) 不崩；track_init 默认关闭。 */
static void test_roi_cache_disable_and_args(void)
{
    fixture_t fa;
    fixture_t fb;
    fixture_init(&fa);
    fixture_init(&fb);
    uint8_t *buf = malloc(12288);
    TEST_ASSERT_NOT_NULL(buf);
    track_set_roi_cache(fa.ctx, buf, 12288);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fa.ctx, &fa.ref));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fb.ctx, &fb.ref));

    fill_bg();
    draw_target(120, 70, 48, 48);
    track_result_t ra;
    track_result_t rb;
    uint32_t hits = 0;
    uint32_t now = 1000;
    for (uint32_t i = 0; i < 4; i++) {
        process(&fa, i, now, &ra);
        process(&fb, i, now, &rb);
        now += 33;
        assert_result_equivalent(&ra, &rb);
        TEST_ASSERT_EQUAL_UINT32(0, rb.prof_roi_calls);
        hits += ra.prof_roi_calls;
    }
    TEST_ASSERT_TRUE(hits > 0);

    /* 关闭缓存后继续同序列：命中归零，输出仍与从未设置的 fb 一致 */
    track_set_roi_cache(fa.ctx, NULL, 0);
    for (uint32_t i = 4; i < 8; i++) {
        process(&fa, i, now, &ra);
        process(&fb, i, now, &rb);
        now += 33;
        assert_result_equivalent(&ra, &rb);
        TEST_ASSERT_EQUAL_UINT32(0, ra.prof_roi_calls);
        TEST_ASSERT_EQUAL_UINT32(0, rb.prof_roi_calls);
    }

    /* 空指针 / 0 字节的各种组合都按关闭处理，只要求不崩、不命中 */
    track_set_roi_cache(NULL, buf, 12288);
    track_set_roi_cache(NULL, NULL, 0);
    track_set_roi_cache(fa.ctx, buf, 0);
    process(&fa, 8, now, &ra);
    now += 33;
    TEST_ASSERT_EQUAL_UINT32(0, ra.prof_roi_calls);
    track_set_roi_cache(fa.ctx, NULL, 12288);
    process(&fa, 9, now, &ra);
    TEST_ASSERT_EQUAL_UINT32(0, ra.prof_roi_calls);

    free(buf);
    fixture_free(&fa);
    fixture_free(&fb);

    /* track_init 后默认关闭：不调用 set 也不应有命中 */
    fixture_t fc;
    fixture_init(&fc);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fc.ctx, &fc.ref));
    fill_bg();
    draw_target(120, 70, 48, 48);
    track_result_t rc;
    for (uint32_t i = 0; i < 4; i++) {
        process(&fc, i, 1000u + 33u * i, &rc);
        TEST_ASSERT_EQUAL_UINT32(0, rc.prof_roi_calls);
    }
    fixture_free(&fc);
}

/* 23. 命中覆盖率：典型 48px 锁定目标的细化阶段，绝大多数 cand_ncc_fast
 *     调用都应从 ROI 缓存读 luma。锁定后候选框约 40px：search_scale_pos
 *     5 尺度 × 5×5 − 1 + 起点 1 = 125 次，search_pos 8 次，search_scale
 *     2×4 次，合计 141 次；这里要求命中 ≥100（约 70% 下限）。 */
static void test_roi_cache_hit_ratio(void)
{
    fixture_t f;
    fixture_init(&f);
    uint8_t *buf = malloc(12288);
    TEST_ASSERT_NOT_NULL(buf);
    track_set_roi_cache(f.ctx, buf, 12288);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    fill_bg();
    draw_target(120, 70, 48, 48);
    uint32_t now = 1000;
    track_result_t res;
    for (uint32_t i = 0; i < 4; i++) {
        process(&f, i, now, &res);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);

    /* 锁定后的稳定帧：一次细化 fast ZNCC 约 141 次（候选框约 40px），命中应占大头 */
    process(&f, 10, now, &res);
    printf("roi cache hits: %u (refine_calls=%u)\n",
           (unsigned)res.prof_roi_calls, (unsigned)res.prof_refine_calls);
    TEST_ASSERT_EQUAL_UINT32(1, res.prof_refine_calls);
    TEST_ASSERT_TRUE(res.prof_roi_calls >= 100u);

    free(buf);
    fixture_free(&f);
}

/* 24. 回归：patch 行尾 padding 残留不得影响输出。verify_cand 的直方图匹配
 *     曾按 w*2 行距读固定行距（TRACK_PATCH_STRIDE）的 patch 缓冲，pw<48 时
 *     错行读到未写入的 padding，结果随 ctx 内存残留字节变化而偶发不同。
 *     48px 目标在细化阶段框宽约 50px，copy_patch 抽稀后 pw=25<48，必触发。 */
static void test_patch_padding_independent(void)
{
    fixture_t fa;
    fixture_t fb;
    fixture_init_filled(&fa, 0xAA);
    fixture_init_filled(&fb, 0x00);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fa.ctx, &fa.ref));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fb.ctx, &fb.ref));

    fill_bg();
    draw_target(100, 60, 48, 48);
    uint32_t now = 1000;
    track_result_t ra;
    track_result_t rb;
    for (uint32_t i = 0; i < 6; i++) {
        process(&fa, i, now, &ra);
        process(&fb, i, now, &rb);
        now += 33;
        assert_result_equivalent(&ra, &rb);
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, ra.state);
    fixture_free(&fa);
    fixture_free(&fb);
}

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_idle_without_ref, "test_idle_without_ref", __LINE__);
    UnityDefaultTestRun(test_search_then_lock, "test_search_then_lock", __LINE__);
    UnityDefaultTestRun(test_tracks_moving_target, "test_tracks_moving_target", __LINE__);
    UnityDefaultTestRun(test_finds_scaled_target, "test_finds_scaled_target", __LINE__);
    UnityDefaultTestRun(test_same_color_distractor_rejected, "test_same_color_distractor_rejected", __LINE__);
    UnityDefaultTestRun(test_lost_then_search, "test_lost_then_search", __LINE__);
    UnityDefaultTestRun(test_reacquire_within_grace, "test_reacquire_within_grace", __LINE__);
    UnityDefaultTestRun(test_set_and_clear_ref, "test_set_and_clear_ref", __LINE__);
    UnityDefaultTestRun(test_ctx_and_args, "test_ctx_and_args", __LINE__);
    UnityDefaultTestRun(test_static_target_scale_stable, "test_static_target_scale_stable", __LINE__);
    UnityDefaultTestRun(test_frame_budget, "test_frame_budget", __LINE__);
    UnityDefaultTestRun(test_profiler_stage_times, "test_profiler_stage_times", __LINE__);
    UnityDefaultTestRun(test_refine_budget, "test_refine_budget", __LINE__);
    UnityDefaultTestRun(test_nonsquare_static_scale_stable, "test_nonsquare_static_scale_stable", __LINE__);
    UnityDefaultTestRun(test_ambiguous_targets_not_locked, "test_ambiguous_targets_not_locked", __LINE__);
    UnityDefaultTestRun(test_jumping_hits_do_not_lock, "test_jumping_hits_do_not_lock", __LINE__);
    UnityDefaultTestRun(test_motion_jump_rejected, "test_motion_jump_rejected", __LINE__);
    UnityDefaultTestRun(test_combo_compensates_low_score, "test_combo_compensates_low_score", __LINE__);
    UnityDefaultTestRun(test_roi_cache_equivalence, "test_roi_cache_equivalence", __LINE__);
    UnityDefaultTestRun(test_roi_cache_small_buffer_fallback, "test_roi_cache_small_buffer_fallback", __LINE__);
    UnityDefaultTestRun(test_roi_cache_edge_and_scale_fallback, "test_roi_cache_edge_and_scale_fallback", __LINE__);
    UnityDefaultTestRun(test_roi_cache_disable_and_args, "test_roi_cache_disable_and_args", __LINE__);
    UnityDefaultTestRun(test_roi_cache_hit_ratio, "test_roi_cache_hit_ratio", __LINE__);
    UnityDefaultTestRun(test_patch_padding_independent, "test_patch_padding_independent", __LINE__);
)
