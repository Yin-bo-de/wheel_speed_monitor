/* VGA 640×480 跟踪用例：ds=4 搜索分辨率参数化与 320 宽基准单位缩放。
 * 重点验证 QVGA→VGA 的等价关系：搜索分辨率仍 160×120、框/死区单位按帧宽
 * 换算；不覆盖 bench_cam/bench_track（设备侧尚未切 VGA）。 */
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

#define VGA_W 640
#define VGA_H 480
#define VGA_BYTES (VGA_W * VGA_H * 2)
#define QVGA_W 320
#define QVGA_H 240
#define QVGA_BYTES (QVGA_W * QVGA_H * 2)
#define REF_W 48
#define REF_H 48
#define REF_BYTES (REF_W * REF_H * 2)
#define REF_TALL_W 32
#define REF_TALL_H 48
#define REF_TALL_BYTES (REF_TALL_W * REF_TALL_H * 2)

void setUp(void) {}
void tearDown(void) {}

typedef struct {
    void        *mem;
    track_ctx_t *ctx;
    track_ref_t  ref;
} fixture_t;

static uint8_t s_frame[VGA_BYTES];
static uint8_t s_qframe[QVGA_BYTES];
static uint8_t s_ref_img[REF_BYTES];
static uint8_t s_ref_tall[REF_TALL_BYTES];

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

/* 灰色背景上的红色带白条小球（与 test_track_detect.c 同一参考图）。 */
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

/* 非方形参考图（32x48，宽高比 2:3）。 */
static void make_tall_ref(uint8_t *img)
{
    const int rw = REF_TALL_W;
    const int rh = REF_TALL_H;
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

/* 中等灰带轻微纹理（公式与 QVGA 用例同式，按传入帧尺寸铺满）。 */
static void fill_bg(uint8_t *img, int fw, int fh)
{
    for (int y = 0; y < fh; y++) {
        for (int x = 0; x < fw; x++) {
            int v = 112 + ((x * 7 + y * 13) % 9) - 4;
            put_px(img, fw, x, y, pack565((uint8_t)v, (uint8_t)v, (uint8_t)v));
        }
    }
}

/* 把参考图最近邻缩放后画在 (x,y,w,h)。 */
static void draw_ref_target(uint8_t *img, int fw, const uint8_t *ref, int rw, int rh,
                            int x, int y, int w, int h)
{
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            int sx = i * rw / w;
            int sy = j * rh / h;
            put_px(img, fw, x + i, y + j, get_px(ref, rw, sx, sy));
        }
    }
}

/* 整帧 2× 最近邻放大：让 VGA 帧成为 QVGA 帧的精确 2 倍版本，
 * 这样 ds=4 每 4 点抽样恰好对应 QVGA ds=2 每 2 点抽样的同一像素。 */
static void upscale2x(const uint8_t *src_q, uint8_t *dst_vga)
{
    for (int y = 0; y < VGA_H; y++) {
        for (int x = 0; x < VGA_W; x++) {
            put_px(dst_vga, VGA_W, x, y, get_px(src_q, QVGA_W, x / 2, y / 2));
        }
    }
}

static void fixture_init(fixture_t *f, uint16_t fw, uint16_t fh,
                         const uint8_t *ref_img, int rw, int rh)
{
    size_t sz = track_ctx_size(fw, fh);
    TEST_ASSERT_TRUE(sz > 0);
    f->mem = malloc(sz);
    TEST_ASSERT_NOT_NULL(f->mem);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_init(f->mem, sz, fw, fh, NULL));
    f->ctx = (track_ctx_t *)f->mem;
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(ref_img, (uint16_t)rw, (uint16_t)rh, &f->ref));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f->ctx, &f->ref));
}

static void fixture_free(fixture_t *f)
{
    free(f->mem);
    f->mem = NULL;
    f->ctx = NULL;
}

static void process_frame(fixture_t *f, const uint8_t *frame, uint16_t fw, uint16_t fh,
                          uint32_t seq, uint32_t now_ms, track_result_t *res)
{
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_process(f->ctx, frame, fw, fh, seq, now_ms, res));
}

static double now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e6 + (double)ts.tv_nsec / 1e3;
}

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

/* 1. ds 推导、ctx 大小与参数校验 */
static void test_search_ds_and_ctx_size(void)
{
    TEST_ASSERT_EQUAL_UINT8(2, track_search_ds(320, 240));
    TEST_ASSERT_EQUAL_UINT8(4, track_search_ds(640, 480));
    TEST_ASSERT_EQUAL_UINT8(0, track_search_ds(0, 240));
    TEST_ASSERT_EQUAL_UINT8(0, track_search_ds(320, 0));
    TEST_ASSERT_EQUAL_UINT8(0, track_search_ds(16, 16));
    TEST_ASSERT_EQUAL_UINT8(0, track_search_ds(640, 16));

    const size_t sz_q = track_ctx_size(QVGA_W, QVGA_H);
    const size_t sz_v = track_ctx_size(VGA_W, VGA_H);
    TEST_ASSERT_TRUE(sz_q > 0);
    /* 搜索分辨率都是 160×120：积分图/ctx 布局字节数相同 */
    TEST_ASSERT_EQUAL_UINT32((uint32_t)sz_q, (uint32_t)sz_v);

    void *mem_v = malloc(sz_v);
    void *mem_q = malloc(sz_q);
    TEST_ASSERT_NOT_NULL(mem_v);
    TEST_ASSERT_NOT_NULL(mem_q);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_init(mem_v, sz_v, VGA_W, VGA_H, NULL));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_init(mem_q, sz_q, QVGA_W, QVGA_H, NULL));

    track_result_t res;
    memset(&res, 0, sizeof(res));
    /* 帧尺寸与 init 不一致：两个方向都返回参数错误 */
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG,
                          track_process((track_ctx_t *)mem_v, s_frame, QVGA_W, QVGA_H, 1, 1000, &res));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG,
                          track_process((track_ctx_t *)mem_q, s_frame, VGA_W, VGA_H, 1, 1000, &res));

    free(mem_v);
    free(mem_q);
}

/* 2. VGA 下 SEARCH 找到 96×96 目标，连续 lock_frames 帧后进入 TRACK */
static void test_vga_search_then_lock(void)
{
    make_ball(s_ref_img);
    fixture_t f;
    fixture_init(&f, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);

    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, 300, 180, 96, 96);
    const float exp_cx = 348.0f;
    const float exp_cy = 228.0f;

    track_result_t res;
    process_frame(&f, s_frame, VGA_W, VGA_H, 1, 1000, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    TEST_ASSERT_FALSE(res.valid);
    TEST_ASSERT_TRUE(fabsf(res.cx - exp_cx) <= 16.0f);
    TEST_ASSERT_TRUE(fabsf(res.cy - exp_cy) <= 16.0f);
    TEST_ASSERT_TRUE(res.score > 0.30f);
    TEST_ASSERT_TRUE(res.ncc > 0.55f);
    TEST_ASSERT_TRUE(res.hist > 0.60f);

    process_frame(&f, s_frame, VGA_W, VGA_H, 2, 1033, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    TEST_ASSERT_FALSE(res.valid);

    process_frame(&f, s_frame, VGA_W, VGA_H, 3, 1066, &res);
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    TEST_ASSERT_TRUE(res.valid);
    TEST_ASSERT_EQUAL_UINT32(0, res.lost_frames);
    TEST_ASSERT_TRUE(fabsf(res.cx - exp_cx) <= 16.0f);
    TEST_ASSERT_TRUE(fabsf(res.cy - exp_cy) <= 16.0f);
    TEST_ASSERT_FLOAT_WITHIN(12.0f, 96.0f, res.w);
    TEST_ASSERT_FLOAT_WITHIN(12.0f, 96.0f, res.h);
    TEST_ASSERT_TRUE(res.score > 0.30f);
    TEST_ASSERT_TRUE(res.ncc > 0.55f);
    TEST_ASSERT_TRUE(res.hist > 0.60f);
    printf("VGA lock: cx=%.1f cy=%.1f box=%.1fx%.1f score=%.2f ncc=%.2f hist=%.2f\n",
           res.cx, res.cy, res.w, res.h, res.score, res.ncc, res.hist);
    fixture_free(&f);
}

/* 3. VGA 目标每帧移动 8px/4px：连续 30 帧保持 TRACK，速度符号正确 */
static void test_vga_moving_target(void)
{
    make_ball(s_ref_img);
    fixture_t f;
    fixture_init(&f, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);

    int x = 100;
    int y = 100;
    uint32_t now = 1000;
    track_result_t res;
    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, x, y, 96, 96);
    for (uint32_t i = 0; i < 3; i++) {
        process_frame(&f, s_frame, VGA_W, VGA_H, i, now, &res);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);

    for (uint32_t i = 0; i < 30; i++) {
        x += 8;
        y += 4;
        fill_bg(s_frame, VGA_W, VGA_H);
        draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, x, y, 96, 96);
        process_frame(&f, s_frame, VGA_W, VGA_H, 3 + i, now, &res);
        now += 33;
        TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
        TEST_ASSERT_TRUE(res.valid);
        TEST_ASSERT_TRUE(res.w >= 32.0f);
        TEST_ASSERT_TRUE(res.vx > 0.0f);
        TEST_ASSERT_TRUE(res.vy > 0.0f);
        TEST_ASSERT_TRUE(fabsf(res.cx - (float)(x + 48)) <= 24.0f);
        TEST_ASSERT_TRUE(fabsf(res.cy - (float)(y + 48)) <= 24.0f);
    }
    /* 8px / 33ms ≈ 242 px/s，4px / 33ms ≈ 121 px/s（QVGA 用例的 2 倍） */
    printf("VGA moving: vx=%.1f vy=%.1f box=%.1fx%.1f\n", res.vx, res.vy, res.w, res.h);
    TEST_ASSERT_FLOAT_WITHIN(120.0f, 242.0f, res.vx);
    TEST_ASSERT_FLOAT_WITHIN(80.0f, 121.0f, res.vy);
    fixture_free(&f);
}

/* 4. VGA 非方形（32×48 参考图，2:3）静止 40 帧：目标取 QVGA 用例
 *    16×26 / 20×30 的 2× 尺寸（32×52 / 40×60；直接画 80×120 时满幅参考图
 *    无背景，对比度排序会偏向目标边缘小框，属既有行为而非 ds 参数化问题）。
 *    框宽在有效范围 [32,320] 内、宽高比锚定参考图、尺寸漂移不超过 QVGA
 *    用例 2× 容差。 */
static void test_vga_nonsquare_scale_stable(void)
{
    const int sizes[2][2] = { { 32, 52 }, { 40, 60 } };
    make_tall_ref(s_ref_tall);
    for (int k = 0; k < 2; k++) {
        fixture_t f;
        fixture_init(&f, VGA_W, VGA_H, s_ref_tall, REF_TALL_W, REF_TALL_H);
        const float ref_aspect = f.ref.aspect;

        uint32_t now = 1000;
        track_result_t res;
        fill_bg(s_frame, VGA_W, VGA_H);
        draw_ref_target(s_frame, VGA_W, s_ref_tall, REF_TALL_W, REF_TALL_H, 100, 60,
                        sizes[k][0], sizes[k][1]);
        for (uint32_t i = 0; i < 3; i++) {
            process_frame(&f, s_frame, VGA_W, VGA_H, i, now, &res);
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
            process_frame(&f, s_frame, VGA_W, VGA_H, 10 + i, now, &res);
            now += 33;
            TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
            TEST_ASSERT_TRUE(res.w >= 32.0f);
            TEST_ASSERT_TRUE(res.w <= 320.0f);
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
        printf("VGA nonsquare %dx%d: %.1fx%.1f -> %.1fx%.1f (range w %.1f..%.1f h %.1f..%.1f aspect %.3f)\n",
               sizes[k][0], sizes[k][1], w0, h0, res.w, res.h,
               min_w, max_w, min_h, max_h, res.w / res.h);
        /* QVGA 用例容差 6/8 的 2 倍 */
        TEST_ASSERT_TRUE(max_w - min_w <= 12.0f);
        TEST_ASSERT_TRUE(max_h - min_h <= 16.0f);
        TEST_ASSERT_FLOAT_WITHIN(8.0f, w0, res.w);
        TEST_ASSERT_FLOAT_WITHIN(12.0f, h0, res.h);
        fixture_free(&f);
    }
}

/* 5. 同一场景渲染为 QVGA(48×48) 与精确 2× 的 VGA(96×96)：状态序列一致、
 *    归一化中心/框尺寸 ≈2×（中心容差 8px、尺寸容差 8px）、三项分数接近。
 *    这是 ds 参数化 + 单位缩放的整体回归。 */
static void test_vga_equiv_qvga_relative(void)
{
    make_ball(s_ref_img);
    fixture_t fq;
    fixture_t fv;
    fixture_init(&fq, QVGA_W, QVGA_H, s_ref_img, REF_W, REF_H);
    fixture_init(&fv, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);

    track_result_t rq;
    track_result_t rv;
    uint32_t now = 1000;
    float max_dc = 0.0f;
    float max_dw = 0.0f;
    float max_dmetric = 0.0f;

    /* 静止 6 帧：SEARCH 锁定 + TRACK 稳态 */
    fill_bg(s_qframe, QVGA_W, QVGA_H);
    draw_ref_target(s_qframe, QVGA_W, s_ref_img, REF_W, REF_H, 100, 60, 48, 48);
    upscale2x(s_qframe, s_frame);
    for (uint32_t i = 0; i < 6; i++) {
        process_frame(&fq, s_qframe, QVGA_W, QVGA_H, i, now, &rq);
        process_frame(&fv, s_frame, VGA_W, VGA_H, i, now, &rv);
        now += 33;
        TEST_ASSERT_EQUAL_INT((int)rq.state, (int)rv.state);
        const float dc = fmaxf(fabsf(rv.cx - 2.0f * rq.cx), fabsf(rv.cy - 2.0f * rq.cy));
        const float dw = fmaxf(fabsf(rv.w - 2.0f * rq.w), fabsf(rv.h - 2.0f * rq.h));
        const float dm = fmaxf(fmaxf(fabsf(rv.score - rq.score), fabsf(rv.ncc - rq.ncc)),
                               fabsf(rv.hist - rq.hist));
        if (dc > max_dc) {
            max_dc = dc;
        }
        if (dw > max_dw) {
            max_dw = dw;
        }
        if (dm > max_dmetric) {
            max_dmetric = dm;
        }
        TEST_ASSERT_TRUE(dc <= 8.0f);
        TEST_ASSERT_TRUE(dw <= 8.0f);
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, rq.state);

    /* 移动 6 帧：QVGA 每帧 +4/+2 → VGA 每帧 +8/+4 */
    int x = 100;
    int y = 60;
    for (uint32_t i = 0; i < 6; i++) {
        x += 4;
        y += 2;
        fill_bg(s_qframe, QVGA_W, QVGA_H);
        draw_ref_target(s_qframe, QVGA_W, s_ref_img, REF_W, REF_H, x, y, 48, 48);
        upscale2x(s_qframe, s_frame);
        process_frame(&fq, s_qframe, QVGA_W, QVGA_H, 10 + i, now, &rq);
        process_frame(&fv, s_frame, VGA_W, VGA_H, 10 + i, now, &rv);
        now += 33;
        TEST_ASSERT_EQUAL_INT((int)rq.state, (int)rv.state);
        const float dc = fmaxf(fabsf(rv.cx - 2.0f * rq.cx), fabsf(rv.cy - 2.0f * rq.cy));
        const float dw = fmaxf(fabsf(rv.w - 2.0f * rq.w), fabsf(rv.h - 2.0f * rq.h));
        const float dm = fmaxf(fmaxf(fabsf(rv.score - rq.score), fabsf(rv.ncc - rq.ncc)),
                               fabsf(rv.hist - rq.hist));
        if (dc > max_dc) {
            max_dc = dc;
        }
        if (dw > max_dw) {
            max_dw = dw;
        }
        if (dm > max_dmetric) {
            max_dmetric = dm;
        }
        TEST_ASSERT_TRUE(dc <= 8.0f);
        TEST_ASSERT_TRUE(dw <= 8.0f);
    }
    printf("QVGA/VGA equiv: max |dc|=%.2f (VGA px), max |dw|=%.2f (VGA px), max |dmetric|=%.3f\n",
           max_dc, max_dw, max_dmetric);
    TEST_ASSERT_TRUE(max_dmetric <= 0.15f);
    fixture_free(&fq);
    fixture_free(&fv);
}

/* 6. VGA 单帧耗时预算：搜索分辨率相同，预期与 QVGA 预算同量级（≤3ms 代理指标） */
static void test_vga_frame_budget(void)
{
    const int rounds = 50;
    make_ball(s_ref_img);
    fixture_t f;
    fixture_init(&f, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);

    track_cfg_t cfg;
    track_default_cfg(&cfg);
    cfg.lock_frames = 255; /* 一直停在 SEARCH：全图多尺度扫描 + 细化，最重路径 */
    track_set_cfg(f.ctx, &cfg);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(f.ctx, &f.ref));

    track_result_t res;
    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, 300, 180, 96, 96);
    double best = 1e9;
    double sum = 0.0;
    for (int i = 0; i < rounds; i++) {
        double t0 = now_us();
        process_frame(&f, s_frame, VGA_W, VGA_H, (uint32_t)i, 1000u + 33u * (uint32_t)i, &res);
        double dt = now_us() - t0;
        if (dt < best) {
            best = dt;
        }
        sum += dt;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_SEARCH, res.state);
    printf("track_process 640x480 SEARCH(命中): min %.3f ms, avg %.3f ms\n",
           best / 1000.0, sum / rounds / 1000.0);
    TEST_ASSERT_TRUE(best <= 3000.0);

    /* 空场景 SEARCH：只有全图扫描，没有细化 */
    fill_bg(s_frame, VGA_W, VGA_H);
    best = 1e9;
    sum = 0.0;
    for (int i = 0; i < rounds; i++) {
        double t0 = now_us();
        process_frame(&f, s_frame, VGA_W, VGA_H, 100u + (uint32_t)i,
                      3000u + 33u * (uint32_t)i, &res);
        double dt = now_us() - t0;
        if (dt < best) {
            best = dt;
        }
        sum += dt;
    }
    printf("track_process 640x480 SEARCH(空):   min %.3f ms, avg %.3f ms\n",
           best / 1000.0, sum / rounds / 1000.0);
    TEST_ASSERT_TRUE(best <= 3000.0);

    /* TRACK 态：只在预测位置附近搜 */
    track_default_cfg(&cfg);
    track_set_cfg(f.ctx, &cfg);
    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, 300, 180, 96, 96);
    for (uint32_t i = 0; i < 3; i++) {
        process_frame(&f, s_frame, VGA_W, VGA_H, i, 5000u + 33u * i, &res);
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    best = 1e9;
    sum = 0.0;
    for (int i = 0; i < rounds; i++) {
        double t0 = now_us();
        process_frame(&f, s_frame, VGA_W, VGA_H, 10u + (uint32_t)i,
                      5100u + 33u * (uint32_t)i, &res);
        double dt = now_us() - t0;
        if (dt < best) {
            best = dt;
        }
        sum += dt;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, res.state);
    printf("track_process 640x480 TRACK:        min %.3f ms, avg %.3f ms\n",
           best / 1000.0, sum / rounds / 1000.0);
    TEST_ASSERT_TRUE(best <= 3000.0);
    fixture_free(&f);
}

/* 7. VGA ROI 缓存：96×96 大框超出 12KiB 估算 → 自动回退原帧路径且逐帧
 *    等价；换 64KiB 能命中仍等价；40×40 小框在 12KiB 下可正向命中。 */
static void test_vga_roi_cache_fallback(void)
{
    make_ball(s_ref_img);

    /* 7a. 96×96 大框 + 12KiB：roi_prepare 估算 ~142×142 > 12288 → 恒回退 */
    fixture_t fa;
    fixture_t fb;
    fixture_init(&fa, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    fixture_init(&fb, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    uint8_t *buf12 = malloc(12288);
    TEST_ASSERT_NOT_NULL(buf12);
    track_set_roi_cache(fa.ctx, buf12, 12288);

    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, 300, 180, 96, 96);
    uint32_t now = 1000;
    track_result_t ra;
    track_result_t rb;
    uint32_t hits12 = 0;
    for (uint32_t i = 0; i < 8; i++) {
        process_frame(&fa, s_frame, VGA_W, VGA_H, i, now, &ra);
        process_frame(&fb, s_frame, VGA_W, VGA_H, i, now, &rb);
        now += 33;
        assert_result_equivalent(&ra, &rb);
        TEST_ASSERT_EQUAL_UINT32(0, rb.prof_roi_calls);
        hits12 += ra.prof_roi_calls;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, ra.state);
    TEST_ASSERT_EQUAL_UINT32(0, hits12);
    free(buf12);
    fixture_free(&fa);
    fixture_free(&fb);

    /* 7b. 同一场景换 64KiB：装得下 → 命中 >0 且输出仍与无缓存逐帧一致 */
    fixture_t fc;
    fixture_t fd;
    fixture_init(&fc, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    fixture_init(&fd, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    uint8_t *buf64 = malloc(65536);
    TEST_ASSERT_NOT_NULL(buf64);
    track_set_roi_cache(fc.ctx, buf64, 65536);

    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, 300, 180, 96, 96);
    now = 1000;
    uint32_t hits64 = 0;
    for (uint32_t i = 0; i < 8; i++) {
        process_frame(&fc, s_frame, VGA_W, VGA_H, i, now, &ra);
        process_frame(&fd, s_frame, VGA_W, VGA_H, i, now, &rb);
        now += 33;
        assert_result_equivalent(&ra, &rb);
        TEST_ASSERT_EQUAL_UINT32(0, rb.prof_roi_calls);
        hits64 += ra.prof_roi_calls;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, ra.state);
    TEST_ASSERT_TRUE(hits64 > 0);
    free(buf64);
    fixture_free(&fc);
    fixture_free(&fd);

    /* 7c. 40×40 小框 + 12KiB：ROI 估算 ~62×62 < 12288 → 命中 >0 且等价 */
    fixture_t fe;
    fixture_t ff;
    fixture_init(&fe, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    fixture_init(&ff, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    uint8_t *buf12b = malloc(12288);
    TEST_ASSERT_NOT_NULL(buf12b);
    track_set_roi_cache(fe.ctx, buf12b, 12288);

    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, 300, 180, 40, 40);
    now = 1000;
    uint32_t hits_small = 0;
    for (uint32_t i = 0; i < 8; i++) {
        process_frame(&fe, s_frame, VGA_W, VGA_H, i, now, &ra);
        process_frame(&ff, s_frame, VGA_W, VGA_H, i, now, &rb);
        now += 33;
        assert_result_equivalent(&ra, &rb);
        TEST_ASSERT_EQUAL_UINT32(0, rb.prof_roi_calls);
        hits_small += ra.prof_roi_calls;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, ra.state);
    printf("VGA roi cache: hits(12KiB,96px)=%u hits(64KiB,96px)=%u hits(12KiB,40px)=%u\n",
           (unsigned)hits12, (unsigned)hits64, (unsigned)hits_small);
    TEST_ASSERT_TRUE(hits_small > 0);
    free(buf12b);
    fixture_free(&fe);
    fixture_free(&ff);
}

/* 8. 框尺寸单位：默认 min/max=16..160 是 320 宽基准，VGA 下有效 32..320。
 *    - 96×96 目标锁定后宽度落在 [32,320]；
 *    - 显式 min=16,max=160 与默认配置行为完全一致（等效语义）；
 *    - 小目标 30×30 被下限抬到 32（未缩放下限是 16）；
 *    - 96×96 目标配 max_box_px=40（320 基准 → VGA 80）被夹到 80；
 *      配 max_box_px=60（VGA 120）不夹、框宽 94 左右 >60，证明上限乘了
 *      cfg_scale 而不是按 QVGA 原值 60 截断。 */
static void test_vga_box_units(void)
{
    make_ball(s_ref_img);

    /* 8a. 默认配置锁定 96×96：宽度 ∈ [32,320] */
    fixture_t fa;
    fixture_init(&fa, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, 300, 180, 96, 96);
    track_result_t ra;
    track_result_t rb;
    uint32_t now = 1000;
    for (uint32_t i = 0; i < 4; i++) {
        process_frame(&fa, s_frame, VGA_W, VGA_H, i, now, &ra);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, ra.state);
    TEST_ASSERT_TRUE(ra.w >= 32.0f);
    TEST_ASSERT_TRUE(ra.w <= 320.0f);

    /* 8b. 显式传 min_box_px=16, max_box_px=160（与默认值相同）：结果一致 */
    fixture_t fb;
    fixture_init(&fb, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    track_cfg_t cfg;
    track_default_cfg(&cfg);
    cfg.min_box_px = 16;
    cfg.max_box_px = 160;
    track_set_cfg(fb.ctx, &cfg);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fb.ctx, &fb.ref));
    now = 1000;
    for (uint32_t i = 0; i < 4; i++) {
        process_frame(&fb, s_frame, VGA_W, VGA_H, i, now, &rb);
        now += 33;
    }
    assert_result_equivalent(&ra, &rb);
    fixture_free(&fa);
    fixture_free(&fb);

    /* 8c. 小目标 30×30：下限按 cfg_scale 变成 32，而非 QVGA 的 16 */
    fixture_t fc;
    fixture_init(&fc, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, 300, 180, 30, 30);
    track_result_t rc;
    now = 1000;
    for (uint32_t i = 0; i < 4; i++) {
        process_frame(&fc, s_frame, VGA_W, VGA_H, i, now, &rc);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, rc.state);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 32.0f, rc.w);
    fixture_free(&fc);

    /* 8d. 上限按 cfg_scale 缩放：max_box_px=40 → VGA 80，96×96 目标夹到 80 */
    fixture_t fd;
    fixture_init(&fd, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    track_default_cfg(&cfg);
    cfg.max_box_px = 40;
    track_set_cfg(fd.ctx, &cfg);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fd.ctx, &fd.ref));
    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, 300, 180, 96, 96);
    track_result_t rd;
    now = 1000;
    for (uint32_t i = 0; i < 4; i++) {
        process_frame(&fd, s_frame, VGA_W, VGA_H, i, now, &rd);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, rd.state);
    TEST_ASSERT_FLOAT_WITHIN(1.5f, 80.0f, rd.w);
    fixture_free(&fd);

    /* 8e. max_box_px=60 → VGA 120：同一 96×96 目标不被夹到 QVGA 原值 60 */
    fixture_t fe;
    fixture_init(&fe, VGA_W, VGA_H, s_ref_img, REF_W, REF_H);
    track_default_cfg(&cfg);
    cfg.max_box_px = 60;
    track_set_cfg(fe.ctx, &cfg);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_set_ref(fe.ctx, &fe.ref));
    fill_bg(s_frame, VGA_W, VGA_H);
    draw_ref_target(s_frame, VGA_W, s_ref_img, REF_W, REF_H, 300, 180, 96, 96);
    track_result_t re;
    now = 1000;
    for (uint32_t i = 0; i < 4; i++) {
        process_frame(&fe, s_frame, VGA_W, VGA_H, i, now, &re);
        now += 33;
    }
    TEST_ASSERT_EQUAL_INT(TRACK_STATE_TRACK, re.state);
    printf("VGA box units: 96px default=%.1f, 30px min=%.1f, max40->%.1f, max60->%.1f\n",
           ra.w, rc.w, rd.w, re.w);
    TEST_ASSERT_TRUE(re.w > 60.0f);
    TEST_ASSERT_FLOAT_WITHIN(12.0f, 96.0f, re.w);
    fixture_free(&fe);
}

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_search_ds_and_ctx_size, "test_search_ds_and_ctx_size", __LINE__);
    UnityDefaultTestRun(test_vga_search_then_lock, "test_vga_search_then_lock", __LINE__);
    UnityDefaultTestRun(test_vga_moving_target, "test_vga_moving_target", __LINE__);
    UnityDefaultTestRun(test_vga_nonsquare_scale_stable, "test_vga_nonsquare_scale_stable", __LINE__);
    UnityDefaultTestRun(test_vga_equiv_qvga_relative, "test_vga_equiv_qvga_relative", __LINE__);
    UnityDefaultTestRun(test_vga_frame_budget, "test_vga_frame_budget", __LINE__);
    UnityDefaultTestRun(test_vga_roi_cache_fallback, "test_vga_roi_cache_fallback", __LINE__);
    UnityDefaultTestRun(test_vga_box_units, "test_vga_box_units", __LINE__);
)
