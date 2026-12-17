/* track_ref 行为测试：特征提取、判别力、直方图匹配、参数校验。 */
#include "unity.h"
#include "unity_runner.h"
#include "track_ref.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#define REF_W 48
#define REF_H 48
#define REF_BYTES (REF_W * REF_H * 2)
#define TPL_N (TRACK_TPL_SIZE * TRACK_TPL_SIZE)

void setUp(void) {}
void tearDown(void) {}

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

/* 灰色背景上的红色带白条小球：颜色和纹理都明显。 */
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

/* 四色象限 + 黑斜纹：多色且强纹理。 */
static void make_multi(uint8_t *img)
{
    for (int y = 0; y < REF_H; y++) {
        for (int x = 0; x < REF_W; x++) {
            int quad = (x >= REF_W / 2 ? 1 : 0) + (y >= REF_H / 2 ? 2 : 0);
            uint16_t px;
            switch (quad) {
            case 0: px = pack565(220, 40, 40); break;
            case 1: px = pack565(40, 200, 60); break;
            case 2: px = pack565(50, 70, 220); break;
            default: px = pack565(230, 220, 50); break;
            }
            if (((x + y) / 8) & 1) {
                px = pack565(20, 20, 20);
            }
            put_px(img, REF_W, x, y, px);
        }
    }
}

static void make_flat(uint8_t *img, uint16_t px)
{
    for (int y = 0; y < REF_H; y++) {
        for (int x = 0; x < REF_W; x++) {
            put_px(img, REF_W, x, y, px);
        }
    }
}

/* 均匀随机 RGB565 噪声：LCG 保证可复现。 */
static void make_noise(uint8_t *img)
{
    uint32_t s = 0x12345678u;
    for (int y = 0; y < REF_H; y++) {
        for (int x = 0; x < REF_W; x++) {
            s = s * 1664525u + 1013904223u;
            put_px(img, REF_W, x, y, (uint16_t)(s >> 16));
        }
    }
}

static uint16_t get_px(const uint8_t *img, int w, int x, int y)
{
    const uint8_t *p = img + ((size_t)y * (size_t)w + (size_t)x) * 2u;
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* 把整幅 RGB565 图的像素颜色乘上同一个系数（截到 0..255 再重新量化），
 * 模拟曝光/光照整体变化。 */
static void scale_image(const uint8_t *src, uint8_t *dst, int w, int h, float scale)
{
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            uint16_t px = get_px(src, w, x, y);
            uint32_t r = (px >> 11) & 0x1Fu;
            uint32_t g = (px >> 5) & 0x3Fu;
            uint32_t b = px & 0x1Fu;
            r = (r << 3) | (r >> 2);
            g = (g << 2) | (g >> 4);
            b = (b << 3) | (b >> 2);
            int nr = (int)lroundf((float)r * scale);
            int ng = (int)lroundf((float)g * scale);
            int nb = (int)lroundf((float)b * scale);
            if (nr > 255) nr = 255;
            if (ng > 255) ng = 255;
            if (nb > 255) nb = 255;
            put_px(dst, w, x, y, pack565((uint8_t)nr, (uint8_t)ng, (uint8_t)nb));
        }
    }
}

static uint8_t lut_peak(const track_ref_t *ref)
{
    uint8_t peak = 0;
    for (int i = 0; i < TRACK_HIST_BINS; i++) {
        if (ref->lut[i] > peak) {
            peak = ref->lut[i];
        }
    }
    return peak;
}

static float tpl_mean(const track_ref_t *ref)
{
    int sum = 0;
    for (int i = 0; i < TPL_N; i++) {
        sum += ref->tpl[i];
    }
    return (float)sum / (float)TPL_N;
}

/* 1. 小球参考图：lut 峰值 255、模板近似零均值、判别力够用 */
static void test_build_ball_features(void)
{
    static uint8_t img[REF_BYTES];
    track_ref_t ref;
    make_ball(img);

    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(img, REF_W, REF_H, &ref));
    TEST_ASSERT_EQUAL_UINT16(REF_W, ref.w);
    TEST_ASSERT_EQUAL_UINT16(REF_H, ref.h);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, ref.aspect);
    TEST_ASSERT_EQUAL_UINT8(255, lut_peak(&ref));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 128.0f, tpl_mean(&ref));
    TEST_ASSERT_TRUE(ref.tpl_norm > 100.0f);
    TEST_ASSERT_TRUE(ref.distinct > 0.3f);

    /* 红色目标像素接近满置信度，灰色背景像素被压得很低。 */
    TEST_ASSERT_EQUAL_UINT8(255, track_ref_backproject(&ref, pack565(215, 30, 30)));
    TEST_ASSERT_TRUE(track_ref_backproject(&ref, pack565(118, 118, 118)) < 40);
    TEST_ASSERT_EQUAL_UINT8(0, track_ref_backproject(&ref, pack565(40, 60, 200)));
}

/* 2. 直方图匹配：自己匹配自己接近 1，无关 patch 明显低 */
static void test_hist_match(void)
{
    static uint8_t ball[REF_BYTES];
    static uint8_t gray[REF_BYTES];
    static uint8_t green[REF_BYTES];
    track_ref_t ref;
    make_ball(ball);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(ball, REF_W, REF_H, &ref));

    TEST_ASSERT_TRUE(track_ref_hist_match(&ref, ball, REF_W, REF_H) > 0.95f);

    /* 中等灰带轻微纹理：和参考图的背景同色，但颜色模型的主体是红。 */
    for (int y = 0; y < REF_H; y++) {
        for (int x = 0; x < REF_W; x++) {
            int v = 112 + ((x * 7 + y * 13) % 9) - 4;
            put_px(gray, REF_W, x, y, pack565((uint8_t)v, (uint8_t)v, (uint8_t)v));
            uint16_t px = (((x / 4) + (y / 4)) & 1) ? pack565(30, 170, 50) : pack565(90, 220, 110);
            put_px(green, REF_W, x, y, px);
        }
    }
    TEST_ASSERT_TRUE(track_ref_hist_match(&ref, gray, REF_W, REF_H) < 0.5f);
    TEST_ASSERT_TRUE(track_ref_hist_match(&ref, green, REF_W, REF_H) < 0.5f);

    TEST_ASSERT_EQUAL_FLOAT(0.0f, track_ref_hist_match(NULL, ball, REF_W, REF_H));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, track_ref_hist_match(&ref, NULL, REF_W, REF_H));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, track_ref_hist_match(&ref, ball, 0, REF_H));
}

/* 2b. 带行距的直方图匹配：同一 40×40 patch 按 dense（stride=80）和固定
 *     行距（stride=96、行尾 padding 填 0xAA）存放，结果必须一致；紧排行距
 *     时与原 track_ref_hist_match 完全一致。 */
static void test_hist_match_stride(void)
{
    static uint8_t ball[REF_BYTES];
    track_ref_t ref;
    make_ball(ball);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(ball, REF_W, REF_H, &ref));

    enum { PW = 40, PH = 40, PATCH_STRIDE_BYTES = 96 };
    static uint8_t dense[PW * PH * 2];
    static uint8_t padded[PATCH_STRIDE_BYTES * PH];
    memset(dense, 0x55, sizeof(dense));
    memset(padded, 0xAA, sizeof(padded));
    /* 从参考图中心裁 40×40 作为 patch，分别按两种行距摆放。 */
    for (int y = 0; y < PH; y++) {
        for (int x = 0; x < PW; x++) {
            const uint8_t *src = ball + ((size_t)(4 + y) * REF_W + (size_t)(4 + x)) * 2u;
            uint8_t *d = dense + ((size_t)y * PW + (size_t)x) * 2u;
            uint8_t *p = padded + (size_t)y * PATCH_STRIDE_BYTES + (size_t)x * 2u;
            d[0] = src[0];
            d[1] = src[1];
            p[0] = src[0];
            p[1] = src[1];
        }
    }

    const float h_dense = track_ref_hist_match_stride(&ref, dense, PW, PH, PW * 2);
    const float h_padded = track_ref_hist_match_stride(&ref, padded, PW, PH, PATCH_STRIDE_BYTES);
    const float h_orig = track_ref_hist_match(&ref, dense, PW, PH);
    TEST_ASSERT_EQUAL_FLOAT(h_dense, h_padded);
    TEST_ASSERT_EQUAL_FLOAT(h_dense, h_orig);
    TEST_ASSERT_TRUE(h_dense > 0.3f);

    /* 行距小于一行像素字节数或空指针按非法参数返回 0。 */
    TEST_ASSERT_EQUAL_FLOAT(0.0f, track_ref_hist_match_stride(&ref, dense, PW, PH, PW * 2 - 2));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, track_ref_hist_match_stride(NULL, dense, PW, PH, PW * 2));
}

/* 3. 非法尺寸与空指针 */
static void test_invalid_args(void)
{
    static uint8_t img[REF_BYTES];
    track_ref_t ref;
    make_ball(img);

    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_ref_build(NULL, REF_W, REF_H, &ref));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_ref_build(img, REF_W, REF_H, NULL));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_ref_build(img, TRACK_REF_MIN_W - 1, REF_H, &ref));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_ref_build(img, REF_W, TRACK_REF_MIN_H - 1, &ref));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_ref_build(img, TRACK_REF_MAX_W + 1, REF_H, &ref));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_ref_build(img, REF_W, TRACK_REF_MAX_H + 1, &ref));
    TEST_ASSERT_EQUAL_INT(ESP_ERR_INVALID_ARG, track_ref_build(img, 0, 0, &ref));

    /* 边界尺寸可用 */
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(img, TRACK_REF_MIN_W, TRACK_REF_MIN_H, &ref));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(img, TRACK_REF_MAX_W, TRACK_REF_MAX_H, &ref));

    TEST_ASSERT_EQUAL_UINT8(0, track_ref_backproject(NULL, pack565(215, 30, 30)));
}

/* 4. 纯色图没有判别力 */
static void test_flat_image_not_distinct(void)
{
    static uint8_t img[REF_BYTES];
    track_ref_t ref;
    make_flat(img, pack565(200, 60, 40));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(img, REF_W, REF_H, &ref));
    TEST_ASSERT_TRUE(ref.distinct < TRACK_REF_MIN_DISTINCT);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ref.tpl_norm);

    /* 纯灰同样不行 */
    make_flat(img, pack565(128, 128, 128));
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(img, REF_W, REF_H, &ref));
    TEST_ASSERT_TRUE(ref.distinct < TRACK_REF_MIN_DISTINCT);
}

/* 5. 色噪声的图没有判别力：颜色摊到几百个 bin 上，模板也没有可重复的结构。
 *    单色（灰）噪声的颜色熵和普通多色图一样低，靠结构保持度挡住。 */
static void test_noise_image_not_distinct(void)
{
    static uint8_t img[REF_BYTES];
    track_ref_t ref;
    make_noise(img);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(img, REF_W, REF_H, &ref));
    TEST_ASSERT_TRUE(ref.distinct < TRACK_REF_MIN_DISTINCT);

    uint32_t s = 0x2468ACE1u;
    for (int y = 0; y < REF_H; y++) {
        for (int x = 0; x < REF_W; x++) {
            s = s * 1664525u + 1013904223u;
            uint8_t v = (uint8_t)(s >> 24);
            put_px(img, REF_W, x, y, pack565(v, v, v));
        }
    }
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(img, REF_W, REF_H, &ref));
    TEST_ASSERT_TRUE(ref.distinct < TRACK_REF_MIN_DISTINCT);
}

/* 6. 强纹理多色图判别力明显 */
static void test_multi_color_texture_distinct(void)
{
    static uint8_t img[REF_BYTES];
    track_ref_t ref;
    make_multi(img);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(img, REF_W, REF_H, &ref));
    TEST_ASSERT_TRUE(ref.distinct > 0.3f);
    TEST_ASSERT_EQUAL_UINT8(255, lut_peak(&ref));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 128.0f, tpl_mean(&ref));
}

/* 7. 曝光/光照整体偏移不影响识别：亮度乘 0.75 / 1.4 后，直方图匹配度
 *    仍明显高于无关颜色 patch，目标色像素反投影也仍落在 LUT 容差内。 */
static void test_exposure_shift_robustness(void)
{
    static uint8_t ball[REF_BYTES];
    static uint8_t dark[REF_BYTES];
    static uint8_t bright[REF_BYTES];
    static uint8_t green[REF_BYTES];
    track_ref_t ref;
    make_ball(ball);
    TEST_ASSERT_EQUAL_INT(ESP_OK, track_ref_build(ball, REF_W, REF_H, &ref));

    scale_image(ball, dark, REF_W, REF_H, 0.75f);
    scale_image(ball, bright, REF_W, REF_H, 1.4f);
    for (int y = 0; y < REF_H; y++) {
        for (int x = 0; x < REF_W; x++) {
            uint16_t px = (((x / 4) + (y / 4)) & 1) ? pack565(30, 170, 50) : pack565(90, 220, 110);
            put_px(green, REF_W, x, y, px);
        }
    }

    float h_self = track_ref_hist_match(&ref, ball, REF_W, REF_H);
    float h_dark = track_ref_hist_match(&ref, dark, REF_W, REF_H);
    float h_bright = track_ref_hist_match(&ref, bright, REF_W, REF_H);
    float h_green = track_ref_hist_match(&ref, green, REF_W, REF_H);

    TEST_ASSERT_TRUE(h_self > 0.95f);
    TEST_ASSERT_TRUE(h_dark > 0.15f);
    TEST_ASSERT_TRUE(h_bright > 0.15f);
    TEST_ASSERT_TRUE(h_dark > h_green + 0.08f);
    TEST_ASSERT_TRUE(h_bright > h_green + 0.08f);

    /* 球心 (23,23) 是红色目标像素；偏移后查表仍应有可观的置信度。 */
    TEST_ASSERT_TRUE(track_ref_backproject(&ref, get_px(dark, REF_W, 23, 23)) > 30);
    TEST_ASSERT_TRUE(track_ref_backproject(&ref, get_px(bright, REF_W, 23, 23)) > 30);
}

/* 旧版 px_bin（两处 C 整数除法）留作参考实现：LUT 版必须对全部 65,536
 * 个 RGB565 取值与它逐值相等，包括负被除数的向零截断。 */
static uint32_t px_bin_division_ref(uint16_t px)
{
    uint32_t r = (px >> 11) & 0x1Fu;
    uint32_t g = (px >> 5) & 0x3Fu;
    uint32_t b = px & 0x1Fu;
    r = (r << 3) | (r >> 2);
    g = (g << 2) | (g >> 4);
    b = (b << 3) | (b >> 2);

    uint32_t mx = (r > g) ? ((r > b) ? r : b) : ((g > b) ? g : b);
    uint32_t mn = (r < g) ? ((r < b) ? r : b) : ((g < b) ? g : b);
    uint32_t d = mx - mn;

    int32_t h = 0;
    if (d != 0u) {
        int32_t num;
        int32_t base;
        if (mx == r) {
            num = (int32_t)g - (int32_t)b;
            base = 0;
        } else if (mx == g) {
            num = (int32_t)b - (int32_t)r;
            base = 512;
        } else {
            num = (int32_t)r - (int32_t)g;
            base = 1024;
        }
        h = base + (num * 256) / (int32_t)d;
        h &= 1535;
    }
    uint32_t hb = ((uint32_t)h * 683u) >> 16;
    uint32_t sb = (mx == 0u) ? 0u : (((d * 255u) / mx) >> 5);
    uint32_t vb = mx >> 6;
    return (hb << 5) | (sb << 2) | vb;
}

/* 8. 倒数 LUT 版 px_bin 必须与旧整数除法逐值完全一致：穷举全部 RGB565。 */
static void test_px_bin_lut_matches_division(void)
{
    for (uint32_t px = 0; px <= 0xFFFFu; px++) {
        const uint32_t expected = px_bin_division_ref((uint16_t)px);
        const uint32_t actual = track_ref_px_bin((uint16_t)px);
        TEST_ASSERT_EQUAL_UINT32(expected, actual);
        TEST_ASSERT_TRUE(actual < TRACK_HIST_BINS);
    }
}

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_build_ball_features, "test_build_ball_features", __LINE__);
    UnityDefaultTestRun(test_hist_match, "test_hist_match", __LINE__);
    UnityDefaultTestRun(test_hist_match_stride, "test_hist_match_stride", __LINE__);
    UnityDefaultTestRun(test_invalid_args, "test_invalid_args", __LINE__);
    UnityDefaultTestRun(test_flat_image_not_distinct, "test_flat_image_not_distinct", __LINE__);
    UnityDefaultTestRun(test_noise_image_not_distinct, "test_noise_image_not_distinct", __LINE__);
    UnityDefaultTestRun(test_multi_color_texture_distinct, "test_multi_color_texture_distinct", __LINE__);
    UnityDefaultTestRun(test_exposure_shift_robustness, "test_exposure_shift_robustness", __LINE__);
    UnityDefaultTestRun(test_px_bin_lut_matches_division, "test_px_bin_lut_matches_division", __LINE__);
)
