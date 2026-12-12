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

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_build_ball_features, "test_build_ball_features", __LINE__);
    UnityDefaultTestRun(test_hist_match, "test_hist_match", __LINE__);
    UnityDefaultTestRun(test_invalid_args, "test_invalid_args", __LINE__);
    UnityDefaultTestRun(test_flat_image_not_distinct, "test_flat_image_not_distinct", __LINE__);
    UnityDefaultTestRun(test_noise_image_not_distinct, "test_noise_image_not_distinct", __LINE__);
    UnityDefaultTestRun(test_multi_color_texture_distinct, "test_multi_color_texture_distinct", __LINE__);
)
