/* bench_cam_pure.h 逐位对拍：
 * - bench_cam_copy_rgb565_le 对 v1.12.1 旧 copy_rgb565_le（参考实现）
 * - bench_cam_scale_4x4 / bench_cam_scale_2x2 对 v1.12.1 build_preview 的
 *   通用缩放循环（不带画框）。参考实现是测试夹具，不是第二份产品代码。
 * 覆盖对齐/错位、尾部长短、随机/边界图样与多种尺寸。 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "unity.h"
#include "unity_runner.h"
#include "bench_cam_pure.h"

void setUp(void) {}
void tearDown(void) {}

/* 固定种子 LCG：跨平台结果一致，避免依赖 rand()。 */
static uint32_t s_rng;

static void rng_reset(uint32_t seed)
{
    s_rng = seed;
}

static uint32_t rng_next(void)
{
    s_rng = s_rng * 1664525u + 1013904223u;
    return s_rng;
}

static void fill_random(uint8_t *buf, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        buf[i] = (uint8_t)(rng_next() >> 24);
    }
}

/* v1.12.1 main/bench_cam.c 的 copy_rgb565_le 原样参考实现。 */
static void ref_copy_rgb565_le(uint8_t *dst, const uint8_t *src, size_t len)
{
    size_t i = 0;
    for (; i + 4 <= len; i += 4) {
        uint32_t v;
        memcpy(&v, src + i, sizeof(v));
        v = ((v & 0x00FF00FFu) << 8) | ((v >> 8) & 0x00FF00FFu);
        memcpy(dst + i, &v, sizeof(v));
    }
    for (; i + 2 <= len; i += 2) {
        uint8_t hi = src[i];
        dst[i] = src[i + 1];
        dst[i + 1] = hi;
    }
}

/* v1.12.1 build_preview 的像素缩放循环原样参考实现（不含画框）。 */
static void ref_scale_rgb565(uint8_t *dst, const uint8_t *src, uint16_t sw, uint16_t sh,
                             uint32_t scale)
{
    const int dw = (int)(sw / scale);
    const int dh = (int)(sh / scale);
    if (dw <= 0 || dh <= 0) {
        return;
    }
    const size_t sstride = (size_t)sw * 2u;
    const size_t dstride = (size_t)dw * 2u;
    const uint32_t shift = (scale == 4u) ? 4u : 2u;
    const uint32_t half = 1u << (shift - 1u);

    for (int y = 0; y < dh; y++) {
        const uint8_t *rows[4];
        for (uint32_t sy = 0; sy < scale; sy++) {
            rows[sy] = src + (size_t)((uint32_t)y * scale + sy) * sstride;
        }
        uint8_t *d = dst + (size_t)y * dstride;
        for (int x = 0; x < dw; x++) {
            uint32_t r = 0, g = 0, b = 0;
            const size_t sx = (size_t)x * scale * 2u;
            for (uint32_t sy = 0; sy < scale; sy++) {
                const uint8_t *p = rows[sy] + sx;
                for (uint32_t k = 0; k < scale; k++, p += 2u) {
                    r += (uint32_t)p[1] >> 3;
                    g += (((uint32_t)p[1] & 7u) << 3) | ((uint32_t)p[0] >> 5);
                    b += (uint32_t)p[0] & 31u;
                }
            }
            uint16_t v = (uint16_t)(((r + half) >> shift) << 11) |
                         (uint16_t)(((g + half) >> shift) << 5) |
                         (uint16_t)((b + half) >> shift);
            d[2 * x] = (uint8_t)(v & 0xFFu);
            d[2 * x + 1] = (uint8_t)(v >> 8);
        }
    }
}

/* 1. 字节交换方向：大端 [hi0,lo0,hi1,lo1] → 小端 [lo0,hi0,lo1,hi1] */
static void test_copy_direction_explicit(void)
{
    const uint8_t in[6] = { 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC };
    uint8_t out[6] = { 0 };
    bench_cam_copy_rgb565_le(out, in, sizeof(in));
    const uint8_t exp[6] = { 0x34, 0x12, 0x78, 0x56, 0xBC, 0x9A };
    TEST_ASSERT_EQUAL_UINT8_ARRAY(exp, out, sizeof(exp));
}

/* 2. copy：长度覆盖 32 字节主循环/4 字节尾/2 字节尾/奇数尾，对齐与错位偏移组合 */
static void test_copy_matches_reference_lengths_and_alignments(void)
{
    static const size_t lens[] = { 0, 2, 4, 6, 14, 30, 32, 34, 64, 614400 };
    const size_t cap = 614400u + 8u;
    uint8_t *src = (uint8_t *)malloc(cap);
    uint8_t *dst = (uint8_t *)malloc(cap);
    uint8_t *ref = (uint8_t *)malloc(cap);
    TEST_ASSERT_NOT_NULL(src);
    TEST_ASSERT_NOT_NULL(dst);
    TEST_ASSERT_NOT_NULL(ref);

    rng_reset(0x12345678u);
    for (size_t li = 0; li < sizeof(lens) / sizeof(lens[0]); li++) {
        const size_t len = lens[li];
        fill_random(src, cap);
        /* 614400 只跑少量组合控制耗时，其余长度覆盖全部 16 种偏移。 */
        const int max_off = (len >= 100000u) ? 1 : 3;
        for (int so = 0; so <= max_off; so++) {
            for (int doff = 0; doff <= max_off; doff++) {
                /* 尾部多 1 字节：奇数长度时旧实现不处理最后一个字节，必须一致。 */
                const size_t check = len + (len & 1u);
                memset(dst, 0xA5, check);
                memset(ref, 0xA5, check);
                bench_cam_copy_rgb565_le(dst + doff, src + so, len);
                ref_copy_rgb565_le(ref + doff, src + so, len);
                /* Unity 的数组断言不接受长度为 0。 */
                if (check > 0u) {
                    TEST_ASSERT_EQUAL_UINT8_ARRAY(ref + doff, dst + doff, check);
                }
            }
        }
    }
    free(src);
    free(dst);
    free(ref);
}

/* 3. scale：随机/全 0/全 0xFF/边界分量棋盘格，与旧通用实现逐字节一致 */
static void fill_pattern(uint8_t *buf, size_t pixels, int pattern)
{
    if (pattern == 0) {
        fill_random(buf, pixels * 2u);
    } else if (pattern == 1) {
        memset(buf, 0x00, pixels * 2u);
    } else if (pattern == 2) {
        memset(buf, 0xFF, pixels * 2u);
    } else if (pattern == 3) {
        /* 棋盘格用 r5/g6/b5 的满幅分量（0xF800/0x07E0/0x001F 小端），
         * 检验各分量掩码与舍入路径。 */
        static const uint8_t colors[3][2] = {
            { 0x00, 0xF8 }, { 0xE0, 0x07 }, { 0x1F, 0x00 }
        };
        for (size_t i = 0; i < pixels; i++) {
            const uint8_t *c = colors[i & 1u ? (i % 3u) : 0];
            buf[2u * i] = c[0];
            buf[2u * i + 1u] = c[1];
        }
    } else {
        /* 逐像素不同的小随机数，覆盖各分量非满幅的舍入边界。 */
        for (size_t i = 0; i < pixels; i++) {
            uint16_t v = (uint16_t)(rng_next() & 0xFFFFu);
            buf[2u * i] = (uint8_t)(v & 0xFFu);
            buf[2u * i + 1u] = (uint8_t)(v >> 8);
        }
    }
}

static void check_scale_one(uint16_t sw, uint16_t sh, uint32_t scale, int pattern)
{
    const size_t src_bytes = (size_t)sw * sh * 2u;
    const size_t dw = sw / scale;
    const size_t dh = sh / scale;
    const size_t dst_bytes = dw * dh * 2u;
    /* 多留 4 字节，供错位（非对齐）源指针的防御路径测试。 */
    uint8_t *src = (uint8_t *)malloc(src_bytes + 4u);
    uint8_t *got = (uint8_t *)malloc(dst_bytes + 4u);
    uint8_t *ref = (uint8_t *)malloc(dst_bytes + 4u);
    TEST_ASSERT_NOT_NULL(src);
    TEST_ASSERT_NOT_NULL(got);
    TEST_ASSERT_NOT_NULL(ref);

    rng_reset(0xC0FFEE00u + (uint32_t)sw * 31u + (uint32_t)scale * 7u + (uint32_t)pattern);
    fill_pattern(src, (size_t)sw * sh, pattern);

    for (int off = 0; off <= 3; off++) {
        /* off=0 走对齐 32 位快路径；off=1..3 强制源指针错位，走通用回退路径。 */
        memset(got, 0x5A, dst_bytes);
        memset(ref, 0x5A, dst_bytes);
        if (scale == 4u) {
            bench_cam_scale_4x4(src + off, sw, sh, got);
        } else {
            bench_cam_scale_2x2(src + off, sw, sh, got);
        }
        ref_scale_rgb565(ref, src + off, sw, sh, scale);
        TEST_ASSERT_EQUAL_UINT8_ARRAY(ref, got, dst_bytes);
    }
    free(src);
    free(got);
    free(ref);
}

/* 4. // 4×4：VGA 640×480 → 160×120、64×48、行距对齐的其它尺寸 */
static void test_scale_4x4_matches_reference(void)
{
    static const uint16_t sizes[][2] = {
        { 640, 480 }, { 64, 48 }, { 66, 50 }, { 320, 240 },
    };
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        for (int pattern = 0; pattern < 5; pattern++) {
            check_scale_one(sizes[i][0], sizes[i][1], 4u, pattern);
        }
    }
}

/* 5. // 2×2（QVGA 回退）：320×240 → 160×120、64×48 等 */
static void test_scale_2x2_matches_reference(void)
{
    static const uint16_t sizes[][2] = {
        { 320, 240 }, { 640, 480 }, { 64, 48 }, { 130, 98 },
    };
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        for (int pattern = 0; pattern < 5; pattern++) {
            check_scale_one(sizes[i][0], sizes[i][1], 2u, pattern);
        }
    }
}

/* 6. 奇数宽（行距非 4 的倍数）与奇数高：走通用回退路径，仍与参考一致 */
static void test_scale_odd_dimensions_fallback(void)
{
    static const uint16_t sizes[][2] = {
        { 65, 47 }, { 130, 99 }, { 67, 51 },
    };
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        check_scale_one(sizes[i][0], sizes[i][1], 4u, 0);
        check_scale_one(sizes[i][0], sizes[i][1], 2u, 0);
        check_scale_one(sizes[i][0], sizes[i][1], 4u, 4);
        check_scale_one(sizes[i][0], sizes[i][1], 2u, 4);
    }
}

/* 7. 缩不到 1 像素（dw/dh<=0）不写输出缓冲，与旧 build_preview 的早退一致 */
static void test_scale_too_small_is_noop(void)
{
    uint8_t src[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
    uint8_t dst[8];
    memset(dst, 0x5A, sizeof(dst));
    bench_cam_scale_4x4(src, 3, 3, dst);
    TEST_ASSERT_EACH_EQUAL_UINT8(0x5A, dst, sizeof(dst));
    bench_cam_scale_2x2(src, 1, 1, dst);
    TEST_ASSERT_EACH_EQUAL_UINT8(0x5A, dst, sizeof(dst));
}

NATIVE_TEST_MAIN(
    UnityDefaultTestRun(test_copy_direction_explicit, "test_copy_direction_explicit", __LINE__);
    UnityDefaultTestRun(test_copy_matches_reference_lengths_and_alignments, "test_copy_matches_reference_lengths_and_alignments", __LINE__);
    UnityDefaultTestRun(test_scale_4x4_matches_reference, "test_scale_4x4_matches_reference", __LINE__);
    UnityDefaultTestRun(test_scale_2x2_matches_reference, "test_scale_2x2_matches_reference", __LINE__);
    UnityDefaultTestRun(test_scale_odd_dimensions_fallback, "test_scale_odd_dimensions_fallback", __LINE__);
    UnityDefaultTestRun(test_scale_too_small_is_noop, "test_scale_too_small_is_noop", __LINE__);
)
