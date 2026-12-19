/* bench_cam 的纯 C 像素热点：RGB565 字节交换拷贝 + 预览盒式缩放。
 * 不依赖 IDF，固件（bench_cam.c）与宿主机测试（test_cam_scale.c）共用同一份实现，
 * 避免两份拷贝漂移。测试里只保留 v1.12.1 旧实现作为逐位对拍的参考。 */
#ifndef BENCH_CAM_PURE_H
#define BENCH_CAM_PURE_H

#include <stddef.h>
#include <stdint.h>

/* 对齐前提下的 32 位读写：may_alias 关掉严格别名 UB，但仍要求调用方保证
 * 指针 4 字节对齐——否则 Xtensa 上不能直接用 l32i/s32i（见各函数入口的对齐检查）。 */
typedef uint32_t __attribute__((may_alias)) bench_cam_u32a_t;

static inline uint32_t bench_cam_load_u32(const uint8_t *p)
{
    return *(const bench_cam_u32a_t *)p;
}

static inline void bench_cam_store_u32(uint8_t *p, uint32_t v)
{
    *(bench_cam_u32a_t *)p = v;
}

/* 两个 RGB565 像素的字节交换：输入 [hi0,lo0,hi1,lo1] → 输出 [lo0,hi0,lo1,hi1]。
 * 用掩码移位而不是 __builtin_bswap32，避免 GCC 生成 __bswapsi2 库调用
 * （Xtensa 没有 bswap 指令，-Os/-O2 下模式匹配会调 libgcc）。 */
static inline uint32_t bench_cam_swap_rgb565_pair(uint32_t v)
{
    return ((v & 0x00FF00FFu) << 8) | ((v >> 8) & 0x00FF00FFu);
}

/* 传感器（大端 RGB565）→ 槽（小端 uint16）的拷贝，语义与 v1.12.1 的
 * copy_rgb565_le 逐字节一致：4 字节主循环 + 2 字节尾循环，奇数尾字节不动。
 * 4 字节路径要求 src/dst 都对齐（DMA 帧缓冲与内部/PSRAM 槽都是对齐的），
 * 不对齐时退回 2 字节循环，绝不假设 PSRAM 支持未对齐 32 位访问。 */
static inline void bench_cam_copy_rgb565_le(uint8_t *dst, const uint8_t *src, size_t len)
{
    size_t i = 0;
    if ((((uintptr_t)src | (uintptr_t)dst) & 3u) == 0u) {
        /* 32 字节/轮 = 8 个字：循环体足够大，-O2 下不会被调用开销淹没。 */
        for (; i + 32u <= len; i += 32u) {
            bench_cam_store_u32(dst + i + 0u,
                bench_cam_swap_rgb565_pair(bench_cam_load_u32(src + i + 0u)));
            bench_cam_store_u32(dst + i + 4u,
                bench_cam_swap_rgb565_pair(bench_cam_load_u32(src + i + 4u)));
            bench_cam_store_u32(dst + i + 8u,
                bench_cam_swap_rgb565_pair(bench_cam_load_u32(src + i + 8u)));
            bench_cam_store_u32(dst + i + 12u,
                bench_cam_swap_rgb565_pair(bench_cam_load_u32(src + i + 12u)));
            bench_cam_store_u32(dst + i + 16u,
                bench_cam_swap_rgb565_pair(bench_cam_load_u32(src + i + 16u)));
            bench_cam_store_u32(dst + i + 20u,
                bench_cam_swap_rgb565_pair(bench_cam_load_u32(src + i + 20u)));
            bench_cam_store_u32(dst + i + 24u,
                bench_cam_swap_rgb565_pair(bench_cam_load_u32(src + i + 24u)));
            bench_cam_store_u32(dst + i + 28u,
                bench_cam_swap_rgb565_pair(bench_cam_load_u32(src + i + 28u)));
        }
        for (; i + 4u <= len; i += 4u) {
            bench_cam_store_u32(dst + i,
                bench_cam_swap_rgb565_pair(bench_cam_load_u32(src + i)));
        }
    }
    for (; i + 2u <= len; i += 2u) {
        uint8_t hi = src[i];
        dst[i] = src[i + 1];
        dst[i + 1] = hi;
    }
}

/* 通用 scale×scale 盒式平均，公式与 v1.12.1 build_preview 的像素循环逐位一致：
 * 直接对 r5/g6/b5 求和，4×4 用 (sum+8)>>4、2×2 用 (sum+2)>>2。作为未对齐
 * 防御路径保留，宿主测试也拿旧公式对拍。 */
static void __attribute__((noinline))
bench_cam_scale_generic(const uint8_t *src, uint16_t sw, uint16_t sh, uint8_t *dst,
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

/* 从一个小端 RGB565 32 位字（2 像素）累加 r5/g6/b5 分量。 */
#define BENCH_CAM_ACC_WORD(w, sr, sg, sb)              \
    do {                                               \
        uint32_t p0_ = (w) & 0xFFFFu;                  \
        uint32_t p1_ = (w) >> 16;                      \
        (sr) += ((p0_ >> 11) & 31u) + ((p1_ >> 11) & 31u); \
        (sg) += ((p0_ >> 5) & 63u) + ((p1_ >> 5) & 63u);   \
        (sb) += (p0_ & 31u) + (p1_ & 31u);             \
    } while (0)

/* 4×4 盒式平均：输出 dw=sw/4 × dh=sh/4（VGA 640×480 → 160×120）。
 * 4 行 × 每像素 4 输入像素 = 每行读 2 个 32 位字，共 8 字。
 * 与旧通用实现代数等价：p 为小端 RGB565 时 r=(p>>11)&31、g=(p>>5)&63、b=p&31，
 * 与旧代码从字节拆出的 r5/g6/b5 完全相同；整数加法无溢出、顺序无关。
 * 源指针或行距不对齐（非偶宽）时退回通用逐字节循环。 */
static void __attribute__((noinline))
bench_cam_scale_4x4(const uint8_t *src, uint16_t sw, uint16_t sh, uint8_t *dst_pw_dh)
{
    const int dw = (int)(sw / 4u);
    const int dh = (int)(sh / 4u);
    if (dw <= 0 || dh <= 0) {
        return;
    }
    const size_t sstride = (size_t)sw * 2u;
    const size_t dstride = (size_t)dw * 2u;
    if ((((uintptr_t)src & 3u) != 0u) || ((sstride & 3u) != 0u)) {
        bench_cam_scale_generic(src, sw, sh, dst_pw_dh, 4u);
        return;
    }
    const size_t stride_w = sstride / 4u;
    for (int y = 0; y < dh; y++) {
        const bench_cam_u32a_t *row =
            (const bench_cam_u32a_t *)(src + (size_t)(y * 4) * sstride);
        uint8_t *d = dst_pw_dh + (size_t)y * dstride;
        for (int x = 0; x < dw; x++) {
            const bench_cam_u32a_t *p = row + (size_t)x * 2u;
            uint32_t sr = 0, sg = 0, sb = 0;
            /* 逐行累加：每行 2 个 word 读完立刻并入 sum。一次持 4 行 8 个
             * word 会超过 Xtensa 可用寄存器导致溢出；这样内层循环体无栈访问。 */
            for (uint32_t sy = 0; sy < 4u; sy++) {
                BENCH_CAM_ACC_WORD(p[0], sr, sg, sb);
                BENCH_CAM_ACC_WORD(p[1], sr, sg, sb);
                p += stride_w;
            }
            uint16_t v = (uint16_t)(((sr + 8u) >> 4) << 11) |
                         (uint16_t)(((sg + 8u) >> 4) << 5) |
                         (uint16_t)((sb + 8u) >> 4);
            d[2 * x] = (uint8_t)(v & 0xFFu);
            d[2 * x + 1] = (uint8_t)(v >> 8);
        }
    }
}

/* 2×2 盒式平均：输出 dw=sw/2 × dh=sh/2（QVGA 320×240 → 160×120）。
 * 每输出像素读 2 行各 1 个 32 位字（每行 2 像素），(sum+2)>>2 与旧实现一致。
 * 不写成运行时 scale 的通用循环，保持常量折叠；不对齐时退回通用实现。 */
static void __attribute__((noinline))
bench_cam_scale_2x2(const uint8_t *src, uint16_t sw, uint16_t sh, uint8_t *dst_pw_dh)
{
    const int dw = (int)(sw / 2u);
    const int dh = (int)(sh / 2u);
    if (dw <= 0 || dh <= 0) {
        return;
    }
    const size_t sstride = (size_t)sw * 2u;
    const size_t dstride = (size_t)dw * 2u;
    if ((((uintptr_t)src & 3u) != 0u) || ((sstride & 3u) != 0u)) {
        bench_cam_scale_generic(src, sw, sh, dst_pw_dh, 2u);
        return;
    }
    const size_t stride_w = sstride / 4u;
    for (int y = 0; y < dh; y++) {
        const bench_cam_u32a_t *r0 =
            (const bench_cam_u32a_t *)(src + (size_t)(y * 2) * sstride);
        const bench_cam_u32a_t *r1 = r0 + stride_w;
        uint8_t *d = dst_pw_dh + (size_t)y * dstride;
        for (int x = 0; x < dw; x++) {
            uint32_t sr = 0, sg = 0, sb = 0;
            BENCH_CAM_ACC_WORD(r0[x], sr, sg, sb);
            BENCH_CAM_ACC_WORD(r1[x], sr, sg, sb);
            uint16_t v = (uint16_t)(((sr + 2u) >> 2) << 11) |
                         (uint16_t)(((sg + 2u) >> 2) << 5) |
                         (uint16_t)((sb + 2u) >> 2);
            d[2 * x] = (uint8_t)(v & 0xFFu);
            d[2 * x + 1] = (uint8_t)(v >> 8);
        }
    }
}

#undef BENCH_CAM_ACC_WORD

#endif /* BENCH_CAM_PURE_H */
