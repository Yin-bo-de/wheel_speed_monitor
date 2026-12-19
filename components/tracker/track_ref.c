/* track_ref 实现：见头文件注释。 */
#include "track_ref.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* 中心区域比例：四边各裁 1/10。track_detect.c 验证候选框时按同样比例裁剪，
 * 两处必须一致，否则模板与候选 patch 的构图不同，ZNCC 会系统性偏低。 */
#define REF_CROP_DIV 10

/* lut 里相对峰值 bin 的质量低于 1/64 的 bin 视为噪声，置 0：
 * 压缩噪声和抗锯齿边缘会往几十个 bin 里各撒几个像素，留着只会让
 * 反投影图上到处是零星亮点。 */
#define REF_LUT_NOISE_DIV 64u

/* 模板方差的饱和值：方差到它的 4 倍时纹理项已接近 1，再高不多给分。 */
#define REF_VAR_SAT 400.0f

/* 白噪声在 2×2 块均值前后的方差比（1/4），结构保持度以它为零点。 */
#define REF_NOISE_KEEP 0.25f

#define REF_TPL_N (TRACK_TPL_SIZE * TRACK_TPL_SIZE)

/* 读一个小端 RGB565 像素：按字节拼，宿主和目标机字节序都成立。 */
static inline uint16_t rd_px(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* 整数亮度（BT.601 系数，右移 8 近似）。 */
static inline uint32_t px_luma(uint16_t px)
{
    uint32_t r = (px >> 11) & 0x1Fu;
    uint32_t g = (px >> 5) & 0x3Fu;
    uint32_t b = px & 0x1Fu;
    r = (r << 3) | (r >> 2);
    g = (g << 2) | (g >> 4);
    b = (b << 3) | (b >> 2);
    return (77u * r + 150u * g + 29u * b) >> 8;
}

/* 倒数表：recip[d] = floor(65536 / d)，d = 1..255（下标 0 占位不用）。
 * 一次性脚本生成后固化为字面量。S3 上没有硬件整数除法，build_integral 里
 * 逐像素两次除法是软件调用；换成查表乘法 + 一次修正即可去掉除法调用，
 * 同时保证与 C 整除逐值相同（宿主穷举全部 RGB565 值守）。 */
static const uint32_t s_recip16[256] = {
    0, 65536, 32768, 21845, 16384, 13107, 10922, 9362, 8192, 7281, 6553, 5957,
    5461, 5041, 4681, 4369, 4096, 3855, 3640, 3449, 3276, 3120, 2978, 2849,
    2730, 2621, 2520, 2427, 2340, 2259, 2184, 2114, 2048, 1985, 1927, 1872,
    1820, 1771, 1724, 1680, 1638, 1598, 1560, 1524, 1489, 1456, 1424, 1394,
    1365, 1337, 1310, 1285, 1260, 1236, 1213, 1191, 1170, 1149, 1129, 1110,
    1092, 1074, 1057, 1040, 1024, 1008, 992, 978, 963, 949, 936, 923,
    910, 897, 885, 873, 862, 851, 840, 829, 819, 809, 799, 789,
    780, 771, 762, 753, 744, 736, 728, 720, 712, 704, 697, 689,
    682, 675, 668, 661, 655, 648, 642, 636, 630, 624, 618, 612,
    606, 601, 595, 590, 585, 579, 574, 569, 564, 560, 555, 550,
    546, 541, 537, 532, 528, 524, 520, 516, 512, 508, 504, 500,
    496, 492, 489, 485, 481, 478, 474, 471, 468, 464, 461, 458,
    455, 451, 448, 445, 442, 439, 436, 434, 431, 428, 425, 422,
    420, 417, 414, 412, 409, 407, 404, 402, 399, 397, 394, 392,
    390, 387, 385, 383, 381, 378, 376, 374, 372, 370, 368, 366,
    364, 362, 360, 358, 356, 354, 352, 350, 348, 346, 344, 343,
    341, 339, 337, 336, 334, 332, 330, 329, 327, 326, 324, 322,
    321, 319, 318, 316, 315, 313, 312, 310, 309, 307, 306, 304,
    303, 302, 300, 299, 297, 296, 295, 293, 292, 291, 289, 288,
    287, 286, 284, 283, 282, 281, 280, 278, 277, 276, 275, 274,
    273, 271, 270, 269, 268, 267, 266, 265, 264, 263, 262, 261,
    260, 259, 258, 257,
};

/* 无符号定点除法：q = num / d，条件 d ∈ [1,255]、num ≤ 65280
 * （有符号色相路径 |num*256| 最大 65280，饱和度路径 d*255 最大 65025）。
 * 上界保证 num * recip[d]（最大 65280 * 65536）落在 uint32 内。
 * 表向下取整使 q 最多比真值小 1，乘回比较后上修一次即得精确商。
 * 修正写成无分支表达式：像素是随机数据，if 分支容易预测失败。 */
static inline uint32_t div_recip_u32(uint32_t num, uint32_t d)
{
    uint32_t q = (num * s_recip16[d]) >> 16;
    q += ((q + 1u) * d <= num) ? 1u : 0u;
    return q;
}

/* 有符号除法，向零截断，与 C 的整数除法语义一致（负被除数不能按
 * floor 处理）；|num| ≤ 65280 时不涉及 INT_MIN 取负溢出。 */
static inline int32_t div_recip_i32(int32_t num, uint32_t d)
{
    uint32_t mag = (num < 0) ? (uint32_t)(-num) : (uint32_t)num;
    uint32_t q = div_recip_u32(mag, d);
    return (num < 0) ? -(int32_t)q : (int32_t)q;
}

/* RGB565 → 直方图 bin：H16 × S8 × V4，bin = h*32 + s*4 + v。
 * 全程整数；两处除法（色相、饱和度）走倒数表乘法，结果与旧整数除法完全一致。 */
uint32_t track_ref_px_bin(uint16_t px)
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

    /* 色相按 1536 等分（6 个扇区 × 256）。无彩色时色相无意义，固定 0，
     * 否则同一片灰会被随机撒进 16 个色相 bin。 */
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
        h = base + div_recip_i32(num * 256, d);
        h &= 1535; /* 负值按二进制补码回绕，等价于 +1536 */
    }
    /* 683/65536 ≈ 1/96，1536/16 = 96：把 0..1535 折成 0..15。 */
    uint32_t hb = ((uint32_t)h * 683u) >> 16;
    uint32_t sb = (mx == 0u) ? 0u : (div_recip_u32(d * 255u, mx) >> 5);
    uint32_t vb = mx >> 6;
    return (hb << 5) | (sb << 2) | vb;
}

/* 每个 (S,V) 组合的权重，行 = 饱和度 bin，列 = 亮度 bin。
 * 背景最常见的是黑、白、灰这类无彩色，所以饱和度越高越可信；纯黑和
 * 纯白再压一档。亮且饱和的颜色（纯红、纯黄）不压：它们正是要跟的目标色。
 * 范围 16..255，最小/最大约 1:16，够把背景压下去又不至于把目标自己的
 * 浅色细节清零。 */
static const uint8_t s_weight[TRACK_HIST_S_BINS * TRACK_HIST_V_BINS] = {
    /* V0   V1   V2   V3 */
     16,  32,  32,  16,  /* S0：黑/灰/白 */
     28,  56,  56,  42,  /* S1 */
     48,  96,  96,  72,  /* S2 */
     70, 140, 140, 140,  /* S3 */
     92, 184, 184, 184,  /* S4 */
    110, 220, 220, 220,  /* S5 */
    122, 244, 244, 244,  /* S6 */
    127, 255, 255, 255,  /* S7 */
};

static inline uint32_t bin_weight(uint32_t bin)
{
    return s_weight[bin & 31u];
}

/* 把 (x0,y0,cw,ch) 区域按面积平均缩成 24×24 亮度。区域比 24 小的时候
 * 单元会退化成重复采样同一个像素，结果仍是合法的 24×24。
 * track_detect.c 里有同形实现（那边源是 patch 缓冲），改动要同步。 */
static void resample_lum(const uint8_t *src, int stride, int x0, int y0, int cw, int ch, uint8_t *dst)
{
    for (int j = 0; j < TRACK_TPL_SIZE; j++) {
        int ya = y0 + (j * ch) / TRACK_TPL_SIZE;
        int yb = y0 + ((j + 1) * ch) / TRACK_TPL_SIZE;
        if (yb <= ya) {
            yb = ya + 1;
        }
        for (int i = 0; i < TRACK_TPL_SIZE; i++) {
            int xa = x0 + (i * cw) / TRACK_TPL_SIZE;
            int xb = x0 + ((i + 1) * cw) / TRACK_TPL_SIZE;
            if (xb <= xa) {
                xb = xa + 1;
            }
            uint32_t sum = 0;
            uint32_t n = 0;
            for (int y = ya; y < yb; y++) {
                const uint8_t *row = src + (size_t)y * (size_t)stride + (size_t)xa * 2u;
                for (int x = xa; x < xb; x++) {
                    sum += px_luma(rd_px(row));
                    row += 2;
                    n++;
                }
            }
            dst[j * TRACK_TPL_SIZE + i] = (uint8_t)(sum / n);
        }
    }
}

/* 软分箱：像素自身的 bin 拿全权重，相邻 bin（H±1、S±1、V±1）各分 1/4。
 * 曝光轻微变化会移动 V bin、白平衡漂移会移动 H bin；硬分箱下整个像素
 * 的质量会掉进邻 bin 而 LUT 原地为 0，直方图匹配随之崩掉。把权重摊到
 * 邻格后，参考图自身与偏移后的 patch 在交界处仍有重叠，同时不会把
 * 直方图摊平（1/4 时单像素总质量只多出 1~1.5 倍，distinct 仍够用）。
 * 边界（S=0/7、V=0/3）不再向夹到自身的"邻格"重复加，避免边界像素
 * 的自身权重被动放大。 */
#define REF_SOFT_DIV 4u

/* 统计 (x0,y0)-(x1,y1) 的加权直方图（软分箱）。参考图建模与 patch 匹配
 * 必须共用这一个核，否则"自己匹配自己"的直方图交集会掉。
 * backproject 仍只查一次 LUT，不在这里加多表查询。 */
static void accumulate(const uint8_t *rgb565, int stride, int x0, int y0, int x1, int y1,
                       uint32_t *mass)
{
    for (int y = y0; y < y1; y++) {
        const uint8_t *row = rgb565 + (size_t)y * (size_t)stride;
        for (int x = x0; x < x1; x++) {
            uint32_t bin = track_ref_px_bin(rd_px(row + (size_t)x * 2u));
            uint32_t w = bin_weight(bin);
            uint32_t nw = w / REF_SOFT_DIV;
            uint32_t h = bin >> 5;
            uint32_t s = (bin >> 2) & 7u;
            uint32_t v = bin & 3u;

            mass[bin] += w;
            mass[(((h + 1u) & 15u) << 5) | (s << 2) | v] += nw;
            mass[(((h + 15u) & 15u) << 5) | (s << 2) | v] += nw;
            if (s > 0u) {
                mass[(h << 5) | ((s - 1u) << 2) | v] += nw;
            }
            if (s + 1u < TRACK_HIST_S_BINS) {
                mass[(h << 5) | ((s + 1u) << 2) | v] += nw;
            }
            if (v > 0u) {
                mass[(h << 5) | (s << 2) | (v - 1u)] += nw;
            }
            if (v + 1u < TRACK_HIST_V_BINS) {
                mass[(h << 5) | (s << 2) | (v + 1u)] += nw;
            }
        }
    }
}

esp_err_t track_ref_build(const uint8_t *rgb565, uint16_t w, uint16_t h, track_ref_t *out)
{
    if (rgb565 == NULL || out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (w < TRACK_REF_MIN_W || w > TRACK_REF_MAX_W || h < TRACK_REF_MIN_H || h > TRACK_REF_MAX_H) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(out, 0, sizeof(*out));
    out->w = w;
    out->h = h;
    out->aspect = (float)w / (float)h;

    const int stride = (int)w * 2;
    const int x0 = (int)w / REF_CROP_DIV;
    const int y0 = (int)h / REF_CROP_DIV;
    const int cw = (int)w - 2 * x0;
    const int ch = (int)h - 2 * y0;

    uint32_t mass[TRACK_HIST_BINS];
    memset(mass, 0, sizeof(mass));
    accumulate(rgb565, stride, x0, y0, x0 + cw, y0 + ch, mass);

    uint32_t max_mass = 0;
    uint32_t total_mass = 0;
    for (int b = 0; b < TRACK_HIST_BINS; b++) {
        if (mass[b] > max_mass) {
            max_mass = mass[b];
        }
        total_mass += mass[b];
    }

    /* 最概然 bin 拉到 255，其余等比缩放；质量可忽略的置 0。 */
    for (int b = 0; b < TRACK_HIST_BINS; b++) {
        if (mass[b] * REF_LUT_NOISE_DIV < max_mass) {
            out->lut[b] = 0;
        } else {
            out->lut[b] = (uint8_t)((mass[b] * 255u + max_mass / 2u) / max_mass);
        }
    }

    /* 模板：裁剪图亮度面积平均到 24×24，去均值后以 128 为中心存 uint8。
     * 范数按存进数组后的值算，ZNCC 用它归一化才自洽。 */
    uint8_t lum[REF_TPL_N];
    resample_lum(rgb565, stride, x0, y0, cw, ch, lum);
    uint32_t sum = 0;
    for (int i = 0; i < REF_TPL_N; i++) {
        sum += lum[i];
    }
    const float mean = (float)sum / (float)REF_TPL_N;
    float norm2 = 0.0f;
    int32_t tpl_sum = 0;
    uint32_t tpl_sq_sum = 0;
    for (int i = 0; i < REF_TPL_N; i++) {
        int v = (int)lroundf((float)lum[i] - mean) + 128;
        if (v < 0) {
            v = 0;
        } else if (v > 255) {
            v = 255;
        }
        out->tpl[i] = (uint8_t)v;
        float d = (float)v - 128.0f;
        norm2 += d * d;
        /* 整数统计量必须取自最终存入 tpl[] 的值（含 clamp 后的取整结果），
         * 否则与 tpl_norm 的语义不一致。 */
        const int32_t ti = v - 128;
        tpl_sum += ti;
        tpl_sq_sum += (uint32_t)(ti * ti);
    }
    out->tpl_norm = sqrtf(norm2);
    out->tpl_sum = tpl_sum;
    out->tpl_sq_sum = tpl_sq_sum;

    /* 判别力 = 颜色集中度 × 纹理强度 × 结构保持度，三项各挡一种废图。
     *   集中度 = 1 − 归一化熵：纯色熵为 0，色噪声把几百个 bin 摊平、熵接近 1，
     *           两头都不该被当成可跟踪的目标。
     *   纹理强度 = var/(var+饱和值)：纯色图模板方差为 0，平滑渐变也接近 0。
     *   结构保持度：把模板按 2×2 块求均值再算方差，与原方差之比。白噪声每
     *           降一倍面积方差掉一半（比值 0.25），有形状的纹理基本不掉
     *           （比值接近 1）。单色噪声的颜色熵和普通多色图一样低，只有
     *           这一项能把它挡下来。
     * 局限：纹理细到和模板单元一样大的图会被压低——它的 24×24 模板本来就
     * 缩放不稳，ZNCC 验证同样过不了。 */
    float entropy = 0.0f;
    if (total_mass > 0u) {
        for (int b = 0; b < TRACK_HIST_BINS; b++) {
            if (mass[b] > 0u) {
                float p = (float)mass[b] / (float)total_mass;
                entropy -= p * logf(p);
            }
        }
    }
    float conc = 1.0f - entropy / logf((float)TRACK_HIST_BINS);
    float var = norm2 / (float)REF_TPL_N;
    float tex = var / (var + REF_VAR_SAT);

    const int half = TRACK_TPL_SIZE / 2;
    float blk_sum = 0.0f;
    float blk_sq = 0.0f;
    for (int j = 0; j < half; j++) {
        for (int i = 0; i < half; i++) {
            const uint8_t *r0 = &out->tpl[(size_t)(2 * j) * TRACK_TPL_SIZE + (size_t)(2 * i)];
            const uint8_t *r1 = r0 + TRACK_TPL_SIZE;
            float m = 0.25f * ((float)r0[0] + (float)r0[1] + (float)r1[0] + (float)r1[1]) - 128.0f;
            blk_sum += m;
            blk_sq += m * m;
        }
    }
    const float blk_n = (float)(half * half);
    float var_blk = blk_sq / blk_n - (blk_sum / blk_n) * (blk_sum / blk_n);
    float keep = (var > 1.0f) ? (var_blk / var) : 0.0f;
    float structure = (keep - REF_NOISE_KEEP) / (1.0f - REF_NOISE_KEEP);
    if (structure < 0.0f) {
        structure = 0.0f;
    } else if (structure > 1.0f) {
        structure = 1.0f;
    }

    float distinct = conc * tex * structure;
    if (distinct < 0.0f) {
        distinct = 0.0f;
    } else if (distinct > 1.0f) {
        distinct = 1.0f;
    }
    out->distinct = distinct;
    return ESP_OK;
}

uint8_t track_ref_backproject(const track_ref_t *ref, uint16_t rgb565_px)
{
    if (ref == NULL) {
        return 0;
    }
    return ref->lut[track_ref_px_bin(rgb565_px)];
}

float track_ref_hist_match_stride(const track_ref_t *ref, const uint8_t *rgb565,
                                  uint16_t w, uint16_t h, int stride_bytes)
{
    if (ref == NULL || rgb565 == NULL || w == 0u || h == 0u ||
        stride_bytes < (int)w * 2) {
        return 0.0f;
    }

    const int x0 = (int)w / REF_CROP_DIV;
    const int y0 = (int)h / REF_CROP_DIV;
    const int x1 = (int)w - x0;
    const int y1 = (int)h - y0;
    if (x1 <= x0 || y1 <= y0) {
        return 0.0f;
    }

    uint32_t mass[TRACK_HIST_BINS];
    memset(mass, 0, sizeof(mass));
    /* patch 可能按固定行距存放（行尾有 padding），必须用调用方给的字节行距，
     * 不能按 w*2 紧排行读取。 */
    accumulate(rgb565, stride_bytes, x0, y0, x1, y1, mass);

    uint32_t total = 0;
    uint32_t lut_total = 0;
    for (int b = 0; b < TRACK_HIST_BINS; b++) {
        total += mass[b];
        lut_total += ref->lut[b];
    }
    if (total == 0u || lut_total == 0u) {
        return 0.0f;
    }

    /* 直方图交集 Σ min(p_lut, p_patch)。两边各自归一化，交叉相乘比较，
     * 免得逐 bin 做浮点除法。 */
    uint64_t inter = 0;
    for (int b = 0; b < TRACK_HIST_BINS; b++) {
        uint64_t a = (uint64_t)ref->lut[b] * (uint64_t)total;
        uint64_t c = (uint64_t)mass[b] * (uint64_t)lut_total;
        inter += (a < c) ? a : c;
    }
    return (float)((double)inter / ((double)lut_total * (double)total));
}

float track_ref_hist_match(const track_ref_t *ref, const uint8_t *rgb565, uint16_t w, uint16_t h)
{
    /* 紧排（dense）图像每行字节数就是 w*2。 */
    return track_ref_hist_match_stride(ref, rgb565, w, h, (int)w * 2);
}
