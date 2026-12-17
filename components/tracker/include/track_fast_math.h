/*
 * track_fast_math：粗扫热路径的纯定点算术（纯 C，无 IDF 依赖，宿主机可测）。
 * 单独成头是为了让宿主测试直接对拍纯算术，不依赖 track_detect 内部状态。
 */
#ifndef TRACK_FAST_MATH_H
#define TRACK_FAST_MATH_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 对比度 = 内区均值 − 环绕均值，Q10 定点：1024 表示亮度均值 1.0（满幅 255）。
 * s/area 为内区积分和与像素数，ring/rarea 为环绕积分和与像素数。
 * 两个均值各自四舍五入到最近的 1/1024 刻度，差值误差 ≤1 刻度。
 * 两候选比较时严格方向反转只在浮点差 <1 刻度内可能；定点打平时浮点差
 * 最大接近 2 刻度（两个值各自 ±1 刻度），远小于候选间差异量级。
 * rarea <= 0（贴边裁剪把外环裁没）时与原浮点分支一致，只返回内区均值。
 *
 * 前提：area > 0；s <= area*255；rarea > 0 时 ring <= rarea*255（积分图来源
 * 是 0..255 亮度）。中间量用 uint32：当前 QVGA 半分辨率 hw=160、hh=120 下，
 * 候选框裁在帧内，最坏内区面积 12513 → s*1024 + den/2 ≤ 3.27e9；
 * 最坏环绕面积 15104（bw=160,bh=40）→ ring*1024 + rden/2 ≤ 3.95e9，
 * 都小于 UINT32_MAX，所以不需要 64 位除法。以后提到 VGA 或改半分辨率
 * 系数（S1）必须按新尺寸重新核算此界。 */
static inline int32_t track_contrast_q10(uint32_t s, int32_t area, uint32_t ring, int32_t rarea)
{
    const uint32_t den = (uint32_t)area * 255u;
    const int32_t inner_q10 = (int32_t)((s * 1024u + den / 2u) / den);
    if (rarea <= 0) {
        return inner_q10;
    }
    const uint32_t rden = (uint32_t)rarea * 255u;
    const int32_t ring_q10 = (int32_t)((ring * 1024u + rden / 2u) / rden);
    return inner_q10 - ring_q10;
}

#ifdef __cplusplus
}
#endif

#endif /* TRACK_FAST_MATH_H */
