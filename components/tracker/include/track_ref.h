/*
 * track_ref：参考图特征提取（纯 C，无 IDF 依赖，宿主机可测）。
 *
 * 用户上传一张目标照片，这里把它压成两样东西：
 *   1. lut —— HSV 直方图（H16×S8×V4）按"高饱和、非黑非白更可信"加权后
 *      归一化到 0..255；逐像素查表就得到"这个像素像不像目标"的置信度。
 *   2. tpl —— 24×24 零均值灰度模板，验证候选框时算 ZNCC 用。
 * 两者只统计四边各裁掉 10% 的中心区域：用户裁图难免带进背景，边缘那一圈
 * 对颜色模型的污染最大。track_detect 验证候选框时按同样比例裁剪，两边
 * 构图一致，ZNCC 才不会系统性偏低。
 *
 * 像素格式：RGB565，小端 uint16（r5g6b5），byte0 是低字节。
 * 即内存里依次是 [G2 G1 G0 B4 B3 B2 B1 B0] [R4 R3 R2 R1 R0 G5 G4 G3]。
 */
#ifndef TRACK_REF_H
#define TRACK_REF_H

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TRACK_REF_MAX_W        96
#define TRACK_REF_MAX_H        96
#define TRACK_REF_MIN_W        16
#define TRACK_REF_MIN_H        16
#define TRACK_TPL_SIZE         24
#define TRACK_HIST_H_BINS      16
#define TRACK_HIST_S_BINS      8
#define TRACK_HIST_V_BINS      4
#define TRACK_HIST_BINS        (TRACK_HIST_H_BINS*TRACK_HIST_S_BINS*TRACK_HIST_V_BINS)
#define TRACK_REF_MIN_DISTINCT 0.15f   /* 判别力低于它，上层应拒绝这张参考图 */

typedef struct {
    uint16_t w, h;                                  /* 参考图尺寸 */
    float    aspect;                                /* w / h */
    uint8_t  lut[TRACK_HIST_BINS];                  /* 反投影置信度 0..255 */
    uint8_t  tpl[TRACK_TPL_SIZE*TRACK_TPL_SIZE];    /* 零均值灰度模板，128 为均值 */
    float    tpl_norm;                              /* 去均值后的 L2 范数 */
    /* 整数 ZNCC 用的模板统计量：T_i = (int32_t)tpl[i] - 128。
     * 必须从最终存入的 tpl[] 计算，与 tpl_norm 同一来源；去均值取整后
     * tpl_sum 不一定严格为 0，整数公式里要保留它。 */
    int32_t  tpl_sum;                               /* Σ T_i */
    uint32_t tpl_sq_sum;                            /* Σ T_i²，最大约 9.4e6 */
    float    distinct;                              /* 判别力 0..1 */
} track_ref_t;

/* 尺寸须落在 [TRACK_REF_MIN_*, TRACK_REF_MAX_*]，指针或尺寸非法返回
 * ESP_ERR_INVALID_ARG。distinct 低于 TRACK_REF_MIN_DISTINCT 的参考图不要
 * 交给 track_detect：纯色或纯噪声的图只会让云台乱转。 */
esp_err_t track_ref_build(const uint8_t *rgb565, uint16_t w, uint16_t h, track_ref_t *out);

/* RGB565 → 直方图 bin（0..TRACK_HIST_BINS-1）。参考图建模与 patch 匹配
 * 共用这一实现；暴露出来也供宿主穷举回归对拍。 */
uint32_t  track_ref_px_bin(uint16_t rgb565_px);

/* 单像素反投影：返回 lut 里的置信度 0..255。 */
uint8_t   track_ref_backproject(const track_ref_t *ref, uint16_t rgb565_px);

/* 参考图颜色模型与给定 patch 的匹配度（直方图交集），0..1。
 * patch 按与 track_ref_build 相同的比例裁掉四边 10% 再统计，
 * 所以拿参考图自己算会接近 1。 */
float     track_ref_hist_match(const track_ref_t *ref, const uint8_t *rgb565, uint16_t w, uint16_t h);

/* 同 track_ref_hist_match，但允许 patch 每行按 stride_bytes 字节存放：
 * track_detect 的验证 patch 缓冲固定行距（TRACK_PATCH_STRIDE），pw 小于
 * 行宽时行尾 padding 不属于图像数据，按 w*2 当行距会错行并读到 padding。
 * stride_bytes 不得小于 w*2，否则按非法参数返回 0。 */
float     track_ref_hist_match_stride(const track_ref_t *ref, const uint8_t *rgb565,
                                      uint16_t w, uint16_t h, int stride_bytes);

#ifdef __cplusplus
}
#endif

#endif /* TRACK_REF_H */
