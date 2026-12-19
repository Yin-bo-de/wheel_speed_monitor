/*
 * track_ncc：标量整数 ZNCC（纯 C，无 IDF 依赖，宿主机可测）。
 *
 * 模板来自 track_ref_t（24×24 去均值存 uint8，128 为均值），逐像素只做
 * 整数乘加，末尾一次 sqrtf + 一次除法收口。独立成文件便于宿主对拍，
 * 将来上 S3 SIMD 时只替换本文件实现，调用方不变。
 */
#ifndef TRACK_NCC_H
#define TRACK_NCC_H

#include <stdint.h>

#include "track_ref.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 标量整数 ZNCC：模板取自 ref，lum 为 24×24 亮度（与 TRACK_TPL_SIZE 一致）。
 * 返回 -1..1；模板或 patch 无纹理返回 0；空指针返回 0。 */
float track_ncc_score(const track_ref_t *ref, const uint8_t *lum);

#ifdef __cplusplus
}
#endif

#endif /* TRACK_NCC_H */
