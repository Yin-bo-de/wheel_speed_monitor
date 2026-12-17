/* track_ncc 实现：见头文件注释。 */
#include "track_ncc.h"

#include <math.h>
#include <stddef.h>

#define TRACK_NCC_N (TRACK_TPL_SIZE * TRACK_TPL_SIZE)

float track_ncc_score(const track_ref_t *ref, const uint8_t *lum)
{
    if (ref == NULL || lum == NULL) {
        return 0.0f;
    }
    const uint32_t tpl_sq_sum = ref->tpl_sq_sum;
    if (tpl_sq_sum == 0u) {
        return 0.0f;
    }

    /* 单遍整数累加，范围核算（N=576）：
     *   sumL  ≤ 576*255 = 146,880
     *   sumL2 ≤ 576*255² ≈ 3.75e7
     *   sumLT ≤ 576*255*128 ≈ 1.88e7（可负，int32 仍富余）
     * 内层循环没有浮点和除法。 */
    int32_t sum_l = 0;
    int32_t sum_l2 = 0;
    int32_t sum_lt = 0;
    for (int i = 0; i < TRACK_NCC_N; i++) {
        const int32_t l = (int32_t)lum[i];
        const int32_t t = (int32_t)ref->tpl[i] - 128;
        sum_l += l;
        sum_l2 += l * l;
        sum_lt += l * t;
    }

    /* 与旧浮点公式代数等价（旧式先减 lum 均值）：
     *   num = Σ(L-meanL)*T = (N*sumLT - sumL*tpl_sum) / N
     *   den = Σ(L-meanL)²  = (N*sumL2 - sumL²) / N
     * 两边同乘 N 后约掉，分母里再乘一个 N 补回量纲。64 位只在收口用，
     * 范围 |num64| ≤ ~1.1e10、0 ≤ den64 ≤ ~2.16e10。 */
    const int64_t n = (int64_t)TRACK_NCC_N;
    const int64_t num64 = n * (int64_t)sum_lt - (int64_t)sum_l * (int64_t)ref->tpl_sum;
    const int64_t den64 = n * (int64_t)sum_l2 - (int64_t)sum_l * (int64_t)sum_l;
    /* 等价旧实现 den < 1.0f：lum 无纹理直接判 0，不和任何模板算相关。 */
    if (den64 < n) {
        return 0.0f;
    }

    float v = (float)num64 / sqrtf((float)tpl_sq_sum * (float)den64 * (float)n);
    if (v > 1.0f) {
        v = 1.0f;
    } else if (v < -1.0f) {
        v = -1.0f;
    }
    return v;
}
