/* track_detect 实现：见头文件注释。 */
#include "track_detect.h"

#include "track_fast_math.h"
#include "track_ncc.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

/* 再小的画面连最小框都放不下，也不值得跑一遍搜索。 */
#define TRACK_MIN_FRAME    32u
/* 搜索分辨率（1/ds）下的最小框边长：QVGA(ds=2) 对应原图 4px，
 * VGA(ds=4) 对应原图 8px。 */
#define TRACK_HALF_MIN_BOX 2
/* 验证用 patch 缓冲边长：候选框再大也先最近邻抽稀到这个尺寸以内，
 * ZNCC 和直方图的逐像素开销因此有上界，与目标在画面里占多大无关。 */
#define TRACK_PATCH_MAX    48
#define TRACK_PATCH_STRIDE (TRACK_PATCH_MAX * 2)
#define TRACK_MAX_CANDS    3
/* dt 超过它视为时间基断了：不做外推、速度清零。 */
#define TRACK_MAX_DT_MS    500u
#define TRACK_TPL_N        (TRACK_TPL_SIZE * TRACK_TPL_SIZE)
/* SEARCH 态相邻尺度的边长比。 */
#define TRACK_SCALE_RATIO  1.15f
/* 与 track_ref.c 的 REF_CROP_DIV 一致，改一处必须改两处。 */
#define TRACK_CROP_DIV     10
/* 每帧 refine_local 预算：一次细化约上百次 ZNCC，是真机单帧耗时大头。
 * SEARCH 候选竞争激烈，多留一个兜底；TRACK/LOST 只在预测附近找，最优候选
 * 基本就是目标。预算用完即止。 */
#define TRACK_REFINE_BUDGET_SEARCH 2
#define TRACK_REFINE_BUDGET_TRACK  1
/* 候选预估分量化粒度：分差小于 0.02 视为相近，保持粗扫的对比度顺序。 */
#define TRACK_EST_QUANT    50.0f
/* 综合分权重（和为 1）：ncc 是模板匹配最可信的一项，权重最高；score 是
 * 颜色反投影均值，受背景/光照影响最大，权重最低；hist 居中。 */
#define TRACK_W_SCORE      0.25f
#define TRACK_W_NCC        0.45f
#define TRACK_W_HIST       0.30f
/* 单项硬下限 = 基准门限 × 该比例：任一项掉到一半以下直接否决，防止
 * 综合分被另外两项的余量掩盖掉的单项崩溃。 */
#define TRACK_HARD_FLOOR_SCALE 0.5f
/* SEARCH ratio test：最优候选与第二通过候选的综合分差小于它视为歧义
 * （多目标/重复纹理），量纲是 combo 0..1。 */
#define TRACK_AMBIG_MARGIN     0.05f
/* SEARCH 锁定阶段的帧间位置一致性：相邻命中中心跳变超过
 * 该倍数 × max(框宽,框高) 视为换了目标，连续命中计数从本次重算。 */
#define TRACK_LOCK_GATE_BOXES  2.0f
/* TRACK/LOST 运动残差门控：测量中心偏离预测中心超过
 * max(TRACK_MOTION_GATE_BOXES × max(bw,bh), TRACK_MOTION_GATE_MIN_PX)
 * 视为单帧跳到远处相似物。依据：局部搜索窗口半径约 local_ratio×框尺寸，
 * 超过约一个框尺寸的残差已超出正常运动模型（速度项已含预测），不再接受。
 * 下限 24 是 320 宽画面基准像素，内部乘 cfg_scale（VGA 有效 48px）。 */
#define TRACK_MOTION_GATE_BOXES 1.0f
#define TRACK_MOTION_GATE_MIN_PX 24.0f

/* TRACK/LOST 态只在这几个尺度上找：目标在相邻两帧之间不会忽大忽小。 */
static const float s_track_scales[] = { 0.80f, 0.90f, 1.00f, 1.12f, 1.25f };
#define TRACK_TRACK_SCALES_N ((int)(sizeof(s_track_scales) / sizeof(s_track_scales[0])))

struct track_ctx_s {
    uint16_t      frame_w, frame_h;
    uint8_t       ds;              /* 搜索降采样步长：QVGA 2 / VGA 4 */
    float         cfg_scale;       /* 配置像素单位换算：frame_w / 320.0f */
    uint16_t      hw, hh;          /* 按 ds 抽样后的搜索分辨率尺寸 */
    track_cfg_t   cfg;
    track_ref_t   ref;
    bool          has_ref;
    track_state_t state;
    uint8_t       lock_count;
    uint32_t      lost_frames;
    bool          f_init;          /* 滤波器是否已经吃过测量 */
    float         cx, cy, bw, bh;  /* 平滑后的框：中心 + 尺寸 */
    float         vx, vy, vw, vh;  /* 像素速度 */
    uint32_t      last_ms;
    /* SEARCH 锁定阶段的上一次命中位置：连续命中必须彼此接近，避免把
     * 不同位置凑起来的零星命中当成锁定。 */
    bool          last_hit_valid;
    float         last_hit_x, last_hit_y;
    uint32_t     *integ;           /* (hw+1)*(hh+1) 积分图 */
    uint8_t      *patch;           /* TRACK_PATCH_MAX² 的验证用 patch */
    /* 可选细化 ROI 缓存：调用方提供的外部工作区（组件不持有所有权），
     * NULL 表示关闭；roi_valid 是一次 refine_local 内 roi_prepare 的结果。 */
    uint8_t      *roi;
    size_t        roi_bytes;
    int           roi_x, roi_y, roi_w, roi_h;
    bool          roi_valid;
    uint16_t      roi_calls;       /* 本帧 cand_ncc_fast 命中 ROI 缓存的次数 */
    uint16_t      zncc_calls;      /* 本帧 cand_ncc_fast + cand_ncc 调用次数 */
    track_clock_fn_t clock;        /* 可选的分阶段计时时钟，NULL 表示不测 */
    void             *clock_user;
};

/* 候选框。粗扫阶段坐标和尺寸是搜索分辨率像素（1/ds）；粗扫结束后整体乘
 * ds 换算成原始分辨率，之后的验证与位置/尺度细化都按整像素做。 */
typedef struct {
    int16_t x, y, bw, bh;
    int16_t step;                  /* 粗扫步长，细扫时用来定范围 */
    int32_t contrast_q10;          /* 排序用：内区均值 − 环绕均值，Q10 定点（1024 = 1.0） */
    float   score;                 /* 窗口反投影均值 */
    float   ncc;
    float   hist;
} track_cand_t;

typedef struct {
    track_cand_t c[TRACK_MAX_CANDS];
    int          n;
} track_cands_t;

typedef struct {
    size_t integ;
    size_t patch;
    size_t total;
} track_layout_t;

static inline uint16_t rd_px(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* 取当前微秒；没有注入时钟时返回 0，调用处用相减得到 0。 */
static inline uint32_t prof_now(const struct track_ctx_s *ctx)
{
    return ctx->clock != NULL ? ctx->clock(ctx->clock_user) : 0u;
}

/* patch 像素的整数亮度，与 track_ref.c 的 px_luma 同一公式。
 * patch 按字节存：p[0] = 低字节（G 低 3 位 + B），p[1] = 高字节（R + G 高 3 位）。 */
static inline uint32_t patch_luma(const uint8_t *p)
{
    uint32_t r = ((uint32_t)p[1] >> 3) & 0x1Fu;
    uint32_t g = (((uint32_t)p[1] << 3) | ((uint32_t)p[0] >> 5)) & 0x3Fu;
    uint32_t b = (uint32_t)p[0] & 0x1Fu;
    r = (r << 3) | (r >> 2);
    g = (g << 2) | (g >> 4);
    b = (b << 3) | (b >> 2);
    return (77u * r + 150u * g + 29u * b) >> 8;
}

static inline size_t align4(size_t v)
{
    return (v + 3u) & ~(size_t)3u;
}

uint8_t track_search_ds(uint16_t frame_w, uint16_t frame_h)
{
    if (frame_w < TRACK_MIN_FRAME || frame_h < TRACK_MIN_FRAME) {
        return 0u;
    }
    /* 搜索分辨率固定约 160×120：QVGA 每 2 像素取 1 点，VGA 每 4 像素取 1 点。 */
    return (frame_w >= 640u) ? 4u : 2u;
}

static bool layout_calc(uint16_t w, uint16_t h, track_layout_t *lo)
{
    const uint8_t ds = track_search_ds(w, h);
    if (ds == 0u) {
        return false;
    }
    size_t hw = ((size_t)w + ds - 1u) / ds;
    size_t hh = ((size_t)h + ds - 1u) / ds;
    size_t off = align4(sizeof(struct track_ctx_s));
    lo->integ = off;
    off = align4(off + (hw + 1u) * (hh + 1u) * sizeof(uint32_t));
    lo->patch = off;
    off = align4(off + (size_t)TRACK_PATCH_STRIDE * TRACK_PATCH_MAX);
    lo->total = off;
    return true;
}

/* 统一的框尺寸规则：宽夹进 [min_box_px, max_box_px]，高按参考图宽高比
 * 推出并夹到 [2, frame_h]。以参考图比例作锚点——search_global 生成候选
 * 时用的就是它；若沿用候选自己漂掉的比例，搜索分辨率取整误差会被逐帧放大
 * （真机日志 16x26 一路爬到 16x55）。 */
static void box_size_clamp(const struct track_ctx_s *ctx, float in_w, float *out_w, float *out_h)
{
    /* 配置的框尺寸是 320 宽画面基准，按当前帧宽换算成原图像素。 */
    const float min_w = (float)ctx->cfg.min_box_px * ctx->cfg_scale;
    const float max_w = (float)ctx->cfg.max_box_px * ctx->cfg_scale;
    float w = in_w;
    if (w < min_w) {
        w = min_w;
    } else if (w > max_w) {
        w = max_w;
    }
    float h = w / ctx->ref.aspect;
    if (h < 2.0f) {
        h = 2.0f;
    } else if (h > (float)ctx->frame_h) {
        h = (float)ctx->frame_h;
    }
    *out_w = w;
    *out_h = h;
}

/* 候选框用同一套规则夹取：保持中心不动，左上角夹回画面内。 */
static void box_clamp_cand(const struct track_ctx_s *ctx, track_cand_t *cand)
{
    if (cand->bw <= 0 || cand->bh <= 0) {
        return;
    }
    float fw = 0.0f;
    float fh = 0.0f;
    box_size_clamp(ctx, (float)cand->bw, &fw, &fh);
    const int nw = (int)(fw + 0.5f);
    int nh = (int)(fh + 0.5f);
    if (nh < 2) {
        nh = 2;
    } else if (nh > (int)ctx->frame_h) {
        nh = (int)ctx->frame_h;
    }
    const int cx = (int)cand->x + (int)cand->bw / 2;
    const int cy = (int)cand->y + (int)cand->bh / 2;
    int nx = cx - nw / 2;
    int ny = cy - nh / 2;
    if (nx < 0) {
        nx = 0;
    } else if (nx > (int)ctx->frame_w - nw) {
        nx = (int)ctx->frame_w - nw;
    }
    if (nx < 0) {
        nx = 0;
    }
    if (ny < 0) {
        ny = 0;
    } else if (ny > (int)ctx->frame_h - nh) {
        ny = (int)ctx->frame_h - nh;
    }
    if (ny < 0) {
        ny = 0;
    }
    cand->x = (int16_t)nx;
    cand->y = (int16_t)ny;
    cand->bw = (int16_t)nw;
    cand->bh = (int16_t)nh;
}

void track_default_cfg(track_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->score_thr = 0.30f;
    cfg->score_thr_track = 0.20f;
    cfg->ncc_thr = 0.55f;
    cfg->ncc_thr_track = 0.40f;
    cfg->hist_thr = 0.60f;
    cfg->hist_thr_track = 0.45f;
    cfg->min_box_px = 16;
    cfg->max_box_px = 160;
    cfg->lock_frames = 3;
    cfg->lost_grace = 6;
    cfg->local_ratio = 1.5f;
    cfg->alpha = 0.6f;
    cfg->beta = 0.2f;
}

/* 把会让搜索无从下手的字段夹回安全范围：零框、零增益、零半径都会让
 * 循环空转或除零。比较写成 !(x > lo) 的形式，NaN 也会被夹住。 */
static void sanitize_cfg(track_cfg_t *cfg)
{
    if (cfg->min_box_px < 4u) {
        cfg->min_box_px = 4u;
    }
    if (cfg->max_box_px < cfg->min_box_px) {
        cfg->max_box_px = cfg->min_box_px;
    }
    if (cfg->lock_frames == 0u) {
        cfg->lock_frames = 1u;
    }
    if (cfg->lost_grace == 0u) {
        cfg->lost_grace = 1u;
    }
    if (!(cfg->local_ratio > 0.1f)) {
        cfg->local_ratio = 0.1f;
    } else if (cfg->local_ratio > 8.0f) {
        cfg->local_ratio = 8.0f;
    }
    if (!(cfg->alpha >= 0.0f)) {
        cfg->alpha = 0.0f;
    } else if (cfg->alpha > 1.0f) {
        cfg->alpha = 1.0f;
    }
    if (!(cfg->beta >= 0.0f)) {
        cfg->beta = 0.0f;
    } else if (cfg->beta > 1.0f) {
        cfg->beta = 1.0f;
    }
}

size_t track_ctx_size(uint16_t frame_w, uint16_t frame_h)
{
    track_layout_t lo;
    if (!layout_calc(frame_w, frame_h, &lo)) {
        return 0;
    }
    return lo.total;
}

esp_err_t track_init(void *mem, size_t mem_size, uint16_t frame_w, uint16_t frame_h, const track_cfg_t *cfg)
{
    track_layout_t lo;
    if (mem == NULL || !layout_calc(frame_w, frame_h, &lo)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (mem_size < lo.total) {
        return ESP_ERR_INVALID_SIZE;
    }

    struct track_ctx_s *ctx = (struct track_ctx_s *)mem;
    memset(ctx, 0, sizeof(*ctx));
    ctx->frame_w = frame_w;
    ctx->frame_h = frame_h;
    ctx->ds = track_search_ds(frame_w, frame_h);
    ctx->cfg_scale = (float)frame_w / 320.0f;
    ctx->hw = (uint16_t)(((uint32_t)frame_w + ctx->ds - 1u) / ctx->ds);
    ctx->hh = (uint16_t)(((uint32_t)frame_h + ctx->ds - 1u) / ctx->ds);
    ctx->integ = (uint32_t *)(void *)((uint8_t *)mem + lo.integ);
    ctx->patch = (uint8_t *)mem + lo.patch;
    if (cfg != NULL) {
        ctx->cfg = *cfg;
    } else {
        track_default_cfg(&ctx->cfg);
    }
    sanitize_cfg(&ctx->cfg);
    ctx->state = TRACK_STATE_IDLE;
    return ESP_OK;
}

void track_set_clock(track_ctx_t *ctx, track_clock_fn_t clock, void *user)
{
    if (ctx == NULL) {
        return;
    }
    ctx->clock = clock;
    ctx->clock_user = user;
}

void track_set_roi_cache(track_ctx_t *ctx, uint8_t *buf, size_t bytes)
{
    if (ctx == NULL) {
        return;
    }
    if (buf == NULL || bytes == 0) {
        ctx->roi = NULL;
        ctx->roi_bytes = 0;
    } else {
        ctx->roi = buf;
        ctx->roi_bytes = bytes;
    }
    ctx->roi_valid = false;
}

void track_set_cfg(track_ctx_t *ctx, const track_cfg_t *cfg)
{
    if (ctx == NULL || cfg == NULL) {
        return;
    }
    ctx->cfg = *cfg;
    sanitize_cfg(&ctx->cfg);
}

esp_err_t track_set_ref(track_ctx_t *ctx, const track_ref_t *ref)
{
    if (ctx == NULL || ref == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (ref->w < TRACK_REF_MIN_W || ref->w > TRACK_REF_MAX_W ||
        ref->h < TRACK_REF_MIN_H || ref->h > TRACK_REF_MAX_H || !(ref->aspect > 0.0f)) {
        return ESP_ERR_INVALID_ARG;
    }
    ctx->ref = *ref;
    ctx->has_ref = true;
    ctx->state = TRACK_STATE_SEARCH;
    ctx->lock_count = 0;
    ctx->lost_frames = 0;
    ctx->f_init = false;
    ctx->last_hit_valid = false;
    ctx->last_hit_x = ctx->last_hit_y = 0.0f;
    ctx->vx = ctx->vy = ctx->vw = ctx->vh = 0.0f;
    return ESP_OK;
}

void track_clear_ref(track_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }
    ctx->has_ref = false;
    ctx->state = TRACK_STATE_IDLE;
    ctx->lock_count = 0;
    ctx->lost_frames = 0;
    ctx->f_init = false;
    ctx->last_hit_valid = false;
    ctx->last_hit_x = ctx->last_hit_y = 0.0f;
    ctx->cx = ctx->cy = ctx->bw = ctx->bh = 0.0f;
    ctx->vx = ctx->vy = ctx->vw = ctx->vh = 0.0f;
}

/* 搜索分辨率（1/ds）反投影 + 积分图。置信度图不落盘：每个像素查完 lut
 * 直接累加进积分图，省下 hw*hh 字节的 PSRAM，行为完全等价。 */
static void build_integral(const struct track_ctx_s *ctx, const uint8_t *rgb565)
{
    const int hw = ctx->hw;
    const int hh = ctx->hh;
    const int w1 = hw + 1;
    const int ds = (int)ctx->ds;
    const int fw = (int)ctx->frame_w;
    const int fh = (int)ctx->frame_h;
    const size_t stride = (size_t)ctx->frame_w * 2u;
    uint32_t *integ = ctx->integ;

    memset(integ, 0, (size_t)w1 * sizeof(uint32_t));
    for (int j = 0; j < hh; j++) {
        int sy = j * ds;
        if (sy >= fh) {
            sy = fh - 1;
        }
        const uint8_t *src = rgb565 + (size_t)sy * stride;
        const uint32_t *prev = integ + (size_t)j * (size_t)w1;
        uint32_t *row = integ + (size_t)(j + 1) * (size_t)w1;
        uint32_t acc = 0;
        row[0] = 0;
        for (int i = 0; i < hw; i++) {
            int sx = i * ds;
            if (sx >= fw) {
                sx = fw - 1;
            }
            acc += track_ref_backproject(&ctx->ref, rd_px(src + (size_t)sx * 2u));
            row[i + 1] = prev[i + 1] + acc;
        }
    }
}

static inline uint32_t box_sum(const struct track_ctx_s *ctx, int x, int y, int bw, int bh)
{
    const int w1 = (int)ctx->hw + 1;
    const uint32_t *r0 = ctx->integ + (size_t)y * (size_t)w1 + (size_t)x;
    const uint32_t *r1 = r0 + (size_t)bh * (size_t)w1;
    return r1[bw] - r0[bw] - r1[0] + r0[0];
}

static inline float box_score(const struct track_ctx_s *ctx, int x, int y, int bw, int bh)
{
    return (float)box_sum(ctx, x, y, bw, bh) / ((float)(bw * bh) * 255.0f);
}

/* 候选排序分数 = 内区均值 − 环绕均值，Q10 定点（1024 表示均值 1.0）。
 * 内区取窗口中心 80%：颜色模型就是从参考图的这一块学的，参考图自带的
 * 背景边角不算进"目标"。环绕 = 内区以外、窗口每边外扩 bw/4 以内。
 * 只按整窗均值排会偏向"躲在目标肚子里的小框"：它均值最高，却不是目标；
 * 加上环绕项后，贴着目标边缘的框分数最高——再小一圈，环绕里就混进目标
 * 自己的颜色，再大一圈，内区里就混进背景。
 * 算术走 track_contrast_q10：粗扫每个候选原本要做浮点除法，改整数定点
 * 去掉这条热路径上的浮点收口；1/1024 的刻度远细于候选间对比度差异。 */
static inline int32_t box_contrast(const struct track_ctx_s *ctx, int x, int y, int bw, int bh)
{
    int m = bw / 4;
    if (m < 2) {
        m = 2;
    }
    int ox0 = x - m;
    int oy0 = y - m;
    int ox1 = x + bw + m;
    int oy1 = y + bh + m;
    if (ox0 < 0) {
        ox0 = 0;
    }
    if (oy0 < 0) {
        oy0 = 0;
    }
    if (ox1 > (int)ctx->hw) {
        ox1 = (int)ctx->hw;
    }
    if (oy1 > (int)ctx->hh) {
        oy1 = (int)ctx->hh;
    }
    const int ix = x + bw / TRACK_CROP_DIV;
    const int iy = y + bh / TRACK_CROP_DIV;
    const int iw = bw - 2 * (bw / TRACK_CROP_DIV);
    const int ih = bh - 2 * (bh / TRACK_CROP_DIV);
    const int area = iw * ih;
    const int rarea = (ox1 - ox0) * (oy1 - oy0) - area;
    const uint32_t s = box_sum(ctx, ix, iy, iw, ih);
    if (rarea <= 0) {
        return track_contrast_q10(s, area, 0u, rarea);
    }
    const uint32_t ring = box_sum(ctx, ox0, oy0, ox1 - ox0, oy1 - oy0) - s;
    return track_contrast_q10(s, area, ring, rarea);
}

static inline bool cand_overlap(const track_cand_t *a, const track_cand_t *b)
{
    return (a->x < b->x + b->bw) && (b->x < a->x + a->bw) &&
           (a->y < b->y + b->bh) && (b->y < a->y + a->bh);
}

/* 维护"两两不重叠、对比度最高的三个候选"。新候选与已有候选重叠时二选一：
 * 留下对比度高的那个。这样先扫到的粗糙窗口挡不住同位置更贴合的窗口，
 * 列表里又始终不会出现两个互相重叠的候选。 */
static void cands_offer(track_cands_t *list, const track_cand_t *cand)
{
    for (int i = 0; i < list->n; ) {
        if (!cand_overlap(&list->c[i], cand)) {
            i++;
            continue;
        }
        if (list->c[i].contrast_q10 >= cand->contrast_q10) {
            return;
        }
        for (int j = i; j + 1 < list->n; j++) {
            list->c[j] = list->c[j + 1];
        }
        list->n--;
    }
    if (list->n == TRACK_MAX_CANDS && cand->contrast_q10 <= list->c[TRACK_MAX_CANDS - 1].contrast_q10) {
        return;
    }
    int pos = (list->n < TRACK_MAX_CANDS) ? list->n++ : TRACK_MAX_CANDS - 1;
    while (pos > 0 && list->c[pos - 1].contrast_q10 < cand->contrast_q10) {
        list->c[pos] = list->c[pos - 1];
        pos--;
    }
    list->c[pos] = *cand;
}

/* 在 [xa,xb]×[ya,yb]（闭区间）内按 step 扫一遍，末尾位置一定扫到。 */
static void scan_rect(const struct track_ctx_s *ctx, track_cands_t *list, int bw, int bh,
                      int xa, int ya, int xb, int yb, int step)
{
    for (int y = ya; ; ) {
        for (int x = xa; ; ) {
            track_cand_t cand;
            cand.x = (int16_t)x;
            cand.y = (int16_t)y;
            cand.bw = (int16_t)bw;
            cand.bh = (int16_t)bh;
            cand.step = (int16_t)step;
            cand.score = 0.0f;
            cand.ncc = 0.0f;
            cand.hist = 0.0f;
            cand.contrast_q10 = box_contrast(ctx, x, y, bw, bh);
            cands_offer(list, &cand);
            if (x >= xb) {
                break;
            }
            x = (x + step > xb) ? xb : x + step;
        }
        if (y >= yb) {
            break;
        }
        y = (y + step > yb) ? yb : y + step;
    }
}

/* SEARCH：按参考图宽高比在 min_box..max_box（320 宽基准 × cfg_scale）之间
 * 取几何级数尺度扫全图，边长再除以 ds 落到搜索分辨率。 */
static void search_global(const struct track_ctx_s *ctx, track_cands_t *list)
{
    const float max_px = (float)ctx->cfg.max_box_px * ctx->cfg_scale;
    float w = (float)ctx->cfg.min_box_px * ctx->cfg_scale;
    const float ds = (float)ctx->ds;
    for (int guard = 0; guard < 48; guard++) {
        int bw = (int)(w / ds + 0.5f);
        int bh = (int)(w / ctx->ref.aspect / ds + 0.5f);
        if (bw < TRACK_HALF_MIN_BOX) {
            bw = TRACK_HALF_MIN_BOX;
        }
        if (bh < TRACK_HALF_MIN_BOX) {
            bh = TRACK_HALF_MIN_BOX;
        }
        if (bw <= (int)ctx->hw && bh <= (int)ctx->hh) {
            int step = bw / 4;
            if (step < 2) {
                step = 2;
            }
            scan_rect(ctx, list, bw, bh, 0, 0, (int)ctx->hw - bw, (int)ctx->hh - bh, step);
        }
        if (w >= max_px) {
            break;
        }
        w *= TRACK_SCALE_RATIO;
        if (w > max_px) {
            w = max_px;
        }
    }
}

/* TRACK/LOST：只在预测位置附近、半径 local_ratio × 框尺寸内找，
 * 尺度限制在 0.8..1.25。 */
static void search_local(const struct track_ctx_s *ctx, float pcx, float pcy, track_cands_t *list)
{
    const float ds = (float)ctx->ds;
    /* 最小基准边长 8 是 320 宽画面基准像素（VGA 有效 16px）。
     * 下限必须按比例一起抬：只抬一个轴会改掉宽高比，粗扫候选跟着漂。 */
    const float min_base = 8.0f * ctx->cfg_scale;
    float base_w = ctx->bw;
    float base_h = ctx->bh;
    if (base_w > 0.0f && base_h > 0.0f) {
        const float min_side = (base_w < base_h) ? base_w : base_h;
        if (min_side < min_base) {
            const float s = min_base / min_side;
            base_w *= s;
            base_h *= s;
        }
    } else {
        base_w = min_base;
        base_h = min_base;
    }

    int ic = (int)(pcx / ds);
    int jc = (int)(pcy / ds);
    if (ic < 0) {
        ic = 0;
    } else if (ic > (int)ctx->hw - 1) {
        ic = (int)ctx->hw - 1;
    }
    if (jc < 0) {
        jc = 0;
    } else if (jc > (int)ctx->hh - 1) {
        jc = (int)ctx->hh - 1;
    }
    int rx = (int)(ctx->cfg.local_ratio * base_w / ds + 0.5f);
    int ry = (int)(ctx->cfg.local_ratio * base_h / ds + 0.5f);

    for (int k = 0; k < TRACK_TRACK_SCALES_N; k++) {
        int bw = (int)(base_w * s_track_scales[k] / ds + 0.5f);
        int bh = (int)(base_h * s_track_scales[k] / ds + 0.5f);
        if (bw < TRACK_HALF_MIN_BOX) {
            bw = TRACK_HALF_MIN_BOX;
        }
        if (bh < TRACK_HALF_MIN_BOX) {
            bh = TRACK_HALF_MIN_BOX;
        }
        if (bw > (int)ctx->hw || bh > (int)ctx->hh) {
            continue;
        }
        int xa = ic - rx - bw / 2;
        int xb = ic + rx - bw / 2;
        int ya = jc - ry - bh / 2;
        int yb = jc + ry - bh / 2;
        if (xa < 0) {
            xa = 0;
        }
        if (ya < 0) {
            ya = 0;
        }
        if (xb > (int)ctx->hw - bw) {
            xb = (int)ctx->hw - bw;
        }
        if (yb > (int)ctx->hh - bh) {
            yb = (int)ctx->hh - bh;
        }
        if (xa > xb || ya > yb) {
            continue;
        }
        int step = bw / 8;
        if (step < 1) {
            step = 1;
        }
        scan_rect(ctx, list, bw, bh, xa, ya, xb, yb, step);
    }
}

/* 粗扫的步长是半个框宽量级，框中心可能偏出好几像素；这里在粗步长范围内
 * 逐像素再扫一遍，只平移不改尺度。按对比度从高到低处理，细化后与更优候选
 * 重叠的直接丢掉。 */
static void refine_cands(const struct track_ctx_s *ctx, track_cands_t *list)
{
    for (int i = 0; i < list->n; i++) {
        track_cand_t *c = &list->c[i];
        int xa = c->x - c->step;
        int xb = c->x + c->step;
        int ya = c->y - c->step;
        int yb = c->y + c->step;
        if (xa < 0) {
            xa = 0;
        }
        if (ya < 0) {
            ya = 0;
        }
        if (xb > (int)ctx->hw - c->bw) {
            xb = (int)ctx->hw - c->bw;
        }
        if (yb > (int)ctx->hh - c->bh) {
            yb = (int)ctx->hh - c->bh;
        }
        for (int y = ya; y <= yb; y++) {
            for (int x = xa; x <= xb; x++) {
                int32_t v = box_contrast(ctx, x, y, c->bw, c->bh);
                if (v > c->contrast_q10) {
                    c->contrast_q10 = v;
                    c->x = (int16_t)x;
                    c->y = (int16_t)y;
                }
            }
        }
        for (int j = i + 1; j < list->n; ) {
            if (cand_overlap(c, &list->c[j])) {
                for (int k = j; k + 1 < list->n; k++) {
                    list->c[k] = list->c[k + 1];
                }
                list->n--;
            } else {
                j++;
            }
        }
    }
}

/* 把 (x0,y0,cw,ch) 区域按面积平均缩成 24×24 亮度。
 * 与 track_ref.c 里的同名实现同形（那边源是参考图），改动要同步。 */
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
                    sum += patch_luma(row);
                    row += 2;
                    n++;
                }
            }
            dst[j * TRACK_TPL_SIZE + i] = (uint8_t)(sum / n);
        }
    }
}

/* 零均值归一化互相关。模板已去均值并以 128 为中心，整数实现见 track_ncc.c
 * （逐像素整数累加，末尾单次 sqrtf/除法收口）。模板或 patch 没有纹理时返回 0：
 * 纯色块和谁都不相关，不能算"匹配"。 */
static float zncc(const struct track_ctx_s *ctx, const uint8_t *lum)
{
    return track_ncc_score(&ctx->ref, lum);
}

/* 把候选框（原始分辨率）最近邻抽稀拷进 patch 缓冲，返回拷贝后的尺寸。 */
static void copy_patch(const struct track_ctx_s *ctx, const uint8_t *rgb565, int x, int y, int w, int h,
                       int *pw, int *ph)
{
    const int fw = (int)ctx->frame_w;
    const int fh = (int)ctx->frame_h;
    int sx = (w + TRACK_PATCH_MAX - 1) / TRACK_PATCH_MAX;
    int sy = (h + TRACK_PATCH_MAX - 1) / TRACK_PATCH_MAX;
    if (sx < 1) {
        sx = 1;
    }
    if (sy < 1) {
        sy = 1;
    }
    const int nw = (w + sx - 1) / sx;
    const int nh = (h + sy - 1) / sy;

    for (int j = 0; j < nh; j++) {
        int yy = y + j * sy;
        if (yy < 0) {
            yy = 0;
        } else if (yy >= fh) {
            yy = fh - 1;
        }
        const uint8_t *row = rgb565 + (size_t)yy * (size_t)fw * 2u;
        uint8_t *dst = ctx->patch + (size_t)j * TRACK_PATCH_STRIDE;
        for (int i = 0; i < nw; i++) {
            int xx = x + i * sx;
            if (xx < 0) {
                xx = 0;
            } else if (xx >= fw) {
                xx = fw - 1;
            }
            const uint8_t *p = row + (size_t)xx * 2u;
            dst[2 * i] = p[0];
            dst[2 * i + 1] = p[1];
        }
    }
    *pw = nw;
    *ph = nh;
}

/* 候选的窗口反投影均值。积分图是搜索分辨率（1/ds）的，框换算时取整，
 * 差一两像素对均值没有可见影响。 */
static float cand_score(const struct track_ctx_s *ctx, int x, int y, int w, int h)
{
    const int ds = (int)ctx->ds;
    int hw = w / ds;
    int hh = h / ds;
    if (hw < TRACK_HALF_MIN_BOX) {
        hw = TRACK_HALF_MIN_BOX;
    }
    if (hh < TRACK_HALF_MIN_BOX) {
        hh = TRACK_HALF_MIN_BOX;
    }
    int hx = x / ds;
    int hy = y / ds;
    if (hx > (int)ctx->hw - hw) {
        hx = (int)ctx->hw - hw;
    }
    if (hy > (int)ctx->hh - hh) {
        hy = (int)ctx->hh - hh;
    }
    if (hx < 0) {
        hx = 0;
    }
    if (hy < 0) {
        hy = 0;
    }
    return box_score(ctx, hx, hy, hw, hh);
}

/* 24×24 稀疏采样在单轴上的取点公式（含帧内 clamp）。ROI 快路径与原帧路径
 * 共用它，保证两条路径的取点逐点一致。 */
static inline int ncc_sample_pos(int base, int span, int idx, int limit)
{
    int v = base + (idx * span + span / 2) / TRACK_TPL_SIZE;
    if (v < 0) {
        v = 0;
    } else if (v >= limit) {
        v = limit - 1;
    }
    return v;
}

/* 细搜用的廉价 ZNCC：直接在帧上按 24×24 点采样（最近邻），省掉 patch 拷贝
 * 和面积平均。峰值位置与精确版一致，精度差半个像素，所以最后要用精确版收口。
 * 裁剪比例与模板一致（参考图中心 80%）。 */
static float cand_ncc_fast(struct track_ctx_s *ctx, const uint8_t *rgb565, int x, int y, int w, int h)
{
    if (ctx->zncc_calls < 0xFFFFu) {
        ctx->zncc_calls++;
    }
    const int fw = (int)ctx->frame_w;
    const int fh = (int)ctx->frame_h;
    const int x0 = x + w / TRACK_CROP_DIV;
    const int y0 = y + h / TRACK_CROP_DIV;
    const int cw = w - 2 * (w / TRACK_CROP_DIV);
    const int ch = h - 2 * (h / TRACK_CROP_DIV);
    uint8_t lum[TRACK_TPL_N];

    /* 逐调用判定采样点是否全在 ROI 内：细化后段尺度链式放大、贴边 clamp
     * 都可能让框越出 roi_prepare 的估算范围，只要有一点不在就整次回退
     * 原帧路径，语义与无缓存时完全一致（只是这次调用失去加速）。 */
    bool use_roi = false;
    if (ctx->roi_valid) {
        int xa = ncc_sample_pos(x0, cw, 0, fw);
        int xb = ncc_sample_pos(x0, cw, TRACK_TPL_SIZE - 1, fw);
        int ya = ncc_sample_pos(y0, ch, 0, fh);
        int yb = ncc_sample_pos(y0, ch, TRACK_TPL_SIZE - 1, fh);
        /* 采样序列在索引上单调，但防御性取两端极值，不依赖 span 非负 */
        if (xa > xb) {
            const int t = xa;
            xa = xb;
            xb = t;
        }
        if (ya > yb) {
            const int t = ya;
            ya = yb;
            yb = t;
        }
        use_roi = xa >= ctx->roi_x && xb < ctx->roi_x + ctx->roi_w &&
                  ya >= ctx->roi_y && yb < ctx->roi_y + ctx->roi_h;
    }

    if (use_roi) {
        for (int j = 0; j < TRACK_TPL_SIZE; j++) {
            const int yy = ncc_sample_pos(y0, ch, j, fh);
            const uint8_t *row = ctx->roi + (size_t)(yy - ctx->roi_y) * (size_t)ctx->roi_w;
            for (int i = 0; i < TRACK_TPL_SIZE; i++) {
                const int xx = ncc_sample_pos(x0, cw, i, fw);
                lum[j * TRACK_TPL_SIZE + i] = row[xx - ctx->roi_x];
            }
        }
        if (ctx->roi_calls < 0xFFFFu) {
            ctx->roi_calls++;
        }
    } else {
        for (int j = 0; j < TRACK_TPL_SIZE; j++) {
            int yy = y0 + (j * ch + ch / 2) / TRACK_TPL_SIZE;
            if (yy < 0) {
                yy = 0;
            } else if (yy >= fh) {
                yy = fh - 1;
            }
            const uint8_t *row = rgb565 + (size_t)yy * (size_t)fw * 2u;
            for (int i = 0; i < TRACK_TPL_SIZE; i++) {
                int xx = x0 + (i * cw + cw / 2) / TRACK_TPL_SIZE;
                if (xx < 0) {
                    xx = 0;
                } else if (xx >= fw) {
                    xx = fw - 1;
                }
                lum[j * TRACK_TPL_SIZE + i] = (uint8_t)patch_luma(row + (size_t)xx * 2u);
            }
        }
    }
    return zncc(ctx, lum);
}

/* 精确 ZNCC：拷进 patch 缓冲再面积平均到 24×24（与模板同一种重采样）。 */
static float cand_ncc(struct track_ctx_s *ctx, const uint8_t *rgb565, int x, int y, int w, int h)
{
    if (ctx->zncc_calls < 0xFFFFu) {
        ctx->zncc_calls++;
    }
    int pw = 0;
    int ph = 0;
    copy_patch(ctx, rgb565, x, y, w, h, &pw, &ph);
    if (pw < 4 || ph < 4) {
        return 0.0f;
    }
    uint8_t lum[TRACK_TPL_N];
    const int x0 = pw / TRACK_CROP_DIV;
    const int y0 = ph / TRACK_CROP_DIV;
    resample_lum(ctx->patch, TRACK_PATCH_STRIDE, x0, y0, pw - 2 * x0, ph - 2 * y0, lum);
    return zncc(ctx, lum);
}

/* 完整验证：窗口均值 + 模板 ZNCC + 颜色直方图交集。 */
static void verify_cand(const struct track_ctx_s *ctx, const uint8_t *rgb565, track_cand_t *cand)
{
    cand->score = cand_score(ctx, cand->x, cand->y, cand->bw, cand->bh);

    int pw = 0;
    int ph = 0;
    copy_patch(ctx, rgb565, cand->x, cand->y, cand->bw, cand->bh, &pw, &ph);
    if (pw < 4 || ph < 4) {
        cand->ncc = 0.0f;
        cand->hist = 0.0f;
        return;
    }
    uint8_t lum[TRACK_TPL_N];
    const int x0 = pw / TRACK_CROP_DIV;
    const int y0 = ph / TRACK_CROP_DIV;
    resample_lum(ctx->patch, TRACK_PATCH_STRIDE, x0, y0, pw - 2 * x0, ph - 2 * y0, lum);
    cand->ncc = zncc(ctx, lum);
    cand->hist = track_ref_hist_match_stride(&ctx->ref, ctx->patch, (uint16_t)pw,
                                             (uint16_t)ph, TRACK_PATCH_STRIDE);
}

/* 在 [−range, +range] 内按 step 扫位置（原始分辨率整像素），ZNCC 最高的留下。 */
static void search_pos(struct track_ctx_s *ctx, const uint8_t *rgb565, track_cand_t *cand,
                       int range, int step, bool fast)
{
    const int cx = (int)cand->x + (int)cand->bw / 2;
    const int cy = (int)cand->y + (int)cand->bh / 2;
    int bx = cand->x;
    int by = cand->y;
    float best = cand->ncc;

    for (int dy = -range; dy <= range; dy += step) {
        for (int dx = -range; dx <= range; dx += step) {
            if (dx == 0 && dy == 0) {
                continue;
            }
            int x = cx + dx - (int)cand->bw / 2;
            int y = cy + dy - (int)cand->bh / 2;
            if (x < 0) {
                x = 0;
            } else if (x > (int)ctx->frame_w - (int)cand->bw) {
                x = (int)ctx->frame_w - (int)cand->bw;
            }
            if (y < 0) {
                y = 0;
            } else if (y > (int)ctx->frame_h - (int)cand->bh) {
                y = (int)ctx->frame_h - (int)cand->bh;
            }
            float v = fast ? cand_ncc_fast(ctx, rgb565, x, y, cand->bw, cand->bh)
                           : cand_ncc(ctx, rgb565, x, y, cand->bw, cand->bh);
            if (v > best) {
                best = v;
                bx = x;
                by = y;
            }
        }
    }
    cand->x = (int16_t)bx;
    cand->y = (int16_t)by;
    cand->ncc = best;
}

/* 中心不动，在当前尺度的上下各一档里取 ZNCC 最高的。 */
static void search_scale(struct track_ctx_s *ctx, const uint8_t *rgb565, track_cand_t *cand, bool fast)
{
    static const float s_factors[4] = { 0.87f, 0.93f, 1.07f, 1.15f };
    const int cx = (int)cand->x + (int)cand->bw / 2;
    const int cy = (int)cand->y + (int)cand->bh / 2;
    const int w0 = cand->bw;
    const int h0 = cand->bh;
    int bw = w0;
    int bh = h0;
    int bx = cand->x;
    int by = cand->y;
    float best = cand->ncc;

    for (int k = 0; k < 4; k++) {
        int w = (int)((float)w0 * s_factors[k] + 0.5f);
        int h = (int)((float)h0 * s_factors[k] + 0.5f);
        if (w < 4 || h < 4 || w > (int)ctx->frame_w || h > (int)ctx->frame_h) {
            continue;
        }
        int x = cx - w / 2;
        int y = cy - h / 2;
        if (x < 0) {
            x = 0;
        } else if (x > (int)ctx->frame_w - w) {
            x = (int)ctx->frame_w - w;
        }
        if (y < 0) {
            y = 0;
        } else if (y > (int)ctx->frame_h - h) {
            y = (int)ctx->frame_h - h;
        }
        float v = fast ? cand_ncc_fast(ctx, rgb565, x, y, w, h)
                       : cand_ncc(ctx, rgb565, x, y, w, h);
        if (v > best) {
            best = v;
            bw = w;
            bh = h;
            bx = x;
            by = y;
        }
    }
    cand->x = (int16_t)bx;
    cand->y = (int16_t)by;
    cand->bw = (int16_t)bw;
    cand->bh = (int16_t)bh;
    cand->ncc = best;
}

/* 位置和尺度一起定：五个尺度各扫一遍位置，取 ZNCC 最高的组合。
 * 两者是耦合的——尺度一变，条带相对框中心的偏移跟着变，先定位置再定尺度
 * 会卡在"位置按旧尺度对准"的局部最优里。
 * 位置步长随框尺寸放大：大框上偏移 2px 对 ZNCC 几乎没有影响，扫得再细
 * 也是白费。 */
static void search_scale_pos(struct track_ctx_s *ctx, const uint8_t *rgb565, track_cand_t *cand,
                             int range, int step)
{
    static const float s_factors[5] = { 1.00f, 0.87f, 0.93f, 1.07f, 1.15f };
    const int cx = (int)cand->x + (int)cand->bw / 2;
    const int cy = (int)cand->y + (int)cand->bh / 2;
    const int w0 = cand->bw;
    const int h0 = cand->bh;
    const int kmax = range / step;
    int bx = cand->x;
    int by = cand->y;
    int bw = w0;
    int bh = h0;
    float best = cand_ncc_fast(ctx, rgb565, cand->x, cand->y, w0, h0);

    for (int k = 0; k < 5; k++) {
        int w = (int)((float)w0 * s_factors[k] + 0.5f);
        int h = (int)((float)h0 * s_factors[k] + 0.5f);
        if (w < 4 || h < 4 || w > (int)ctx->frame_w || h > (int)ctx->frame_h) {
            continue;
        }
        for (int ky = -kmax; ky <= kmax; ky++) {
            for (int kx = -kmax; kx <= kmax; kx++) {
                if (k == 0 && kx == 0 && ky == 0) {
                    continue; /* 起点已经算过 */
                }
                int x = cx + kx * step - w / 2;
                int y = cy + ky * step - h / 2;
                if (x < 0) {
                    x = 0;
                } else if (x > (int)ctx->frame_w - w) {
                    x = (int)ctx->frame_w - w;
                }
                if (y < 0) {
                    y = 0;
                } else if (y > (int)ctx->frame_h - h) {
                    y = (int)ctx->frame_h - h;
                }
                float v = cand_ncc_fast(ctx, rgb565, x, y, w, h);
                if (v > best) {
                    best = v;
                    bx = x;
                    by = y;
                    bw = w;
                    bh = h;
                }
            }
        }
    }
    cand->x = (int16_t)bx;
    cand->y = (int16_t)by;
    cand->bw = (int16_t)bw;
    cand->bh = (int16_t)bh;
    cand->ncc = best;
}

/* 把候选周围细化搜索可能访问的区域转成 luma8 填进 ROI 缓存。
 * 矩形取候选初始中心 ±(range + ceil(尺度上限边长/2) + 3)：覆盖
 * search_scale_pos 的 5 档尺度与 ±range 位置网格、search_pos(±1) 与取整余量。
 * 四边裁到帧内；装不下、为空或未设置缓存都让 roi_valid=false，后续
 * cand_ncc_fast 整次回退原帧路径（语义不变）。 */
static void roi_prepare(struct track_ctx_s *ctx, const uint8_t *rgb565,
                        const track_cand_t *cand, int range, int step)
{
    ctx->roi_valid = false;
    (void)step; /* 位置网格总偏移不超过 range，矩形估算不需要 step */
    if (ctx->roi == NULL || ctx->roi_bytes == 0) {
        return;
    }
    const int fw = (int)ctx->frame_w;
    const int fh = (int)ctx->frame_h;
    const int cx = (int)cand->x + (int)cand->bw / 2;
    const int cy = (int)cand->y + (int)cand->bh / 2;
    const int wmax = (int)ceilf((float)cand->bw * 1.15f);
    const int hmax = (int)ceilf((float)cand->bh * 1.15f);
    const int half_w = range + wmax / 2 + 3;
    const int half_h = range + hmax / 2 + 3;
    int x0 = cx - half_w;
    int y0 = cy - half_h;
    int x1 = cx + half_w;
    int y1 = cy + half_h;
    if (x0 < 0) {
        x0 = 0;
    }
    if (y0 < 0) {
        y0 = 0;
    }
    if (x1 > fw) {
        x1 = fw;
    }
    if (y1 > fh) {
        y1 = fh;
    }
    if (x1 <= x0 || y1 <= y0) {
        return;
    }
    const int rw = x1 - x0;
    const int rh = y1 - y0;
    if ((size_t)rw * (size_t)rh > ctx->roi_bytes) {
        return;
    }
    /* 逐行连续读原帧；填充用的是同一个 patch_luma，与 cand_ncc_fast 直读
     * 帧时逐点同源，缓存开/关的 ZNCC 结果才能完全一致。 */
    const size_t stride = (size_t)fw * 2u;
    for (int j = 0; j < rh; j++) {
        const uint8_t *src = rgb565 + (size_t)(y0 + j) * stride + (size_t)x0 * 2u;
        uint8_t *dst = ctx->roi + (size_t)j * (size_t)rw;
        for (int i = 0; i < rw; i++) {
            dst[i] = (uint8_t)patch_luma(src);
            src += 2;
        }
    }
    ctx->roi_x = x0;
    ctx->roi_y = y0;
    ctx->roi_w = rw;
    ctx->roi_h = rh;
    ctx->roi_valid = true;
}

/* 位置 + 尺度细化。
 * 反投影只认颜色：分不出"参考图自带的背景边角"和"画面背景"，对比度最优的
 * 框会系统性偏小一档，中心也只准到搜索网格的 ds 像素（QVGA 2px、VGA 4px）；
 * 模板 ZNCC 对这两样都敏感（错开一格就掉到 0.5 以下），用它把框拉回参考图构图。
 * 搜索范围按框尺寸放大：用户裁图时目标未必正好居中。 */
static void refine_local(struct track_ctx_s *ctx, const uint8_t *rgb565, track_cand_t *cand)
{
    int range = (int)cand->bw / 8;
    if (range < 4) {
        range = 4;
    } else if (range > 16) {
        range = 16;
    }
    int step = ((int)cand->bw / 16) & ~1;
    if (step < 2) {
        step = 2;
    }

    roi_prepare(ctx, rgb565, cand, range, step);
    search_scale_pos(ctx, rgb565, cand, range, step);
    search_pos(ctx, rgb565, cand, 1, 1, true);
    /* 尺度再走两轮：跟踪态里对比度常把框缩到 0.8 倍，一轮只够拉回 1.15 倍。
     * M5-c 曾试过合并为单轮/去掉末尾精确收口，宽范围合成场景对拍出现框尺寸
     * 最多差 6px、中心差 >1px、34px 目标漏锁等回归，故两项精简均已回退。
     * M5-d 的 search_scale_pos 粗到细（粗网格 2*step + 细层 ±step 3×3）同样
     * 在宽范围 probe 对拍中因窄峰/近并列多解出现大量中心差 >1px、框尺寸差
     * >2px（部分变体还漏锁），未达精度线，已放弃并保留全网格实现。 */
    search_scale(ctx, rgb565, cand, true);
    search_scale(ctx, rgb565, cand, true);

    /* 细化不能越过配置的框尺寸范围：粗扫最小只到 min_box_px，细化却能把框
     * 缩到 7px（真机日志），此时 24×24 模板是从 7px 上采样出来的，颜色直方图
     * 也只剩背景，锁不住。统一按参考图宽高比夹回 [min,max]，保持中心不动。 */
    box_clamp_cand(ctx, cand);

    /* 廉价采样差半个像素，用精确版再收一次口。 */
    cand->ncc = cand_ncc(ctx, rgb565, cand->x, cand->y, cand->bw, cand->bh);
    search_pos(ctx, rgb565, cand, 1, 1, false);
}

/* 加权综合分（0..1 量纲，权重和为 1）。 */
static inline float combo_score(const track_cand_t *cand)
{
    return TRACK_W_SCORE * cand->score + TRACK_W_NCC * cand->ncc + TRACK_W_HIST * cand->hist;
}

/* 综合分门槛 = 三项基准门限的同一组加权和：三项都刚好等于门限时
 * combo 恰好等于门槛，与旧的全与门限等价。 */
static inline float combo_threshold(float thr_score, float thr_ncc, float thr_hist)
{
    return TRACK_W_SCORE * thr_score + TRACK_W_NCC * thr_ncc + TRACK_W_HIST * thr_hist;
}

/* 单项硬下限：基准门限 × 0.5，三项都要过。 */
static inline bool cand_hard_ok(const track_cand_t *cand, float thr_score, float thr_ncc, float thr_hist)
{
    return cand->score >= thr_score * TRACK_HARD_FLOOR_SCALE &&
           cand->ncc >= thr_ncc * TRACK_HARD_FLOOR_SCALE &&
           cand->hist >= thr_hist * TRACK_HARD_FLOOR_SCALE;
}

/* 候选通过「单项硬下限 + 加权综合分」才返回综合分，否则返回 -1。
 * 单项掉一点但其它项余量够可以补回来，三项全崩仍被硬下限直接否决。 */
static float cand_quality(const track_cand_t *cand, float thr_score, float thr_ncc, float thr_hist)
{
    if (!cand_hard_ok(cand, thr_score, thr_ncc, thr_hist)) {
        return -1.0f;
    }
    const float combo = combo_score(cand);
    if (combo < combo_threshold(thr_score, thr_ncc, thr_hist)) {
        return -1.0f;
    }
    return combo;
}

/* 初步验证后的候选排序：预筛以单项硬下限为主（新综合分语义下 score 可
 * 低于基准门限、靠 ncc/hist 补）；仍保留旧的 score 门限作为兜底——粗扫
 * 阶段 ncc 是在未细化的框上算的，尺度/位置偏差会把 ncc 压得很低（细化后
 * 可回到 1.0），只认硬下限会把唯一能细化的目标候选直接丢掉。两条都不满足
 * 才跳过。按加权综合分降序，分差量化到一档以内视为相近，插入排序只在
 * 严格更大时前移，因此相近时保持粗扫顺序。
 * 返回可细化候选个数，索引写进 order。 */
static int cands_rank(const track_cands_t *cands, float thr_score, float thr_ncc, float thr_hist,
                      int *order)
{
    int key[TRACK_MAX_CANDS];
    int n = 0;
    for (int i = 0; i < cands->n; i++) {
        const track_cand_t *c = &cands->c[i];
        if (!cand_hard_ok(c, thr_score, thr_ncc, thr_hist) && c->score < thr_score) {
            continue;
        }
        const int k = (int)(combo_score(c) * TRACK_EST_QUANT);
        int pos = n++;
        order[pos] = i;
        key[pos] = k;
        while (pos > 0 && key[pos - 1] < key[pos]) {
            int tk = key[pos - 1];
            key[pos - 1] = key[pos];
            key[pos] = tk;
            int ti = order[pos - 1];
            order[pos - 1] = order[pos];
            order[pos] = ti;
            pos--;
        }
    }
    return n;
}

/* 状态级夹取：保持 cx/cy 不动，只把平滑后的尺寸用统一规则夹回范围。
 * 尺寸被夹动时，把继续把状态顶出边界的那个方向的速度清零，避免下一帧
 * 外推又把它带出界外。 */
static void filter_clamp_state(struct track_ctx_s *ctx)
{
    const float w_old = ctx->bw;
    const float h_old = ctx->bh;
    float w = w_old;
    float h = h_old;
    box_size_clamp(ctx, w_old, &w, &h);
    if (w > w_old) {
        if (ctx->vw < 0.0f) {
            ctx->vw = 0.0f;
        }
    } else if (w < w_old) {
        if (ctx->vw > 0.0f) {
            ctx->vw = 0.0f;
        }
    }
    if (h > h_old) {
        if (ctx->vh < 0.0f) {
            ctx->vh = 0.0f;
        }
    } else if (h < h_old) {
        if (ctx->vh > 0.0f) {
            ctx->vh = 0.0f;
        }
    }
    ctx->bw = w;
    ctx->bh = h;
}

/* α-β 滤波：预测 → 与测量比 → 修位置和速度。尺寸也走同一套，免得框大小
 * 跟着逐帧测量抖。dt 不可信时不外推、直接取测量并清零速度，否则旧速度会
 * 被带到下一帧，框直接飞出去。三条写入路径最后都过一遍状态夹取：测量框
 * 虽然夹过，但外推或残差仍可能把平滑状态拖到 min/max 之外。 */
static void filter_update(struct track_ctx_s *ctx, float mx, float my, float mw, float mh, uint32_t now_ms)
{
    if (!ctx->f_init) {
        ctx->cx = mx;
        ctx->cy = my;
        ctx->bw = mw;
        ctx->bh = mh;
        ctx->vx = ctx->vy = ctx->vw = ctx->vh = 0.0f;
        ctx->last_ms = now_ms;
        ctx->f_init = true;
        filter_clamp_state(ctx);
        return;
    }

    const uint32_t dms = now_ms - ctx->last_ms;
    ctx->last_ms = now_ms;
    if (dms == 0u || dms > TRACK_MAX_DT_MS) {
        ctx->cx = mx;
        ctx->cy = my;
        ctx->bw = mw;
        ctx->bh = mh;
        ctx->vx = ctx->vy = ctx->vw = ctx->vh = 0.0f;
        filter_clamp_state(ctx);
        return;
    }

    const float dt = (float)dms / 1000.0f;
    const float a = ctx->cfg.alpha;
    const float b = ctx->cfg.beta;
    const float px = ctx->cx + ctx->vx * dt;
    const float py = ctx->cy + ctx->vy * dt;
    const float pw = ctx->bw + ctx->vw * dt;
    const float ph = ctx->bh + ctx->vh * dt;
    const float rx = mx - px;
    const float ry = my - py;
    const float rw = mw - pw;
    const float rh = mh - ph;
    ctx->cx = px + a * rx;
    ctx->cy = py + a * ry;
    ctx->bw = pw + a * rw;
    ctx->bh = ph + a * rh;
    ctx->vx += b * rx / dt;
    ctx->vy += b * ry / dt;
    ctx->vw += b * rw / dt;
    ctx->vh += b * rh / dt;
    filter_clamp_state(ctx);
}

esp_err_t track_process(track_ctx_t *ctx, const uint8_t *rgb565, uint16_t w, uint16_t h,
                        uint32_t seq, uint32_t now_ms, track_result_t *out)
{
    if (ctx == NULL || rgb565 == NULL || out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (w != ctx->frame_w || h != ctx->frame_h) {
        return ESP_ERR_INVALID_ARG;
    }

    out->state = ctx->state;
    out->valid = false;
    out->cx = ctx->cx;
    out->cy = ctx->cy;
    out->w = ctx->bw;
    out->h = ctx->bh;
    out->vx = ctx->vx;
    out->vy = ctx->vy;
    out->score = 0.0f;
    out->ncc = 0.0f;
    out->hist = 0.0f;
    out->lost_frames = ctx->lost_frames;
    out->seq = seq;
    out->prof_integ_us = 0;
    out->prof_coarse_us = 0;
    out->prof_verify_us = 0;
    out->prof_refine_us = 0;
    out->prof_refine_calls = 0;
    out->prof_roi_calls = 0;
    out->prof_zncc_calls = 0;
    ctx->roi_calls = 0;
    ctx->zncc_calls = 0;

    if (!ctx->has_ref || ctx->state == TRACK_STATE_IDLE) {
        out->state = TRACK_STATE_IDLE;
        return ESP_OK;
    }

    const track_cfg_t *cfg = &ctx->cfg;
    const bool global = (ctx->state == TRACK_STATE_SEARCH);

    uint32_t t_phase = prof_now(ctx);
    build_integral(ctx, rgb565);
    uint32_t t_now = prof_now(ctx);
    out->prof_integ_us = t_now - t_phase;

    /* 预测位置 = 上一中心 + 速度 × dt；dt 不可信时退回上一中心。
     * 非 SEARCH 路径用来定位局部搜索窗，也用于运动残差门控。 */
    float pcx = ctx->cx;
    float pcy = ctx->cy;
    track_cands_t cands;
    cands.n = 0;
    if (global) {
        search_global(ctx, &cands);
    } else {
        const uint32_t dms = now_ms - ctx->last_ms;
        if (dms > 0u && dms <= TRACK_MAX_DT_MS) {
            const float dt = (float)dms / 1000.0f;
            pcx += ctx->vx * dt;
            pcy += ctx->vy * dt;
        }
        search_local(ctx, pcx, pcy, &cands);
    }
    refine_cands(ctx, &cands);
    t_phase = prof_now(ctx);
    out->prof_coarse_us = t_phase - t_now;
    /* 粗扫在搜索分辨率网格上结束，之后的验证与细化都按原始分辨率整像素做：
     * ds 像素的网格粒度（QVGA 2px、VGA 4px）对 ZNCC 太粗。 */
    for (int i = 0; i < cands.n; i++) {
        cands.c[i].x = (int16_t)(cands.c[i].x * ctx->ds);
        cands.c[i].y = (int16_t)(cands.c[i].y * ctx->ds);
        cands.c[i].bw = (int16_t)(cands.c[i].bw * ctx->ds);
        cands.c[i].bh = (int16_t)(cands.c[i].bh * ctx->ds);
    }
    /* 所有候选在初次验证前统一按尺寸规则夹取：验证指标、细化与最终上报
     * 必须针对同一个框，不能等兜底分支再改几何。 */
    for (int i = 0; i < cands.n; i++) {
        box_clamp_cand(ctx, &cands.c[i]);
    }

    const float thr_score = global ? cfg->score_thr : cfg->score_thr_track;
    const float thr_ncc = global ? cfg->ncc_thr : cfg->ncc_thr_track;
    const float thr_hist = global ? cfg->hist_thr : cfg->hist_thr_track;

    /* 先对全部候选做一次初步验证：只花一次 verify_cand 拿到 score/ncc/hist，
     * 用于排序和未命中上报；细化约上百次 ZNCC，只给预算内排名靠前的候选。 */
    for (int i = 0; i < cands.n; i++) {
        uint32_t tv = prof_now(ctx);
        verify_cand(ctx, rgb565, &cands.c[i]);
        uint32_t tv2 = prof_now(ctx);
        out->prof_verify_us += tv2 - tv;
    }

    int order[TRACK_MAX_CANDS];
    const int ranked = cands_rank(&cands, thr_score, thr_ncc, thr_hist, order);
    const int budget = global ? TRACK_REFINE_BUDGET_SEARCH : TRACK_REFINE_BUDGET_TRACK;
    int best = -1;
    float best_q = 0.0f;
    int near = -1;
    float near_margin = 0.0f;

    int refined = 0;
    bool cand_refined[TRACK_MAX_CANDS] = { false };
    for (int k = 0; k < ranked && refined < budget; k++) {
        track_cand_t *cand = &cands.c[order[k]];
        uint32_t tr = prof_now(ctx);
        refine_local(ctx, rgb565, cand);
        cand_refined[order[k]] = true;
        out->prof_refine_calls++;
        uint32_t tr2 = prof_now(ctx);
        out->prof_refine_us += tr2 - tr;
        uint32_t tv = prof_now(ctx);
        verify_cand(ctx, rgb565, cand);
        uint32_t tv2 = prof_now(ctx);
        out->prof_verify_us += tv2 - tv;
        refined++;
        const float q = cand_quality(cand, thr_score, thr_ncc, thr_hist);
        if (q >= 0.0f) {
            /* 细化后过全部门限就停，预算留给别的候选没有意义。 */
            best = order[k];
            best_q = q;
            break;
        }
    }

    if (best < 0) {
        /* 细化没命中（或预算外的候选）：统一评估一次。所有候选在验证前
         * 已经统一夹取过，这里直接按现有几何评估。 */
        for (int i = 0; i < cands.n; i++) {
            track_cand_t *cand = &cands.c[i];
            const float q = cand_quality(cand, thr_score, thr_ncc, thr_hist);
            if (q >= 0.0f) {
                if (best < 0 || q > best_q) {
                    best = i;
                    best_q = q;
                }
                continue;
            }
            /* 记下离门限最近的候选：按综合分缺口算，缺口最大的最接近通过；
             * 没过单项硬下限的按最紧的那项下限缺口给负数。列表是按对比度
             * 排的，c[0] 往往是背景边缘，拿它调门限等于盲调。 */
            float m;
            if (!cand_hard_ok(cand, thr_score, thr_ncc, thr_hist)) {
                m = cand->score - thr_score * TRACK_HARD_FLOOR_SCALE;
                float t = cand->ncc - thr_ncc * TRACK_HARD_FLOOR_SCALE;
                if (t < m) {
                    m = t;
                }
                t = cand->hist - thr_hist * TRACK_HARD_FLOOR_SCALE;
                if (t < m) {
                    m = t;
                }
            } else {
                m = combo_score(cand) - combo_threshold(thr_score, thr_ncc, thr_hist);
            }
            if (near < 0 || m > near_margin) {
                near = i;
                near_margin = m;
            }
        }
    }

    /* 非 SEARCH 态运动残差门控：测量中心相对预测中心跳得太远，视为单帧
     * 跟到了远处相似物，按未命中走原来的丢失/宽限逻辑。 */
    if (best >= 0 && !global) {
        const track_cand_t *cand = &cands.c[best];
        const float mcx = (float)cand->x + (float)cand->bw * 0.5f;
        const float mcy = (float)cand->y + (float)cand->bh * 0.5f;
        const float box_max = (float)(cand->bw > cand->bh ? cand->bw : cand->bh);
        float gate = TRACK_MOTION_GATE_BOXES * box_max;
        const float min_gate = TRACK_MOTION_GATE_MIN_PX * ctx->cfg_scale;
        if (gate < min_gate) {
            gate = min_gate;
        }
        const float dx = mcx - pcx;
        const float dy = mcy - pcy;
        if (dx * dx + dy * dy > gate * gate) {
            near = best; /* 被门控拒绝的候选分数留给日志排查 */
            near_margin = 0.0f;
            best = -1;
        }
    }

    /* SEARCH ratio test：除 best 外还有第二个通过门限且综合分与 best
     * 相差不到 AMBIG_MARGIN，说明场景里有多目标/重复纹理，本帧判歧义
     * 按未命中处理，不累计锁定计数，上报 best 的三项分数供排查。 */
    if (best >= 0 && global) {
        float q2 = -1.0f;
        for (int i = 0; i < cands.n; i++) {
            if (i == best) {
                continue;
            }
            float q = cand_quality(&cands.c[i], thr_score, thr_ncc, thr_hist);
            if (q < 0.0f) {
                continue;
            }
            /* 另一个候选也通过了初步门限：预算有剩就同样细化再比。未细化
             * 的粗框分数系统性偏低，直接比会把真正的双目标歧义漏掉。 */
            if (!cand_refined[i] && refined < budget) {
                track_cand_t *other = &cands.c[i];
                uint32_t tr = prof_now(ctx);
                refine_local(ctx, rgb565, other);
                cand_refined[i] = true;
                out->prof_refine_calls++;
                uint32_t tr2 = prof_now(ctx);
                out->prof_refine_us += tr2 - tr;
                uint32_t tv = prof_now(ctx);
                verify_cand(ctx, rgb565, other);
                uint32_t tv2 = prof_now(ctx);
                out->prof_verify_us += tv2 - tv;
                refined++;
                q = cand_quality(other, thr_score, thr_ncc, thr_hist);
            }
            if (q > q2) {
                q2 = q;
            }
        }
        if (q2 >= 0.0f && best_q - q2 < TRACK_AMBIG_MARGIN) {
            near = best;
            near_margin = 0.0f;
            best = -1;
        }
    }

    if (best >= 0) {
        const track_cand_t *cand = &cands.c[best];
        const float mcx = (float)cand->x + (float)cand->bw * 0.5f;
        const float mcy = (float)cand->y + (float)cand->bh * 0.5f;
        out->score = cand->score;
        out->ncc = cand->ncc;
        out->hist = cand->hist;
        filter_update(ctx, mcx, mcy, (float)cand->bw, (float)cand->bh, now_ms);
        if (global) {
            /* 连续命中的位置必须彼此接近；跳太远视为换了目标，计数从本次
             * 重算，避免不同位置的零星命中凑够 lock_frames 误锁。 */
            const float box_max = (float)(cand->bw > cand->bh ? cand->bw : cand->bh);
            const float gate = TRACK_LOCK_GATE_BOXES * box_max;
            bool jumped = false;
            if (ctx->lock_count > 0u && ctx->last_hit_valid) {
                const float dx = mcx - ctx->last_hit_x;
                const float dy = mcy - ctx->last_hit_y;
                jumped = (dx * dx + dy * dy > gate * gate);
            }
            if (jumped) {
                ctx->lock_count = 1u;
            } else if (ctx->lock_count < 255u) {
                ctx->lock_count++;
            }
            ctx->last_hit_x = mcx;
            ctx->last_hit_y = mcy;
            ctx->last_hit_valid = true;
            if (ctx->lock_count >= cfg->lock_frames) {
                ctx->state = TRACK_STATE_TRACK;
                ctx->lost_frames = 0;
            }
        } else {
            ctx->state = TRACK_STATE_TRACK;
            ctx->lost_frames = 0;
        }
    } else {
        /* 没命中也把离门限最近的候选分数报出去，上层调门限时看得到差距。 */
        if (near >= 0) {
            out->score = cands.c[near].score;
            out->ncc = cands.c[near].ncc;
            out->hist = cands.c[near].hist;
        }
        if (global) {
            ctx->lock_count = 0;
            ctx->last_hit_valid = false;
        } else {
            ctx->lost_frames++;
            if (ctx->lost_frames >= cfg->lost_grace) {
                /* 宽限期满了：退回全局搜索。滤波器作废，下次命中重新起算，
                 * 免得拿丢失前的旧速度去外推。 */
                ctx->state = TRACK_STATE_SEARCH;
                ctx->lock_count = 0;
                ctx->lost_frames = 0;
                ctx->f_init = false;
                ctx->last_hit_valid = false;
            } else {
                ctx->state = TRACK_STATE_LOST;
            }
        }
    }

    out->state = ctx->state;
    out->valid = (ctx->state == TRACK_STATE_TRACK);
    out->cx = ctx->cx;
    out->cy = ctx->cy;
    out->w = ctx->bw;
    out->h = ctx->bh;
    out->vx = ctx->vx;
    out->vy = ctx->vy;
    out->lost_frames = ctx->lost_frames;
    out->prof_roi_calls = ctx->roi_calls;
    out->prof_zncc_calls = ctx->zncc_calls;
    return ESP_OK;
}
