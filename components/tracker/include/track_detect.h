/*
 * track_detect：单帧检测 + 跟踪状态机（纯 C，无 IDF 依赖，宿主机可测）。
 *
 * 流程：按搜索步长 ds 抽样反投影（搜索分辨率约 160×120：QVGA ds=2、
 * VGA ds=4）→ 积分图（任意窗口均值 O(1)）→ 搜索候选框（SEARCH 全图多尺度，
 * TRACK/LOST 只在预测位置附近）→ 原始分辨率上用模板 ZNCC + 颜色直方图交集
 * 验证 → α-β 滤波输出平滑框和像素速度。cx/cy/w/h 都是原始帧像素。
 *
 * 组件内部不做任何动态分配：工作内存全部来自 track_init 给的 mem 块
 * （固件里放 PSRAM，宿主机测试用 malloc），用 track_ctx_size 问大小。
 *
 * 像素格式同 track_ref.h：RGB565，小端 uint16（r5g6b5），byte0 是低字节。
 */
#ifndef TRACK_DETECT_H
#define TRACK_DETECT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "track_ref.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TRACK_STATE_IDLE = 0,   /* 没有参考图 */
    TRACK_STATE_SEARCH,     /* 全局搜索 */
    TRACK_STATE_TRACK,      /* 锁定跟踪 */
    TRACK_STATE_LOST,       /* 丢失（宽限期内） */
} track_state_t;

typedef struct {
    /* 以下三项门限是基准门限：单项硬下限 = 该门限 × 0.5（三项都要过），
     * 综合分门槛 = 三项基准门限按权重 0.25 / 0.45 / 0.30 的加权和；
     * 候选按同一权重算综合分，≥ 综合分门槛即通过。 */
    float    score_thr;       /* 搜索态：窗口反投影均值基准门限 0..1（权重 0.25） */
    float    score_thr_track; /* 跟踪态放宽的基准门限（规则同上） */
    float    ncc_thr;         /* 搜索态：模板 ZNCC 基准门限（权重 0.45） */
    float    ncc_thr_track;   /* 跟踪态 ZNCC 基准门限（规则同上） */
    float    hist_thr;        /* 搜索态：颜色直方图匹配基准门限（权重 0.30） */
    float    hist_thr_track;  /* 跟踪态直方图基准门限（规则同上） */
    /* 框边长是「320 宽画面基准的 QVGA 等效像素」，组件内部乘
     * frame_w/320.0f 换算成当前帧原图像素：QVGA 1:1、VGA ×2
     * （默认 16..160 → VGA 有效 32..320）。默认值与 NVS 语义不变。 */
    uint16_t min_box_px;      /* 搜索态最小框边长（320 宽基准） */
    uint16_t max_box_px;      /* 搜索态最大框边长（320 宽基准） */
    uint8_t  lock_frames;     /* 连续命中多少帧才进入 TRACK */
    uint8_t  lost_grace;      /* 连续丢失多少帧后退出 TRACK */
    float    local_ratio;     /* 跟踪态搜索半径 = local_ratio × 框尺寸 */
    float    alpha;           /* α-β 滤波位置增益 */
    float    beta;            /* α-β 滤波速度增益 */
} track_cfg_t;

typedef struct {
    track_state_t state;
    bool          valid;       /* 框是否可用（TRACK 时为 true） */
    float         cx, cy, w, h;/* 平滑后的框，原始分辨率像素坐标 */
    float         vx, vy;      /* 像素速度 px/s */
    float         score;       /* 窗口反投影均值 0..1 */
    float         ncc;         /* 模板 ZNCC，-1..1 */
    float         hist;        /* 直方图匹配 0..1 */
    uint32_t      seq;         /* 对应输入帧序号 */
    uint32_t      lost_frames; /* 连续丢失帧数 */
    uint32_t      proc_us;     /* 由调用方填写，组件不动它 */
    /* 分阶段耗时（微秒）。未注入时钟回调时恒为 0；只在阶段边界取时钟，
     * 不进逐像素内层循环。 */
    uint32_t      prof_integ_us;     /* 积分图构建 */
    uint32_t      prof_coarse_us;    /* 粗扫：全局/局部搜索 + 候选重扫 */
    uint32_t      prof_verify_us;    /* verify_cand 累计 */
    uint32_t      prof_refine_us;    /* refine_local 累计 */
    uint16_t      prof_refine_calls; /* 本帧 refine_local 调用次数（与时钟无关） */
    uint16_t      prof_roi_calls;    /* 本帧 cand_ncc_fast 命中 ROI 缓存的调用次数 */
    /* 本帧 cand_ncc_fast + cand_ncc 调用次数（诊断/测试用，不含 verify_cand
     * 内部的精确 ZNCC），用于量化细化阶段 ZNCC 调用数变化。 */
    uint16_t      prof_zncc_calls;
} track_result_t;

typedef struct track_ctx_s track_ctx_t;   /* 不透明 */

/* 可选的分阶段计时回调：返回单调微秒时间（允许 uint32 回绕，组件只做差）。
 * 不注入或传 NULL 时所有 prof_*_us 字段为 0；调用方负责提供可靠时基。 */
typedef uint32_t (*track_clock_fn_t)(void *user);

void      track_default_cfg(track_cfg_t *cfg);

/* 搜索降采样步长 ds：frame_w >= 640 用 4（VGA），否则用 2（QVGA），
 * 使搜索分辨率恒约 160×120；帧尺寸非法（小于 32）返回 0。
 * track_ctx_size / track_init 内部共用，调用方一般不需要直接调。 */
uint8_t   track_search_ds(uint16_t frame_w, uint16_t frame_h);

/* mem 块所需字节数；帧尺寸非法（小于 32）返回 0。
 * 搜索分辨率相同（QVGA 320×240 与 VGA 640×480）时返回相同字节数。 */
size_t    track_ctx_size(uint16_t frame_w, uint16_t frame_h);

/* cfg 传 NULL 用默认配置。mem 不足返回 ESP_ERR_INVALID_SIZE，
 * 指针或帧尺寸非法返回 ESP_ERR_INVALID_ARG。 */
esp_err_t track_init(void *mem, size_t mem_size, uint16_t frame_w, uint16_t frame_h, const track_cfg_t *cfg);

/* 注入分阶段计时时钟；clock 为 NULL 表示关闭计时（计时字段归零）。 */
void      track_set_clock(track_ctx_t *ctx, track_clock_fn_t clock, void *user);

/* 可选细化 ROI 缓存：调用方提供的工作区（固件里是内部 SRAM），组件不持有
 * 所有权。buf==NULL 或 bytes==0 关闭缓存，行为与从未设置完全一致；宿主可
 * 直接用 malloc 测试。缓冲区不要求持久内容，track_init 后默认为关闭。 */
void      track_set_roi_cache(track_ctx_t *ctx, uint8_t *buf, size_t bytes);

/* 越界字段会被夹到安全范围（空值会让搜索无从下手）。 */
void      track_set_cfg(track_ctx_t *ctx, const track_cfg_t *cfg);

/* 换参考图后回到 SEARCH，滤波与计数全部清零。 */
esp_err_t track_set_ref(track_ctx_t *ctx, const track_ref_t *ref);

/* 回到 IDLE。 */
void      track_clear_ref(track_ctx_t *ctx);

/* 处理一帧。帧尺寸与 track_init 不一致、或指针为空返回 ESP_ERR_INVALID_ARG。
 * 没有参考图时直接回 IDLE 结果、不碰像素。 */
esp_err_t track_process(track_ctx_t *ctx, const uint8_t *rgb565, uint16_t w, uint16_t h,
                        uint32_t seq, uint32_t now_ms, track_result_t *out);

#ifdef __cplusplus
}
#endif

#endif /* TRACK_DETECT_H */
