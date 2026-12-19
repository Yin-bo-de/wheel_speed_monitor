/*
 * bench_track 实现：物体跟随任务 + 参考图存储。见头文件注释。
 *
 * 任务循环（track_task，Core0/优先级 4）：
 *   1. 读配置与参考图状态 → 决定要不要让相机进追踪档；档位被别处关掉就重新置位。
 *      （追踪档的分辨率由 bench_cam 强制成 TRACK_CAM_RES，默认 VGA，退出后自动还原。）
 *   2. 取云台接管（跟随来源切到物体跟随时，track_ctl 从当前舵机角度起算）。
 *   3. 落参考图交接（ctx 随帧尺寸创建，参考图可能先于 ctx 到）。
 *   4. acquire 一帧 RGB565 → track_process → 把检测框交给 bench_cam → track_ctl_update
 *      → release。预览的画框/编码/发布都在 cam_publish_task 里做，不在本任务：
 *      检测和编码各占一个核并行，预览帧率不再被全图搜索的耗时拖住。
 *   acquire 的各种失败（待机、OTA 挂起、档位切换）都只是"这一轮没帧"，继续循环。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "img_converters.h"

#include "bench_cam.h"
#include "bench_track.h"
#include "track_ctl.h"
#include "track_detect.h"
#include "track_ref.h"
#include "wheel_config.h"

static const char *TAG = "benchtrack";

/* acquire 等待上限：够跨过相机 deinit/init 的空档，又不至于让配置变化卡太久 */
#define TRACK_ACQUIRE_WAIT_MS 200
/* 不在追踪档时的轮询节奏：只用来发现配置/参考图变化，不必更快 */
#define TRACK_IDLE_POLL_MS 100
/* 参考图缩略图固定画质：96×96 以内的图不需要跟着相机 quality 走 */
#define TRACK_REF_THUMB_QUALITY 80
/* 跟踪态门限沿用 tracker 默认的放宽比例（0.30→0.20 / 0.55→0.40）：
 * 用户只调搜索态门限时，两者仍保持同一松紧关系。 */
#define TRACK_SCORE_THR_TRACK_RATIO (0.20f / 0.30f)
#define TRACK_NCC_THR_TRACK_RATIO (0.40f / 0.55f)
#define TRACK_HIST_THR_TRACK_RATIO (0.45f / 0.60f)
/* 5 秒统计窗口：proc 是 track_process 的耗时，enc 由发布任务上报。 */
#define TRACK_STAT_WINDOW_MS 5000u

/* ---- 跨任务共享状态（全部在 s_mux 临界区内读写） ---- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static bench_track_status_t s_status;

/* 参考图交接：httpd 写 op + 载荷，track 任务取走并落到 ctx。
 * httpd 单任务，op 只会被后来的请求覆盖（最后一次操作生效）。 */
typedef enum {
    REF_OP_NONE = 0,
    REF_OP_SET,
    REF_OP_CLEAR,
} ref_op_t;

static ref_op_t s_ref_op;
static track_ref_t s_ref_new;

/* 参考图缩略图：只在 httpd 上下文读写，不跨任务。 */
static uint8_t *s_ref_jpg;
static size_t s_ref_jpg_len;

/* 云台接管：采样任务在跟随来源切到物体跟随的那一拍写入，track 任务下一轮
 * 循环开头取走并 track_ctl_reset。ctl 归 track 任务所有，采样任务不直接碰。 */
static bool s_take_pending;
static float s_take_yaw, s_take_pitch;

static cfg_params_t *s_cfg;
static SemaphoreHandle_t s_cfg_mutex;

/* ctx 内存预分配：内部 SRAM 延迟低，积分图/粗扫/验证的读写都吃这块内存，
 * 能塞进内部就塞。启动时（httpd/相机起来之前）预分配一次，ctx_rebuild
 * 直接接手所有权；放不下或尺寸不符才释放并退回常规分配路径。 */
static void *s_ctx_prealloc;
static size_t s_ctx_prealloc_size;

/* 追踪档固定 TRACK_CAM_RES（bench_cam 强制，默认 VGA 640×480），预分配按这个
 * 尺寸算。ds=4 下积分图仍是 161×121，track_ctx_size(640,480) 与 320×240 相同
 * （约 84KB），内部 SRAM 占用不变。 */
#define TRACK_CTX_PREALLOC_W 640u
#define TRACK_CTX_PREALLOC_H 480u

/* 细化 ROI 缓存：细化阶段把候选周围 luma8 拷进内部 SRAM，避开 PSRAM 稀疏读。
 * 12KiB 在跟踪态 int_largest≈19KB 之下留 ~7KB 碎片余量；申请失败只是不享受
 * 缓存，tracker 会完整回退原帧路径，不影响判定语义。设 0 即关闭该功能。
 * VGA 下 80–120px 大框超出 12KiB 估算上限（roi_prepare 自动失效），只是回退
 * 原帧路径、结果不变，不是错误。 */
#define TRACK_ROI_CACHE_BYTES 12288u
static uint8_t *s_roi_cache;
static size_t s_roi_cache_size;

static uint32_t now_ms(void)
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

/* tracker 分阶段计时用：esp_timer 单调微秒；转 uint32 的回绕不影响差值。 */
static uint32_t track_clock_us(void *user)
{
    (void)user;
    return (uint32_t)esp_timer_get_time();
}

/* track 任务每轮读一次配置；拿不到锁就沿用上一份，不为它卡住取帧。 */
typedef struct {
    uint8_t auto_src;
    float fov, kp, kd, max_rate, deadband, score_thr, ncc_thr, hist_thr;
} track_cfg_snap_t;

static void cfg_snapshot(track_cfg_snap_t *out)
{
    if (s_cfg == NULL || s_cfg_mutex == NULL) {
        return;
    }
    if (xSemaphoreTake(s_cfg_mutex, pdMS_TO_TICKS(50)) != pdTRUE) {
        return;
    }
    out->auto_src = s_cfg->auto_src;
    out->fov = s_cfg->track_fov_deg;
    out->kp = s_cfg->track_kp;
    out->kd = s_cfg->track_kd;
    out->max_rate = s_cfg->track_max_rate;
    out->deadband = s_cfg->track_deadband_px;
    out->score_thr = s_cfg->track_score_thr;
    out->ncc_thr = s_cfg->track_ncc_thr;
    out->hist_thr = s_cfg->track_hist_thr;
    xSemaphoreGive(s_cfg_mutex);
}

static void detect_cfg_build(const track_cfg_snap_t *c, track_cfg_t *out)
{
    track_default_cfg(out);
    out->score_thr = c->score_thr;
    out->score_thr_track = c->score_thr * TRACK_SCORE_THR_TRACK_RATIO;
    out->ncc_thr = c->ncc_thr;
    out->ncc_thr_track = c->ncc_thr * TRACK_NCC_THR_TRACK_RATIO;
    out->hist_thr = c->hist_thr;
    out->hist_thr_track = c->hist_thr * TRACK_HIST_THR_TRACK_RATIO;
}

static void ctl_cfg_build(const track_cfg_snap_t *c, track_ctl_cfg_t *out)
{
    track_ctl_default_cfg(out);
    out->fov_h_deg = c->fov;
    out->kp = c->kp;
    out->kd = c->kd;
    out->max_rate_dps = c->max_rate;
    out->deadband_px = c->deadband;
    /* 限幅必须跟执行器量程一致：舵机按 ±WHEEL_SERVO_AUTO_MAX_DEG 饱和，
     * 目标角再大也到不了，只会让云台长时间顶在限位上。track_ctl 的目标角
     * 本身就是积分器状态、每拍都被夹在这个范围内，所以不存在"藏在限幅
     * 后面的积分"需要额外泄放。 */
    out->max_angle_deg = WHEEL_SERVO_AUTO_MAX_DEG;
}

/* ---- 状态快照 ---- */

static void status_set_enabled(bool enabled)
{
    portENTER_CRITICAL(&s_mux);
    s_status.enabled = enabled;
    portEXIT_CRITICAL(&s_mux);
}

static void status_set_err(const char *msg)
{
    portENTER_CRITICAL(&s_mux);
    snprintf(s_status.err, sizeof(s_status.err), "%s", msg != NULL ? msg : "");
    /* snprintf 按字节截断，落在多字节字符中间就是非法 UTF-8。tracker 块的 err
     * 字段进的是 WebSocket 文本帧，浏览器遇到非法 UTF-8 会直接掐断连接（表现
     * 为控制台反复断开重连），所以回退到最后一个完整字符的边界。 */
    size_t n = strlen(s_status.err);
    size_t lead = n;
    while (lead > 0 && ((unsigned char)s_status.err[lead - 1] & 0xC0u) == 0x80u) {
        lead--; /* 跳过续字节，停在最后一个字符的首字节上 */
    }
    if (lead == 0) {
        s_status.err[0] = '\0'; /* 全是续字节：整体不合法，宁可留空 */
    } else {
        unsigned char c = (unsigned char)s_status.err[lead - 1];
        size_t need = (c & 0xE0u) == 0xC0u ? 2u : (c & 0xF0u) == 0xE0u ? 3u :
                      (c & 0xF8u) == 0xF0u ? 4u : 1u;
        if (n - (lead - 1) < need) {
            s_status.err[lead - 1] = '\0'; /* 尾部字符不完整，砍掉 */
        }
    }
    portEXIT_CRITICAL(&s_mux);
}

static void status_set_frame(const track_result_t *res, const track_ctl_out_t *out, float fps,
                             uint32_t drops, uint32_t proc_us, uint32_t enc_us)
{
    portENTER_CRITICAL(&s_mux);
    s_status.state = res->state;
    s_status.cx = res->cx;
    s_status.cy = res->cy;
    s_status.w = res->w;
    s_status.h = res->h;
    s_status.score = res->score;
    s_status.ncc = res->ncc;
    s_status.hist = res->hist;
    s_status.vx = res->vx;
    s_status.vy = res->vy;
    s_status.lost = res->lost_frames;
    s_status.fps = fps;
    s_status.drops = drops;
    s_status.proc_us = proc_us;
    s_status.enc_us = enc_us;
    /* 接管还没落到 ctl 上时，这一帧的输出还是旧积分起点，别把采样任务刚写进
     * 快照的接管角覆盖掉（否则云台会闪回中立位一拍）。 */
    if (!s_take_pending) {
        s_status.yaw = out->yaw_deg;
        s_status.pitch = out->pitch_deg;
    }
    portEXIT_CRITICAL(&s_mux);
}

void bench_track_get_status(bench_track_status_t *out)
{
    if (out == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_mux);
    *out = s_status;
    portEXIT_CRITICAL(&s_mux);
}

void bench_track_ctl_takeover(float yaw_deg, float pitch_deg)
{
    portENTER_CRITICAL(&s_mux);
    s_take_yaw = yaw_deg;
    s_take_pitch = pitch_deg;
    s_take_pending = true;
    /* 立刻可见：采样任务下一拍读到的就是接管角，不必等 track 任务出帧。 */
    s_status.yaw = yaw_deg;
    s_status.pitch = pitch_deg;
    portEXIT_CRITICAL(&s_mux);
}

/* ---- 参考图交接 ---- */

static ref_op_t ref_take(track_ref_t *ref, bool *has)
{
    ref_op_t op;
    portENTER_CRITICAL(&s_mux);
    op = s_ref_op;
    if (op == REF_OP_SET) {
        *ref = s_ref_new;
        *has = true;
    } else if (op == REF_OP_CLEAR) {
        *has = false;
    }
    s_ref_op = REF_OP_NONE;
    portEXIT_CRITICAL(&s_mux);
    return op;
}

/* RGB565 小端 → RGB888（B,G,R 顺序：fmt2jpg 的 RGB888 分支会把输入反成
 * 编码器要的 R,G,B）。绕开全局 jpgSetRgb565BE：相机在 JPEG 档时它是 true
 * （编码器按大端解释 RGB565），参考图却是小端，直接喂会红蓝互换；而这个
 * 开关归相机管线管，track 侧不去动它。 */
static uint8_t *rgb888_from_rgb565_le(const uint8_t *src, uint16_t w, uint16_t h)
{
    size_t px = (size_t)w * (size_t)h;
    uint8_t *dst = heap_caps_malloc(px * 3u, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (dst == NULL) {
        return NULL;
    }
    for (size_t i = 0; i < px; i++) {
        uint16_t v = (uint16_t)((uint16_t)src[2u * i] | ((uint16_t)src[2u * i + 1u] << 8));
        uint32_t r5 = (v >> 11) & 0x1Fu;
        uint32_t g6 = (v >> 5) & 0x3Fu;
        uint32_t b5 = v & 0x1Fu;
        dst[3u * i] = (uint8_t)((b5 << 3) | (b5 >> 2));
        dst[3u * i + 1u] = (uint8_t)((g6 << 2) | (g6 >> 4));
        dst[3u * i + 2u] = (uint8_t)((r5 << 3) | (r5 >> 2));
    }
    return dst;
}

/* 编码缩略图并拷进 PSRAM（fmt2jpg 的输出在内部堆，参考图常驻不该占它）。 */
static uint8_t *ref_thumb_encode(const uint8_t *rgb565, uint16_t w, uint16_t h, size_t *out_len)
{
    uint8_t *rgb888 = rgb888_from_rgb565_le(rgb565, w, h);
    if (rgb888 == NULL) {
        return NULL;
    }
    uint8_t *jpg = NULL;
    size_t jpg_len = 0;
    bool ok = fmt2jpg(rgb888, (size_t)w * (size_t)h * 3u, w, h, PIXFORMAT_RGB888,
                      TRACK_REF_THUMB_QUALITY, &jpg, &jpg_len);
    heap_caps_free(rgb888);
    if (!ok || jpg == NULL || jpg_len == 0) {
        free(jpg);
        return NULL;
    }
    uint8_t *copy = heap_caps_malloc(jpg_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (copy != NULL) {
        memcpy(copy, jpg, jpg_len);
        *out_len = jpg_len;
    }
    free(jpg);
    return copy;
}

esp_err_t bench_track_ref_commit(const uint8_t *rgb565, uint16_t w, uint16_t h,
                                 const track_ref_t *ref)
{
    if (rgb565 == NULL || ref == NULL || w == 0 || h == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    size_t jpg_len = 0;
    uint8_t *jpg = ref_thumb_encode(rgb565, w, h, &jpg_len);
    if (jpg == NULL) {
        ESP_LOGE(TAG, "参考图缩略图编码失败");
        return ESP_FAIL;
    }

    /* 旧的先回收：只在 httpd 上下文读写，此刻没有别的请求在用。 */
    if (s_ref_jpg != NULL) {
        heap_caps_free(s_ref_jpg);
    }
    s_ref_jpg = jpg;
    s_ref_jpg_len = jpg_len;

    portENTER_CRITICAL(&s_mux);
    s_ref_new = *ref;
    s_ref_op = REF_OP_SET;
    /* 状态快照立刻反映"已上传"，不等 track 任务下一轮 */
    s_status.has_ref = true;
    s_status.ref_w = w;
    s_status.ref_h = h;
    s_status.distinct = ref->distinct;
    s_status.state = TRACK_STATE_SEARCH; /* track_set_ref 落地的状态 */
    s_status.err[0] = '\0';
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "参考图 %ux%u distinct=%.2f thumb=%u B", (unsigned)w, (unsigned)h,
             (double)ref->distinct, (unsigned)jpg_len);
    return ESP_OK;
}

void bench_track_ref_clear(void)
{
    if (s_ref_jpg != NULL) {
        heap_caps_free(s_ref_jpg);
        s_ref_jpg = NULL;
    }
    s_ref_jpg_len = 0;

    portENTER_CRITICAL(&s_mux);
    s_ref_op = REF_OP_CLEAR;
    s_status.has_ref = false;
    s_status.ref_w = 0;
    s_status.ref_h = 0;
    s_status.distinct = 0.0f;
    s_status.state = TRACK_STATE_IDLE;
    s_status.err[0] = '\0';
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "参考图已清除");
}

bool bench_track_ref_jpeg(const uint8_t **jpg, size_t *len)
{
    if (jpg == NULL || len == NULL || s_ref_jpg == NULL || s_ref_jpg_len == 0) {
        return false;
    }
    *jpg = s_ref_jpg;
    *len = s_ref_jpg_len;
    return true;
}

/* ---- ctx ---- */

/* 帧尺寸变了就按新尺寸重开 ctx（640×480 约 84KB：ds=4 积分图仍 160×120，与
 * 320×240 同大小），旧块先放掉再分配，避免两代 ctx 同时占着。优先吃启动时
 * 预分配的内部 SRAM 块，其次现试内部堆，都不行才回退 PSRAM。 */
static bool ctx_rebuild(void **mem, track_ctx_t **ctx, uint16_t w, uint16_t h,
                        const track_cfg_t *cfg)
{
    size_t need = track_ctx_size(w, h);
    if (need == 0) {
        return false;
    }
    if (*mem != NULL) {
        heap_caps_free(*mem);
        *mem = NULL;
        *ctx = NULL;
    }
    void *m = NULL;
    bool internal = false;
    if (s_ctx_prealloc != NULL && need <= s_ctx_prealloc_size) {
        /* 预分配块够用：所有权转给 ctx，释放统一走 heap_caps_free */
        m = s_ctx_prealloc;
        s_ctx_prealloc = NULL;
        s_ctx_prealloc_size = 0;
        internal = true;
    } else {
        if (s_ctx_prealloc != NULL) {
            /* 实际帧尺寸超出预分配（不应发生，追踪档固定 TRACK_CAM_RES）：块用不上，还回内部堆 */
            heap_caps_free(s_ctx_prealloc);
            s_ctx_prealloc = NULL;
            s_ctx_prealloc_size = 0;
        }
        m = heap_caps_malloc(need, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (m != NULL) {
            internal = true;
        } else {
            m = heap_caps_malloc(need, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        }
    }
    if (m == NULL) {
        ESP_LOGE(TAG, "track ctx 分配失败 (%u B)", (unsigned)need);
        return false;
    }
    if (track_init(m, need, w, h, cfg) != ESP_OK) {
        heap_caps_free(m);
        ESP_LOGE(TAG, "track_init %ux%u 失败", (unsigned)w, (unsigned)h);
        return false;
    }
    *mem = m;
    *ctx = (track_ctx_t *)m;
    track_set_clock(*ctx, track_clock_us, NULL);
    /* 每次新建 ctx 都要重新挂上 ROI 缓存（ctx 内存已重塑）；缓存本身不随
     * ctx 重建释放，s_roi_cache=NULL 时语义等同关闭。 */
    track_set_roi_cache(*ctx, s_roi_cache, s_roi_cache_size);
    if (internal) {
        ESP_LOGI(TAG, "track ctx %ux%u (%u B INTERNAL)", (unsigned)w, (unsigned)h,
                 (unsigned)need);
    } else {
        ESP_LOGI(TAG, "track ctx %ux%u (%u B PSRAM, internal alloc failed)", (unsigned)w,
                 (unsigned)h, (unsigned)need);
    }
    return true;
}

/* ---- 任务 ---- */

static void track_task(void *arg)
{
    (void)arg;

    void *ctx_mem = NULL;
    track_ctx_t *ctx = NULL;
    uint16_t ctx_w = 0, ctx_h = 0;
    track_ref_t ref;
    bool ref_valid = false;
    memset(&ref, 0, sizeof(ref));

    track_ctl_t ctl;
    track_ctl_reset(&ctl, 0.0f, 0.0f);

    track_cfg_snap_t cs;
    memset(&cs, 0, sizeof(cs));
    cs.auto_src = CFG_AUTO_SRC_IMU;

    uint32_t fps_frames = 0;
    uint32_t fps_t0 = now_ms();
    float fps = 0.0f;
    /* 5 秒统计窗口：proc 耗时和循环帧率是判断"卡在哪"的直接证据。 */
    uint32_t stat_t0 = fps_t0;
    uint32_t stat_frames = 0;
    uint32_t stat_proc_sum = 0;
    uint32_t stat_proc_max = 0;
    /* 窗口内分阶段耗时累计（微秒）与堆余量累计（字节），5 秒日志取平均。 */
    uint64_t stat_integ_sum = 0;
    uint64_t stat_coarse_sum = 0;
    uint64_t stat_verify_sum = 0;
    uint64_t stat_refine_sum = 0;
    uint64_t stat_refine_calls_sum = 0;
    uint64_t stat_roi_sum = 0;
    uint64_t stat_int_free_sum = 0;
    uint64_t stat_int_largest_sum = 0;
    uint64_t stat_psram_free_sum = 0;
    uint64_t stat_psram_largest_sum = 0;
    uint64_t stat_copy_sum = 0;
    uint64_t stat_scale_sum = 0;
    /* 状态切换单独打一行：锁上/丢失的瞬间带着分数，调门限和查丢失原因
     * 都靠它（5 秒日志只看得到窗口末尾的瞬时值）。 */
    track_state_t prev_state = TRACK_STATE_IDLE;

    for (;;) {
        cfg_snapshot(&cs);
        status_set_enabled(cs.auto_src == CFG_AUTO_SRC_TRACK);

        /* 云台接管：跟随来源刚切到物体跟随时，积分起点取采样任务给的当前舵机角 */
        bool take;
        float take_yaw, take_pitch;
        portENTER_CRITICAL(&s_mux);
        take = s_take_pending;
        take_yaw = s_take_yaw;
        take_pitch = s_take_pitch;
        s_take_pending = false;
        portEXIT_CRITICAL(&s_mux);
        if (take) {
            track_ctl_reset(&ctl, take_yaw, take_pitch);
        }

        /* 参考图交接：ctx 还没起来（没出过帧）就等下一轮，不丢这次上传 */
        ref_op_t op = ref_take(&ref, &ref_valid);
        if (op != REF_OP_NONE && ctx != NULL) {
            if (ref_valid) {
                if (track_set_ref(ctx, &ref) != ESP_OK) {
                    status_set_err("参考图被 tracker 拒绝");
                }
            } else {
                track_clear_ref(ctx);
            }
        }

        bool has_ref;
        portENTER_CRITICAL(&s_mux);
        has_ref = s_status.has_ref;
        portEXIT_CRITICAL(&s_mux);

        /* 只有"选了物体跟随 + 已上传参考图"才把相机拉进追踪档；其余时间保持
         * JPEG 档，预览帧率不受影响。档位被别处关掉时这里重新置位。
         * 追踪档的分辨率由 bench_cam 强制成 TRACK_CAM_RES（默认 VGA，配置不改，
         * 退出追踪自动还原），这里不用再判断相机分辨率。 */
        bool want = (cs.auto_src == CFG_AUTO_SRC_TRACK) && has_ref;
        if (want != bench_cam_track_mode()) {
            bench_cam_set_track_mode(want);
        }
        if (!want) {
            /* 退出跟随时把发布任务手里的框一起清掉，避免最后一帧的框一直
             * 留在预览上。 */
            bench_cam_set_track_box(false, 0.0f, 0.0f, 0.0f, 0.0f);
            prev_state = TRACK_STATE_IDLE;
            fps = 0.0f;
            fps_frames = 0;
            fps_t0 = now_ms();
            stat_t0 = fps_t0;
            stat_frames = 0;
            stat_proc_sum = 0;
            stat_proc_max = 0;
            stat_integ_sum = 0;
            stat_coarse_sum = 0;
            stat_verify_sum = 0;
            stat_refine_sum = 0;
            stat_refine_calls_sum = 0;
            stat_roi_sum = 0;
            stat_int_free_sum = 0;
            stat_int_largest_sum = 0;
            stat_psram_free_sum = 0;
            stat_psram_largest_sum = 0;
            stat_copy_sum = 0;
            stat_scale_sum = 0;
            vTaskDelay(pdMS_TO_TICKS(TRACK_IDLE_POLL_MS));
            continue;
        }

        bench_cam_raw_t raw;
        esp_err_t e = bench_cam_raw_acquire(&raw, TRACK_ACQUIRE_WAIT_MS);
        if (e != ESP_OK) {
            /* TIMEOUT：相机待机 / OTA 挂起 / 档位切换中；INVALID_STATE：档位被关。
             * 都不是故障，下一轮重新评估并重新置位。非超时错误才顺手让一拍，
             * 免得相机迟迟起不来时空转。 */
            if (e != ESP_ERR_TIMEOUT && e != ESP_ERR_INVALID_STATE) {
                status_set_err("取原始帧失败");
                vTaskDelay(pdMS_TO_TICKS(TRACK_IDLE_POLL_MS));
            }
            continue;
        }

        track_cfg_t dcfg;
        detect_cfg_build(&cs, &dcfg);
        if (ctx == NULL || raw.w != ctx_w || raw.h != ctx_h) {
            if (!ctx_rebuild(&ctx_mem, &ctx, raw.w, raw.h, &dcfg)) {
                status_set_err("跟踪内存分配失败");
                bench_cam_raw_release();
                vTaskDelay(pdMS_TO_TICKS(TRACK_IDLE_POLL_MS));
                continue;
            }
            ctx_w = raw.w;
            ctx_h = raw.h;
            /* 新 ctx 从 IDLE 起步，参考图要重新装回去 */
            if (ref_valid && track_set_ref(ctx, &ref) != ESP_OK) {
                status_set_err("参考图被 tracker 拒绝");
            }
        } else {
            track_set_cfg(ctx, &dcfg);
        }

        uint32_t now = now_ms();
        track_result_t res;
        memset(&res, 0, sizeof(res));
        int64_t t_proc = esp_timer_get_time();
        if (track_process(ctx, raw.data, raw.w, raw.h, raw.seq, now, &res) != ESP_OK) {
            status_set_err("跟踪处理失败");
        } else {
            status_set_err("");
        }
        uint32_t proc_us = (uint32_t)(esp_timer_get_time() - t_proc);

        /* 锁上/丢失的瞬间带分数打一行。没命中时 tracker 报的是「离门限最近」
         * 的候选，三项里缺口最大的那项决定它差多远——照着调门限不是盲调。 */
        if (res.state != prev_state) {
            ESP_LOGI(TAG,
                     "state %d -> %d: score=%.2f ncc=%.2f hist=%.2f box=%.0fx%.0f lost=%lu",
                     (int)prev_state, (int)res.state, (double)res.score, (double)res.ncc,
                     (double)res.hist, (double)res.w, (double)res.h,
                     (unsigned long)res.lost_frames);
            prev_state = res.state;
        }

        /* 检测框交给发布任务：预览编码在 cam_publish_task 里做，和这边的检测
         * 并行。本任务只读槽、不画框，检测拿到的永远是原始像素。 */
        bool box = res.valid && res.w > 0.0f && res.h > 0.0f;
        bench_cam_set_track_box(box, res.cx, res.cy, res.w, res.h);

        track_ctl_cfg_t ccfg;
        ctl_cfg_build(&cs, &ccfg);
        track_ctl_out_t out;
        track_ctl_update(&ctl, &ccfg, &res, raw.w, raw.h, now, &out);

        bench_cam_raw_release();

        fps_frames++;
        uint32_t t = now_ms();
        if (t - fps_t0 >= 1000u) {
            fps = (float)fps_frames * 1000.0f / (float)(t - fps_t0);
            fps_frames = 0;
            fps_t0 = t;
        }

        /* 5 秒日志拆三行：串口单行太长会被截断（真机上 psram_free、int_largest
         * 的后半截就丢过）。第一行是检测循环主状态：loop 是检测循环帧率，proc
         * 是 track_process 单帧耗时，enc 是发布任务最近一次预览编码耗时，
         * drops 是槽忙丢掉的采集帧。第二行是分阶段耗时与堆余量窗口平均，用来
         * 判断 PSRAM 访问是否真是耗时大头，以及内部 SRAM 还有多少余量可给工作
         * 缓冲；refine_n 是每帧 refine_local 平均调用次数，roi_n 是每帧
         * cand_ncc_fast 命中 ROI 缓存的平均次数（验证缓存覆盖热点）。第三行
         * 是发布任务（Core1）的原始帧拷贝/预览预缩窗口平均耗时与 PSRAM 最大
         * 连续块窗口平均（VGA 大缓冲分配是否吃得下靠它看）。 */
        stat_frames++;
        stat_proc_sum += proc_us;
        if (proc_us > stat_proc_max) {
            stat_proc_max = proc_us;
        }
        stat_integ_sum += res.prof_integ_us;
        stat_coarse_sum += res.prof_coarse_us;
        stat_verify_sum += res.prof_verify_us;
        stat_refine_sum += res.prof_refine_us;
        stat_refine_calls_sum += res.prof_refine_calls;
        stat_roi_sum += res.prof_roi_calls;
        stat_int_free_sum += heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
        stat_int_largest_sum += heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
        stat_psram_free_sum += heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
        stat_psram_largest_sum += heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
        stat_copy_sum += bench_cam_track_copy_us();
        stat_scale_sum += bench_cam_track_scale_us();
        if (t - stat_t0 >= TRACK_STAT_WINDOW_MS) {
            uint32_t drops = bench_cam_raw_drops();
            const double inv_frames = 1.0 / (double)stat_frames;
            ESP_LOGI(TAG,
                     "track 5s: loop=%.1ffps proc avg=%.1fms max=%.1fms enc=%.1fms "
                     "state=%d score/ncc/hist=%.2f/%.2f/%.2f box=%.0fx%.0f drops=%lu",
                     (float)stat_frames * 1000.0f / (float)(t - stat_t0),
                     (double)stat_proc_sum / (double)stat_frames / 1000.0,
                     (double)stat_proc_max / 1000.0,
                     (double)bench_cam_track_encode_us() / 1000.0,
                     (int)res.state, (double)res.score, (double)res.ncc, (double)res.hist,
                     (double)res.w, (double)res.h, (unsigned long)drops);
            ESP_LOGI(TAG,
                     "track 5s mem: integ=%.1fms coarse=%.1fms verify=%.1fms refine=%.1fms "
                     "refine_n=%.1f roi_n=%.1f int_free=%u int_largest=%u psram_free=%u",
                     (double)stat_integ_sum * inv_frames / 1000.0,
                     (double)stat_coarse_sum * inv_frames / 1000.0,
                     (double)stat_verify_sum * inv_frames / 1000.0,
                     (double)stat_refine_sum * inv_frames / 1000.0,
                     (double)stat_refine_calls_sum * inv_frames,
                     (double)stat_roi_sum * inv_frames,
                     (unsigned)(stat_int_free_sum / (uint64_t)stat_frames),
                     (unsigned)(stat_int_largest_sum / (uint64_t)stat_frames),
                     (unsigned)(stat_psram_free_sum / (uint64_t)stat_frames));
            ESP_LOGI(TAG, "track 5s cam: copy=%.1fms scale=%.1fms psram_largest=%u",
                     (double)stat_copy_sum * inv_frames / 1000.0,
                     (double)stat_scale_sum * inv_frames / 1000.0,
                     (unsigned)(stat_psram_largest_sum / (uint64_t)stat_frames));
            stat_t0 = t;
            stat_frames = 0;
            stat_proc_sum = 0;
            stat_proc_max = 0;
            stat_integ_sum = 0;
            stat_coarse_sum = 0;
            stat_verify_sum = 0;
            stat_refine_sum = 0;
            stat_refine_calls_sum = 0;
            stat_roi_sum = 0;
            stat_int_free_sum = 0;
            stat_int_largest_sum = 0;
            stat_psram_free_sum = 0;
            stat_psram_largest_sum = 0;
            stat_copy_sum = 0;
            stat_scale_sum = 0;
        }

        /* 丢帧计数由 bench_cam 持有，这里只读出来随状态一起出去（渲染侧不直接
         * 碰相机模块；追踪档丢帧时页面和遥测都能看到）。 */
        status_set_frame(&res, &out, fps, bench_cam_raw_drops(), proc_us,
                         bench_cam_track_encode_us());
    }
}

esp_err_t bench_track_start(cfg_params_t *cfg, SemaphoreHandle_t cfg_mutex)
{
    if (cfg == NULL || cfg_mutex == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_cfg = cfg;
    s_cfg_mutex = cfg_mutex;
    /* 此时 WiFi 刚起、httpd 还没起，内部 SRAM 相对宽裕：预分配 ctx 块争取放进内部。
     * 失败或不支持该尺寸都不算错误，ctx_rebuild 会退回常规分配路径。 */
    size_t prealloc_need =
        track_ctx_size((uint16_t)TRACK_CTX_PREALLOC_W, (uint16_t)TRACK_CTX_PREALLOC_H);
    if (prealloc_need > 0) {
        s_ctx_prealloc = heap_caps_malloc(prealloc_need, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_ctx_prealloc != NULL) {
            s_ctx_prealloc_size = prealloc_need;
        }
    }
    ESP_LOGI(TAG, "track ctx prealloc %ux%u (%u B) %s int_free=%u int_largest=%u",
             TRACK_CTX_PREALLOC_W, TRACK_CTX_PREALLOC_H, (unsigned)prealloc_need,
             s_ctx_prealloc != NULL ? "ok" : (prealloc_need > 0 ? "failed" : "skipped"),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    /* 紧跟 ctx 预分配申请 ROI 缓存：此时 WiFi 刚起、httpd 未起，内部堆余量
     * 最大。失败不算错误（tracker 回退原帧读取）。日志单独一行，避免和上面
     * 的预分配行挤在一起超过串口单行 ~200 字符被截断。 */
    if (TRACK_ROI_CACHE_BYTES > 0u) {
        s_roi_cache = heap_caps_malloc(TRACK_ROI_CACHE_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (s_roi_cache != NULL) {
            s_roi_cache_size = TRACK_ROI_CACHE_BYTES;
        }
    }
    ESP_LOGI(TAG, "track roi cache %u B %s int_free=%u int_largest=%u",
             (unsigned)TRACK_ROI_CACHE_BYTES, s_roi_cache != NULL ? "ok" : "failed",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    /* 栈 8192：track_process / track_ref_build 的大数组在栈上（fmt2jpg 走堆） */
    BaseType_t ok = xTaskCreatePinnedToCore(track_task, "track", WHEEL_TRACK_STACK, NULL,
                                            WHEEL_TRACK_PRIO, NULL, WHEEL_TRACK_CORE);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
