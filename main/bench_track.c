/*
 * bench_track 实现：物体跟随任务 + 参考图存储。见头文件注释。
 *
 * 任务循环（track_task，Core0/优先级 4）：
 *   1. 读配置与参考图状态 → 决定要不要让相机进追踪档；档位被别处关掉就重新置位。
 *      （追踪档的分辨率由 bench_cam 强制成 QVGA，退出后自动还原。）
 *   2. 取云台接管（跟随来源切到物体跟随时，track_ctl 从当前舵机角度起算）。
 *   3. 落参考图交接（ctx 随帧尺寸创建，参考图可能先于 ctx 到）。
 *   4. acquire 一帧 RGB565 → track_process → 每 track_stream_div 帧画框并编码发布
 *      → track_ctl_update → release。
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
/* 预览绿框线宽（像素） */
#define TRACK_BOX_LINE_PX 2
/* 参考图缩略图固定画质：96×96 以内的图不需要跟着相机 quality 走 */
#define TRACK_REF_THUMB_QUALITY 80
/* 跟踪态门限沿用 tracker 默认的放宽比例（0.30→0.20 / 0.55→0.40）：
 * 用户只调搜索态门限时，两者仍保持同一松紧关系。 */
#define TRACK_SCORE_THR_TRACK_RATIO (0.20f / 0.30f)
#define TRACK_NCC_THR_TRACK_RATIO (0.40f / 0.55f)
#define TRACK_HIST_THR_TRACK_RATIO (0.45f / 0.60f)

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

static uint32_t now_ms(void)
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

/* track 任务每轮读一次配置；拿不到锁就沿用上一份，不为它卡住取帧。 */
typedef struct {
    uint8_t auto_src;
    uint8_t stream_div;
    uint32_t cam_quality;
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
    out->stream_div = s_cfg->track_stream_div;
    out->cam_quality = s_cfg->cam_quality;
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

/* 相机 quality 4..63（值小画质高）→ jpge 1..100（值大画质高）。与 bench_cam 的
 * soft_jpg_quality 同一换算，但封顶 85：软件编码的预览帧没必要近无损，q=6 换算
 * 出来是 97，实测 320×240 要 40KB、编码耗时也高，既拖慢发送又白占带宽。 */
#define TRACK_JPG_QUALITY_MAX 85

static uint8_t jpg_quality(uint32_t user_q)
{
    if (user_q < CFG_CAM_QUALITY_MIN) {
        user_q = CFG_CAM_QUALITY_MIN;
    }
    if (user_q > CFG_CAM_QUALITY_MAX) {
        user_q = CFG_CAM_QUALITY_MAX;
    }
    uint32_t q = 100u - ((user_q - CFG_CAM_QUALITY_MIN) * 99u) /
                          (CFG_CAM_QUALITY_MAX - CFG_CAM_QUALITY_MIN);
    if (q > TRACK_JPG_QUALITY_MAX) {
        q = TRACK_JPG_QUALITY_MAX;
    }
    return (uint8_t)q;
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

/* ---- 画框 ---- */

static inline void put_green(uint8_t *p)
{
    /* RGB565 小端 0x07E0：低字节在前 */
    p[0] = 0xE0;
    p[1] = 0x07;
}

/* 在原始帧上原地画绿框（线宽 2px），按 res 的中心与尺寸，四边夹到画面内。 */
static void draw_box(uint8_t *rgb565, uint16_t fw, uint16_t fh, const track_result_t *res)
{
    int x0 = (int)(res->cx - res->w * 0.5f);
    int y0 = (int)(res->cy - res->h * 0.5f);
    int x1 = x0 + (int)res->w;
    int y1 = y0 + (int)res->h;
    if (x0 < 0) {
        x0 = 0;
    }
    if (y0 < 0) {
        y0 = 0;
    }
    if (x1 > (int)fw - 1) {
        x1 = (int)fw - 1;
    }
    if (y1 > (int)fh - 1) {
        y1 = (int)fh - 1;
    }
    if (x1 <= x0 || y1 <= y0) {
        return;
    }

    const size_t stride = (size_t)fw * 2u;
    for (int t = 0; t < TRACK_BOX_LINE_PX; t++) {
        int top = y0 + t;
        int bottom = y1 - t;
        int left = x0 + t;
        int right = x1 - t;
        if (top > bottom || left > right) {
            break;
        }
        for (int x = left; x <= right; x++) {
            put_green(rgb565 + (size_t)top * stride + (size_t)x * 2u);
            put_green(rgb565 + (size_t)bottom * stride + (size_t)x * 2u);
        }
        for (int y = top + 1; y < bottom; y++) {
            put_green(rgb565 + (size_t)y * stride + (size_t)left * 2u);
            put_green(rgb565 + (size_t)y * stride + (size_t)right * 2u);
        }
    }
}

/* ---- ctx ---- */

/* 帧尺寸变了就按新尺寸重开 ctx：内存放 PSRAM（320×240 约 84KB），
 * 旧块先放掉再分配，避免两代 ctx 同时占着。 */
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
    void *m = heap_caps_malloc(need, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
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
    ESP_LOGI(TAG, "track ctx %ux%u (%u B PSRAM)", (unsigned)w, (unsigned)h, (unsigned)need);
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
    cs.stream_div = 1; /* 配置还没读到时的兜底：不丢帧 */
    cs.cam_quality = 12;

    uint32_t div_n = 0;
    uint32_t fps_frames = 0;
    uint32_t fps_t0 = now_ms();
    float fps = 0.0f;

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
         * 追踪档的分辨率由 bench_cam 强制成 QVGA（配置不改，退出追踪自动还原），
         * 这里不用再判断相机分辨率。 */
        bool want = (cs.auto_src == CFG_AUTO_SRC_TRACK) && has_ref;
        if (want != bench_cam_track_mode()) {
            bench_cam_set_track_mode(want);
        }
        if (!want) {
            fps = 0.0f;
            fps_frames = 0;
            fps_t0 = now_ms();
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

        /* 每 div 帧才编码一次带框预览：编码比检测贵，分频由配置给。
         * 槽在 release 前由本任务独占，可以原地画框再编码。 */
        uint32_t enc_us = 0;
        uint32_t div = cs.stream_div != 0 ? cs.stream_div : 1;
        if ((div_n++ % div) == 0) {
            uint8_t *px = (uint8_t *)raw.data;
            if (res.valid && res.w > 0.0f && res.h > 0.0f) {
                draw_box(px, raw.w, raw.h, &res);
            }
            uint8_t *jpg = NULL;
            size_t jpg_len = 0;
            int64_t t_enc = esp_timer_get_time();
            bool ok = fmt2jpg(px, (size_t)raw.w * (size_t)raw.h * 2u, raw.w, raw.h,
                              PIXFORMAT_RGB565, jpg_quality(cs.cam_quality), &jpg, &jpg_len);
            enc_us = (uint32_t)(esp_timer_get_time() - t_enc);
            if (ok && jpg != NULL && jpg_len > 0) {
                (void)bench_cam_publish_jpeg(jpg, jpg_len, raw.w, raw.h, raw.seq);
                free(jpg);
            } else {
                status_set_err("预览编码失败");
            }
        }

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
        /* 丢帧计数由 bench_cam 持有，这里只读出来随状态一起出去（渲染侧不直接
         * 碰相机模块；追踪档丢帧时页面和遥测都能看到）。 */
        status_set_frame(&res, &out, fps, bench_cam_raw_drops(), proc_us, enc_us);
    }
}

esp_err_t bench_track_start(cfg_params_t *cfg, SemaphoreHandle_t cfg_mutex)
{
    if (cfg == NULL || cfg_mutex == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_cfg = cfg;
    s_cfg_mutex = cfg_mutex;
    /* 栈 8192：track_process / track_ref_build 的大数组在栈上（fmt2jpg 走堆） */
    BaseType_t ok = xTaskCreatePinnedToCore(track_task, "track", WHEEL_TRACK_STACK, NULL,
                                            WHEEL_TRACK_PRIO, NULL, WHEEL_TRACK_CORE);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
