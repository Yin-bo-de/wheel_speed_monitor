/*
 * bench_track：物体跟随任务（main 内，依赖 IDF + bench_cam + tracker）。
 *
 * track_task 是唯一把相机拉进"追踪档"（RGB565 原始帧）的任务：只有配置选了
 * 物体跟随且已上传参考图时才切档，其余时间相机保持现有 JPEG 档，预览帧率不变。
 * 每帧原始帧走 tracker 的检测/跟踪链，检测框交给 bench_cam（发布任务在编码
 * 预览前画进画面），再把像素误差积分成云台目标角（track_ctl）。相机句柄仍只在
 * cam_publish_task 里碰，这里只用 bench_cam 的原始帧 API。
 *
 * 跨任务共享的只有三样，都用短临界区保护：
 *   - 状态快照（遥测渲染与采样任务的舵机仲裁读）；
 *   - 参考图交接（httpd 写、track 任务落到 track_ctx_t）；
 *   - 云台接管（采样任务写、track 任务取走）。
 * 参考图的 JPEG 缩略图只在 httpd 上下文读写，不跨任务。
 */
#ifndef BENCH_TRACK_H
#define BENCH_TRACK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "config_params.h"
#include "track_detect.h"
#include "track_ref.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 遥测渲染与舵机仲裁读的快照：track 任务写，临界区内整份拷贝。 */
typedef struct {
    bool          enabled;  /* 当前是否处于物体跟随（auto_src == CFG_AUTO_SRC_TRACK） */
    bool          has_ref;  /* 是否已上传参考图 */
    track_state_t state;    /* tracker 状态机 */
    float         cx, cy, w, h;
    float         score, ncc, hist;
    float         vx, vy;
    uint32_t      lost;     /* 连续丢失帧数 */
    uint32_t      drops;    /* 两个原始帧槽都忙而丢掉的帧数（bench_cam 计数） */
    uint32_t      proc_us;  /* track_process 单帧耗时（微秒） */
    uint32_t      enc_us;   /* fmt2jpg 软件编码单帧耗时（微秒）；分频没轮到时为 0 */
    float         fps;      /* track 任务实际处理帧率 */
    float         yaw, pitch; /* track_ctl 云台目标角（丢失时由它自己保持） */
    uint16_t      ref_w, ref_h;
    float         distinct;
    char          err[96];  /* 最近一次错误，空串表示无；留足空间：中文按 UTF-8 占 3 字节，
                             * 截断在字符中间会让 WebSocket 文本帧非法、浏览器直接断连 */
} bench_track_status_t;

/* 启动 track 任务。cfg/cfg_mutex 由 main 持有且生命周期贯穿运行期。 */
esp_err_t bench_track_start(cfg_params_t *cfg, SemaphoreHandle_t cfg_mutex);

/* 取状态快照（任意任务可调）。 */
void bench_track_get_status(bench_track_status_t *out);

/* 云台接管：跟随来源刚切到物体跟随时由采样任务调用，把 track_ctl 的积分
 * 起点接到当前舵机角度，并立刻写进状态快照——否则云台会先回中立位再积分。
 * 实际的 track_ctl_reset 由 track 任务在下一轮循环开头完成（ctl 归它所有，
 * 采样任务不直接写）；在它落地之前，状态快照不回写 track_ctl 的旧输出。 */
void bench_track_ctl_takeover(float yaw_deg, float pitch_deg);

/* ---- 参考图（httpd 上下文调用）----
 * ref 已由 track_ref_build 建好且 distinct 达标。函数把 JPEG 缩略图留在
 * PSRAM，并通知 track 任务把参考图装进 ctx（ctx 随帧尺寸创建，可能还没
 * 起来，所以是"交接"而不是同步落地）。 */
esp_err_t bench_track_ref_commit(const uint8_t *rgb565, uint16_t w, uint16_t h,
                                 const track_ref_t *ref);
/* 清除参考图与缩略图，tracker 回 IDLE。 */
void bench_track_ref_clear(void);
/* 取缩略图；没有参考图返回 false。 */
bool bench_track_ref_jpeg(const uint8_t **jpg, size_t *len);

#ifdef __cplusplus
}
#endif

#endif /* BENCH_TRACK_H */
