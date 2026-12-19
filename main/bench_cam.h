/*
 * bench_cam：相机生命周期与发布缓冲（main 内，依赖 IDF + camera_drv）。
 *
 * 唯一的相机句柄持有者是 cam_publish_task：init/deinit/取帧都在这个任务里，
 * httpd 和流任务只发请求、读快照。发布缓冲由短锁保护，网络发送不持锁。
 *
 * 状态机见 docs/CAMERA_DESIGN.md 4.5.1：默认 on_demand，第一个流请求启动；
 * 预览 tab 不可见后保持 30 秒，切回则取消；流断开或快照消费者离开后 30 秒
 * 宽限；always 常开，off 永不启动。追踪档位（RGB565 原始帧）见 4.5.2。
 */
#ifndef BENCH_CAM_H
#define BENCH_CAM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "config_params.h"
#include "telemetry.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 追踪档强制采集分辨率（bench_cam 与 bench_track 共用同源常量）。
 * 2026-12-18 实验结论：VGA 640×480 RGB565 上游 PLL 只有约 4.9fps，比 QVGA
 * 320×240 的 7.9fps 慢约 40%、主观更卡；给 VGA RGB565 套 QVGA 同款 raw PLL
 * （VCO160/SYSCLK16/PCLK8）真机一帧不出（无 FB-OVF，grab 3 次失败进 fail）。
 * 因此暂固定回 QVGA 追踪档：tracker 自动 ds=2、预览 2×2、原始槽/编码缓冲
 * 自动缩回，无需改 tracker/NVS。后续为 VGA 找到能出帧的提帧方案时，把宏
 * 改回 CFG_CAM_RES_VGA 即切回 VGA。 */
#define TRACK_CAM_RES CFG_CAM_RES_QVGA

typedef enum {
    BENCH_CAM_STREAM_OK = 0,
    BENCH_CAM_STREAM_BUSY, /* 已有客户端 */
    BENCH_CAM_STREAM_OFF,  /* 策略为 off */
} bench_cam_stream_result_t;

typedef enum {
    BENCH_CAM_SNAP_OK = 0,
    BENCH_CAM_SNAP_WARMING, /* 相机启动中或还没出第一帧 */
    BENCH_CAM_SNAP_OFF,     /* 策略为 off */
    BENCH_CAM_SNAP_FAIL,    /* 上次初始化失败；本次已请求重试 */
    BENCH_CAM_SNAP_NO_MEM,  /* 拷贝缓冲分配失败 */
} bench_cam_snap_result_t;

typedef enum {
    BENCH_CAM_STATE_OFF = 0,
    BENCH_CAM_STATE_IDLE,
    BENCH_CAM_STATE_INIT,
    BENCH_CAM_STATE_ON,
    BENCH_CAM_STATE_FAIL,
} bench_cam_state_t;

/* 启动发布任务并应用初始策略。cfg/cfg_mutex 由 main 持有且生命周期贯穿运行期。 */
esp_err_t bench_cam_start(cfg_params_t *cfg, SemaphoreHandle_t cfg_mutex);

/* 流请求入口（httpd 上下文）：抢占唯一流名额、标记预览可见、按需触发 init。 */
bench_cam_stream_result_t bench_cam_stream_acquire(void);
/* 流结束（正常或断开）：释放名额，按需进入 30 秒宽限。 */
void bench_cam_stream_release(void);
/* 流任务每帧前查询：策略关闭、预览超时、改参数重 init、相机失败时返回 true。 */
bool bench_cam_stream_should_stop(void);

/* 流任务上报一帧的实际发送耗时；控制器据此自动降/升采集帧率。
 * 只在流活跃时有意义，流结束会自动回到用户配置上限。 */
void bench_cam_report_send_time(uint32_t send_ms);

/* 流任务注册自己的任务句柄：发布任务拷进新帧后直接通知它，发送节奏跟随
 * 传感器出帧，不再用固定毫秒节拍轮询。传 NULL 取消。 */
void bench_cam_set_frame_wait_task(TaskHandle_t task);

/* 把最新发布帧拷到调用方缓冲。没有帧或缓冲不足返回错误，不阻塞。 */
esp_err_t bench_cam_copy_latest(uint8_t *dst, size_t cap, size_t *len, uint32_t *gen);
/* 当前分辨率下 JPEG 缓冲上限，流任务按它分配发送缓冲。 */
size_t bench_cam_max_frame(void);

/* 快照入口（httpd 上下文）：相机 idle 时只触发启动并返回 WARMING，
 * 不在 httpd 里等 init。成功时 *out 由 heap_caps_malloc 分配，调用方负责
 * heap_caps_free。 */
bench_cam_snap_result_t bench_cam_snapshot(uint8_t **out, size_t *len);

/* 预览 tab 可见性（WS cam_preview）。只改运行时状态，不写 NVS。 */
void bench_cam_set_preview(bool active);
/* 最后一个 WS 客户端断开：按预览不可见处理，起 30 秒计时。 */
void bench_cam_on_ws_disconnect(void);

/* OTA 升级前调用：停流并让发布任务立即 deinit 相机，最多等 2 秒。
 * flash 写入会停 cache，相机 DMA 和 MJPEG 发送继续跑只会互相拖。 */
void bench_cam_suspend_for_ota(void);
/* 升级失败后调用：按当前策略和预览状态恢复相机。 */
void bench_cam_resume_after_ota(void);

/* sys.cam 快照，ws_push_task 每帧调用。 */
void bench_cam_get_status(telem_cam_status_t *out);

/* 流任务启动等待用：state=on 才发送 MJPEG，fail/off 直接回 503。 */
bench_cam_state_t bench_cam_state(void);

/* ---- 追踪档位（track 任务侧） ---- */

typedef struct {
    const uint8_t *data;  /* RGB565 原始帧（小端 uint16，r5g6b5）；槽内存归 bench_cam */
    uint16_t w, h;
    uint32_t seq;         /* 帧序号，与该帧后续发布的 JPEG 共用 */
} bench_cam_raw_t;

/* 追踪模式开关（track 任务调用）。true：发布任务改用 RGB565 档位取帧，
 * 原始帧拷进内部槽并唤醒等待者，自己不再发布 JPEG；false：回到现有 JPEG 档。
 * 只置标志，任意任务调用都安全；真正的 deinit + 按另一档位 init 由
 * cam_publish_task 在下一轮循环里完成。 */
void bench_cam_set_track_mode(bool enable);
bool bench_cam_track_mode(void);

/* track 任务侧：阻塞等待一帧新的 RGB565 原始帧，wait_ms 超时返回 ESP_ERR_TIMEOUT。
 * 返回的槽在 bench_cam_raw_release() 之前由调用方独占（只读检测）。
 * 相机空闲（按需待机）时像快照一样触发启动；追踪模式没开时返回
 * ESP_ERR_INVALID_STATE。单消费者：release() 不带参数，靠最近一次 acquire 记账。
 *
 * 预览编码不在这里做：发布任务填好槽之后自己画框、编码、发布。检测与编码
 * 分在两个核上并行，预览帧率不再被 track_process 的耗时拖住。 */
esp_err_t bench_cam_raw_acquire(bench_cam_raw_t *out, uint32_t wait_ms);
void bench_cam_raw_release(void);

/* track 任务侧：把最新检测结果交给发布任务，编码预览前画进原始帧。
 * valid=false 时不画（SEARCH/LOST/退出跟随）。坐标是原始帧像素。 */
void bench_cam_set_track_box(bool valid, float cx, float cy, float w, float h);

/* 最近一次追踪档预览编码耗时（微秒），供 tracker 遥测展示。 */
uint32_t bench_cam_track_encode_us(void);
/* 最近一次追踪档原始帧拷贝（换字节序）与预览预缩（build_preview）耗时
 * （微秒），供 tracker 5 秒诊断日志做窗口平均。 */
uint32_t bench_cam_track_copy_us(void);
uint32_t bench_cam_track_scale_us(void);
/* 当前是否真的处在追踪档（RGB565 已生效），流任务据此决定发送节奏。 */
bool bench_cam_track_mode_active(void);

/* 两个原始帧槽都被 track 任务占用而丢掉的帧数（诊断用）。 */
uint32_t bench_cam_raw_drops(void);

#ifdef __cplusplus
}
#endif

#endif /* BENCH_CAM_H */
