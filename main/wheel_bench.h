/*
 * wheel_bench.h：main 内部共享对象（配置、单位数组、锁）。
 * bench_http_server 通过 bench_server_ctx_t 引用，不直接访问 statics。
 */
#ifndef WHEEL_BENCH_H
#define WHEEL_BENCH_H

#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "config_params.h"
#include "sim_source.h"
#include "telem_frame.h"
#include "wheel_speed_collector.h"
#include "wheel_speed_render.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 每轮采集器单位：状态链（PCNT 或 sim 源统一入口） + 渲染快照 */
typedef struct {
    wheel_chan_state_t chan;   /* 差值/回绕/EMA */
    sim_source_t sim;          /* 模拟源（sim_on 时启用） */
    wheel_render_state_t disp; /* 渲染快照（ws_push 组装） */
} wheel_unit_t;

typedef struct {
    cfg_params_t *cfg;            /* 当前运行配置（用 cfg_mutex 保护） */
    SemaphoreHandle_t cfg_mutex;  /* 配置与应用互斥 */
    wheel_unit_t *units;          /* WHEEL_COUNT 个单位 */
} bench_server_ctx_t;

/* main 暴露：应用配置到采集器链（httpd 命令处理完调用一次）。
 * cfg 已按校验通过；此函数幂等，可在锁内调用。 */
esp_err_t wheel_bench_apply_config(const cfg_params_t *cfg);

/* OTA 舵机静音握手（docs/2026-11-18-OTA升级舵机信号静音方案.md）：
 * mute_set 由 httpd 任务调（OTA 开始前 true / 失败恢复 false），
 * 采样任务下一拍停波钉低后 wheel_servo_muted() 才返回 true。
 * OTA 侧必须在任何 flash 写（含日志刷盘）之前等回执。 */
void wheel_servo_mute_set(bool mute);
bool wheel_servo_muted(void);

/* ---- 二期：C3 姿态指令（httpd 任务写、采样任务读）----
 * 整帧拷贝放进临界区：角度和时间戳必须同源，分开读会出现"新角度配旧时间"
 * 的撕裂。采样任务只读拷贝，不在锁内算舵机映射。 */
void wheel_bench_set_imu(const telem_imu_view_t *imu);
bool wheel_bench_get_imu(telem_imu_view_t *out);

#ifdef __cplusplus
}
#endif

#endif /* WHEEL_BENCH_H */
