/*
 * track_ctl：像素误差 → 云台目标角（纯 C，无 IDF 依赖，宿主机可测）。
 *
 * 只做数学：把跟踪框中心相对画面中心的偏移按针孔模型换成角度误差，
 * 积分成云台目标角。目标角是"相对车体"的绝对角，应用层直接喂舵机。
 * 符号约定：物体在画面右侧 → yaw 误差为正 → 云台右转；物体在画面下方
 * （y 向下）→ pitch 误差为正 → 云台下俯。
 */
#ifndef TRACK_CTL_H
#define TRACK_CTL_H

#include <stdbool.h>
#include <stdint.h>

#include "track_detect.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float    fov_h_deg;     /* 水平视场角（度），像素→角度用 */
    float    kp;            /* 位置误差增益 1/s */
    float    kd;            /* 误差变化率增益 */
    float    max_rate_dps;  /* 目标角最大变化速率 度/秒 */
    float    deadband_px;   /* 像素死区（320 宽画面基准，内部按 frame_w/320 换算） */
    float    max_angle_deg; /* 目标角限幅 ± */
    uint32_t hold_ms;       /* 保留字段：丢失保持时长 */
} track_ctl_cfg_t;

typedef struct {
    float yaw_deg;    /* 云台目标偏航角（相对车体，右转为正） */
    float pitch_deg;  /* 云台目标俯仰角（下视为正） */
    bool  active;     /* 本拍是否有有效跟踪结果驱动 */
    bool  holding;    /* 丢失保持中 */
} track_ctl_out_t;

typedef struct {
    float    yaw_deg, pitch_deg;
    float    prev_err_yaw, prev_err_pitch;
    uint32_t prev_ms;
    bool     primed;
} track_ctl_t;

void track_ctl_default_cfg(track_ctl_cfg_t *cfg);
void track_ctl_reset(track_ctl_t *c, float yaw_deg, float pitch_deg);

/* 每帧调用一次。丢失判定只看 res == NULL || !res->valid（valid 已是跟踪器
 * 门限的结果，本层不按单项 score 二次否决）。丢失时 holding=true、目标角
 * 原样保持（不归零），并作废导数状态，恢复时重新预热。 */
void track_ctl_update(track_ctl_t *c, const track_ctl_cfg_t *cfg, const track_result_t *res,
                      uint16_t frame_w, uint16_t frame_h, uint32_t now_ms, track_ctl_out_t *out);

#ifdef __cplusplus
}
#endif

#endif /* TRACK_CTL_H */
