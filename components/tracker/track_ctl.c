/* track_ctl 实现：见头文件注释。 */
#include "track_ctl.h"

#include <math.h>

/* dt 上限：调用方卡顿或时间戳跳变时，不把整段空档积分进目标角。 */
#define CTL_MAX_DT_MS 500u

#define CTL_DEG2RAD 0.017453292519943295f
#define CTL_RAD2DEG 57.29577951308232f

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

void track_ctl_default_cfg(track_ctl_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->fov_h_deg = 60.0f;
    cfg->kp = 3.0f;
    cfg->kd = 0.2f;
    cfg->max_rate_dps = 90.0f;
    cfg->deadband_px = 4.0f;
    cfg->max_angle_deg = 60.0f;
    cfg->hold_ms = 300;
}

void track_ctl_reset(track_ctl_t *c, float yaw_deg, float pitch_deg)
{
    if (c == NULL) {
        return;
    }
    c->yaw_deg = yaw_deg;
    c->pitch_deg = pitch_deg;
    c->prev_err_yaw = 0.0f;
    c->prev_err_pitch = 0.0f;
    c->prev_ms = 0;
    c->primed = false;
}

void track_ctl_update(track_ctl_t *c, const track_ctl_cfg_t *cfg, const track_result_t *res,
                      uint16_t frame_w, uint16_t frame_h, uint32_t now_ms, track_ctl_out_t *out)
{
    if (c == NULL || cfg == NULL || out == NULL) {
        return;
    }
    out->yaw_deg = c->yaw_deg;
    out->pitch_deg = c->pitch_deg;
    out->active = false;
    out->holding = true;

    if (res == NULL || !res->valid) {
        /* 丢失只看 valid（跟踪器门限已给出结论）。不再看 score：综合分语义下
         * 某项单项 score 可能低于 0.3 仍是合法结果，这里二次否决会把状态机
         * 拖成 holding 并清 primed，下一帧只重新预热不积分，云台基本不跟。
         * 目标角原样保持。导数状态一并作废，否则恢复那一拍的
         * 误差变化率会把丢失期间的空档算进去，目标角猛跳一下。 */
        c->primed = false;
        return;
    }
    if (frame_w == 0u || frame_h == 0u || !(cfg->fov_h_deg > 0.0f) || cfg->fov_h_deg >= 179.0f) {
        c->primed = false;
        return;
    }

    /* 针孔模型：焦距（像素）= 半宽 / tan(半视场角)。atan2(偏移, 焦距) 就是
     * 物体相对光轴的方位角，y 向下所以画面下方为正。视场角是物理量：VGA 下
     * frame_w 与 dx 同乘 2、f_px 同乘 2，atan2 角度误差不变。 */
    const float f_px = ((float)frame_w * 0.5f) / tanf(cfg->fov_h_deg * 0.5f * CTL_DEG2RAD);
    const float dx = res->cx - (float)frame_w * 0.5f;
    const float dy = res->cy - (float)frame_h * 0.5f;
    /* deadband_px 保持 NVS/页面语义为「320 宽画面基准的像素」：QVGA 1:1、
     * VGA ×2，同一角度死区，用户升级后手感不变。 */
    const float dead_px = cfg->deadband_px * ((float)frame_w / 320.0f);
    const bool yaw_idle = fabsf(dx) < dead_px;
    const bool pitch_idle = fabsf(dy) < dead_px;
    const float err_yaw = yaw_idle ? 0.0f : atan2f(dx, f_px) * CTL_RAD2DEG;
    const float err_pitch = pitch_idle ? 0.0f : atan2f(dy, f_px) * CTL_RAD2DEG;

    out->holding = false;
    out->active = true;

    if (!c->primed) {
        /* 第一次有效结果只记误差基线：没有上一拍误差就算不出变化率。 */
        c->prev_err_yaw = err_yaw;
        c->prev_err_pitch = err_pitch;
        c->prev_ms = now_ms;
        c->primed = true;
        return;
    }

    const uint32_t dms = now_ms - c->prev_ms;
    if (dms == 0u) {
        /* 时间没走：不积分，prev 也不动，下一拍按整段间隔算变化率。 */
        return;
    }
    const float dt = (float)((dms > CTL_MAX_DT_MS) ? CTL_MAX_DT_MS : dms) / 1000.0f;
    const float max_rate = fabsf(cfg->max_rate_dps);
    const float max_angle = fabsf(cfg->max_angle_deg);

    /* 死区内该轴完全不动：误差按 0 处理，导数项也不让它把目标角顶出去。 */
    if (!yaw_idle) {
        float rate = cfg->kp * err_yaw + cfg->kd * (err_yaw - c->prev_err_yaw) / dt;
        rate = clampf(rate, -max_rate, max_rate);
        c->yaw_deg = clampf(c->yaw_deg + rate * dt, -max_angle, max_angle);
    }
    if (!pitch_idle) {
        float rate = cfg->kp * err_pitch + cfg->kd * (err_pitch - c->prev_err_pitch) / dt;
        rate = clampf(rate, -max_rate, max_rate);
        c->pitch_deg = clampf(c->pitch_deg + rate * dt, -max_angle, max_angle);
    }

    c->prev_err_yaw = err_yaw;
    c->prev_err_pitch = err_pitch;
    c->prev_ms = now_ms;
    out->yaw_deg = c->yaw_deg;
    out->pitch_deg = c->pitch_deg;
}
