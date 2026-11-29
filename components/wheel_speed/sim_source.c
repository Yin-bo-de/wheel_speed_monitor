/* sim_source 实现：见头文件注释。 */
#include <math.h>
#include <string.h>

#include "sim_source.h"

/* 最小脉冲间隔（µs）：再短就没有物理意义，也避免 while 里空转。 */
#define SIM_MIN_PERIOD_US 1.0

void sim_source_init(sim_source_t *src)
{
    memset(src, 0, sizeof(*src));
}

void sim_source_set_target_rpm(sim_source_t *src, uint8_t ch, float rpm)
{
    if (ch >= SIM_SOURCE_CHANNELS) {
        return;
    }
    if (rpm < 0.0f) {
        rpm = 0.0f;
    }
    /* 采样任务每 50ms 下发同一目标：不重复排期，否则倒计时会被不断顺延。 */
    if (rpm == src->target_rpm[ch]) {
        return;
    }
    src->target_rpm[ch] = rpm;

    if (rpm <= 0.0f) {
        src->period_us[ch] = 0.0;
        src->to_next_us[ch] = 0.0;
        return;
    }

    double period = 60000000.0 / (double)rpm; /* 1e6µs / 每秒转数 */
    if (period < SIM_MIN_PERIOD_US) {
        period = SIM_MIN_PERIOD_US;
    }
    src->period_us[ch] = period;

    if (!src->has_pulse[ch]) {
        /* 首次起转：没有历史沿可对齐，从现在起算一个完整周期。 */
        src->to_next_us[ch] = period;
        return;
    }

    /* 变速：从上一个脉冲起算，下一个间隔就是新周期，平均频率不漂。
     * 若该时刻已经过去（降速太猛），从当前时刻重新等一个周期——补发一串
     * 脉冲会让计数器在一拍里跳几十个，真假难辨。 */
    const double since_us = (double)(int32_t)(src->last_pulse_vtime[ch] - src->vtime_us);
    const double remain = since_us + period;
    src->to_next_us[ch] = (remain > 0.0) ? remain : period;
}

void sim_source_step(sim_source_t *src, uint32_t window_ms)
{
    src->vtime_us += window_ms * 1000u;

    for (uint8_t ch = 0; ch < SIM_SOURCE_CHANNELS; ch++) {
        const double period = src->period_us[ch];
        if (period <= 0.0) {
            continue; /* 停转：不再排期，间隔过期由 period_us() 判定 */
        }

        src->to_next_us[ch] -= (double)window_ms * 1000.0;
        while (src->to_next_us[ch] <= 0.0) {
            /* 脉冲时刻 = 当前虚拟时间回推 to_next（≤0），四舍五入到 µs；
             * 小数部分留在倒计时里，长期平均周期不会漂。 */
            const uint32_t t = src->vtime_us +
                               (uint32_t)(int32_t)llround(src->to_next_us[ch]);
            if (src->has_pulse[ch]) {
                /* 间隔取两次脉冲的虚拟时刻差；附加 ±3µs 确定性纹波，
                 * 让采集器"首样本等不同值提升基准"能等到第二拍。 */
                src->last_period_us[ch] =
                    (t - src->last_pulse_vtime[ch]) + (src->counter[ch] & 3u);
            }
            src->last_pulse_vtime[ch] = t;
            src->has_pulse[ch] = true;
            src->counter[ch] = (uint16_t)(src->counter[ch] + 1u);
            src->to_next_us[ch] += period;
        }
    }
}

uint16_t sim_source_counter(const sim_source_t *src, uint8_t ch)
{
    if (ch >= SIM_SOURCE_CHANNELS) {
        return 0;
    }
    return src->counter[ch];
}

uint32_t sim_source_period_us(const sim_source_t *src, uint8_t ch)
{
    if (ch >= SIM_SOURCE_CHANNELS || !src->has_pulse[ch]) {
        return 0;
    }
    const uint32_t period = src->last_period_us[ch];
    /* 过期判定：距上次脉冲超过上次间隔×1.5 → 判停止，返回 0。
     * 与 wheel_sensor_get_period_us 的 1.5× 阈值对齐。 */
    const uint32_t since = src->vtime_us - src->last_pulse_vtime[ch];
    if (since > period + period / 2) {
        return 0;
    }
    return period;
}
