/*
 * sim_source：模拟数据源，纯 C 无 IDF 依赖。
 * 与 PCNT 源同构——外部只读单调计数器（uint16，自然回绕），使模拟数据
 * 走与真实霍尔完全相同的采集计算链。
 * 脉冲时刻按连续虚拟时间排布（下一脉冲 = 上一脉冲 + 目标周期），不按
 * 采样窗口对齐，所以分数转速（如 405 RPM = 148148µs）的间隔不会被量化
 * 成 50ms 的整数分频；长时间平均频率精确等于目标。
 * 另提供脉冲间隔（微秒），低速（1 RPS 级）跨多窗口也如实反映真实周期。
 */
#ifndef SIM_SOURCE_H
#define SIM_SOURCE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SIM_SOURCE_CHANNELS 4   /* 四轮独立目标 */

typedef struct {
    float target_rpm[SIM_SOURCE_CHANNELS]; /* 每通道目标转速（转/分） */
    double period_us[SIM_SOURCE_CHANNELS]; /* 目标脉冲间隔（微秒），0 = 停转 */
    double to_next_us[SIM_SOURCE_CHANNELS];/* 距下一个脉冲的虚拟时间（微秒） */
    uint16_t counter[SIM_SOURCE_CHANNELS]; /* 模拟单调计数器，回绕即 16 位翻转 */
    uint32_t vtime_us;                       /* 虚拟时间（微秒），每次 step 递增 */
    uint32_t last_pulse_vtime[SIM_SOURCE_CHANNELS]; /* 上次脉冲的虚拟时刻 */
    uint32_t last_period_us[SIM_SOURCE_CHANNELS];  /* 最近一次脉冲间隔 */
    bool has_pulse[SIM_SOURCE_CHANNELS];             /* 是否曾 emit 过脉冲 */
} sim_source_t;

/* 目标 RPM 设 0 即停转（不再排期，间隔过期后读数为 0）。 */
void sim_source_init(sim_source_t *src);

/*
 * 设目标转速（脉冲侧，磁铁每转 1 的假设）。重复下发同一目标不做排期变更。
 * 变速时下一个间隔从上一个脉冲起算（= 新周期）；若该时刻已过，则从当前
 * 时刻重新等一个周期，不补发脉冲串。
 */
void sim_source_set_target_rpm(sim_source_t *src, uint8_t ch, float rpm);

/*
 * 推进一个窗口：虚拟时间前进 window_ms，把本窗口内到期的脉冲全部计入 counter。
 * 脉冲落点由虚拟时间精确给出，window_ms 只决定"多久清一次账"，
 * 不参与间隔计算。
 */
void sim_source_step(sim_source_t *src, uint32_t window_ms);

/* 读当前计数器（uint16，外部按采集链回绕判定处理差值）。 */
uint16_t sim_source_counter(const sim_source_t *src, uint8_t ch);

/*
 * 读最近一次脉冲间隔（微秒）；0 表示尚未有脉冲或已过期（距上次脉冲
 * 超过上次间隔×1.5）。语义与 wheel_sensor_get_period_us 对齐，
 * 使模拟源与真实源走同一间隔法采集链。
 */
uint32_t sim_source_period_us(const sim_source_t *src, uint8_t ch);

#ifdef __cplusplus
}
#endif

#endif /* SIM_SOURCE_H */
