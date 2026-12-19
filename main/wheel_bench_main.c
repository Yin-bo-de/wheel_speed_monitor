/*
 * wheel_bench_main：入口编排。
 * NVS → 传感器 → 采集器注册 → 任务 → WiFi AP → httpd。
 *
 * 数据流：sampler_task（Core0）每 50ms 读 4 路 PCNT 计数与 GPIO 电平
 * → wheel 采集器运算 → telemetry 聚合渲染 → ws_push_task（Core0）每 100ms
 * 经 WebSocket 推给验证台网页。命令在 httpd 上下文处理（config 变更 + NVS）。
 *
 * 舵机控制链挂在采样任务里，同一节拍推进：
 *   四轮 rpm_ema → strategy（状态机算目标脉宽）→ 舵机执行器（模拟模型 / LEDC）
 *   → 填 servo 渲染快照。不另起任务：只有几次浮点比较和几个寄存器写。
 *
 * 遥控输入接在同一条链的前端（rc_capture 取脉宽 → rc_input 判定与仲裁 →
 * 覆盖 strategy 的模式与手动目标）：手动模式把遥控脉宽原样透传给差速舵机，
 * 自动模式忽略遥控、仍走轮速状态机。信号无效时回落设置页配置。
 *
 * 任务表（优先/栈/核心见 wheel_config.h；固化进项目 CLAUDE.md）：
 *   sampler_task     Core0 22 3072  50ms 采样 + 舵机控制链
 *   ws_push_task     Core0 15 8192  100ms 推遥测帧
 *   track_task       Core0  4 8192  物体跟随：原始帧 → 跟踪 → 带框预览 → 云台目标角
 *   httpd server     Core1  5 8192  事件驱动
 *   cam_publish_task Core1  6 6144  相机 init/deinit/取帧/预览计时
 *   cam_stream_task  Core1  5 4096  /cam/stream 的 MJPEG 发送
 */
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_types.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bench_cam.h"
#include "bench_http_server.h"
#include "bench_log.h"
#include "bench_ota.h"
#include "bench_track.h"
#include "config_store.h"
#include "rc_capture.h"
#include "rc_input.h"
#include "rc_render.h"
#include "servo_act.h"
#include "servo_drv.h"
#include "strategy.h"
#include "strategy_render.h"
#include "telemetry.h"
#include "wheel_bench.h"
#include "wheel_config.h"
#include "wheel_sensor.h"

static const char *TAG = "wheelbench";

static cfg_params_t s_cfg;
static SemaphoreHandle_t s_cfg_mutex;
static wheel_unit_t s_units[WHEEL_COUNT];
static wheel_chan_cfg_t s_chan_cfg[WHEEL_COUNT];

/* ---- 舵机控制链状态 ----
 * 全部只由 sampler_task 写（启动时的初始化除外，那时任务还没起来）。
 * 配置从 s_cfg 每拍现读现用，不跨任务共享可变结构。 */
static servo_sim_t s_servo_sim;
static servo_ledc_t s_servo_ledc;
/* 自控舵机两路（v7 底板 J10/J11）：不接策略链，目标是中立位 ± 姿态偏转
 * （C3 的 QMC5883P 角度经 WS 上行）。与差速组同规矩，执行器的选择/初始化/
 * 寄存器写全在采样任务里做；姿态逻辑只改 servo_auto_out_us() 算出的目标。 */
static servo_ledc_auto_t s_servo_auto;
static servo_sim_t s_servo_auto_sim;             /* 模拟舵机模型（可切） */
static servo_auto_render_state_t s_servo_auto_disp; /* 采样任务写、ws_push 读 */
static bool s_servo_auto_sim_ready;  /* 模型是否已建立时间基准（首次进入模拟） */
static bool s_servo_auto_sim_active; /* 上一拍走的是模拟模型：只在切换沿停波 */
static bool s_servo_auto_ledc_failed; /* 初始化失败过：不每 50ms 重试刷日志 */
/* 上一拍的跟随来源。0xFF = 还没有上一拍：上电第一拍输出快照还是全 0，
 * 不能拿它反算"当前舵机角度"去接管。 */
static uint8_t s_auto_src_prev = 0xFF;
static strategy_config_t s_strat_cfg; /* 采样任务专用，不跨任务共享 */
static servo_render_state_t s_servo_disp; /* 采样任务写、ws_push 读（同 disp 约定） */

/* ---- 遥控输入状态（同样只由 sampler_task 写） ---- */
static rc_input_t s_rc;             /* 通道模型：模拟注入与真实捕获共用同一份 */
static rc_capture_t s_rc_cap;       /* GPIO 捕获句柄（惰性初始化） */
static rc_resolved_t s_rc_res;      /* 本拍仲裁结果 */
static rc_render_state_t s_rc_disp; /* 采样任务写、ws_push 读 */
static bool s_rc_cap_failed;        /* 捕获初始化失败：不每 50ms 重试刷日志 */

/* ---- OTA 舵机静音（docs/2026-11-18-OTA升级舵机信号静音方案.md）----
 * req 由 httpd 任务写、muted 由采样任务写，32 位对齐访问天然原子
 * （与 bench_ota 的 s_ota_busy 同款跨任务约定）。 */
static volatile bool s_servo_mute_req;
static volatile bool s_servo_muted;

void wheel_servo_mute_set(bool mute)
{
    s_servo_mute_req = mute;
}

bool wheel_servo_muted(void)
{
    return s_servo_muted;
}

/* ---- 二期：C3 姿态指令（httpd 写、采样任务读）----
 * 帧很小，直接整帧临界区拷贝；采样任务拿到的是同源快照。 */
static portMUX_TYPE s_imu_mux = portMUX_INITIALIZER_UNLOCKED;
static telem_imu_view_t s_imu_cmd;

void wheel_bench_set_imu(const telem_imu_view_t *imu)
{
    if (imu == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_imu_mux);
    s_imu_cmd = *imu;
    portEXIT_CRITICAL(&s_imu_mux);
}

bool wheel_bench_get_imu(telem_imu_view_t *out)
{
    if (out == NULL) {
        return false;
    }
    portENTER_CRITICAL(&s_imu_mux);
    *out = s_imu_cmd;
    bool seen = s_imu_cmd.rx_ms != 0;
    portEXIT_CRITICAL(&s_imu_mux);
    return seen;
}

/* 执行器绑定：ops 和它的 ctx 必须同源。拆成两个独立变量就会出现"新 ops + 旧 ctx"
 * 的错配窗口——两边的 ctx 类型不同，等于拿 A 的结构体当 B 用。成对放进结构体，
 * 切换只改这一个指针。 */
typedef struct {
    const servo_act_ops_t *ops;
    void *ctx;
} act_binding_t;

static const act_binding_t s_act_sim = {&servo_sim_ops, &s_servo_sim};
static const act_binding_t s_act_ledc = {&servo_ledc_ops, &s_servo_ledc};
static const act_binding_t *s_act = &s_act_sim;
static bool s_ledc_failed; /* 初始化失败过：不每 50ms 重试刷日志，等用户重新选一次 */

/* ---- wheel_speed 采集器 ops（telemetry 框架注册） ---- */

esp_err_t wheel_bench_apply_config(const cfg_params_t *cfg)
{
    for (int i = 0; i < WHEEL_COUNT; i++) {
        wheel_chan_cfg_t *cc = &s_chan_cfg[i];
        cc->window_ms = WHEEL_SAMPLE_MS;
        cc->magnets = cfg->magnets;
        cc->gear_ratio = cfg->gear_ratio[i];
        cc->wheel_diam_mm = cfg->wheel_diam_mm;
        cc->alpha = cfg->alpha;
        cc->debounce_ms = cfg->debounce_ms;
    }

    /* 换源/启停变更会改变基准，重置避免毛刺 */
    for (int i = 0; i < WHEEL_COUNT; i++) {
        if (cfg->sim_on) {
            sim_source_init(&s_units[i].sim);
        }
        if (cfg->wheel_enabled[i]) {
            uint16_t c = 0;
            if (cfg->sim_on) {
                c = sim_source_counter(&s_units[i].sim, (uint8_t)i);
            } else {
                wheel_sensor_get_valid_count((uint8_t)i, &c);
            }
            wheel_chan_reset_baseline(&s_units[i].chan, c);
        } else {
            wheel_chan_reset_baseline(&s_units[i].chan, 0);
        }
    }
    return ESP_OK;
}

static esp_err_t wheel_collector_sample(void *ctx, uint32_t now_ms)
{
    (void)ctx;
    for (int i = 0; i < WHEEL_COUNT; i++) {
        if (!s_cfg.wheel_enabled[i]) {
            continue;
        }
        if (s_cfg.sim_on) {
            /* 模拟源：sim_source 产出跨窗口正确间隔，与真实源走同一间隔法链。
             * sim 的 rpm 是脉冲侧（1 磁铁假设），目标按齿轮比放大后
             * 显示轮速才等于 sim_rpm。 */
            sim_source_set_target_rpm(&s_units[i].sim, (uint8_t)i,
                                      s_cfg.sim_rpm[i] * s_cfg.gear_ratio[i]);
            sim_source_step(&s_units[i].sim, WHEEL_SAMPLE_MS);
            uint32_t interval_us = sim_source_period_us(&s_units[i].sim, (uint8_t)i);
            if (interval_us > 0) {
                wheel_chan_sample_period(&s_units[i].chan, &s_chan_cfg[i], interval_us, now_ms);
            }
            uint16_t c = sim_source_counter(&s_units[i].sim, (uint8_t)i);
            /* sample 只累计脉冲 + 静止归零兜底，不计算频率 */
            wheel_chan_sample(&s_units[i].chan, &s_chan_cfg[i], c, now_ms);
        } else {
            /* 真实源：先间隔法（更新频率/RPM/EMA），再 sample（累计+静止归零）。
             * 计数用 ISR 维护的有效计数（去抖后），避免 PCNT 原始计数
             * 被磁铁贴近抖动污染成百地增加。 */
            uint32_t interval_us = 0;
            wheel_sensor_get_period_us((uint8_t)i, &interval_us);
            if (interval_us > 0) {
                wheel_chan_sample_period(&s_units[i].chan, &s_chan_cfg[i], interval_us, now_ms);
            }
            uint16_t c = 0;
            wheel_sensor_get_valid_count((uint8_t)i, &c);
            wheel_chan_sample(&s_units[i].chan, &s_chan_cfg[i], c, now_ms);
        }
    }
    return ESP_OK;
}

static esp_err_t wheel_collector_render(void *ctx, char *buf, size_t len, size_t *used)
{
    (void)ctx;
    return wheel_render_block(&s_units[0].disp, buf, len, used);
}

static esp_err_t wheel_collector_reset(void *ctx)
{
    (void)ctx;
    for (int i = 0; i < WHEEL_COUNT; i++) {
        uint16_t c = 0;
        if (s_cfg.sim_on) {
            sim_source_init(&s_units[i].sim);
        } else {
            wheel_sensor_get_valid_count((uint8_t)i, &c);
        }
        wheel_chan_reset_baseline(&s_units[i].chan, c);
    }
    return ESP_OK;
}

static const telem_collector_ops_t s_wheel_ops = {
    .type = TELEM_TYPE_WHEEL_SPEED,
    .init = NULL,
    .sample = wheel_collector_sample,
    .render = wheel_collector_render,
    .reset_baseline = wheel_collector_reset,
};

/* ---- 舵机控制链（采样任务内推进） ---- */

/* cfg_params → strategy 配置。每拍现读现构，避免跨任务共享可变结构。 */
static void strat_cfg_build(const cfg_params_t *cfg, strategy_config_t *out)
{
    strategy_config_default(out);
    for (int i = 0; i < STRATEGY_SERVO_COUNT; i++) {
        out->unlock_us[i] = cfg->servo_unlock_us[i];
        out->lock_us[i] = cfg->servo_lock_us[i];
        out->ch_enabled[i] = cfg->servo_en[i];
        out->manual_us[i] = cfg->servo_manual_us[i];
    }
    out->mode = (cfg->servo_mode == CFG_SERVO_MODE_MANUAL) ? STRATEGY_MODE_MANUAL
                                                           : STRATEGY_MODE_AUTO;
    out->slip_engage_ratio = cfg->slip_engage_ratio;
    out->slip_min_rpm = cfg->slip_min_rpm;
    out->slip_confirm_ms = cfg->slip_confirm_ms;
    out->lock_hold_ms = cfg->lock_hold_ms;
    out->lock_hold_max_ms = cfg->lock_hold_max_ms;
    out->probe_window_ms = cfg->probe_window_ms;
    out->lock_max_speed_rpm = cfg->lock_max_speed_rpm;
    out->lock_max_delta_rpm = cfg->lock_max_delta_rpm;
    out->lock_sync_stable_ms = cfg->lock_sync_stable_ms;
    out->manual_gate_enable = cfg->manual_gate_enable;
}

/* 按配置在模拟模型与 LEDC 之间选执行器。
 *
 * 刻意放在采样任务里做，而不是挂在 httpd 的配置变更回调上：这样 LEDC 的初始化和
 * 寄存器写全部落在同一个任务上下文，httpd 只改配置数据、永不碰硬件句柄，
 * 省掉跨核的初始化窗口和一把锁。 */
static void servo_act_select(bool sim)
{
    if (sim) {
        if (s_act == &s_act_ledc) {
            /* 切回模拟前先松开真舵机，否则它一直吃着最后那条脉宽 */
            servo_ledc_ops.set_enabled(&s_servo_ledc, 0, false);
            servo_ledc_ops.set_enabled(&s_servo_ledc, 1, false);
            servo_sim_init(&s_servo_sim, (float)s_cfg.servo_sim_speed_us_s,
                           s_cfg.servo_unlock_us);
        }
        s_act = &s_act_sim;
        s_ledc_failed = false; /* 切回模拟 = 给下一次选择留一次重试机会 */
        return;
    }

    if (s_ledc_failed) {
        return;
    }
    if (!s_servo_ledc.inited) {
        esp_err_t e = servo_ledc_init(&s_servo_ledc, WHEEL_SERVO_GPIO_FRONT,
                                      WHEEL_SERVO_GPIO_REAR, s_cfg.servo_unlock_us);
        if (e != ESP_OK) {
            /* 不静默退回：日志留证，遥测的 src 也会照实报 "sim"，
             * 页面上能直接看出"配置要 LEDC、实际跑模拟"这个不一致。 */
            ESP_LOGE(TAG, "LEDC 舵机初始化失败(%d)，继续用模拟舵机", e);
            s_ledc_failed = true;
            return;
        }
    }
    s_act = &s_act_ledc;
}

/* 出什么问题都不该让舵机控制链停摆：链路上的错误一律只记日志 */

static void rc_capture_select(void)
{
    if (s_cfg.rc_sim || s_rc_cap_failed || s_rc_cap.inited) {
        return;
    }
    /* 惰性初始化与舵机执行器同规矩：引脚配置和中断挂载都落在采样任务上下文，
     * httpd 只改配置数据、永不碰硬件句柄。失败只记一次，遥测 src 照实报
     * "none"，页面能直接看出"配置要真捕获、实际没有信号源"这个不一致。 */
    static const int rc_gpios[RC_CAPTURE_CH_COUNT] = {
        WHEEL_RC_GPIO_MODE, WHEEL_RC_GPIO_DIFF_FRONT, WHEEL_RC_GPIO_DIFF_REAR,
    };
    esp_err_t e = rc_capture_init(&s_rc_cap, rc_gpios);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "RC 捕获初始化失败(%d)，三路按无信号处理", e);
        s_rc_cap_failed = true;
    }
}

/* 按配置选信号源，把本拍拿到的脉宽喂进 rc_input 模型。
 * 切到模拟时不喂捕获值即可：通道自然按超时失效，不必去停中断。 */
static void rc_source_step(uint32_t now_ms)
{
    rc_capture_select();

    if (!s_cfg.rc_sim && s_rc_cap.inited) {
        for (uint8_t ch = 0; ch < RC_CH_COUNT; ch++) {
            uint16_t us = 0;
            if (rc_capture_take(&s_rc_cap, ch, &us)) {
                (void)rc_input_feed(&s_rc, ch, us, now_ms);
            }
        }
        return;
    }

    if (s_cfg.rc_sim) {
        /* 模拟注入：每拍都喂 = 一台一直在发脉冲的接收机 */
        for (uint8_t ch = 0; ch < RC_CH_COUNT; ch++) {
            (void)rc_input_feed(&s_rc, ch, (uint16_t)s_cfg.rc_sim_us[ch], now_ms);
        }
    }
    /* 捕获没起来又不是模拟：什么都不喂，三路自然按超时判无效 */
}

/* RC 仲裁并落到 strategy 配置上：模式与手动目标各自由"RC 有信号用 RC，
 * 否则回落设置页配置"决定。strategy 的手动模式本来就是"直设脉宽、不跑
 * 状态机"，透传语义天然吻合，状态机与映射一行都不用改。 */
static void rc_apply_resolved(uint32_t now_ms)
{
    bool cfg_manual = (s_cfg.servo_mode == CFG_SERVO_MODE_MANUAL);
    (void)rc_input_resolve(&s_rc, now_ms, WHEEL_RC_TIMEOUT_MS, cfg_manual,
                           s_cfg.servo_manual_us, &s_rc_res);

    s_strat_cfg.mode = s_rc_res.manual ? STRATEGY_MODE_MANUAL : STRATEGY_MODE_AUTO;
    for (int i = 0; i < STRATEGY_SERVO_COUNT; i++) {
        s_strat_cfg.manual_us[i] = s_rc_res.manual_us[i];
    }
}

/* 填 rc 渲染快照（每拍一次，与 servo 快照同一节拍） */
static void rc_disp_fill(uint32_t now_ms)
{
    rc_render_state_t *d = &s_rc_disp;
    /* src 报"实际在跑的捕获源"，不是配置想要哪个 */
    d->src = s_cfg.rc_sim ? "sim" : (s_rc_cap.inited ? "gpio" : "none");
    d->mode = s_rc_res.manual ? "manual" : "auto";
    d->mode_src = s_rc_res.mode_from_rc ? "rc" : "cfg";
    d->sim = s_cfg.rc_sim;
    for (int i = 0; i < RC_CH_COUNT; i++) {
        d->sim_us[i] = s_cfg.rc_sim_us[i];
        d->ch[i].us = s_rc.us[i];
        d->ch[i].seen = s_rc.seen[i];
        d->ch[i].age_ms = rc_input_age_ms(&s_rc, (uint8_t)i, now_ms);
        d->ch[i].valid = rc_input_valid(&s_rc, (uint8_t)i, now_ms, WHEEL_RC_TIMEOUT_MS);
    }
    for (int i = 0; i < RC_DIFF_COUNT; i++) {
        d->target[i].us = (uint16_t)s_rc_res.manual_us[i];
        d->target[i].from_rc = s_rc_res.target_from_rc[i];
    }
}

static void servo_control_step(uint32_t now_ms)
{
    /* ---- OTA 静音：优先级高于一切输出 ---- */
    if (s_servo_mute_req && !s_servo_muted) {
        /* 直接操作 LEDC、不看 s_act 指向谁：静音管的是硬件引脚，模拟执行器
         * 模式下 LEDC 可能已接管过引脚（曾切过真舵机）。未初始化时返回
         * INVALID_STATE，忽略即可。停波 = 驱动低电平 = 无脉冲 = 舵机脱力，
         * 与"松开"同语义。 */
        (void)servo_ledc_ops.set_enabled(&s_servo_ledc, 0, false);
        (void)servo_ledc_ops.set_enabled(&s_servo_ledc, 1, false);
        /* 状态机打回 IDLE：静音期间轮速仍在采样、打滑判定会累积，升级失败
         * 恢复的第一拍若带着静音前的 LOCKED/退避等级出波就是锁定脉宽 */
        strategy_init();
        s_servo_muted = true;
    }
    if (s_servo_muted) {
        if (!s_servo_mute_req) {
            /* OTA 失败恢复：落回正常链路，strategy 已复位、第一拍解锁脉宽 */
            s_servo_muted = false;
        } else {
            /* 快照照实报静音：OTA 期间 ws_push 跳过广播，这份主要供
             * 失败恢复后的首帧与排查用 */
            s_servo_disp.src = "muted";
            for (int i = 0; i < STRATEGY_SERVO_COUNT; i++) {
                s_servo_disp.ch[i].enabled = false;
            }
            return;
        }
    }

    servo_act_select(s_cfg.servo_sim);
    rc_source_step(now_ms);
    strat_cfg_build(&s_cfg, &s_strat_cfg);
    rc_apply_resolved(now_ms); /* 在喂给状态机之前覆盖模式与手动目标 */
    s_servo_sim.max_rate_us_s = (float)s_cfg.servo_sim_speed_us_s;

    /* 被禁用的轮子不再更新 math，值是停用前的残留；喂 0 免得拿陈旧转速判打滑 */
    float rpm[WHEEL_COUNT];
    for (int i = 0; i < WHEEL_COUNT; i++) {
        rpm[i] = s_cfg.wheel_enabled[i] ? s_units[i].chan.math.rpm_ema : 0.0f;
    }

    strategy_state_t st;
    if (strategy_feed_wheel_rpm(rpm, &s_strat_cfg, now_ms) != ESP_OK ||
        strategy_get_state(&st) != ESP_OK) {
        return;
    }

    for (int i = 0; i < STRATEGY_SERVO_COUNT; i++) {
        /* 先给目标、再使能：使能那一步会照已记下的目标出波，
         * 省掉"先输出旧值、再改成新值"的多余一次寄存器写。 */
        s_act->ops->set_us(s_act->ctx, (uint8_t)i, st.servo[i].target_us);
        s_act->ops->set_enabled(s_act->ctx, (uint8_t)i, s_strat_cfg.ch_enabled[i]);
    }
    s_act->ops->step(s_act->ctx, now_ms);

    /* 填渲染快照：state 由这里推进，采集器的 sample 不再重复推一次 */
    servo_act_chan_state_t act[SERVO_ACT_CHANNELS];
    s_act->ops->get_state(s_act->ctx, act);
    servo_render_state_t *d = &s_servo_disp;
    /* src 报"实际在跑哪个执行器"，不是"配置想要哪个"：LEDC 起不来时两者会不一致，
     * 页面必须看得见这个不一致（sim 字段仍照配置回显，供设置表单回填）。 */
    d->src = (s_act == &s_act_ledc) ? "ledc" : "sim";
    /* 生效模式可能与 cfg.mode 不同（遥控接管）：顶层报生效值加来源，
     * 页面才说得清"此刻谁在驱动这根轴" */
    d->effective_mode = s_strat_cfg.mode;
    d->mode_src = s_rc_res.mode_from_rc ? "rc" : "cfg";
    d->sim = s_cfg.servo_sim;
    d->sim_speed_us_s = s_cfg.servo_sim_speed_us_s;
    d->cfg = s_strat_cfg;
    for (int i = 0; i < STRATEGY_SERVO_COUNT; i++) {
        d->ch[i].enabled = s_strat_cfg.ch_enabled[i];
        d->ch[i].reached = act[i].reached;
        d->ch[i].target_us = st.servo[i].target_us;
        d->ch[i].cur_us = act[i].cur_us;
        d->ch[i].phase = st.servo[i].phase;
        d->ch[i].hold_ms = st.servo[i].hold_ms;
        d->ch[i].ratio = st.servo[i].ratio;
        d->ch[i].slip_fast_left = st.servo[i].slip_fast_left;
    }

    rc_disp_fill(now_ms);
}

static esp_err_t servo_collector_render(void *ctx, char *buf, size_t len, size_t *used)
{
    (void)ctx;
    return servo_render_block(&s_servo_disp, buf, len, used);
}

/* sample 留空：状态由 servo_control_step 在同一采样任务里推进，框架不必再推一次 */
static const telem_collector_ops_t s_servo_ops = {
    .type = TELEM_TYPE_SERVO,
    .init = NULL,
    .sample = NULL,
    .render = servo_collector_render,
    .reset_baseline = NULL,
};

/* ---- 自控舵机（J10/J11，独立于差速策略链） ---- */

/* 中立位 + 姿态偏转 → 实际输出。角度先按 ±WHEEL_SERVO_AUTO_MAX_DEG 归一到
 * ±1，再乘行程 µs 叠到中立位上；最后按 invert 对 500..2500 量程做镜像
 * （1500 不动），中心与方向一起翻，适配镜像安装的舵机。 */
static uint32_t servo_auto_out_us(int ch, float angle_deg)
{
    float ratio = angle_deg / WHEEL_SERVO_AUTO_MAX_DEG;
    if (ratio > 1.0f) {
        ratio = 1.0f;
    } else if (ratio < -1.0f) {
        ratio = -1.0f;
    }
    int32_t us = (int32_t)s_cfg.servo_auto_neutral_us[ch] +
                 (int32_t)(ratio * (float)WHEEL_SERVO_AUTO_TRAVEL_US);
    if (us < (int32_t)CFG_SERVO_AUTO_US_MIN) {
        us = (int32_t)CFG_SERVO_AUTO_US_MIN;
    } else if (us > (int32_t)CFG_SERVO_AUTO_US_MAX) {
        us = (int32_t)CFG_SERVO_AUTO_US_MAX;
    }
    if (s_cfg.servo_auto_invert[ch]) {
        us = (int32_t)SERVO_ACT_MIN_US + (int32_t)SERVO_ACT_MAX_US - us;
    }
    return (uint32_t)us;
}

/* servo_auto_out_us 的逆映射：上一拍输出脉宽 → 当时对应的偏转角。舵机不回传
 * 位置，这是能拿到的最好估计（模拟模式下是模型的当前脉宽，LEDC 下是指令值）。 */
static float servo_auto_angle_from_us(int ch, float out_us)
{
    float us = out_us;
    if (s_cfg.servo_auto_invert[ch]) {
        us = (float)((int32_t)SERVO_ACT_MIN_US + (int32_t)SERVO_ACT_MAX_US) - us;
    }
    float ratio = (us - (float)s_cfg.servo_auto_neutral_us[ch]) / (float)WHEEL_SERVO_AUTO_TRAVEL_US;
    if (ratio > 1.0f) {
        ratio = 1.0f;
    } else if (ratio < -1.0f) {
        ratio = -1.0f;
    }
    return ratio * WHEEL_SERVO_AUTO_MAX_DEG;
}

/* 每拍推进：目标角按 auto_src 三选一——
 *   IMU（默认）：中立位 + 姿态偏转，没有有效姿态帧（未校准、校准中、超时）
 *   一律回中立位——C3 掉线时舵机不能停在最后一个角度上；
 *   物体跟随：直接取 track 任务给的 track_ctl 输出（无效/丢失时由它自己保持角度，
 *   这里不另写一套回中逻辑）；
 *   关闭：两路回中立位。
 * 执行器按 servo_auto_sim 二选一，初始化/停波/写寄存器全落在采样任务上下文。 */
static void servo_auto_step(uint32_t now_ms)
{
    float yaw = 0.0f;
    float pitch = 0.0f;

    /* 跟随来源刚切到物体跟随时，让 track_ctl 从当前舵机角度接着积分。不接管的话
     * 它从 0 起算，云台会先回中立位再积分（跳变）。 */
    if (s_auto_src_prev != 0xFF && s_cfg.auto_src == CFG_AUTO_SRC_TRACK &&
        s_auto_src_prev != CFG_AUTO_SRC_TRACK) {
        bench_track_ctl_takeover(servo_auto_angle_from_us(0, s_servo_auto_disp.ch[0].cur_us),
                                 servo_auto_angle_from_us(1, s_servo_auto_disp.ch[1].cur_us));
    }
    s_auto_src_prev = s_cfg.auto_src;

    if (s_cfg.auto_src == CFG_AUTO_SRC_TRACK) {
        bench_track_status_t trk;
        bench_track_get_status(&trk);
        yaw = trk.yaw;
        pitch = trk.pitch;
    } else if (s_cfg.auto_src != CFG_AUTO_SRC_OFF) {
        telem_imu_view_t imu;
        bool imu_ok = wheel_bench_get_imu(&imu) && imu.valid && !imu.calibrating &&
                      (uint32_t)(now_ms - imu.rx_ms) <= WHEEL_IMU_TIMEOUT_MS;
        yaw = imu_ok ? imu.yaw_deg : 0.0f;
        pitch = imu_ok ? imu.pitch_deg : 0.0f;
    }

    uint32_t target[SERVO_LEDC_AUTO_CHANNELS];
    target[0] = servo_auto_out_us(0, yaw);   /* 左右旋转 → GPIO2 */
    target[1] = servo_auto_out_us(1, pitch); /* 前后倾斜 → GPIO48 */

    servo_auto_render_state_t *d = &s_servo_auto_disp;
    d->sim = s_cfg.servo_auto_sim;

    if (s_cfg.servo_auto_sim) {
        if (!s_servo_auto_sim_ready) {
            /* 起始位置就取当前目标：切进模拟时不该凭空跳一下 */
            servo_sim_init(&s_servo_auto_sim, (float)s_cfg.servo_sim_speed_us_s, target);
            s_servo_auto_sim_ready = true;
        }
        if (!s_servo_auto_sim_active) {
            /* 从 LEDC 切过来：先停波，别让真舵机继续吃最后一条脉宽 */
            if (s_servo_auto.inited) {
                (void)servo_ledc_auto_stop(&s_servo_auto, 0);
                (void)servo_ledc_auto_stop(&s_servo_auto, 1);
            }
            s_servo_auto_sim_active = true;
        }
        s_servo_auto_sim.max_rate_us_s = (float)s_cfg.servo_sim_speed_us_s;
        for (int i = 0; i < SERVO_LEDC_AUTO_CHANNELS; i++) {
            (void)servo_sim_ops.set_us(&s_servo_auto_sim, (uint8_t)i, target[i]);
        }
        (void)servo_sim_ops.step(&s_servo_auto_sim, now_ms);

        servo_act_chan_state_t st[SERVO_ACT_CHANNELS];
        (void)servo_sim_ops.get_state(&s_servo_auto_sim, st);
        d->src = "sim";
        for (int i = 0; i < SERVO_LEDC_AUTO_CHANNELS; i++) {
            d->ch[i].invert = s_cfg.servo_auto_invert[i];
            d->ch[i].neutral_us = (uint16_t)s_cfg.servo_auto_neutral_us[i];
            d->ch[i].target_us = (uint16_t)target[i];
            d->ch[i].cur_us = st[i].cur_us;
            d->ch[i].reached = st[i].reached;
        }
        return;
    }

    s_servo_auto_sim_active = false;
    if (!s_servo_auto.inited && !s_servo_auto_ledc_failed) {
        esp_err_t e = servo_ledc_auto_init(&s_servo_auto, WHEEL_SERVO_GPIO_AUTO1,
                                           WHEEL_SERVO_GPIO_AUTO2, target);
        if (e != ESP_OK) {
            /* 不静默退回模拟：日志留证，遥测 src 报 "none"，页面上看得见 */
            ESP_LOGE(TAG, "自控舵机 LEDC 初始化失败(%d)，J10/J11 无输出", e);
            s_servo_auto_ledc_failed = true;
        }
    }
    if (s_servo_auto.inited) {
        for (int i = 0; i < SERVO_LEDC_AUTO_CHANNELS; i++) {
            (void)servo_ledc_auto_set_us(&s_servo_auto, (uint8_t)i, target[i]);
        }
        d->src = "ledc";
    } else {
        d->src = "none";
    }
    for (int i = 0; i < SERVO_LEDC_AUTO_CHANNELS; i++) {
        d->ch[i].invert = s_cfg.servo_auto_invert[i];
        d->ch[i].neutral_us = (uint16_t)s_cfg.servo_auto_neutral_us[i];
        d->ch[i].target_us = (uint16_t)target[i];
        /* 舵机不回传位置：能知道的只有"让它去哪"，reached 恒真 */
        d->ch[i].cur_us = (float)target[i];
        d->ch[i].reached = true;
    }
}

static esp_err_t servo_auto_collector_render(void *ctx, char *buf, size_t len, size_t *used)
{
    (void)ctx;
    return servo_auto_render_block(&s_servo_auto_disp, buf, len, used);
}

/* 与差速舵机同理：状态在 servo_auto_step 里推进，sample 留空 */
static const telem_collector_ops_t s_servo_auto_ops = {
    .type = TELEM_TYPE_SERVO_AUTO,
    .init = NULL,
    .sample = NULL,
    .render = servo_auto_collector_render,
    .reset_baseline = NULL,
};

/* ---- 物体跟随（track 任务推进状态，采集器只负责渲染） ---- */

static const char *track_state_str(track_state_t st)
{
    switch (st) {
    case TRACK_STATE_SEARCH:
        return "search";
    case TRACK_STATE_TRACK:
        return "track";
    case TRACK_STATE_LOST:
        return "lost";
    case TRACK_STATE_IDLE:
    default:
        return "idle";
    }
}

static esp_err_t track_collector_render(void *ctx, char *buf, size_t len, size_t *used)
{
    (void)ctx;
    if (buf == NULL || used == NULL || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    bench_track_status_t st;
    bench_track_get_status(&st);

    size_t off = 0;

#define RENDER_SNPRINTF(...) do { \
        int n_ = snprintf((buf) + off, (len) - off, __VA_ARGS__); \
        if (n_ < 0 || (size_t)n_ >= (len) - off) { return ESP_ERR_INVALID_SIZE; } \
        off += (size_t)n_; \
    } while (0)

    /* cfg 子对象是给设置页回显用的：tracker 块在就在，不必再单开一个接口 */
    RENDER_SNPRINTF("{\"type\":\"tracker\",\"enabled\":%s,\"has_ref\":%s,\"state\":\"%s\","
                    "\"cx\":%.1f,\"cy\":%.1f,\"w\":%.1f,\"h\":%.1f,"
                    "\"score\":%.2f,\"ncc\":%.2f,\"hist\":%.2f,"
                    "\"vx\":%.1f,\"vy\":%.1f,\"fps\":%.1f,\"lost\":%lu,\"drops\":%lu,"
                    "\"proc_us\":%lu,\"enc_us\":%lu,"
                    "\"yaw\":%.1f,\"pitch\":%.1f,\"ref_w\":%u,\"ref_h\":%u,"
                    "\"distinct\":%.2f,\"err\":\"%s\","
                    "\"cfg\":{\"auto_src\":%u,\"track_fov_deg\":%.1f,\"track_kp\":%.2f,"
                    "\"track_kd\":%.2f,\"track_max_rate\":%.1f,\"track_deadband_px\":%.1f,"
                    "\"track_score_thr\":%.2f,\"track_ncc_thr\":%.2f,\"track_hist_thr\":%.2f,"
                    "\"track_stream_div\":%u}}",
                    st.enabled ? "true" : "false", st.has_ref ? "true" : "false",
                    track_state_str(st.state),
                    (double)st.cx, (double)st.cy, (double)st.w, (double)st.h,
                    (double)st.score, (double)st.ncc, (double)st.hist,
                    (double)st.vx, (double)st.vy, (double)st.fps,
                    (unsigned long)st.lost, (unsigned long)st.drops,
                    (unsigned long)st.proc_us, (unsigned long)st.enc_us,
                    (double)st.yaw, (double)st.pitch,
                    (unsigned)st.ref_w, (unsigned)st.ref_h, (double)st.distinct, st.err,
                    (unsigned)s_cfg.auto_src, (double)s_cfg.track_fov_deg,
                    (double)s_cfg.track_kp, (double)s_cfg.track_kd,
                    (double)s_cfg.track_max_rate, (double)s_cfg.track_deadband_px,
                    (double)s_cfg.track_score_thr, (double)s_cfg.track_ncc_thr,
                    (double)s_cfg.track_hist_thr,
                    (unsigned)s_cfg.track_stream_div);

#undef RENDER_SNPRINTF

    buf[off] = '\0';
    *used = off;
    return ESP_OK;
}

static const telem_collector_ops_t s_track_ops = {
    .type = TELEM_TYPE_TRACK,
    .init = NULL,
    .sample = NULL,
    .render = track_collector_render,
    .reset_baseline = NULL,
};

static esp_err_t rc_collector_render(void *ctx, char *buf, size_t len, size_t *used)
{
    (void)ctx;
    return rc_render_block(&s_rc_disp, buf, len, used);
}

/* 与 servo 采集器同理：遥控状态也在 servo_control_step 里推进 */
static const telem_collector_ops_t s_rc_ops = {
    .type = TELEM_TYPE_RC,
    .init = NULL,
    .sample = NULL,
    .render = rc_collector_render,
    .reset_baseline = NULL,
};

/* ---- 采样任务 ---- */

static void sampler_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    uint8_t gpio[WHEEL_COUNT];

    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(WHEEL_SAMPLE_MS));
        uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

        /* GPIO 电平（sys 块，不受 PCNT 影响） */
        wheel_sensor_read_gpio_levels(gpio);
        telem_set_gpio_levels(gpio);

        /* 采集器运算（帧渲染与其分离，由 ws_push 完成） */
        telem_sample_all(now_ms);

        /* 舵机控制链：读刚更新的轮速，算目标、驱动执行器、填快照 */
        servo_control_step(now_ms);

        /* 自控舵机：与差速组同节拍推进，但不吃策略状态机 */
        servo_auto_step(now_ms);
    }
}

/* ---- 遥测推送任务 ---- */

static void ws_push_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    /* 3072：轮速/舵机/遥控三块加上 sys.cam 后，2048 已接近上限 */
    char frame[3072];
    uint32_t seq = 0;

    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(WHEEL_WS_PUSH_MS));
        uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

        /* 升级期间 httpd 被上传占住，异步广播会在队列里堆积。 */
        if (bench_ota_busy()) {
            continue;
        }

        /* 组装各轮显示快照：全部写 s_units[0].disp（渲染端固定读它，
         * 此前误写各 unit 自己的 wheels[i]，导致只有 wheels[0] 有值、
         * wheels[1..3] 全零→页面显示禁用/0 RPM） */
        wheel_render_state_t *d = &s_units[0].disp;
        d->source = s_cfg.sim_on ? WHEEL_RENDER_SRC_SIM : WHEEL_RENDER_SRC_PCNT;
        d->magnets = s_cfg.magnets;
        d->wheel_diam_mm = s_cfg.wheel_diam_mm;
        d->alpha = s_cfg.alpha;
        d->debounce_ms = s_cfg.debounce_ms;
        d->sim_on = s_cfg.sim_on;
        for (int j = 0; j < WHEEL_COUNT; j++) {
            d->sim_rpm[j] = s_cfg.sim_rpm[j];
            d->gear_ratio[j] = s_cfg.gear_ratio[j];
        }
        for (int i = 0; i < WHEEL_COUNT; i++) {
            wheel_unit_t *u = &s_units[i];
            wheel_render_wheel_t *w = &d->wheels[i];
            w->enabled = s_cfg.wheel_enabled[i];
            w->rpm = u->chan.math.rpm_ema;
            w->rps = u->chan.math.rpm_ema / 60.0f;
            w->speed_cm_s = u->chan.math.speed_cm_s;
            w->speed_km_h = u->chan.math.speed_km_h;
            w->freq_hz = u->chan.math.freq_hz;
            w->pulses = u->chan.pulses_total;
            w->suspect = u->chan.suspect_count;
            w->trigger = u->chan.trigger;
        }

        /* sys.cam 与内部 RAM 余量都是运行时快照，和 render 在同一任务里喂。 */
        telem_cam_status_t cam_st;
        bench_cam_get_status(&cam_st);
        telem_set_cam_status(&cam_st);
        telem_set_internal_heap((uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

        size_t used = 0;
        esp_err_t e = telem_render_frame(frame, sizeof(frame), &used, seq, now_ms,
                                         (uint32_t)esp_get_free_heap_size());
        if (e == ESP_OK) {
            bench_http_server_broadcast(frame, used, seq++);
        }
    }
}

/* ---- WiFi AP ---- */

static void wifi_ap_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t ap = {
        .ap = {
            .ssid = WHEEL_AP_SSID,
            .password = WHEEL_AP_PASSWD,
            .ssid_len = 0,
            .channel = 1,
            .max_connection = 4, /* 验证台最多 4 台设备（与 sdkconfig CONFIG_ESP_WIFI_AP_MAX_STA_CONN=4 一致） */
            .authmode = WIFI_AUTH_OPEN,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* create_default_wifi_ap() 已默认 DHCP server 192.168.4.1，勿再 set_ip_info
     * （会因 DHCP 已启动返回 ESP_ERR_INVALID_STATE） */
    ESP_LOGI(TAG, "WiFi AP up: %s @ %s", WHEEL_AP_SSID, WHEEL_AP_IP);
}

void app_main(void)
{
    /* 舵机信号脚先钉低再走启动流程：复位后到这里之间引脚浮空，悬空信号线
     * 耦合的噪声会被舵机解成随机脉宽。输出低 = 无脉冲 = 脱力。LEDC 惰性
     * 初始化时重新接管（init 尾部本来也先停波钉低）。跑在任务创建前，
     * 无并发。 */
    static const gpio_num_t servo_pins[] = {
        WHEEL_SERVO_GPIO_FRONT, WHEEL_SERVO_GPIO_REAR,
        WHEEL_SERVO_GPIO_AUTO1, WHEEL_SERVO_GPIO_AUTO2,
    };
    for (size_t i = 0; i < sizeof(servo_pins) / sizeof(servo_pins[0]); i++) {
        (void)gpio_set_direction(servo_pins[i], GPIO_MODE_OUTPUT);
        (void)gpio_set_level(servo_pins[i], 0);
    }

    ESP_ERROR_CHECK(nvs_flash_init());

    /* 日志子系统最先起来：mount + 钩子装好后，本次启动日志才进得去
     * 环形缓冲与文件。存储坏了会降级成只有实时视图；只有环/锁/定时器
     * 起不来才返回错误。两种情况都不挡启动。 */
    esp_err_t log_err = bench_log_init();
    if (log_err != ESP_OK) {
        ESP_LOGE(TAG, "bench_log_init: %s（远程日志不可用，仅串口）",
                 esp_err_to_name(log_err));
    }

    cfg_params_t cfg;
    ESP_ERROR_CHECK(config_store_load(&cfg));
    s_cfg = cfg;
    s_cfg_mutex = xSemaphoreCreateMutex();
    ESP_LOGI(TAG, "config: magnets=%lu diam=%lu alpha=%.2f en=[%d,%d,%d,%d] sim=%d",
             (unsigned long)cfg.magnets, (unsigned long)cfg.wheel_diam_mm,
             (double)cfg.alpha,
             cfg.wheel_enabled[0], cfg.wheel_enabled[1],
             cfg.wheel_enabled[2], cfg.wheel_enabled[3], cfg.sim_on);
    /* 舵机配置值得单独打一行：升级后这里能直接看出新字段是否落到了预期值
     * （v1 blob 迁移后新字段取默认，一眼可辨） */
    ESP_LOGI(TAG, "servo: sim=%d mode=%lu en=[%d,%d] 解锁/锁定=[%lu/%lu,%lu/%lu] "
                  "手动=[%lu,%lu] engage=%.2f minrpm=%.1f confirm=%lu hold=%lu/%lu probe=%lu speed=%lu "
                  "gate=%.0f/%.0f/%lu gatem=%d",
             cfg.servo_sim, (unsigned long)cfg.servo_mode,
             cfg.servo_en[0], cfg.servo_en[1],
             (unsigned long)cfg.servo_unlock_us[0], (unsigned long)cfg.servo_lock_us[0],
             (unsigned long)cfg.servo_unlock_us[1], (unsigned long)cfg.servo_lock_us[1],
             (unsigned long)cfg.servo_manual_us[0], (unsigned long)cfg.servo_manual_us[1],
             (double)cfg.slip_engage_ratio, (double)cfg.slip_min_rpm,
             (unsigned long)cfg.slip_confirm_ms,
             (unsigned long)cfg.lock_hold_ms, (unsigned long)cfg.lock_hold_max_ms,
             (unsigned long)cfg.probe_window_ms,
             (unsigned long)cfg.servo_sim_speed_us_s,
             (double)cfg.lock_max_speed_rpm, (double)cfg.lock_max_delta_rpm,
             (unsigned long)cfg.lock_sync_stable_ms, cfg.manual_gate_enable);
    ESP_LOGI(TAG, "servo_auto: sim=%d 中立位=[%lu,%lu] 反转=[%d,%d] 引脚=%d/%d",
             cfg.servo_auto_sim,
             (unsigned long)cfg.servo_auto_neutral_us[0],
             (unsigned long)cfg.servo_auto_neutral_us[1],
             cfg.servo_auto_invert[0], cfg.servo_auto_invert[1],
             WHEEL_SERVO_GPIO_AUTO1, WHEEL_SERVO_GPIO_AUTO2);
    ESP_LOGI(TAG, "rc: sim=%d 模式/前/后=[%lu,%lu,%lu] 超时=%dms 引脚=%d/%d/%d",
             cfg.rc_sim, (unsigned long)cfg.rc_sim_us[0], (unsigned long)cfg.rc_sim_us[1],
             (unsigned long)cfg.rc_sim_us[2], WHEEL_RC_TIMEOUT_MS,
             WHEEL_RC_GPIO_MODE, WHEEL_RC_GPIO_DIFF_FRONT, WHEEL_RC_GPIO_DIFF_REAR);
    ESP_LOGI(TAG, "cam: policy=%lu res=%lu quality=%lu fps_cap=%lu overlay=0x%lx",
             (unsigned long)cfg.cam_policy, (unsigned long)cfg.cam_res,
             (unsigned long)cfg.cam_quality, (unsigned long)cfg.cam_fps_cap,
             (unsigned long)cfg.overlay_mask);
    ESP_LOGI(TAG, "track: auto_src=%u fov=%.0f kp=%.2f kd=%.2f rate=%.0f deadband=%.0f "
                  "score=%.2f ncc=%.2f div=%u",
             (unsigned)cfg.auto_src, (double)cfg.track_fov_deg, (double)cfg.track_kp,
             (double)cfg.track_kd, (double)cfg.track_max_rate,
             (double)cfg.track_deadband_px, (double)cfg.track_score_thr,
             (double)cfg.track_ncc_thr, (unsigned)cfg.track_stream_div);

    /* collector 配置快照 */
    for (int i = 0; i < WHEEL_COUNT; i++) {
        s_chan_cfg[i].window_ms = WHEEL_SAMPLE_MS;
        s_chan_cfg[i].magnets = cfg.magnets;
        s_chan_cfg[i].gear_ratio = cfg.gear_ratio[i];
        s_chan_cfg[i].wheel_diam_mm = cfg.wheel_diam_mm;
        s_chan_cfg[i].alpha = cfg.alpha;
        s_chan_cfg[i].debounce_ms = cfg.debounce_ms;
    }

    static const uint8_t hall_gpios[WHEEL_COUNT] = {
        WHEEL_HALL_GPIO_LF, WHEEL_HALL_GPIO_RF, WHEEL_HALL_GPIO_LR, WHEEL_HALL_GPIO_RR,
    };
    ESP_ERROR_CHECK(wheel_sensor_init(hall_gpios));
    for (int i = 0; i < WHEEL_COUNT; i++) {
        sim_source_init(&s_units[i].sim);
        memset(&s_units[i].disp, 0, sizeof(s_units[i].disp));
    }

    /* 舵机执行器：起步用模拟模型，起始位置取配置里的解锁档（上电差速应松开）。
     * 采样任务起来之前初始化，无竞争。 */
    servo_sim_init(&s_servo_sim, (float)cfg.servo_sim_speed_us_s, cfg.servo_unlock_us);
    /* 自控舵机 bring-up 交给采样任务（servo_auto_step）：配置里的模拟开关
     * 决定要不要占 LEDC，和差速组同一条纪律——初始化与寄存器写只在采样任务
     * 上下文里发生。上电到第一拍之间引脚保持 app_main 开头钉低的电平。 */
    strategy_init();
    /* 遥控模型只清空状态；GPIO 捕获留给采样任务惰性初始化（与 LEDC 同规矩：
     * 引脚配置与中断挂载都在采样任务上下文里做） */
    rc_input_init(&s_rc);

    /* 注册采集器到 telemetry 框架 */
    esp_err_t e = telem_register(&s_wheel_ops, NULL);
    ESP_LOGI(TAG, "wheel collector register: %d", e);
    e = telem_register(&s_servo_ops, NULL);
    ESP_LOGI(TAG, "servo collector register: %d", e);
    e = telem_register(&s_rc_ops, NULL);
    ESP_LOGI(TAG, "rc collector register: %d", e);
    e = telem_register(&s_servo_auto_ops, NULL);
    ESP_LOGI(TAG, "servo_auto collector register: %d", e);
    e = telem_register(&s_track_ops, NULL);
    ESP_LOGI(TAG, "track collector register: %d", e);

    wifi_ap_start();

    /* 相机服务先于 httpd 起来：httpd 一开就可能收到 /cam/stream。 */
    ESP_ERROR_CHECK(bench_cam_start(&s_cfg, s_cfg_mutex));

    /* 物体跟随任务：与相机同批起来（它只通过 bench_cam 的原始帧 API 取帧）。
     * 起不来只降级——云台照旧跟 IMU，页面从 tracker 块缺失能看出来。 */
    esp_err_t track_err = bench_track_start(&s_cfg, s_cfg_mutex);
    if (track_err != ESP_OK) {
        ESP_LOGE(TAG, "track 任务启动失败: %s", esp_err_to_name(track_err));
    }

    bench_server_ctx_t ctx = {
        .cfg = &s_cfg,
        .cfg_mutex = s_cfg_mutex,
        .units = s_units,
    };
    ESP_ERROR_CHECK(bench_http_server_start(&ctx));

    /* WiFi 与 httpd 都起来了才算这次启动可用，否则让 bootloader 回滚。 */
    bench_ota_mark_valid();

    /* httpd 与 mutex 就绪后再起推送任务，避免 xSemaphoreTake(NULL) */
    xTaskCreatePinnedToCore(sampler_task, "sampler", WHEEL_SAMPLER_STACK, NULL,
                            WHEEL_SAMPLER_PRIO, NULL, WHEEL_SAMPLER_CORE);
    xTaskCreatePinnedToCore(ws_push_task, "ws_push", WHEEL_WS_PUSH_STACK, NULL,
                            WHEEL_WS_PUSH_PRIO, NULL, WHEEL_WS_PUSH_CORE);
}
