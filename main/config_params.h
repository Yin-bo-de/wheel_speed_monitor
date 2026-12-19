/*
 * config_params：车载运行参数的纯 C 模型，宿主机可测（无 IDF 依赖）。
 * 配置存储由 main 的 config_store 负责（NVS 薄封装），这里只做：
 * 默认值、逐字段校验、NVS blob 打包/解包。
 *
 * blob 版本迁移：v1（32B）是一期的布局；v2（72B）在尾部追加舵机与锁定策略
 * 参数；v3（76B）把舵机脉宽从"共享的 min/center/max + invert"换成"每通道的
 * 解锁/锁定两档"；v4（84B）在尾部追加遥控输入（模拟开关与三路模拟脉宽）；
 * v5（92B）在尾部追加摄像头策略、分辨率、画质、采集/发送帧率上限与叠加位图；
 * v6（96B）在尾部追加打滑确认期（首次判定打滑后需连续满足多久才上锁）；
 * v7（112B）在尾部追加打牙防护双闸门（车速/速差阈值、同步稳定期）与手动
 * 闸门开关；
 * v8（128B）在尾部追加每轮传感器齿轮比 gear_ratio[4]（传感器轴转速÷轮速，
 * 门桥/齿轮减速比折算到轮侧）；
 * v9（136B）在尾部追加两路自控舵机（J10/J11）的模拟开关、输出反转位图与
 * 中立位脉宽；
 * v10（168B）在尾部追加物体跟随：云台跟随来源 auto_src 与跟踪/云台控制参数；
 * 解包按首字节版本号分派——旧 blob 仍可解，缺失字段取默认值（v2 还要按旧
 * 语义换算，见 cfg_params_unpack），上层解出后回写最新版，升级不丢用户已设的配置。
 */
#ifndef CONFIG_PARAMS_H
#define CONFIG_PARAMS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CFG_WHEEL_COUNT 4
#define CFG_SERVO_COUNT 2 /* 0=前差速 1=后差速 */
#define CFG_RC_CH_COUNT 3 /* 遥控三路：0=模式 1=前差速 2=后差速（与 rc_input 顺序一致） */

#define CFG_MAGNETS_MIN 1
#define CFG_MAGNETS_MAX 16
/* 传感器齿轮比 = 传感器轴转速 ÷ 轮速。传感器装在轮子上（无减速）填 1.0；
 * 装在门桥/齿轮减速之前（如半轴侧）填减速比。 */
#define CFG_GEAR_RATIO_MIN 0.1f
#define CFG_GEAR_RATIO_MAX 20.0f
#define CFG_DIAM_MM_MIN 10
#define CFG_DIAM_MM_MAX 300
#define CFG_ALPHA_MIN 0.05f
#define CFG_ALPHA_MAX 1.0f

/* 舵机脉宽：标准角度舵机的常见量程，两端各留余量 */
#define CFG_SERVO_US_MIN 500
#define CFG_SERVO_US_MAX 2500

/* 自控舵机（J10/J11，GPIO2/48）：只有中立位一个落点，量程收窄到页面进度条的
 * 1000–2000µs，避免微调时把舵机顶到行程端点堵转。 */
#define CFG_SERVO_AUTO_COUNT 2
#define CFG_SERVO_AUTO_US_MIN 1000
#define CFG_SERVO_AUTO_US_MAX 2000

#define CFG_SERVO_MODE_MANUAL 0
#define CFG_SERVO_MODE_AUTO 1

#define CFG_SLIP_ENGAGE_MIN 0.05f
#define CFG_SLIP_MIN_RPM_MAX 2000.0f

#define CFG_LOCK_HOLD_MIN_MS 200
#define CFG_LOCK_HOLD_MAX_MS 60000
#define CFG_PROBE_WINDOW_MIN_MS 200
#define CFG_PROBE_WINDOW_MAX_MS 10000
/* 打滑确认期上限 60s；下限 0 = 立即上锁（保留旧行为） */
#define CFG_SLIP_CONFIRM_MAX_MS 60000
#define CFG_SIM_SPEED_MIN 100
#define CFG_SIM_SPEED_MAX 20000

/* 打牙防护双闸门：0 下限保留"永不满足"的调试位；上限对齐轮速量程 */
#define CFG_LOCK_MAX_SPEED_MIN 0.0f
#define CFG_LOCK_MAX_SPEED_MAX 2000.0f
#define CFG_LOCK_MAX_DELTA_MIN 0.0f
#define CFG_LOCK_MAX_DELTA_MAX 2000.0f
/* 同步稳定期 0 = 窗口满足第一拍即锁（保留立即锁对照），上限 5s */
#define CFG_LOCK_SYNC_STABLE_MAX_MS 5000

/* 摄像头策略：off 永不初始化；on_demand 由第一个流/快照请求启动；always 调试常开。 */
#define CFG_CAM_POLICY_OFF 0
#define CFG_CAM_POLICY_ON_DEMAND 1
#define CFG_CAM_POLICY_ALWAYS 2

#define CFG_CAM_RES_QVGA 0
#define CFG_CAM_RES_VGA 1
#define CFG_CAM_RES_SVGA 2

#define CFG_CAM_QUALITY_MIN 4
#define CFG_CAM_QUALITY_MAX 63
#define CFG_CAM_FPS_MIN 5
#define CFG_CAM_FPS_MAX 25

/* 叠加位图：低 4 位有定义，其余位一律拒绝，避免"页面以为开了、固件不认识"。 */
#define CFG_CAM_OVERLAY_WHEELS (1u << 0)
#define CFG_CAM_OVERLAY_SERVO (1u << 1)
#define CFG_CAM_OVERLAY_RC (1u << 2)
#define CFG_CAM_OVERLAY_SYS (1u << 3)
#define CFG_CAM_OVERLAY_ALL (CFG_CAM_OVERLAY_WHEELS | CFG_CAM_OVERLAY_SERVO | \
                             CFG_CAM_OVERLAY_RC | CFG_CAM_OVERLAY_SYS)

/* 云台跟随来源：IMU 姿态（默认，升级前行为）/ 物体跟随 / 关闭（回中立位）。 */
#define CFG_AUTO_SRC_IMU 0
#define CFG_AUTO_SRC_TRACK 1
#define CFG_AUTO_SRC_OFF 2

/* 物体跟随各参数取值范围（与前端表单的 min/max 一一对应） */
#define CFG_TRACK_FOV_MIN 30.0f
#define CFG_TRACK_FOV_MAX 120.0f
#define CFG_TRACK_KP_MIN 0.0f
#define CFG_TRACK_KP_MAX 10.0f
#define CFG_TRACK_KD_MIN 0.0f
#define CFG_TRACK_KD_MAX 2.0f
#define CFG_TRACK_MAX_RATE_MIN 5.0f
#define CFG_TRACK_MAX_RATE_MAX 180.0f
#define CFG_TRACK_DEADBAND_MIN 0.0f
#define CFG_TRACK_DEADBAND_MAX 40.0f
#define CFG_TRACK_SCORE_THR_MIN 0.1f
#define CFG_TRACK_SCORE_THR_MAX 0.9f
#define CFG_TRACK_NCC_THR_MIN 0.1f
#define CFG_TRACK_NCC_THR_MAX 0.95f
/* 颜色直方图交集门限：手机拍的参考图与实拍画面光照/白平衡不同，交集天然偏低，
 * 上限给到 0.95、下限给到 0.05 方便往低压。 */
#define CFG_TRACK_HIST_THR_MIN 0.05f
#define CFG_TRACK_HIST_THR_MAX 0.95f
#define CFG_TRACK_STREAM_DIV_MIN 1
#define CFG_TRACK_STREAM_DIV_MAX 8

/* blob 定长布局（尾部补零）：
 *   v1 段 0..31：版本(1B) + magnets(1B) + diam(4B) + alpha(4B float)
 *               + wheel_enabled(1B 位图) + sim_on(1B) + sim_rpm[4](16B) + debounce_ms(4B)
 *   v3 段 32..75：servo_sim(1B) + servo_en(1B 位图) + servo_mode(1B)
 *               + unlock_us(u16×2) + lock_us(u16×2) + manual_us(u16×2)
 *               + engage/min_rpm(float×2) + lock_hold/max/probe(u32×3)
 *               + sim_speed(u32) + 保留(5B)
 *   v4 段 76..83：rc_sim(1B) + rc_sim_us(u16×3) + 保留(1B)
 *   v5 段 84..91：cam_policy(1B) + cam_res(1B) + cam_quality(1B)
 *               + cam_fps_cap(1B) + overlay_mask(u32)
 *   v6 段 92..95：slip_confirm_ms(u32)
 *   v7 段 96..111：lock_max_speed_rpm(float) + lock_max_delta_rpm(float)
 *               + lock_sync_stable_ms(u32) + manual_gate_enable(1B) + 保留(3B)
 *   v8 段 112..127：gear_ratio[4](float×4)
 *   v9 段 128..135：servo_auto_sim(1B) + servo_auto_invert(1B 位图) + 保留(2B)
 *               + servo_auto_neutral_us(u16×2)
 *   v10 段 136..167：auto_src(1B) + track_stream_div(1B) + 保留(2B)
 *               + track_fov_deg/kp/kd/max_rate/deadband_px/score_thr/ncc_thr(float×7)
 *   v11 段 168..171：track_hist_thr(float)。直方图交集门限原先只在 tracker 组件
 *               内部取默认 0.60，手机参考图与实拍光照不同，实际很难达到，
 *               检测永远锁不上；提到配置里才能按现场调。
 * v2 段（32..71）与 v3 段是同义不同形：v2 用共享的 min/center/max + invert
 * 位图描述脉宽，v3 换成每通道两档，因此长 4 字节、其余字段偏移整体后移。 */
#define CFG_PARAMS_BLOB_VERSION 11
#define CFG_PARAMS_BLOB_SIZE 172
#define CFG_PARAMS_BLOB_VERSION_10 10
#define CFG_PARAMS_BLOB_SIZE_V10 168
#define CFG_PARAMS_BLOB_VERSION_9 9
#define CFG_PARAMS_BLOB_SIZE_V9 136
#define CFG_PARAMS_BLOB_VERSION_8 8
#define CFG_PARAMS_BLOB_SIZE_V8 128
#define CFG_PARAMS_BLOB_VERSION_7 7
#define CFG_PARAMS_BLOB_SIZE_V7 112
#define CFG_PARAMS_BLOB_VERSION_1 1
#define CFG_PARAMS_BLOB_SIZE_V1 32
#define CFG_PARAMS_BLOB_VERSION_2 2
#define CFG_PARAMS_BLOB_SIZE_V2 72
#define CFG_PARAMS_BLOB_VERSION_3 3
#define CFG_PARAMS_BLOB_SIZE_V3 76
#define CFG_PARAMS_BLOB_VERSION_4 4
#define CFG_PARAMS_BLOB_SIZE_V4 84
#define CFG_PARAMS_BLOB_VERSION_5 5
#define CFG_PARAMS_BLOB_SIZE_V5 92
#define CFG_PARAMS_BLOB_VERSION_6 6
#define CFG_PARAMS_BLOB_SIZE_V6 96

typedef struct {
    uint32_t magnets;    /* 每转磁铁数 1-16 */
    uint32_t wheel_diam_mm; /* 轮径（毫米）10-300 */
    float alpha;         /* EMA 系数 0.05-1.0 */
    bool wheel_enabled[CFG_WHEEL_COUNT];
    bool sim_on;         /* 模拟模式总开关 */
    float sim_rpm[CFG_WHEEL_COUNT];
    uint32_t debounce_ms; /* 最小脉冲间隔去抖；0=关闭 */

    /* ---- v2：差速舵机（v3 起脉宽改为每通道两档） ---- */
    bool servo_sim; /* true=模拟舵机模型；false=LEDC 驱动真实舵机 */
    bool servo_en[CFG_SERVO_COUNT];
    /* 自动模式只有这两个落点，前后轴各配一组：差速器的锁止/释放是两个确定的
     * 机械位置，中间行程没有意义。反装的舵机把两档改填到行程另一端即可，
     * 不必再引入一个"反向"开关。 */
    uint32_t servo_unlock_us[CFG_SERVO_COUNT]; /* 解锁档（正常行驶位置） */
    uint32_t servo_lock_us[CFG_SERVO_COUNT];   /* 锁定档（差速锁死位置） */
    uint32_t servo_mode;                       /* CFG_SERVO_MODE_* */
    uint32_t servo_manual_us[CFG_SERVO_COUNT]; /* 手动模式目标脉宽 */

    /* ---- v2：打滑判定与锁定策略 ---- */
    float slip_engage_ratio;   /* 打滑进入门槛 */
    float slip_min_rpm;        /* 低于此转速不判定 */
    uint32_t lock_hold_ms;     /* 初始锁定保持时长（"地形时间"） */
    uint32_t lock_hold_max_ms; /* 保持时长翻倍上限 */
    uint32_t probe_window_ms;  /* 试探窗口：车连续动满此时长才算脱困 */
    uint32_t servo_sim_speed_us_s; /* 模拟舵机行程速率（µs/秒） */

    /* ---- v4：遥控输入 ---- */
    bool rc_sim; /* true=注入模拟遥控信号；false=读 GPIO 上的真实捕获 */
    /* 三路模拟脉宽，顺序同 rc_input：模式 / 前差速 / 后差速。
     * 模式通道默认落在自动区（1000），打开模拟不会平白把模式翻成手动。 */
    uint32_t rc_sim_us[CFG_RC_CH_COUNT];

    /* ---- v5：摄像头 ---- */
    uint32_t cam_policy;    /* CFG_CAM_POLICY_*，默认 on_demand */
    uint32_t cam_res;       /* CFG_CAM_RES_*，默认 QVGA */
    uint32_t cam_quality;   /* JPEG quality 4..63，值小画质高 */
    uint32_t cam_fps_cap;   /* 采集/发送帧率上限 5..25；传感器支持时直接降采集帧率 */
    uint32_t overlay_mask;  /* CFG_CAM_OVERLAY_* 位图 */

    /* ---- v6：打滑确认 ---- */
    uint32_t slip_confirm_ms; /* 首次打滑后需连续满足多久才上锁；0=立即锁 */

    /* ---- v7：打牙防护双闸门 ---- */
    float lock_max_speed_rpm;   /* 车速闸门：慢轮低于此值才允许锁 */
    float lock_max_delta_rpm;   /* 速差闸门：左右速差低于此值才允许锁 */
    uint32_t lock_sync_stable_ms; /* 双闸门连续满足多久才落锁；0=立即 */
    bool manual_gate_enable;    /* 手动模式锁止档命令同样过闸门 */

    /* ---- v8：传感器齿轮比 ---- */
    /* 传感器轴转速 ÷ 轮速。前轮磁铁在半轴侧、门桥齿轮之前时填减速比
     * （本车前桥 2:1），RPM 按 magnets×gear_ratio 折算到轮侧。 */
    float gear_ratio[CFG_WHEEL_COUNT];

    /* ---- v9：两路自控舵机（J10/J11，GPIO2/48）----
     * 这两路不接差速策略链，输出只有一个落点：中立位（可选反转）。将来
     * MPU6050 姿态控制只改这里的输出值，不引入新的配置形状。 */
    bool servo_auto_sim; /* true=模拟舵机模型；false=LEDC 驱动真实舵机 */
    bool servo_auto_invert[CFG_SERVO_AUTO_COUNT]; /* 输出脉宽反转（量程镜像） */
    uint32_t servo_auto_neutral_us[CFG_SERVO_AUTO_COUNT]; /* 中立位 1000..2000µs */

    /* ---- v10：物体跟随 ----
     * auto_src 决定 J10/J11 的目标角从哪来（IMU 姿态 / 跟踪器 / 固定中立位），
     * 其余字段分别喂 track_detect 的门限与 track_ctl 的控制参数。 */
    uint8_t auto_src;        /* CFG_AUTO_SRC_* */
    float track_fov_deg;     /* 相机水平视场角 30..120 */
    float track_kp;          /* 位置误差增益 0..10 */
    float track_kd;          /* 误差变化率增益 0..2 */
    float track_max_rate;    /* 云台目标角最大变化速率 5..180 度/秒 */
    float track_deadband_px; /* 像素死区 0..40 */
    float track_score_thr;   /* 搜索态反投影均值门限 0.1..0.9 */
    float track_ncc_thr;     /* 搜索态模板 ZNCC 门限 0.1..0.95 */
    float track_hist_thr;    /* 搜索态颜色直方图交集门限 0.05..0.95 */
    uint8_t track_stream_div; /* 每几帧编码发布一次带框预览 1..8 */
} cfg_params_t;

void cfg_params_default(cfg_params_t *cfg);

/* 校验单字段；字段名与 JSON 命令一致（magnets、diam、alpha、en、sim、
 * sim_rpm、debounce、gear_ratio，以及 v2 的舵机与锁定策略各字段、
 * v6 的 slip_confirm_ms，v7 的 lock_max_speed_rpm / lock_max_delta_rpm /
 * lock_sync_stable_ms，v9 的 servo_auto_neutral_us，v10 的 auto_src /
 * track_* 各字段，见上表）。
 * 未知字段返回 ESP_OK（命令层忽略）。
 * 跨字段约束（min<center<max、hold_max>=hold）随任一相关字段被写时一并检查，
 * 前端整组提交即保持一致。 */
esp_err_t cfg_params_validate(const cfg_params_t *cfg, const char *field);

/* v1 与 v2 两种长度的 blob 都可解（按首字节版本号分派）。 */
esp_err_t cfg_params_unpack(const uint8_t *buf, size_t len, cfg_params_t *out);

esp_err_t cfg_params_pack(const cfg_params_t *cfg, uint8_t *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_PARAMS_H */
