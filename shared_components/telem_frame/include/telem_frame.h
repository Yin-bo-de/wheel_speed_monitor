/* telem_frame：遥测帧契约（车载端与 OLED 显示子项目共享）。
 *
 * 契约的唯一事实来源是车端的渲染代码（components/telemetry +
 * wheel_speed/render.c + strategy/strategy_render.c），本组件只做解析侧的
 * 镜像：字段名与取值以那几个 render 函数的输出为准，改任何一侧都要同步。
 *
 * 纯 C、不依赖 IDF，宿主机可测。一期只有下行遥测帧解析；二期增加
 * C3 → 车端的上行 IMU 姿态帧（见文件尾部）。 */
#ifndef TELEM_FRAME_H
#define TELEM_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 契约版本：帧结构（字段增删/语义变化）时 +1，两侧按版本兼容。 */
#define TELEM_FRAME_CONTRACT_VER 1

/* 帧类型（顶层 type 字段） */
#define TELEM_FRAME_TYPE_TELEMETRY "telemetry"
#define TELEM_FRAME_TYPE_IMU       "imu" /* 二期预留：C3→车端上行姿态帧 */

#define TELEM_WHEEL_COUNT 4
#define TELEM_DIFF_COUNT  2 /* 0 = 前差速，1 = 后差速 */
#define TELEM_AUTO_COUNT  2 /* 自控舵机（云台）通道数：J10/J11 */

/* 差速策略阶段，与车端 strategy_phase_name() 的字符串一一对应 */
typedef enum {
    TELEM_PHASE_UNKNOWN = 0,
    TELEM_PHASE_IDLE,         /* "idle"         解锁 */
    TELEM_PHASE_PENDING_SYNC, /* "pending_sync" 等待同步 */
    TELEM_PHASE_PROBE,        /* "probe"        试探 */
    TELEM_PHASE_LOCKED,       /* "locked"       锁定 */
} telem_phase_t;

/* 下行遥测帧里 OLED 显示/日志用到的字段视图（车端帧字段多，这里只摘用得到的） */
typedef struct {
    bool has_wheel;                        /* 本帧含 wheel_speed 块 */
    bool wheel_en[TELEM_WHEEL_COUNT];      /* 轮启用（en=false 视为无效轮） */
    float wheel_rpm[TELEM_WHEEL_COUNT];
    bool has_mode;                         /* 本帧含 servo 块（生效模式） */
    bool mode_auto;                        /* servo.mode："auto" / "manual" */
    telem_phase_t phase[TELEM_DIFF_COUNT]; /* servos[i].phase */
    bool phase_en[TELEM_DIFF_COUNT];       /* servos[i].en */
    /* 舵机指令与两档落点（µs）：手动模式下状态机不跑、phase 恒 idle，
     * 锁定与否要看 target_us 落在哪一档（与车端网页同一约定） */
    bool has_servo_cmd;
    uint16_t diff_target_us[TELEM_DIFF_COUNT]; /* servos[i].target_us */
    uint16_t diff_unlock_us[TELEM_DIFF_COUNT]; /* servo cfg.unlock_us */
    uint16_t diff_lock_us[TELEM_DIFF_COUNT];   /* servo cfg.lock_us */
    /* 自控舵机（云台）块 servo_auto：ch[i].target_us/cur_us/reached */
    bool has_servo_auto;
    uint16_t auto_target_us[TELEM_AUTO_COUNT];
    float auto_cur_us[TELEM_AUTO_COUNT];
    bool auto_reached[TELEM_AUTO_COUNT];
} telem_frame_view_t;

/* 解析车端 telem_render_frame() 输出的下行遥测帧。
 * 至少解析出一个有效块才返回 true；块缺失不视为错误（车端版本演进容忍
 * 字段增减），由调用方按 has_* 判断数据是否齐。 */
bool telem_frame_parse(const char *json, size_t len, telem_frame_view_t *out);

/* "idle"/"pending_sync"/"probe"/"locked" → 枚举，其余归 UNKNOWN */
telem_phase_t telem_phase_from_str(const char *s);

/* ---- 二期：C3 → 车端上行姿态帧 ----
 *
 * QMC5883P 是三轴磁力计，不是陀螺仪：以开机/校准时的磁场向量为参考，
 * 只能测出左右旋转（航向）和前后倾斜（俯仰）两个自由度，绕磁场轴方向的
 * 滚转不可观测。C3 在本地把原始磁场解算成角度后发此帧，车端不参与解算。
 *
 * 角度符号约定（与 C3 控制台页面一致）：
 *   yaw_deg   + = 向右转
 *   pitch_deg + = 向前倾（低头）
 *
 * valid=false 或 calibrating=true 时车端必须把两路自控舵机回中立位。
 * 车端另有接收超时兜底：超过 WHEEL_IMU_TIMEOUT_MS 没收到帧也回中立位。 */
#define TELEM_IMU_CONTRACT_VER 1

typedef struct {
    uint32_t t_ms;        /* C3 本地时间戳（仅调试） */
    float yaw_deg;        /* 左右旋转，+ 右转 */
    float pitch_deg;      /* 前后倾斜，+ 前倾 */
    bool valid;           /* 参考已校准且本拍数据可信 */
    bool calibrating;     /* 正在重新采集参考，车端应立即回中 */
    bool has_mag;         /* mag[] 是否有效 */
    float mag[3];         /* 低通后的磁场三分量（原始标度，供页面显示） */
    uint32_t rx_ms;       /* 接收侧填的单调毫秒，不参与序列化 */
} telem_imu_view_t;

/* 解析 C3 发出的 IMU 文本帧。至少解析到 yaw 与 pitch 才返回 true；
 * 未知版本（ver > TELEM_IMU_CONTRACT_VER）按不兼容丢弃。 */
bool telem_imu_parse(const char *json, size_t len, telem_imu_view_t *out);

#ifdef __cplusplus
}
#endif

#endif /* TELEM_FRAME_H */
