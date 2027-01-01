/* attitude：QMC5883P 磁场 → 相对姿态的纯 C 解算（不依赖 IDF，宿主机可测）。
 *
 * 磁力计只能观测两个自由度：以参考向量 m0（开机/校准时平均得到）为基准，
 * 当前磁场 m 与 m0 之间的旋转中，绕磁场方向的滚转不可观测。这里只解出
 * "左右旋转（航向）"和"前后倾斜（俯仰）"，正是云台两路舵机要的两个轴。
 *
 * 模型：设相对姿态 R = R_x(pitch) · R_z(yaw)，满足 R · m = m0
 * （R 是"中立机身系 → 当前机身系"的旋转）。用高斯-牛顿最小二乘解两个角，
 * 数值雅可比 3×2，迭代次数固定，单次开销远小于 50ms 采样周期。
 *
 * 输出符号（与 C3 页面、车端一致）：
 *   yaw_deg   + = 向右转
 *   pitch_deg + = 向前倾（低头） */
#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

#define ATTITUDE_AXIS_COUNT 3
#define ATTITUDE_CALIB_DEFAULT_MS 3000
#define ATTITUDE_MIN_CALIB_SAMPLES 10

typedef struct {
    uint32_t t_ms;
    bool valid;         /* 已校准且本拍磁场可用 */
    bool calibrating;   /* 正在采集参考 */
    float yaw_deg;
    float pitch_deg;
    float mag[3];       /* 低通后的磁场（调用方给的原始标度） */
    float mag_norm;
    float ref[3];       /* 单位参考向量 */
    uint32_t calib_elapsed_ms;
    uint32_t calib_total_ms;
    uint32_t samples;   /* 解算成功的累计帧数 */
} attitude_out_t;

typedef struct {
    float ref[ATTITUDE_AXIS_COUNT];
    float lp[ATTITUDE_AXIS_COUNT];
    bool lp_init;
    bool ready;
    bool calibrating;
    bool have_angle;
    uint32_t calib_start_ms;
    uint32_t calib_ms;
    float sum[ATTITUDE_AXIS_COUNT];
    uint32_t n;
    float yaw_deg;
    float pitch_deg;
    uint32_t samples;
} attitude_t;

/* 初始化并立即进入校准（开机 3 秒内 servo 侧应保持中立位）。 */
void attitude_init(attitude_t *a, uint32_t now_ms, uint32_t calib_ms);

/* 重新开始校准；调用后本拍起 valid=false、calibrating=true。 */
void attitude_begin_calib(attitude_t *a, uint32_t now_ms);

/* 喂一帧原始磁场。mag 为 NULL 或模长过小时输出 valid=false（不算崩溃）。
 * 返回值表示本帧输入是否可用于解算（校准期间也返回 true）。 */
bool attitude_update(attitude_t *a, uint32_t now_ms,
                     const float mag[ATTITUDE_AXIS_COUNT], attitude_out_t *out);

/* 已知俯仰/横滚（相对校准姿态，度，+pitch 前倾 / +roll 右侧下沉）时，
 * 用校准参考磁场 ref 和当前磁场 mag 直接算相对航向（+ = 右转）。
 * MPU 主源做磁力计慢修时用它替代单向量二自由度解算：俯仰/横滚由 MPU
 * 提供，磁场只解 yaw，消除单向量俯仰/镜像分支在倾斜时的跳变。 */
float attitude_mag_yaw_deg(const float ref[ATTITUDE_AXIS_COUNT],
                           const float mag[ATTITUDE_AXIS_COUNT],
                           float pitch_deg, float roll_deg);

#endif /* ATTITUDE_H */
