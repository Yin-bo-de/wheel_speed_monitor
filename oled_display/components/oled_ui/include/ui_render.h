/* ui_render：OLED 显示布局与字形渲染（纯 C，不依赖 IDF，宿主机可测）。
 * 输出 SSD1306 GDDRAM 帧缓冲（128×64 单色，纵向寻址）：
 * 像素 (x,y) = fb[(y/8)*128 + x] 的第 (y%8) 位。
 *
 * 屏幕为 0.96" 黄蓝双色 SSD1306（128×64）：顶部 y=0..15 共 16 行为黄色，
 * y=16..63 为蓝色。排版以 y=16 为分界，任何内容都不跨黄蓝边界，
 * 第 15/16 行（y=15、y=16）留空作为隔离带（黄色区内容只到 y=14，
 * 蓝色区内容从 y=17 起）。
 *
 * 主视图布局（需求方案「显示规格」）：
 * - 四角轮速：左上 FL、右上 FR（y=0），左下 RL、右下 RR（y=57），小字；
 * - 中上模式：差速控制模式（MODE AUTO/MANUAL/--），居中画在黄色区 y=8；
 *   姿态校准期间（且传感器正常）临时占用该行显示
 *   "CAL %2u%% HOLD STILL"（18 字符宽 107px，居中 x=10..116），完成后
 *   同位置显示 "CAL OK"（宽 35px，居中 x=46..80）约 2 秒再恢复 MODE；
 *   传感器故障（imu_fault）时优先保持 MODE 行；
 * - 中央车速：3 倍大字车速（蓝色区 y=17 起）+ 右侧 km/h 单位，整体水平居中；
 * - 中下差速：前/后差速四态两行，居中画在 y=40 / y=49；
 * - 底部中间：正常显示 RPM（四角轮速单位），传感器故障时改为 IMU ERR，
 *   两者互斥，与底部两角轮速同行；
 * - 异常态：清屏只留断开标记，若正在校准/刚完成在框下方 y=54 居中
 *   显示同一校准行；
 * - 开机小页面：IP / 版本 / 配置摘要，供查地址用；第 4 行（y=40）
 *   在校准中/刚完成时优先显示校准行（左对齐 x=0..106），其余行不变。 */
#ifndef UI_RENDER_H
#define UI_RENDER_H

#include <stdbool.h>
#include <stdint.h>

#include "telem_frame.h"

#define UI_FB_W    128
#define UI_FB_H    64
#define UI_FB_SIZE (UI_FB_W * UI_FB_H / 8)

/* 姿态校准状态：NONE 不显示校准行；BUSY 显示进度；OK 显示完成提示 */
typedef enum {
    UI_CALIB_NONE = 0,
    UI_CALIB_BUSY,
    UI_CALIB_OK,
} ui_calib_state_t;

typedef struct {
    ui_calib_state_t state;
    uint8_t pct; /* BUSY 时的进度百分比（0..99） */
} ui_calib_t;

typedef struct {
    bool speed_valid; /* false = 无有效轮，车速显示 "--" */
    float speed_kmh;
    bool mode_valid;
    bool mode_auto;
    telem_phase_t phase[TELEM_DIFF_COUNT];
    bool phase_en[TELEM_DIFF_COUNT];
    /* 舵机指令与两档落点（µs）：手动模式下 phase 恒 idle，锁定与否看落点 */
    bool has_servo_cmd;
    uint16_t diff_target_us[TELEM_DIFF_COUNT];
    uint16_t diff_unlock_us[TELEM_DIFF_COUNT];
    uint16_t diff_lock_us[TELEM_DIFF_COUNT];
    /* 四轮轮速（顺序与 telem_frame 一致：0 左前、1 右前、2 左后、3 右后），
     * 画在屏幕四角；en=false 或 rpm<0 时该角显示 "--" */
    bool wheel_en[TELEM_WHEEL_COUNT];
    float wheel_rpm[TELEM_WHEEL_COUNT];
    /* 姿态传感器（MPU6050/QMC5883P）不在线或读取故障：底部中间改显示
     * IMU ERR，车速与差速区照常显示，不受影响；此时 MODE 行不显示校准 */
    bool imu_fault;
    /* 姿态校准状态：有效且 imu_fault=false 时临时占用 MODE 行 */
    ui_calib_t calib;
} ui_view_t;

typedef struct {
    const char *ip;   /* STA IP，NULL = 尚未拿到 */
    const char *version;
    const char *ap_ssid; /* 配置热点名：手机直连的入口 */
    const char *ap_ip;   /* 配置热点固定地址 */
    float diam_mm;
    uint32_t disconnect_ms;
    ui_calib_t calib; /* 校准中/刚完成时第 4 行改显示校准文案 */
} ui_info_t;

void ui_render_main(const ui_view_t *v, uint8_t fb[UI_FB_SIZE]);
/* calib 为 NULL 或 NONE 时与原断线画面完全一致 */
void ui_render_disconnected(const ui_calib_t *calib, uint8_t fb[UI_FB_SIZE]);
void ui_render_info(const ui_info_t *info, uint8_t fb[UI_FB_SIZE]);

/* 像素读取（宿主机测试用）：越界返回 false */
bool ui_fb_get_pixel(const uint8_t fb[UI_FB_SIZE], int x, int y);

#endif /* UI_RENDER_H */
