/* feed_ws：WebSocket 遥测收发（IDF 依赖，不宿主机测）。
 * 连车端（或模拟脚本）的 /ws 端点收下行遥测帧，解析成 telem_frame_view_t；
 * 二期同一条连接反向发送 C3 → 车端的 IMU 姿态帧（文本 JSON）。 */
#ifndef FEED_WS_H
#define FEED_WS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dev_cfg.h"
#include "esp_err.h"
#include "telem_frame.h"

typedef struct {
    bool ws_connected;
    uint32_t last_frame_ms; /* 最后一帧到达时刻（tick ms），0 = 还没收到过 */
    telem_frame_view_t view;
} feed_state_t;

/* 启动接收任务：等拿到 IP 后建 WS 连接，断线自动重连（重连退避自愈，
 * 车端重启/OTA 几十秒也不需要人工干预） */
esp_err_t feed_ws_start(const dev_cfg_t *cfg);

/* 状态快照拷贝（显示任务读，WS 任务写，内部互斥） */
void feed_ws_snapshot(feed_state_t *out);

/* 上行发送一帧 IMU 文本（姿态任务调用）。未连上/发送失败返回错误，
 * 调用方忽略即可——车端有超时回中兜底。 */
esp_err_t feed_ws_send_text(const char *text, size_t len);

#endif /* FEED_WS_H */
