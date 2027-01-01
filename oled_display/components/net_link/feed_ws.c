/* feed_ws 实现：见头文件注释。 */
#include "feed_ws.h"

#include <stdio.h>
#include <string.h>

#include "app_cfg.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_websocket_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "net_wifi.h"

static const char *TAG = "feedws";

static dev_cfg_t s_cfg;
static esp_websocket_client_handle_t s_client;
static SemaphoreHandle_t s_lock;
static feed_state_t s_state;

static void snapshot_set(const feed_state_t *st)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_state = *st;
    xSemaphoreGive(s_lock);
}

void feed_ws_snapshot(feed_state_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_state;
    xSemaphoreGive(s_lock);
}

esp_err_t feed_ws_send_text(const char *text, size_t len)
{
    if (s_client == NULL || text == NULL || len == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_state.ws_connected) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 3s：esp_websocket_client 一旦 transport_poll_write 超时就会 abort 整条
     * 连接并重连 2s，日志里表现为 `Error transport_poll_write(0)` +
     * `Reconnect after 2000 ms`。C3 APSTA 在手机下载日志/车端推相机预览时
     * STA 发送缓冲会被占满 1-3s，100ms 超时会把瞬时拥塞放大成反复断链；
     * 这里让发送等缓冲排空，att_tx 阻塞期间不会补发旧帧。 */
    int sent = esp_websocket_client_send_text(s_client, text, (int)len,
                                              pdMS_TO_TICKS(3000));
    return sent < 0 ? ESP_FAIL : ESP_OK;
}

static const char *phase_name(telem_phase_t p)
{
    switch (p) {
    case TELEM_PHASE_IDLE:
        return "idle";
    case TELEM_PHASE_PENDING_SYNC:
        return "pend";
    case TELEM_PHASE_PROBE:
        return "probe";
    case TELEM_PHASE_LOCKED:
        return "lock";
    default:
        return "unk";
    }
}

/* 周期性打印 S3 下行遥测摘要（周期见 app_cfg.h 的 APP_CFG_LOG_PERIOD_MS）。
 * 完整遥测帧约 2KB，日志单行上限 224B 放不下，这里只打 C3 关心的字段：
 * 四轮 rpm/使能、差速模式与两路差速目标，以及两路自控舵机（云台）
 * 目标/当前脉宽和到位标志。 */
static void log_rx_frame(const telem_frame_view_t *v)
{
    static uint32_t last_ms;
    if (APP_CFG_LOG_PERIOD_MS == 0) {
        return;
    }
    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if ((int32_t)(now - last_ms) < (int32_t)APP_CFG_LOG_PERIOD_MS) {
        return;
    }
    last_ms = now;

    char auto_s[48] = "none";
    if (v->has_servo_auto) {
        snprintf(auto_s, sizeof(auto_s), "%u/%.0f/%d,%u/%.0f/%d",
                 (unsigned)v->auto_target_us[0], (double)v->auto_cur_us[0],
                 v->auto_reached[0] ? 1 : 0,
                 (unsigned)v->auto_target_us[1], (double)v->auto_cur_us[1],
                 v->auto_reached[1] ? 1 : 0);
    }
    const char *mode = v->has_mode ? (v->mode_auto ? "auto" : "manual") : "none";
    ESP_LOGI(TAG,
             "rx wheel=[%.1f,%.1f,%.1f,%.1f] en=[%d,%d,%d,%d] mode=%s "
             "diff=[%s:%u,%s:%u] auto=[%s]",
             (double)v->wheel_rpm[0], (double)v->wheel_rpm[1],
             (double)v->wheel_rpm[2], (double)v->wheel_rpm[3],
             v->wheel_en[0] ? 1 : 0, v->wheel_en[1] ? 1 : 0,
             v->wheel_en[2] ? 1 : 0, v->wheel_en[3] ? 1 : 0, mode,
             phase_name(v->phase[0]), (unsigned)v->diff_target_us[0],
             phase_name(v->phase[1]), (unsigned)v->diff_target_us[1], auto_s);
}

static void ws_event_handler(void *arg, esp_event_base_t base,
                             int32_t id, void *data)
{
    (void)arg;
    (void)base;
    feed_state_t st;
    feed_ws_snapshot(&st);

    switch (id) {
    case WEBSOCKET_EVENT_CONNECTED:
        ESP_LOGI(TAG, "ws connected");
        st.ws_connected = true;
        break;
    case WEBSOCKET_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "ws disconnected");
        st.ws_connected = false;
        break;
    case WEBSOCKET_EVENT_DATA: {
        esp_websocket_event_data_t *ev = (esp_websocket_event_data_t *)data;
        /* 车端单帧就是完整 JSON（最大约 3KB），分片到达按拼好再解析 */
        static char frame[4096];
        if (ev->payload_offset + ev->data_len > (int)sizeof(frame)) {
            break; /* 超长帧丢弃：契约外的东西不值得为它拼包 */
        }
        memcpy(frame + ev->payload_offset, ev->data_ptr, ev->data_len);
        if (ev->payload_offset + ev->data_len < ev->payload_len) {
            break; /* 还没拼完整帧 */
        }
        telem_frame_view_t view;
        if (telem_frame_parse(frame, ev->payload_len, &view)) {
            st.view = view;
            st.last_frame_ms =
                (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
            log_rx_frame(&view);
        }
        break;
    }
    default:
        return;
    }
    snapshot_set(&st);
}

static void feed_task(void *arg)
{
    (void)arg;
    /* 等 IP：验证时连电脑热点、车上连 wheel-bench，顺序无关 */
    while (!net_wifi_got_ip()) {
        vTaskDelay(pdMS_TO_TICKS(200));
    }

    char uri[96];
    if (s_cfg.server_uri[0] != '\0') {
        snprintf(uri, sizeof(uri), "%s", s_cfg.server_uri);
    } else {
        /* 自动定位服务端 = DHCP 网关：车端 AP 网关是 192.168.4.1，
         * 电脑热点的网关就是跑模拟脚本的电脑 */
        char gw[16];
        net_wifi_gw(gw, sizeof(gw));
        snprintf(uri, sizeof(uri), "ws://%s/ws", gw);
    }
    ESP_LOGI(TAG, "ws feed uri: %s", uri);

    esp_websocket_client_config_t cc = {
        .uri = uri,
        /* 车端帧最大约 3KB，默认 1KB 缓冲会截断整帧 */
        .buffer_size = 4096,
        .task_stack = 6144,
        .reconnect_timeout_ms = 2000, /* 车端重启/OTA 后自动重连自愈 */
        /* 2s：半帧阻塞读最多把 ws task 卡这么久；5s 会让重连/状态机在弱网
         * 下长时间不响应，且 C3 单核上看起来像整体卡顿 */
        .network_timeout_ms = 2000,
    };
    s_client = esp_websocket_client_init(&cc);
    if (s_client == NULL) {
        ESP_LOGE(TAG, "ws client init failed");
        vTaskDelete(NULL);
        return;
    }
    esp_websocket_register_events(s_client, WEBSOCKET_EVENT_ANY,
                                  ws_event_handler, NULL);
    if (esp_websocket_client_start(s_client) != ESP_OK) {
        ESP_LOGE(TAG, "ws client start failed");
    }
    vTaskDelete(NULL); /* 后续生命周期全由 ws 客户端内部任务接管 */
}

esp_err_t feed_ws_start(const dev_cfg_t *cfg)
{
    if (cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_cfg = *cfg;
    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }
    /* 5120：本地任务只做一次连接建立，栈需求不大 */
    BaseType_t ok = xTaskCreate(feed_task, "ws_feed", 5120, NULL, 5, NULL);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
