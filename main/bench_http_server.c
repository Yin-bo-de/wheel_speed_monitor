/* bench_http_server 实现：见头文件注释。 */
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bench_cam.h"
#include "bench_cam_stream.h"
#include "bench_http_server.h"
#include "bench_log.h"
#include "bench_ota.h"
#include "bench_track.h"
#include "config_store.h"
#include "track_ref.h"
#include "wheel_bench.h"
#include "wheel_config.h"

static const char *TAG = "benchhttp";

/* 内嵌 index.html（EMBED_FILES）：符号 basename 为 index.html → _binary_index_html_* */
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[] asm("_binary_index_html_end");

/* 按值持有上下文，不存调用方指针：ctx 若是 app_main 的栈变量，函数返回后
 * 栈帧即被回收，此后 httpd 任务再解引用就是读已释放内存（表现为
 * xSemaphoreTake 拿到垃圾句柄、assert pxQueue->uxItemSize == 0）。 */
static bench_server_ctx_t s_ctx;
static httpd_handle_t s_server_handle; /* 广播时直接用，不动态获取 */

/* 最新遥测帧快照（ws_push_task 写入；/api/status 读取） */
static char s_last_frame[3072];
static size_t s_last_frame_len;
static uint32_t s_last_seq;
static SemaphoreHandle_t s_frame_mutex;

/* WS 客户端表：fd 数组（单 WS /ws），0 空槽 */
#define WS_CLIENT_MAX 4

/* 单条 WS 命令上限。v2 舵机全字段配置约 400B，256 不够 */
#define WS_CMD_MAX 1024
static int s_ws_clients[WS_CLIENT_MAX];
static SemaphoreHandle_t s_clients_mutex;

/* ---- 静态页 ---- */

static esp_err_t handle_index(httpd_req_t *req)
{
    size_t len = (size_t)(index_html_end - index_html_start);
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_status(req, "200 OK");
    /* 直接回写内嵌文件（体小，无需 chunk） */
    return httpd_resp_send(req, (const char *)index_html_start, len);
}

/* ---- /api/status 兜底 ---- */

static esp_err_t handle_api_status(httpd_req_t *req)
{
    char buf[3072];
    size_t len = 0;
    uint32_t seq = 0;
    if (s_frame_mutex != NULL && xSemaphoreTake(s_frame_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
        len = s_last_frame_len;
        seq = s_last_seq;
        memcpy(buf, s_last_frame, len);
        xSemaphoreGive(s_frame_mutex);
    } else {
        len = 0;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_status(req, "200 OK");
    if (len < (size_t)snprintf(buf, sizeof(buf), "{\"seq\":%lu,\"error\":\"no frame\"}", (unsigned long)seq)) {
        len = (size_t)snprintf(buf, sizeof(buf), "{\"seq\":%lu}", (unsigned long)seq);
    }
    return httpd_resp_send(req, buf, (len ? len : 1));
}

/* ---- WebSocket 客户端管理：注册/注销 ---- */

static void ws_client_register(int fd)
{
    if (xSemaphoreTake(s_clients_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return;
    }
    for (int i = 0; i < WS_CLIENT_MAX; i++) {
        if (s_ws_clients[i] == 0) {
            s_ws_clients[i] = fd;
            break;
        }
    }
    xSemaphoreGive(s_clients_mutex);
}

static void ws_client_unregister(int fd)
{
    if (xSemaphoreTake(s_clients_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return;
    }
    bool any_left = false;
    for (int i = 0; i < WS_CLIENT_MAX; i++) {
        if (s_ws_clients[i] == fd) {
            s_ws_clients[i] = 0;
        }
        if (s_ws_clients[i] != 0) {
            any_left = true;
        }
    }
    xSemaphoreGive(s_clients_mutex);
    /* 断开此前是静默的：页面掉线后只表现为"设置点了没反应"，日志里
     * 看不出连接何时掉的，排查只能靠猜。留一行好对上时间线。 */
    ESP_LOGW(TAG, "WS client disconnected fd=%d", fd);

    /* 最后一个控制页面掉线：按预览不可见处理，开始 30 秒计时。
     * 多页面时只要还有一个 WS 在，就不动相机状态。 */
    if (!any_left) {
        bench_cam_on_ws_disconnect();
    }
}

/* ---- 命令处理（在 httpd 上下文） ---- */

static esp_err_t handle_set_cfg(const char *payload)
{
    /* 解析 JSON：magnets/diam_mm/alpha/en/sim/sim_rpm/debounce_ms/gear_ratio */
    /* 使用 cJSON 解析 */
    cJSON *root = cJSON_Parse(payload);
    if (root == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t result = ESP_OK;
    const char *err_msg = NULL;

    cfg_params_t *cfg = s_ctx.cfg;
    xSemaphoreTake(s_ctx.cfg_mutex, portMAX_DELAY);

    cfg_params_t next = *cfg;
    bool changed = false;
    /* 只有轮速相关字段变了才重铺采集器基准；相机/舵机/遥控配置不该
     * 顺手把四轮基线清一遍，否则点一下叠加勾选就会闪一下转速。 */
    bool wheel_cfg_changed = false;

    cJSON *j;
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "magnets"))) {
        if (cJSON_IsNumber(j)) {
            next.magnets = (uint32_t)j->valueint;
            if (cfg_params_validate(&next, "magnets") != ESP_OK) {
                err_msg = "magnets out of range";
                result = ESP_ERR_INVALID_ARG;
                goto done;
            }
            changed = true;
            wheel_cfg_changed = true;
        }
    }
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "diam_mm"))) {
        if (cJSON_IsNumber(j)) {
            next.wheel_diam_mm = (uint32_t)j->valueint;
            if (cfg_params_validate(&next, "diam_mm") != ESP_OK) {
                err_msg = "diam_mm out of range";
                result = ESP_ERR_INVALID_ARG;
                goto done;
            }
            changed = true;
            wheel_cfg_changed = true;
        }
    }
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "alpha"))) {
        if (cJSON_IsNumber(j)) {
            next.alpha = (float)j->valuedouble;
            if (cfg_params_validate(&next, "alpha") != ESP_OK) {
                err_msg = "alpha out of range";
                result = ESP_ERR_INVALID_ARG;
                goto done;
            }
            changed = true;
            wheel_cfg_changed = true;
        }
    }
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "en"))) {
        if (cJSON_IsArray(j)) {
            for (int i = 0; i < WHEEL_COUNT; i++) {
                if (i < cJSON_GetArraySize(j)) {
                    cJSON *item = cJSON_GetArrayItem(j, i);
                    if (cJSON_IsBool(item)) {
                        next.wheel_enabled[i] = cJSON_IsTrue(item);
                    }
                }
            }
            changed = true;
            wheel_cfg_changed = true;
        }
    }
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "debounce_ms"))) {
        if (cJSON_IsNumber(j)) {
            next.debounce_ms = (uint32_t)j->valueint;
            if (cfg_params_validate(&next, "debounce_ms") != ESP_OK) {
                err_msg = "debounce_ms out of range";
                result = ESP_ERR_INVALID_ARG;
                goto done;
            }
            changed = true;
            wheel_cfg_changed = true;
        }
    }
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "sim"))) {
        if (cJSON_IsBool(j)) {
            next.sim_on = cJSON_IsTrue(j);
            changed = true;
            wheel_cfg_changed = true;
        }
    }
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "sim_rpm"))) {
        if (cJSON_IsArray(j)) {
            for (int i = 0; i < WHEEL_COUNT; i++) {
                if (i < cJSON_GetArraySize(j)) {
                    cJSON *item = cJSON_GetArrayItem(j, i);
                    if (cJSON_IsNumber(item)) {
                        next.sim_rpm[i] = (float)item->valuedouble;
                    }
                }
            }
            changed = true;
            wheel_cfg_changed = true;
        }
    }
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "gear_ratio"))) {
        if (cJSON_IsArray(j)) {
            for (int i = 0; i < WHEEL_COUNT; i++) {
                if (i < cJSON_GetArraySize(j)) {
                    cJSON *item = cJSON_GetArrayItem(j, i);
                    if (cJSON_IsNumber(item)) {
                        next.gear_ratio[i] = (float)item->valuedouble;
                    }
                }
            }
            if (cfg_params_validate(&next, "gear_ratio") != ESP_OK) {
                err_msg = "gear_ratio out of range";
                result = ESP_ERR_INVALID_ARG;
                goto done;
            }
            changed = true;
            wheel_cfg_changed = true;
        }
    }

    /* ---- v2：差速舵机与锁定策略 ----
     * 这些字段形态一致、数量多，用三个局部宏收掉样板：
     * 取字段 → 赋值 → 逐字段校验（含跨字段约束）→ 置 changed，
     * 任一不合法即整条命令拒绝，与上面 v1 各字段同一语义。 */
#define TRY_U32(field, member)                                                            \
    do {                                                                                  \
        if ((j = cJSON_GetObjectItemCaseSensitive(root, field)) != NULL &&                \
            cJSON_IsNumber(j)) {                                                          \
            next.member = (uint32_t)j->valueint;                                          \
            if (cfg_params_validate(&next, field) != ESP_OK) {                            \
                err_msg = field " out of range";                                          \
                result = ESP_ERR_INVALID_ARG;                                             \
                goto done;                                                                \
            }                                                                             \
            changed = true;                                                               \
        }                                                                                 \
    } while (0)

#define TRY_F32(field, member)                                                            \
    do {                                                                                  \
        if ((j = cJSON_GetObjectItemCaseSensitive(root, field)) != NULL &&                \
            cJSON_IsNumber(j)) {                                                          \
            next.member = (float)j->valuedouble;                                          \
            if (cfg_params_validate(&next, field) != ESP_OK) {                            \
                err_msg = field " out of range";                                          \
                result = ESP_ERR_INVALID_ARG;                                             \
                goto done;                                                                \
            }                                                                             \
            changed = true;                                                               \
        }                                                                                 \
    } while (0)

#define TRY_BOOLS(field, member, count)                                                   \
    do {                                                                                  \
        if ((j = cJSON_GetObjectItemCaseSensitive(root, field)) != NULL &&                \
            cJSON_IsArray(j)) {                                                           \
            for (int k_ = 0; k_ < (count); k_++) {                                        \
                if (k_ < cJSON_GetArraySize(j)) {                                         \
                    cJSON *it_ = cJSON_GetArrayItem(j, k_);                               \
                    if (cJSON_IsBool(it_)) {                                              \
                        next.member[k_] = cJSON_IsTrue(it_);                              \
                    }                                                                     \
                }                                                                         \
            }                                                                             \
            changed = true;                                                               \
        }                                                                                 \
    } while (0)

/* 单字节字段：先判值域再截断，否则 256 会被截成 0 蒙混过校验。 */
#define TRY_U8(field, member)                                                             \
    do {                                                                                  \
        if ((j = cJSON_GetObjectItemCaseSensitive(root, field)) != NULL &&                \
            cJSON_IsNumber(j)) {                                                          \
            long v_ = (long)j->valuedouble;                                               \
            if (v_ < 0 || v_ > 255) {                                                     \
                err_msg = field " out of range";                                          \
                result = ESP_ERR_INVALID_ARG;                                             \
                goto done;                                                                \
            }                                                                             \
            next.member = (uint8_t)v_;                                                    \
            if (cfg_params_validate(&next, field) != ESP_OK) {                            \
                err_msg = field " out of range";                                          \
                result = ESP_ERR_INVALID_ARG;                                             \
                goto done;                                                                \
            }                                                                             \
            changed = true;                                                               \
        }                                                                                 \
    } while (0)

    /* 数字数组：全部元素落进 next 后一次性校验（逐元素判边界，见 config_params）。
     * 与 TRY_U32 一样，任一元素不合法即整条命令拒绝。 */
#define TRY_U32_ARRAY(field, member, count)                                               \
    do {                                                                                  \
        if ((j = cJSON_GetObjectItemCaseSensitive(root, field)) != NULL &&                \
            cJSON_IsArray(j)) {                                                           \
            for (int k_ = 0; k_ < (count); k_++) {                                        \
                if (k_ < cJSON_GetArraySize(j)) {                                         \
                    cJSON *it_ = cJSON_GetArrayItem(j, k_);                               \
                    if (cJSON_IsNumber(it_)) {                                            \
                        next.member[k_] = (uint32_t)it_->valueint;                        \
                    }                                                                     \
                }                                                                         \
            }                                                                             \
            if (cfg_params_validate(&next, field) != ESP_OK) {                            \
                err_msg = field " out of range";                                          \
                result = ESP_ERR_INVALID_ARG;                                             \
                goto done;                                                                \
            }                                                                             \
            changed = true;                                                               \
        }                                                                                 \
    } while (0)

    TRY_BOOLS("servo_en", servo_en, CFG_SERVO_COUNT);

    if ((j = cJSON_GetObjectItemCaseSensitive(root, "servo_sim")) != NULL && cJSON_IsBool(j)) {
        next.servo_sim = cJSON_IsTrue(j);
        changed = true;
    }

    /* 模式用可读字符串传，服务端转成枚举；非法取值整条拒绝 */
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "servo_mode")) != NULL &&
        j->valuestring != NULL) {
        if (strcmp(j->valuestring, "manual") == 0) {
            next.servo_mode = CFG_SERVO_MODE_MANUAL;
        } else if (strcmp(j->valuestring, "auto") == 0) {
            next.servo_mode = CFG_SERVO_MODE_AUTO;
        } else {
            err_msg = "servo_mode invalid";
            result = ESP_ERR_INVALID_ARG;
            goto done;
        }
        changed = true;
    }

    /* 三组脉宽都是每通道数组：前后轴各自一组 */
    TRY_U32_ARRAY("servo_unlock_us", servo_unlock_us, CFG_SERVO_COUNT);
    TRY_U32_ARRAY("servo_lock_us", servo_lock_us, CFG_SERVO_COUNT);
    TRY_U32_ARRAY("servo_manual_us", servo_manual_us, CFG_SERVO_COUNT);

    TRY_F32("slip_engage_ratio", slip_engage_ratio);
    TRY_F32("slip_min_rpm", slip_min_rpm);
    TRY_U32("slip_confirm_ms", slip_confirm_ms);
    TRY_U32("lock_hold_ms", lock_hold_ms);
    TRY_U32("lock_hold_max_ms", lock_hold_max_ms);
    TRY_U32("probe_window_ms", probe_window_ms);
    TRY_U32("servo_sim_speed_us_s", servo_sim_speed_us_s);

    /* ---- v7：打牙防护双闸门（manual_gate_enable 为 bool，走 cJSON 布尔分支） ---- */
    TRY_F32("lock_max_speed_rpm", lock_max_speed_rpm);
    TRY_F32("lock_max_delta_rpm", lock_max_delta_rpm);
    TRY_U32("lock_sync_stable_ms", lock_sync_stable_ms);
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "manual_gate_enable")) != NULL &&
        cJSON_IsBool(j)) {
        next.manual_gate_enable = cJSON_IsTrue(j);
        changed = true;
    }

    /* ---- v9：两路自控舵机（J10/J11） ---- */
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "servo_auto_sim")) != NULL &&
        cJSON_IsBool(j)) {
        next.servo_auto_sim = cJSON_IsTrue(j);
        changed = true;
    }
    TRY_BOOLS("servo_auto_invert", servo_auto_invert, CFG_SERVO_AUTO_COUNT);
    TRY_U32_ARRAY("servo_auto_neutral_us", servo_auto_neutral_us, CFG_SERVO_AUTO_COUNT);

    /* ---- v4：遥控输入（验证台注入三路模拟脉宽） ---- */
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "rc_sim")) != NULL && cJSON_IsBool(j)) {
        next.rc_sim = cJSON_IsTrue(j);
        changed = true;
    }
    TRY_U32_ARRAY("rc_sim_us", rc_sim_us, CFG_RC_CH_COUNT);

    /* ---- v5：摄像头 ----
     * 策略和分辨率用可读字符串传，与 servo_mode 同一套命令行习惯；
     * 画质/帧率/叠加位图是数字。任一字段非法整条命令拒绝。 */
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "cam_policy")) != NULL &&
        j->valuestring != NULL) {
        if (strcmp(j->valuestring, "off") == 0) {
            next.cam_policy = CFG_CAM_POLICY_OFF;
        } else if (strcmp(j->valuestring, "on_demand") == 0) {
            next.cam_policy = CFG_CAM_POLICY_ON_DEMAND;
        } else if (strcmp(j->valuestring, "always") == 0) {
            next.cam_policy = CFG_CAM_POLICY_ALWAYS;
        } else {
            err_msg = "cam_policy invalid";
            result = ESP_ERR_INVALID_ARG;
            goto done;
        }
        if (cfg_params_validate(&next, "cam_policy") != ESP_OK) {
            err_msg = "cam_policy out of range";
            result = ESP_ERR_INVALID_ARG;
            goto done;
        }
        changed = true;
    }
    if ((j = cJSON_GetObjectItemCaseSensitive(root, "cam_res")) != NULL &&
        j->valuestring != NULL) {
        if (strcmp(j->valuestring, "qvga") == 0) {
            next.cam_res = CFG_CAM_RES_QVGA;
        } else if (strcmp(j->valuestring, "vga") == 0) {
            next.cam_res = CFG_CAM_RES_VGA;
        } else if (strcmp(j->valuestring, "svga") == 0) {
            next.cam_res = CFG_CAM_RES_SVGA;
        } else {
            err_msg = "cam_res invalid";
            result = ESP_ERR_INVALID_ARG;
            goto done;
        }
        if (cfg_params_validate(&next, "cam_res") != ESP_OK) {
            err_msg = "cam_res out of range";
            result = ESP_ERR_INVALID_ARG;
            goto done;
        }
        changed = true;
    }
    TRY_U32("cam_quality", cam_quality);
    TRY_U32("cam_fps_cap", cam_fps_cap);
    TRY_U32("overlay_mask", overlay_mask);

    /* ---- v10：物体跟随（云台跟随来源 + 跟踪/控制参数） ---- */
    TRY_U8("auto_src", auto_src);
    TRY_F32("track_fov_deg", track_fov_deg);
    TRY_F32("track_kp", track_kp);
    TRY_F32("track_kd", track_kd);
    TRY_F32("track_max_rate", track_max_rate);
    TRY_F32("track_deadband_px", track_deadband_px);
    TRY_F32("track_score_thr", track_score_thr);
    TRY_F32("track_ncc_thr", track_ncc_thr);
    TRY_F32("track_hist_thr", track_hist_thr);
    TRY_U8("track_stream_div", track_stream_div);

#undef TRY_U32
#undef TRY_F32
#undef TRY_BOOLS
#undef TRY_U8
#undef TRY_U32_ARRAY

    if (changed) {
        *cfg = next;
        config_store_save(cfg);
        if (wheel_cfg_changed) {
            wheel_bench_apply_config(cfg); /* main 层应用采集器配置 */
        }
        (void)WHEEL_SAMPLE_MS;
    }

done:
    xSemaphoreGive(s_ctx.cfg_mutex);
    cJSON_Delete(root);
    if (err_msg) {
        ESP_LOGE(TAG, "set_cfg rejected: %s", err_msg);
    }
    return result;
}

static void handle_reset_counts(void)
{
    xSemaphoreTake(s_ctx.cfg_mutex, portMAX_DELAY);
    for (int i = 0; i < WHEEL_COUNT; i++) {
        wheel_chan_reset_counts(&s_ctx.units[i].chan);
    }
    xSemaphoreGive(s_ctx.cfg_mutex);
}

/* track_cmd：start/stop 只改 auto_src 并落 NVS（与 set_cfg 走同一条应用路径，
 * track 任务下一轮自己读配置切档）；clear 清参考图与缩略图，tracker 回 IDLE。 */
static void handle_track_cmd(const char *cmd)
{
    if (strcmp(cmd, "clear") == 0) {
        bench_track_ref_clear();
        return;
    }

    uint8_t src;
    if (strcmp(cmd, "start") == 0) {
        src = CFG_AUTO_SRC_TRACK;
    } else if (strcmp(cmd, "stop") == 0) {
        src = CFG_AUTO_SRC_IMU;
    } else {
        ESP_LOGW(TAG, "track_cmd unknown cmd: %s", cmd);
        return;
    }

    xSemaphoreTake(s_ctx.cfg_mutex, portMAX_DELAY);
    cfg_params_t next = *s_ctx.cfg;
    next.auto_src = src;
    if (cfg_params_validate(&next, "auto_src") == ESP_OK) {
        *s_ctx.cfg = next;
        config_store_save(s_ctx.cfg);
    }
    xSemaphoreGive(s_ctx.cfg_mutex);
    ESP_LOGI(TAG, "track_cmd %s -> auto_src=%u", cmd, (unsigned)src);
}

/* ---- 参考图上传 / 缩略图 ---- */

/* 两种结局都是 HTTP 200：页面只看 ok 字段，报错文本随 err 带回去。 */
static esp_err_t track_ref_reply(httpd_req_t *req, bool ok, const char *err,
                                 uint16_t w, uint16_t h, float distinct)
{
    char buf[160];
    int n;
    if (ok) {
        n = snprintf(buf, sizeof(buf), "{\"ok\":true,\"w\":%u,\"h\":%u,\"distinct\":%.3f}",
                     (unsigned)w, (unsigned)h, (double)distinct);
    } else {
        n = snprintf(buf, sizeof(buf), "{\"ok\":false,\"err\":\"%s\"}",
                     err != NULL ? err : "rejected");
    }
    if (n < 0) {
        n = 0;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_status(req, "200 OK");
    return httpd_resp_send(req, buf, (size_t)n);
}

/* POST /api/track/ref?w=<W>&h=<H>：body 是 W*H*2 字节 RGB565 小端原始像素。 */
static esp_err_t handle_track_ref_post(httpd_req_t *req)
{
    char qry[64];
    char val[16];
    if (httpd_req_get_url_query_str(req, qry, sizeof(qry)) != ESP_OK ||
        httpd_query_key_value(qry, "w", val, sizeof(val)) != ESP_OK) {
        return track_ref_reply(req, false, "w/h required", 0, 0, 0.0f);
    }
    long wl = strtol(val, NULL, 10);
    if (httpd_query_key_value(qry, "h", val, sizeof(val)) != ESP_OK) {
        return track_ref_reply(req, false, "w/h required", 0, 0, 0.0f);
    }
    long hl = strtol(val, NULL, 10);

    if (wl < TRACK_REF_MIN_W || wl > TRACK_REF_MAX_W ||
        hl < TRACK_REF_MIN_H || hl > TRACK_REF_MAX_H) {
        return track_ref_reply(req, false, "size out of range", 0, 0, 0.0f);
    }
    uint16_t w = (uint16_t)wl;
    uint16_t h = (uint16_t)hl;
    size_t need = (size_t)w * (size_t)h * 2u; /* 上限 96*96*2 = 18432 */
    if ((size_t)req->content_len != need) {
        return track_ref_reply(req, false, "body size mismatch", 0, 0, 0.0f);
    }

    uint8_t *px = heap_caps_malloc(need, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (px == NULL) {
        return track_ref_reply(req, false, "no memory", 0, 0, 0.0f);
    }

    size_t got = 0;
    int timeouts = 0;
    const char *fail = NULL;
    while (got < need) {
        int r = httpd_req_recv(req, (char *)px + got, need - got);
        if (r == HTTPD_SOCK_ERR_TIMEOUT) {
            if (++timeouts > 5) {
                fail = "receive timeout";
                break;
            }
            continue;
        }
        if (r <= 0) {
            fail = "receive failed";
            break;
        }
        timeouts = 0;
        got += (size_t)r;
    }
    if (fail == NULL && got != need) {
        fail = "incomplete upload";
    }
    if (fail != NULL) {
        heap_caps_free(px);
        return track_ref_reply(req, false, fail, 0, 0, 0.0f);
    }

    track_ref_t ref;
    esp_err_t e = track_ref_build(px, w, h, &ref);
    if (e != ESP_OK) {
        heap_caps_free(px);
        return track_ref_reply(req, false, "bad image", 0, 0, 0.0f);
    }
    if (ref.distinct < TRACK_REF_MIN_DISTINCT) {
        heap_caps_free(px);
        ESP_LOGW(TAG, "参考图判别力不足 %.2f", (double)ref.distinct);
        return track_ref_reply(req, false, "distinct too low", w, h, ref.distinct);
    }

    /* 缩略图与 ctx 落地都交给 bench_track：ctx 归 track 任务所有，
     * 跨任务直接调 track_set_ref 会和正在跑的 track_process 抢同一块状态。 */
    e = bench_track_ref_commit(px, w, h, &ref);
    heap_caps_free(px);
    if (e != ESP_OK) {
        return track_ref_reply(req, false, "store failed", 0, 0, 0.0f);
    }
    return track_ref_reply(req, true, NULL, w, h, ref.distinct);
}

/* GET /api/track/ref.jpg：设备上的参考图缩略图；没有参考图回 404。 */
static esp_err_t handle_track_ref_jpg(httpd_req_t *req)
{
    const uint8_t *jpg = NULL;
    size_t len = 0;
    if (!bench_track_ref_jpeg(&jpg, &len) || jpg == NULL || len == 0) {
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no reference");
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)jpg, len);
}

/* WS 处理（is_websocket=true 注册）：握手后每次收帧调用。
 * req->method == HTTP_GET 表示握手完成（客户端刚连上），此时注册 fd 到广播表；
 * 其余是数据帧，解析文本命令（与官方 ws_echo_server 生命周期一致）。 */
static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        int fd = httpd_req_to_sockfd(req);
        ws_client_register(fd);
        ESP_LOGI(TAG, "WS client connected fd=%d", fd);
        return ESP_OK;
    }

    httpd_ws_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.type = HTTPD_WS_TYPE_TEXT;
    /* 先取长度 */
    esp_err_t ret = httpd_ws_recv_frame(req, &frame, 0);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ws recv len failed: %d", ret);
        return ESP_FAIL;
    }
    /* 1024：v2 舵机全字段配置命令约 400B，旧的 256B 上限会把 set_cfg 整条丢掉 */
    if (frame.len > WS_CMD_MAX) {
        ESP_LOGW(TAG, "ws frame too large: %u > %d", (unsigned)frame.len, WS_CMD_MAX);
        return ESP_ERR_INVALID_ARG; /* 过大丢弃 */
    }
    char payload[WS_CMD_MAX + 1];
    frame.payload = (uint8_t *)payload;
    ret = httpd_ws_recv_frame(req, &frame, WS_CMD_MAX);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ws recv body failed: %d (len=%u)", ret, (unsigned)frame.len);
        return ESP_FAIL;
    }
    payload[frame.len] = '\0';

    /* 命令路由 */
    cJSON *root = cJSON_Parse(payload);
    if (root == NULL) {
        ESP_LOGW(TAG, "bad ws json");
        return ESP_OK;
    }
    cJSON *jtype = cJSON_GetObjectItem(root, "type");
    /* 姿态帧 20Hz 连续到达，不能按普通命令逐帧打日志（会把车端日志刷爆） */
    bool is_imu = jtype != NULL && jtype->valuestring != NULL &&
                  strcmp(jtype->valuestring, "imu") == 0;
    if (!is_imu) {
        ESP_LOGI(TAG, "WS frame: %s", payload);
    }
    if (jtype != NULL && jtype->valuestring != NULL) {
        if (is_imu) {
            telem_imu_view_t imu;
            if (telem_imu_parse(payload, strlen(payload), &imu)) {
                imu.rx_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
                wheel_bench_set_imu(&imu);
            }
        } else if (strcmp(jtype->valuestring, "set_cfg") == 0) {
            handle_set_cfg(payload);
        } else if (strcmp(jtype->valuestring, "reset_counts") == 0) {
            handle_reset_counts();
        } else if (strcmp(jtype->valuestring, "cam_preview") == 0) {
            /* 只改运行时预览状态，不写 NVS；相机启动与否由流/快照请求决定。 */
            cJSON *ja = cJSON_GetObjectItemCaseSensitive(root, "active");
            if (cJSON_IsBool(ja)) {
                bench_cam_set_preview(cJSON_IsTrue(ja));
            }
        } else if (strcmp(jtype->valuestring, "log_clock") == 0) {
            /* 浏览器对时：设备无 NTP，控制台页面连上即补墙钟 */
            cJSON *jts = cJSON_GetObjectItemCaseSensitive(root, "ts");
            if (cJSON_IsNumber(jts)) {
                bench_log_clock_sync((int64_t)jts->valuedouble);
            }
        } else if (strcmp(jtype->valuestring, "get_cfg") == 0) {
            /* cfg 由遥测帧携带，无需专门回包 */
        } else if (strcmp(jtype->valuestring, "track_cmd") == 0) {
            cJSON *jcmd = cJSON_GetObjectItemCaseSensitive(root, "cmd");
            if (jcmd != NULL && jcmd->valuestring != NULL) {
                handle_track_cmd(jcmd->valuestring);
            }
        }
    }
    cJSON_Delete(root);
    return ESP_OK;
}

/* ---- 广播（ws_push_task 调用） ---- */

void bench_http_server_broadcast(const char *frame, size_t len, uint32_t seq)
{
    /* 更新最新帧快照（供 /api/status）。帧缓冲扩容到 3072 后仍留一道
     * 边界检查：将来采集器再长字段，也不会把静态快照写穿。 */
    size_t copy_len = len < sizeof(s_last_frame) ? len : sizeof(s_last_frame);
    if (s_frame_mutex != NULL && xSemaphoreTake(s_frame_mutex, pdMS_TO_TICKS(500)) == pdTRUE) {
        memcpy(s_last_frame, frame, copy_len);
        s_last_frame_len = copy_len;
        s_last_seq = seq;
        xSemaphoreGive(s_frame_mutex);
    }

    /* 拷贝客户端表后解锁再发送（不在锁内做网络 IO） */
    int clients[WS_CLIENT_MAX];
    if (xSemaphoreTake(s_clients_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return;
    }
    memcpy(clients, s_ws_clients, sizeof(clients));
    xSemaphoreGive(s_clients_mutex);

    httpd_handle_t hd = s_server_handle;
    if (hd == NULL) {
        return;
    }
    for (int i = 0; i < WS_CLIENT_MAX; i++) {
        int fd = clients[i];
        if (fd == 0) {
            continue;
        }
        /* 会话仍健康？ */
        httpd_ws_client_info_t info = httpd_ws_get_fd_info(hd, fd);
        if (info == HTTPD_WS_CLIENT_INVALID) {
            ws_client_unregister(fd);
            continue;
        }
        httpd_ws_frame_t wf = {
            .type = HTTPD_WS_TYPE_TEXT,
            .payload = (uint8_t *)frame,
            .len = (size_t)len,
        };
        if (httpd_ws_send_frame_async(hd, fd, &wf) != ESP_OK) {
            ws_client_unregister(fd); /* 发送失败，剔除 */
        }
    }
}

esp_err_t bench_http_server_start(const bench_server_ctx_t *ctx)
{
    /* mutex 必须在广播任务可能运行前就创建：
     * app_main 先 start（创建 mutex + httpd）再启动 ws_push_task，否则
     * 任务先跑会 xSemaphoreTake(NULL) 触发 assert（LoadProhibited 属于次生）。
     * 若想彻底解耦，可改由 app_main 预先创建并传入；此处按调用顺序保证。 */
    if (ctx == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    s_ctx = *ctx; /* 按值拷贝：调用方的 ctx 可以随其栈帧消亡，httpd 不受影响 */
    s_frame_mutex = xSemaphoreCreateMutex();
    s_clients_mutex = xSemaphoreCreateMutex();
    memset(s_ws_clients, 0, sizeof(s_ws_clients));

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = WHEEL_HTTPD_STACK;
    cfg.core_id = WHEEL_HTTPD_CORE;
    /* 默认只有 8 个 URI 槽位：页面 4 + 相机 2 + OTA 3 + 日志 3 + 跟踪 2 = 14，
     * 扩到 16 留余量（CLAUDE.md：注册失败会启动即 abort）。 */
    cfg.max_uri_handlers = 16;
    /* 4 个 WS + 1 个 MJPEG + 页面/快照/临时连接；默认 7 在满员时会把
     * 新连接挤掉，lwIP 侧已经给了 16 个 socket。 */
    cfg.max_open_sockets = 10;
    cfg.send_wait_timeout = 5;
    cfg.lru_purge_enable = true;
    cfg.uri_match_fn = httpd_uri_match_wildcard;

    httpd_handle_t hd;
    ESP_RETURN_ON_ERROR(httpd_start(&hd, &cfg), TAG, "err");
    s_server_handle = hd; /* 供 ws_push_task 广播用（此前漏赋值导致广播空转） */

    httpd_uri_t uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = handle_index,
        .user_ctx = NULL,
    };
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(hd, &uri), TAG, "err");

    uri.uri = "/index.html";
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(hd, &uri), TAG, "err");

    /* handler 必须显式重设：uri 结构体是从上一项改的，漏设会继续用 handle_index，
     * /api/status 就返回 HTML，前端 2 秒兜底轮询永远拿不到 JSON */
    uri.uri = "/api/status";
    uri.handler = handle_api_status;
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(hd, &uri), TAG, "err");

    uri.uri = "/ws";
    uri.method = HTTP_GET;
    uri.handler = ws_handler;
    uri.is_websocket = true;
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(hd, &uri), TAG, "err");

    /* /cam/stream 与 /cam/snapshot 在这里注册；流发送任务也一并起来。 */
    ESP_RETURN_ON_ERROR(bench_cam_stream_start(hd), TAG, "camera endpoints");

    /* OTA 端点：上传在 httpd 任务里同步执行，不新增任务。 */
    ESP_RETURN_ON_ERROR(bench_ota_start(hd), TAG, "ota endpoints");

    /* 日志端点：live/list/file（bench_log 钩子在 app_main 里已装好）。 */
    ESP_RETURN_ON_ERROR(bench_log_start(hd), TAG, "log endpoints");

    /* 物体跟随端点：参考图上传（POST）与设备上的缩略图（GET）。 */
    uri.uri = "/api/track/ref";
    uri.method = HTTP_POST;
    uri.handler = handle_track_ref_post;
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(hd, &uri), TAG, "track ref endpoint");

    uri.uri = "/api/track/ref.jpg";
    uri.method = HTTP_GET;
    uri.handler = handle_track_ref_jpg;
    ESP_RETURN_ON_ERROR(httpd_register_uri_handler(hd, &uri), TAG, "track thumb endpoint");

    ESP_LOGI(TAG, "httpd up; page http://%s/", WHEEL_AP_IP);
    return ESP_OK;
}
