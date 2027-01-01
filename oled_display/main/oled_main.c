/* oled_display：OLED 轮速显示子项目入口（需求方案见
 * docs/2026-11-20-OLED轮速显示子项目-需求方案.md）。
 *
 * 分层：
 *   数据接收   feed_ws（WS 遥测帧 → telem_frame_view_t；反向发 IMU 帧）
 *   指标计算   speed_calc + dev_cfg（车速换算，配置模型）
 *   姿态链路   mpu6050/qmc5883p（I2C）→ imu_fusion/attitude（纯 C 解算/校准）
 *              → attitude_link（任务/上行）。主源与磁力计慢修开关都在
 *              components/app_cfg/include/app_cfg.h 里改，不走 menuconfig
 *   显示渲染   ui_render（布局/字形，纯 C）→ ssd1306（I2C 硬件层）
 * 另有 http_portal：配置页 + 姿态 API + OTA（双分区回滚）。
 *
 * 显示任务每 200ms 刷一帧：开机先出信息小页面（IP/版本/配置摘要，
 * 供查地址），随后进主视图；断线判定用遥测帧到达间隔，超阈值清屏出
 * 断开标记，一帧到达立即恢复。 */
#include <string.h>

#include "attitude_link.h"
#include "bench_log.h"
#include "dev_cfg.h"
#include "dev_cfg_store.h"
#include "esp_app_desc.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_system.h"
#include "feed_ws.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "http_portal.h"
#include "net_wifi.h"
#include "nvs_flash.h"
#include "ota_portal.h"
#include "speed_calc.h"
#include "ssd1306.h"
#include "ui_render.h"

static const char *TAG = "oledmain";

#define BOOT_INFO_MS 8000   /* 开机信息小页面停留时长 */
#define DISPLAY_PERIOD_MS 200
#define CAL_OK_HOLD_MS 2000u /* 校准完成提示保持时长 */

static dev_cfg_t s_cfg;
static uint32_t s_calib_ok_until;  /* CAL OK 保持窗口截止时刻 */
static bool s_calib_prev_busy;     /* 上一帧是否处于校准中（测下降沿） */

static void display_task(void *arg)
{
    (void)arg;
    uint32_t boot_until =
        (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS) + BOOT_INFO_MS;
    static uint8_t fb[UI_FB_SIZE];

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(DISPLAY_PERIOD_MS));
        if (ota_portal_busy()) {
            continue; /* 升级写 flash 期间不刷屏，别让 I2C 传输添乱 */
        }
        uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        /* 姿态校准状态：无传感器时 snapshot.calibrating 也可能为 true，
         * 必须用 sensor_ok 门控；calibrating 下降沿且姿态有效时开 2s
         * 的 CAL OK 保持窗口 */
        attitude_snapshot_t as;
        attitude_link_snapshot(&as);
        bool calib_busy = as.sensor_ok && as.calibrating;
        if (!as.sensor_ok) {
            s_calib_ok_until = 0;
        } else if (s_calib_prev_busy && !calib_busy && as.valid) {
            s_calib_ok_until = now + CAL_OK_HOLD_MS;
        }
        s_calib_prev_busy = calib_busy;

        ui_calib_t calib = {.state = UI_CALIB_NONE, .pct = 0};
        if (calib_busy) {
            uint32_t pct = 0;
            if (as.calib_total_ms > 0) {
                pct = (uint32_t)((uint64_t)as.calib_elapsed_ms * 100u /
                                 as.calib_total_ms);
            }
            if (pct > 99) {
                pct = 99;
            }
            calib.state = UI_CALIB_BUSY;
            calib.pct = (uint8_t)pct;
        } else if (as.sensor_ok && now < s_calib_ok_until) {
            calib.state = UI_CALIB_OK;
        }

        if (now < boot_until) {
            char ip[16];
            net_wifi_ip(ip, sizeof(ip));
            const esp_app_desc_t *desc = esp_app_get_description();
            ui_info_t info = {
                .ip = (ip[0] != '\0') ? ip : NULL,
                .version = desc->version,
                .ap_ssid = NET_WIFI_AP_SSID,
                .ap_ip = NET_WIFI_AP_IP,
                .diam_mm = dev_cfg_diam_mm(&s_cfg),
                .disconnect_ms = s_cfg.disconnect_ms,
                .calib = calib,
            };
            ui_render_info(&info, fb);
        } else {
            feed_state_t st;
            feed_ws_snapshot(&st);
            /* 断开判定：连续 disconnect_ms 收不到帧即断开；开机没连上
             * 也走断开画面。恢复无迟滞，一帧到达立即恢复显示。 */
            bool link_ok = st.last_frame_ms != 0 &&
                           (now - st.last_frame_ms) <= s_cfg.disconnect_ms;
            if (!link_ok) {
                ui_render_disconnected(&calib, fb);
            } else {
                speed_calc_in_t in = {
                    .diam_mm = dev_cfg_diam_mm(&s_cfg),
                };
                for (int i = 0; i < SPEED_CALC_WHEELS; i++) {
                    in.valid[i] = st.view.wheel_en[i];
                    in.rpm[i] = st.view.wheel_rpm[i];
                }
                ui_view_t v;
                memset(&v, 0, sizeof(v));
                v.speed_valid = speed_calc_kmh(&in, &v.speed_kmh);
                for (int i = 0; i < TELEM_WHEEL_COUNT; i++) {
                    v.wheel_en[i] = st.view.wheel_en[i];
                    v.wheel_rpm[i] = st.view.wheel_rpm[i];
                }
                v.mode_valid = st.view.has_mode;
                v.mode_auto = st.view.mode_auto;
                v.has_servo_cmd = st.view.has_servo_cmd;
                /* 姿态传感器掉线/读取失败只提示一行，不挡车速与差速显示 */
                v.imu_fault = !as.sensor_ok;
                v.calib = calib;
                for (int i = 0; i < TELEM_DIFF_COUNT; i++) {
                    v.phase[i] = st.view.phase[i];
                    v.phase_en[i] = st.view.phase_en[i];
                    v.diff_target_us[i] = st.view.diff_target_us[i];
                    v.diff_unlock_us[i] = st.view.diff_unlock_us[i];
                    v.diff_lock_us[i] = st.view.diff_lock_us[i];
                }
                ui_render_main(&v, fb);
            }
        }

        esp_err_t e = ssd1306_write_fb(fb);
        if (e != ESP_OK) {
            ESP_LOGW(TAG, "display flush failed: %s", esp_err_to_name(e));
        }
    }
}

void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    /* 远程日志：挂 LittleFS + 装 vprintf 钩子，越早装越能抓到启动日志；
     * 存储挂载失败会降级成只留实时视图，不能挡住整机启动 */
    esp_err_t log_err = bench_log_init();
    if (log_err != ESP_OK) {
        ESP_LOGE(TAG, "bench_log_init failed: %s (remote log disabled)",
                 esp_err_to_name(log_err));
    }
    ESP_ERROR_CHECK(dev_cfg_store_load(&s_cfg));
    ESP_LOGI(TAG, "cfg: ssid=%s uri=%s diam=%.1fmm disc=%ums",
             s_cfg.wifi_ssid,
             s_cfg.server_uri[0] ? s_cfg.server_uri : "(auto: gw)",
             (double)dev_cfg_diam_mm(&s_cfg), (unsigned)s_cfg.disconnect_ms);

    /* 屏不在线不该拖垮整机：WiFi/控制页/姿态照常跑，只是不刷屏 */
    bool display_ok = (ssd1306_init() == ESP_OK);
    if (!display_ok) {
        ESP_LOGE(TAG, "OLED init failed, running headless");
    }
    ESP_ERROR_CHECK(net_wifi_start(&s_cfg));
    ESP_ERROR_CHECK(http_portal_start(&s_cfg));
    ESP_ERROR_CHECK(feed_ws_start(&s_cfg));
    /* 姿态采样：开机自动 3 秒校准，期间上行帧 valid=false，车端舵机回中 */
    ESP_ERROR_CHECK(attitude_link_start());
    /* 恢复 NVS 里持久化的上行方向反转开关 */
    attitude_link_set_invert(s_cfg.att_invert_yaw, s_cfg.att_invert_pitch);

    /* 显示任务：周期刷屏 + 断开判定 */
    if (display_ok &&
        xTaskCreate(display_task, "disp", 4096, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "display task create failed");
    }
}
