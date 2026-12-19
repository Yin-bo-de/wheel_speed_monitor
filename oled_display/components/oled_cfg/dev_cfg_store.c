/* dev_cfg_store 实现：见头文件注释。 */
#include "dev_cfg_store.h"

#include <stdio.h>
#include <string.h>

#include "app_cfg.h"
#include "esp_check.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "devcfg";
static const char *NS = "oledcfg";

/* 编译期默认值集中在 app_cfg.h；NVS 里存过配置后仍以 NVS 为准 */
static void apply_defaults(dev_cfg_t *c)
{
    dev_cfg_defaults(c);
    c->diam_x10 = APP_CFG_DIAM_X10;
    c->disconnect_ms = APP_CFG_DISCONNECT_MS;
    snprintf(c->wifi_ssid, sizeof(c->wifi_ssid), "%s", APP_CFG_WIFI_SSID);
    snprintf(c->wifi_pass, sizeof(c->wifi_pass), "%s", APP_CFG_WIFI_PASS);
}

esp_err_t dev_cfg_store_load(dev_cfg_t *c)
{
    if (c == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    apply_defaults(c);

    nvs_handle_t h;
    esp_err_t e = nvs_open(NS, NVS_READONLY, &h);
    if (e == ESP_OK) {
        /* 读不到就用上面已填好的默认值，长度参数会被带回实际长度 */
        size_t len = sizeof(c->wifi_ssid);
        (void)nvs_get_str(h, "ssid", c->wifi_ssid, &len);
        len = sizeof(c->wifi_pass);
        (void)nvs_get_str(h, "pass", c->wifi_pass, &len);
        len = sizeof(c->server_uri);
        if (nvs_get_str(h, "uri", c->server_uri, &len) != ESP_OK) {
            c->server_uri[0] = '\0'; /* 空 = 自动取网关 */
        }
        (void)nvs_get_u32(h, "diam_x10", &c->diam_x10);
        (void)nvs_get_u32(h, "disc_ms", &c->disconnect_ms);
        /* 读不到保持默认 false；用 uint8_t 临时变量，nvs_get_u8 只认 u8 */
        uint8_t inv = 0;
        if (nvs_get_u8(h, "inv_yaw", &inv) == ESP_OK) {
            c->att_invert_yaw = (inv != 0);
        }
        inv = 0;
        if (nvs_get_u8(h, "inv_pitch", &inv) == ESP_OK) {
            c->att_invert_pitch = (inv != 0);
        }
        nvs_close(h);
    }

    /* NVS 里的值也可能是旧版本写坏的：校验兜底，坏值回落默认 */
    if (dev_cfg_validate(c) != ESP_OK) {
        ESP_LOGW(TAG, "NVS 配置不合法，回落默认值");
        apply_defaults(c);
    }
    return ESP_OK;
}

esp_err_t dev_cfg_store_save(const dev_cfg_t *c)
{
    ESP_RETURN_ON_ERROR(dev_cfg_validate(c), TAG, "validate");
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NS, NVS_READWRITE, &h), TAG, "nvs open");
    esp_err_t e = ESP_OK;
    if (e == ESP_OK) {
        e = nvs_set_str(h, "ssid", c->wifi_ssid);
    }
    if (e == ESP_OK) {
        e = nvs_set_str(h, "pass", c->wifi_pass);
    }
    if (e == ESP_OK) {
        e = nvs_set_str(h, "uri", c->server_uri);
    }
    if (e == ESP_OK) {
        e = nvs_set_u32(h, "diam_x10", c->diam_x10);
    }
    if (e == ESP_OK) {
        e = nvs_set_u32(h, "disc_ms", c->disconnect_ms);
    }
    if (e == ESP_OK) {
        e = nvs_set_u8(h, "inv_yaw", (uint8_t)(c->att_invert_yaw ? 1 : 0));
    }
    if (e == ESP_OK) {
        e = nvs_set_u8(h, "inv_pitch", (uint8_t)(c->att_invert_pitch ? 1 : 0));
    }
    if (e == ESP_OK) {
        e = nvs_commit(h);
    }
    nvs_close(h);
    return e;
}

uint32_t dev_cfg_store_next_boot_seq(void)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) != ESP_OK) {
        return 0; /* 读不到就从头计数，只影响未对时文件的排序 */
    }
    uint32_t seq = 0;
    nvs_get_u32(h, "bootseq", &seq);
    seq++;
    if (nvs_set_u32(h, "bootseq", seq) != ESP_OK || nvs_commit(h) != ESP_OK) {
        nvs_close(h);
        return 0;
    }
    nvs_close(h);
    return seq;
}
