/* attitude_link 实现：见头文件注释。
 *
 * 主源与磁力计慢修的关系：
 *   MPU6050 负责跟手（陀螺积分 + 重力修正 pitch），磁力计只以很小的权重把
 *   yaw 往绝对航向拉，压住积分漂移。两者共用同一条 I2C 总线（0x68/0x2C），
 *   磁力计掉线不影响主链，只会退化成纯陀螺积分。
 *
 * 坐标对齐：两条路径的 yaw 都以各自校准姿态为零点，所以第一次拿到两边都
 * 有效的帧时记一个固定偏移（MPU yaw - QMC yaw），之后磁力计值加上偏移再
 * 去修正。重新校准会清掉偏移重新取，避免把旧偏移带进新参考系。 */
#include "attitude_link.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_cfg.h"
#include "attitude.h"
#include "esp_log.h"
#include "feed_ws.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "imu_fusion.h"
#include "mpu6050.h"
#include "qmc5883p.h"

static const char *TAG = "attlink";

#define ATT_RETRY_MS 2000
#define ATT_FAIL_LIMIT 20    /* 连续 20 拍（约 1s）读不到才判传感器掉线 */
#define ATT_STALE_MS 1000    /* 超过 1s 没有新有效帧，姿态判失效，车端回中 */
#define ATT_MAG_HOLD_MS 1000 /* 最近 1s 内修正过才算磁力计在参与 */

/* 配置里只允许三选一，写错在编译期就报出来，别等上板才发现 */
#if (APP_CFG_ATT_SOURCE != APP_CFG_ATT_SRC_MPU6050) && \
    (APP_CFG_ATT_SOURCE != APP_CFG_ATT_SRC_QMC5883P) && \
    (APP_CFG_ATT_SOURCE != APP_CFG_ATT_SRC_AUTO)
#error "APP_CFG_ATT_SOURCE 只能是 APP_CFG_ATT_SRC_MPU6050/QMC5883P/AUTO"
#endif

typedef enum {
    READ_OK = 0,
    READ_NONE, /* 本拍没有新数据/数据退化，沿用上一帧 */
    READ_ERR,  /* 硬件读取失败 */
} read_status_t;

typedef struct {
    bool valid;
    bool calibrating;
    float yaw_deg;
    float pitch_deg;
    float roll_deg;
    float gyro_bias[3];
    uint32_t samples;
    uint32_t calib_elapsed_ms;
    uint32_t calib_total_ms;
} reading_t;

static attitude_t s_qmc;
static imu_fusion_t s_mpu;
static attitude_source_t s_src;
static bool s_sensor_ok;
static SemaphoreHandle_t s_lock;
static attitude_snapshot_t s_snap;
static volatile bool s_calib_req;
static uint32_t s_next_retry_ms;
static uint32_t s_last_ok_ms;
static uint32_t s_fail_count;
static uint32_t s_init_fails;

/* 磁力计作为 MPU 辅助源的状态 */
static bool s_mag_ok;
static uint32_t s_mag_next_ms;
static uint32_t s_mag_fails;
static uint32_t s_mag_init_fails;
static uint32_t s_mag_corr_ms;
static bool s_off_valid;
static float s_off_deg;
static float s_norm_ref;
static bool s_norm_ref_valid;
static bool s_qmc_calib_prev;

static float s_mag_mg[3];
static float s_ref[3];
static float s_accel_g[3];
static float s_gyro_dps[3];
static float s_gyro_bias[3];
static float s_temp_c;

static reading_t s_last_reading;
static bool s_have_last_reading;

static uint32_t now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static float wrap180(float a)
{
    while (a > 180.0f) {
        a -= 360.0f;
    }
    while (a < -180.0f) {
        a += 360.0f;
    }
    return a;
}

static const char *source_name(attitude_source_t s)
{
    switch (s) {
    case ATTITUDE_SOURCE_MPU6050:
        return "MPU6050";
    case ATTITUDE_SOURCE_QMC5883P:
        return "QMC5883P";
    default:
        return "none";
    }
}

static void snapshot_put(const attitude_snapshot_t *s)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap = *s;
    xSemaphoreGive(s_lock);
}

void attitude_link_snapshot(attitude_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_snap;
    xSemaphoreGive(s_lock);
}

void attitude_link_request_calib(void)
{
    s_calib_req = true;
}

static void clear_raw(void)
{
    memset(s_mag_mg, 0, sizeof(s_mag_mg));
    memset(s_ref, 0, sizeof(s_ref));
    memset(s_accel_g, 0, sizeof(s_accel_g));
    memset(s_gyro_dps, 0, sizeof(s_gyro_dps));
    memset(s_gyro_bias, 0, sizeof(s_gyro_bias));
    s_temp_c = 0.0f;
}

static void init_qmc_state(uint32_t t)
{
    s_off_valid = false;
    s_norm_ref_valid = false;
    s_qmc_calib_prev = false;
    attitude_init(&s_qmc, t, ATTITUDE_LINK_CALIB_MS);
}

static bool init_mpu_primary(uint32_t t)
{
    if (mpu6050_init() != ESP_OK) {
        return false;
    }
    s_src = ATTITUDE_SOURCE_MPU6050;
    s_sensor_ok = true;
    s_fail_count = 0;
    s_init_fails = 0;
    s_last_ok_ms = 0;
    s_have_last_reading = false;
    clear_raw();
    imu_fusion_init(&s_mpu, t, ATTITUDE_LINK_CALIB_MS);
    ESP_LOGI(TAG, "MPU6050 上线，开始 3 秒初始校准");
    return true;
}

static bool init_qmc_primary(uint32_t t)
{
    if (qmc5883p_init() != ESP_OK) {
        return false;
    }
    s_src = ATTITUDE_SOURCE_QMC5883P;
    s_sensor_ok = true;
    s_fail_count = 0;
    s_init_fails = 0;
    s_last_ok_ms = 0;
    s_have_last_reading = false;
    clear_raw();
    init_qmc_state(t);
    ESP_LOGI(TAG, "QMC5883P 上线，开始 3 秒初始校准");
    return true;
}

/* 按 app_cfg.h 的 APP_CFG_ATT_SOURCE 选主源；AUTO 是 MPU 失败才退 QMC。
 * 这里写成运行时判断而不是 #if，让两条驱动路径始终有引用、不产生未使用告警，
 * 常量条件编译期就会被折叠掉。 */
static bool try_init_primary(uint32_t t)
{
    if (APP_CFG_ATT_SOURCE != APP_CFG_ATT_SRC_QMC5883P && init_mpu_primary(t)) {
        return true;
    }
    if (APP_CFG_ATT_SOURCE == APP_CFG_ATT_SRC_MPU6050) {
        return false;
    }
    return init_qmc_primary(t);
}

static bool mag_assist_wanted(void)
{
    return APP_CFG_ATT_MAG_FUSION && s_src == ATTITUDE_SOURCE_MPU6050;
}

static void mag_assist_stop(void)
{
    if (s_mag_ok) {
        qmc5883p_deinit();
    }
    s_mag_ok = false;
    s_mag_fails = 0;
    s_off_valid = false;
    s_norm_ref_valid = false;
    s_qmc_calib_prev = false;
    s_mag_corr_ms = 0;
}

static void mag_assist_try(uint32_t t)
{
    if (!mag_assist_wanted() || s_mag_ok || t < s_mag_next_ms) {
        return;
    }
    if (qmc5883p_init() == ESP_OK) {
        s_mag_ok = true;
        s_mag_fails = 0;
        s_mag_init_fails = 0;
        init_qmc_state(t);
        ESP_LOGI(TAG, "磁力计上线，3 秒参考校准后开始慢修 yaw");
        return;
    }
    s_mag_init_fails++;
    s_mag_next_ms = t + APP_CFG_ATT_MAG_RETRY_MS;
    if (s_mag_init_fails == 1 || (s_mag_init_fails % 6) == 0) {
        ESP_LOGW(TAG, "磁力计未接入（第 %u 次尝试），yaw 暂只靠陀螺积分",
                 (unsigned)s_mag_init_fails);
    }
}

static read_status_t read_mpu(uint32_t t, reading_t *r)
{
    float gyro[3];
    float accel[3];
    float temp = 0.0f;
    if (mpu6050_read(gyro, accel, &temp) != ESP_OK) {
        return READ_ERR;
    }
    memcpy(s_gyro_dps, gyro, sizeof(s_gyro_dps));
    memcpy(s_accel_g, accel, sizeof(s_accel_g));
    s_temp_c = temp;

    imu_fusion_out_t o;
    if (!imu_fusion_update(&s_mpu, t, gyro, accel, &o)) {
        return READ_NONE;
    }
    r->valid = o.valid;
    r->calibrating = o.calibrating;
    r->yaw_deg = o.yaw_deg;
    r->pitch_deg = o.pitch_deg;
    r->roll_deg = o.roll_deg;
    memcpy(r->gyro_bias, o.gyro_bias, sizeof(r->gyro_bias));
    memcpy(s_gyro_bias, o.gyro_bias, sizeof(s_gyro_bias));
    r->samples = o.samples;
    r->calib_elapsed_ms = o.calib_elapsed_ms;
    r->calib_total_ms = o.calib_total_ms;
    return READ_OK;
}

/* 读一帧磁场并解算；主源和辅助源共用，原始值同步进快照用的静态缓存 */
static read_status_t poll_qmc(uint32_t t, attitude_out_t *o)
{
    int16_t raw[3];
    esp_err_t e = qmc5883p_read(raw);
    if (e == ESP_ERR_NOT_FINISHED || e == ESP_ERR_INVALID_STATE) {
        /* 没到下一帧，或磁场溢出：不是总线坏了，沿用上一帧 */
        return READ_NONE;
    }
    if (e != ESP_OK) {
        return READ_ERR;
    }
    float mag[3];
    for (int i = 0; i < 3; i++) {
        mag[i] = (float)raw[i] / (QMC5883P_LSB_PER_G / 1000.0f); /* mG */
        s_mag_mg[i] = mag[i];
    }
    if (!attitude_update(&s_qmc, t, mag, o)) {
        return READ_NONE;
    }
    memcpy(s_ref, o->ref, sizeof(s_ref));
    return READ_OK;
}

static read_status_t read_qmc(uint32_t t, reading_t *r)
{
    attitude_out_t o;
    read_status_t st = poll_qmc(t, &o);
    if (st != READ_OK) {
        return st;
    }
    r->valid = o.valid;
    r->calibrating = o.calibrating;
    r->yaw_deg = o.yaw_deg;
    r->pitch_deg = o.pitch_deg;
    r->roll_deg = 0.0f;
    r->samples = o.samples;
    r->calib_elapsed_ms = o.calib_elapsed_ms;
    r->calib_total_ms = o.calib_total_ms;
    return READ_OK;
}

/* 磁力计慢修：主源每拍调用一次。磁干扰或校准中整拍跳过，只做减法不做加法 */
static void mag_assist_step(uint32_t t, const reading_t *mpu_r)
{
    attitude_out_t o;
    read_status_t st = poll_qmc(t, &o);
    if (st == READ_ERR) {
        if (++s_mag_fails >= ATT_FAIL_LIMIT) {
            ESP_LOGW(TAG, "磁力计连续读取失败，暂停修正并重试");
            mag_assist_stop();
            s_mag_next_ms = t + APP_CFG_ATT_MAG_RETRY_MS;
        }
        return;
    }
    if (st != READ_OK) {
        return;
    }
    s_mag_fails = 0;

    /* 校准窗口里顺手记下磁场模长，作为"有没有被干扰"的基准 */
    if (o.calibrating) {
        if (s_norm_ref_valid) {
            s_norm_ref += 0.05f * (o.mag_norm - s_norm_ref);
        } else {
            s_norm_ref = o.mag_norm;
        }
        s_norm_ref_valid = true;
        s_qmc_calib_prev = true;
        return;
    }
    if (s_qmc_calib_prev) {
        s_qmc_calib_prev = false;
        s_off_valid = false; /* 参考换了，航向偏移重新取 */
    }
    if (!o.valid || !mpu_r->valid || mpu_r->calibrating) {
        return;
    }
    if (!s_norm_ref_valid) {
        s_norm_ref = o.mag_norm;
        s_norm_ref_valid = true;
    }
    if (s_norm_ref > 1.0f &&
        fabsf(o.mag_norm - s_norm_ref) >
            s_norm_ref * (APP_CFG_ATT_MAG_DEV_PCT / 100.0f)) {
        return; /* 磁场被电机/舵机电流带偏，这拍不修 */
    }
    if (!s_off_valid) {
        s_off_deg = wrap180(mpu_r->yaw_deg - o.yaw_deg);
        s_off_valid = true;
        ESP_LOGI(TAG, "磁力计航向对齐：偏移 %.1f°", (double)s_off_deg);
    }
    imu_fusion_set_heading(&s_mpu, wrap180(o.yaw_deg + s_off_deg),
                          APP_CFG_ATT_MAG_WEIGHT);
    s_mag_corr_ms = t;
}

static void send_imu_frame(const attitude_snapshot_t *s)
{
    char json[224];
    int n = snprintf(json, sizeof(json),
                     "{\"type\":\"imu\",\"ver\":%d,\"t\":%lu,"
                     "\"yaw\":%.2f,\"pitch\":%.2f,\"valid\":%s,"
                     "\"calibrating\":%s,\"mag\":[%.1f,%.1f,%.1f]}",
                     TELEM_IMU_CONTRACT_VER,
                     (unsigned long)now_ms(), (double)s->yaw_deg,
                     (double)s->pitch_deg, s->valid ? "true" : "false",
                     s->calibrating ? "true" : "false",
                     (double)s->mag[0], (double)s->mag[1], (double)s->mag[2]);
    if (n <= 0 || (size_t)n >= sizeof(json)) {
        return;
    }
    /* 没连上车端时直接丢：车端开机本来就是中立位，等连上再跟姿态 */
    (void)feed_ws_send_text(json, (size_t)n);
}

static void publish_and_send(uint32_t t, const reading_t *r, attitude_source_t src,
                             bool calibrating, uint32_t calib_elapsed,
                             uint32_t calib_total)
{
    attitude_snapshot_t s;
    memset(&s, 0, sizeof(s));
    s.source = s_sensor_ok ? src : ATTITUDE_SOURCE_NONE;
    s.sensor_ok = s_sensor_ok && src != ATTITUDE_SOURCE_NONE;
    s.valid = s.sensor_ok && r != NULL && r->valid;
    s.calibrating = calibrating;
    s.calib_elapsed_ms = calib_elapsed;
    s.calib_total_ms = calib_total;
    if (r != NULL) {
        s.yaw_deg = r->yaw_deg;
        s.pitch_deg = r->pitch_deg;
        s.roll_deg = r->roll_deg;
        s.samples = r->samples;
    }
    s.mag_fusion = s.source == ATTITUDE_SOURCE_MPU6050 && s_mag_ok &&
                   s_mag_corr_ms != 0 && (t - s_mag_corr_ms) < ATT_MAG_HOLD_MS;
    if (s.source == ATTITUDE_SOURCE_MPU6050) {
        memcpy(s.accel_g, s_accel_g, sizeof(s.accel_g));
        memcpy(s.gyro_dps, s_gyro_dps, sizeof(s.gyro_dps));
        memcpy(s.gyro_bias, s_gyro_bias, sizeof(s.gyro_bias));
        s.temp_c = s_temp_c;
        if (s.mag_fusion) {
            /* 磁力计在辅助 MPU：磁场也一并给出，页面能看干扰 */
            memcpy(s.mag, s_mag_mg, sizeof(s.mag));
            s.mag_norm = sqrtf(s_mag_mg[0] * s_mag_mg[0] +
                               s_mag_mg[1] * s_mag_mg[1] +
                               s_mag_mg[2] * s_mag_mg[2]);
        }
    } else if (s.source == ATTITUDE_SOURCE_QMC5883P) {
        memcpy(s.mag, s_mag_mg, sizeof(s.mag));
        memcpy(s.ref, s_ref, sizeof(s.ref));
        s.mag_norm = sqrtf(s_mag_mg[0] * s_mag_mg[0] +
                           s_mag_mg[1] * s_mag_mg[1] +
                           s_mag_mg[2] * s_mag_mg[2]);
    }
    s.age_ms = (s_last_ok_ms == 0) ? 0 : (t - s_last_ok_ms);
    /* 数据陈旧兜底：传感器卡住/总线半死时，别让舵机停在最后一个角度上 */
    if (s.valid && s.age_ms > ATT_STALE_MS) {
        s.valid = false;
    }
    snapshot_put(&s);
    send_imu_frame(&s);
}

static void attitude_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(ATTITUDE_LINK_PERIOD_MS));
        uint32_t t = now_ms();

        if (!s_sensor_ok) {
            if (t >= s_next_retry_ms) {
                if (try_init_primary(t)) {
                    /* 初始化成功，落到下面的采样流程 */
                } else {
                    if (s_init_fails == 0 || (s_init_fails % 10) == 0) {
                        ESP_LOGW(TAG, "未检测到 MPU6050/QMC5883P，%dms 后重试",
                                 ATT_RETRY_MS);
                    }
                    s_init_fails++;
                    s_next_retry_ms = t + ATT_RETRY_MS;
                }
            }
            if (!s_sensor_ok) {
                publish_and_send(t, NULL, ATTITUDE_SOURCE_NONE, true, 0,
                                 ATTITUDE_LINK_CALIB_MS);
                continue;
            }
        }

        /* MPU 主源时把磁力计挂上做慢修；没接只是少一路修正，不影响主链 */
        if (s_src == ATTITUDE_SOURCE_MPU6050) {
            mag_assist_try(t);
        }

        if (s_calib_req) {
            s_calib_req = false;
            if (s_src == ATTITUDE_SOURCE_MPU6050) {
                imu_fusion_begin_calib(&s_mpu, t);
                if (s_mag_ok) {
                    init_qmc_state(t); /* 两路同时重校，偏移重新对齐 */
                }
            } else {
                attitude_begin_calib(&s_qmc, t);
            }
            s_have_last_reading = false;
            ESP_LOGI(TAG, "手动校准开始（%s%s）", source_name(s_src),
                     s_mag_ok ? " + 磁力计" : "");
        }

        read_status_t st;
        reading_t r;
        memset(&r, 0, sizeof(r));
        if (s_src == ATTITUDE_SOURCE_MPU6050) {
            st = read_mpu(t, &r);
        } else {
            st = read_qmc(t, &r);
        }

        if (st == READ_OK) {
            s_fail_count = 0;
            s_last_ok_ms = t;
            s_last_reading = r;
            s_have_last_reading = true;
        } else if (st == READ_ERR) {
            if (++s_fail_count >= ATT_FAIL_LIMIT) {
                ESP_LOGE(TAG, "%s 连续读取失败，转重试", source_name(s_src));
                if (s_src == ATTITUDE_SOURCE_MPU6050) {
                    mpu6050_deinit();
                } else {
                    qmc5883p_deinit();
                }
                mag_assist_stop();
                s_sensor_ok = false;
                s_src = ATTITUDE_SOURCE_NONE;
                s_have_last_reading = false;
                s_next_retry_ms = t + ATT_RETRY_MS;
                publish_and_send(t, NULL, ATTITUDE_SOURCE_NONE, true, 0,
                                 ATTITUDE_LINK_CALIB_MS);
                continue;
            }
        }

        const reading_t *rp = s_have_last_reading ? &s_last_reading : NULL;
        if (rp != NULL && s_src == ATTITUDE_SOURCE_MPU6050 && s_mag_ok) {
            mag_assist_step(t, rp);
        }

        bool calibrating = false;
        uint32_t total = ATTITUDE_LINK_CALIB_MS;
        uint32_t elapsed = 0;
        if (s_src == ATTITUDE_SOURCE_MPU6050) {
            calibrating = s_mpu.calibrating;
            total = s_mpu.calib_ms;
            if (calibrating) {
                uint32_t e = t - s_mpu.calib_start_ms;
                elapsed = e > total ? total : e;
            }
        } else {
            calibrating = s_qmc.calibrating;
            total = s_qmc.calib_ms;
            if (calibrating) {
                uint32_t e = t - s_qmc.calib_start_ms;
                elapsed = e > total ? total : e;
            }
        }
        publish_and_send(t, rp, s_src, calibrating, elapsed, total);
    }
}

esp_err_t attitude_link_start(void)
{
    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }
    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.source = ATTITUDE_SOURCE_NONE;
    s_snap.calibrating = true;
    s_snap.calib_total_ms = ATTITUDE_LINK_CALIB_MS;
    if (xTaskCreate(attitude_task, "attitude", 4096, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
