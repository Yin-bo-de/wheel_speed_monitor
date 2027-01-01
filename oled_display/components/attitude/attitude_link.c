/* attitude_link 实现：见头文件注释。
 *
 * 主源与磁力计慢修的关系：
 *   MPU6050 负责跟手（100Hz 陀螺积分 + 重力修正 pitch/roll），磁力计只以很小
 *   的权重把 yaw 往绝对航向拉，压住积分漂移。两者共用同一条 I2C 总线
 *   （0x68/0x2C），磁力计掉线不影响主链，只会退化成纯陀螺积分。
 *
 * 为什么磁力计只在停稳时修正：
 *   磁力计路径有低通 + 角度平滑（合计约 0.2s 滞后），转动中修正会一直把 yaw
 *   往回拖，表现就是"不跟手"、停下来后还会继续爬；另外磁场受干扰时航向会
 *   偏，停稳时若偏差超过门限也整拍跳过，不让磁力计把好好的陀螺航向带跑。
 *
 * 采样与发送分离：
 *   采样任务按 100Hz 积分（匹配 MPU6050 的输出率），WS 发送拆到独立任务、
 *   25Hz 发最新快照。esp_websocket_client_send_text 在链路拥塞时最多阻塞到
 *   发送超时，放在采样循环里会把积分拖出缺口（丢角度、漂移、卡顿）。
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
#include "dev_cfg.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "feed_ws.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "imu_fusion.h"
#include "mpu6050.h"
#include "qmc5883p.h"

static const char *TAG = "attlink";

#define ATT_RETRY_MS 2000
#define ATT_FAIL_HOLD_MS 1000 /* 连续 1s 读不到才判传感器掉线 */
#define ATT_STALE_MS 1000     /* 超过 1s 没有新有效帧，姿态判失效，车端回中 */
#define ATT_QMC_PERIOD_MS 50  /* QMC5883P 轮询节拍：attitude.c 滤波系数按 50ms 标定 */
#define ATT_MAG_FAIL_LIMIT (ATT_FAIL_HOLD_MS / ATT_QMC_PERIOD_MS)
/* WS 姿态帧 25Hz：车端 sampler 是 50ms(20Hz) 采样，50Hz 上行多出的帧车端
 * 根本不读，只会更快填满 C3 的 TCP 发送缓冲（LWIP_TCP_SND_BUF=5760B，
 * 50Hz×120B≈6KB/s 约 1s 就满），链路一抖动就触发发送超时断链。 */
#define ATT_TX_PERIOD_MS 40

/* 磁力计慢修门控：角速度残差低于此值并连续保持 QUIET_HOLD_MS 才修正，
 * 等磁力计自身的低通滞后跟上，转动中不拖 yaw；修之前再核对磁航向与陀螺
 * 航向的偏差，超过 MAX_ERR_DEG 视为异常，整拍跳过。
 * 磁航向用 attitude_mag_yaw_deg() 以 MPU 的俯仰/横滚做倾角补偿，不再用
 * 单向量二自由度解算（倾斜时会跳镜像分支，且 QMC 模块装反时符号相反）。 */
#define ATT_MAG_QUIET_DPS 3.0f
#define ATT_MAG_QUIET_HOLD_MS 300
#define ATT_MAG_MAX_ERR_DEG 45.0f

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
static bool s_invert_yaw;
static bool s_invert_pitch;
static volatile bool s_calib_req;
static uint32_t s_next_retry_ms;
static uint32_t s_last_ok_ms;
static uint32_t s_fail_since_ms;
static uint32_t s_init_fails;

/* 磁力计作为 MPU 辅助源的状态 */
static bool s_mag_ok;
static uint32_t s_mag_next_ms;
static uint32_t s_mag_fails;
static uint32_t s_mag_init_fails;
static bool s_mag_quiet;
static uint32_t s_mag_quiet_since_ms;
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

/* 用微秒定时器取毫秒：FreeRTOS tick 是 10ms，直接拿它算 dt 在 100Hz 采样下
 * 分辨率太粗，esp_timer 是 1ms（积分误差校验靠真实经过时间） */
static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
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

/* 周期性打印姿态解算结果（yaw/pitch/roll + 陀螺/磁场原始量），周期见
 * app_cfg.h 的 APP_CFG_LOG_PERIOD_MS。在采样任务里调用，取上一拍发布的快照，
 * 传感器未就绪的 continue 路径也能照常打出（source=none/valid=0）。 */
static void log_attitude_periodic(uint32_t t)
{
    static uint32_t last_ms;
    if (APP_CFG_LOG_PERIOD_MS == 0 ||
        (int32_t)(t - last_ms) < (int32_t)APP_CFG_LOG_PERIOD_MS) {
        return;
    }
    last_ms = t;
    attitude_snapshot_t s;
    attitude_link_snapshot(&s);
    ESP_LOGI(TAG,
             "att src=%s yaw=%.1f pitch=%.1f roll=%.1f valid=%d cal=%d "
             "gyro=[%.1f,%.1f,%.1f] bias=[%.1f,%.1f,%.1f] "
             "mag=[%.1f,%.1f,%.1f]",
             source_name(s.source), (double)s.yaw_deg, (double)s.pitch_deg,
             (double)s.roll_deg, s.valid ? 1 : 0, s.calibrating ? 1 : 0,
             (double)s.gyro_dps[0], (double)s.gyro_dps[1], (double)s.gyro_dps[2],
             (double)s.gyro_bias[0], (double)s.gyro_bias[1], (double)s.gyro_bias[2],
             (double)s.mag[0], (double)s.mag[1], (double)s.mag[2]);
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

void attitude_link_set_invert(bool invert_yaw, bool invert_pitch)
{
    if (s_lock == NULL) {
        s_invert_yaw = invert_yaw;
        s_invert_pitch = invert_pitch;
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_invert_yaw = invert_yaw;
    s_invert_pitch = invert_pitch;
    xSemaphoreGive(s_lock);
}

void attitude_link_get_invert(bool *invert_yaw, bool *invert_pitch)
{
    bool y = false;
    bool p = false;
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        y = s_invert_yaw;
        p = s_invert_pitch;
        xSemaphoreGive(s_lock);
    } else {
        y = s_invert_yaw;
        p = s_invert_pitch;
    }
    if (invert_yaw != NULL) {
        *invert_yaw = y;
    }
    if (invert_pitch != NULL) {
        *invert_pitch = p;
    }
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
    s_mag_quiet = false;
    s_mag_quiet_since_ms = 0;
    attitude_init(&s_qmc, t, ATTITUDE_LINK_CALIB_MS);
}

static bool init_mpu_primary(uint32_t t)
{
    if (mpu6050_init() != ESP_OK) {
        return false;
    }
    s_src = ATTITUDE_SOURCE_MPU6050;
    s_sensor_ok = true;
    s_fail_since_ms = 0;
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
    s_fail_since_ms = 0;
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
    s_mag_quiet = false;
    s_mag_quiet_since_ms = 0;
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
        ESP_LOGI(TAG, "磁力计上线，3 秒参考校准后开始慢修 yaw（仅停稳时）");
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

/* 停稳判定：角速度残差低于门限并连续保持一段时间，才允许磁力计修正 */
static bool mag_quiet_ok(uint32_t t)
{
    float gx = s_gyro_dps[0] - s_gyro_bias[0];
    float gy = s_gyro_dps[1] - s_gyro_bias[1];
    float gz = s_gyro_dps[2] - s_gyro_bias[2];
    float rate = sqrtf(gx * gx + gy * gy + gz * gz);
    if (rate > ATT_MAG_QUIET_DPS) {
        s_mag_quiet = false;
        return false;
    }
    if (!s_mag_quiet) {
        s_mag_quiet = true;
        s_mag_quiet_since_ms = t;
        return false;
    }
    return (uint32_t)(t - s_mag_quiet_since_ms) >= ATT_MAG_QUIET_HOLD_MS;
}

/* 磁力计慢修：主源每 50ms 调用一次。磁干扰、停稳门控不满足或校准中整拍跳过 */
static void mag_assist_step(uint32_t t, const reading_t *mpu_r)
{
    attitude_out_t o;
    read_status_t st = poll_qmc(t, &o);
    if (st == READ_ERR) {
        if (++s_mag_fails >= ATT_MAG_FAIL_LIMIT) {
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
    if (!mag_quiet_ok(t)) {
        return; /* 在转动或刚停下：磁力计的滞后会把 yaw 往回拖，不修 */
    }
    /* MPU 提供倾角，磁场只解 yaw：避免单向量解算在倾斜时跳镜像分支 */
    float mag_yaw = attitude_mag_yaw_deg(o.ref, o.mag, mpu_r->pitch_deg,
                                         mpu_r->roll_deg);
    if (!s_off_valid) {
        s_off_deg = wrap180(mpu_r->yaw_deg - mag_yaw);
        s_off_valid = true;
        ESP_LOGI(TAG, "磁力计航向对齐：偏移 %.1f°", (double)s_off_deg);
    }
    float heading = wrap180(mag_yaw + s_off_deg);
    float err = wrap180(heading - mpu_r->yaw_deg);
    if (fabsf(err) > ATT_MAG_MAX_ERR_DEG) {
        return; /* 偏差过大：磁场干扰或安装/标定异常，别把 yaw 带跑 */
    }
    imu_fusion_set_heading(&s_mpu, heading, APP_CFG_ATT_MAG_WEIGHT);
}

static void send_imu_frame(const attitude_snapshot_t *s, bool invert_yaw,
                           bool invert_pitch)
{
    /* 只在局部副本上取反，快照里的原始角给 /api/attitude 与 3D 模型用 */
    float yaw = s->yaw_deg;
    float pitch = s->pitch_deg;
    dev_cfg_invert_dir(invert_yaw, invert_pitch, &yaw, &pitch);
    char json[224];
    int n = snprintf(json, sizeof(json),
                     "{\"type\":\"imu\",\"ver\":%d,\"t\":%lu,"
                     "\"yaw\":%.2f,\"pitch\":%.2f,\"valid\":%s,"
                     "\"calibrating\":%s,\"mag\":[%.1f,%.1f,%.1f]}",
                     TELEM_IMU_CONTRACT_VER,
                     (unsigned long)now_ms(), (double)yaw,
                     (double)pitch, s->valid ? "true" : "false",
                     s->calibrating ? "true" : "false",
                     (double)s->mag[0], (double)s->mag[1], (double)s->mag[2]);
    if (n <= 0 || (size_t)n >= sizeof(json)) {
        return;
    }
    /* 没连上车端时直接丢：车端开机本来就是中立位，等连上再跟姿态 */
    esp_err_t e = feed_ws_send_text(json, (size_t)n);

    /* 周期性打印实际发出的 IMU 帧与发送结果（ok/no_ws/fail）：与 att 日志
     * 同周期，便于对照“算出来的姿态”和“发出去的帧” */
    static uint32_t last_tx_log_ms;
    if (APP_CFG_LOG_PERIOD_MS > 0) {
        uint32_t now = now_ms();
        if ((int32_t)(now - last_tx_log_ms) >= (int32_t)APP_CFG_LOG_PERIOD_MS) {
            last_tx_log_ms = now;
            ESP_LOGI(TAG, "tx %s (%s)", json,
                     e == ESP_OK ? "ok"
                                 : (e == ESP_ERR_INVALID_STATE ? "no_ws" : "fail"));
        }
    }
}

static void publish_snapshot(uint32_t t, const reading_t *r, attitude_source_t src,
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
    /* 磁力计在线即显示已启用融合（校准后停稳时才真正修正，转动中暂停是设计行为） */
    s.mag_fusion = s.source == ATTITUDE_SOURCE_MPU6050 && s_mag_ok;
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
}

/* 采样与积分任务：100Hz 读 MPU 并推进融合，10ms 更新快照；
 * QMC 主源与磁力计辅助都按 50ms 节拍（attitude.c 滤波系数按 50ms 标定）。 */
static void attitude_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    uint32_t last_qmc_ms = 0;
    bool have_qmc_poll = false;

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(ATTITUDE_LINK_PERIOD_MS));
        uint32_t t = now_ms();
        log_attitude_periodic(t);

        if (!s_sensor_ok) {
            if (t >= s_next_retry_ms) {
                if (try_init_primary(t)) {
                    have_qmc_poll = false; /* 新上线，下一拍按 50ms 节拍读 QMC */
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
                publish_snapshot(t, NULL, ATTITUDE_SOURCE_NONE, true, 0,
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
            s_fail_since_ms = 0;
            ESP_LOGI(TAG, "手动校准开始（%s%s）", source_name(s_src),
                     s_mag_ok ? " + 磁力计" : "");
        }

        if (s_src == ATTITUDE_SOURCE_MPU6050) {
            reading_t r;
            memset(&r, 0, sizeof(r));
            read_status_t st = read_mpu(t, &r);
            if (st == READ_OK) {
                s_fail_since_ms = 0;
                s_last_ok_ms = t;
                s_last_reading = r;
                s_have_last_reading = true;
            } else if (st == READ_ERR) {
                if (s_fail_since_ms == 0) {
                    s_fail_since_ms = t;
                }
                if ((uint32_t)(t - s_fail_since_ms) >= ATT_FAIL_HOLD_MS) {
                    ESP_LOGE(TAG, "%s 连续读取失败，转重试", source_name(s_src));
                    mpu6050_deinit();
                    mag_assist_stop();
                    s_sensor_ok = false;
                    s_src = ATTITUDE_SOURCE_NONE;
                    s_have_last_reading = false;
                    s_fail_since_ms = 0;
                    s_next_retry_ms = t + ATT_RETRY_MS;
                    publish_snapshot(t, NULL, ATTITUDE_SOURCE_NONE, true, 0,
                                     ATTITUDE_LINK_CALIB_MS);
                    continue;
                }
            }
        }

        bool qmc_due = !have_qmc_poll ||
                       (uint32_t)(t - last_qmc_ms) >= ATT_QMC_PERIOD_MS;
        if (qmc_due) {
            last_qmc_ms = t;
            have_qmc_poll = true;
            if (s_src == ATTITUDE_SOURCE_QMC5883P) {
                reading_t r;
                memset(&r, 0, sizeof(r));
                read_status_t st = read_qmc(t, &r);
                if (st == READ_OK) {
                    s_fail_since_ms = 0;
                    s_last_ok_ms = t;
                    s_last_reading = r;
                    s_have_last_reading = true;
                } else if (st == READ_ERR) {
                    if (s_fail_since_ms == 0) {
                        s_fail_since_ms = t;
                    }
                    if ((uint32_t)(t - s_fail_since_ms) >= ATT_FAIL_HOLD_MS) {
                        ESP_LOGE(TAG, "%s 连续读取失败，转重试", source_name(s_src));
                        qmc5883p_deinit();
                        mag_assist_stop();
                        s_sensor_ok = false;
                        s_src = ATTITUDE_SOURCE_NONE;
                        s_have_last_reading = false;
                        s_fail_since_ms = 0;
                        s_next_retry_ms = t + ATT_RETRY_MS;
                        publish_snapshot(t, NULL, ATTITUDE_SOURCE_NONE, true, 0,
                                         ATTITUDE_LINK_CALIB_MS);
                        continue;
                    }
                }
            } else if (s_mag_ok && s_have_last_reading) {
                mag_assist_step(t, &s_last_reading);
            }
        }

        const reading_t *rp = s_have_last_reading ? &s_last_reading : NULL;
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
        publish_snapshot(t, rp, s_src, calibrating, elapsed, total);
    }
}

/* 姿态上行任务：与采样解耦，链路阻塞最多拖慢/丢掉几帧上行，不影响 100Hz 积分。
 * 用 vTaskDelay 而不是 vTaskDelayUntil：发送被阻塞超过一拍时不补发突发帧，
 * 避免车端舵机在链路恢复瞬间被一串旧帧推着跳。 */
static void attitude_tx_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(ATT_TX_PERIOD_MS));
        attitude_snapshot_t s;
        bool inv_yaw, inv_pitch;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s = s_snap;
        inv_yaw = s_invert_yaw;
        inv_pitch = s_invert_pitch;
        xSemaphoreGive(s_lock);
        send_imu_frame(&s, inv_yaw, inv_pitch);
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
    /* 3072：只做 JSON 格式化 + WS 发送，不碰 I2C/融合。
     * 优先级 6：高于 httpd/ws(5) 与显示(4)，网页 10Hz 轮询/日志请求不拖
     * 25Hz IMU 上行节拍；发送阻塞时它会主动让出 CPU。 */
    if (xTaskCreate(attitude_tx_task, "att_tx", 3072, NULL, 6, NULL) != pdPASS) {
        ESP_LOGW(TAG, "att_tx task create failed, IMU uplink disabled");
    }
    return ESP_OK;
}
