/* mpu6050 实现：见头文件注释。 */
#include "mpu6050.h"

#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"

static const char *TAG = "mpu6050";

#define REG_SMPLRT_DIV 0x19
#define REG_CONFIG 0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1 0x6B
#define REG_PWR_MGMT_2 0x6C
#define REG_WHO_AM_I 0x75

/* ±500°/s，±4g，DLPF 44Hz。输出 200Hz：姿态任务 10ms 读一次，传感器
 * 5ms 出一次新样本，保证每次读到的都是新样本；如果仍是 100Hz，任务和
 * 传感器时钟不同步会周期性重复读/漏读，转动时积分角度会累积误差。 */
#define GYRO_CONFIG_VAL 0x08
#define ACCEL_CONFIG_VAL 0x08
#define CONFIG_VAL 0x03
#define SMPLRT_DIV_VAL 4 /* 1kHz / (1+4) = 200Hz */

static i2c_master_dev_handle_t s_dev;
static uint8_t s_addr;
static bool s_inited;

static esp_err_t write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(s_dev, buf, sizeof(buf), 100);
}

static esp_err_t read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, len, 100);
}

static bool whoami_ok(uint8_t id)
{
    /* 0x68=MPU6050；0x70/0x71/0x73 是 MPU6500/9250/9255，基础读写寄存器兼容；
     * 0x98 是常见国产兼容片。只放行这些，避免把总线上的别的设备当 IMU。 */
    switch (id) {
    case 0x68:
    case 0x70:
    case 0x71:
    case 0x73:
    case 0x98:
        return true;
    default:
        return false;
    }
}

static esp_err_t probe_addr(i2c_master_bus_handle_t bus, uint8_t addr)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 400000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &dev_cfg, &s_dev),
                        TAG, "add device 0x%02X", addr);

    uint8_t id = 0;
    esp_err_t e = read_regs(REG_WHO_AM_I, &id, 1);
    if (e == ESP_OK && whoami_ok(id)) {
        s_addr = addr;
        ESP_LOGI(TAG, "found 0x%02X at 0x%02X", id, addr);
        return ESP_OK;
    }
    if (e == ESP_OK) {
        ESP_LOGW(TAG, "0x%02X WHO_AM_I=0x%02X not an MPU", addr, id);
    }
    (void)i2c_master_bus_rm_device(s_dev);
    s_dev = NULL;
    return ESP_ERR_NOT_FOUND;
}

esp_err_t mpu6050_init(void)
{
    if (s_inited) {
        return ESP_OK;
    }
    ESP_RETURN_ON_ERROR(i2c_bus_init(), TAG, "i2c bus init");
    i2c_master_bus_handle_t bus = i2c_bus_handle();
    if (bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (s_dev == NULL) {
        esp_err_t e = probe_addr(bus, MPU6050_ADDR_LOW);
        if (e != ESP_OK) {
            e = probe_addr(bus, MPU6050_ADDR_HIGH);
        }
        ESP_RETURN_ON_ERROR(e, TAG, "no MPU6050 on 0x68/0x69");
    }

    /* 复位后唤醒，时钟选 X 轴陀螺 PLL（比内部 8MHz 稳） */
    ESP_RETURN_ON_ERROR(write_reg(REG_PWR_MGMT_1, 0x80), TAG, "reset");
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_RETURN_ON_ERROR(write_reg(REG_PWR_MGMT_1, 0x01), TAG, "wake");
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_RETURN_ON_ERROR(write_reg(REG_PWR_MGMT_2, 0x00), TAG, "enable axes");

    ESP_RETURN_ON_ERROR(write_reg(REG_CONFIG, CONFIG_VAL), TAG, "dlpf");
    ESP_RETURN_ON_ERROR(write_reg(REG_SMPLRT_DIV, SMPLRT_DIV_VAL), TAG, "rate");
    ESP_RETURN_ON_ERROR(write_reg(REG_GYRO_CONFIG, GYRO_CONFIG_VAL), TAG, "gyro");
    ESP_RETURN_ON_ERROR(write_reg(REG_ACCEL_CONFIG, ACCEL_CONFIG_VAL), TAG, "accel");
    vTaskDelay(pdMS_TO_TICKS(20));

    s_inited = true;
    ESP_LOGI(TAG, "MPU6050 ready addr=0x%02X ±500dps ±4g 200Hz", s_addr);
    return ESP_OK;
}

void mpu6050_deinit(void)
{
    if (s_dev != NULL) {
        (void)i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }
    s_inited = false;
}

esp_err_t mpu6050_read(float gyro_dps[3], float accel_g[3], float *temp_c)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t d[14];
    ESP_RETURN_ON_ERROR(read_regs(REG_ACCEL_XOUT_H, d, sizeof(d)), TAG, "data");

    int16_t ax = (int16_t)((d[0] << 8) | d[1]);
    int16_t ay = (int16_t)((d[2] << 8) | d[3]);
    int16_t az = (int16_t)((d[4] << 8) | d[5]);
    int16_t temp = (int16_t)((d[6] << 8) | d[7]);
    int16_t gx = (int16_t)((d[8] << 8) | d[9]);
    int16_t gy = (int16_t)((d[10] << 8) | d[11]);
    int16_t gz = (int16_t)((d[12] << 8) | d[13]);

    if (accel_g != NULL) {
        accel_g[0] = (float)ax / MPU6050_ACCEL_LSB_PER_G;
        accel_g[1] = (float)ay / MPU6050_ACCEL_LSB_PER_G;
        accel_g[2] = (float)az / MPU6050_ACCEL_LSB_PER_G;
    }
    if (gyro_dps != NULL) {
        gyro_dps[0] = (float)gx / MPU6050_GYRO_LSB_PER_DPS;
        gyro_dps[1] = (float)gy / MPU6050_GYRO_LSB_PER_DPS;
        gyro_dps[2] = (float)gz / MPU6050_GYRO_LSB_PER_DPS;
    }
    if (temp_c != NULL) {
        *temp_c = (float)temp / 340.0f + 36.53f;
    }
    return ESP_OK;
}
