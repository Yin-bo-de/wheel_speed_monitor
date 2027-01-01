/* qmc5883p 实现：见头文件注释。 */
#include "qmc5883p.h"

#include "app_cfg.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2c_bus.h"

static const char *TAG = "qmc5883p";

#define REG_CHIP_ID 0x00
#define REG_DATA_X_LSB 0x01
#define REG_STATUS 0x09
#define REG_CTRL1 0x0A
#define REG_CTRL2 0x0B

#define CHIP_ID_QMC5883P 0x80
#define STATUS_DRDY (1u << 0)
#define STATUS_OVFL (1u << 1)

/* CTRL2：SET/RESET 开（00）+ 量程 ±8G（10 << 2） */
#define CTRL2_CFG 0x08
/* CTRL1：DSR=1（00）+ OSR=4（01 << 4）+ ODR=100Hz（10 << 2）+ 普通模式（01） */
#define CTRL1_CFG 0x19

static i2c_master_dev_handle_t s_dev;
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

esp_err_t qmc5883p_init(void)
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
        i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = QMC5883P_ADDR,
            .scl_speed_hz = 400000,
        };
        ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &dev_cfg, &s_dev),
                            TAG, "add device");
    }

    uint8_t id = 0;
    ESP_RETURN_ON_ERROR(read_regs(REG_CHIP_ID, &id, 1), TAG, "read chip id");
    if (id != CHIP_ID_QMC5883P) {
        ESP_LOGE(TAG, "unexpected chip id 0x%02X (want 0x%02X)", id,
                 CHIP_ID_QMC5883P);
        return ESP_ERR_NOT_FOUND;
    }

    /* 软复位（bit7 置 1 后再清），重新上电内部寄存器 */
    ESP_RETURN_ON_ERROR(write_reg(REG_CTRL2, 0x80), TAG, "soft reset");
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_RETURN_ON_ERROR(write_reg(REG_CTRL2, 0x00), TAG, "clear soft reset");
    vTaskDelay(pdMS_TO_TICKS(5));

    ESP_RETURN_ON_ERROR(write_reg(REG_CTRL2, CTRL2_CFG), TAG, "ctrl2");
    ESP_RETURN_ON_ERROR(write_reg(REG_CTRL1, CTRL1_CFG), TAG, "ctrl1");
    vTaskDelay(pdMS_TO_TICKS(10)); /* 第一帧转换完成再放行 */

    s_inited = true;
    ESP_LOGI(TAG, "QMC5883P ready addr=0x%02X ±8G 100Hz", QMC5883P_ADDR);
    return ESP_OK;
}

void qmc5883p_deinit(void)
{
    if (s_dev != NULL) {
        (void)i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
    }
    s_inited = false;
}

esp_err_t qmc5883p_read(int16_t mag[3])
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t status = 0;
    ESP_RETURN_ON_ERROR(read_regs(REG_STATUS, &status, 1), TAG, "status");
    if ((status & STATUS_DRDY) == 0) {
        return ESP_ERR_NOT_FINISHED; /* 还没到下一帧，沿用上一帧 */
    }
    if ((status & STATUS_OVFL) != 0) {
        return ESP_ERR_INVALID_STATE; /* 磁场溢出：调大量程或远离磁源 */
    }
    uint8_t d[6];
    ESP_RETURN_ON_ERROR(read_regs(REG_DATA_X_LSB, d, sizeof(d)), TAG, "data");
    mag[0] = (int16_t)((d[1] << 8) | d[0]);
    mag[1] = (int16_t)((d[3] << 8) | d[2]);
    mag[2] = (int16_t)((d[5] << 8) | d[4]);
    /* 模块安装方向映射回板卡 X 右 / Y 前 / Z 上坐标系，详见 app_cfg.h */
#if APP_CFG_QMC_FLIP_X
    mag[0] = (int16_t)-mag[0];
#endif
#if APP_CFG_QMC_FLIP_Y
    mag[1] = (int16_t)-mag[1];
#endif
#if APP_CFG_QMC_FLIP_Z
    mag[2] = (int16_t)-mag[2];
#endif
    return ESP_OK;
}
