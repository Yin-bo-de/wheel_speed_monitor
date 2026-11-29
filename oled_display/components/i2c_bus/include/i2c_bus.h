/* i2c_bus：OLED 与 QMC5883P 共用的 I2C 主总线（IDF 依赖，不宿主机测）。
 * 总线句柄只在这里创建一次，各设备驱动自己 add_device 挂上来。
 * 接线：SCL=GPIO6、SDA=GPIO7、3V3、GND；模块自带上拉。 */
#ifndef I2C_BUS_H
#define I2C_BUS_H

#include "driver/i2c_master.h"
#include "esp_err.h"

#define I2C_BUS_SCL_GPIO 6
#define I2C_BUS_SDA_GPIO 7

/* 幂等：已初始化直接返回 ESP_OK。 */
esp_err_t i2c_bus_init(void);

/* 初始化失败返回 NULL；调用方应先调 i2c_bus_init()。 */
i2c_master_bus_handle_t i2c_bus_handle(void);

#endif /* I2C_BUS_H */
