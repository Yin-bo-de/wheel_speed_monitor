/* qmc5883p：QMC5883P 三轴磁力计驱动（IDF 依赖，不宿主机测）。
 *
 * 注意：这是磁力计不是陀螺仪，输出的是磁场三分量；姿态解算在 attitude.c，
 * 驱动只负责按寄存器读出数据。
 *
 * 接线：与 OLED 共用 I2C（SCL=GPIO6、SDA=GPIO7），地址 0x2C，3V3 供电。
 * 量程 ±8G（3750 LSB/G），ODR 100Hz，OSR 4，普通模式。
 *
 * 寄存器（QMC5883P Datasheet Rev.E）：
 *   0x00 CHIPID=0x80；0x01..0x06 X/Y/Z LSB/MSB；
 *   0x09 STATUS（bit0 DRDY、bit1 OVFL，读后清除）；
 *   0x0A CTRL1（[1:0] MODE、[3:2] ODR、[5:4] OSR、[7:6] DSR）；
 *   0x0B CTRL2（[1:0] SET/RESET、[3:2] RNG、[6] SELFTEST、[7] SOFTRST）。 */
#ifndef QMC5883P_H
#define QMC5883P_H

#include <stdint.h>

#include "esp_err.h"

#define QMC5883P_ADDR 0x2C
#define QMC5883P_LSB_PER_G 3750.0f /* ±8G 量程的灵敏度 */

/* 幂等；失败可重复调用（内部不会重复 add_device）。 */
esp_err_t qmc5883p_init(void);

/* 连续读失败后调用：释放 I2C 设备，下一次 init 重新探测。 */
void qmc5883p_deinit(void);

/* 读一帧磁场原始值（int16，±8G 量程）。
 * 没有新数据时返回 ESP_ERR_NOT_FINISHED（调用方沿用上一帧，不算传感器坏）；
 * I2C 失败返回底层错误；数据溢出返回 ESP_ERR_INVALID_STATE。 */
esp_err_t qmc5883p_read(int16_t mag[3]);

#endif /* QMC5883P_H */
