/* app_cfg：C3 子项目唯一的手改配置入口（纯头文件，不依赖 IDF）。
 *
 * 为什么不用 menuconfig：这些值都是装车前按车调的参数，改一个数不值得进
 * TUI 翻菜单，放在一个文件里 diff 也直观。改完直接 idf.py build 即可，不用
 * menuconfig，也不用删 sdkconfig。sdkconfig.defaults 只保留硬件/框架级选项
 * （flash 大小、分区表、回滚、任务栈），那些必须走 Kconfig 才生效。
 *
 * 注意：WiFi 凭据、轮径、断开阈值一旦在网页上保存过，就以 NVS 为准，
 * 这里改的是"首次烧录的默认值"，要重置得在配置页改回去。 */
#ifndef APP_CFG_H
#define APP_CFG_H

/* ---------------- WiFi：首次烧录的初始凭据 ---------------- */
#define APP_CFG_WIFI_SSID "wheel-bench"
#define APP_CFG_WIFI_PASS ""

/* ---------------- 车速换算与断线判定 ---------------- */
#define APP_CFG_DIAM_X10 660u       /* 轮胎直径 0.1mm，660 = 66.0mm */
#define APP_CFG_DISCONNECT_MS 2000u /* 连续收不到遥测帧多久判断开 */

/* ---------------- 姿态源：三选一，改 APP_CFG_ATT_SOURCE ---------------- */
#define APP_CFG_ATT_SRC_MPU6050 1  /* 只用六轴：陀螺积分 yaw + 重力参考 pitch */
#define APP_CFG_ATT_SRC_QMC5883P 2 /* 只用磁力计：yaw 绝对，怕磁干扰 */
#define APP_CFG_ATT_SRC_AUTO 3     /* 先试 MPU6050，初始化失败回退 QMC5883P */
#define APP_CFG_ATT_SOURCE APP_CFG_ATT_SRC_MPU6050

/* ---------------- 磁力计慢修 yaw（MPU6050 为主源时才生效） ----------------
 * 每拍按 APP_CFG_ATT_MAG_WEIGHT 把 yaw 往磁力计解算值拉一点：50ms 一拍、
 * 权重 0.03 约合 1.7s 时间常数，够压住陀螺积分漂移，又不会被磁力计的抖动
 * 带差跟手性。磁场模长偏离开机基准超过 DEV_PCT 就整拍跳过——电机和舵机
 * 电流造成的磁干扰比积分漂移更伤，宁可这拍不修。 */
#define APP_CFG_ATT_MAG_FUSION 1
#define APP_CFG_ATT_MAG_WEIGHT 0.01f /* 50ms 一拍约 5s 时间常数，只做慢修 */
#define APP_CFG_ATT_MAG_DEV_PCT 20.0f
#define APP_CFG_ATT_MAG_RETRY_MS 10000u /* 磁力计没接时的重试间隔 */

/* ---------------- QMC5883P 安装方向映射 ----------------
 * 现场模块相对 MPU6050 绕 X 轴翻转 180°（Y 朝后、Z 朝下），读出的磁场
 * Y/Z 分量与板卡约定（X 右 / Y 前 / Z 上）反号；不映射会让磁航向与 MPU
 * yaw 反号，磁力计慢修反而把 yaw 往反方向拖。重新安装传感器后按实际
 * 方向改这三个 0/1 开关。 */
#define APP_CFG_QMC_FLIP_X 0
#define APP_CFG_QMC_FLIP_Y 1
#define APP_CFG_QMC_FLIP_Z 1

/* ---------------- 周期性调试日志 ----------------
 * 周期打印：姿态解算结果（att）、S3 下行遥测摘要（rx）、C3 上行 IMU 帧（tx）。
 * 单位 ms，0 = 关闭。3s 一行，三行合计约 130B/s；日志总量配额 768KiB，写满
 * 会删最旧的整小时文件腾空间，新日志持续落盘（见 bench_log.c 的 LOG_QUOTA）。 */
#define APP_CFG_LOG_PERIOD_MS 3000u

#endif /* APP_CFG_H */
