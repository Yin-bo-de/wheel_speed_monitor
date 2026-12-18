# wheel_speed_monitor 项目规则

## 经验库建设

- [EXPERIENCE.md](EXPERIENCE.md)：踩坑记录与实验结论的唯一归档处，供后续接手的
  agent 先查再动手。主代理在问题验收 / 实验收尾时判断是否追加；子代理不直接写，
  只在报告里列"经验候选"（一句话结论 + 证据路径），由主代理核实后落盘。

### 什么时候写

- 根因不直观、靠日志或实验才定位到的坑（硬件时序、中断、DMA、RTOS 并发、
  传感器寄存器行为等）。
- 实验得出的量化结论，或与直觉/现有文档相反的事实（某参数在某模式下不生效、
  某引脚/配置的隐藏限制等）。
- 走过弯路才找到的做法，失败方案连同失败原因一起记，避免下次重踩。
- 需要约束后来者的边界条件（"这种条件下不要再动某处"）。

### 什么时候不写（写了就是流水账）

- 临时进度、调试过程流水账、一次性命令输出。
- **计划、下一步、待办、真机验证清单**——这些属于 progress/ 进度文档，
  经验条目只记已经确认的结论。
- **逐次实验 / 逐轮调优的原始数据罗列**（一轮轮耗时、旧版本对比、完整日志行）。
  只留支撑结论所必需的一两个量级数字，完整数据放 progress/docs 并给链接。
- **按时间顺序复述排查过程**（"先试 A 再试 B 最后发现 C"）。直接写根因和
  最终做法；失败方案只保留结论和失败原因，不写尝试顺序。
- 函数 / 字段改动清单（那是 commit message 和交接文档的事）。
- 已写进 README / docs / 本文件的内容——去更新对应文档，经验条目里只留链接。
- 没验证过的猜测（可以标"待验证"，但必须附验证方法，验证后回来补结论）。
- 秘密与凭证（WiFi 密码、token、key 等）。

### 落盘前自查

- 标题就应该是结论；别人只看标题和每条第一行就能判断要不要读全文。
- 用规则句 / 事实句，不用叙事句："X 成立，因为 Y" 而不是 "我们发现……后来改成……"。
- 删掉时间线和过程细节后，如果剩下的话仍能让后来者避开这个坑，才算合格；
  只剩"当时测了很多数"就说明该进 progress 文档。
- 没有内容可写的字段直接省略（"现象"没必要时并入结论），不要为凑模板写废话。
- "待验证"的条目在验证完成后必须回来改状态、补结论；长期挂"待确认"的
  经验等于没写完。

### 条目格式

追加到 EXPERIENCE.md 末尾，按时间顺序，一条只写一个结论：

```markdown
### EXP-YYYYMMDD-NN 一句话结论
- 模块/场景：组件名 + 触发条件
- 现象：一句话说清可观察到的表现（只留关键数字/日志特征）
- 根因：为什么
- 结论/做法：下次直接怎么处理、判据或参数
- 验证：测试名 / 日志特征 / 量级数据（不贴完整输出）
- 参考：相关文件路径或 commit（可选）
```

### 维护约定

- 先搜 EXPERIENCE.md 有没有同类条目，有就合并，不另开重复条目。
- 后续被推翻或补充时，在原条目上更新并注明日期。
- 写事实和数字，不贴大段代码和完整日志；每条控制在 3–5 行。
- 更新 EXPERIENCE.md 属于普通文档改动，不触发 PROJECT_VER 递增。

## 构建与测试（IDF 规范速查）

```bash
get_idf                                   # 每次新终端先加载 ESP-IDF 环境
idf.py set-target esp32s3                 # 首次或换目标芯片
idf.py build                              # 日常迭代
idf.py -p /dev/cu.usbmodemXXX flash       # 烧录（端口先 ls /dev/cu.*）

# 宿主机单测（TDD 循环入口）
cmake -S tests/native -B tests/native/build
cmake --build tests/native/build
ctest --test-dir tests/native/build --output-on-failure
```

- sdkconfig 不进 git；固化配置写 `sdkconfig.defaults`，每项注释原因。
  改默认值后删 sdkconfig 重生成（set-target 再 build）才完全生效。
- 增量构建经常看不出 Kconfig 变更差异。
- `main/idf_component.yml` 钉住 `espressif/esp32-camera`；首次构建需要联网拉
  `managed_components/`（已 gitignore）。PSRAM（octal/80MHz）与 `CAMERA_CORE1`
  固化在 `sdkconfig.defaults`，相机缓冲走 PSRAM。
- 每次代码变更后，CMakeLists.txt中的“PROJECT_VER”必须加0.0.1；当有重大变更时，如新增模块、新增配置项等，必须加0.1.0。
- 烧录动作交给我，不要自己操作。

## 代码组织纪律

**新增模块（采集器、驱动、配置项、任务）必须先对齐下面的分层，不要另起一套。**
偏离需有明确理由，并在改动说明里写清为什么。

- **纯算的与碰硬件的分开。** 逻辑/数学/状态机写纯 C 组件——**不依赖 IDF**（可宿主机测），
  头文件 include `esp_err.h`（宿主命中 tests/native/include 的 shim，
  IDF 命中 esp_common 的真实 esp_err.h）；硬件驱动单独成组件（依赖 esp_driver_*，
  不宿主机测）。现有对照：`wheel_speed`（纯逻辑）↔ `wheel_sensor`（硬件层），
  `servo_act`（纯逻辑）↔ `servo_drv`（硬件层）。
- **新数据走 telemetry 采集器框架**：按 README「扩展」四步接
  （`telem_type_t` 加枚举 → 实现 ops → `app_main` 注册 → 前端 `applyFrame` 渲染），
  不绕过框架自己推数据。
- **新配置进 `cfg_params`**：纯 C 模型 + 逐字段校验 + blob pack/unpack；blob 字段
  变更必须升版本号并兼容旧版。NVS 读写只经 `config_store` 薄封装，别处不直接调
  nvs API。
- **不轻易加任务**：先看上面任务表能否挂载（重逻辑 Core0 / httpd Core1）；
  确实要加则同步更新本文件的任务表。
- `main/CMakeLists.txt` 的 `SRCS`/`REQUIRES` 显式清单；新增 .c 必须加进 SRCS
  （漏了最常见的报错是 `undefined reference`）。EMBED_FILES 嵌入 www 资源。
  宿主机可测的 .c 还要进 `tests/native/CMakeLists.txt` 的对应 SRCS 分组。
- 宏约定：`ESP_RETURN_ON_ERROR(x, TAG, "msg")`（4 参 IDF 签名，TAG 每文件定义）；
  函数小写蛇形、返回 esp_err_t、错误通路宏统一。
- 注释解释"为什么"而非"做什么"。中文或英文保持一致即可（当前用中文）。

## 任务表（改任务配置前先查此表）

| 任务 | 核心 | 优先级 | 栈 | 说明 |
|---|---|---|---|---|
| sampler_task | Core0 | 22 | 3072 | 50ms 周期采样：读 4 路 PCNT + GPIO 电平 → 采集器运算 → 遥控仲裁 → 舵机控制链 |
| ws_push_task | Core0 | 15 | 8192 | 100ms 推送遥测帧（单任务 WS 发送） |
| track_task | Core0 | 4 | 8192 | 物体跟随：取 RGB565 原始帧 → 跟踪检测 → 检测框交发布任务 → 云台目标角（track_ctl） |
| httpd server | Core1 |  5 | 8192 | 静态页/API/WS 命令解析；不跑 MJPEG 循环 |
| cam_publish_task | Core1 | 6 | 6144 | 相机 init/deinit/取帧/发布缓冲/预览计时；唯一碰相机句柄的任务 |
| cam_stream_task | Core1 | 5 | 4096 | 接管 `/cam/stream` 异步请求，按网络自适应后的有效帧率发 MJPEG |
| esp32-camera 内部任务 | Core1 | 23（库固定） | 4096 | DMA 取帧；必须由 `CONFIG_CAMERA_CORE1=y` 钉到 Core1，否则抢 Core0 采样 |

- 双核分工：重逻辑/分发留 Core0；httpd 挂 Core1（httpd_config_t.core_id）。
- **舵机控制链（strategy → servo_act/servo_drv）只跑在 sampler_task 里**，
  httpd 只改配置数据、不碰执行器句柄；执行器在模拟与 LEDC 之间的切换也在这里做
  （`servo_act_select`），这样 LEDC 的初始化与寄存器写全落在单任务上下文，不用加锁。
- **自控舵机 J10/J11（GPIO2/48）独立于策略链**：`app_main` 在最早期就把两个脚
  钉低；采样任务里 `servo_auto_step()` 按配置算目标（`servo_auto_neutral_us` 中立位、
  `servo_auto_invert` 输出反转），执行器按 `servo_auto_sim` 在模拟模型与 LEDC 之间
  二选一（惰性初始化、切换与寄存器写都在采样任务上下文；CHANNEL_4/5、同 TIMER_1，
  避开相机 XCLK 的 TIMER_0/CH0）。目标值来自 C3 经 WS 上行的 IMU 帧
  （`telem_frame.h` 的 `telem_imu_view_t`，httpd 写、采样任务读，`s_imu_mux` 临界区）：
  左右旋转 → GPIO2，前后倾斜 → GPIO48，±30° 映射中立位 ±400µs（`wheel_config.h`）。
  没有有效帧、校准中或超过 1s 未收到帧时回中立位。状态走独立采集器
  `TELEM_TYPE_SERVO_AUTO`，块渲染在 `strategy_render`。IMU 逻辑只改这一路的目标值，
  不要塞进 strategy/servo_act 的 ops 接口。
- **遥控捕获（rc_capture）同理**：GPIO 配置与中断挂载在采样任务里惰性做
  （`rc_capture_select`），httpd 只改 `rc_sim` / `rc_sim_us` 这两个配置项。
- **相机句柄只在 `cam_publish_task` 里碰**：`esp_camera_init/deinit/fb_get/fb_return`
  全在这个任务；httpd 和 `cam_stream_task` 只发请求、读发布缓冲。发布缓冲由短锁保护，
  网络发送不持锁。MJPEG 发送循环不能放进 httpd handler（httpd 单任务，会把页面/API
  一起堵死）；`/cam/stream` 用 `httpd_req_async_handler_begin()` 交给流任务。
  采集生命周期（on_demand/always/off、切 tab 保持 30 秒、断流宽限）见
  `docs/CAMERA_DESIGN.md` 4.5.1，改之前先读。相机不是采集器：像素走自己的
  HTTP 端点，只有状态和配置回显进 `telemetry` 的 `sys.cam`。
- **相机帧率在采集侧控制**：`camera_drv` 按实测基准改 OV2640 的 CLKRC / OV5640
  的 VTS（OV5640 在 S3 上还要接管 PLL 并重算 anti-banding）；网络自适应由纯 C
  的 `cam_rate` 计算有效帧率和自适应 JPEG 画质，修改也要给它补宿主机测试。
- **OTA 写 flash 会停 cache**：升级在 httpd 任务里同步跑，不新增任务。写入前必须
  先 `wheel_servo_mute_set(true)` 等舵机静音回执（采样任务停波钉低，且要排在
  日志刷盘等任何 flash 写之前），再 `bench_cam_suspend_for_ota()` 停相机和
  MJPEG，并让 `ws_push_task` 通过 `bench_ota_busy()` 跳过广播；采样不停
  （PCNT 硬件计数），舵机静音（波形冻结在升级前脉宽有堵转风险，重启窗口引脚
  浮空更会被舵机解成随机脉冲，机理与三层防御见
  docs/2026-11-18-OTA升级舵机信号静音方案.md）。新固件启动后 `app_main` 在
  httpd 就绪时调用 `bench_ota_mark_valid()`，没确认就崩溃会被 bootloader 回滚。
  分区表变更、版本号维护和首次 USB 烧录见 README「无线固件升级」。
- **远程日志不新增任务**：`bench_log` 在 `app_main` 最早期 mount storage 上的
  LittleFS、装 vprintf 钩子；esp_timer 每 2s 刷盘（脏字节 >4KB 提前），单文件
  128KiB 封顶、总量 6MiB 配额。挂载失败不自动格式化（只有全 0xFF 的空分区
  格式化一次），降级为只保留实时视图。OTA 上传/回退前必须
  `bench_log_flush_now()`，上传期间 `bench_log_suspend(true)`。纯逻辑在
  `log_core`，改轮转/配额/命名规则先补宿主机测试。
- **httpd URI 槽位**：`HTTPD_DEFAULT_CONFIG()` 默认 `max_uri_handlers=8`，
  现在页面 4 + 相机 2 + OTA 3 + 日志 3 + 跟踪 2 共 14 个，已显式扩到 16。新增端点时先
  核对这个数，注册失败会让 `bench_http_server_start` 返回错误、设备启动即 abort。
- 队列/锁都在 main/ 静态共享（bench_http_server 经 ctx 引用）：
  - `s_cfg_mutex`（配置）、`s_frame_mutex`（最新帧）、`s_clients_mutex`（WS 客户端表）
  - 共享结构见 `main/wheel_bench.h`（bench_server_ctx_t）

## 引脚表（动硬件前核对）

| 用途 | GPIO | 备注 |
|---|---|---|
| 4 路霍尔输入 | 1 / 14 / 21 / 47 | 摄像机占 4-18、PSRAM 35-37、USB 19/20、
  UART 43/44、自控舵机 2/48、strapping 0/3/45/46 → 仅剩这 4 个空闲
  （SD 的 38-40 后来让给了遥控输入） |
| 自控舵机输出 | 2 / 48 | 自控 1 / 自控 2（v7 底板 J10/J11），LEDC 50Hz、
  中位 1500µs bring-up。牺牲板载 LED（2）和 WS2812（48）；灯效异常属预期，
  不要再把这两个脚借给别的外设（后续 IMU 只能与摄像头共用 SCCB 的 4/5） |
| 差速舵机输出 | 41 / 42 | 前 / 后差速，LEDC 50Hz。是 S3 的 JTAG 脚（MTDI/MTMS），
  但默认调试通道是芯片内置 USB-Serial-JTAG，走内部 TAP、不占引脚
  （IDF 文档 jtag-debugging/tips-and-quirks），所以直接用；只有烧了
  DIS_USB_JTAG efuse 把 JTAG 引到引脚上才会冲突 |
| 遥控 PWM 输入 | 38 / 39 / 40 | 模式 / 前差速 / 后差速，GPIO 双沿中断测脉宽。
  原属板载 microSD 卡座，本项目不用 SD，**代价是卡座不再可用**；
  39/40 兼 JTAG 脚（MTCK/MTDO），与 41/42 同理。没用 3/45/46 三个净空脚：
  45 上电被采到高会把 flash 电压切到 1.8V 直接起不来，46 与 BOOT 键的
  组合影响下载模式 |
| 板载摄像头 DVP | 4,5,6,7,8,9,10,11,12,13,15,16,17,18 | SCCB 4/5、VSYNC 6、HREF 7、
  PCLK 13、XCLK 15、Y2..Y9 = 11/9/8/10/12/18/17/16。**14 是霍尔，不属于摄像头**。
  摄像头启用后 4/5 被 SCCB 占用；J13/J14 只是 40 针 1:1 扩展，不是额外空闲脚 |

## 组件职责图

```
main（编排/任务/WiFi/httpd）
 ├─ telemetry        采集框架：注册表、采样泵、帧聚合（纯 C）
 │  └─ wheel_speed   轮速采集器：数学链/回绕判定/模拟源/JSON 渲染（纯 C）
 ├─ wheel_sensor     PCNT 硬件层（IDF 依赖）
 ├─ strategy         差速状态机：打滑判定 / 锁定保持 / 试探退避 / 脉宽映射（纯 C）
 │  └─ strategy_render  舵机 JSON 块渲染（纯 C）
 ├─ servo_act        舵机执行器接口 + 模拟模型（纯 C）
 ├─ servo_drv        LEDC 硬件输出（IDF 依赖）
 │                   └─ 与 servo_act 共用 servo_act_ops_t，按配置二选一；
 │                      另有 CHANNEL_4/5 的自控组（servo_ledc_auto_*），不接策略链
 ├─ rc_input         遥控判定与仲裁：通道有效性 / 模式判定 / 透传回落（纯 C）
 │  └─ rc_render        遥控 JSON 块渲染（纯 C）
 ├─ rc_capture       GPIO 双沿中断测遥控脉宽（IDF 依赖）
 │                   └─ 与验证台模拟注入共用同一个 rc_input 模型，按配置二选一
 ├─ camera_drv       板载 DVP 相机的 esp32-camera 薄封装 + 传感器帧率（IDF 依赖）
 ├─ cam_rate         网络自适应帧率与画质控制器（纯 C，宿主机可测）
 ├─ tracker          参考图特征 / 单帧检测 + 跟踪状态机 / 像素误差→云台目标角（纯 C）
 ├─ bench_cam        相机生命周期 / 发布缓冲 / cam_publish_task（IDF 依赖）
 │  └─ bench_cam_stream  /cam/stream 异步 MJPEG 与 /cam/snapshot（IDF 依赖）
 ├─ bench_track      物体跟随：track_task、参考图存储、追踪档位切换（IDF 依赖）
 ├─ bench_ota        OTA 上传 / 校验 / 回退端点（IDF 依赖，跑在 httpd 任务里）
 └─ bench_log        远程日志：vprintf 钩子 → RAM 环形缓冲 → esp_timer 刷盘
                     落 LittleFS（storage 分区，按小时轮转 + 6MiB 配额），
                     /api/logs/{live,list,file} 端点；WS log_clock 浏览器对时。
                     刷盘在 esp_timer 上下文，不新增 FreeRTOS 任务（IDF 依赖）
    └─ log_core      日志纯逻辑：环形缓冲 / 文件名生成解析 / 轮转与配额
                     删除决策（纯 C，宿主机可测）
```

新增采集器步骤见 README「扩展」。

## agent 协作规范（省 token 的分发方式）

- 只读搜索分给 explore，代码修改分给 implementer，方案不明确的先给 planner；规划不在主对话里自己做，主对话只做拆解、分发、验收。
- 子任务 prompt 写清目标、范围（文件/章节）、约束、量化验收标准和输出文件；不贴代码和文档全文，不写"看文档自己找"这种空指令。
- 项目规范（CLAUDE.md）子代理会自动加载，不要让它们重读；子代理看不到本会话对话、memory 和 skill，需要的经验给文件路径 + 关键词（如 EXPERIENCE.md、`~/.claude/esp32-dev-standards.md`），让它只读命中条目。
- 同一批文件的任务串行；只有文件/构建目录完全不重叠时才并行。1–3 分钟的碎任务合并给同一个 implementer，减少重复读上下文。
- 子代理报告按其定义格式限长，主代理不把原文转抄进主对话；"经验候选"由主代理核实后写 EXPERIENCE.md。
- 主代理验收只读报告、关键 diff 片段和关键日志；规划文档和执行细节留在子代理/文档里，不全量读进主对话。
- 验收不通过时优先 SendMessage 给原子代理补做（复用其上下文），不要另开新代理重复读文件。
- 个别任务超出默认模型能力时，用 Agent tool 的 model 参数临时升档（frontmatter 默认档不变）。
- 及时关闭子代理，避免占用资源。
