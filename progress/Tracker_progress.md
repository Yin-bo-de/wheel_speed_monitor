# 物体跟随（Tracker）需求 — 完成进展

- 需求来源：`Prompts/Tracker.md`
- 整理时间：2026-12-12
- 一句话结论：**代码主体已按端侧经典 CV 方案写完（算法组件 + 相机追踪档 + 任务 + 接口 + 前端 + 配置），固件已用最新代码整体编译通过（v1.7.1，零警告），宿主机单测 17/17 全绿；真机零验证。**

---

## 一、已确定的技术路线

不跑神经网络（ESP32-S3 算力跑不动通用检测，JPEG 解码也太贵），走端侧经典 CV：

```
手机上传参考图 → HSV 直方图 LUT + 24×24 零均值灰度模板
      ↓
传感器直出 RGB565 原始帧（追踪档）→ 半分辨率反投影 + 积分图
      ↓
候选框（SEARCH 全图多尺度 / TRACK·LOST 预测位置局部多尺度）
      ↓
原始分辨率 ZNCC + 颜色直方图交集验证 → α-β 滤波出平滑框与像素速度
      ↓
针孔模型换算角度误差 → PD + 速率/角度限幅 → 云台目标角 → 现有自控舵机链路
```

绿框由**设备端**画进原始帧，再软件编码 JPEG 发布到现有预览流（不是前端 overlay）。

---

## 二、已完成部分（按模块）

### 1. 算法组件 `components/tracker/`（新增，纯 C、无 IDF 依赖、宿主机可测）

| 文件 | 行数 | 内容 |
|---|---|---|
| `track_ref.c/.h` | 316 | 参考图特征：HSV 直方图（H16×S8×V4）加权归一化成反投影 LUT + 24×24 灰度模板 + 判别力 `distinct`；只统计四边各裁 10% 的中心区；尺寸约束 16..96，`TRACK_REF_MIN_DISTINCT=0.15` |
| `track_detect.c/.h` | 1105 | 单帧检测 + 状态机 IDLE/SEARCH/TRACK/LOST；半分辨率隔点反投影、积分图 O(1) 窗口均值、候选去重、ZNCC、直方图验证、位置/尺度精修、α-β 滤波；工作内存全部来自 `track_init` 给的 mem 块（固件放 PSRAM，320×240 约 84KB） |
| `track_ctl.c/.h` | 121 | 像素误差 → 云台目标角：针孔模型 atan2 换算、死区、PD、速率限幅、角度限幅；丢失时目标角保持并作废导数状态 |

默认参数：`score_thr 0.30 / track 0.20`、`ncc_thr 0.55 / track 0.40`、`hist_thr 0.60 / track 0.45`、框 16..160px、`lock_frames 3`、`lost_grace 6`、`local_ratio 1.5`、`α 0.6 / β 0.2`；控制侧 `fov 60°、kp 3.0、kd 0.2、max_rate 90°/s、deadband 4px、max_angle 60°、min_score 0.3`。

### 2. 相机追踪档（RGB565 原始帧）

- `components/camera_drv`：新增 `pixfmt` 档位（`CAMERA_DRV_PIXFMT_RGB565`），init 时按档位选 `PIXFORMAT_RGB565`/JPEG，`camera_drv_max_raw()`，`grab` 只接受 init 时选定的格式；RGB565 下 `set_quality` 变空操作。
- `main/bench_cam.c`：新增 2 个原始帧槽 + 追踪档专用快照缓冲；`bench_cam_set_track_mode()` 只置标志，真正的 deinit/init 由 `cam_publish_task` 下一轮完成；`bench_cam_raw_acquire/release`（单消费者、临界区独立、唤醒用 task notify）、`bench_cam_publish_jpeg()`、`bench_cam_raw_drops()`；大端→小端逐像素换字节；槽被占用时延迟释放（`raw_slots_free` / `raw_collect_pending`）；追踪档绕过 cam_rate 网络自适应与画质自适应。
- `docs/CAMERA_DESIGN.md` 已补 **4.5.2 追踪档位**（含"JPEG→解码 320×180 需 56–60ms、上限约 10fps"的选型依据、切换/槽/字节序/快照/生命周期说明）。

### 3. 跟随任务 `main/bench_track.c/.h`（新增，566 行）

- `track_task`（Core0 / 优先级 4 / 栈 8192）：读配置 → 落参考图交接 → 仅在「选了物体跟随 + 已上传参考图」时才把相机拉进追踪档（否则保持 JPEG 档，预览帧率不变）→ acquire 原始帧 → `track_process` → 每 `track_stream_div` 帧画绿框并 `fmt2jpg` 发布 → `track_ctl_update` → release。
- 参考图交接：httpd 写、`track_task` 落到 ctx（ctx 随帧尺寸创建，可能晚于上传，所以是"交接"而非同步落地）；像素副本与 JPEG 缩略图放 PSRAM。
- 状态快照（`bench_track_status_t`）用短临界区保护，供遥测渲染与舵机仲裁读取。

### 4. 接口 `main/bench_http_server.c`

- `POST /api/track/ref?w=&h=`：body 为 W×H×2 字节 RGB565 小端原始像素；校验尺寸/字节数 → `track_ref_build` → `distinct` 不足则拒绝（`distinct too low`）→ `bench_track_ref_commit`。
- `GET /api/track/ref.jpg`：设备端参考图缩略图，无参考图回 404。
- WS 新增 `{"type":"track_cmd","cmd":"start|stop|clear"}`：`start/stop` 只改 `auto_src` 并落 NVS，`clear` 清参考图与缩略图。
- 新增 `TRY_U8` 宏（先判值域再截断）与 9 个 `auto_src` / `track_*` 配置字段；URI 槽位 16（注释已更新为 14 个端点）。

### 5. 遥测与舵机仲裁 `main/wheel_bench_main.c`

- 新增 `TELEM_TYPE_TRACK = 4` 采集器，渲染 tracker 块：state、框 cx/cy/w/h、score/ncc/hist、速度、fps、lost、云台 yaw/pitch、参考图尺寸与 distinct、err，以及 `cfg` 子对象（给设置页回显）。
- `servo_auto_step()` 按 `auto_src` 三选一：IMU（原有行为）/ 物体跟随（直接取 `track_ctl` 输出，丢失时由它自己保持）/ 关闭（回中立位）。

### 6. 配置 `main/config_params.*`

- NVS blob 升 **v10（168B）**，追加 `auto_src` + `track_stream_div` + 7 个 float；v9（136B）仍可解、缺失字段取默认（`auto_src=IMU`，**升级后云台行为不变**）。
- 默认值：`auto_src=IMU`、`fov 65°`、`kp 2.0`、`kd 0.1`、`max_rate 60°/s`、`deadband 6px`、`score_thr 0.35`、`ncc_thr 0.55`、`stream_div 2`；各字段取值范围宏与前端表单 min/max 一一对应。

### 7. 前端 `main/www/index.html`

- 新增「物体跟随」tab：跟踪状态徽标（空闲/搜索中/已锁定/丢失）、score/ncc/hist/fps/丢失计数、云台 yaw/pitch、目标框、目标速度、参考图尺寸、错误行；`开始跟随 / 停止跟随 / 清除参考图` 按钮。
- 参考图流程：选图 → canvas 拖框（框内拖动平移、框外重画）→ 裁剪 → 缩放到长边 ≤96、短边 ≥16 → 转 RGB565 小端 → POST；显示设备上的参考图缩略图；失败/判别力不足有文字反馈。
- 设置页新增「物体跟随配置」卡片（云台跟随来源下拉 + 8 个参数 + 应用按钮，带 dirty 防覆盖）。
- 图传与物体跟随两页共用同一套预览元素与同一条 MJPEG 流（`camTabActive()`）；窄屏 tab 换行适配。

### 8. 其他

- `main/CMakeLists.txt` 接入 `bench_track.c` 与 `tracker` 组件；`wheel_config.h` 新增 `WHEEL_TRACK_CORE/PRIO/STACK`；`CMakeLists.txt` 版本 1.6.0 → 1.7.0（本轮 P1 收尾 → **1.7.1**）。
- `tests/native/CMakeLists.txt` 新增 `track_ref` / `track_detect` / `track_ctl` 三个测试程序（tracker 源文件带 `-O2`）。

---

## 三、验证状态

| 项 | 状态 | 证据 |
|---|---|---|
| 原生单测 | **17/17 通过** | `ctest` 全绿；上一轮红的 `test_v9_blob_migrates_to_track_defaults` 已修（见下） |
| tracker 三套单测 | 全绿 | `track_ref` / `track_detect` / `track_ctl` 均 Passed；含状态机、定位精度、0.7×/1.4× 尺度、干扰物、LOST 宽限、参数校验、单帧耗时预算（宿主机 320×240 ≤3ms，作为 S3 ≤30ms 的代理指标） |
| 固件整体编译 | **已通过** | `idf.py build` exit=0、无 error/warning；`bench_track.c` / 新 HTTP 端点 / tracker 遥测块 / 新前端都进了编译器；`project_description.json` 为 1.7.1；bin 0x115420 B（分区余 73%） |
| 真机联调 | **完全未做** | 上传参考图、绿框、云台闭环、RGB565 字节序、舵机方向与中立位、实际帧率、PSRAM 余量均未实测（本轮用户明确先不烧录） |
| 手机浏览器实测 | 未做 | 拖框/上传/缩放/回显未在真机浏览器验证 |

### 上一轮红测试的修法

`test_v9_blob_migrates_to_track_defaults` 原先往 136 字节缓冲里调 `cfg_params_pack`，而 v10 的 pack 要求 `len >= 168`，直接返回 `ESP_ERR_INVALID_ARG`。v10 只在 v9 尾部追加字段、前 136 字节布局不变，所以改成**按 v10 打包到 168B → 截断到 136B → 改回首字节 9** 来构造旧 blob；没有放宽 pack 的长度守卫（放宽会让 v10 段越界写）。

---

## 四、未完成 / 待办（按优先级）

### P0 — 收尾必做

1. ~~**修红测试**~~ ✅ 已修（见三）。
2. ~~**全量编译固件**~~ ✅ 已通过，版本 1.7.1。
3. **真机联调三件事**：① 手机上传参考图 → 设备缩略图回显；② 画面出现绿框且位置正确（重点验 RGB565 大小端、`fmt2jpg` 红蓝是否互换、`set_vflip` 方向）；③ 云台把物体带到画面中心（重点验 yaw/pitch 符号、`servo_auto_invert`、中立位脉宽、`WHEEL_SERVO_AUTO_MAX_DEG`）。
4. **实测性能与内存**：追踪档实际帧率、PSRAM 余量（QVGA 两槽各 153.6KB + 快照 32KB + ctx 约 84KB）。

### P1 — 设计层面（本轮已处理 5/6/8/9/10，剩 7）

5. ~~**控制限幅与舵机量程不一致**~~ ✅ `ctl_cfg_build()` 把 `max_angle_deg` 钉成 `WHEEL_SERVO_AUTO_MAX_DEG`（30°）。目标角本身就是积分器状态、每拍都被夹在限幅内，不存在"藏在限幅后面的积分"需要额外泄放；限幅对齐执行器量程后，"顶在到不了的角度"的问题消失。
6. ~~**切换跟随来源时云台跳变**~~ ✅ 新增 `bench_track_ctl_takeover()`：采样任务在 `auto_src` 切到 TRACK 的那一拍，用上一拍输出脉宽反算当前舵机角（`servo_auto_angle_from_us`，含 invert 镜像）交给 track 任务；`track_ctl_reset` 由 track 任务在下一轮循环开头落地，落地前状态快照不回写旧输出（避免闪回中立位一拍）。上电第一拍（快照还是全 0）用 `s_auto_src_prev = 0xFF` 排除。
7. **一批参数没接到配置/页面**（未处理）：`track_ctl` 的 `min_score`；`track_detect` 的 `hist_thr`、`min_box_px`、`max_box_px`、`lock_frames`、`lost_grace`、`local_ratio`、`alpha`、`beta`；`hold_ms` 在 `track_ctl.h` 里仍标注为"保留字段"未实现。`max_angle_deg` 已改为从舵机量程推导，不再需要配置项。
8. ~~**`bench_cam_raw_drops()` 没有出口**~~ ✅ track 任务每帧把计数读进状态快照，tracker 遥测块新增 `drops`，页面「物体跟随」新增「取帧丢帧」。
9. ~~**`s_ref_px` 像素副本只写不读**~~ ✅ 已删（省最多 18KB PSRAM），`bench_track_ref_commit` 只留缩略图。
10. ~~**追踪档分辨率跟随相机配置**~~ ✅ 只在 QVGA 下进追踪档；VGA/SVGA 时保持 JPEG 档并把原因写进状态（"追踪仅支持 QVGA，请先把相机分辨率改为 QVGA"），不偷偷改用户的相机分辨率。依据：框尺寸门限（16..160px）与 24×24 模板按 QVGA 标定，更高分辨率下同一物体的框翻倍落到门限外，且单帧耗时与 ctx 内存同比例放大。

### P2 — 文档与增强

11. `README.md` 未提物体跟随；`docs/` 下没有 tracker 专项设计文档（只有 `CAMERA_DESIGN.md` 4.5.2 补了相机侧）。
12. 鲁棒性未验证：遮挡、相似干扰物、光照变化、多目标；参考图目前只支持单张。
13. 上一次会话记录中"需要用户确认的三个关键决策点"没有在仓库里留痕，建议补进设计文档，避免后续接手时丢失上下文。

---

## 五、需求 feature 对照

| 需求 | 状态 | 说明 |
|---|---|---|
| 1. 手机浏览器上传指定物体特征图 | 代码完成，未实测 | 选图→拖框→裁剪→缩放→RGB565→`POST /api/track/ref`；设备存 LUT+模板与缩略图；判别力不足会拒绝 |
| 2. 浏览器看追踪信息 + 视频绿框 | 代码完成，未实测 | tracker 遥测块 + 设备端画绿框后软件编码发布；与图传页共用同一条 MJPEG 流 |
| 3. 自动调云台让物体居中 | 代码完成，未实测 | `track_ctl` 出目标角 → `servo_auto_step` 按 `auto_src=TRACK` 喂两路自控舵机；限幅已对齐舵机量程、切换来源已从当前角度接管 |

---

## 六、建议的下一步

上真机做 P0 的 3、4（烧录 v1.7.1）：先看启动日志里 `track` 任务与两个新端点是否正常，再按"上传参考图 → 绿框位置 → 云台居中"的顺序逐项验；P1 第 7 条（高级参数接配置）看真机手感再决定要不要做，P2 放到功能跑通之后。
