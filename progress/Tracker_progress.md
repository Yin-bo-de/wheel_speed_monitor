# 物体跟随（Tracker）需求 — 完成进展

- 需求来源：`Prompts/Tracker.md`
- 整理时间：2026-12-13
- 一句话结论：**预览链路已打通：追踪档采集/发送 7.9fps、预览编码 37ms，跟满相机上限；状态机已能锁上（SEARCH→TRACK），但会再丢（TRACK→LOST），下一步靠分数日志定位丢失原因并调门限。固件 v1.9.1 编译通过（零警告），宿主机单测 17/17。**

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
- 参考图交接：httpd 写、`track_task` 落到 ctx（ctx 随帧尺寸创建，可能晚于上传，所以是"交接"而非同步落地）；JPEG 缩略图放 PSRAM。
- 状态快照（`bench_track_status_t`）用短临界区保护，供遥测渲染与舵机仲裁读取；含 `proc_us` / `enc_us` 耗时（定位 track 任务瓶颈用）。

### 4. 接口 `main/bench_http_server.c`

- `POST /api/track/ref?w=&h=`：body 为 W×H×2 字节 RGB565 小端原始像素；校验尺寸/字节数 → `track_ref_build` → `distinct` 不足则拒绝（`distinct too low`）→ `bench_track_ref_commit`。
- `GET /api/track/ref.jpg`：设备端参考图缩略图，无参考图回 404。
- WS 新增 `{"type":"track_cmd","cmd":"start|stop|clear"}`：`start/stop` 只改 `auto_src` 并落 NVS，`clear` 清参考图与缩略图。
- 新增 `TRY_U8` 宏（先判值域再截断）与 9 个 `auto_src` / `track_*` 配置字段；URI 槽位 16（注释已更新为 14 个端点）。

### 5. 遥测与舵机仲裁 `main/wheel_bench_main.c`

- 新增 `TELEM_TYPE_TRACK = 4` 采集器，渲染 tracker 块：state、框 cx/cy/w/h、score/ncc/hist、速度、fps、lost、云台 yaw/pitch、参考图尺寸与 distinct、err，以及 `cfg` 子对象（给设置页回显）。
- `servo_auto_step()` 按 `auto_src` 三选一：IMU（原有行为）/ 物体跟随（直接取 `track_ctl` 输出，丢失时由它自己保持）/ 关闭（回中立位）。

### 6. 配置 `main/config_params.*`

- NVS blob 升 **v11（172B）**：v10（168B）追加 `auto_src` + `track_stream_div` + 7 个 float；v11 再追加 `track_hist_thr`。v9/v10 仍可解、缺失字段取默认（`auto_src=IMU`，**升级后云台行为不变**）。
- 默认值：`auto_src=IMU`、`fov 65°`、`kp 2.0`、`kd 0.1`、`max_rate 60°/s`、`deadband 6px`、`score_thr 0.35`、`ncc_thr 0.55`、`hist_thr 0.40`、`stream_div 2`；各字段取值范围宏与前端表单 min/max 一一对应。
- **`hist_thr` 为什么必须接出来**：原先写死在 tracker 组件里（搜索态 0.60），而 `cand_quality` 要求 score/ncc/hist **三项全过**才给质量分。手机拍的参考图与实拍画面光照/白平衡不是同一套，直方图交集天然偏低——真机实测 hist 只有 0.2，离 0.60 差三倍，检测永远锁不上。用户能调 score/ncc 却碰不到这道闸，排查时完全摸不到方向。

### 7. 前端 `main/www/index.html`

- 新增「物体跟随」tab：跟踪状态徽标（空闲/搜索中/已锁定/丢失）、score/ncc/hist/fps/丢失计数、云台 yaw/pitch、目标框、目标速度、参考图尺寸、错误行；`开始跟随 / 停止跟随 / 清除参考图` 按钮。
- 参考图流程：选图 → canvas 拖框（框内拖动平移、框外重画）→ 裁剪 → 缩放到长边 ≤96、短边 ≥16 → 转 RGB565 小端 → POST；显示设备上的参考图缩略图；失败/判别力不足有文字反馈。
- 设置页新增「物体跟随配置」卡片（云台跟随来源下拉 + 8 个参数 + 应用按钮，带 dirty 防覆盖）。
- 图传与物体跟随两页共用同一套预览元素与同一条 MJPEG 流（`camTabActive()`）；窄屏 tab 换行适配。

### 8. 其他

- `main/CMakeLists.txt` 接入 `bench_track.c` 与 `tracker` 组件；`wheel_config.h` 新增 `WHEEL_TRACK_CORE/PRIO/STACK`；`CMakeLists.txt` 版本 1.6.0 → 1.7.0 → **1.9.1**（1.7.x P1 收尾，1.8.x 真机排查与发布缓冲修复，1.9.0 直方图门限接配置 + 耗时遥测，1.9.1 预览编码与检测分核并行）。
- `tests/native/CMakeLists.txt` 新增 `track_ref` / `track_detect` / `track_ctl` 三个测试程序（tracker 源文件带 `-O2`）。

### 9. 性能重构（v1.9.1）：预览编码搬进发布任务

真机反馈「进入跟随模式后帧率太低、基本无法测试」。原来的循环把检测和软件 JPEG 编码串在 track_task（Core0）里：`track_process` + `fmt2jpg` 的耗时逐帧相加，预览帧率被全图搜索拖死（grab 7.9fps，send 只有 1.4fps）。

改动（职责重新划分，不动检测算法）：

- **预览编码移到 `cam_publish_task`（Core1）**：发布任务填好原始帧槽后，用 track 任务给的检测框画绿框、编码、发布。检测在 track 任务（Core0）继续跑，两个核并行。
- **先交帧再编码**：v1.9.1 第一版真机日志暴露了第一版的漏洞——槽是编码完才标 ready 的，检测实际上还在等编码（`loop=5.3fps`、`proc≈73ms`、`enc≈115ms`、`send=2.6fps`）。现在拷完帧立刻 `seq++ + ready + notify`，检测先跑，编码在另一个核上读同一帧做预览，互不等待。
- **预览固定缩到 1/2 分辨率（160×120）再编码**：真机实测 320×240 软件编码约 115ms，而一个采集帧只有 125ms，全尺寸编码会把发布任务占满。1/2 缩放的编码耗时约 1/4，画框也画在缩放后的缓冲上；原始槽只读，检测拿到的像素不会被绿框改动。快照仍按原始分辨率、无框编码。
- **没有流客户端时不编码**：CPU 全留给检测；快照仍由发布任务编码。
- **编码质量封顶 jpge 65**（`TRACK_PREVIEW_QUALITY_MAX`）：320×240 监看足够；快照仍用用户画质。
- **编码暂存复用 PSRAM**：`fmt2jpg_cb()` + 预分配缓冲，去掉每帧 128KB 的内部堆 malloc。
- **追踪档发送不再走 `cam_rate` 网络自适应**：软件编码帧比传感器 JPEG 大，容易被误判成拥塞把预览压到 1–2fps；网络慢时交给 TCP 背压。追踪期间也不喂 `cam_rate`，避免切回 JPEG 档时带着降速值。
- **预览编码分频默认 1**（每帧都发），页面文案改成「预览编码分频」。NVS 里仍是旧值 2 的设备，需要到设置页把它改成 1。
- **新增 5 秒耗时日志**：`track 5s: loop=… proc avg/max=… enc=… state=… score/ncc/hist=… box=… drops=…`，一眼定位是检测还是编码慢。
- **新增状态切换日志**：`state 2 -> 3: score=… ncc=… hist=… box=… lost=…`，锁上/丢失瞬间的分数都留着，调门限不用盲调。

### 10. 追踪质量排查（v1.9.1 第二版真机日志）

日志序列（节选）：

```
state 1 -> 2: score=0.58 ncc=0.73 hist=0.29 box=16x16
track 5s: loop=6.3fps proc=127.9ms ... score/ncc/hist=0.81/0.69/0.35 box=10x10
state 2 -> 3: score=0.08 ncc=0.55 hist=0.06 box=10x10
state 1 -> 2: score=0.41 ncc=0.77 hist=0.17 box=16x16
state 2 -> 3: score=0.20 ncc=0.50 hist=0.02 box=10x10
```

三个结论：

1. **锁上后框在逐帧缩水**：16→14→10→9→7px。`refine_local` 允许把框缩到 `min_box_px`（16）以下，而 24×24 模板套在 7–10px 的框上等于强行上采样，直方图里只剩背景，`hist` 从 0.35 崩到 0.05——`ncc` 还挂在 0.5 也没用，三项全过才给质量分。修法：细化结束后把框按宽高比夹回 `[min_box_px, max_box_px]`，中心不动。宿主机新增 `test_static_target_scale_stable`（48px/20px 静止目标 40 帧），尺度不再漂。
2. **目标在画面里太小**：锁上时框只有 14–16px（正好是 `min_box_px` 下限），说明画面里的目标本身只有十几像素，或者参考图裁得比实际目标大。这个尺寸下跟踪本来就不稳，调门限只能让它锁得更久、不能变准。**需要把目标在画面里做到 40–60px 以上**（靠近、换大目标/标记），参考图也按目标实际大小裁紧。
3. 用户的 hist 门限显然已经压得很低（hist=0.17 都能锁上，默认搜索态是 0.40），误锁风险高；目标变大、参考图裁干净后应把 hist 提回 0.30–0.40。

### 11. 优化方案阶段 0+1（v1.10.0，待真机验证）

方案文档 `docs/2026-12-15-物体跟随识别准确率与速度优化方案.md` 的阶段 0 和阶段 1（W1/W2/W3/W4）已实现，未改检测门限语义：

- **W1 分阶段遥测**：`track_result_t` 新增 `prof_integ_us` / `prof_coarse_us` / `prof_verify_us` / `prof_refine_us` / `prof_refine_calls`，通过 `track_set_clock()` 注入可选时钟（不注入恒为 0）；`bench_track` 的 5 秒日志追加四阶段均值（ms）和 `int_free` / `int_largest` / `psram_free`（窗口平均），用来验证「PSRAM 随机访问是大头」的假设并决定后续内部 SRAM 工作区大小。
- **W2 提速**：`sdkconfig.defaults` 切 `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y`（删 `sdkconfig` 重生成已确认 240）；tracker 组件源文件单独 `-O2`（compile_commands 里 `-Os` 后跟 `-O2`，后者生效）。
- **W3 细化预算**：先对全部候选做一次 `verify_cand`，按 `score+ncc+hist`（0.02 量化、相近保持粗扫顺序）排序，只对预算内的候选跑 `refine_local`（SEARCH 最多 2、TRACK/LOST 最多 1），命中即停；未细化的候选按初步指标参与「离门限最近」上报。
- **W4 前端**：物体跟随页加「从设备画面取参考图」按钮（`/cam/snapshot`，503 按 1200/2200ms 重试），与本地选图共用裁剪上传流程，并用换图代数防止旧快照覆盖新图；提示补「目标占 40–60px 以上、参考图裁紧」。
- 宿主机单测 17/17 通过（`track_detect` 新增 `test_profiler_stage_times`、`test_refine_budget`，13 个用例）；`idf.py build` 零告警，版本 1.10.0。真机效果待烧录后看 5 秒日志的新字段与锁定表现。

### 12. 真机验证后的修复与 M1a（v1.10.1，待真机验证）

v1.10.0 真机日志：提速达标（proc avg 43–73ms、loop/send 7.9fps、drops 0）；阶段耗时 integ≈12ms、coarse 19–35ms、verify 2–3ms、refine 15–48ms；内部 SRAM free 115–132KB。hist 升到 0.39–0.62（设备快照参考图有效），但日志暴露两个框尺寸 bug：宽跌到 16 以下（9x37、6x30）与非方形目标尺度棘轮（16x26 一路涨到 16x55）。

- **框尺寸统一夹取**：`box_size_clamp` 把宽夹进 [min,max]、高按 `ctx->ref.aspect` 推导（参考图比例作锚点）；`box_clamp_cand` 用于 `refine_local` 末尾和兜底分支里未细化的候选；`filter_clamp_state` 在 `filter_update` 三条路径末尾夹平滑状态并清掉把框继续顶出边界的尺寸速度；`search_local` 的 base 下限 8 按比例整体放缩。新增 `test_nonsquare_static_scale_stable`（参考 32x48、目标 16x26/20x30 跑 40 帧；在旧代码上可复现失败）。
- **前端参考图旋转**：`trkSnap` 取到的设备快照按预览 `camRotation` 旋转后显示/框选（`trkRotateToCanvas`，`trkImgW/H` 兼容 canvas），上传前按 `-camRotation` 转回相机原始方向（`trkRotateRgba`，90/270 交换宽高）；本地选图 `trkImgRot=0` 行为不变。
- **M1a ctx 进内部 SRAM**：`bench_track_start` 预分配 `track_ctx_size(320,240)` 到 `MALLOC_CAP_INTERNAL`（失败回退 PSRAM），`ctx_rebuild` 优先接手预分配块或现试内部堆，日志标注 `INTERNAL`/`PSRAM` 及分配时的 int_free/int_largest。
- **5 秒日志拆两行**：`track 5s:` 主状态 + `track 5s mem:` 阶段耗时/堆余量/`refine_n`（每帧平均细化次数），避免串口 ~200 字符截断。
- 宿主机单测 17/17（tracker 14 个用例）；`idf.py build` 零告警，版本 1.10.1。待真机确认：预分配是否成功、ctx 是否落在 INTERNAL、integ/coarse/refine 耗时变化、框尺寸是否稳定在 [min,max]。

### 13. 阶段 2 准确率体系：M2 综合评分 + M3 颜色容忍（v1.11.0，待真机验证）

v1.10.1 真机日志：M1a 生效（prealloc ok，int_free 131823 / int_largest 59392 → 运行期 ~41KB / ~19KB，proc avg 38–52ms），框尺寸 bug 已消失（宽高比与参考图一致）；但锁上 13s 后在 `score=0.19 ncc=0.62 hist=0.35` 丢锁（ncc 一直高，颜色两项掉到门限下），SEARCH 里最优候选 `score 0.28–0.31 / ncc 0.41–0.49 / hist 0.32–0.46` 差 score 一点锁不上。

- **M2 综合评分门限**（`track_detect.c`，无新增配置项）：三项硬与门改为「单项硬下限（基准门限 ×0.5）+ 加权综合分（score 0.25 / ncc 0.45 / hist 0.30）≥ 三项门限的同一加权和」；原来三个门限值照旧生效，旧 NVS 不用迁移。`cands_rank` 预筛改为硬下限为主、保留旧 score 门限兜底（粗扫阶段 ncc 未细化会偏低）。SEARCH 加 ratio test（第二通过候选与 best 综合分差 <0.05 判歧义不锁）、连续命中位置一致性（跳变 >2×框尺寸计数重算）；TRACK/LOST 加运动残差门控（偏离预测中心 > max(1×框尺寸, 24px) 判未命中）。候选统一夹取移到初次 verify 之前修掉指标与框不一致。
- **M3 颜色容忍**（`track_ref.c`）：`accumulate()` 软分箱——自身 bin 全权重，H±1（环绕）/S±1/V±1 各 1/4；参考图建模与 `track_ref_hist_match` 共用同一核，`track_ref_backproject` 仍单次查表；`track_ref_t` 无新字段。
- 宿主测试 17/17 通过：track_detect 18 个用例（新增 `test_ambiguous_targets_not_locked`、`test_jumping_hits_do_not_lock`、`test_motion_jump_rejected`、`test_combo_compensates_low_score`，旧代码上 4 个全部复现失败）；track_ref 7 个用例（新增 `test_exposure_shift_robustness`，旧代码 hist 0.088 / 反投影 0，新代码 0.24–0.29 / 63）。`idf.py build` 零告警，版本 1.11.0。待真机确认：同样场景下 ncc 高而 score 低时不再丢锁、丢锁后 SEARCH 能更快重锁。
- **v1.11.1 回归修复**：真机反馈锁定后云台几乎不跟、要挪到边缘才动。根因是 `track_ctl_update()` 还保留独立旧门 `res->score < cfg->min_score(0.3)` 当丢失处理并清 `primed`；M2 之后综合分放行的有效帧 score 可低到硬下限（约 0.12–0.29），被 ctl 二次否决 → holding 且下一帧只预热不积分。修法：删掉 `track_ctl_cfg_t.min_score` 与该条件，云台只看 `res->valid`（tracker 门限的唯一出口）；`test_track_ctl` 改成低 score 有效帧仍驱动积分的正向回归。宿主机 17/17，固件 1.11.1 零告警；2026-12-17 用户确认真机验证 OK。

### 14. 性能深化 M1b / M4 / M5（v1.11.2–v1.11.6，宿主机验证通过，待真机复测）

2026-12-17 用户确认 v1.11.1 真机验证 OK 后，按 `docs/2026-12-17-物体跟随性能深化实施计划.md` 实施（提交 `dc8900d`、`b573145`、`53282af`、`16e280d`、`924b7f9`）：

- **M1b ROI 缓存进内部 SRAM（v1.11.2）**：新增可选接口 `track_set_roi_cache(ctx, buf, bytes)`（NULL/0 关闭，行为与未设置完全一致）；`bench_track_start` 在 ctx 预分配后申请 12 KiB 内部 SRAM（独立启动日志 `track roi cache 12288 B ok/failed int_free=... int_largest=...`），`ctx_rebuild` 重新挂接；`refine_local` 开头 `roi_prepare` 把候选周围转 luma8 填缓存，`cand_ncc_fast` 每次调用按采样点包围盒判断命中，否则整次回退原帧路径；`track_result_t.prof_roi_calls` 与 `track 5s mem:` 日志新增 `roi_n`。宿主新增 5 用例（等价性、小缓冲回退、边缘/缩放回退、关闭与参数、命中率）：48px 锁定后 141 次 fast ZNCC 全部命中。
- **顺带修 hist 行距 bug**：`verify_cand` 调 `track_ref_hist_match` 时按 `w*2` 行距读 `ctx->patch`，而 patch 行距固定 `TRACK_PATCH_STRIDE=96`，`pw<48` 时错行并读到未初始化 padding（同一 40×40 patch padding 0xAA/0x00 得 hist 0.751/0.960，正确 dense 0.921）。新增 `track_ref_hist_match_stride(..., stride_bytes)`，原接口变 `stride=w*2` 薄封装，`verify_cand` 传 `TRACK_PATCH_STRIDE`。**真机 hist 数值会因此变化（更准），此前 M2 门限余量被这个 bug 压低。**
- **M4 ZNCC 整数化（v1.11.3）**：`track_ref_t` 加 `tpl_sum`/`tpl_sq_sum`（按最终 `tpl[]` 计算），新建 `track_ncc.c/.h` 提供标量 `track_ncc_score`（int32 累加 sumL/sumL2/sumLT，收口一次 sqrtf/除法）；宿主 240 组随机对拍误差 ≤1e-4，`test_frame_budget` TRACK 平均 0.268→0.224ms。S3 SIMD 未做。
- **M5-a px_bin 倒数 LUT（v1.11.4）**：`px_bin` 两处整数除法换 256 项定点倒数表乘法 + 无分支 ±1 修正，公开 `track_ref_px_bin`；宿主穷举 0x0000..0xFFFF 全部 65536 值与旧除法 100% 相等。宿主 x86 测耗时略升（有硬件除法），收益看真机 `integ`。
- **M5-b box_contrast Q10 定点（v1.11.5）**：新 `track_fast_math.h` 的 `track_contrast_q10`、`track_cand_t.contrast_q10`（int32），排序/细化比较点同步；宿主 1 万组随机对拍误差 ≤1 刻度、1 万对排序一致。
- **M5-c 精简回退（v1.11.6）**：试过「去 refine_local 末尾精确 3×3 收口」「search_scale 两轮合一轮」，宽范围 probe（2245 位置）显示单轮 scale 框尺寸最多差 6px、去精确收口使 34px 漏锁/边缘位移，按「不接受精度回退」两项均回退；保留 `track_result_t.prof_zncc_calls` 诊断计数与 `test_refine_accuracy_against_baseline`（覆盖 probe 暴露过差异的位置，对旧基线 0.01px 容差）。
- **M5-d 放弃**：`search_scale_pos` 粗到细（2×step 粗网格 + 细层 3×3 等 5 种变体，334 位置/2076 帧 probe）因 ZNCC 峰宽约 2px 且多近并列极值，36–151/334 位置中心 >1px 或尺寸 >2px（部分变体漏锁），全部不达标，保留全网格实现（refine_local 注释记结论）。

宿主测试 ctest 17/17（track_detect 28 用例、track_ref 9 用例），固件编译通过（v1.11.6）。

**真机验证（v1.11.6，2026-12-18 用户反馈跟踪速度、准确率、流畅度均正常）**：

- 启动：`track ctx prealloc 320x240 (83812 B) ok int_free=131807 int_largest=59392`、`track roi cache 12288 B ok int_free=119515 int_largest=47104`；出帧 `track ctx 320x240 (83812 B INTERNAL)`。
- TRACK 稳态（目标框约 16x28，refine_n=1.0）：`loop=7.9fps proc avg≈45ms enc≈26ms integ≈14.1ms coarse≈5.3ms verify≈4.2ms refine≈21ms roi_n=141.0 drops=0`；`int_free≈29–31KB int_largest≈15–17KB psram_free≈7.04MB`。对比 v1.10.1 基线：refine ~28→21ms、coarse TRACK 8–10→5.3ms；integ 11.7→14ms 略升（原因未复核）。
- `roi_n=141.0` 与预期一致（一次细化 141 次 fast ZNCC 全部命中）；hist 修复后命中时 hist 常见 0.5–0.77。
- 观察：WS 断连重连瞬间 `int_free` 掉到 19.3KB / `int_largest` 4.6KB（随后恢复到 24–30KB），同一窗口有一帧 `proc max=214.8ms`，无分配失败/重启/drops；目标框常为 16x28（贴近 min_box_px 下限），TRACK↔LOST 单帧抖动较频繁。

### 15. 追踪档 VGA（S1，v1.11.8–1.12.0，待真机验证）

按 `docs/2026-12-18-日志下载修复与追踪档VGA实施计划.md` 实施 S1：追踪档从 QVGA 320×240 升到 VGA 640×480 RGB565，搜索仍在 1/4 分辨率 160×120，细化/验证在 VGA 原分辨率像素上做。

- **B0（v1.11.8，提交 `a6328df`）**：`track_detect` 新增 `track_search_ds()`（320×240→2、640×480→4），9 处写死 `/2` 参数化为 `ctx->ds`，搜索分辨率恒 160×120、ctx 大小不变；`min_box_px/max_box_px`、`deadband_px`、运动门限与 `search_local` 最小基准统一按「320 宽基准像素」在组件内 ×`frame_w/320`（QVGA 1:1、VGA ×2），NVS/默认值/接口不变；`track_ctl` 针孔公式 VGA 角度等价复核通过。新增 `tests/native/test_track_detect_vga.c` 8 个 VGA 用例（ds/ctx 尺寸、VGA 锁定、运动、非方形尺度稳定、QVGA/VGA 相对等价、单帧预算、ROI 12KiB 大框回退、框单位）与 `test_track_ctl` 2 用例（deadband 6 等效 12px、同归一化偏移 VGA/QVGA 同角度）；QVGA 既有基线测试逐帧 0 差异。
- **B1（v1.11.9，提交 `7370894`）**：`bench_cam.h` 定义 `TRACK_CAM_RES = CFG_CAM_RES_VGA`（改回 `CFG_CAM_RES_QVGA` 即一键回退），追踪档强制 VGA；预览缩放按帧宽推导（VGA 4×4、QVGA 2×2 盒式平均，恒 160×120），`build_preview` 泛化且 scale=2 与原实现逐位一致；原始槽/发布/快照/编码缓冲按 VGA 614,400B 分配，快照保持 VGA 全分辨率无框编码；新增 copy/scale 诊断计时，`bench_track` 加第三行日志 `track 5s cam: copy= scale= psram_largest=`、`TRACK_CTX_PREALLOC 640x480`（ds=4 下 ctx 83844B 与 QVGA 同大小）。
- **B2（v1.12.0）**：前端提示/死区标签与注释、`telemetry.h`/`test_telemetry.c` 注释同步 VGA；`docs/CAMERA_DESIGN.md` 4.5.2、`docs/LOGGING_DESIGN.md` 更新；本文件与交接文档；`PROJECT_VER` 1.11.9→1.12.0。（A 部分日志下载修复见 v1.11.7，提交 `9cd5346`。）

宿主测试 `ctest` 18/18 通过（新增 `track_detect_vga`，共 18 个测试程序），固件 `idf.py build` 零告警。关键数字：原始槽 2×614,400B；VGA 追踪档 + 推流 PSRAM 小计约 4.72 MiB（QVGA 1.21 MiB，增量 3.52 MiB，按 `psram_free≈7.04MB` 余量约 3.5 MB）；tracker ctx 83844B（内部 SRAM，预分配 640x480）；ROI 缓存保持 12KiB，80–120px 大框自动回退原帧路径（结果不变，仅失去加速）。

**待真机验证清单**（计划 3.7 精简版）：

1. 启动/内存：`track ctx prealloc 640x480 (83844 B) ok`、`track roi cache 12288 B ok`、`camera on: vga, RGB565 track`、`raw slots ready: 640x480, 614400 B each`；`int_free/int_largest` 不低于 QVGA 基线，`psram_free` 预期 ≈3.5MB（≥2.5MB 通过），记录 `psram_largest`；30 分钟追踪+预览无分配失败/重启。
2. 帧率与耗时：`loop≈7.9fps`、`drops=0`；`proc avg ≤~55ms`（80–120px 目标）、`enc≈26ms`、`integ≈14ms`、`coarse≈5–6ms`、`verify≈4–6ms`、`refine` 实测（ROI miss 预期 25–30ms）；`copy/scale`（Core1）实测且 copy+scale+enc <125ms 有余量；`roi_n` 与框尺寸对照（大框≈0）。
3. 快照：`/cam/snapshot` 返回 640×480 JPEG（无框、颜色/方向正常），测全分辨率编码耗时（预期 0.4–0.5s）；页面「从设备画面取参考图」裁剪上传正常、方向正确、`distinct` 接受。
4. 准确率对比（同一目标/场景，QVGA 40–60px vs VGA 80–120px）：静止 30s、移动 30s 记录锁定耗时/保持率/状态切换、中心误差 mean/p95、框尺寸漂移、score/ncc/hist 余量；VGA 至少不劣于 QVGA 且余量有可量化改善。
5. 控制：VGA 下同一偏移云台角度与 QVGA 一致，默认死区 6（VGA 等效 12px）内云台不动，方向不变。
6. 回归与回退：停止跟随还原 `cfg_res`、切 JPEG 档预览正常、OTA/WS 重连/`stream_div` 回归；`TRACK_CAM_RES` 改回 QVGA 重烧回到 v1.11.6 基线。

### 16. VGA 卡顿排查、QVGA 回退与 VGA raw PLL 实验（v1.12.1–1.12.6，2026-12-18）

- **v1.12.1 VGA 基线真机**（`logs/log_20261218_23.log`）：`camera on: vga, RGB565 track`，上游 PLL 日志 `multiplier: 10, sys_div: 1, pre_div: 2`、`Calculated ... SYSCLK: 10000000 Hz` → 10e6/(2060×984)=4.93fps；实测 `base calibrated: 5 fps`、`grab fps=4.5–4.6 target=5`、`track 5s: loop=3.4–4.8fps`、`camstream send=4.7fps`，较 QVGA v1.11.6 的 7.9fps 慢约 40%，用户反馈更卡。根因：上游非 JPEG 分支 `framesize > HVGA` 选 `10/1/2`（VCO 100MHz、SYSCLK 10MHz），QVGA 分支才是 `8/1/1`（VCO 160MHz、SYSCLK 16MHz → 7.9fps）；交接/方案里的“VGA 约 8fps”沿用了 QVGA 数据。见 EXPERIENCE.md EXP-20261218-02。
- **v1.12.2 阶段一**（`b87c653`）真机效果：`copy` 103→30.6–42.7ms、`scale` 57→26.1–36.7ms、`enc` 21→26.2–29.1ms（合计约 85–108ms），Core1 的 181ms 瓶颈消失，但传感器 4.93fps 上限不变，`loop` 仍 4.7–4.8fps；三项均未达方案判据（≤25/≤15/≈21ms），当前 200ms 帧间隔不吃紧，若提到 8fps（125ms）余量只剩 17–40ms。
- **v1.12.4 方案 A：临时回退 QVGA 做 A/B 基线**（`logs/log_20261218_23 2.log` boot #98）：`TRACK_CAM_RES=CFG_CAM_RES_QVGA`，`ov5640: Set PLL: multiplier: 8, sys_div: 1, pre_div: 1`、`Calculated ... SYSCLK: 16000000 Hz`；`camera on: qvga, RGB565 track`、`track ctx 320x240`、`grab fps=6.4–7.5 target=8`、`track 5s: loop=6.7–7.3fps`（首窗口 5.5 含启动）、`camstream send=6.9–7.4fps`、`copy=7.5–7.7ms scale=7.3–7.6ms enc=25.5–30.3ms`、`drops=0`；用户确认帧率与流畅度恢复（`base calibrated` 行在日志中偶发丢行，`target=8` 表明校准到 8fps）。
- **v1.12.5 方案 B：VGA raw PLL 实验（失败并回退）**（`logs/log_20261218_23 3.log` boot #99）：给 VGA RGB565 显式套 QVGA 同款 `8/1/1`（VCO 160MHz、SYSCLK 16MHz、PCLK 8MHz），日志 `OV5640 PLL: VCO 160 MHz, SYSCLK 16 MHz, PCLK 8.00 MHz`、`banding recalibrated: hts=2060 vts=984 step50=77 max50=12 theory=8fps`、`camera on: vga, RGB565 track`，但随后 `camstream: stream end: frames=0 bytes=0`、`frame grab failed 3 times, camera state=fail`（重试仍失败），全程无 FB-OVF/EV-*-OVF，画面卡死黑屏。同参数 QVGA RGB565 正常、VGA RGB565 上游 10MHz 正常 → VGA RGB565 不能跑 SYSCLK 16MHz（机理未深挖，见 EXP-20261218-03）。
- **v1.12.6 当前状态**：`TRACK_CAM_RES` 固定回 `CFG_CAM_RES_QVGA`（`main/bench_cam.h`），`camera_drv.c` 恢复到 v1.12.3 原样（撤销 B 的全部改动），`PROJECT_VER=1.12.6`，编译零告警（用户自行烧录验证中）；后续 VGA 优化需另找能出帧的提帧方案，或先做 QVGA 侧优化。

---

## 三、验证状态

| 项 | 状态 | 证据 |
|---|---|---|
| 原生单测 | **17/17 通过** | `ctest` 全绿 |
| tracker 三套单测 | 全绿 | `track_ref` / `track_detect` / `track_ctl` 均 Passed；含状态机、定位精度、0.7×/1.4× 尺度、干扰物、LOST 宽限、参数校验、单帧耗时预算（宿主机 320×240 ≤3ms，作为 S3 ≤30ms 的代理指标） |
| 固件整体编译 | **已通过** | `idf.py build` exit=0、无 error/warning；`project_description.json` 为 1.9.1 |
| 真机：参考图上传 | **已验证** | 串口 `benchtrack: 参考图 96x55 distinct=0.34 thumb=2175 B` |
| 真机：RGB565 出帧 | **已验证** | `camera on: qvga, RGB565 track` → `track ctx 320x240 (83752 B PSRAM)` → `grab fps=7.9` 持续 |
| 真机：颜色/字节序 | **已验证** | 控制台预览颜色正常，红蓝未互换 |
| 真机：绿框 | **未出现** | hist 门限卡死（见下），已接进配置待调 |
| 真机：云台闭环 | 未做 | yaw/pitch 符号、`servo_auto_invert`、中立位脉宽均未实测 |
| 真机：性能 | **v1.9.1 第二版已验证** | `grab=7.9fps send=7.9fps enc=37ms loop=7.8fps`，已到采集上限；`proc` SEARCH≈83–108ms、TRACK≈95ms、LOST≈152ms（3 个候选都走 `refine_local`，是下一轮优化的目标） |
| 真机：状态机 | **能锁上，但会丢** | 日志 `1(SEARCH)→2(TRACK)→3(LOST)` 反复；锁上时框只有 14–16px，随后缩到 7–10px，`ncc≈0.5` 时 `hist` 先崩到 0.02–0.08。已修「细化把框缩到 min_box_px 以下」并加静止尺度稳定性测试 |
| 手机浏览器实测 | 未做 | 拖框/上传/缩放/回显未在真机浏览器验证 |

### 真机踩到的三个坑（都已定位并修掉）

**① RGB565 档一帧不出 —— PLL 修复参数只对 JPEG 档成立**

现象：`camera on: qvga, RGB565 track` 之后连续三次 `cam_hal: Failed to get frame: timeout` → `frame grab failed 3 times` → 相机进 fail 状态 → 重 init 再超时。

关键判据：全程**没有** `FB-OVF` / `FB-SIZE` / `EV-*-OVF` 任何报错。这三类是 `ESP_CAMERA_ETS_PRINTF` 直写 UART、不会被日志级别吞掉的，说明 `frame_buffer_queue` 从未被喂过帧——不是缓冲吞吐问题，是传感器压根没往 DMA 送数据。DMA 几何本身是自洽的（`node_size 3840 = 6 行×640B`、`half_buffer 15360 = 24 行`、`total_cnt 10 = 153600/15360`）。

根因：`camera_drv` 的 PLL 修复（VCO 606 / SYSCLK 30 / PCLK 10.11）是在 `esp_camera_init` 写完上游 PLL 之后**叠加**上去的，这套参数只在 JPEG 档验证过。RGB565 档跳过叠加、保持上游 PLL（VCO 160 / SYSCLK 16 / PCLK 8）后立刻正常出帧。

→ 修法：`CAM_OV5640_RAW_SKIP_PLL_FIX` 从诊断开关转正，RGB565 档固定不叠加。代价是帧率受上游 PLL 限制（实测 8fps）。要提帧率得另找一组 RGB565 能吃住的参数，不能复用 JPEG 档这组。

**② 带框预览整帧被丢 —— 发布缓冲按传感器 JPEG 的余量分配**

现象：`track frame 38874 B exceeds publish buffer 32768 B, dropped`，`camstream: stream end: frames=0 bytes=0`。

根因：发布缓冲按 `camera_drv_max_jpeg(res)` 分配（QVGA 32KB），那是给**传感器直出 JPEG** 留的余量。追踪档的 JPEG 是 track 任务用 `fmt2jpg` 从 RGB565 **软件编码**的，体积分布完全不同。

→ 修法：`pub_cap_for(res, track)` —— 追踪档按原始帧大小（w×h×2）给足，快照缓冲同样处理。软件编码的上界就是原始帧本身。

**③ 控制台 WebSocket 反复断开重连 —— 非法 UTF-8 文本帧**

现象：连接建立 → 收到 `log_clock` / `cam_preview` → 约 170ms 后 `WS client disconnected fd=51` → 1 秒后重连，周期约 1.2s。

根因：追踪档拒绝提示语是 58 字节中文，而状态 `err` 字段只有 40 字节，`snprintf` 按字节截断在字符中间，留下孤立引导字节。WebSocket 文本帧含非法 UTF-8 时浏览器按 RFC 6455 直接掐断连接。

→ 修法：`err` 扩到 96 字节，并在 `status_set_err` 里回退到最后一个完整字符边界（宿主机 20 组「消息×容量」组合验证全部合法）。

### 绿框为什么还没出现

`cand_quality` 要求三项全过，真机实测 score=0.2 / ncc=0.4 / hist=0.2，hist 离写死的 0.60 差三倍。已把 `hist_thr` 接进配置（默认降到 0.40）。

另外发现**未命中时上报的候选是错的**：原来报 `cands.c[0]`，而候选表按**对比度**排序，c[0] 多半是背景边缘——用户看到的那组数很可能根本不是目标本身，照着它调门限是盲调。已改为报「离门限最近」的候选（三项里缺口最大的那项决定差距，取该值最大者）。

**性能问题与门限强相关**：`track_process` 里每个过了 score 线的候选都要走 `refine_local`（几十次模板匹配）。把 score 从默认 0.35 降到 0.1 后过线候选暴增，CPU 多烧好几倍——这是发热和卡顿的直接来源。同时检测锁不上就永远停在 SEARCH（全图多尺度扫描，最贵的模式），锁进 TRACK 后只做局部搜索，便宜得多。**修好检测本身就是修性能。**

---

## 四、未完成 / 待办（按优先级）

### P0 — 收尾必做

1. ~~**修红测试**~~ ✅ 已修。
2. ~~**全量编译固件**~~ ✅ 已通过，版本 1.9.0。
3. **真机联调三件事**：
   - ~~① 手机上传参考图 → 设备缩略图回显~~ ✅ 已验证（`参考图 96x55 distinct=0.34`）
   - ② 画面出现绿框且位置正确 —— **当前卡点**。字节序/颜色已验证正常，hist 门限刚接进配置，烧 v1.9.0 后调门限验证；再验 `set_vflip` 方向
   - ③ 云台把物体带到画面中心（重点验 yaw/pitch 符号、`servo_auto_invert`、中立位脉宽、`WHEEL_SERVO_AUTO_MAX_DEG`）
4. **实测性能与内存**：追踪档 8fps（上游 PLL 上限）、PSRAM 余量未测。track 任务是瓶颈（`grab 7.9fps` vs `send 1.4fps`），已加 `proc_us`/`enc_us` 遥测定位耗时分布。

### P1 — 设计层面（已处理 5/6/7 部分/8/9/10）

5. ~~**控制限幅与舵机量程不一致**~~ ✅ `ctl_cfg_build()` 把 `max_angle_deg` 钉成 `WHEEL_SERVO_AUTO_MAX_DEG`（30°）。目标角本身就是积分器状态、每拍都被夹在限幅内，不存在"藏在限幅后面的积分"需要额外泄放。
6. ~~**切换跟随来源时云台跳变**~~ ✅ 新增 `bench_track_ctl_takeover()`：采样任务在 `auto_src` 切到 TRACK 的那一拍，用上一拍输出脉宽反算当前舵机角（`servo_auto_angle_from_us`，含 invert 镜像）交给 track 任务；`track_ctl_reset` 由 track 任务在下一轮循环开头落地，落地前状态快照不回写旧输出（避免闪回中立位一拍）。上电第一拍（快照还是全 0）用 `s_auto_src_prev = 0xFF` 排除。
7. **一批参数没接到配置/页面**（部分处理）：~~`hist_thr`~~ ✅ 已接（blob v11）；`track_ctl` 的 `min_score`；`track_detect` 的 `min_box_px`、`max_box_px`、`lock_frames`、`lost_grace`、`local_ratio`、`alpha`、`beta`；`hold_ms` 在 `track_ctl.h` 里仍标注为"保留字段"未实现。`max_angle_deg` 已改为从舵机量程推导，不再需要配置项。
8. ~~**`bench_cam_raw_drops()` 没有出口**~~ ✅ track 任务每帧把计数读进状态快照，tracker 遥测块新增 `drops`，页面「物体跟随」新增「取帧丢帧」。
9. ~~**`s_ref_px` 像素副本只写不读**~~ ✅ 已删（省最多 18KB PSRAM），`bench_track_ref_commit` 只留缩略图。
10. ~~**追踪档分辨率跟随相机配置**~~ ✅ 开启物体跟随时 `bench_cam` 把**生效**分辨率强制成 QVGA 并重 init，配置里的 `cam_res` 不动，停止跟随后自动还原。遥测 `sys.cam` 同时报 `res`（生效）与 `res_cfg`（配置），设置表单回显配置值，状态行标出"物体跟随中，自动切到该分辨率"。

### P2 — 文档与增强

11. `README.md` 未提物体跟随；`docs/` 下没有 tracker 专项设计文档（只有 `CAMERA_DESIGN.md` 4.5.2 补了相机侧）。
12. 鲁棒性未验证：遮挡、相似干扰物、光照变化、多目标；参考图目前只支持单张。
13. 上一次会话记录中"需要用户确认的三个关键决策点"没有在仓库里留痕，建议补进设计文档，避免后续接手时丢失上下文。
14. **追踪档帧率优化**：8fps 受上游 PLL 限制。要提帧率得找一组 RGB565 能吃住的 PLL 参数（不能复用 JPEG 档那组），或减少 `search_global` 的尺度数 / 加大扫描步长。

---

## 五、需求 feature 对照

| 需求 | 状态 | 说明 |
|---|---|---|
| 1. 手机浏览器上传指定物体特征图 | **已实测通过** | 选图→拖框→裁剪→缩放→RGB565→`POST /api/track/ref`；真机 `distinct=0.34` 接收成功，缩略图回显正常 |
| 2. 浏览器看追踪信息 + 视频绿框 | **部分实测** | tracker 遥测块正常；RGB565 出帧正常、颜色正确；**绿框未出现**（hist 门限卡住，已接进配置待调） |
| 3. 自动调云台让物体居中 | 代码完成，未实测 | `track_ctl` 出目标角 → `servo_auto_step` 按 `auto_src=TRACK` 喂两路自控舵机；限幅已对齐舵机量程、切换来源已从当前角度接管 |

---

## 六、建议的下一步

烧 v1.9.1 后（预览链路已验证，当前重点转到追踪效果）：

1. **先把目标在画面里放大到 40–60px 以上**（靠近、换大目标/标记），参考图按目标实际大小裁紧。日志里锁上时框只有 14–16px，7–10px 的框配 24×24 模板本来就不稳，调门限救不回来。
2. 再复现一次「锁上又丢」，抓这两行：
   - `state 1 -> 2: score=… ncc=… hist=… box=…`（锁上瞬间的余量）
   - `state 2 -> 3: score=… ncc=… hist=… box=… lost=…`（丢失瞬间哪一项掉下去）
   没命中时 tracker 报的是「离门限最近」的候选，哪项缺口最大就是卡住的闸门。
3. 按缺口调门限：hist 掉得多就降「直方图门槛」，ncc 掉得多就降 NCC；**score 不建议低于 0.25**。目标变大、参考图干净后，hist 应该能提回 0.30–0.40。
4. **检测耗时**：SEARCH≈83–108ms、TRACK≈95ms、LOST≈152ms。`proc` 的大头是 `refine_local` 里直接读 PSRAM 原帧的 24×24 ZNCC 采样，下一步可把采样改到半分辨率 luma 缓存（19KB，进 cache），预计砍掉一半以上；这属于提速，不改追踪结果。
5. 绿框稳定后再验云台闭环（yaw/pitch 符号、`servo_auto_invert`、中立位脉宽）。

P1 第 7 条剩余参数（`min_box_px` / `lock_frames` / `lost_grace` 等）等手感出来再决定要不要接；P2 放到功能跑通之后。
