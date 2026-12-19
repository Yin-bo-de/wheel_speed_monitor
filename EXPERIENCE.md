### EXP-20261217-01 预览旋转只在显示层，参考图上传前要转回相机方向
- 场景：index.html 跟随页取参考图 + 预览旋转（wheelCamRotation，现场 180°）。设备帧、/cam/snapshot、tracker 帧都是相机原始方向，ZNCC 模板必须同向。
- 做法：trkSnap 先把快照按 camRotation 转到离屏 canvas（trkRotateToCanvas，90/270 换宽高）再进裁剪，记 trkImgRot；trkUpload 用 (360−trkImgRot)%360 转回（trkRotateRgba）再转 RGB565；本地文件 trkImgRot=0。
- 验证：node --check 通过；真机方向与锁定待验证。参考：main/www/index.html。

### EXP-20261217-02 tracker 框尺寸夹取以参考图宽高比为锚，不能只夹测量框
- 场景：components/tracker/track_detect.c 真机跟踪日志。
- 现象/根因：宽跌破 min（如 9x37、6x30）或非方形目标高度逐帧棘轮（16x26→16x55），因夹取只作用于细化后的框，α-β 平滑状态和未细化粗扫候选没夹，且按候选自身比例换算高度会把半分辨率取整误差逐帧放大。
- 做法：box_size_clamp 以 ref.aspect 为锚（宽 ∈ [min_box_px, max_box_px]，高 = w / ref.aspect）；filter_update 三条路径末尾 filter_clamp_state（夹动时清零对应方向 vw/vh）；refine_local 与兜底候选统一 box_clamp_cand；search_local 的 8 下限按比例整体放缩。
- 验证：test_nonsquare_static_scale_stable（旧代码复现失败、修后过）；移动目标用例补每帧 res.w >= min_box_px 断言。

### EXP-20261217-03 串口日志单行约 200 字符会被截断
- 现象：track 5s 日志加字段后 int_largest 只显示开头、psram_free 整段消失。
- 做法：单行控制在 ~200 字符，拆成 `track 5s:` 与 `track 5s mem:` 两行（v1.10.1）。
- 验证：v1.10.1 真机两行完整输出。参考：main/bench_track.c。

### EXP-20261217-04 tracker 单帧开销主要在 coarse 与 refine 的 PSRAM 采样，verify 不是瓶颈
- 结论（320×240，240MHz + -O2 + 细化预算 SEARCH2/TRACK1/LOST1）：proc avg ~40–50ms 时，大头是 coarse（SEARCH ~24ms）和 refine（~28ms/次，仅落在候选过线时），integ ~12ms，verify 2–3ms 可忽略；瓶颈是 PSRAM 随机访问——ctx 约 84KB（78KB 积分图 + 4.6KB patch）和帧都装不进 32KB D-cache。
- 优化方向：先动 refine（ROI 进内部 SRAM / ZNCC 整数化 / SIMD）和粗扫（积分图进内部 SRAM），其次积分图构建（~12ms/帧，含两次整数除法算 HSV bin）。
- 验证/参考：progress/Tracker_progress.md 第 11 节；docs/2026-12-15-物体跟随识别准确率与速度优化方案.md。

### EXP-20261217-05 ESP-IDF 默认 160MHz/-Os 是隐藏性能税，单文件优化选项要写绝对路径
- 做法：sdkconfig.defaults 显式 CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y，改默认值后删 sdkconfig 重生成（set-target 再 build）才生效；组件 set_source_files_properties 的源文件用 ${CMAKE_CURRENT_LIST_DIR}/xxx.c 绝对路径，才能和 idf_component_register 展开后的路径对上。
- 验证：compile_commands.json 中 tracker 三个源文件为 -Os 后跟 -O2；sdkconfig FREQ=240；真机 proc 下降见 04。
- 参考：sdkconfig.defaults、components/tracker/CMakeLists.txt。

### EXP-20261217-06 tracker ctx 预分配到内部 SRAM 可行，留给内部余量约 41KB
- 做法：bench_track_start（WiFi 刚起、httpd 未起）用 heap_caps_malloc(INTERNAL|8BIT) 预分配 track_ctx_size(320,240) ≈83,760B（78KB 积分图 + 4.6KB patch），ctx_rebuild 接手；失败回退 PSRAM 并打日志。
- 已验证（v1.10.1）：启动 prealloc ok（int_free 131823 / int_largest 59392），跟踪时 ctx 为 INTERNAL、int_free≈41KB / int_largest≈19KB，proc 38–52ms；剩余内部块只有 ~19KB，后续 ROI 缓存要按这个尺寸定。
- 参考：main/bench_track.c；progress/2026-12-17-物体跟随交接文档.md。

### EXP-20261217-07 OV5640 RGB565 档不能复用 JPEG 档的 PLL 修复参数
- 结论：RGB565（QVGA）追踪档启用 JPEG 档验证过的 PLL 修复（VCO 606 / SYSCLK 30 / PCLK 10.11）会一帧不出，且 cam_hal 无 FB-OVF/FB-SIZE/EV-*-OVF 报错（传感器没往 DMA 送数）；保持上游 PLL（QVGA raw 是 VCO 160 / SYSCLK 16 / PCLK 8）正常出帧，实测 8fps。具体原因未查。
- 约束：CAM_OV5640_RAW_SKIP_PLL_FIX 固定跳过；RGB565 提帧率必须另找参数上板实测。PCLK 保持 ~10–11MHz（20MHz 会因 Core1 抢占丢字节/花屏/NO-EOI），VTS 不能缩（984→492 会 FB-OVF 后连续取帧超时）。
- 参考：components/camera_drv/camera_drv.c 头部注释；progress/Tracker_progress.md 第 10 节。
- 2026-12-18 补充：上面的「VCO 160 / SYSCLK 16 / 8fps」只适用 QVGA RGB565。上游 raw 档按分辨率选 PLL：VGA 640×480 走 10/1/2（VCO 100 / SYSCLK 10 / PCLK 10，实测 4.9fps）；把 QVGA 的 8/1/1 套给 VGA 也一帧不出（见 EXP-20261218-03）。

### EXP-20261217-08 M2 综合评分上线后 track_ctl 的旧 min_score 门把云台卡住
- 场景：v1.11.0 M2 综合评分后走物体跟随云台闭环。
- 现象：锁定后云台几乎不跟手，目标挪到画面边缘才动。
- 根因：`track_ctl_update` 里还有独立旧门 `res->score < min_score(0.3)` 当丢失处理并清 `primed`；M2 后综合分放行的有效帧 score 可低到硬下限（约 0.12–0.29），被 ctl 二次否决 → holding 且下一帧只预热不积分。
- 做法：删掉 `track_ctl_cfg_t.min_score` 与 score 判断，云台只看 `res->valid`（tracker 门限的唯一出口）；`test_track_ctl` 改成正向回归（valid=true、score=0.05 仍 active 且第二帧驱动积分）。
- 验证/参考：tests/native/test_track_ctl.c；components/tracker/track_ctl.c、track_ctl.h。

### EXP-20261217-09 track_detect 的 patch 行距固定 96 字节，hist 匹配必须用带 stride 的接口
- 现象：同一 40×40 patch 行尾 padding 填 0xAA/0x00 时 `track_ref_hist_match` 得 0.751/0.960（正确 dense 0.921）；新加的上下文等价性测试偶发失败（约 15%）。
- 根因：`verify_cand` 把 `ctx->patch` 交给 `track_ref_hist_match` 后按 `w*2` 行距读，而 patch 行距固定 `TRACK_PATCH_STRIDE=96`；`pw<48` 时错行并读到未初始化的行尾 padding（`track_init` 只清 ctx 结构、不清 patch 区）。
- 做法：新增 `track_ref_hist_match_stride(ref, buf, w, h, stride_bytes)`，原四参接口改为 `stride=w*2` 薄封装，`verify_cand` 传 `TRACK_PATCH_STRIDE`；固定行距缓冲必须核对读取端 stride。
- 验证：test_hist_match_stride、test_patch_padding_independent（0xAA vs 0x00 逐帧一致）。参考：components/tracker/track_ref.c、track_detect.c。

### EXP-20261217-10 refine_local 的精确 3×3 收口、两轮 search_scale 与全网格搜索不能省
- 结论：去掉末尾精确 3×3 收口或把 `search_scale` 两轮并一轮，宽范围合成 probe（2245 位置）出现框尺寸差最多 6px、中心差 >1px、34px 目标漏锁；`search_scale_pos` 粗到细（2×step 粗网格 + 3×3 细层等 5 种变体，334 位置/2076 帧）因 ZNCC 峰宽约 2px 且有近并列局部极值，36–151/334 位置超 1px/2px 容差（部分变体漏锁）。
- 做法：三项精简全部放弃，`refine_local` 保持原实现；改 refine 搜索路径的验收判据用宽位置 probe：状态一致 + 中心 ≤1px + 框尺寸 ≤2px。
- 验证：test_refine_accuracy_against_baseline（对旧基线 0.01px）、`prof_zncc_calls` 诊断计数。参考：components/tracker/track_detect.c refine_local 注释；progress/Tracker_progress.md 第 14 节。

### EXP-20261218-01 ROI 12KiB 缓存在真机可用：跟踪时 int_free≈29–31KB、int_largest≈15–17KB，refine ≈21ms
- 数据（v1.11.6 真机，TRACK 稳态，目标框约 16x28）：启动 `track roi cache 12288 B ok int_free=119515 int_largest=47104`，ctx 83812 B INTERNAL；`loop=7.9fps proc avg≈45ms enc≈26ms integ≈14ms coarse≈5.3ms verify≈4.2ms refine≈21ms roi_n=141.0 drops=0`；`int_free≈29–31KB int_largest≈15–17KB psram_free≈7.04MB`。
- 对比 v1.10.1 基线：refine ~28→21ms、coarse TRACK 8–10→5.3ms；integ 反而 11.7→14ms（原因未复核）。roi_n=141 表示一次细化的 fast ZNCC 全部命中缓存。
- 约束：WS 断连重连瞬间 int_free 可掉到 19.3KB / int_largest 4.6KB（随后恢复，无分配失败/重启）；内部 SRAM 余量偏紧，再加内部工作区前先看这段峰谷。
- 参考：progress/Tracker_progress.md 第 14 节；main/bench_track.c TRACK_ROI_CACHE_BYTES。

### EXP-20261218-02 VGA RGB565 上游 PLL 只有 4.9fps，「VGA 约 8fps」沿用了 QVGA 的数据
- 模块/场景：OV5640 + esp32-camera，追踪档从 QVGA 升到 VGA 640×480 RGB565（v1.11.9–1.12.3）。
- 现象：VGA 追踪 `base calibrated: 5 fps`、`grab fps=4.5–4.6 target=5 pacing=sensor`、`track 5s: loop=3.4–4.8fps`、推流 `send=4.7fps`，比 QVGA v1.11.6 的 7.9fps 慢约 40%（用户反馈更卡）；v1.12.2 把 Core1 copy/scale 从 103/57ms 降到 30.6–42.7/26.1–36.7ms 后帧率仍上不去（enc 26.2–29.1ms，合计 85–108ms）。
- 根因：`esp32-camera/sensors/ov5640.c` 非 JPEG 的 `set_framesize` 按分辨率选 PLL：VGA（framesize > HVGA）是 `10/1/2` → VCO 100MHz、日志 `Calculated SYSCLK 10MHz` → 10e6/(2060×984)=4.93fps；QVGA 是 `8/1/1` → VCO 160MHz、SYSCLK 16MHz → 7.89fps。`CAM_OV5640_RAW_SKIP_PLL_FIX=1` 保留上游 PLL，旧文档的 VCO160/8fps 是 QVGA 数据。raw 档实测时钟是 SYSCLK=VCO/sys_div/10（JPEG 档是 /20）。
- 做法：VGA RGB565 帧率预算按 4.9fps 算；核对 PLL 直接看 RGB565 init 的 `Calculated ... SYSCLK`。v1.12.4 回退 QVGA 后 `loop=6.7–7.3fps`、`grab 6.4–7.5`、`copy/scale≈7.7/7.4ms`，流畅度恢复（用户确认）。
- 验证：logs/log_20261218_23.log L88-96（SYSCLK 10MHz / base 5fps / grab 4.5–4.6）、L93/111/133（loop 4.7–4.8）；logs/log_20261218_23 2.log boot #98。
- 参考：main/bench_cam.h、components/camera_drv/camera_drv.c；progress/Tracker_progress.md 第 16 节。

### EXP-20261218-03 VGA RGB565 套 QVGA 的 8/1/1 PLL（SYSCLK 16MHz）一帧不出
- 模块/场景：camera_drv 给 VGA RGB565 显式套 QVGA raw 上游 PLL（multiplier 8/sys_div 1/pre_div 1、pclk_root_div 1/pclk_div 4 → VCO 160MHz、SYSCLK 16MHz、PCLK 8MHz），想从 4.9fps 提到 7.9fps（v1.12.5 实验）。
- 现象：`OV5640 PLL: VCO 160 MHz, SYSCLK 16 MHz, PCLK 8.00 MHz`、`banding recalibrated ... theory=8fps`、`camera on: vga, RGB565 track` 都正常，随后无任何帧：`camstream: stream end: frames=0 bytes=0`、`frame grab failed 3 times, camera state=fail`，重试仍失败；全程无 FB-OVF/EV-*-OVF，画面卡死黑屏。
- 根因：与 EXP-20261217-07 同类（传感器不出数，不是 DMA 溢出）；同一组 PLL 在 QVGA RGB565 正常（7.9fps）、VGA RGB565 上游 10MHz 正常（4.9fps），说明 VGA RGB565 吃不了 SYSCLK 16MHz（深层原因未查）。
- 结论/做法：不要把 QVGA raw 的 8/1/1（也不要 JPEG 的 30MHz 组）直接套给 VGA RGB565。v1.12.6 已回退 `TRACK_CAM_RES=CFG_CAM_RES_QVGA`、camera_drv 恢复原样；后续 VGA 提帧要另找能出帧的组合（更低目标或单独参数试探）或另走方案。
- 验证：logs/log_20261218_23 3.log boot #99 L662-670（PLL 日志 → frames=0 → grab failed 3 次 → state=fail）。
- 参考：main/bench_cam.h 注释；progress/Tracker_progress.md 第 16 节；docs/2026-12-18-VGA追踪档卡顿诊断与提帧实验方案.md。

### EXP-20261219-01 磁力计解算单向量有镜像解，且原代码把 yaw 迭代值钳在 ±2rad（±114.6°）
- 场景：C3 `attitude.c` 解算 QMC5883P 航向/俯仰（`solve_angles` 从 0 起算、迭代中 `y = clampf(y, -2.0f, 2.0f)`）。
- 现象：左右转超过约 115° yaw 被硬钳；超过约 150° 从 0 起算的高斯-牛顿跳进镜像解（如真值 170° 解成 yaw -131° + pitch -74°）。辅助慢修时会把陀螺算出的正确 yaw 慢慢拖到这个错误值。
- 根因：单磁场向量区分不了"大 yaw"与"俯仰 -74° + 另一 yaw"两个解；迭代初值为 0 且 y 被钳在 ±2rad。
- 做法：`solve_angles` 接收上一帧 yaw/pitch 作初值（连续跟踪正确分支），迭代中不夹 y，结束时折回 (-π, π]；`attitude_update` 角度平滑改为走最短路径 wrap180。
- 验证：`test_yaw_full_turn_tracking`（50ms/帧 3° 连转 360° 最大误差 <12°，停稳回零 <1.5°；旧代码必失败）；其余 attitude 测试全过。

### EXP-20261219-02 C3 姿态 yaw 漂移/不跟手来自采样率、阻塞发送与无温漂跟踪（v0.6.3 修复）
- 根因：① attitude 任务 50ms 才读一次 100Hz 的 MPU6050，动 5 丢 4，快转积分误差大且至少 50ms 延迟；② WS 发送（最长阻塞 100ms）放在采样循环里，链路一慢就丢积分段；③ OLED 每 200ms 一次 1025B 整帧 I2C 占总线约 23ms，卡住采样；④ 只有开机 3s 零偏校准，温升后零偏变、停着也漂。
- 做法：采样/积分改 10ms（100Hz）并用 `esp_timer_get_time()/1000` 取真实 dt；WS 上行拆到独立 `att_tx` 任务 50Hz；SSD1306 改 128B 分块发送；`imu_fusion` 增加停稳零偏慢跟踪（低通残差 <2dps、加速度模长门限、连续 400ms、τ=2.5s）；yaw 用三轴角速度点乘低通重力方向积分，补偿倾斜；修正 `accel_roll_deg` 与陀螺 Y 轴反向的问题。
- 验证：`test_yaw_100hz_variable_rate`、`test_yaw_tilt_compensation`、`test_still_bias_tracking`、`test_motion_not_absorbed_as_bias` 通过；`oled_display` 固件编译通过；真机效果待烧录验证。

### EXP-20261219-03 磁力计慢修只能在停稳后做，否则转动中会把 yaw 往回拖
- 场景：`attitude_link.c` 用 QMC 航向按权重 0.03/50ms（τ≈1.7s）慢修 MPU yaw。
- 根因：QMC 路径有 `ATT_LP_ALPHA=0.35` + `ATT_ANGLE_ALPHA=0.4` 两层滤波，60°/s 转动时稳态滞后约 10°；转动中持续修正会把融合 yaw 往回拖成 10° 级滞后，停下后再慢慢爬回，表现为"不跟手 + 漂移"。
- 做法：修正前要求角速度残差 <3dps 连续 300ms（等 QMC 滞后跟上），再检查磁航向与陀螺航向偏差 ≤8°（防止磁场干扰/解算跳分支），原有模长偏离 20% 门限保留；停稳后仍按 0.03/50ms 拉回残差。
- 验证：逻辑审阅与单测通过；磁场干扰场景的实车效果待验证（真机若仍被磁环境带偏，把 `app_cfg.h` 的 `APP_CFG_ATT_MAG_FUSION` 置 0 即纯陀螺 + 停稳零偏跟踪）。
