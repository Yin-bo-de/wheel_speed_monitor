### EXP-20261217-01 预览旋转只在显示层，参考图上传前要转回相机方向
- 场景：index.html 跟随页取参考图 + 预览旋转（wheelCamRotation，现场 180°）。设备帧、/cam/snapshot、tracker 帧都是相机原始方向，ZNCC 模板必须同向。
- 做法：trkSnap 先把快照按 camRotation 转到离屏 canvas（trkRotateToCanvas，90/270 换宽高）再进裁剪，记 trkImgRot；trkUpload 用 (360−trkImgRot)%360 转回（trkRotateRgba）再转 RGB565；本地文件 trkImgRot=0。
- 验证：node --check 通过；真机方向与锁定待验证。参考：main/www/index.html。

### EXP-20261217-02 tracker 框尺寸夹取以参考图宽高比为锚，不能只夹测量框
- 场景：components/tracker/track_detect.c 真机日志——框宽掉到 min 以下（9x37、6x30），16x26 目标高从 40 逐帧涨到 55、宽卡 16。
- 根因/做法：夹取原先只作用于细化后的框，α-β 平滑状态和未细化粗扫候选都没夹，按候选自身比例换算高度还会把半分辨率取整误差逐帧放大。现统一：box_size_clamp（宽 ∈ [min_box_px, max_box_px]，高 = w / ref.aspect）；filter_update 三条路径末尾 filter_clamp_state（夹动时清零对应方向 vw/vh）；refine_local 与兜底候选都用 box_clamp_cand；search_local 的 8 下限按比例整体放缩。
- 验证：test_nonsquare_static_scale_stable（旧代码复现失败、修后过）；移动目标用例补每帧 res.w >= min_box_px 断言。

### EXP-20261217-03 串口日志单行约 200 字符会被截断
- 现象：track 5s 日志加字段后 int_largest 只显示开头、psram_free 整段消失。
- 做法：单行控制在 ~200 字符，拆成 `track 5s:` 与 `track 5s mem:` 两行（v1.10.1）。
- 验证：待真机确认两行完整。参考：main/bench_track.c。

### EXP-20261217-04 tracker 单帧耗时主要在 PSRAM 随机采样和粗扫，verify 不是瓶颈
- 数据（320×240，240MHz + -O2 + 细化预算 SEARCH2/TRACK1/LOST1）：proc avg 43–73ms（160MHz/-Os 时 SEARCH 83–108、TRACK ~95、LOST 152）；loop/send 7.9fps，enc 22–28ms，drops 0；阶段均值 integ 11.7–12.8、coarse 9–35、verify 2–3.4、refine 0 或 15–48ms。
- 根因：ctx ~84KB（78KB 积分图 + 4.6KB patch）和帧都在 PSRAM，32KB D-cache 装不下；refine 上百次 24×24 稀疏采样和粗扫积分图访问都落 PSRAM。
- 下一步：优先 refine ZNCC（ROI 进内部 SRAM / 整数化 / SIMD）和粗扫（积分图进内部 SRAM），其次积分图构建（~12ms/帧，含两次整数除法算 HSV bin）。
- 验证/参考：progress/Tracker_progress.md 第 11 节；docs/2026-12-15-物体跟随识别准确率与速度优化方案.md。

### EXP-20261217-05 ESP-IDF 默认 160MHz/-Os 是隐藏性能税，单文件优化选项要写绝对路径
- 做法：sdkconfig.defaults 显式 CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y，改默认值后删 sdkconfig 重生成（set-target 再 build）才生效；组件 set_source_files_properties 的源文件用 ${CMAKE_CURRENT_LIST_DIR}/xxx.c 绝对路径，才能和 idf_component_register 展开后的路径对上。
- 验证：compile_commands.json 中 tracker 三个源文件为 -Os 后跟 -O2；sdkconfig FREQ=240；真机 proc 下降见 04。
- 参考：sdkconfig.defaults、components/tracker/CMakeLists.txt。

### EXP-20261217-06 tracker ctx 预分配进内部 SRAM（待真机确认）
- 数据：v1.10.0 运行时 int_free 115–132KB 浮动。
- 做法：ctx 83,752B（78KB 积分图 + 4.6KB patch）进内部可省积分图/粗扫 PSRAM 访问；v1.10.1 在 bench_track_start（WiFi 刚起、httpd 未起）用 heap_caps_malloc(INTERNAL|8BIT) 预分配，ctx_rebuild 接手，失败回退 PSRAM 并打日志。
- 验证（待确认）：启动应有 `track ctx prealloc 320x240 (83752 B) ok ...`，进跟踪后 `track ctx 320x240 (83752 B INTERNAL)`；若出现 `PSRAM, internal alloc failed`，换更早预分配时机或缩工作缓冲（ROI 方案）。
- 参考：main/bench_track.c。

### EXP-20261217-07 RGB565 档不能复用 JPEG 档的 OV5640 PLL 修复参数
- 现象：追踪档（RGB565）叠加 JPEG 档验证过的 PLL 修复（VCO 606 / SYSCLK 30 / PCLK 10.11）后一帧不出，cam_hal 无 FB-OVF/FB-SIZE/EV-*-OVF 报错（传感器没往 DMA 送数）；跳过修复保持上游 PLL（VCO 160 / SYSCLK 16 / PCLK 8）立刻出帧，实测 8fps。
- 根因/做法：该 PLL 组合只在 JPEG 验证过，RGB565 不成立（原因未查），CAM_OV5640_RAW_SKIP_PLL_FIX 固定跳过；要提 RGB565 帧率须另找参数上板实测。PCLK 保持 ~10–11MHz（20MHz 会因 Core1 抢占丢字节/花屏/NO-EOI），VTS 不能缩（984→492 会 FB-OVF 后连续取帧超时）。
- 验证/参考：progress/Tracker_progress.md 第 10 节；components/camera_drv/camera_drv.c 头部注释。

### EXP-20261217-08 M2 综合评分上线后 track_ctl 的旧 min_score 门把云台卡住
- 场景：v1.11.0 M2 综合评分后走物体跟随云台闭环。
- 现象：锁定后云台几乎不跟手，目标挪到画面边缘才动。
- 根因：`track_ctl_update` 里还有独立旧门 `res->score < min_score(0.3)` 当丢失处理并清 `primed`；M2 后综合分放行的有效帧 score 可低到硬下限（约 0.12–0.29），被 ctl 二次否决 → holding 且下一帧只预热不积分。
- 做法：删掉 `track_ctl_cfg_t.min_score` 与 score 判断，云台只看 `res->valid`（tracker 门限的唯一出口）；`test_track_ctl` 改成正向回归（valid=true、score=0.05 仍 active 且第二帧驱动积分）。
- 验证/参考：tests/native/test_track_ctl.c；components/tracker/track_ctl.c、track_ctl.h。
