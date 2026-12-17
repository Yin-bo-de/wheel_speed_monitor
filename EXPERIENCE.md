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
- 结论：RGB565 追踪档启用 JPEG 档验证过的 PLL 修复（VCO 606 / SYSCLK 30 / PCLK 10.11）会一帧不出，且 cam_hal 无 FB-OVF/FB-SIZE/EV-*-OVF 报错（传感器没往 DMA 送数）；保持上游 PLL（VCO 160 / SYSCLK 16 / PCLK 8）正常出帧，实测 8fps。具体原因未查。
- 约束：CAM_OV5640_RAW_SKIP_PLL_FIX 固定跳过；RGB565 提帧率必须另找参数上板实测。PCLK 保持 ~10–11MHz（20MHz 会因 Core1 抢占丢字节/花屏/NO-EOI），VTS 不能缩（984→492 会 FB-OVF 后连续取帧超时）。
- 参考：components/camera_drv/camera_drv.c 头部注释；progress/Tracker_progress.md 第 10 节。

### EXP-20261217-08 M2 综合评分上线后 track_ctl 的旧 min_score 门把云台卡住
- 场景：v1.11.0 M2 综合评分后走物体跟随云台闭环。
- 现象：锁定后云台几乎不跟手，目标挪到画面边缘才动。
- 根因：`track_ctl_update` 里还有独立旧门 `res->score < min_score(0.3)` 当丢失处理并清 `primed`；M2 后综合分放行的有效帧 score 可低到硬下限（约 0.12–0.29），被 ctl 二次否决 → holding 且下一帧只预热不积分。
- 做法：删掉 `track_ctl_cfg_t.min_score` 与 score 判断，云台只看 `res->valid`（tracker 门限的唯一出口）；`test_track_ctl` 改成正向回归（valid=true、score=0.05 仍 active 且第二帧驱动积分）。
- 验证/参考：tests/native/test_track_ctl.c；components/tracker/track_ctl.c、track_ctl.h。
