### EXP-20261217-01 预览旋转只在前端显示层，设备帧和快照都是相机原始方向
- 模块/场景：main/www/index.html 物体跟随页「从设备画面取参考图」+ 预览旋转（camRotation 存 localStorage 的 wheelCamRotation，预览用 CSS rotate 显示，现场设 180°）
- 现象：预览窗口里的画面是正立的，但 /cam/snapshot 拿到的快照和 tracker 检测吃的 RGB565 原始帧都是相机原始方向（倒 180°）；裁剪画布直接显示快照时和预览是反的。
- 根因：旋转只是页面对视频元素做的 CSS 变换，设备端没有任何旋转；tracker 的 ZNCC 模板必须和检测帧同向，参考图转 180° 上传会永远对不上。
- 结论/做法：trkSnap 按 camRotation 把快照旋转到离屏 canvas 再进裁剪画布（trkRotateToCanvas，90/270 换宽高）；记录 trkImgRot，trkUpload 用 (360−trkImgRot)%360 转回相机方向（trkRotateRgba）再转 RGB565 上传；本地文件上传 trkImgRot=0，行为不变。
- 验证：node --check 语法通过；真机浏览器方向与锁定效果待验证（看上传后参考图与画面目标同向、ncc 正常）。
- 参考：main/www/index.html（trkSnap / trkUpload / trkRotateToCanvas / trkRotateRgba）

### EXP-20261217-02 tracker 框尺寸夹取必须以参考图宽高比为锚，只夹测量框不够
- 模块/场景：components/tracker/track_detect.c，真机跟踪日志
- 现象：框宽掉到 min_box_px 以下（9x37、6x30、6x26）；非方形目标 16x26 逐帧爬到 16x40 → 16x44 → 16x49 → 16x55，宽被夹在 16、高一直涨。
- 根因：① refine_local 的夹取只作用于细化后的测量框，α-β 滤波平滑状态和细化预算兜底接受的未细化候选（粗扫框）都没被夹；② 宽被夹到 16 时按候选自身比例 h_old*16/w_old 放大高度，半分辨率取整误差（±1 半像素）被 16/12 逐帧放大，且候选自身比例漂了之后夹取沿用漂掉的比例；③ search_local 把 base_w/base_h 各自和 8 比较，破坏宽高比。
- 结论/做法：box_size_clamp 统一规则（宽夹 [min_box_px, max_box_px]，高 = w / ctx->ref.aspect）；filter_update 三条路径末尾 filter_clamp_state 夹平滑状态，被夹动时清零顶出边界方向的 vw/vh；refine_local 和兜底未细化候选都用 box_clamp_cand；search_local 下限 8 按比例整体放缩。
- 验证：tests/native/test_track_detect.c 的 test_nonsquare_static_scale_stable（参考 32x48、目标 16x26/20x30 跑 40 帧；旧代码复现失败，修后通过）；移动目标用例补每帧 res.w >= min_box_px 断言。
- 参考：components/tracker/track_detect.c

### EXP-20261217-03 串口日志单行约 200 字符会被截断
- 模块/场景：ESP-IDF 日志输出，v1.10.0 的 track 5s 日志一行
- 现象：5 秒日志加进分阶段耗时和堆余量后，串口里 int_largest 只显示开头几位、psram_free 整段不见。
- 根因：单行输出超过约 200 字符被截断（与字段格式无关）。
- 结论/做法：单行日志控制在 ~200 字符内，超了拆成多行：v1.10.1 拆成 `track 5s:`（主状态）和 `track 5s mem:`（integ/coarse/verify/refine/refine_n/int_free/int_largest/psram_free）。
- 验证：待真机确认两行都完整输出。
- 参考：main/bench_track.c

### EXP-20261217-04 tracker 单帧耗时分布：主要花在 PSRAM 随机采样与粗扫，不在验证
- 模块/场景：components/tracker，320×240 QVGA，CPU 240MHz + tracker 组件 -O2 + 细化预算（SEARCH 2、TRACK/LOST 1）
- 现象：真机 5 秒日志 proc avg 43–73ms（优化前 160MHz/-Os：SEARCH 83–108ms、TRACK ≈95ms、LOST 152ms），loop/send 7.9fps、enc 22–28ms、drops 0；阶段均值 integ 11.7–12.8ms、coarse 9–35ms（SEARCH 19–35、TRACK ≈9）、verify 2–3.4ms、refine 0（无候选过线）/15–48ms（有候选）。
- 根因：track ctx（约 84KB，含 78KB 积分图和 4.6KB patch）和帧都在 PSRAM，D-cache 32KB 装不下；refine 的上百次 24×24 稀疏像素采样和粗扫的积分图访问都是 PSRAM 访问。
- 结论/做法：继续提速优先动 refine 的 ZNCC 采样（ROI 搬内部 SRAM / 整数化 / S3 SIMD）和粗扫（积分图搬内部 SRAM），积分图构建（约 12ms/帧，含两次整数除法算 HSV bin）次之；verify 不是问题。
- 验证：v1.10.0 真机 5 秒日志（progress/Tracker_progress.md 第 11 节）。
- 参考：docs/2026-12-15-物体跟随识别准确率与速度优化方案.md

### EXP-20261217-05 ESP-IDF 默认 160MHz/-Os 是隐藏的性能税，组件单文件加优化选项要写绝对路径
- 模块/场景：sdkconfig.defaults、components/tracker/CMakeLists.txt
- 现象：S3 的 IDF 默认 CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_160=y、全局 CONFIG_COMPILER_OPTIMIZATION_SIZE=y（-Os）；tracker 逐像素循环同时吃亏。
- 根因/做法：sdkconfig.defaults 显式写 CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y，改默认值后必须删 sdkconfig 重生成（set-target 再 build）才生效；组件内 set_source_files_properties 的源文件要用绝对路径 ${CMAKE_CURRENT_LIST_DIR}/xxx.c，和 idf_component_register 展开后的路径一致才会生效。
- 验证：build/compile_commands.json 里 tracker 三个源文件选项为 -Os 后跟 -O2；sdkconfig 里 CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ=240；真机 proc 下降（见 EXP-20261217-04）。
- 参考：sdkconfig.defaults、components/tracker/CMakeLists.txt

### EXP-20261217-06 内部 SRAM 余量 115–132KB，tracker ctx 预分配进内部还待真机确认
- 模块/场景：main/bench_track.c，物体跟随模式下 tracker ctx 分配
- 现象：v1.10.0 运行时 5 秒日志 int_free 在 115–132KB 浮动（int_largest 被日志截断没看全）。
- 根因/做法：ctx 83,752B（78KB 积分图 + 4.6KB patch）放内部 SRAM 可省掉积分图/粗扫的 PSRAM 访问；v1.10.1 在 bench_track_start（WiFi 刚起、httpd 未起）用 heap_caps_malloc(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT) 预分配，ctx_rebuild 接手，失败回退 PSRAM 并打日志。
- 验证（待验证）：v1.10.1 启动日志应有 `track ctx prealloc 320x240 (83752 B) ok int_free=… int_largest=…`，进跟踪后有 `track ctx 320x240 (83752 B INTERNAL)`；若显示 `PSRAM, internal alloc failed` 说明内部块没抢到，要么换更早的预分配时机，要么缩小工作缓冲（ROI 方案）。
- 参考：main/bench_track.c

### EXP-20261217-07 RGB565 档不能套用 JPEG 档的 PLL 修复参数
- 模块/场景：components/camera_drv/camera_drv.c，OV5640 追踪档（RGB565）init
- 现象：叠加 JPEG 档验证过的 PLL 修复（VCO 606 / SYSCLK 30 / PCLK 10.11）后，RGB565 一帧都出不来；cam_hal 全程没有 FB-OVF / FB-SIZE / EV-*-OVF 报错（说明不是缓冲吞吐问题，是传感器没往 DMA 送数据）。跳过叠加、保持上游 PLL（VCO 160 / SYSCLK 16 / PCLK 8）后立刻出帧，实测 8fps。
- 根因：该 PLL 组合只在 JPEG 档验证过，RGB565 档不成立（具体原因未查）。
- 结论/做法：CAM_OV5640_RAW_SKIP_PLL_FIX 固定跳过修复；要提 RGB565 帧率必须另找一组参数上板实测，不能复用 JPEG 档这组；PCLK 保持约 10–11MHz（20MHz 会因 Core1 抢占丢字节/花屏/NO-EOI），VTS 不能缩（984→492 会 FB-OVF 后连续取帧超时）。
- 验证：上板实测（progress/Tracker_progress.md 第 10 节「真机踩到的三个坑」①）。
- 参考：components/camera_drv/camera_drv.c 头部注释
