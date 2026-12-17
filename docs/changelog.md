# 版本迭代记录（Changelog）

> **智能体读写规范**：
> - 开始任务时**无需通读**本文件全文，避免占用上下文。
> - **每次修改代码（固件、视觉、脚本或测试）后**，只需读取本节模板与最上方条目，按时间倒序在顶部追加本次改动记录。

### 条目模板

```markdown
### YYYY-MM-DD — <简要主题> (`<分支名 / PR 或提交>`)
- **改动**：<做了什么、解决了什么问题>
- **涉及模块**：<主要文件或目录>
- **验证**：<明确区分“桌面编译/宿主测试通过”与“实车验证通过/未上板”>
```

---

## 迭代流水

### 2026-12-17 — 适配 7 类 YOLO11n `v4` 模型（`model_13000`）与 `blackbar` 安全区中线融合 (`feat/railzfh/yolo-v4-blackbar`)
- **改动**：在不改动 STM32 固件与协议 `ver = 0x02` 的前提下，将 `maixcam/` 与 PC 调试端适配为 7 类 YOLO11n `v4` INT8 模型（`0:green, 1:black, 2:orange, 3:cyan` 含天蓝/靛蓝两种块`, 4:red_zone, 5:blue_zone, 6:blackbar`，无 `opponent`/`purple_ramp`），同时完全兼容旧 6 类 `model_12344.mud`：① [maixcam/config.json](../maixcam/config.json) 将 `yolo_model_path` 切至 `/root/models/model_13000.mud`（确认 `near_drop_roi=[24,0,256,66]`、`near_corral_roi=[30,108,236,116]` 已同步，保留 `yolo_use_lab_surfaces=false`、`hybrid_lab_cyan_backup=true`、`yolo_unknown_unmapped=true`）；[maixcam/config.py](../maixcam/config.py) 与 `config.json` 在 `yolo_label_map` 补充 `blackbar` / `black_bar` / `divider` 映射并新增独立阈值 `yolo_blackbar_conf_th = 0.35`（含有限数 `(0, 1]` 校验）；[maixcam/debug_server.py](../maixcam/debug_server.py) 将 `yolo_blackbar_conf_th` 纳入 `TUNABLE_CONFIG_KEYS` 与 `_FLOAT_CONFIG_KEYS` 白名单；② [maixcam/yolo.py](../maixcam/yolo.py) 将 `yolo_blackbar_conf_th` 接入 `min_yolo_detect_conf()` / `threshold_for_label()`，保持 `blackbar` 排除在 `_CONFLICT_LABELS` / `_BLOCK_LABELS` / `_SURFACE_LABELS` 之外（不抑制相邻物块、不入 `unknown`）；在 `refine_yolo_zone_with_lab()` 新增 `_match_zone_blackbar_divider()`，对 `red_zone` / `blue_zone` 优先匹配中心在框内且面积包含率 `>= 0.7`（整数精确比较 `inter_area * 10 >= bb_area * 7`）的高分 `blackbar` 并将其 `cx` 裁剪至 `[8%, 92%]` 作为 `divider_x`，命中时仍保留 `front_ramp`（含 `interior_mats` 下沿参考）提取，并在 `extract_front_ramp=False` 时跳过 LAB 扫描；未检出或使用旧 6 类模型时无缝回退至现有 LAB 双垫/竖黑条及 `home.cx`；`yolo_use_lab_surfaces=true` 时同步剔除 `blackbar`；确认 `maixcam/vision.py` 所有分支忽略 `blackbar` 并补全 `Blob.label` 注释；③ [maixcam/ui.py](../maixcam/ui.py)（使用黄色 `(255,240,40)` 与短标签 `bar` 避免与 `black` 的 `blac` 冲突）与 [tools/maixcam_gui.py](../tools/maixcam_gui.py)（绘制与点击命中测试均在 `NEAR` 态跳过 `blackbar`）支持仅在 `FAR` 态叠画 `blackbar`；④ 补充 `tests/test_maixcam_yolo_hybrid.py` 与 `tests/test_maixcam_debug_gui.py` 单测，并同步 `docs/rescue-architecture.md` 与 `maixcam/README.md`。
- **涉及模块**：`maixcam/{config.json,config.py,debug_server.py,ui.py,vision.py,yolo.py,README.md}`、`tools/maixcam_gui.py`、`tests/test_maixcam_{yolo_hybrid,debug_gui}.py`、`docs/{rescue-architecture,changelog}.md`。
- **验证**：桌面通过 `py_compile`、`config.json` JSON 校验、`python -m unittest discover -s tests -v`（67/67 通过）与 `python scripts/check_repository.py --staged`；未改动 STM32 `User_File/` 固件（无需重烧）；训练侧交接指标为桌面 FP32 ONNX 结果；用户已打包部署 `model_13000` 至 MaixCAM-Pro 实机试跑并反馈无异常（未在桌面逐项采集 INT8 量化精度/帧率统计）。

### 2026-12-17 — 合并 `main`（`8436f53`）并将 SIL 仿真器适配至协议 `ver = 0x02` 与 `1000 µs` 低头追踪 (`feat/railzfh/sil-sim`)
- **改动**：在不改动任何 STM32 `User_File/` 与 `maixcam/` 生产代码的前提下，合入 `main`（`8436f53`，含 PR `#11`/`#12`/`#13`）并同步适配只读 SIL 仿真层：① `tools/sim/sil_bridge.cpp` 与 `tools/sim/firmware_bridge.py` 将 `SilVisionStateC` 的 `target_dist_mm` / `home_dist_mm` 切换为 `ver = 0x02` 像素底边 `target_bottom_y` / `home_bottom_y`；同步底盘扭矩上限 `0.9 -> 1.2 Nm`、堵转时长 `600 -> 1200 ms`、舵机端点（`kPitchFarUs = 1310 µs`、`kPitchNearUs = 1000 µs`、`kGateOpenNearUs = 1928 µs`）、`Desired_Gate_Pulse_Us()` 与 `gate_above_near_safe` 分态防撞联锁，并向 `Struct_Mission_Inputs` 透传 `heading_rad` / `heading_valid`；将 `fast_exit_mode == 4U` 约束为仅在 `Is_Drop_Pushing()`（`Sub_Phase 2`）或 `MISSION_DROP_BACKOUT_VERIFY` 生效（循环上限增至 `16`）；② `tools/sim/config.py` 将 `RobotGeometry` 舵机端点同步为 `pitch_far_us = 1310`、`pitch_near_us = 1000`（保持实拍标定的 `20.1° / 50.2°` 与 `57°` 水平视场角映射）；③ `tools/sim/tactics.py` 移除已废弃的 `estimate_far_distance_mm()` / `*_dist_mm` 依赖，改为像素 `bottom_y` 排序与等价像素阈值（`115 / 119 / 123 / 128 / 153 / 162 / 176 / 180 / 186 / 194 px`），更新 `PRE_DROP_CHECK` 俯仰就绪门槛为相对 `pitch_near_us + 40` / `pitch_far_us - 40`、`BLIND_UNSTICK` 扭矩门槛为 `1.05 Nm`，移除与固件原生 `Compute_Home_Align_Bias_Rad()` 重复的 Python 跑道偏置叠加，并将 `CLOSED_DROP_PUSH` 推迟至固件原生 `Sub_Phase 0` 近视复核通过（`TEL_FLAG_DROP_PUSHING` 置位）后启动；④ `tests/test_sil_sim.py` 对齐 `1310 / 1000 µs` 端点，将 `test_a2_runway_alignment_straightens_45deg_approach_under_57deg_fov` 改为直接对照固件 `start_zone=0` 纯视觉回退与 `start_zone=2` 原生 `BMI088` 跑道对正（并使用 `CAMERA_VIEW_FAR`），新增 `test_v0x02_pitch_track_1000us_drops_open_gate_to_1928us` 验证 `target_bottom_y`、`1000 µs` 低头追踪、`1928 µs` 自动降杆及 `gate_us > 1928` 时 `pitch_us >= 1150` 防撞不变量。
- **涉及模块**：`tools/sim/sil_bridge.cpp`、`tools/sim/firmware_bridge.py`、`tools/sim/config.py`、`tools/sim/tactics.py`、`tests/test_sil_sim.py`、`docs/changelog.md`。
- **验证**：桌面通过 `g++ -std=c++17 -O2 -Wall -Wextra -Werror` 编译 `build/sim/rescue_sil.dll`、`python -m unittest discover -s tests -p test_sil_sim.py -v`（19/19 通过）、`python -m unittest discover -s tests -v`（85/85 通过）、全 11 组策略 `A..J / A2` 与 8 组 `opp_wedge_blind` 冒烟运行（零异常、零硬违规；`A2` 45° 斜入角误差由 `41.04°` 压至 `29.93°`、`0/375` 帧丢视野）及 `python scripts/check_repository.py --staged`；零生产固件/MaixCAM 代码改动，不涉及上板烧录，STM32 交叉编译与实车行为沿用 `main`（`8436f53`）基线。

### 2026-12-17 — 整合 MaixCAM 调试服务、PC PyQt6 控制台、Pro 低头补光灯与近距黑线/双区显示优化 (`feat/railzfh/maixcam-debug-gui-and-fill-light`)
- **改动**：在 PR #12（`5b6154b`，协议 `ver = 0x02` 与固件改进）基础上独立合入主工作区 MaixCAM 与 PC 调试端改动：① MaixCAM-Pro 低头近视（`TEL_FLAG_CAMERA_NEAR`）自动控制板载补光灯 `FillLightController`（`B3/GPIOB3`，离开低头/遥测超时 `1.5 s`/退出时自动熄灭，赛前支持 `auto/on/off` 覆盖、发车自动复位 `AUTO`）；② 新增零依赖轻量 HTTP 调试服务 `maixcam/debug_server.py`（默认 `0.0.0.0:8765`、按需 JPEG 编码严格对齐 `aligned_img`、发车 `TEL_FLAG_CONFIG_LOCKED` 置位后拒绝写操作、`UDP 8766` 局域网自动发现与动态本机 IP 检测）与 PC 端 `tools/maixcam_client.py` / `tools/maixcam_gui.py`（已对齐 `ver = 0x02`，移除 `far_horizon_y` / `far_dist_k` 与 `est_dist_mm`，改用 `pixel_bearing_mrad()`、远视 `y2=` 标注与 `24,0,256,66` / `30,108,236,116` ROI 默认值）；③ `maixcam/config.json` / `config.py` 默认关闭冗余光流估算（`enable_motion_stall_estimator=false`）；④ `maixcam/ui.py` 在 `NEAR` 态仅叠画 `FRONT` / `CORRAL`（隐藏 `SWEEP` 与截断区中线）并在未锁定左下角显示 `IP:8765`；⑤ `maixcam/yolo.py` 放宽近距斜看安全区 20 mm 黑色分界线横向搜索范围（`8%..92%`）与宽高比门槛；⑥ `maixcam/deploy.sh` 与 `maixcam/app.yaml` 纳入 `debug_server.py`（`app.yaml` 保留原 `id: rescue` 与完整元信息，未引入本地 `test1216` 临时改名）；⑦ 按独立审阅意见加固两处稳定性问题：将本机 IP 探测移入独立后台线程并在 Linux（`fcntl` 可用）跳过可能离线阻塞的 `getaddrinfo(gethostname())`，`CONFIG_LOCKED` 期间停止刷新与读取；在 `RescueVisionConfig.validate()` / `apply_config_updates()` 补齐全字段精确类型/形状/区间校验、局部 `lab_thresholds` 合并（防止丢弃 `purple_ramp` 等必需键）、`save` 严格布尔检查及先原子写盘（`mkstemp` + `fsync` + `os.replace`）再更新内存配置；同步 `maixcam/README.md`、`docs/rescue-architecture.md` 与单测（`tests/test_maixcam_debug_gui.py` 等）。**未改动任何 STM32 `User_File/` 固件源码。**
- **涉及模块**：`maixcam/{debug_server,main,config,ui,yolo}.py`、`maixcam/{config.json,app.yaml,deploy.sh,README.md}`、`tools/{maixcam_client,maixcam_gui}.py`、`tests/test_maixcam_{debug_gui,protocol_and_vision,yolo_hybrid}.py`、`docs/{rescue-architecture,changelog}.md`。
- **验证**：桌面通过 `py_compile`、`python -m unittest discover -s tests -v`（66/66 通过，含 `test_maixcam_debug_gui.py` 端到端 HTTP 调试服务/UDP 发现/PyQt6 离屏渲染、后台非阻塞 IP 刷新与发车锁定跳过、配置类型/形状校验与 `lab_thresholds` 合并及原子落盘失败回滚、`test_maixcam_protocol_and_vision.py` 与 `test_maixcam_yolo_hybrid.py`）与 `python scripts/check_repository.py --staged`；未改动任何 STM32 固件文件；补光灯、HTTP 调试服务、UDP 发现与 PC GUI 的 `v0x01` 版本此前已在实机使用，**升级 `ver = 0x02` 后的整合版本尚未重新部署至 MaixCAM-Pro 实机联调**（需与 PR #12 `ver = 0x02` 固件同步更新）。

### 2026-12-17 — 移除 `far_dist_k` / `far_horizon_y` 假毫米换算，协议升级至 `ver = 0x02` 直传底边像素 `y2` 并同步实机 ROI (`feat/railzfh/closed-gate-drop-push`, PR #12)
- **改动**：① 将二进制协议帧头版本由 `0x01` 升至 `0x02`（自动拒收旧版毫米帧，防止单端升级时单位混用），保持 `MSG_VISION_STATE` 20 B 载荷长度不变，偏移 `8..9` / `12..13` 改传 `target_bottom_y` / `home_bottom_y`（`0..frame_height`，`0` 表示未检出，数值越大越近）；彻底移除 `maixcam/config.{py,json}` 与 `vision.py` 中的 `far_dist_k`、`far_horizon_y`、`min_reachable_far_distance_mm()` 及 `estimate_far_distance_mm()`，`validate()` 改为校验 `target_capture_bottom_y` / `home_drop_bottom_y` 位于 `1..frame_height`（`load()` 自动忽略旧配置残留键），选目标排序改用纯像素距离与水平偏移；② 下位机 `rescue_mission.h/.cpp` 取消 `40 + 30000 / dist_mm` 反算，直用 `target_bottom_y` 追踪俯仰，阈值改为 `target_capture_bottom_y = 211 px`、`home_drop_bottom_y = 198 px`，并将 `BMI088` 跑道对正改为 `home_align_far_bottom_y = 119 px` → `home_align_near_bottom_y = 176 px` 线性归零（含 `home_bottom_y == 0` 零偏置防下溢保护）；③ 将实机在 GUI 中调好的两段式低头 ROI 同步至 `maixcam/config.json`（`near_drop_roi = [24, 0, 256, 66]`、`near_corral_roi = [30, 108, 236, 116]`）；④ 同步更新全套文档与回归测试（含旧版 `0x01` 帧拒收、`210/211` 与 `197/198` 边界、`home_bottom_y = 0 / 148` 偏置保护及闭环仿真投影）。
- **涉及模块**：`User_File/1_Middleware/Protocol/rescue_protocol.{h,cpp}`、`User_File/3_Robot/Mission/rescue_mission.{h,cpp}`、`maixcam/{protocol,config,vision,main}.py`、`maixcam/config.json`、`maixcam/README.md`、`tests/firmware/{test_rescue_protocol,test_rescue_mission}.cpp`、`tests/firmware/run_rtos_drive.py`、`tests/test_maixcam_protocol_and_vision.py`、`README.md`、`docs/{protocol-v1,rescue-architecture,roadmap,calibration-and-bringup,changelog}.md`。
- **验证**：桌面通过 `py_compile`、`test_maixcam*.py`（32/32）、`test_rescue_protocol`、`test_rescue_mission`、`run_rtos_drive.py`（23/23）与干净目录 STM32 交叉编译（`build/verify-bottom-y-clean/dm02_test.elf.elf`，`FLASH 123448 B / 11.77%`，`RAM_D1 252032 B / 76.91%`）；尚未烧录实车与同步部署 MaixCAM-Pro 验证（注意 `ver = 0x02` 须两端同步更新）。

### 2026-12-17 — 修复自动追踪俯仰下限卡死在 `1150 µs` 未触发低头降杆，并对齐 `config.py` 抓货距离校验 (`feat/railzfh/closed-gate-drop-push`)
- **改动**：① 将 `Struct_Mission_Config::pitch_track_min_us` 从 `1150 µs` 降至 `1000 µs`（对齐 `Pitch_Near_Us`），使自动模式 `MISSION_APPROACH_TARGET` 追低跨过 `1150 µs` 时也能与 `BENCH 1M` 一样触发任务层分态防撞联锁（先将开杆由 `2100 µs` 降至 `1928 µs` 并稳住，再继续低头至 `1000 µs` 看清整个围框）；新增单次逼近滞回锁存 `Pitch_Track_Low_Zone`（一旦低于 `1150 µs` 上限锁在 `1145 µs` 防噪声引起前杆反复抖动，退出状态时复位）；② `MISSION_INSPECT_CORRAL` `Sub_Phase 0`（`8 cm` 吞块补走）改为保持 `Camera_Near_Cmd = true`（维持 `1000 µs / 1928 µs`），避免补走前后舵机反复抬头/全抬；③ 将 `maixcam/config.py` 中 `validate()` 默认门槛从过时的 `(210, 230)` 对齐为固件现行 `(175, 190)`，拦截如 `far_dist_k = 34000`（`320×224` 最小可达 `185 mm > 175 mm`）导致永远无法进入 `INSPECT_CORRAL` 的配置；同步更新单测、RTOS 联调、架构与协议文档。
- **涉及模块**：`User_File/3_Robot/Mission/rescue_mission.h/.cpp`、`maixcam/config.py`、`tests/firmware/test_rescue_mission.cpp`、`tests/firmware/run_rtos_drive.py`、`tests/test_maixcam_protocol_and_vision.py`、`docs/rescue-architecture.md`、`docs/protocol-v1.md`、`docs/changelog.md`。
- **验证**：桌面通过 `test_rescue_mission`、23/23 RTOS 联调场景（含新增自动追踪 `2100 → 1928 µs` 降杆与 `1000 µs` 低头防撞及补走不抬头断言）、32/32 MaixCAM 单测与干净目录 STM32 交叉编译（`FLASH 123472 B / 11.78%`，`RAM_D1 252032 B / 76.91%`）；尚未烧录实车复验。

### 2026-12-17 — 解除 MaixCAM `VIS_FLAG_DROP_PATH_CLEAR` 对近视安全区/紫坡的硬前置依赖 (`feat/railzfh/closed-gate-drop-push`)
- **改动**：调整 [maixcam/vision.py](../maixcam/vision.py) 中 `_is_drop_path_hazards_clear()`：去掉低头近视下 `if home is None or assoc_ramp is None: return False` 的硬拦截，改为直接按 `near_drop_roi`、`corridor_roi`（覆盖前横杆与围框之间缝隙）及可见时的安全区/紫坡检查浅蓝危险块（`hazards`），避免实车贴近紫坡低头时因安全区顶边出画或 LAB 紫坡条漏检把 `VIS_FLAG_DROP_PATH_CLEAR` 误拉成 `0` 卡死冲坡；当处于实机 `YOLO` 或 `HYB (hybrid_lab_unknown_backup=false)` 模式时不再因 `unknown` 小杂斑误阻挡（保留纯 `LAB` / 开启 `hybrid_lab_unknown_backup` 时的原有 `unknown` 拦截及 `DROP_BASELINE_READY` 对 `home/assoc_ramp` 的要求）；补充无 `home/assoc_ramp` 及前杆缝隙浅蓝回归单测（并同步应用至主工作区 `Intelligent-Rescue-Car-rtos`）。
- **涉及模块**：`maixcam/vision.py`、`tests/test_maixcam_protocol_and_vision.py`、`docs/changelog.md`。
- **验证**：桌面通过 `wt-closed-gate-drop` 57/57 Python 单测、主工作区 `Intelligent-Rescue-Car-rtos` 64/64 Python 单测，以及实拍 `snap_20261216_225600_732` 离屏回归校验（满图/缺紫坡/缺安全区均为 `DROP_PATH_CLEAR=True`，框前加浅蓝为 `False`）；尚未重新部署至 MaixCAM-Pro 实机联调。

### 2026-12-17 — 冲坡前新增闭杆低头近视复核（整框无浅蓝/未丢货 + 框前无浅蓝危险块） (`feat/railzfh/closed-gate-drop-push`)
- **改动**：从 `MISSION_APPROACH_HOME` 进入 `MISSION_DROP_OPEN_AND_PUSH` 后，在 `Sub_Phase 0` 保持前杆闭合（`Gate_Closed_Us = 1513 µs`）停稳并切相机低头近视（`Pitch_Near_Us = 1000 µs`），待停稳及双舵机到位后连续 3 帧复核：① 整个围框（`near_corral_roi`）经 `Validate_Corral()` 货型合法且无浅蓝危险块、无空框丢货；② 框前区域（`near_drop_roi`，通过 `VIS_FLAG_DROP_PATH_CLEAR` 及同帧锁存 `Pending_Drop_Path_Blocked_Event`）无浅蓝危险物块。若围框检出浅蓝/超量/空框或复核超时，立即开杆抬头转 `MISSION_BACK_OUT_SEPARATE`；若框内货合法但框前连续 3 帧检出浅蓝阻挡，严禁冲坡并保持闭杆带货、抬头走 `MISSION_ESCAPE_RECOVERY` 后退绕角回 `MISSION_FIND_HOME`；仅连续 3 帧全部安全才进入 `Sub_Phase 2` 保持闭杆冲坡 `0.40 m`（同时抬头回平视 `1310 µs`）。补充全部分支单测与 RTOS 端到端联调场景，并同步设计/路线图/协议文档。
- **涉及模块**：`User_File/3_Robot/Mission/rescue_mission.h/.cpp`、`tests/firmware/test_rescue_mission.cpp`、`tests/firmware/run_rtos_drive.py`、`docs/rescue-architecture.md`、`docs/roadmap.md`、`docs/protocol-v1.md`、`docs/changelog.md`。
- **验证**：桌面通过 7/7 C++ 单元测试、23/23 RTOS 集成测试（`run_rtos_drive.py`）、`run_drv_uart.py`、`run_drv_can.py`、56/56 Python 单测及干净目录 STM32 交叉编译（`FLASH 123408 B / 11.77%`，`RAM_D1 252032 B / 76.91%`）；尚未烧录实车联调。

### 2026-12-17 — 移植实车 A2 跑道对正与闭杆冲坡机制至 SIL 仿真并按真实 BMI088 温漂校准对照 (`feat/railzfh/sil-sim`)
- **改动**：从实车分支 `feat/railzfh/closed-gate-drop-push`（仅只读参考，未改动实车目录及本仓生产代码）提取并验证 **BMI088 平滑跑道进近对正（方案 A2）** 与 **闭杆 `0.40 m` 航向保持冲坡 → 抬杆等稳 → 直线 `-0.35 m` 倒退** 两项核心机制，同时按实车 `dvc_bmi088.c::Calibrate()` 上电千点校准后的真实残余温漂修正仿真 IMU 参数：① `config.py` 将实景与 1v1 对手工况的 `gyro_bias_rad_s` 从未校准量级 `0.008~0.015 rad/s` 校准回实车上电校准后的真实残余量级 `0.0012~0.0030 rad/s`（3 分钟累计漂移约 `12°~31°`）；② `sil_bridge.cpp` 新增默认关闭的 `fast_exit_mode == 4U` 仿真桥接收尾通道，使闭杆冲坡覆盖段结束后可经固件真实状态机完成 `Delivered_*` 与 `First_Green_Unlocked` 记账；③ `tactics.py` 新增 3 组对照策略：`A2`（原样复现基线 `LOAD:1` + 实车跑道对正 `gain=0.80 / ±0.30 rad / 380→220 mm` + 坡前闭杆复核 + 闭杆 `0.40 m` 航向保持冲坡/抬杆等稳/直线 `-0.35 m` 倒退）、`I`（`F` 策略核心叠加实车跑道对正、坡前浅蓝与异色冲突拦截及闭杆 `0.40 m` 航向保持冲坡，首单加 `+30 mm` 爬坡打滑余量）与 `J`（`F` 核心叠加实车跑道对正与坡前闭杆复核，保留抬杆 `0.40 m` 航向保持推货以对照闭杆/开杆在杂乱坡口的差异）；④ `tests/test_sil_sim.py` 新增 `test_a2_runway_alignment_straightens_45deg_approach_under_57deg_fov`（57° 视角下 45° 斜入拉直与零丢视野校验）与 `test_closed_gate_drop_push_heading_held_scores_cleanly_without_drag`（闭杆航向保持冲坡与无回拖校验）2 项单测；⑤ `run_opp_ab.py` 默认对比集扩展至 `A,A2,F,G,H,I,J`。
- **涉及模块**：`tools/sim/config.py`、`tools/sim/sil_bridge.cpp`、`tools/sim/tactics.py`、`tools/sim/run_opp_ab.py`、`tests/test_sil_sim.py`、`docs/changelog.md`。
- **验证**：桌面通过 `python -m unittest discover -s tests -v`（74/74 全通过，含 `tests/test_sil_sim.py` 18/18）、`python scripts/check_repository.py` 及 57° 实拍视角 + 真实 `BMI088` 漂移下 7 组策略 × 32 种子（224 局 3 分钟 1v1 盲视对手）对照——在单侧 45° 斜入专题测试中 `A2` 跑道对正将入坡角误差压缩 `9°~12°` 且 `0/66` 帧丢视野、使红蓝两侧斜入从 `2/6` 升至 `6/6` 全成功；在 1v1 全量对比中 `A2` 较基线 `A` 将硬违规由 `11` 压降 `64%` 至全场最低 `4`（`FIRST_GREEN_VIOLATION` `7→1`、`WRONG_HALF` `7→3`），高分组 `F` 均分 `13.6`（中位 `15.0`）、`H` 首单率最高 **`81.2%`** 且浅蓝入区最低 **`2/32`**，`I` 在尖头对手组达 **`20.6p / 100% / HV=1`**（首号种子 `35` 分零违规），`J` 打出最高有效趟数 **`2.50`**、单局 **`55`** 分及宽铲对手组第一 **`10.0p`**；零生产代码改动，不涉及上板烧录。

### 2026-12-17 — 按实车平/俯视实拍图联合标定 57° 相机模型并验证策略 H（坡前闭杆低头查框内与框前浅蓝）(`feat/railzfh/sil-sim`)
- **改动**：依据实车 `build/maixcam_snaps` 同机位平视 `FAR`（`1310 µs`）与俯视 `NEAR`（`1000 µs`）共 6 组实拍图完成多视角透视联合标定，并按用户提出的“冲坡前闭杆低头全框与框前浅蓝复核”逻辑新增策略 `H`（实车主目录零改动）：① `config.py::RobotGeometry` 将相机水平可视角从虚宽的 `68.0°` 校准为实拍 `57.0°`（垂直 `41.6°`），同步更新 `camera_height_mm = 183.0`、`camera_x_mm = 52.0`、`corral_y_offset_mm = +12.0`、`pitch_far_down_deg = 20.1°`（平视真实地平线 `y ≈ 4 px`）与 `pitch_near_down_deg = 50.2°`；② `tactics.py` 同步校准 `1150 µs` 开杆 ROI、左钩入框偏置（`34 mm`）及实拍完整白围框内区 `_REAL_NEAR_CORRAL_ROI = (18, 76, 240, 148)`，并新增策略 `H`（`G + PRE_DROP_CHECK / PRE_DROP_DODGE`：在进入 `DROP_OPEN_AND_PUSH` 冲坡前保持闭杆停轮、完整低头俯视 2 帧复核全框内区与框前走廊 `_REAL_NEAR_FRONT_HAZARD_ROI = (10, 0, 290, 84)`，检出浅蓝立即拦截冲坡并闭杆侧绕，等新 `FAR` 平视帧就绪后再交权冲坡）；③ `tests/test_sil_sim.py` 更新偏移感知单测并新增 `57°` 三视角实拍投影校验与坡前浅蓝拦截 2 项单测；④ `run_opp_ab.py` 扩展默认对比集至 `A,E,F,G,H`。
- **涉及模块**：`tools/sim/config.py`、`tools/sim/tactics.py`、`tools/sim/run_opp_ab.py`、`tests/test_sil_sim.py`、`docs/changelog.md`。
- **验证**：桌面通过 `python -m unittest discover -s tests -v`（72/72 全通过，含 `tests/test_sil_sim.py` 16/16）、`python scripts/check_repository.py` 及真实 `57°` 视角下 5 组策略 × 32 种子（4 类 1v1 盲视对手）压测——基线 `A` 均分 `6.7`（`CyanZ=4`），`F` 综合最高 **`15.6`**、`G` 首单最高 **`78.1%` / `15.0`**，策略 `H` 将终局浅蓝入区局数压至全组最低 **`1/32`** 且打出了最高单局 **`55` 分** 与抢分对手组最高 **`16.9` 分**；零生产代码改动，不涉及上板烧录。

### 2026-12-16 — 对齐 1v1 赛制并升级真实对手行为（尖头单次破阵后刷分 + 场中写崩卡死对手）(`feat/railzfh/sil-sim`)
- **改动**：按官方红/蓝 1v1 赛制与实战逻辑修正仿真对手集（零生产固件与 MaixCAM 代码改动）：① 修正仿真配置、压测脚本与注释中误写的 `2v2` 为 `1v1`；② 在 `arena.py::Arena2D._step_opponent` 中将 `wedge_rammer` 尖头对手改为开局仅冲散中央 20 块堆 **1 次**（`blitz_done` 置位），随后立即切换为正常 1v1 刷分模式（先运首单绿块回对手区，再优先抢橘/黑高分块），消除不符合常理的反复盲冲；③ 新增真实 1v1 写崩对手 `opp_stuck_mid_blind`（`stuck_mid`，画面标 `STK`），开局驶入场地中央后按种子陷入死卡抽搐或丢目标小圆死转圈，同时保持 YOLO 0% 检出与物理遮挡；④ 更新 `visualizer.py`、`run_opp_ab.py` 主压测集与 `tests/test_sil_sim.py`（扩展尖头单次破阵转刷分校验并新增 `test_stuck_mid_opponent_stalls_in_midfield_as_yolo_blind_obstacle`）。
- **涉及模块**：`tools/sim/config.py`、`tools/sim/arena.py`、`tools/sim/visualizer.py`、`tools/sim/run_opp_ab.py`、`tests/test_sil_sim.py`、`docs/changelog.md`。
- **验证**：桌面通过 `python -m unittest discover -s tests -v`（70/70 全通过，含 `tests/test_sil_sim.py` 14/14）、`python scripts/check_repository.py` 及 4 类真实 1v1 盲视对手 × 8 种子 × 4 策略（A/E/F/G）共 128 局 3 分钟压测——策略 `G` 以均分 **`20.3`（中位 `20.0`、最高 `50`、均趟数 `3.50`）** 登顶综合第一（其中尖头单次破阵后刷分 `26.2p / HV=2`、场中写崩卡死对手 `26.9p / 100% 首单 / HV=0` 均为全场最高），`F` 以 **`19.8`（首单 `87.5%`）** 紧随其后，基线 `A` 仅 `8.6`；零生产代码改动，不涉及上板烧录。

### 2026-12-16 — 新增多形态多策略“YOLO 盲视对手”仿真套件、公平裁判归因与策略 G 对照压测 (`feat/railzfh/sil-sim`)
- **改动**：在不改动任何固件与 MaixCAM 生产文件的前提下，扩充 SIL 仿真器对手建模并针对“YOLO 无法识别对手”场景开展 128 局对比实验：① `config.py` 与 `arena.py` 新增 4 类不同外形与战术的 YOLO 盲视对手（`opp_wedge_blind` 45° 尖头楔形高速冲撞破阵车 `0.40 m/s`、`opp_plow_blind` `290 mm` 宽推铲扫场车 `0.25 m/s`、`opp_collector_blind` 标准 2v2 先绿后橘黑抢分采集车 `0.27 m/s`、`opp_harasser_blind` 门前走廊巡逻骚扰车+恶劣打滑地面），实现 5 顶点凸多边形 2D SAT 刚体碰撞（尖头可将 20 块中央堆向两侧劈散）与真实碰撞力矩/侧向横摆冲击反馈；② `camera_25d.py` 始终将对手车身纳入物理遮挡体（挡住身后物块），并在 `opponent_detect_prob = 0.0` 时不输出 `opponent` 标签，同时注入 `8%` 车身反光/暗部误识别为 `black`/`orange` 的干扰框；③ `arena.py::MatchReferee` 增加物块最近施力方 `last_touched_by`（含连锁推挤传递），避免对手将物块推入对手区或误推入我方区时误判我方违规；④ `visualizer.py` 同步绘制尖头五边形/宽 T 铲外形与 `YOLO-BLIND` 标注；⑤ `tactics.py` 新增策略 `G`（零 YOLO 对手标签、纯靠车端 M2006 堵转扭矩与 `BMI088` 异常横摆触发的载货侧绕/空车后退盲触脱困 `BLIND_UNSTICK` + 首单解锁后孤立物资快抓）与 `run_opp_ab.py` 并行压测脚本；⑥ `tests/test_sil_sim.py` 新增 3 项尖头劈堆、YOLO 盲视遮挡及裁判器归因单测。
- **涉及模块**：`tools/sim/config.py`、`tools/sim/arena.py`、`tools/sim/camera_25d.py`、`tools/sim/visualizer.py`、`tools/sim/tactics.py`、`tools/sim/run_opp_ab.py`、`tests/test_sil_sim.py`、`docs/changelog.md`。
- **验证**：桌面通过 `python -m unittest discover -s tests -v`（全量单测，含 `tests/test_sil_sim.py` 13/13）、`python scripts/check_repository.py` 及 4 类盲视对手 × 8 种子 × 4 策略（A/E/F/G）共 128 局 3 分钟压测（综合均分 `F 16.9 / 中位 17.5 / 最高 50 / 首单 87.5%` > `G 15.5` > `A 9.5` > `E 9.2`，其中 `G` 在尖头冲撞车 `21.2p / HV=2` 与门前骚扰车 `12.5p / 100% 首单` 均取得全场最高分）；零生产代码改动，不涉及上板烧录。

### 2026-12-16 — 迭代优化仿真策略 F（E2）：0 浅蓝/0 错半区、40 局均分 23.9、单局最高 60 分 (`feat/railzfh/sil-sim`)
- **改动**：在不改动任何固件与 MaixCAM 生产代码的前提下，基于 `E` 组 40 局瓶颈日志新增并迭代升级仿真策略 `F`（`E2 SafeDrop+ZeroFreeze+ImuHome`）：① 在 `sil_bridge.cpp` 增加默认关闭的 `fast_exit_mode = 3`（核验失败 0 ms 干净退出，消除 `2.5 s` 冻结空等）与 `drop_push_min_m`（对齐实车 `0.40 m` 推坡防挂坡）；② 在 `tactics.py` 的 `TacticalVisionProcessor` 增加安全区已送达物块过滤（避免送货避障把自家已入区物块误判为路障）、微偏离黑中线的安全区对准（`0.56/0.44` + `±7.2°` 推坡前对准门控）、“浅蓝避让第一 / 目标锁定第二”滞回排序与高价值橘块优先；③ 在 `TacticalSilSimulator` 新增斜向绕障 `LANE_DODGE`、近距对手紧急避让 `OPP_EVADE`、基于 `BMI088` 南北轴先验的最短路径寻区 `IMU_HOME_TURN` 及首单解锁后 `LOAD:3`。
- **涉及模块**：`tools/sim/sil_bridge.cpp`、`tools/sim/firmware_bridge.py`、`tools/sim/tactics.py`、`docs/changelog.md`。
- **验证**：桌面通过 `tests/test_sil_sim.py`（10/10 全通过）、`python scripts/check_repository.py` 及 40 种子 `E vs F`（80 局）并行压测——`F` 达成 40 局均分 **`23.9`**（最高 **`60`**、`official_clean 41.2`、`official_mild 33.8`、`official_dirty 19.5`）、无对手 32 局 **100% 首单且 0 违规**、全 40 局 **`0` 浅蓝入区 / `0` 放错半区**；零生产代码改动，不涉及上板烧录。

### 2026-12-16 — 新增 A/B/C/D/E 五策略 200 局并行 SIL 对照实验套件 (`feat/railzfh/sil-sim`)
- **改动**：在不改动任何固件与 MaixCAM 生产文件的前提下，于仿真工具内新增 5 组策略 A/B 实验框架：① `sil_bridge.cpp` 与 `firmware_bridge.py` 扩展可选、默认关闭的仿真实验接口 `sil_set_tactic_override`（保留实车开杆俯仰 `≥1150 µs` 防撞联锁与真实 C++ LADRC/舵机/任务状态机，并支持 `enable_turn_pi` 对比验证 `CHASSIS_MODE_TURN` 角速度 PI）；② 新增 `tools/sim/tactics.py` 与 `tools/sim/run_ab.py`，以纯视觉观测与遥测实现并对比 **A（基线）**、**B（开局直冲）**、**C（闭框旁转拨散+孤立度排序+微左转退让+首单后 `LOAD:2`）**、**D（`20 mm` 左钩三段式拉扯单抠+`1150 µs` 右扫掠区清空合杆+微左转退让+`LOAD:2`）** 与 **E（C+D 组合+`far_lane_roi` 送货路径避障+Turn-PI）**，支持多进程并行压测与同种子快照导出。
- **涉及模块**：`tools/sim/sil_bridge.cpp`、`tools/sim/firmware_bridge.py`、`tools/sim/tactics.py`、`tools/sim/run_ab.py`、`docs/changelog.md`。
- **验证**：桌面通过 `python -m unittest discover -s tests -v`（66/66 全通过）、`python scripts/check_repository.py` 及 40 种子 × 5 策略共 200 局 3 分钟全流程并行压测（`E` 组合均分 `20.0`、首单成功率 `92.5%`、浅蓝入区 `0/40`，对比基线 `A` 均分 `2.6`、首单 `25.0%`）；零生产代码改动，不涉及上板烧录。

### 2026-12-16 — 按实车测量更新仿真不对称围框与 2D 方形刚体物理 (`feat/railzfh/sil-sim`)
- **改动**：按实车顶视测量图与 CAD 蓝/橙结构更新 SIL 仿真几何与物理模型（生产固件与视觉代码零改动）：① `config.py` 将旧对称 `140×100 mm` 粗翼围框替换为实车不对称结构（内宽 `160 mm`、内深 `100 mm`、薄杆厚 `6 mm`；左固定杆 `85 mm` 全程落地并带前端向右 `20 mm` 内钩；右+前一体 `L` 型活动杆 `100×150 mm` 随单舵机同步抬落，开杆时右侧敞开；合理简化为横向居中、平直底盘前推面与二值抬落阈值）；② `arena.py` 将圆盘物块升级为带 `I=(2/3)h^2` 惯量的 2D 可旋转 `50×50 mm` 方形刚体 SAT 接触求解与 2 倍子步防穿模，可真实复现 20 mm 左钩“纯直退滑脱 / 边退边右转锁死单抠 / 边退边左转吐出”与闭框转角拨散力学；③ `camera_25d.py` 与 `visualizer.py` 同步支持旋转方块投影、蓝固定杆+20 mm 钩与橙 L 型活动杆绘制；④ `tests/test_sil_sim.py` 新增 3 项不对称围框与刚体力学单测。
- **涉及模块**：`tools/sim/config.py`、`tools/sim/arena.py`、`tools/sim/camera_25d.py`、`tools/sim/visualizer.py`、`tests/test_sil_sim.py`、`docs/changelog.md`。
- **验证**：桌面通过 `python -m unittest discover -s tests -v` 与 `python scripts/check_repository.py --staged`，完成 20 局真实围框基线基准与左钩/闭框扫散物理验证；未改动生产固件代码，不涉及上板烧录。

### 2026-12-16 — 新增只读 2D/2.5D 恶劣扰动 SIL 闭环仿真体检工具 (`feat/railzfh/sil-sim`)
- **改动**：在不改动任何固件与 MaixCAM 生产逻辑的前提下，新增 `tools/sim/` 只读软件在环（SIL）仿真平台：`sil_bridge.cpp` + `firmware_bridge.py` 直接以 `g++` 编译真实 `Class_Rescue_Mission`、`Class_Chassis_Drive`、`Class_Wheel_LADRC` 与 `Class_Servo_Controller` 并按 `tsk_config_and_callback.cpp` 参数与防撞联锁 1 ms 步进；`arena.py` 实现官方 `3000×3000 mm` 赛场、20 块推挤与前杆围框刚体物理、减速带/紫坡阻力、对手车与独立规则裁判器；`camera_25d.py` 实现随真实俯仰脉宽联动的 2.5D 针孔投影、MaixCAM 排空握手与 `clean / mild_real / dirty_stress / adversarial_opp` 四档恶劣扰动注入，直连真实 `maixcam/vision.py::RescueVisionProcessor`；提供 `run_sim.py` 批量体检 CLI、`visualizer.py` OpenCV 双画面回放与 `tests/test_sil_sim.py` 单测。
- **涉及模块**：`tools/sim/sil_bridge.cpp`、`tools/sim/firmware_bridge.py`、`tools/sim/config.py`、`tools/sim/arena.py`、`tools/sim/camera_25d.py`、`tools/sim/simulator.py`、`tools/sim/visualizer.py`、`tools/sim/run_sim.py`、`tests/test_sil_sim.py`、`docs/changelog.md`。
- **验证**：桌面通过 `python -m unittest discover -s tests -v`（63 项全通过，含 7 项 SIL 闭环与裁判器单测）、`python scripts/check_repository.py --staged` 及 10 组 × 4 种子共 40 局 3 分钟全流程压力体检；未改动固件生产代码，不涉及上板烧录。

### 2026-12-16 — `MISSION_APPROACH_HOME` 接入基于 `BMI088` 航向的平滑跑道进近对正 (`feat/railzfh/closed-gate-drop-push`)
- **改动**：在 `Struct_Mission_Inputs` 透传板载 `BMI088` 绝对航向 `heading_rad` / `heading_valid`（由 `tsk_config_and_callback.cpp` 提供）；在 `PA15` 启动发车进入 `MISSION_LAUNCH_CROSS_BUMPS` 瞬间，按纵深出区约定（`Z1/Z2` 朝图下/南、`Z3/Z4` 朝图上/北）锁存己方安全区垂直入坡法线航向（红方朝图上/北、蓝方朝图下/南）；在 `MISSION_FIND_HOME` 切入及 `MISSION_APPROACH_HOME` 逼近阶段新增 `Compute_Home_Align_Bias_Rad()`，按视线世界角偏离法线的角度 `alpha` 计算平滑切入偏置（增益 `0.80`、上限 `±0.30 rad` / 约 `±17°`，距离 `380 → 220 mm` 线性归零，含 `|alpha| <= 1.80 rad` 防 `180°` 反摆保护、`raw |vis_err| <= 0.42 rad` 视野保护及 `Start_Zone == 0` 降级纯视觉逼近），避免从两侧斜向撞上 `660 mm` 紫坡边角；补充 8 组发车映射、瞬时极性/归零/防反摆、闭环 2D 运动学单测与 `run_rtos_drive.py` 的 `home_align` 端到端联调场景，并同步架构、路线图、协议、装调与测试文档。
- **涉及模块**：`User_File/3_Robot/Mission/rescue_mission.h/.cpp`、`User_File/4_Task/tsk_config_and_callback.cpp`、`tests/firmware/test_rescue_mission.cpp`、`tests/firmware/run_rtos_drive.py`、`docs/rescue-architecture.md`、`docs/roadmap.md`、`docs/calibration-and-bringup.md`、`docs/protocol-v1.md`、`docs/testing-and-verification.md`、`docs/changelog.md`。
- **验证**：桌面通过 7/7 C++ 单元测试、23/23 RTOS 集成测试（含新增 `home_align`）、`run_drv_uart.py`、`run_drv_can.py`、56/56 Python 单测及干净目录 STM32 交叉编译（`FLASH 122904 B / 11.72%`，`RAM_D1 252032 B / 76.91%`）；尚未烧录实车验证斜向进坡拉正与闭杆冲坡效果。

### 2026-12-16 — 卸货策略改为闭杆冲坡、到位停稳抬杆后再倒车脱离 (`feat/railzfh/closed-gate-drop-push`)
- **改动**：调整 `MISSION_APPROACH_HOME` → `MISSION_DROP_OPEN_AND_PUSH` 与 `MISSION_DROP_BACKOUT_VERIFY` 动作顺序：冲过 `20 mm` 紫坡推进 `0.40 m` 全程保持平视闭杆（`Gate_Closed_Us = 1513 µs`）拢住物块防止过坡侧滑脱落；推到位或顶停进入 `MISSION_DROP_BACKOUT_VERIFY` 后请求抬杆开框（`Gate_Open_Us = 2100 µs`），并在 `Sub_Phase 0`（倒车前）与 `Sub_Phase 2`（视觉断流中断推坡后原地转身前）均等待 `in.gate_settled`（最多 `1500 ms`），确保前杆完全抬起后再倒车 `-0.35 m` 或转身 `150°` 不带出物块；同步更新任务单测与架构/协议文档。
- **涉及模块**：`User_File/3_Robot/Mission/rescue_mission.cpp`、`tests/firmware/test_rescue_mission.cpp`、`docs/rescue-architecture.md`、`docs/protocol-v1.md`、`docs/changelog.md`。
- **验证**：桌面通过 7/7 C++ 单元测试、22/22 RTOS 集成测试（`run_rtos_drive.py`）、`run_drv_uart.py`、`run_drv_can.py`、56/56 Python 单测与干净目录 STM32 交叉编译；尚未烧录实车验证闭杆冲坡与推到位原地抬杆效果。

### 2026-12-16 — 固化摄像头远/近视与前杆分态抬起标定角度、升级防撞联锁并修复堵转锁存泄漏 (`fix/railzfh/bump-wiggle-and-servo-interlock`)
- **改动**：按 USART10 串口滑块实测结果固化摄像头平视 `Pitch_Far_Us = 1310 µs`（及动态俯仰追踪初始值 `pitch_track_init_us = 1310 µs`）、俯视 `Pitch_Near_Us = 1000 µs` 与前杆低头态抬起上限 `Gate_Open_Near_Us = 1928 µs`（远视态抬杆仍为 `Gate_Open_Us = 2100 µs`，放下统一为 `Gate_Closed_Us = 1513 µs`）；新增 `Desired_Gate_Pulse_Us()` 与 `Gate_Above_Near_Safe` 防撞联锁（高位区 `> 1928 µs` 限制俯仰在 `[1150, 1550] µs`，回落稳住后允许低至 `1000 µs` 并在 `[1513, 1928] µs` 自由开合；低头态请求全抬时先停 `1928 µs` 待相机抬至 `>= 1150 µs` 再续抬）；同步修复视觉中断及停稳门控下中止盲关杆时一并复位 `Camera_Near_Cmd = false` 以确保前杆单调退回 `2100 µs`；在 `Class_Chassis_Drive::Request_Stop()` 与 `Prepare_Active_Mode()`（跨模式切换）中清零锁存的 `Stalled` 标志，防止发车越减速带或吞块补走阶段锁存的堵转状态泄漏到随后的 `MISSION_SEARCH_TARGET` / `MISSION_FIND_HOME` 触发误脱困；清理全部临时 `wt-uart10-pitch-tune` 调试代码并同步文档。
- **涉及模块**：`User_File/3_Robot/Drive/chassis_drive.cpp`、`User_File/4_Task/tsk_config_and_callback.cpp`、`User_File/3_Robot/Mission/rescue_mission.h/.cpp`、`tests/firmware/test_chassis_drive.cpp`、`tests/firmware/test_rescue_mission.cpp`、`tests/firmware/run_rtos_drive.py`、`docs/rescue-architecture.md`、`docs/calibration-and-bringup.md`、`docs/roadmap.md`、`docs/protocol-v1.md`、`docs/changelog.md`。
- **验证**：桌面通过 7/7 C++ 单元测试（含跨模式与 `Request_Stop()` 清除堵转锁存回归测试）、22/22 RTOS 集成测试（`run_rtos_drive.py`，覆盖越减速带堵转后进入 `SEARCH_TARGET` 400 ms 不误脱困且新冻结 `>= 1200 ms` 才脱困、低头开杆限高 `1928 µs` 与防撞切换）、`run_drv_uart.py`、`run_drv_can.py`、56/56 Python 单测与干净目录 STM32 交叉编译；双舵机端点与分态抬杆已在实车上板验证，`chassis_drive.cpp` 堵转锁存清除补丁待重新烧录上板复验。

### 2026-12-16 — 修复出发区越减速带误脱困/转圈、保护推坡卸货并升级脱困边摆边退 (`fix/railzfh/bump-wiggle-and-servo-interlock`)
- **改动**：将发车越减速带（`MISSION_LAUNCH_CROSS_BUMPS`）与推货进安全区（`MISSION_DROP_OPEN_AND_PUSH`）移出堵转脱困触发列表；越减速带距离/速度放宽至 `0.75 m / 0.20 m/s` 并记录累计前进距离，遇短时视觉闪断或压坡偏航中止后按剩余距离自动续跑（最多 2 次）；推坡/卸货倒车距离放宽至 `0.40 m / -0.35 m`，推坡顶住边沿堵转直接转入卸货倒车收尾（不丢计分与首单解锁）；底盘扭矩上限 `M2006_Torque_Limit` 从 `0.9 -> 1.2 Nm`、机械堵转时长 `stall_duration_ms` 从 `600 -> 1200 ms`；场中脱困（`MISSION_ESCAPE_RECOVERY`）倒退距离放宽至 `-0.18 m`，并改为以 `-0.135 m/s` 往后退为主、每 `350 ms` 叠加 `±0.45 rad/s` 左右摆头后再停稳转 `45°`；记录 `USART10` 作为按需临时调试口；同步更新宿主测试与全套设计/路线图/协议/装调文档。
- **涉及模块**：`User_File/4_Task/tsk_config_and_callback.cpp`、`User_File/3_Robot/Mission/rescue_mission.h/.cpp`、`tests/firmware/test_rescue_mission.cpp`、`tests/firmware/run_rtos_drive.py`、`docs/rescue-architecture.md`、`docs/roadmap.md`、`docs/protocol-v1.md`、`docs/calibration-and-bringup.md`、`docs/changelog.md`。
- **验证**：桌面通过 7/7 C++ 单元测试、22/22 RTOS 集成测试、`run_drv_uart.py`、`run_drv_can.py`、56/56 Python 单测与干净目录 STM32 交叉编译；已烧录实车验证出发区连过减速带正常，推坡收尾与场中摆头脱困待完整赛场多趟闭环验证。

### 2026-12-11 — 自动速度模式接入 BMI088 角速度 PI 闭环并整体提速 1.5 倍 (`fix/railzfh/ignore-zone-blocks-after-drop`)
- **改动**：在 `Class_Chassis_Drive::Update()` 的自动 `CHASSIS_MODE_VELOCITY` 分支接入带条件抗饱和的 BMI088 角速度 PI 闭环（`Kp = 0.55`、`Ki = 1.80`、积分限幅 `±0.90 rad/s`、换向/零指令清零，手动遥控保持轻阻尼防架空积分饱和）；将 `M2006_Forward_Rpm`（`50 -> 75 rpm`）、`M2006_Acceleration_Rpm_Per_S`（`50 -> 75 rpm/s`）、底盘斜坡（`120 -> 150 rpm/s`）及任务各行进/转向速度整体提高 1.5 倍（`search_omega / align_max_omega = 0.95 rad/s`、`align_min_omega = 0.20 rad/s`、`approach_max = 0.15 m/s`、`bump_cross / drop_push = 0.165 m/s` 等）；同步修复闭杆脱困及视觉闪断恢复跳转不再回退已废弃的 `MISSION_CLOSE_GATE_VERIFY`（改保持平视直回 `MISSION_FIND_HOME`）；补充 50% 履带打滑 IMU 角速度闭环与闭杆脱困回归单测，并同步全部文档参数。
- **涉及模块**：`User_File/3_Robot/Drive/chassis_drive.h/.cpp`、`User_File/3_Robot/Mission/rescue_mission.h/.cpp`、`User_File/4_Task/tsk_config_and_callback.cpp`、`tests/firmware/test_chassis_drive.cpp`、`tests/firmware/test_rescue_mission.cpp`、`docs/rescue-architecture.md`、`docs/calibration-and-bringup.md`、`docs/roadmap.md`。
- **验证**：桌面干净编译、C++ 宿主测试、RTOS 集成测试与 Python 单测全通过；独立 8 s 原地旋转测试固件已实车落地实测通过（`±0.95 rad/s` 旋转顺畅、略微偏移属履带滑移正常范围），正式完整比赛固件待烧录后实测整趟闭环。

### 2026-12-10 ~ 2026-12-11 — 建立设计/路线图/版本迭代文档体系并全量对齐现行代码 (`fix/railzfh/ignore-zone-blocks-after-drop`)
- **改动**：将 `docs/rescue-architecture.md` 扩充并同步为涵盖官方赛场布局、固件四层已实现模块、MaixCAM 管线、安全联锁与现行参数快照的唯一设计事实源；新建 `docs/roadmap.md` 与 `docs/changelog.md`；全量同步 `README.md`、`docs/protocol-v1.md`、`docs/calibration-and-bringup.md`、`docs/testing-and-verification.md` 与 `maixcam/README.md` 中的超时（`800 ms` / `1500 ms` / `10 s`）、`UART5 (PD2)` SBUS 引脚、前杆口径、现行状态机流程、`deploy.sh`、远视安全区物块屏蔽及 `test_sbus_remote.cpp` 说明（配套的 `AGENTS.md` 规则更新按协作规范拆为独立规则 PR 提交）。
- **涉及模块**：`README.md`、`docs/rescue-architecture.md`、`docs/roadmap.md`、`docs/changelog.md`、`docs/protocol-v1.md`、`docs/calibration-and-bringup.md`、`docs/testing-and-verification.md`、`maixcam/README.md`。
- **验证**：纯文档改动，通过 `python -m unittest discover -s tests -v` 与仓库策略扫描（不涉及固件代码与上板行为）。

### 2026-12-10 — 远视屏蔽安全区内物块与卸货后掉头脱离 (`5cfbb0d`, `fix/railzfh/ignore-zone-blocks-after-drop`)
- **改动**：远视选目标时收集红/蓝安全区及关联紫坡区域，按物块底边接地点忽略已送达安全区内的物块；卸货倒车停稳后新增 `drop_turn_away_rad`（约 `150°`）原地转身离开安全区再继续搜索下一目标。
- **涉及模块**：`User_File/3_Robot/Mission/rescue_mission.h/.cpp`、`maixcam/vision.py`、`tests/firmware/test_rescue_mission.cpp`、`tests/test_maixcam_protocol_and_vision.py`。
- **验证**：固件编译、宿主单测与 Python 视觉单测通过；待实车闭环验证。

### 2026-12-10 — 整合 PR #6 控制与视觉精简、补全倒车开杆修复与宿主测试 (`e9cea6f`, PR #7)
- **改动**：应用实测 SBUS 左摇杆与舵机端点标定（前杆 `1513/2100 µs`、俯仰 `900/1150/1300 µs`、`Pitch_Mid_Us = 1150 µs`）；大幅精简 MaixCAM 视觉管线并新增一键部署脚本 `maixcam/deploy.sh`；更新任务状态机（远视动态俯仰追踪 `1150..1550 µs`、补走 `8 cm` 吞块、`INSPECT_CORRAL` 直跳 `FIND_HOME`、远视直推卸货、视觉超时 `800 ms`、关闭视觉打滑与无进展锁停）；6S 电池增加冷启动有效前不误锁与 10 帧欠压消抖；修复倒车等开杆逻辑并同步更新固件与 Python 测试。
- **涉及模块**：`User_File/2_Device/Battery/dvc_battery.h`、`User_File/3_Robot/Drive/chassis_drive.*`、`User_File/3_Robot/Mission/remote_drive.*`、`User_File/3_Robot/Mission/rescue_mission.*`、`User_File/4_Task/tsk_config_and_callback.cpp`、`maixcam/`、`docs/calibration-and-bringup.md`、`tests/`。
- **验证**：固件构建、C++ 宿主测试与 Python 单测通过；遥控、舵机端点与抓绿块已实车验证，抓绿后完整找区卸货闭环继续在实车联调。

### 2026-12-09 — 修正双舵机安装方向与慢速缓动行程 (`6b7ecd2`, PR #5)
- **改动**：根据实车装机方向修正前杆与相机俯仰舵机目标脉宽方向，降低舵机运动速率与行程冲击。
- **涉及模块**：`User_File/4_Task/tsk_config_and_callback.cpp`、`docs/calibration-and-bringup.md`、相关测试。
- **验证**：固件编译与宿主测试通过，并已完成台架舵机实测。

### 2026-12-04 — 集成整车自主救援任务、MaixCAM 混合视觉、双串口与 SBUS 遥控 (`2e79ebe`, PR #4)
- **改动**：落地双 `M2006` 差速/定距/定角/堵转底盘控制、50 Hz 双舵机驱动、二进制通信协议 v1、`USB CDC + USART1` 双串口热切与 20 Hz 遥测、自主救援状态机、SBUS 手动遥控调试、`maixcam/` 触屏 UI 与 YOLO11/LAB 混合视觉及全套桌面仿真测试与文档。
- **涉及模块**：`User_File/`、`maixcam/`、`docs/`、`tests/`。
- **验证**：固件交叉编译、RTOS 宿主集成测试与 Python 单测通过；部分功能随后在 PR #5/#7 完成实车标定与精简。

### 2026-11-25 — 移植 LADRC 定距直行与 BMI088 姿态解算至 FreeRTOS (`81f6128`)
- **改动**：在 FreeRTOS 任务框架下接入双轮 LADRC 定距直行与 `BMI088` SPI2 1 kHz 采样 + EKF 航向解算。
- **涉及模块**：`User_File/2_Device/IMU/BMI088/`、`User_File/3_Robot/Drive/`、`User_File/4_Task/`、`tests/firmware/`。
- **验证**：固件编译、BMI088 与直行宿主测试通过，实车 1 m 直行标定完成。

### 2026-11-22 — 主控控制与状态任务迁移至 FreeRTOS (`7c93d42`)
- **改动**：完成 DM-MC02 工程从裸机向 CMSIS-RTOS2 / FreeRTOS 三任务结构（`controlTask` / `imuTask` / `statusTask`）迁移，补充 [docs/rtos-migration.md](rtos-migration.md)。
- **涉及模块**：`Core/`、`Middlewares/Third_Party/FreeRTOS/`、`User_File/4_Task/`、`dm02_test.ioc`、`docs/rtos-migration.md`。
- **验证**：干净目录交叉编译、RTOS 宿主测试通过并上板启动验证。

### 2026-11-15 ~ 2026-11-16 — 6S 电池电压监测、欠压锁死与提交粒度规范 (`241cf51`, `0512e7f`, PR #2)
- **改动**：新增 6S 电池 ADC DMA 采样、WS2812 电压渐变显示与低于 `19.8 V` 欠压锁死停机；补充 [docs/battery-monitor.md](battery-monitor.md) 实测记录，并在协作规则中明确聚焦提交粒度。
- **涉及模块**：`User_File/2_Device/Battery/`、`User_File/4_Task/`、`docs/battery-monitor.md`、`AGENTS.md`。
- **验证**：固件编译、单测与上板分压/欠压联锁实测通过。

### 2026-11-07 — 初始化固件工程与协作门禁 (`4e60952`, PR #1)
- **改动**：建立 `dm02_test` STM32H723 固件基线、`AGENTS.md` / `CONTRIBUTING.md`、Git LFS 资料包跟踪、本地 `pre-push` 策略钩子、CI 与仅高风险路径要求独立智能体审阅的校验脚本。
- **涉及模块**：仓库根目录规则与构建配置、`.github/`、`.githooks/`、`scripts/`、`tests/`。
- **验证**：仓库策略测试、审阅脚本测试与 CI 固件构建通过。
