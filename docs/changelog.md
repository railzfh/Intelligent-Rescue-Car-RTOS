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

### 2026-12-18 — 新增 MaixCAM 局部地平面 9 点单应性标定工具 (`fix/railzfh/pre-drop-corral-graze-and-closed-escape`)
- **改动**：新增独立 PC 端 PyQt6 标定工具 [tools/ground_calib.py](../tools/ground_calib.py) 及单测 [tests/test_ground_calib.py](../tests/test_ground_calib.py)（不改动 STM32 固件与 MaixCAM 运行代码）：支持加载 `FAR (1310 µs)` 原始图像、9 点（或任意 `>= 4` 点）地面 `(dx, dy)` 可编辑表格与 `L_front`（双履带中心到闭杆前横杆前沿距离）自动坐标系换算、6× 像素级放大镜与方向键 `0.5 px` 微调、归一化 DLT / OpenCV LM 单应性求解（同时输出 `H_front` 与 `H_base` 及逆矩阵）、实时叠加 `10 cm` 地面虚拟网格与车身中轴线、悬停/探针实时测距验证、2D 鸟瞰（BEV）误差预览及一键复制/保存/导入 JSON。
- **涉及模块**：`tools/ground_calib.py`、`tests/test_ground_calib.py`、`docs/changelog.md`。
- **验证**：桌面通过 `py_compile`、`python -m unittest discover -s tests -p "test_ground_calib.py" -v`（4/4 通过，全套 74 项中 70 项既有单测及 4 项新增单测均通过）、`QT_QPA_PLATFORM=offscreen` 加载实拍原图与 9 点点击/重绘/JSON 导出冒烟测试、`git diff --check`；未改动 STM32 固件与 `maixcam/` 运行时代码，待用户实图标定并导出参数后接入局部路径规划。

### 2026-12-18 — 修复冲坡前杆外前角冲突块误入围框、升级平滑弧线绕近并补齐退回后坡脚残留复推/清门 (`fix/railzfh/pre-drop-corral-graze-and-closed-escape`)
- **改动**：针对实车“闭杆冲坡前冲突色块拦截”与“卡坡脚未推进去却盲计送达/无法复推”完成闭环修复：① **修复前右角冲突块擦边误入围框导致抬杆丢货**：[maixcam/yolo.py](../maixcam/yolo.py) 修复 `_box_in_corral()` 中 `min(25, 15% * area)` 将实拍大物块重叠门槛错锁在 `25 px`（0.3%）的缺陷——改为普通块需中心在 `near_corral_roi` 内、或横向居中且重叠 `>= 25%`、或侧外重叠 `>= 40%` 才判入框（浅蓝/未知保留中心 X/Y 对齐或重叠 `>= 5%` fail-closed）；[User_File/3_Robot/Mission/rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h) / [rescue_mission.cpp](../User_File/3_Robot/Mission/rescue_mission.cpp) 在 `MISSION_DROP_OPEN_AND_PUSH` Sub 0 中拆分 `Pending_Near_Cyan_Event`（框内浅蓝保持单帧零延迟开杆分离）、为无浅蓝超量/混装增加连续 3 帧防抖，并让已确认合法且框前受阻时的闪烁超时改走闭杆绕角而非抬杆丢货；② **升级冲坡前闭杆平滑弧线绕近**：[maixcam/vision.py](../maixcam/vision.py) 在 `NEAR` 态且 `VIS_FLAG_DROP_PATH_CLEAR = 0` 时复用 `target_err_x_mrad`（保持协议 `ver = 0x02` 不变）回传框前阻挡块平均偏角；[rescue_mission.h/.cpp](../User_File/3_Robot/Mission/rescue_mission.cpp) 新增 `Start_Drop_Detour()` 与 `MISSION_ESCAPE_RECOVERY` Sub 4，冲坡前闭杆受阻时执行**闭杆直线倒退 `0.30 m` → 自动朝空侧转 `±65°` → 双履带同向平滑圆弧（`v = 0.14 m/s, ω = ∓0.50 rad/s, R ≈ 0.28 m`）绕近 `0.36 m`**，后半段锁定安全区（`<= 15°`）无缝切入 `MISSION_APPROACH_HOME`（当趟暂停 `BMI088` 跑道拉正偏置，重试换向并加大弧线）；③ **补齐退回后 `FAR` 坡脚残留检测、分级复推与清门放弃**：[maixcam/vision.py](../maixcam/vision.py) 新增 `_is_block_inside_safe_zone()`（原图可用时检查物块底边下方 `6 px` 条带红/蓝垫面 LAB 像素，修正斜视角矩形外框误吞坡外白地物块的问题）与 `_collect_front_residual_blocks()`，在 `FAR` 态且处于 `MISSION_DROP_BACKOUT_VERIFY` 时仅当正前方扇区（`|bearing| <= 385 mrad`、`y2 >= max(115, home.y2 - 24)`）安全区垫面外无本趟同色残留物块才置位 `VIS_FLAG_DROP_CONFIRMED`（存在残留时将 `target` 指向该残留块）；[rescue_mission.h/.cpp](../User_File/3_Robot/Mission/rescue_mission.cpp) 在 `MISSION_DROP_BACKOUT_VERIFY` Sub 2 改为连续 3 帧 `FAR` 核验 `VIS_FLAG_DROP_CONFIRMED`，无残留才计入 `Delivered_*`、解锁 `First_Green_Unlocked` 并掉头 `150°` 离场；连续 3 帧检测到坡脚残留（或闪烁超时且见过残留）则**绝不计分、不解锁首单、不掉头**，直接切回 `APPROACH_TARGET` 重抓分级处理——第 1、2 次走方式 B 直接闭杆重推；第 3 次抓回闭杆后走 `Start_Drop_Reposition()`（闭杆直退 `0.15 m` → 朝安全区中心侧偏转 `55°` → 闭杆直进 `0.13 m` → 回正 `FIND_HOME` 重推）；第 3 次仍残留则抓回闭杆走 `Start_Drop_Relocate()`（闭杆直退 `0.30 m` 拉离紫坡 → 背离安全区转 `90°` → 转交 `BACK_OUT_SEPARATE` 抬杆放下 + 退 `0.18 m` + 再转 `60°` 离场，若重抓遇浅蓝/超时则直接放弃移走并掉头 `150°` 离场）；④ 补充实拍快照与分级复推/换角/清门 Python 与 C++ 回归测试，同步更新 `docs/{rescue-architecture,protocol-v1,changelog}.md`。
- **涉及模块**：`maixcam/{yolo,vision}.py`、`User_File/3_Robot/Mission/rescue_mission.{h,cpp}`、`tests/test_maixcam_yolo_hybrid.py`、`tests/firmware/test_rescue_mission.cpp`、`docs/{rescue-architecture,protocol-v1,changelog}.md`。
- **验证**：桌面通过 `py_compile`、`python -m unittest discover -s tests -v`（70/70 通过）、`g++ -std=c++17 -Wall -Wextra -Werror` 编译并运行 `tests/firmware/test_rescue_mission.cpp`、`python tests/firmware/run_rtos_drive.py`（23/23 通过）、`git diff --check`，以及干净目录 STM32 交叉编译（`build/verify-repush-20261218-173637588/dm02_test.elf.elf`，`FLASH 127588 B / 12.17%`，`RAM_D1 252176 B / 76.96%`，零新增告警）；已通过 CMSIS-DAP + OpenOCD 完成 STM32 烧录校验（`build/verify-repush-20261218-173637588/flash-20261218-173947.log`：`Programming Finished`、`Verified OK`、`Resetting Target`）。**尚未重新打包部署最新 `maixcam/{yolo,vision}.py` 至 MaixCAM-Pro，且退回坡脚残留核验/分级复推/清门及弧线绕角尚未完成上场实车联调**。

### 2026-12-17 — 冲坡前闭杆低头复核增加框前冲突色块拦截 (`feat/railzfh/pre-drop-conflict-block-guard`)
- **改动**：吸收 57° SIL 仿真交接清单条目 2（零 STM32 固件改动）：在 [maixcam/vision.py](../maixcam/vision.py) 新增 `RescueVisionProcessor._has_front_conflicting_block()`，仅在**闭杆且处于冲坡前复核阶段**（`gate_closed=True`、`MISSION_DROP_OPEN_AND_PUSH` 且 `drop_pushing=False`）时生效；若 `near_drop_roi` 内、围框外且不在安全区/紫坡内（按底边中心接地点 `(cx, y2)` 复用 `_collect_safe_zone_regions()`，避免区外地面物块因顶缘投影重叠紫坡被漏放，也不误拦已入区/坡上物块）存在与当前货物冲突的普通块（首单未解锁拦 `green/black/orange`；解锁后运物资拦 `orange`；运伤员拦 `green/black`），即将 `VIS_FLAG_DROP_PATH_CLEAR` 置 `0` 并复用现有下位机带货后退绕角通路（不影响 `INSPECT_CORRAL`、开杆态、推坡中与 `_verify_drop_inside_correct_half()`）；补充 [tests/test_maixcam_protocol_and_vision.py](../tests/test_maixcam_protocol_and_vision.py) 单测并同步 `docs/rescue-architecture.md`。
- **涉及模块**：`maixcam/vision.py`、`tests/test_maixcam_protocol_and_vision.py`、`docs/{rescue-architecture,changelog}.md`。
- **验证**：桌面通过 `py_compile`、`python -m unittest discover -s tests -v`（68/68 通过）与 `python scripts/check_repository.py --staged`；未改动 STM32 固件（无需重烧）；**尚未重新打包部署至 MaixCAM-Pro 实机联调**。

### 2026-12-17 — 跑道对正防画龙滤波、`57°` 视角护栏校准与触屏 `Z0` 纯视觉切换 (`fix/railzfh/home-align-anti-wiggle-and-hfov`)
- **改动**：针对实车 `MISSION_APPROACH_HOME` 跑道对正开启时可能出现左右画龙的问题，并吸收 57° SIL 仿真交接清单条目 1 与条目 5A（仅 HFOV，**保留**今日已为 `model_13000` 校准的 `near_drop_roi=[24,0,256,66]` 与 `near_corral_roi=[30,108,236,116]`）：① [rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h) / [rescue_mission.cpp](../User_File/3_Robot/Mission/rescue_mission.cpp) 将 `Compute_Home_Align_Bias_Rad()` 改为 `Update_Home_Align_Bias_Rad()`，仅在新视觉帧到来（`Vision_Accept_Counter` 变化）时更新并对 `alpha = wrap(heading + vis_err - Home_Entry_Heading_Rad)` 做跨 `±π` 一阶低通滤波（`Home_Align_Alpha_Lpf = 0.20`），消除 `1 kHz` 实时 IMU 与 `20 Hz + dual_buff` 滞后视觉角之间的短时正反馈；退出非 `APPROACH_HOME` 状态、视觉会话失效或航向无效时自动复位滤波器；为防反摆门限增加滞回（`> 1.80 rad` 触发、`< 1.60 rad` 恢复）；将 `home_align_gain` 由 `0.80` 调至 `0.50`（`home_align_max_bias_rad` 保持 `0.30 rad`），并在 `APPROACH_HOME` 前进时（`linear > 0`）使用更柔和的最小转向角速度 `align_move_min_omega_rad_s = 0.08 rad/s`（原地转向仍保持 `0.20 rad/s`）；将前进原始视角护栏 `Home_Align_Max_Vis_Err_Rad` 由 `0.42 rad` 收紧至 `0.37 rad`（约 `±21.2°`，适配实拍 `57°` 相机 `±28.5°` 半视野）；② [maixcam/config.json](../maixcam/config.json)、[maixcam/config.py](../maixcam/config.py) 与 [tools/maixcam_client.py](../tools/maixcam_client.py) 默认 `camera_hfov_deg` 由 `68.0` 更新为 `57.0`（保留旧快照 `meta.json` 自带 `hfov_deg` 兼容）；③ [maixcam/ui.py](../maixcam/ui.py) 支持再次点击已选中的 `Z1~Z4` 取消为 `Z0`（纯视觉降级），[maixcam/main.py](../maixcam/main.py) `set_zone` 允许 `0..4`（拒绝布尔/浮点）；④ 补充 C++ 宿主单测、Python 单测并同步 `docs/rescue-architecture.md`。
- **涉及模块**：`User_File/3_Robot/Mission/rescue_mission.{h,cpp}`、`maixcam/{config.json,config.py,ui.py,main.py}`、`tools/maixcam_client.py`、`tests/firmware/test_rescue_mission.cpp`、`tests/test_maixcam_{protocol_and_vision,yolo_hybrid,debug_gui}.py`、`docs/{rescue-architecture,changelog}.md`。
- **验证**：桌面通过 `test_rescue_mission`（`-Wall -Wextra -Werror`）、`run_rtos_drive.py`（23/23 通过）、`py_compile`、`python -m unittest discover -s tests -v`（67/67 通过）、`python scripts/check_repository.py --staged` 与干净目录 STM32 交叉编译（`build/verify-flash-20261217-210507971/dm02_test.elf.elf`，`FLASH 123660 B / 11.79%`，`RAM_D1 252048 B / 76.92%`，16 条既有告警无报错）；因本机当前未检测到 CMSIS-DAP 调试器，**尚未烧录至 STM32 实车，MaixCAM 侧亦待重新打包部署后上板实测**。

### 2026-12-17 — 适配 7 类 YOLO11n `v4` 模型（`model_13000`）与 `blackbar` 安全区中线融合 (`feat/railzfh/yolo-v4-blackbar`)
- **改动**：在不改动 STM32 固件与协议 `ver = 0x02` 的前提下，将 `maixcam/` 与 PC 调试端适配为 7 类 YOLO11n `v4` INT8 模型（`0:green, 1:black, 2:orange, 3:cyan` 含天蓝/靛蓝两种块`, 4:red_zone, 5:blue_zone, 6:blackbar`，无 `opponent`/`purple_ramp`），同时完全兼容旧 6 类 `model_12344.mud`：① [maixcam/config.json](../maixcam/config.json) 将 `yolo_model_path` 切至 `/root/models/model_13000.mud`（确认 `near_drop_roi=[24,0,256,66]`、`near_corral_roi=[30,108,236,116]` 已同步，保留 `yolo_use_lab_surfaces=false`、`hybrid_lab_cyan_backup=true`、`yolo_unknown_unmapped=true`）；[maixcam/config.py](../maixcam/config.py) 与 `config.json` 在 `yolo_label_map` 补充 `blackbar` / `black_bar` / `divider` 映射并新增独立阈值 `yolo_blackbar_conf_th = 0.35`（含有限数 `(0, 1]` 校验）；[maixcam/debug_server.py](../maixcam/debug_server.py) 将 `yolo_blackbar_conf_th` 纳入 `TUNABLE_CONFIG_KEYS` 与 `_FLOAT_CONFIG_KEYS` 白名单；② [maixcam/yolo.py](../maixcam/yolo.py) 将 `yolo_blackbar_conf_th` 接入 `min_yolo_detect_conf()` / `threshold_for_label()`，保持 `blackbar` 排除在 `_CONFLICT_LABELS` / `_BLOCK_LABELS` / `_SURFACE_LABELS` 之外（不抑制相邻物块、不入 `unknown`）；在 `refine_yolo_zone_with_lab()` 新增 `_match_zone_blackbar_divider()`，对 `red_zone` / `blue_zone` 优先匹配中心在框内且面积包含率 `>= 0.7`（整数精确比较 `inter_area * 10 >= bb_area * 7`）的高分 `blackbar` 并将其 `cx` 裁剪至 `[8%, 92%]` 作为 `divider_x`，命中时仍保留 `front_ramp`（含 `interior_mats` 下沿参考）提取，并在 `extract_front_ramp=False` 时跳过 LAB 扫描；未检出或使用旧 6 类模型时无缝回退至现有 LAB 双垫/竖黑条及 `home.cx`；`yolo_use_lab_surfaces=true` 时同步剔除 `blackbar`；确认 `maixcam/vision.py` 所有分支忽略 `blackbar` 并补全 `Blob.label` 注释；③ [maixcam/ui.py](../maixcam/ui.py)（使用黄色 `(255,240,40)` 与短标签 `bar` 避免与 `black` 的 `blac` 冲突）与 [tools/maixcam_gui.py](../tools/maixcam_gui.py)（绘制与点击命中测试均在 `NEAR` 态跳过 `blackbar`）支持仅在 `FAR` 态叠画 `blackbar`；④ 补充 `tests/test_maixcam_yolo_hybrid.py` 与 `tests/test_maixcam_debug_gui.py` 单测，并同步 `docs/rescue-architecture.md` 与 `maixcam/README.md`。
- **涉及模块**：`maixcam/{config.json,config.py,debug_server.py,ui.py,vision.py,yolo.py,README.md}`、`tools/maixcam_gui.py`、`tests/test_maixcam_{yolo_hybrid,debug_gui}.py`、`docs/{rescue-architecture,changelog}.md`。
- **验证**：桌面通过 `py_compile`、`config.json` JSON 校验、`python -m unittest discover -s tests -v`（67/67 通过）与 `python scripts/check_repository.py --staged`；未改动 STM32 `User_File/` 固件（无需重烧）；训练侧交接指标为桌面 FP32 ONNX 结果；用户已打包部署 `model_13000` 至 MaixCAM-Pro 实机试跑并反馈无异常（未在桌面逐项采集 INT8 量化精度/帧率统计）。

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
