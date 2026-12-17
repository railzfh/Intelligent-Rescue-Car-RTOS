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
