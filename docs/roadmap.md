# 开发路线图与实车联调进度

本文档记录项目**当前实车状态、已知问题与统一演进路线（Step 0 ~ Step 4）**，与设计文档 [rescue-architecture.md](rescue-architecture.md) 一同作为每次开始任务的必读上下文。代码或阶段计划偏离本文档时，必须先向负责人确认并同步全文校对，及时删除过时、冗余或冲突的旧内容。

---

## 1. 当前验证状态总览

严格区分“实车上板通过”与“桌面编译/宿主仿真通过”（当前代码基线：`main` `5fe261b` / PR #27）：

| 模块 / 能力 | 桌面编译 / 测试 | 实车验证状态 | 备注 |
| --- | --- | --- | --- |
| 6S 电池监测与欠压联锁 | 通过 | 已上板验证 | 连续 10 帧 `< 19.8 V` 锁死断电轨 |
| FreeRTOS 三任务 + 双 M2006 LADRC + BMI088 | 通过 | 已上板验证 | `1 m` 定距直行已标定（轮径 `58 mm`、系数 `0.90`、`75 rpm`、`1.2 Nm`） |
| 双舵机 50 Hz 分态防撞联锁与 SBUS 手动调试 | 通过 | 已上板验证 | 前杆 `1513 / 1928(低头开) / 2100(远视开) µs`、俯仰 `1000 / 1150 / 1310 µs` |
| MaixCAM 触屏选边 + 双串口 + 纯 7 类 YOLO | 通过 | 已上板验证 | `model_13000.mud`、`dual_buff=true`、同帧白地自适应 RGB 安全区判内（`0.25`） |
| 函数/子步骤实时遥测 + 20 Hz 时间线 + 比赛黑匣子/自动录屏 | 通过（PR #23/#24/#27） | **基础已验，v2 黑匣子待复测** | 已采集赛场 Run 1/2 录像与时间轴；PR #27 已扩充 46 B 底盘诊断遥测、帧黑匣子 `.jsonl`、20 Hz `_telemetry20hz.csv`、1000 步视觉诱因时间线与无叠框异常原图，随 Batch 1 一并上板 |
| 出发区越减速带 → 抓单绿 → 无障碍拉正 → 闭杆推坡卸货 → 掉头 | 通过（PR #26） | **单趟已通，多趟待复测** | Run 1/2 已验证越减速带（`4.15 s`）、`PLAN: direct`（`6.85 s`）、推坡（`2.75 s`）、零硬件复位；Run 2 暴露的 4 项连续多趟缺陷已合入 Batch 1，待重烧 STM32 + 更新 MaixCAM 复测 |
| 9 点远视地面单应局部路径规划与绕障 | 通过（PR #25/#26） | **骨架已通，绕障修复待复测** | `RMSE = 0.756 cm`（消除 `-2.99°` 歪斜）；Batch 1 已修复 `FIND_HOME` 反向盲转与单块绕障死锁，待上板复验 |
| 外观无关三层对手避让 / `Cartest` 底盘回流与密集堆分离 | 未开始（孤立块排序已合入） | 未实车验证 | 排在 Step 2.5（Batch 2）与 Step 3 |
| 橘色伤员 / 黑色核心 / 多块混运（`LOAD:2..3`） / 3 分钟对抗压测 | 部分宿主覆盖 | 未实车验证 | 排在 Step 4 |

---

## 2. 当前已知问题、挂起项与待定决策

| 优先级 | 问题 / 事项 | 当前状态与代码位置 | 下一步计划 |
| --- | --- | --- | --- |
| **P0** | Step 2 Batch 1 修复待上板实车复测（连续多趟稳定性） | PR #26（`6272d8c`）已在 [rescue_mission_drop.cpp](../User_File/3_Robot/Mission/rescue_mission_drop.cpp)、[rescue_mission_target.cpp](../User_File/3_Robot/Mission/rescue_mission_target.cpp) 与 [maixcam/vision.py](../maixcam/vision.py) 修复 Run 2 的 4 项缺陷：`FIND_HOME` 原始出画方位 `VIS_FLAG_HOME_RAW_RIGHT` + `Home_Entry_Heading_Rad` 最短角防反向满圈、普通块软绕膨胀缩至 `13.5 cm/+4.5 cm` + `20 cm/3 帧` 滞回 + 温和滚动保视野护栏 + `0.32 rad` 绕障前进锥角、近视蓝垫 `cyan` 巨型误检过滤、双绿分离 `-0.26 m / 1.50 rad` 同向脱离 + 孤立目标优先 + `INSPECT` 非浅蓝 3 帧防抖 + 出发区首次扫描方向 | 重烧最新 STM32 固件并同步更新 MaixCAM 5 个改动文件，实车复测单绿连续多趟闭环与单块绕障，同时顺检云台 `1000 ↔ 1310 µs` 连续 5 次回位抖动（目标 `<= 2~3 px`） |
| **P0** | 场中摆头倒退脱困与闭杆脱困直回 `FIND_HOME` 待实车复验 | [rescue_mission.cpp](../User_File/3_Robot/Mission/rescue_mission.cpp) 与 [rescue_mission_escape.cpp](../User_File/3_Robot/Mission/rescue_mission_escape.cpp) 已将 `ESCAPE_RECOVERY` 升级为 `-0.135 m/s` 叠加 `±0.45 rad/s` 左右摆退 `0.18 m`，并修复闭杆脱困/视觉恢复误跳回旧态 `CLOSE_GATE_VERIFY` | 结合 Batch 1 上场复测，验证带货堵转脱困与脱离后继续平视寻区表现 |
| **P1** | 对手车外观无关避让（Batch 2，前移至 Step 2.5） | 正式赛对手车外观不固定，不能依赖 YOLO 固定 `opponent` 类；当前固件 `opponent_alert` 仅在 `ESCAPE_RECOVERY` Sub 0 中止倒车与停稳选急停，前向绕行与 LED 误检抑制尚未落地 | Step 2.5 落地纯软件三层方案：白地空闲区未知大障碍检测 + 单应物理尺寸滤 LED 误检 + 宽障碍直切 `Start_Drop_Detour` 离视场 IMU 大圆弧 + 带货堵转升级为侧翼圆弧绕行（合流原 `BLIND_UNSTICK`） |
| **P1** | 历史工具与挂起 PR 归档处置 | 本地尚有未提交的 9 点标定工具 `tools/ground_calib.py` 与 `tests/test_ground_calib.py`；另 GitHub 仍有只读 SIL 仿真器挂起 PR #17（`feat/railzfh/sil-sim`，落后 `main` 的 5 文件任务拆分与协议微扩） | 按负责人确认：单独归档 `ground_calib.py` 标定工具；决定 PR #17 是同步最新 `main` 后合入作为桌面回归工具，还是关闭另存 |
| **P2** | 冲坡前低头复核实测收敛、老协议字段与安全走廊/锁停恢复评估 | `DROP_OPEN_AND_PUSH` 已接入闭杆低头复核与退回 `FAR` 坡脚残留复推，协议层保留 `DROP_BASELINE_READY`（已复用作 `HOME_RAW_RIGHT` 别名）/ `GATE_OPEN_SETTLED_ACK`（已复用作 `HOME_PLANNED` 别名）兼容 `ver=0x02`；当前 [rescue_mission_state.cpp](../User_File/3_Robot/Mission/rescue_mission_state.cpp) 旁路 `Proven_Rear_Clear_M` 倒车裁切、`Validate_Corral()` 不检 `VIS_FLAG_CORRAL_SAFE`，[rescue_mission_escape.cpp](../User_File/3_Robot/Mission/rescue_mission_escape.cpp) 未启用连续脱困上限锁停 | Step 4 结合多趟与 3 分钟对抗压测表现，决定是否补黑线 `6%` 偏置、恢复后向走廊门控或连续脱困上限锁停 |

---

## 3. 统一分步演进路线图（Step 0 ~ Step 4）

### 总览进度

| 阶段 | 核心主题 | 当前状态 |
| :--- | :--- | :--- |
| **Step 0** | 纯 YOLO 基线与核心闭环实车跑通 | **已完成** |
| **Step 1** | 步骤级实时遥测 + PC 仪表盘/时间线 + 比赛自动录屏 | **已完成并实车验证**（PR #23、#24） |
| **Step 2** | 9 点地面单应 $H$ 局部路径规划 + Run 2 Batch 1 修复 + 全三档遥测黑匣子 v2 | **代码已合入，待上板复测与收尾**（PR #25、#26、#27） |
| **Step 2.5（Batch 2）** | 外观无关三层对手避让 + LED 误检过滤 + 堵转弧线绕侧翼 | **下一批待开发** |
| **Step 3** | `Cartest` 底盘滑移/TCS 参数回流对齐 + 密集堆分离策略 | **仅视觉孤立块排序已落地，主体待做** |
| **Step 4** | 高分目标（橘 15 / 黑 10）+ `LOAD:2..3` + 3 分钟赛场对抗压测 | **待开展** |

---

### Step 0（已完成）：实车基线跑通

- 已验证双 M2006 LADRC、BMI088 航向闭环、双舵机分态防撞联锁、出发区连过 3 根 `10 mm` 减速带（`4.15 s`）、纯 7 类 YOLO + 同帧白地自适应 RGB 安全区判内（`zone_inside_sat_th = 0.25`）、无障碍跑道拉正（`6.85 s`）、闭杆冲紫坡（`2.75 s`）与坡脚残留核验。

### Step 1（已完成）：调试可视化与全自动录屏

- **PR #23（`7f88e49`）**：`MSG_TELEMETRY` 向后兼容扩展至 `36 B`（发布 `mission_sub_phase` / `mission_step_code` `0..50` / `drive_action` / `step_progress` / `drop_repush_count` / `drop_recovery_mode` / `pitch_target_us`），MaixCAM 新增 `20 Hz` 无丢帧时间线缓存，[tools/maixcam_gui.py](../tools/maixcam_gui.py) 接入彩色实时步骤条、独立轻量「遥测跟踪」与时间线 CSV 导出。
- **PR #24（`7d5cd1a`）**：[tools/match_recorder.py](../tools/match_recorder.py) 实现 `PA15` 正式比赛自动录屏（含中文步骤底栏）并自动保留最近 10 个 `.mp4`。

### Step 2（当前焦点）：9 点地面单应局部路径规划与 Run 2 Batch 1 复测收尾

- **目标**：把单趟寻区/绕障/推坡从 Run 2 的 `162 s` 压回 `35~45 s` 级，稳定跑通首单及连续多趟单绿自动转运。
- **已完成代码**：
  - [x] **PR #25（`eb0fa3f`）**：固化 9 点远视地面单应矩阵（`RMSE = 0.756 cm`，消除 `-2.99°` 偏航）、`VIS_FLAG_HOME_PLANNED` 让权协同、浅蓝/对手硬避障 + 普通块软绕行 + 出镜障碍短时记忆 + GUI 地面规划图层叠画；
  - [x] **PR #26（`6272d8c` / Batch 1）**：修复 `FIND_HOME` 反向盲转（`VIS_FLAG_HOME_RAW_RIGHT` + `Home_Entry_Heading_Rad` 最短角）、解除单块软绕极限环死锁（`13.5 cm / +4.5 cm`、`20 cm / 3 帧` 滞回、温和滚动保视野护栏、`0.32 rad` 前进锥角）、过滤近视蓝区垫面巨型 `cyan` 误检、根治双绿 4 连分离循环（`-0.26 m / 1.50 rad` 同向脱离、孤立目标优先、`INSPECT` 非浅蓝 3 帧防抖、出发区首次扫描方向）；
  - [x] **PR #27（`5fe261b` / 全三档遥测黑匣子 v2）**：STM32 遥测兼容扩至 `46 B`（`cmd_vx/cmd_omega/imu_yaw_rate/max_motor_torque/stall_counter_ms`），MaixCAM 新增 `1000` 步视觉诱因时间线、`400` 槽 20 Hz 批量增量环、`24` 槽纯内存异常原图缓存与 `timing` 计时，PC 录屏同步自动落盘 `.jsonl` + `_telemetry20hz.csv` + `_timeline.csv` + `_events/` 并级联保留最近 10 场。
- **待办收尾**：
  - [ ] 重烧 STM32 固件并同步部署最新 MaixCAM 改动文件，一次性完成 Batch 1 行为修复与全三档黑匣子 v2 实车复测；
  - [ ] 连续切换 5 次 `NEAR 1000 µs → FAR 1310 µs` 复检俯仰舵机回位抖动（`<= 2~3 px`），确认单应投影无回差漂移；
  - [ ] 实车验证 `near_corral_roi` / `near_drop_roi` 闭杆低头复核、红/蓝区 `20 mm` 黑线中线分割、同帧白地自适应判内及场中摆头/闭杆脱困表现；
  - [ ] 归档本地 9 点标定工具 `tools/ground_calib.py` + `tests/test_ground_calib.py`，并敲定挂起 PR #17（`tools/sim/`）的同步合入或清理方案。
- **验收门槛**：实车在 `LOAD:1` 下连续完成 `>= 3` 趟“越减速带 → 抓单绿 → `<= 8 s` 锁定安全区 → 平滑绕单块推入物资半区 → 倒车掉头 → 搜下一块”，**0 次**反向满圈盲转、**0 次**单块绕障死锁、**0 次**蓝垫误报 `cyan`、**0 次**双绿连环分离卡死、半区错位率为 `0`。

### Step 2.5（Batch 2，下一批）：外观无关的三层对手避让闭环

- **目标**：不依赖 YOLO 固定 `opponent` 外观训练，解决任意对手车挡路、对撞顶死与对手机身 LED 诱发误检。
- **关键任务**：
  - [ ] **视觉层**：在 `APPROACH_HOME` 走廊（`y ∈ [home.y2 + 4, 224]`）利用固定高亮白地背景反推非已知 7 类的未知大体积障碍，并借助 9 点地面单应物理尺寸过滤对手车 LED 误检成物块；
  - [ ] **规划层**：遇到宽度超限的大障碍（如 `>= 15~18 cm` 无法视野内单边绕过）时，直接切入现成 `Start_Drop_Detour()` 离视场 IMU 平滑大圆弧绕行；
  - [ ] **物理兜底层（合流原 `BLIND_UNSTICK`）**：将带货寻区/逼近阶段（`FIND_HOME` / `APPROACH_HOME`）的 M2006 堵转脱困升级为闭杆直退 `~0.25 m` + 偏转 `±60°` + `Sub 4` 平滑圆弧前进 `0.35~0.45 m` 绕到对手侧翼（避开对方安全区）。
- **验收门槛**：场内放置任意外观障碍车/纸箱挡在回区通道或正面顶牛时，不误把 LED 当物块、不反复原地顶死，能稳定走弧线绕侧翼完成投递且不入对方安全区。

### Step 3（主线 B）：`Cartest` 底盘实测对齐与密集堆分离策略

- **目标**：打通独立实验台 `Cartest`（`v2.0-bridge`）向比赛固件的“标定对齐 + 动作常量回流”闭环，并在中心 20 块密集紧贴堆场景下稳定破堆取单块。
- **关键任务**：
  - [x] **纯视觉先导（已提前合入 PR #26）**：在 [maixcam/vision.py](../maixcam/vision.py) 为单块模式及橘色伤员引入邻块拥挤惩罚，优先抓取外围孤立块；
  - [ ] **底盘实测参数回流**：用 `Cartest` 在真实赛场地垫上做一次集中标定（直线/转向/圆弧 + 黑匣子 + 可选 ArUco 真值/Real-to-Sim 拟合），将测准的 `odometry_scale`、`track_width_m`，以及实测评估通过的 **TCS 防打滑与更高转速上限**（相对现行 `75 rpm`）回流同步至比赛固件；
  - [ ] **密集堆分离微动作（按实车破堆表现按需合入）**：在 20 块官方中央贴堆场景下先测现有“孤立块优先 + `-0.26 m / 86°` 同向分离”；若仍存在紧贴难破情况，先在 `Cartest` 中免编译无线跑稳 **闭框边角扫堆（`C_SWEEP`）** 与 **`20 mm` 左钩倒退右转单抽（`D_HOOK`）**，导出标定常量合入 [rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h) 与任务状态机。
- **验收门槛**：底盘里程/转向与提速参数在真地垫上稳定不漂移；20 块官方密集堆下首单单绿及后续多趟能稳定抠出合法目标，无反复吞双块死循环。

### Step 4（冲分压测）：高分目标扩展与 3 分钟赛场对抗压测

- **目标**：解锁高分目标与多块混运吞吐，具备正式赛场双车对抗、抗光照变化与满 3 分钟无人干预完赛能力。
- **关键任务**：
  - [ ] **高分品类实车验证**：验证 `first_green_unlocked` 解锁后的目标优先级（橘 15 分 > 黑 10 分 > 绿 5 分）、橘色伤员单运直达本方**伤员半区**、混装拦截（`Validate_Corral()` + `BACK_OUT_SEPARATE`）与浅蓝危险块零误抓零入区；
  - [ ] **多块混运与按需微调**：逐步通过触屏将 `max_materials_per_trip` 从 `LOAD:1` 放开至 `LOAD:2..3`，验证绿/黑混运推坡不漏块；按实车投递落点决定是否补齐 `_zone_half_bounds()` **远离 `20 mm` 黑线 `6%`（`15~18 mm`）偏置** 或首单推距微调（`0.42~0.43 m`）；
  - [ ] **YOLO 现场增广微调**：补充赛场实景正负样本（复杂顶光/背光、紧贴遮挡、安全区边缘、蓝区垫面反光负样本）迭代模型；
  - [ ] **3 分钟模拟赛与安全边界收敛**：按 [calibration-and-bringup.md](calibration-and-bringup.md) 演练“赛前 3 分钟调试 + 裁判发令后一键启动 3 分钟无人干预完赛”与 1v1 双车对抗；按实车表现决定是否恢复 `Proven_Rear_Clear_M` 后向安全走廊门控或连续脱困上限锁停。
- **验收门槛**：全品类 20 块集群 + 对抗干扰下，连续多轮 3 分钟模拟赛零浅蓝入区、零混装/错半区扣分、零硬件复位、电量与双串口链路保护正常。

---

## 4. 明确暂缓 / 仅作备选的事项

- **暂缓拆分 [tsk_config_and_callback.cpp](../User_File/4_Task/tsk_config_and_callback.cpp)**（约 1675 行）：与 [tests/firmware/run_rtos_drive.py](../tests/firmware/run_rtos_drive.py) 源码切片仿真强耦合、平时改动少，投入产出比偏低，暂不拆分。
- **`C_SWEEP / D_HOOK` 强耦合分离动作默认按需触发**：仅当 Step 2/3 实车 20 块密集堆无法稳定单抓时再启用，不为了上动作而引入额外滑移风险。
- **前向硬件 ToF（如 VL53L1X / VL53L5CX）仅作远期备选**：优先验证 Step 2.5 纯软件三层避让；仅在寻块阶段近距正面防撞仍明显不足且赛前时间充裕时再评估加装。

---

## 5. 同步规则

- 完成任一步骤、发现新实车问题、变更架构/状态机/参数或调整推进顺序时，先向负责人说明变更点并确认，再同步刷新本文档全文（同时清理过时或冲突旧表述）与 [rescue-architecture.md](rescue-architecture.md)。
- 每次修改代码（固件、视觉、脚本或测试）后，按 [changelog.md](changelog.md) 顶部格式追加变更记录。
