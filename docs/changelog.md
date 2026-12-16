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
