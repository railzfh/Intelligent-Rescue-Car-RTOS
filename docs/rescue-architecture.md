# 智能救援小车系统设计文档（唯一事实源）

本文档记录 **智能+工程创新赛道 — 智能救援赛项** 整车的**现行有效设计与已实现模块全貌**（赛场几何、竞赛约束、硬件与标定、固件四层架构、MaixCAM 视觉架构、比赛状态机、安全联锁与关键参数）。

- **当前进度、已知问题与未来计划**：见 [roadmap.md](roadmap.md)（每次开始任务与本文档一同必读）。
- **历史改动流水**：见 [changelog.md](changelog.md)（开始任务无需通读，每次修改代码后追加记录）。
- **专题参考**：[protocol-v1.md](protocol-v1.md)（二进制协议）、[calibration-and-bringup.md](calibration-and-bringup.md)（接线与上车标定）、[testing-and-verification.md](testing-and-verification.md)（构建与宿主测试）、[../maixcam/README.md](../maixcam/README.md)（视觉与部署）。

---

## 1. 赛场几何与竞赛约束

### 1.1 官方场地布局（`3000 × 3000 mm`）

依据官方《智能+工程创新赛道竞赛命题与运行》图 6–8：

- **双安全区位于南北两边正中**：
  - **北边中点**：红色安全区；**南边中点**：蓝色安全区。
  - 单个安全区内尺寸 `600 × 300 mm`、含四周紫色三角斜坡围栏外尺寸 `660 × 360 mm`，中间 `20 mm` 黑色分隔条划分两半。
  - 从场地中央正对各自安全区看，**红区与蓝区均为左半物资区、右半伤员区**（对应 `maixcam/config.json` 中 `material_half_on_left_red = true`、`material_half_on_left_blue = true`）。
- **4 个出发区位于场地四角**（`300 × 300 mm` 洋红色）：
  - `Z1`（左上、靠红区）、`Z2`（右上、靠红区）、`Z3`（左下、靠蓝区）、`Z4`（右下、靠蓝区）。
  - 每个出发区面向场内的两条正交边各有 3 根减速带（单根 `300 × 60 × 10 mm`，间距 `50 mm`）。
  - 若沿上/下墙出区会直接开向安全区侧边走廊；沿左右墙朝场地纵深出区（`Z1/Z2` 朝南、`Z3/Z4` 朝北）更利于切入场中物块堆。
- **物块初始堆叠**：20 个物块紧挨着摆放在场地正中心——内圈 8 个绿色普通物资（5 分），外圈紧贴 4 个黑色核心物资（10 分）、4 个浅蓝危险目标（严禁入区/出界）与 4 个橘色伤员（15 分）。

### 1.2 竞赛红线与现行代码执行边界

| 红线条款 | 现行代码执行状态 |
| --- | --- |
| 首单必须单独运 **1 个绿色普通物资** 进入本方物资半区 | `first_green_unlocked == false` 时远视仅选绿块；`Validate_Corral()` 严格要求 `green=1, black=0, orange=0, cyan=0`（不校验 `corral_unknown_cnt` / `VIS_FLAG_CORRAL_SAFE`） |
| 后续单趟最多 **3 个** 物资（绿/黑），橘色伤员必须**单独 1 个** | `Validate_Corral()` 硬拦截 `orange > 0` 且总数 `> 1`、或物资总数超过 `max_materials_per_trip`（默认 `1`，上限 `3`） |
| 危险目标（浅蓝）严禁进入安全区或出界 | 远视不选浅蓝块并惩罚紧邻浅蓝的候选块；近视 `INSPECT_CORRAL` 与冲坡前 `DROP_OPEN_AND_PUSH`（Sub 0 闭杆低头复核）中，`Validate_Corral()` 检出 `corral_cyan_cnt > 0` 立即开杆入 `BACK_OUT_SEPARATE`；冲坡前同时要求 `VIS_FLAG_DROP_PATH_CLEAR` 连续 3 帧为真（框前 `near_drop_roi` 无浅蓝块；在闭杆且处于冲坡前复核、`drop_pushing=false` 时，若框前围框外且不在安全区/紫坡内存在与当前货物冲突的普通块——首单未解锁拦 `green/black/orange`、解锁后运物资拦 `orange`、运伤员拦 `green/black`——亦将其置 `0`），若框前持续受阻则严禁冲坡并带货后退绕角重寻（`VIS_FLAG_CORRAL_SAFE` / `VIS_FLAG_SWEEP_CLEAR` / `corral_unknown_cnt` 当前在 `Validate_Corral()` 中未做硬拦截） |
| 严禁抓取或托载目标 | 松散围框贴地推行；前推板无底托，前杆仅开合挡护、不夹紧 |
| 严禁进入对方安全区 / 对手碰撞避让 | **当前仅局部生效**：`opponent_alert`（`VIS_FLAG_OPPONENT_NEAR` 或 `VIS_FLAG_OPPONENT_ZONE_NEAR`）会清空 `Proven_Rear_Clear_M` 统计、中止 `ESCAPE_RECOVERY` Sub 0 主动倒车，并在倒车停稳阶段选择 `EMERGENCY_STOP`（`BACK_OUT_SEPARATE` / `DROP_BACKOUT_VERIFY` 主动倒车与**前向行驶状态**暂未开启对手触发中止/脱困，待路线图 Step 2.5 外观无关三层避让与 Step 4 双车对抗联调补齐） |
| 每轮运行 **3 分钟**、堵转脱困 | 计时满 `180 s` 自动进入 `MISSION_MATCH_FINISHED` 停机；仅场中寻物/寻区/逼近阶段（`SEARCH_TARGET` / `APPROACH_TARGET` / `FIND_HOME` / `APPROACH_HOME`）的真实堵转（高扭矩低轮速 `>= 1200 ms`）进入 `ESCAPE_RECOVERY`（发车越减速带与推坡卸货已移出脱困触发）。**当前未启用连续脱困上限锁停**（`Start_Escape()` 仅统计 `Consecutive_Escapes`，视觉打滑与 10 s 无进展锁停亦已关闭，对应死配置字段已清理） |
| 裁判发令后仅按一次键启动，之后禁止触碰车体或屏幕 | 赛前在 MaixCAM 触屏选红/蓝方、`Z1~Z4` 与 `LOAD:1..3`，DM-MC02 用 WS2812 回显；按一次 `PA15` 启动并锁定配置（运行中再按 `PA15` 安全停车完赛） |

---

## 2. 硬件方案、引脚映射与实测标定参数

### 2.1 机械与执行机构

- **履带底盘**：双 `M2006 + C610`，右轮 `FDCAN1 / ID 0x201`（前进方向 `-1`），左轮 `FDCAN2 / ID 0x202`（前进方向 `+1`）。
  - 实测标定参数（[tsk_config_and_callback.cpp](../User_File/4_Task/tsk_config_and_callback.cpp#L51-L97)）：轮径 `58.0 mm`、里程系数 `0.90`、等效轮距 `0.22 m`、输出轴最高转速 `110 rpm`（约 `0.301 m/s`，第一档提速，轮速加减速斜坡 `220 rpm/s` / 约 `0.60 m/s²`）、扭矩上限 `1.2 Nm`（约 `6.7 A`）、左右轮 LADRC `b0 = 40.0`；自动 `CHASSIS_MODE_VELOCITY` 使用 BMI088 角速度 PI 闭环（含最大轮速与斜坡加速期双抗饱和、允许反向负向微调至 `-45%` 期望角速防起步猛冲、零指令与换向清零，手动遥控保持轻阻尼）；`CHASSIS_MODE_DISTANCE` 定距直行航向纠偏限幅 `1.8 rad/s`（约 `±427 mrad/s`）以抵抗斜坡单侧滑移偏航。
- **姿态传感器**：板载 `BMI088`（`SPI2`），1 kHz 采样 + EKF 解算，Z 轴航向俯视左转为正（`Drive_Yaw_Sign = +1`）。
- **双 50 Hz 三线 PWM 舵机**（运行时重设 `ARR = 20000-1` 并启用 `OCxPE` 预装，软限位 `[900, 2100] µs`）：
  - **前杆开合舵机（`PE9 / TIM1_CH1`）**：远视态抬起开框 `Gate_Open_Us = 2100 µs`，低头态抬起限高 `Gate_Open_Near_Us = 1928 µs`（实测不撞低头相机），水平闭框 `Gate_Closed_Us = 1513 µs`（CH7 `1017` 实测），缓动限速 `2000 µs/s`，开环到位延时 `120 ms`。
  - **MaixCAM 单轴俯仰舵机（`PA0 / TIM2_CH1`）**：仅俯仰无偏航（偏航靠履带原地转向），平视 `Pitch_Far_Us = 1310 µs`、俯视 `Pitch_Near_Us = 1000 µs`（串口滑块实测标定）、防撞分界中位 `Pitch_Mid_Us = 1150 µs`、动态追踪区间 `[1000, 1310] µs`（封顶在平视标定位 `1310 µs` 保持单应精度并省去多余行程，按真实帧间隔 `dt` 以 `1050 µs/s` 追踪匹配 `0.22 m/s` 进近并免疫降帧拖慢；追踪降至 `< 1150 µs` 时自动触发下方分态联锁，先等前杆由 `2100 µs` 降至 `1928 µs` 到位稳住期间维持 `1145 µs`，到位后再续压至 `1000 µs`），缓动限速 `1800 µs/s`，开环到位延时 `150 ms`。
  - **分态防撞联锁（`Gate_Above_Near_Safe`）**：前杆处于 `> 1928 µs` 高位区（含从 `2100 µs` 回落尚未到位稳住期间）时，俯仰限位在 `[1150, 1550] µs`；前杆回落至 `<= 1928 µs` 且到位稳住后，允许俯仰低至 `1000 µs` 并在 `[1513, 1928] µs` 间自由开合；低头态请求切回远视全抬时，前杆先限位在 `1928 µs`，待俯仰抬至 `>= 1150 µs` 后再续抬至 `2100 µs`。

### 2.2 DM-MC02 关键引脚与供电联锁

| 功能 | 引脚 / 外设 | 关键参数与安全联锁 |
| --- | --- | --- |
| 右 / 左履带电机 | `FDCAN1 (0x201)` / `FDCAN2 (0x202)` | 右 `-1`、左 `+1`；CAN 反馈超时 `100 ms`；支持 Bus-Off 实时/ISR 锁存检测 |
| 板载 IMU | `SPI2` (`BMI088`) | `1 kHz` 采样 + 静止零偏校准 + EKF；姿态超时 `30 ms`，初始化失败每 `3 s` 自动重试 |
| 前杆舵机 / 俯仰舵机 | `PE9 (TIM1_CH1)` / `PA0 (TIM2_CH1)` | `50 Hz`，`1 tick = 1 µs`，`PE13` / `PA2` 保留未用；电池故障联动永久锁停 |
| MaixCAM 双串口通信 | `PA11/PA12 (USB_OTG_HS CDC)` 与 `PA9/PA10 (USART1)` | 独立 `256 B` 无锁环缓冲与解析器；活跃链路静默 `200 ms` 允许自动热切；双路广播 `20 Hz` 遥测 |
| SBUS 遥控接收机 | `PD2 (UART5_RX)` | `100000 bps / 8E2`（HAL `9B` 偶校验）DMA 接收，超时 `50 ms`；仅 `PRE_MATCH + BENCH 1M` 允许手动接管 |
| 调试串口（按需临时使用） | `PE2 (USART10_RX)` / `PE3 (USART10_TX)` | 通过 DAPLink 虚拟串口连接 PC，`115200 8N1` + `DMA2_Stream1/Stream2` 已初始化且默认空闲；仅在排障联调时按需临时添加非阻塞调试输出，排障完成后及时清理，不长期留在正式固件中 |
| 一键启动 / 灯 / 蜂鸣器 | `PA15` / `PA7 (WS2812 SPI6)` / `PB15 (TIM12_CH2)` | 低有效 `25 ms` 消抖；WS2812 回显电量/队色/脱困/故障；就绪短鸣 `100 ms`，拒发车长鸣 `220 ms` |
| 6S 电池与电轨联锁 | `PC4 (ADC1)`、`PC14/PC13 (DC24)`、`PC15 (DC5)` | 有效 6S 上电前不误锁；运行中连续 10 帧 `< 19.8 V` 或 ADC 超时 `>= 100 ms` 锁死停机并断 `DC24/DC5`/PWM；MaixCAM 由独立 BEC 供电，共地不共正 |

---

## 3. 软件总体架构与已实现模块清单

### 3.1 下位机固件四层结构（DM-MC02 / STM32H723 + FreeRTOS）

| 层级 | 关键已实现文件 | 核心职责 |
| --- | --- | --- |
| **1_Middleware** | `Driver/{ADC,CAN,SPI,UART,USB,WDG}`、`System/Timestamp`、`Algorithm/*` | HAL 外设封装（含 `USART1/UART5` DMA 错误非阻塞 DeInit/Init 恢复与 `FDCAN` Bus-Off 检测）、微秒时间戳、基础数学/滤波库 |
| **1_Middleware / Protocol** | [rescue_protocol.h/.cpp](../User_File/1_Middleware/Protocol/rescue_protocol.h) | 小端二进制协议（`ver=0x02`）编解码、`CRC16-CCITT` 与流式重同步解析器 `Class_Rescue_Protocol_Parser` |
| **2_Device** | `Battery/dvc_battery.h`、`IMU/BMI088/{dvc,alg}_bmi088.c`、`Motor/Motor_DJI/dvc_motor_dji.*`、`Servo/dvc_servo.*`、`Remote/dvc_sbus*`、`BSP/{Buzzer,Power,WS2812}` | 6S 电压监测（冷启动不误锁 + 10 帧欠压消抖）、BMI088+EKF、C610+M2006、50 Hz 缓动舵机 `Class_Servo_Controller` / `Class_PWM_Servo`、25 字节 SBUS 解码与 UART5 绑定、板载声光电源驱动（`PA15` 按键由 `tsk_config_and_callback.cpp` 直接轮询 GPIO） |
| **3_Robot / Drive** | [straight_drive.h/.cpp](../User_File/3_Robot/Drive/straight_drive.h)、[chassis_drive.h/.cpp](../User_File/3_Robot/Drive/chassis_drive.h) | 单轮 `Class_Wheel_LADRC` 速度环；台架 1 m 定距直行 `Class_Straight_Drive`；差速运动学与 `VELOCITY / DISTANCE / TURN / STOPPING` 四模式控制器 `Class_Chassis_Drive`（含机械堵转检测：输出扭矩 `>= 78%` 上限且轮速 `< 0.35 rad/s` 持续 `>= 1200 ms`，手动模式独立爬升率 `120 rpm/s`） |
| **3_Robot / Mission** | [rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h) 与 5 个实现文件（`rescue_mission.cpp` 主调度/赛前/发车、`rescue_mission_state.cpp` 协议/红线/公共工具、`rescue_mission_target.cpp` 寻块/吞块/分离、`rescue_mission_drop.cpp` 寻区/推坡/复推、`rescue_mission_escape.cpp` 脱困/弧线绕行）、[remote_drive.h/.cpp](../User_File/3_Robot/Mission/remote_drive.h) | 自主救援任务状态机 `Class_Rescue_Mission`（含红线校验、安全联锁、脱困与超时管理）；SBUS 手动驾驶仲裁器 `Class_Remote_Drive`（`Mission / Disarmed / Awaiting_Neutral / Manual` 四态，线速上限 `0.15 m/s`、角速上限 `0.60 rad/s`） |
| **4_Task** | [tsk_config_and_callback.cpp](../User_File/4_Task/tsk_config_and_callback.cpp) | FreeRTOS 三任务编排、双串口无锁环缓冲与热切、舵机与底盘硬件联锁、SBUS 遥控与自动任务仲裁、遥测发布 |

### 3.2 FreeRTOS 任务分配（严格控制在 `12 KiB` Heap 内）

| 任务 | 优先级 / 周期 | 职责 |
| --- | --- | --- |
| `controlTask` | `High` / `1 ms` | 供电联锁与 ADC 超时检测、双串口 RX 健康/纪元/溢出监控与帧解析、`SBUS_Get_Input()` 与 `Class_Remote_Drive` 手动接管仲裁、按键消抖、`Class_Rescue_Mission::Update()`、底盘 LADRC/差速控制、双舵机 1 ms 缓动插补（自动俯仰追踪 / 离散档位 / 遥控 CH5/CH6）、双路 CAN 发送、遥测快照发布、喂 IWDG |
| `imuTask` | `AboveNormal` / `1 ms` | `BMI088` 静止校准、SPI2 采样、EKF 姿态与相对航向发布 |
| `statusTask` | `Normal` / `10 ms` | 初始化 USB CDC、10 ms 刷新 WS2812、`USART1` 与 `UART5 (SBUS)` RX DMA 非阻塞故障恢复、`20 Hz`（每 `50 ms`）双通道同步发送 `MSG_TELEMETRY` |

### 3.3 上位机视觉与交互结构（MaixCAM / MaixPy v4）

数据流：`Camera → HybridVisionExtractor (纯 YOLO11 NPU) → RescueVisionProcessor → DualSerialTransport → DM-MC02`，同时反向消费 `20 Hz` 遥测驱动相机排空与触屏 HUD。

| 文件 | 核心职责 |
| --- | --- |
| [maixcam/main.py](../maixcam/main.py) | 主循环：读取遥测并按视角/舵机到位与 `SETTLE_GEN` 主动排空相机帧缓冲；MaixCAM-Pro 收到低头状态 `TEL_FLAG_CAMERA_NEAR` 时自动点亮板载补光灯（`B3/GPIOB3`，离开低头/遥测超时 `1.5 s`/退出时自动熄灭，赛前支持手动覆盖、发车自动复位 `AUTO`）；执行纯 YOLO 推理与规则决策后**优先立即发送 `20 Hz` 视觉帧**给 STM32，再做触屏轮询、`5 Hz` 心跳/`4 Hz` 赛前配置与调试事件抓图/JPEG 推流（消除调试编码引入的控制滞后）；匹配锁定时 `10 Hz`、赛前 `20 Hz` 渲染触屏 HUD |
| [maixcam/debug_server.py](../maixcam/debug_server.py) & [tools/maixcam_gui.py](../tools/maixcam_gui.py) | 按需编码的轻量 HTTP 调试/控制接口（默认 HTTP `:8765` + UDP `8766` 局域网自动发现 + 触屏左下角实时显示本机动态 `IP:8765`，兼容直连与 SSH `:22` 转发，发车 `LOCKED` 后自动拒绝写入；内置 1000 条 20 Hz 无丢帧步骤时间线缓存 `step_history`（附视觉诱因与底盘诊断字段）、400 条 20 Hz 连续轨迹环形缓存 `telemetry_samples`（支持 `/api/status?since_seq=&since_tel_seq=` 批量增量拉取，零额外 HTTP 频率）、24 槽纯内存异常事件原始无叠框 JPEG 抓拍缓存 `/api/event_snapshots`（`1.5 s` 冷却防刷屏、零闪存写入）、`timing`（`infer_ms`/`loop_ms`/`tel_age_ms`）与 `ground_plan` 规划投影并支持在线微调地面规划参数）及 PC 端 PyQt6 图形化控制台（无参启动、自动发现或界面手动输 IP、实时当前执行函数/子步骤仪表盘与独立零 JPEG 轻量「遥测跟踪」、`步骤时间线` 分页与完整 CSV 导出、配合 [tools/match_recorder.py](../tools/match_recorder.py) 实现 `PA15` 正式比赛全自动录屏及结构化黑匣子落盘至 `build/maixcam_videos/`：同名 `.mp4` + 帧级 `.jsonl` 含首行 `/api/config` 快照 + 20 Hz `_telemetry20hz.csv` + 自动导出 `_timeline.csv` + 无叠框 `_events/*.jpg`，级联保留最近 10 场完整档案、单帧/连拍抓图、叠框与地面规划曲线叠加、离线快照保存/回看、赛前配置/台架执行器/补光灯/含 `zone_inside_sat_th` 在线微调） |
| [maixcam/config.py](../maixcam/config.py) & [config.json](../maixcam/config.json) | 纯 YOLO 配置数据类与校验（含 `target_capture_bottom_y` / `home_drop_bottom_y` 帧高范围校验、`zone_inside_sat_th` 判内阈值，以及 9 点远视地面单应标定矩阵 `ground_h_front_px_to_cm` / `ground_h_front_cm_to_px` 与避障膨胀/前置/前瞻参数；已移除旧版 LAB/光流字段并在加载旧 JSON 时自动忽略） |
| [maixcam/yolo.py](../maixcam/yolo.py) | `MaixYoloAdapter` 与 `HybridVisionExtractor`：纯 YOLO11 7 类 `v4` 推理（`model_13000.mud`，`cyan` 覆盖天蓝/靛蓝两种块、`blackbar` 20 mm 中线分隔条；`yolo_dual_buff=true` 双缓冲帧对齐，缺模型直接报错不再静默回退 LAB）、跨类冲突 fail-closed 裁决（`blackbar` 不参与物块冲突/不入 `unknown`）、围框归属 `_box_in_corral()` 面积占比防擦边过滤（普通块中心在框内或同横向重叠 `>= 25%` / 侧外重叠 `>= 40%` 才判入框，浅蓝/未知保留中心对齐或 `>= 5%` fail-closed）、安全区 `divider_x` 直接由 `attach_zone_blackbar_dividers()` 匹配 YOLO `blackbar`（中心在内且包含率 `>= 0.7`、裁剪 `[8%, 92%]`；未检出时由 `vision.py` `resolve_zone_divider_x()` 优先按单侧贴边裁切归属剩余半区——左贴边按右半区 `divider_x = home.x`、右贴边按左半区 `divider_x = home.x2`，仅未贴边或满屏近距时退回 `home.cx`，触屏与 PC GUI 叠画同步一致） |
| [maixcam/vision.py](../maixcam/vision.py) | 纯 Python 几何与规则引擎 `RescueVisionProcessor`（零 LAB/零 OpenCV，桌面可单测，不新增 `maixcam/` 文件保持 11 文件打包清单不变）：远视安全区已送达物块过滤 `_is_block_inside_safe_zone()`（同帧白地自适应 RGB 窄列核验，阈值 `zone_inside_sat_th = 0.25`，设 `0.0` 或无原图退回纯 YOLO 2D 内缩）、**远视 9 点地面单应局部路径规划**（`_plan_home_ground_approach()`：仅在 `PRE_MATCH / BENCH / FIND_HOME / APPROACH_HOME` 状态执行，辅以直达快路径、AABB+硬穿透早退与惰性 GUI 叠画投影避免推理主循环卡顿；将安全区目标半区底边与场中障碍投影至前杆地平面，自动消除 `-2.99°` 相机安装偏航；结合发车 `Z1~Z4` 航向锁存与 `1.80 rad` 防反摆计算 `40 cm` 垂直入坡前置点（近距 `52 → 30 cm` 平滑收敛，且通过 `_direct_so_steer` 二分钳位确保前置点不会把直行 Pure Pursuit 转向角甩出 STM32 `320 mrad` 边走边转锥角——近距 `<= 0.26 rad` / 远距 `<= 0.28 rad`，根治坡前 `v=0` 原地越转越横正反馈，并移除 `0.35 * e_lat` 过度转向硬拉防止小偏差把正车拐歪）；取消隐藏 `stanley_rad` 叠加，严格按 `28 cm` 可见 Pure Pursuit 前瞻输出转向角（直行无障 `direct` 模式在离坡 `< 55 cm` 时将转向参考臂 `l_steer` 由 `ground_l_front_cm = 19 cm` 线性收至 `0` 以保持最后半米路上纠偏力度），保证画面亮绿路线与底盘转向 100% 一致；浅蓝 `22 cm`/对手 `32 cm` 严格硬避障 + 普通块 `13.5 cm` 连续高权软绕行 + 真切线肩/20 cm 方向滞回/转向连续性惩罚/IMU+里程计出镜障碍短时记忆与温和滚动保视野护栏，通过 `home_err_x_mrad`、`VIS_FLAG_HOME_PLANNED` 与 `VIS_FLAG_HOME_RAW_RIGHT` 输出）、首单/单块模式优先孤立目标（滤除 `< 0.45` 低置信度浅蓝噪点 + `20 cm` 地面物理避浅蓝 + `60 px` 半径/`-50 px` 加分、跨扎堆边界滞回防摇头，及 `APPROACH_TARGET` 近距锁定保护——已锁定安全目标 `y2 >= 140` 时推迟更远跨类目标 `25 px` 以上防止临门切目标把物块顶进降杆死角）与高分优先级选目标、左右半区对齐（`_target_half_bounds()` 对称向安全区中心 `divider_x` 内偏至外缘起 `62%` 处，提升冲坡时安全区画面占比至约 `4/5` 并给外侧履带与 `20 mm` 中线各留约 `90 mm` 余量，不收紧坡前门限）、卸货退回后 `FAR` 态地面单应坐标坡脚残留检测（`0 <= dx <= 85 cm && |dy| <= 45 cm`，免疫斜视拉低 `home.y2` 漏检，`VIS_FLAG_DROP_CONFIRMED`）、近视蓝区垫子 `cyan` 巨型误检过滤（`_is_near_blue_mat_cyan_fp()`，覆盖重叠蓝区、贴顶高于围框及贴顶深铺全高 `h >= 140` 蓝垫，真实浅蓝块仍 fail-closed）、近视围框/扫掠区计数与冲坡前框前清空/阻挡方位判定（`VIS_FLAG_DROP_PATH_CLEAR` + `target_err_x_mrad`） |
| [maixcam/protocol.py](../maixcam/protocol.py) & [serial_link.py](../maixcam/serial_link.py) | 二进制协议（`ver=0x02`）编解码（与 C++ 交叉单测）；`DualSerialTransport` 自动检测 `/dev/ttyACM*` 与 `/dev/ttyS1` 热切和断线重连 |
| [maixcam/ui.py](../maixcam/ui.py) | 5 行触屏 UI（`RED/BLUE`、`Z1~Z4`、`MATCH/BENCH 1M`、`LOAD:1..3`、`GATE/PITCH`）与发车后自动锁定、画面叠画检测框与 ROI |
| [maixcam/deploy.sh](../maixcam/deploy.sh) & [capture_standalone.py](../maixcam/capture_standalone.py) | SSH 一键部署注册桌面 App 脚本（支持 `--autostart`）；单文件零依赖远/近视数据集采集工具 |

---

## 4. 现行比赛状态机、安全联锁与关键设计取舍

### 4.1 实际状态流转（对应 `rescue_mission*.cpp`）

```text
PRE_MATCH (触屏选队色/出发区/模式；BENCH 1M 支持 SBUS 手动驾驶与舵机端点标定)
   │  [PA15 一键启动 + 硬件就绪 + 队色已选 + 赛前到位远视帧确认]
   ▼
LAUNCH_CROSS_BUMPS (开杆 2100 us / 平视 1310 us，定距直行 0.75 m / 0.28 m/s 越过 3 根 10 mm 减速带；不触发堵转脱困，遇短时视觉闪断或偏航中止按剩余距离自动续跑至多 2 次)
   ▼
SEARCH_TARGET (开杆/平视原地扫描：发车首次按出发区朝场中旋转 Z1/Z4→+ω、Z2/Z3→-ω；分离转向/开杆脱困/左扫结束后延续同向搜索 Search_Scan_Dir 防回扫旧死角；远视自动屏蔽安全区及紫坡内已送达物块，单块模式优先孤立目标，密集堆内优先右边缘无邻块目标为右活动杆留净空)
   │  [发现合法目标；首单未解锁或目标拥挤/临青时置 VIS_FLAG_TARGET_HOOK_NEEDED=1 并瞄向左钩口；解锁后孤立块置 0 走中心快抓]
   ▼
APPROACH_TARGET (水平连续比例居中 ±4° 死区 + ±10° 边调边进，最高 0.22 m/s；同时按真实帧间隔 dt 以 1050 us/s 动态俯仰追踪 1000..1310 us，<1150 us 先等前杆由 2100 降至 1928 us 稳住再压至 1000 us；左钩模式下 `1310 µs` 走 `+6.0 cm` 单应投影、低头至 `1000 µs` 平滑过渡到实测 `cx = 83 px` 并在进入低头区后锁存防邻块出画抖动)
   │  [门杆稳住、俯仰追至 <=1015 us 且 |err|<=10°：孤立块 y2 >= 211 px，左钩模式 y2 >= 125 px]
   ▼
INSPECT_CORRAL
   ├─ Sub 0: 保持低头 (1000 us) 与低头开杆位 (1928 us) 补走 0.08 m (0.14 m/s) 进框/进左钩槽
   ├─ Sub 2..4（仅左钩模式 D_HOOK 激活时执行）:
   │    ├─ Sub 2 (HOOK_SEAT): 开杆低头顺时针轻偏 -0.21 rad (~12°) 将目标压实进左侧固定壁与 20 mm 内钩后方
   │    ├─ Sub 3 (HOOK_PULL): 开杆低头慢速后退右转 (v=-0.14 m/s, ω=-0.55 rad/s，400..1500 ms)，监测围框合法且右杆扫区净空 (VIS_FLAG_SWEEP_CLEAR) 连续 2 帧即拉离成功（见浅蓝或超时即拒收）
   │    └─ Sub 4 (HOOK_STOP): 先经倒车停稳联锁彻底刹停，再进入 Sub 1 闭杆复核
   └─ Sub 1: 停稳放平前杆 (1513 us) + 俯视 (1000 us) 连续 3 帧核验 Validate_Corral()（浅蓝单帧急退，非浅蓝超量/混装经连续 3 帧确认再退；确认合法时清零连续拒收计数）
        ├─ 含浅蓝/单次拒收 ──► BACK_OUT_SEPARATE Sub 0..3 (LEFT_BACKOUT: 抬杆停稳 → 前 0.15 m 右后弯退 v=-0.20, ω=+0.40 CCW 甩离 20 mm 左钩 + 后 0.11 m 直线退清盲区 + 同向偏转 1.50 rad/86° → SEARCH_TARGET 延续同向搜索)
        ├─ 非浅蓝连续拒收 >= 2 次且过 7 s 冷却 ──► BACK_OUT_SEPARATE Sub 4..7 (开杆偏右左扫 C_SWEEP: 全程保持开杆 2100 us/抬头 1310 us，不落右活动杆 → Sub 4 退 0.16 m / 右偏 -33° / 前进 0.18 m 走到物块右侧，若刚由 D_HOOK Sub 3 已拉退 >=0.10 m 则直跳前进 0.18 m → Sub 5 车头向左 +1.15 rad/s CCW 旋转 ~80° 用结实光滑的左侧固定杆外侧面拨散外缘物块 → Sub 6 右后退位 v=-0.16, ω=-0.35 退 0.18 m → Sub 7 停稳回 SEARCH_TARGET 沿左向搜索；框内含浅蓝绝不扫堆)
        ▼ 合法锁货（主流程跳过旧版 CLOSE_GATE_VERIFY）
FIND_HOME (保持闭杆，抬头平视 1310 us 原地搜索本方安全区；丢区后严格按 `Last_Home_Raw_Dir` 原始出画侧回扫，新入寻区优先按 `Home_Entry_Heading_Rad` 最短角扫向安全区)
   │  [VIS_FLAG_HOME_VALID]
   ▼
APPROACH_HOME (平视视觉伺服：优先跟踪 MaixCAM 9 点地面单应局部路径规划输出的 `home_err_x_mrad`（`VIS_FLAG_HOME_PLANNED=1`，下位机归零并复位旧跑道滤波、放宽绕障滚动前进锥角至 `0.32 rad / 18.3°` 实现边走边绕）；若未置位则无缝退回 BMI088 跑道对正；home_bottom_y>=198 px 且 |err|<=10.3° 时先过角速度刹稳门禁（`|yaw_rate| > 0.35 rad/s` 先软停防惯性甩过；原 `32°` 斜角倒退重进默认 `home_drop_max_realign_attempts = 0` 禁用），通过后默认直接进入闭杆低头推坡)
   ▼
DROP_OPEN_AND_PUSH
   ├─ Sub 0（默认 `drop_precheck_enabled = false` 跳过；仅按配置显式开启时执行）: 闭杆低头复核框内货型与 `VIS_FLAG_DROP_PATH_CLEAR`，受阻时可切入 `Start_Drop_Detour()` 闭杆弧线绕角（`ESCAPE_RECOVERY` 退 `0.30 m` → 转 `±65°` → Sub 4 平滑圆弧 `v=0.20 m/s, ω=∓0.71 rad/s` 绕近 `0.36 m`）
   └─ Sub 2（默认直入）: 保持闭杆 (1513 us) 同时**低头近视 (1000 us)**（补光灯自动亮起，便于全程观测围框与物块爬坡，与闭杆零干涉），直线冲坡推 0.40 m (0.23 m/s) 越过 20 mm 紫坡（不触发堵转脱困，到位或顶停后进入卸货抬杆倒车）
   ▼
DROP_BACKOUT_VERIFY
   ├─ Sub 0..1: 停稳后同时命令抬杆开框 (2100 us) 与抬头平视 (1310 us)，硬件防撞联锁自动先抬过 1150 us 再全开前杆；待 `gate_settled` 后执行两段式 0.35 m 脱钩倒车：前 `0.15 m` 右后弯倒车（`v=-0.20 m/s, ω=+0.40 rad/s` CCW，车尾向右后退、车头左摆约 `15°`，将左侧固定杆双叉卡钩向左拔离物块），后 `0.20 m` 直线倒车（当前 `Available_Reverse_M()` 旁路走廊裁切，直接按请求距离执行）
   ├─ Sub 2:    停稳后保持平视 FAR 连续 3 帧做正前方坡脚残留检测（`VIS_FLAG_DROP_CONFIRMED`）
   │    ├─ 连续 3 帧无残留 ──► 计入交付计数、首单单绿解锁 `first_green_unlocked = true` ──► Sub 3 原地掉头 ~150° 离场 → SEARCH_TARGET
   │    └─ 连续 3 帧仍有本趟同色坡脚残留（或闪烁超时且见过残留）──► 不计送达、不解锁首单、不掉头，直接进 APPROACH_TARGET 重抓分级处理：
   │         ├─ 第 1、2 次（方式 B 复推）：重收框闭杆 → FIND_HOME → APPROACH_HOME → 重新冲坡推入并退回核验
   │         ├─ 第 3 次（带货换角复推）：重收框闭杆 → 闭杆直退 0.15 m → 朝安全区中心侧偏转 55° → 闭杆直进 0.13 m → 回正 FIND_HOME 重推
   │         └─ 第 3 次仍残留（清门放弃）：重收框闭杆 → 闭杆直退 0.30 m 拉离紫坡 → 背离安全区转 90° → 转交 BACK_OUT_SEPARATE 抬杆放下 + 退 0.26 m + 再转 60° 离场（若重抓遇浅蓝/超时则直接放弃移走并掉头 150° 离场）
   └─ Sub 3:    原地掉头 ~150° (drop_turn_away_rad) 离开安全区 → 返回 SEARCH_TARGET

场中寻物/寻区/逼近状态（SEARCH/APPROACH_TARGET、FIND/APPROACH_HOME）若底盘真实堵转 >=1200 ms：
   ──► ESCAPE_RECOVERY (受控停稳 → 边小幅左右摆头 ±0.45 rad/s 边主方向倒退 0.18 m → 停稳后交替转 45°；若由冲坡前闭杆受阻触发则走闭杆直线退 0.30 m → 选空侧转 ±65° → Sub 4 平滑圆弧绕近；当前未启用连续脱困次数锁停)
```

> 注：旧状态 `MISSION_CLOSE_GATE_VERIFY` 已退出主流程及闭杆脱困/视觉闪断恢复路径（闭杆脱困与视觉恢复均保持平视 `1310 µs` 直接返回 `MISSION_FIND_HOME`），目前仅保留枚举定义兼容协议。

### 4.2 已实现的关键安全联锁

1. **视觉新鲜度与重启重同步**：心跳（超时 `1500 ms`）仅维护链路存活，绝不刷新视觉新鲜度；视觉超时 `vision_timeout_ms = 800 ms` 立即停轮并禁止盲关杆，持续断流 `>= 10 s`（`vision_abort_ms`）锁停 `FAULT_STOP`；相机重启导致 `frame_seq` 倒退需按节奏递增 3 帧方重同步。
2. **`SETTLE_GEN` 排空握手与赛前 RX 栅栏**：2 位非零代号（`1..3`）配合 `maixcam/main.py` 真实 `cam.read()` 排空 `buff_num + 1`（`yolo_dual_buff=true` 时 `+2`）帧，防止视角/舵机切换前的缓存旧帧误授权发车或核验。
3. **倒车安全走廊统计（`Proven_Rear_Clear_M`，当前旁路裁切）**：`Update()` 仍实时累计视觉新鲜、无堵转、无对手告警且累计偏航 `< ~5.7°` 的直线前进距离（上限 `0.26 m`），但现行 `Available_Reverse_M()` 直接返回 `requested_abs_m` 且 `Is_Reverse_Clearance_Lost()` 恒返回 `false`，以便在无后视传感器时允许完成固定距离倒退（如卸货倒车 `0.35 m`、分离 `0.26 m`、脱困摆退 `0.18 m`）；后续若启用硬走廊门控需恢复两函数实现。
4. **倒车停稳硬件边界联锁（`Require_Standstill_Gate`）**：倒车中止或结束后，要求左右 FDCAN 零扭矩帧完成硬件发送（`TXBTO == 1`、`TXBRP == 0`、`TXBCF == 0`）且 `RX FIFO0` 为空后锁存边界，并等待左右电机各自回报新静止样本后才释放转向，超时 `1500 ms` 锁停。

### 4.3 关键设计取舍（Why）

1. **视觉超时放宽至 `800 ms`，关闭视觉打滑与 10 s 进度锁停**：实车 NPU 帧率波动和低纹理地面易引发旧版 `300 ms` / 视觉打滑误锁停；仅在场中寻物/寻区/逼近阶段保留真实电机堵转（`>= 1200 ms`）触发摆头倒退脱困，发车越减速带与推坡卸货由各自状态独立收尾。
2. **动态俯仰追踪 + 吞块补走 `8 cm` + `INSPECT_CORRAL` 直跳 `FIND_HOME`**：单轴相机逼近近处物块时在 `[1000, 1310] µs` 内按真实帧间隔 `dt` 以 `1050 µs/s` 平滑压低（不高于 `1310 µs` 保持单应标定有效；跨过 `1150 µs` 时同步等待分态防撞联锁将前杆由 `2100 µs` 降至 `1928 µs` 稳住后再压至 `1000 µs` 看清整个围框；若已低头锁存且近距居中目标滑出底边后连续 6 帧跳成远处目标 `y2 < 120`，非左钩模式立即停稳闭杆进入 `INSPECT` Sub 1 验框防连吞，左钩模式则保持开杆低头直接进 `D_HOOK` Sub 2 压实拉离并同步监测浅蓝零容忍，避免跳过左钩盲夹整堆），到底边后保持低头开杆位补走 `8 cm` 确保吞入，放平前杆（`1513 µs`）并低头 3 帧核验合法后直跳 `FIND_HOME`。
3. **冲坡前闭杆低头复核、闭杆冲坡与退回后 `FAR` 坡脚残留复推/清门**：在冲坡前（`DROP_OPEN_AND_PUSH` Sub 0）保持闭杆（`1513 µs`）并低头近视（`1000 µs`）连续 3 帧检查整个围框（`near_corral_roi`）货型合法无浅蓝且框前区域（`near_drop_roi` / `VIS_FLAG_DROP_PATH_CLEAR`）无浅蓝危险块及冲突普通块（其中框内浅蓝单帧即开杆分离，非浅蓝超量/混装经连续 3 帧防抖确认，若复核期间已确认框内合法且框前受阻则连续 3 帧或闪烁超时均保持闭杆走 `Start_Drop_Detour()`：直线倒退 `0.30 m` → 结合 `NEAR` 态 `target_err_x_mrad` 选背离障碍的空侧转 `±65°` → `ESCAPE_RECOVERY` Sub 4 平滑圆弧 `v=0.20 m/s, ω=∓0.71 rad/s` 绕近并在后半段锁定安全区后无缝切入 `APPROACH_HOME`，同时当趟暂停 `BMI088` 跑道拉正避免再次拐回障碍后方）；确认安全后保持闭杆冲过 `20 mm` 紫坡（同时抬头回平视 `1310 µs`）防止物块侧滑脱落；推到位停稳后再抬杆（`2100 µs`）并等待 `in.gate_settled` 才倒车 `-0.35 m` 退出。停稳后在平视 `FAR` 连续 3 帧做正前方坡脚残留检测（`VIS_FLAG_DROP_CONFIRMED`）：仅无残留时才计入送达、解锁首单并原地转身 `150°` 离场；若检测到坡脚外仍残留本趟同色块，则严禁计分/解锁且不掉头，按“2 次方式 B 直接重抓复推 → 第 3 次抓回后闭杆直退 `0.15 m` 朝安全区中心侧偏转 `55°` 前进 `0.13 m` 回正重推 → 第 3 次仍失败则抓回闭杆直退 `0.30 m` 转 `90°` 原地抬杆放下再退 `0.26 m` 转 `60°` 清门放弃”分级处理（重抓移走若遇浅蓝或超时直接放弃移走并掉头 `150°` 离场）。
4. **分态抬杆限高与防撞联锁**：实车通过 `USART10` 串口滑块标定确认平视 `1310 µs`、近视 `1000 µs` 与低头态安全抬杆上限 `1928 µs`；远视态继续满幅抬杆 `2100 µs` 保证开阔视野，低头态自动限高 `1928 µs` 避免碰撞，跨区切换由 `Gate_Above_Near_Safe` 自动按序避让。
5. **9 点地面单应局部路径规划、安全区 `66×36 cm` 真边反解与 `BMI088` 跑道协同（`MISSION_APPROACH_HOME` / `MISSION_FIND_HOME`）**：MaixCAM 端基于实测 9 点远视地面单应矩阵（`RMSE = 0.756 cm`，相机偏航 `-2.99°`，`l_front = 19.0 cm`）仅在 `PRE_MATCH / BENCH / FIND_HOME / APPROACH_HOME` 状态将安全区与场中障碍投影至前杆地平面（并采用 `direct` 快路径、AABB+硬穿透早退、按帧 `zone_inside_cache` + 自适应步长/早退消除 `_is_block_inside_safe_zone()` 3× 逐像素重复扫描，以及按需惰性叠画投影避免拖慢主循环），自动消除相机安装偏航；发车锁定且 `Z1~Z4` 有效时结合 `yaw_cdeg` 锁存 `home_entry_yaw`（含 `1.80 rad` 防反摆），先以纯 Python 2-DOF 阻尼高斯-牛顿求解器（`_solve_safe_zone_pose_2dof()`，利用已知 `66×36 cm` 外紫坡尺寸、IMU 坡法向 `theta_in`、YOLO 框及可选 `2×30 cm` `blackbar` 约束 + 上帧热启动）反解安全区真实中心与物理四边，直接取目标半区真实前紫坡缘内偏 `62%` 处作为规划落点 `(hx, hy)` 与真实前缘 `home_bottom_y`（根治斜视角近角拉低 `home.y2` 与 YOLO 底部白地留白导致的误测距/过早冲坡；无 IMU、`|theta_in| > 82°`、单侧 `< 55 px` 窄边切片或 IoU/残差异常时自动退回原框投影），并惰性输出 `zone_quad_px` / `zone_front_edge_px` / `zone_divider_px` 供 [tools/maixcam_gui.py](../tools/maixcam_gui.py) 叠画核验；随后沿真前缘法向生成 `40 cm` 垂直入坡前置点（近距 `52 → 30 cm` 平滑收敛，且通过 `_direct_so_steer` 二分钳位将直行转向角留在 STM32 `320 mrad` 边走边转锥角内防原地死转），对 `cyan`（`22 cm`、`+7 cm` 切线肩）与 `opponent`（`32 cm`）严格硬避障、对普通物块（`13.5 cm`、`+4.5 cm` 切线肩）连续高权软绕行（被浅蓝堵死时允许软穿过而不碰浅蓝），并结合 `20 cm` 方向滞回（需连续 3 帧 `direct` 才清零记忆侧）、候选转向连续性平滑、IMU+里程计出镜障碍短时记忆（画面内未复现 2 帧即清除）、`28 cm` 可见区防切圆自适应 Pure Pursuit 前瞻（取消隐藏 `stanley_rad` 叠加确保画面绿线与底盘转向 100% 一致，无障近距 `< 55 cm` 线性收回转向参考臂 `l_steer` 保留最后半米纠偏力度）与温和滚动保视野护栏（绕障侧夹紧下限 `-120/+120 mrad` 防暴力反拉）输出 `home_err_x_mrad` 并置 `VIS_FLAG_HOME_PLANNED`（Bit 12）与原始方位位 `VIS_FLAG_HOME_RAW_RIGHT`（Bit 13）。STM32 `Update_Home_Align_Bias_Rad()` 检测到 `VIS_FLAG_HOME_PLANNED` 时立即复位旧跑道滤波并返回 `0.0f`，`APPROACH_HOME` 在绕障期间放宽滚动前进锥角至 `0.32 rad (18.3°)`，并在坡前冲坡触发处保留角速度刹稳（`<= 0.35 rad/s`）与可选斜角重进门禁（默认 `home_drop_max_realign_attempts = 0` 关闭）；丢区进入 `FIND_HOME` 时严格按锁存的原始出画侧（或新入寻区时按 `Home_Entry_Heading_Rad` 最短角）回扫；若关闭 `ground_planner_enabled` 或目标越界（Bit 12 为 `0`），STM32 自动完整退回原版 `BMI088` 跑道进近对正。

---

## 5. 现行核心参数快照

> 修改源码参数时同步校对本表；完整常量定义以源码为准。

| 类别 | 参数 | 当前值 | 源码位置 |
| --- | --- | --- | --- |
| 底盘与堵转 | 轮径 / 里程系数 / 轮距 / 最高转速 / 轮速斜坡 / 扭矩上限 / 堵转时长 | `58.0 mm` / `0.90` / `0.22 m` / `110 rpm (~0.301 m/s)` / `220 rpm/s` / `1.2 Nm` / `1200 ms` | [tsk_config_and_callback.cpp](../User_File/4_Task/tsk_config_and_callback.cpp#L55-L96) |
| 舵机端点 | 前杆远视开/低头开/闭；相机平视/俯视/追踪范围 | `2100 / 1928 / 1513 µs`；`1310 / 1000 / [1000, 1310] µs`（`1050 µs/s`） | [tsk_config_and_callback.cpp](../User_File/4_Task/tsk_config_and_callback.cpp#L114-L125) |
| 任务超时 | 赛时 / 视觉新鲜 / 视觉锁停 / 心跳 / 核验超时 | `180 s` / `800 ms` / `10 s` / `1500 ms` / `2500 ms` | [rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h#L49-L59) |
| 寻物与转向 | 巡扫角速 / 对准最小(原地·前进)·最大角速 / 比例增益 / 死区 / 前进锥角(寻块·规划回区) / 分离倒退·同向转角 / 丢帧保持 | `1.25 rad/s` / `(0.20·0.08)..1.35 rad/s` / `1.95` / `0.07 rad` / `0.18 · 0.32 rad` / `-0.26 m · 1.50 rad` / `500 ms` | [rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h#L65-L96) |
| 任务线速 | 越减速带 / 逼近最高·最低 / 吞块补走 / 冲坡 / 卸货倒车 / 弧线绕角(`v · ω`) | `0.28 m/s` / `0.22 · 0.075 m/s` / `0.14 m/s` / `0.23 m/s` / `0.20 m/s` / `0.20 m/s · 0.71 rad/s` | [rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h#L58-L115) |
| 关键距离/像素线 | 越减速带 / 吞块补走 / 抓货触发(孤立·左钩) / 卸货触发 / 推坡 / 卸货倒车(弯退·直退) / 分离倒车(弯退·直退) / 左钩压实·拉离(`v·ω`) / 开杆偏右左扫(退·偏·进·扫·退) / 脱困摆退 / 掉头 | `0.75 m` / `0.08 m` / `y2 >= 211 · 125 px` / `y2 >= 198 px` / `0.40 m` / `0.15 m(+0.40) + 0.20 m` / `0.15 m(+0.40) + 0.11 m` / `-0.21 rad · (-0.14, -0.55)` / `-0.16 m · -0.58 rad · +0.18 m · (+1.15 rad/s, 1.40 rad) · -0.18 m` / `-0.18 m` / `150°` | [rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h#L58-L155) |
| 跑道对正 | 增益 / `alpha` LPF / 最大偏置 / 视角护栏 / 归零~满偏底边 / 防反摆滞回 | `0.50` / `0.20`（新帧） / `±0.30 rad` / `0.37 rad` / `176~119 px` / `1.80 / 1.60 rad` | [rescue_mission.h](../User_File/3_Robot/Mission/rescue_mission.h#L99-L105) |
| 视觉配置 | 分辨率 / HFOV / 后端 / 模型 / `dual_buff` / `blackbar` 阈值 / 安全区判内阈值 / 地面规划（前置·浅蓝·普通·对手·前瞻）/ 近视三区 ROI / Pro 补光灯 / 调试服务 | `320×224` / `57°` / 纯 `YOLO` / `model_13000.mud` / `true` / `0.35` / `zone_inside_sat_th=0.25` / `true (40·22·13.5·32·28 cm)` / `drop=[24,0,256,66], corral=[30,108,236,116], sweep=[224,96,72,128]` / `fill_light_on_near=true (B3/GPIOB3)` / `debug_server=:8765` | [maixcam/config.json](../maixcam/config.json) |
