# MaixCAM ↔ DM-MC02 二进制通信协议 v1 与双串口规范

本文档定义上位机（MaixCAM 触屏版 Python：`maixcam/protocol.py`、`maixcam/serial_link.py`）与下位机（DM-MC02 STM32H723 C++：`User_File/1_Middleware/Protocol/rescue_protocol.h/.cpp`、`User_File/4_Task/tsk_config_and_callback.cpp`）之间的完整通信协议、字节布局、双传输链路切换与安全握手机制。

---

## 1. 传输层：USB-C CDC 与硬件 UART1 双通道并存

系统同时保留两套物理通道，实车二选一接入即可，两端默认自动适配：

| 通道 | MaixCAM 端 | DM-MC02 端 | 说明 |
| --- | --- | --- | --- |
| **USB-C CDC**（优先） | USB Host 模式 `/dev/ttyACM*`（`_PosixRawSerial` 8N1 非阻塞） | `PA11/PA12`（`USB_OTG_HS` Full-Speed CDC） | `D14` 防倒灌二极管不向 MaixCAM 供电；插拔或重枚举会递增 `USB_Get_Rx_Epoch()` |
| **硬件 UART1** | `/dev/ttyS1`（`A19 TX`, `A18 RX`, `115200 8N1`） | `USART1`（`PA9 TX`, `PA10 RX`，DMA1 Stream5 RX / Stream6 TX） | 仅接 TX/RX/GND，**不跨接电源**；DMA 错误在 `statusTask` 中非阻塞隔离恢复 |

### 1.1 双通道隔离与切换规则

- **DM-MC02 侧**：
  - `USART1` 与 `USB CDC` 各自拥有独立的 `256 B` 单生产者/单消费者无锁环缓冲与独立的 `Class_Rescue_Protocol_Parser`，未接线口不会干扰当前活跃链路。
  - 首个解码出有效协议帧的通道锁定为 `Active_Vision_Transport`。若当前活跃链路静默超过 `Vision_Transport_Switch_Idle_Ms`（**`200 ms`**），另一健康通道收到有效帧时允许平滑接管。
  - **20 Hz 遥测广播**：`statusTask` 每 `50 ms`（20 Hz）将同一帧 `MSG_TELEMETRY` 同时尝试通过 `USART1` 与 `USB CDC` 发送（各自就绪才发），仅在当前活跃链路上确认瞬态诊断标志（`FAULT_FLAG_UART_RX` / `FAULT_FLAG_CAN_TX`）的已发送序列号。
  - **断线/溢出保护**：活跃通道若发生 DMA/USB 异常、重枚举纪元（`epoch`）跳变或环缓冲溢出，立即丢弃未消费字节、重置解析器、通知状态机失效旧视觉观测并在必要时置位 `FAULT_FLAG_UART_RX`。
- **MaixCAM 侧（`DualSerialTransport`）**：
  - `maixcam/config.json` 中 `serial_mode` 支持 `"auto"`（默认）、`"usb"`、`"uart"`。
  - `"auto"` 模式下每 `0.5 s` 扫描 `/dev/ttyACM*`；优先打开 USB CDC，拔线/IO 错误时自动切换回 `/dev/ttyS1`；当 UART 处于空闲无有效遥测超过 `0.6 s` 且检测到新接入的 USB CDC 设备时自动切回 USB。
  - 每次链路切换递增 `generation` 并重置 `RescueProtocolParser` 防止残留半帧污染。

---

## 2. 帧格式与校验

所有多字节整数字段均采用 **小端序（Little-Endian）**，协议层不包含浮点数，避免跨平台浮点编码差异。

```text
Offset  0      1      2       3         4      5              6 .. 6+len-1     6+len .. 7+len
      +------+------+-------+---------+------+--------------+----------------+---------------+
      | 0xAA | 0x55 |  ver  |  type   | seq  | payload_len  |  payload[...]  |   crc16 (LE)  |
      | 1 B  | 1 B  |  1 B  |   1 B   | 1 B  |     1 B      |    0..64 B     |      2 B      |
      +------+------+-------+---------+------+--------------+----------------+---------------+
```

- **帧头**：`SOF0 = 0xAA`，`SOF1 = 0x55`。
- **协议版本**：`ver = 0x02`（自 `0x01` 升级：`MSG_VISION_STATE` 偏移 `8..9` 与 `12..13` 改为底边像素 `y2`，旧版 `0x01` 毫米帧会被解析器直接拒收，防止单端升级时单位混用；文档文件名暂保留 `protocol-v1.md`）。
- **有效载荷上限**：`payload_len <= 64`，单帧最大总长度 `72 B`（`6 + 64 + 2`）。
- **CRC16-CCITT**：多项式 `0x1021`，初值 `0xFFFF`，输入输出无反射，无终异或；校验范围覆盖 `ver`、`type`、`seq`、`payload_len` 与全部 `payload` 字节（不含 `0xAA 0x55`）。
- **流式重同步**：当版本号非法、长度越界或 CRC 校验失败时，解析器将缓冲左移至下一个潜在的 `0xAA 0x55` 同步头继续解析；C++ 侧提供 `Poll_Buffered_Frame()` 在重同步后无需等待新字节即可连续排出已缓冲完整帧。

---

## 3. 消息类型总览

| `msg_type` | 名称 | 方向 | 载荷长度 | 推荐周期 / 触发条件 |
| --- | --- | --- | --- | --- |
| `0x01` | `MSG_HEARTBEAT` | MaixCAM → MC02 | `8 B` | `5 Hz`（每 `200 ms`） |
| `0x02` | `MSG_SET_CONFIG` | MaixCAM → MC02 | `4 B` | 赛前配置变化时立即发 + 每 `250 ms` 保底重发（发车锁定后停止） |
| `0x03` | `MSG_VISION_STATE` | MaixCAM → MC02 | `20 B` | `20 Hz`（每 `50 ms`） |
| `0x04` | `MSG_BENCH_ACTUATOR` | MaixCAM → MC02 | `4 B` | 仅 `PRE_MATCH` 且 `BENCH_STRAIGHT` 模式下触屏点击 `GATE`/`PITCH` 触发 |
| `0x81` | `MSG_TELEMETRY` | MC02 → MaixCAM | `36 B`（兼容解码 `28 B` 旧帧） | `20 Hz`（每 `50 ms`，`statusTask` 静态缓冲发送） |

---

## 4. 各消息载荷字节布局

### 4.1 `0x01 MSG_HEARTBEAT`（8 B，`<IBBH`）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0..3` | `uint32` | `vision_uptime_ms` | MaixCAM 进程单调运行毫秒数；用于检测相机端重启 |
| `4` | `uint8` | `camera_ok` | `1` 表示相机正常采集，`0` 异常 |
| `5` | `uint8` | `ui_state` | `0 = SETUP`，`1 = LOCKED` |
| `6..7` | `uint16` | `reserved` | 保留，填 `0` |

> **硬约束**：心跳仅维护 `TEL_FLAG_LINK_ALIVE`（超时 `1500 ms`），**绝不刷新视觉新鲜度时间戳，绝不续期任何底盘运动**。若 `vision_uptime_ms` 发生非正常 32 位回绕的倒退，STM32 立即作废当前视觉会话，等待下一帧有效视觉建立新会话基准。

### 4.2 `0x02 MSG_SET_CONFIG`（4 B，`<BBBB`）

| 偏移 | 类型 | 字段 | 取值说明 |
| --- | --- | --- | --- |
| `0` | `uint8` | `team` | `0 = UNSET`，`1 = RED`，`2 = BLUE` |
| `1` | `uint8` | `start_zone` | `1..4`（抽签出发区；`0` 表示未设） |
| `2` | `uint8` | `run_mode` | `0 = COMPETITION`（正式比赛），`1 = BENCH_STRAIGHT`（台架 1 m 直行与舵机标定） |
| `3` | `uint8` | `max_materials_per_trip` | `1..3`（首单解锁后每趟物资混运上限，固件端强夹紧至 `[1, 3]`） |

> 仅在 `MISSION_PRE_MATCH` 且未发车锁定时生效。退出 `BENCH_STRAIGHT` 切回比赛模式或清除台架舵机覆写时，STM32 自动命令开杆 + 抬头远视，并设置赛前 RX 栅栏要求到位后的全新远视帧才允许发车。

### 4.3 `0x03 MSG_VISION_STATE`（20 B，`<HBBHhHhHBBBBBB`）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0..1` | `uint16` | `frame_seq` | 相机单调递增帧号（支持 16 位正常回绕） |
| `2` | `uint8` | `camera_view` | `0 = TRANSITION`（切换中），`1 = FAR`（抬头远视），`2 = NEAR`（低头近视） |
| `3` | `uint8` | `target_type` | `0 = NONE`，`1 = GREEN`，`2 = BLACK`，`3 = ORANGE`，`4 = CYAN` |
| `4..5` | `uint16` | `flags` | 视觉状态位掩码（见第 5.1 节 `VIS_FLAG_*`） |
| `6..7` | `int16` | `target_err_x_mrad` | `FAR` 态：选中目标相对图像中心水平角误差（mrad，**目标偏左为正**，与车体 `+omega` 左转一致）；`NEAR` 态且 `VIS_FLAG_DROP_PATH_CLEAR = 0` 时：复用回传框前阻挡块（浅蓝/冲突色块）平均水平角（mrad，偏左为正），供下位机冲坡前弧线绕角自动选择背离障碍的一侧（清障时填 `0`） |
| `8..9` | `uint16` | `target_bottom_y` | 选中目标框底边像素 `y2`（`0..frame_height`，`0` 表示无有效目标；`320×224` 下 `1..224`，数值越大越近） |
| `10..11` | `int16` | `home_err_x_mrad` | 本方目标半区相对图像中心水平角误差（mrad，偏左为正） |
| `12..13` | `uint16` | `home_bottom_y` | 本方安全区/关联紫坡底边像素 `y2`（`0..frame_height`，`0` 表示未检出；数值越大越近） |
| `14` | `uint8` | `corral_green_cnt` | 近视围框内绿色普通物资数量 |
| `15` | `uint8` | `corral_black_cnt` | 近视围框内黑色核心物资数量 |
| `16` | `uint8` | `corral_orange_cnt` | 近视围框内橘色伤员数量 |
| `17` | `uint8` | `corral_cyan_cnt` | 近视围框内浅蓝危险目标数量 |
| `18` | `uint8` | `corral_unknown_cnt` | 近视围框/扫掠区未知前景障碍数量 |
| `19` | `uint8` | `confidence` | 本帧综合置信度（`0..100`） |

### 4.4 `0x04 MSG_BENCH_ACTUATOR`（4 B，`<BBH`）

| 偏移 | 类型 | 字段 | 取值说明 |
| --- | --- | --- | --- |
| `0` | `uint8` | `gate_cmd` | `0 = KEEP`，`1 = POS_A (OPEN 抬起)`，`2 = POS_B (CLOSED 放下)` |
| `1` | `uint8` | `pitch_cmd` | `0 = KEEP`，`1 = POS_A (FAR 抬头)`，`2 = POS_B (NEAR 低头)` |
| `2..3` | `uint16` | `reserved` | 保留，填 `0` |

> 仅在 `MISSION_PRE_MATCH` 且 `run_mode == RESCUE_MODE_BENCH_STRAIGHT` 时接收；正式比赛模式下会被直接忽略。

### 4.5 `0x81 MSG_TELEMETRY`（46 B，`<IIBBBBHHHhhhBBBBBBBBBBHhhhHH`；向后兼容解码 36 B / 28 B 旧帧）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0..3` | `uint32` | `uptime_ms` | STM32 `HAL_GetTick()` 运行毫秒数 |
| `4..7` | `uint32` | `match_elapsed_ms` | 本轮比赛已运行毫秒数（上限 `180000 ms`） |
| `8` | `uint8` | `mission_state` | 当前任务状态机枚举（见第 5.4 节） |
| `9` | `uint8` | `team` | MC02 已确认队色（`0/1/2`） |
| `10` | `uint8` | `start_zone` | MC02 已确认出发区（`0..4`） |
| `11` | `uint8` | `run_mode` | MC02 已确认运行模式（`0/1`） |
| `12..13` | `uint16` | `status_flags` | 下位机状态位掩码（见第 5.2 节 `TEL_FLAG_*`） |
| `14..15` | `uint16` | `fault_flags` | 下位机故障位掩码（见第 5.3 节 `FAULT_FLAG_*`） |
| `16..17` | `uint16` | `battery_mv` | 6S 电池整包电压（mV，例如 `24200` 表示 `24.2 V`） |
| `18..19` | `int16` | `yaw_cdeg` | 相对航向角，单位 `0.01 deg`，归一化至 `[-18000, 18000]` |
| `20..21` | `int16` | `vx_mm_s` | 估算线速度（mm/s，夹紧 `[-32000, 32000]`） |
| `22..23` | `int16` | `omega_mrad_s` | 估算角速度（mrad/s，夹紧 `[-32000, 32000]`） |
| `24` | `uint8` | `delivered_green` | 已确认交付的绿色物资数 |
| `25` | `uint8` | `delivered_black` | 已确认交付的黑色物资数 |
| `26` | `uint8` | `delivered_orange` | 已确认交付的橘色伤员数 |
| `27` | `uint8` | `max_materials_per_trip` | 当前生效的每趟物资上限（`1..3`） |
| `28` | `uint8` | `mission_sub_phase` | 当前 `Step_*()` 内部子阶段号 `Sub_Phase`（`0..7`） |
| `29` | `uint8` | `mission_step_code` | 当前细粒度执行步骤/等待分支码 `Enum_Mission_Step_Code`（`0..57`，覆盖全部 `Step_*()`、`D_HOOK` 左钩单抽、`C_SWEEP` 开杆偏右左扫子分支与停稳/断流安全联锁） |
| `30` | `uint8` | `drive_action` | 本周期底盘指令枚举 `Enum_Mission_Drive_Action`（`0=IDLE, 1=KEEP, 2=VELOCITY, 3=DISTANCE, 4=TURN, 5=SOFT_STOP, 6=E_STOP, 7=BENCH_1M`） |
| `31` | `uint8` | `step_progress` | 当前步骤的实时计数（确认/受阻/残留/空框/超量帧计数、越障续跑次数或脱困/绕行次数） |
| `32` | `uint8` | `drop_repush_count` | 本趟卸货残留累计复推次数 |
| `33` | `uint8` | `drop_recovery_mode` | 卸货残留分级恢复模式（`0=NORMAL, 1=REPUSH, 2=REPOSITION, 3=RELOCATE`） |
| `34..35` | `uint16` | `pitch_target_us` | 当前俯仰舵机目标脉宽（µs，如 `1310 / 1145 / 1000`） |
| `36..37` | `int16` | `cmd_vx_mm_s` | 底盘当前期望线速度指令（mm/s，夹紧 `[-32000, 32000]`；速度模式为 `Cmd_Linear_Mps`，定距/停稳为轮目标等效线速） |
| `38..39` | `int16` | `cmd_omega_mrad_s` | 底盘当前期望角速度指令（mrad/s，夹紧 `[-32000, 32000]`；速度模式为 `Cmd_Angular_Rad_S`，定距/转向/停稳为轮目标等效角速） |
| `40..41` | `int16` | `imu_yaw_rate_mrad_s` | BMI088 实测 Z 轴角速度（mrad/s，左转为正；姿态无效时置 `0`） |
| `42..43` | `uint16` | `max_motor_torque_mNm` | 左右 M2006 当前周期峰值输出扭矩（mNm，例如 `1200` 对应 `1.2 Nm` 上限；与堵转检测一致） |
| `44..45` | `uint16` | `stall_counter_ms` | 底盘机械堵转累计时长（ms，上限夹紧 `65535`，对应 `1200 ms` 堵转阈值） |

> 扩展字段严格按代数向后追加（`28 B → 36 B → 46 B`，仍在 `RESCUE_PROTO_MAX_PAYLOAD = 64 B` 内）；C++ 与 Python 解码器均兼容三代载荷长度（缺省补 `0`），防止单端临时未升级时遥测断链。

---

## 5. 位掩码与枚举定义

### 5.1 视觉标志位 `VIS_FLAG_*`（`MSG_VISION_STATE.flags`）

| Bit | 常量名 | 含义 |
| --- | --- | --- |
| `0` | `VIS_FLAG_TARGET_VALID` | 远视选中了符合当前策略的合法目标 |
| `1` | `VIS_FLAG_HOME_VALID` | 检测到本方安全区 |
| `2` | `VIS_FLAG_HOME_HALF_MATCH` | 当前朝向/围框中心已对准本趟货型对应的安全区半区（物资半区或伤员半区） |
| `3` | `VIS_FLAG_RAMP_VISIBLE` | 可见与本方安全区关联的紫色三角斜坡 |
| `4` | `VIS_FLAG_CORRAL_SAFE` | 近视围框内无浅蓝危险块且无未知前景障碍（视觉端计算保留；现行 `Validate_Corral()` 仅按 `corral_cyan_cnt` 与各色计数判定，未硬校验本位） |
| `5` | `VIS_FLAG_SWEEP_CLEAR` | 前杆右扫掠区（`near_sweep_roi = [224, 96, 72, 128]`）清空，无危险块/未知物/压线物块；`D_HOOK` 拉离阶段（`Step_Inspect_Corral Sub 3`）需连续 2 帧同时满足合法围框与本位置 `1` 才停稳落杆 |
| `6` | `VIS_FLAG_DROP_CONFIRMED` | `FAR` 态且处于 `MISSION_DROP_BACKOUT_VERIFY` 时表示正前方扇区（`\|bearing\| <= 385 mrad`、前景 `y2 >= max(115, home.y2 - 24)`）安全区垫面外无与本趟货型同色的残留未推入物块（原图可用且 `zone_inside_sat_th > 0` 时结合同帧白地自适应 RGB 窄列核验防斜视角误吞，否则退回纯 YOLO 2D 内缩）；固件连续 3 帧置位才计入送达并解锁首单，连续 3 帧为 `0` 则进入分级复推/清门 |
| `7` | `VIS_FLAG_OPPONENT_NEAR` | 检测到对手目标临近（`opponent` 框底边 `y2 >= opponent_near_y`）；当前固件会清空 `Proven_Rear_Clear_M`、中止 `ESCAPE_RECOVERY` Sub 0 主动倒车并在倒车停稳阶段改用 `EMERGENCY_STOP`（前向避让与其余倒车状态主动中止待 Phase 4 补齐） |
| `8` | `VIS_FLAG_OPPONENT_ZONE_NEAR` | 检测到对方安全区临近（底部超过 `opponent_zone_near_y`）；生效范围同 `VIS_FLAG_OPPONENT_NEAR` |
| `9` | `VIS_FLAG_REAR_CLEAR` | 显式后向传感器清空许可（当前仅前视单摄固定填 `0`；现行固件 `Available_Reverse_M()` 已旁路走廊裁切，直接按各状态配置距离执行倒车） |
| `10` | `VIS_FLAG_TARGET_HOOK_NEEDED`（兼容别名 `VIS_FLAG_MOTION_STALLED`） | `FAR` 态（`SEARCH_TARGET / APPROACH_TARGET` 且 `drop_recovery_mode == 0`）：置 `1` 表示选中目标需走左侧 `20 mm` 内钩单抽（`D_HOOK`），覆盖首单单绿（强制）与首单解锁后的密集/临青堆目标，且 MaixCAM 已将 `target_err_x_mrad` 偏置至实测左钩入槽线（`1310 µs` 走 `+6.0 cm` 单应投影，低头至 `1000 µs` 平滑过渡到 `cx = 83 px`）；解锁后孤立块置 `0` 保持中心直抓 |
| `11` | `VIS_FLAG_DROP_PATH_CLEAR` | 冲坡前低头复核路径清空标志：`near_drop_roi`、衔接走廊及可见时的本方区/紫坡无浅蓝危险块，且在闭杆冲坡前复核（`gate_closed=True`、`MISSION_DROP_OPEN_AND_PUSH`、`drop_pushing=False`）时框前无与当前货物冲突的普通块；置 `0` 连续 3 帧触发闭杆带货弧线绕角 |
| `12` | `VIS_FLAG_HOME_PLANNED`（兼容别名 `VIS_FLAG_GATE_OPEN_SETTLED_ACK`） | 远视地面单应局部路径规划生效标志：MaixCAM 已将 `home_err_x_mrad` 替换为含相机 `-2.99°` 偏航消除、安全区垂直入坡前置点、浅蓝/对手硬避障、普通块软绕行与 Pure Pursuit 前瞻的规划转向角；STM32 `APPROACH_HOME` 见此位置 `1` 时自动旁路旧版下位机跑道偏置（并放宽绕障滚动前进锥角至 `0.32 rad / 18.3°`，冲坡触发仍严守 `±10.3°`），为 `0` 时完整退回旧版跑道偏置 |
| `13` | `VIS_FLAG_HOME_RAW_RIGHT`（兼容别名 `VIS_FLAG_DROP_BASELINE_READY`） | 仅在远视 `FAR` 且 `VIS_FLAG_HOME_PLANNED=1` 时有效：`1` 表示安全区原始图像中心位于画面右侧（`raw_home_err_mrad < 0`），`0` 表示位于左侧或居中；STM32 `APPROACH_HOME` 锁存此方位供丢安全区进入 `FIND_HOME` 时立即朝正确方向回扫（防规划角异号/死区误导反向满圈空转）；`NEAR` 视图固定置 `0` |
| `14..15` | `VIS_FLAG_SETTLE_GEN` (`3 << 14`) | 2 位非零到位代号回传（`1..3`，`0` 表示无回执）：远视下对应 `PRE_MATCH`，近视下对应 `GATE_CLOSE` / `GATE_OPEN` |

### 5.2 遥测状态位 `TEL_FLAG_*`（`MSG_TELEMETRY.status_flags`）

| Bit | 常量名 | 含义 |
| --- | --- | --- |
| `0` | `TEL_FLAG_CONFIG_LOCKED` | 一键发车后配置已锁定（触屏按钮自动禁用） |
| `1` | `TEL_FLAG_BATTERY_OK` | 6S 电池采样有效且未欠压锁死 |
| `2` | `TEL_FLAG_IMU_OK` | BMI088 姿态数据新鲜（`< 30 ms`） |
| `3` | `TEL_FLAG_MOTORS_OK` | 左右 M2006 CAN 反馈新鲜（`< 100 ms`） |
| `4` | `TEL_FLAG_VISION_FRESH` | 视觉帧新鲜（`< 800 ms`）且活跃串口接收链路健康 |
| `5` | `TEL_FLAG_FIRST_GREEN_UNLOCKED` | 首单单绿已完整入区解锁 |
| `6` | `TEL_FLAG_GATE_CLOSED` | 前杆当前目标为关闭（水平放下） |
| `7` | `TEL_FLAG_GATE_SETTLED` | 前杆已完成缓动插补并度过开环稳定裕量 |
| `8` | `TEL_FLAG_CAMERA_NEAR` | 俯仰舵机当前目标为低头近视（NEAR） |
| `9` | `TEL_FLAG_CAMERA_SETTLED` | 俯仰舵机已完成缓动插补并度过开环稳定裕量 |
| `10` | `TEL_FLAG_STALLED` | 底盘机械堵转检测触发 |
| `11` | `TEL_FLAG_LINK_ALIVE` | 心跳链路存活（`< 1500 ms`） |
| `12` | `TEL_FLAG_CARRYING_CASUALTY` | 当前本趟锁定的货物为橘色伤员（决定对准伤员半区） |
| `13` | `TEL_FLAG_DROP_PUSHING` | 显式处于卸货推坡阶段（视觉据此跳过闭杆冲坡前冲突普通块拦截，仅保留浅蓝危险块检查） |
| `14..15` | `TEL_FLAG_SETTLE_GEN` (`3 << 14`) | MC02 下发的 2 位非零到位代号（`1..3`），仅在相关舵机到位且处于对应状态时非零 |

### 5.3 故障标志位 `FAULT_FLAG_*`（`MSG_TELEMETRY.fault_flags`）

| Bit | 十六进制值 | 常量名 | 触发条件 |
| --- | --- | --- | --- |
| `0` | `0x01` | `FAULT_FLAG_BATTERY` | 冷启动尚未检测到有效 6S 电池、ADC 饱和/超时（`>= 100 ms`）或运行中连续 10 帧低于 `19.8 V` 锁死 |
| `1` | `0x02` | `FAULT_FLAG_MOTOR_TIMEOUT` | 任一 M2006 反馈缺失或超过 `100 ms` 未更新 |
| `2` | `0x04` | `FAULT_FLAG_IMU_TIMEOUT` | BMI088 未就绪或姿态超过 `30 ms` 未更新 |
| `3` | `0x08` | `FAULT_FLAG_CAN_TX` | FDCAN 发送缓冲积压、发送失败或硬件/中断检测到 Bus-Off（瞬态事件保持至遥测确认发出） |
| `4` | `0x10` | `FAULT_FLAG_VISION_TIMEOUT` | 有效视觉帧超过 `800 ms` 未更新 |
| `5` | `0x20` | `FAULT_FLAG_SERVO` | 双舵机 PWM 初始化/启动失败，或因电池故障进入永久舵机锁停 |
| `6` | `0x40` | `FAULT_FLAG_UART_RX` | 活跃视觉串口 RX 异常、溢出或 `USART1` DMA 恢复失败锁存（瞬态事件保持至遥测确认发出） |

### 5.4 任务状态机枚举 `Enum_Mission_State`

| 值 | C++ 枚举名 | MaixCAM HUD 缩写 | 说明 |
| --- | --- | --- | --- |
| `0` | `MISSION_PRE_MATCH` | `PRE_MATCH` | 赛前配置待命，等待一键发车 |
| `1` | `MISSION_BENCH_STRAIGHT` | `BENCH_1M` | 台架 1 m 定距直行测试模式 |
| `2` | `MISSION_LAUNCH_CROSS_BUMPS` | `CROSS_BUMPS` | 发车后抬杆抬头定距航向保持越过 3 根减速带（`0.75 m / 0.20 m/s`；不触发脱困，被打断按剩余距离续跑） |
| `3` | `MISSION_SEARCH_TARGET` | `SEARCH` | 远视慢速原地扫描寻找合法目标 |
| `4` | `MISSION_APPROACH_TARGET` | `APPROACH` | 远视低速视觉伺服逼近目标，同时在 `[1000, 1550] µs` 动态俯仰追踪（`< 1150 µs` 自动降开杆至 `1928 µs`） |
| `5` | `MISSION_INSPECT_CORRAL` | `INSPECT` | 先开杆补走 `8 cm` 吞块，再停稳放平前杆并低头近视连续 3 帧核验，合法后直接进入 `FIND_HOME` |
| `6` | `MISSION_BACK_OUT_SEPARATE` | `SEPARATE` | 检测到浅蓝危险块/超量/非法混装或核验超时，抬杆后退并偏角重进 |
| `7` | `MISSION_CLOSE_GATE_VERIFY` | `CLOSE_VER` | 旧版关杆复核态（主流程及闭杆脱困/断流恢复路径均已不再跳转，仅保留协议枚举兼容） |
| `8` | `MISSION_FIND_HOME` | `FIND_HOME` | 保持闭杆，抬头平视 `1310 µs` 原地扫描寻找本方安全区 |
| `9` | `MISSION_APPROACH_HOME` | `GO_HOME` | 平视对准本趟货型对应的安全区半区并叠加 `BMI088` 跑道对正偏置（`home_bottom_y = 119 → 176 px` 归零），逼近至 `>= 198 px` |
| `10` | `MISSION_DROP_OPEN_AND_PUSH` | `DROP_PUSH` | Sub 0 保持闭杆（`1513 µs`）并低头近视（`1000 µs`）连续 3 帧复核围框合法无浅蓝且框前 `VIS_FLAG_DROP_PATH_CLEAR` 无浅蓝/冲突块（受阻则闭杆平滑弧线绕角）；Sub 2 保持闭杆同时抬头回平视，直线推 `0.40 m` 冲过 `20 mm` 紫坡 |
| `11` | `MISSION_DROP_BACKOUT_VERIFY` | `DROP_VER` | 停稳后抬杆开框（`2100 µs`）并等待 `gate_settled` → 直线倒车 `0.35 m` → 平视 `FAR` 连续 3 帧核验 `VIS_FLAG_DROP_CONFIRMED`（无残留才计入交付/首单解锁并掉头 `150°`，有残留则进入分级复推/换角/清门） |
| `12` | `MISSION_ESCAPE_RECOVERY` | `ESCAPE` | 场中机械堵转脱困（摆退 `0.18 m` + 交替 `45°`），以及冲坡前闭杆平滑弧线绕角、第 3 次带货换角复推与第 4 次拉离紫坡清门动作 |
| `13` | `MISSION_MATCH_FINISHED` | `FINISHED` | 运行满 `180 s`（或运行中按下 `PA15`）自动停机完赛 |
| `14` | `MISSION_FAULT_STOP` | `FAULT` | 严重硬件故障、持续视觉中断（`10 s`）或停稳联锁超时（`1.5 s`）；注：当前 `Start_Escape()` 未启用连续脱困上限锁停 |

---

## 6. 关键安全握手机制

1. **视觉会话重启重同步**：
   - 正常接收要求 `frame_seq` 向前推进（支持 16 位正常回绕）；重复帧与单次乱序旧帧会被丢弃。
   - 若心跳无重启信号但视觉静默 `>= 150 ms` 后 `frame_seq` 倒退至 `0..5`（步长 `> 4`），或静默 `>= 1000 ms` 后倒退至 `0..32`，需连续 3 帧按节奏（间隔 `>= 20 ms`、每步 `<= 4`）递增的观测才会确认相机重启并建立新会话。
2. **2 位到位代号（`SETTLE_GEN`）与相机队列排空**：
   - Sipeed MaixCAM MMF 的 `Camera.clear_buff()` 在部分固件上为空操作，因此 `maixcam/main.py` 在每次观察到视角切换、舵机到位或新 `TEL_FLAG_SETTLE_GEN`（`1..3` 循环）时，主动通过真实 `cam.read()` 排空 `buff_num + 1` 帧（开启 `yolo_dual_buff=True` 时再 `+1` 帧覆盖 NPU 双缓冲管线延迟）。
   - 排空完成前，MaixCAM 主动扣留 `camera_settled` / `gate_settled` 与 `VIS_FLAG_SETTLE_GEN`，防止切换前的陈旧画面误授权发车或核验。
3. **倒车停稳硬件边界联锁**：
   - 任一主动倒车中止或正常结束后，DM-MC02 必须等待左右两路 FDCAN 的零扭矩帧实际完成硬件发送（`TXBTO == 1`、`TXBRP == 0`、`TXBCF == 0`）且硬件 `RX FIFO0` 为空后，才锁存停稳边界，并要求左右电机此后各自上报新的静止 CAN 反馈帧后才放行后续转向动作。
