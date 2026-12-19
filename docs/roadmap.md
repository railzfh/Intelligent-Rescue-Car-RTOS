# 开发路线图与实车联调进度

本文档记录项目**当前实车状态、已知问题与后续演进计划**，与设计文档 [rescue-architecture.md](rescue-architecture.md) 一同作为每次开始任务的必读上下文。代码或方案偏离本文档时，必须同步更新。

---

## 1. 当前验证状态总览

严格区分“实车上板通过”与“桌面编译/宿主仿真通过”：

| 模块 / 能力 | 桌面编译 / 测试 | 实车验证状态 | 备注 |
| --- | --- | --- | --- |
| 6S 电池监测与欠压联锁 | 通过 | 已上板验证 | 连续 10 帧 `< 19.8 V` 锁死断电轨 |
| FreeRTOS 三任务 + 双 M2006 LADRC + BMI088 | 通过 | 已上板验证 | `1 m` 定距直行已标定（轮径 `58 mm`、系数 `0.90`） |
| 双舵机 50 Hz 端点与 SBUS 手动调试 | 通过 | 已上板验证 | 前杆 `1513 / 1928(低头开) / 2100(远视开) µs`、俯仰 `1000 / 1150 / 1310 µs`（串口滑块实测） |
| MaixCAM 触屏选边 + 双串口（USB/UART1） | 通过 | 已上板验证 | 纯 7 类 YOLO `model_13000.mud`、`dual_buff=true`（已移除旧 LAB/光流代码，待重新打包上板） |
| 远视追踪、补走吞块与抓绿块入框 | 通过 | 已上板验证 | 场中 `1310 µs` 远视可见边上安全区，`1000 µs` 近视框内覆盖完整 |
| 抓绿后找区 → 推坡卸货 → 倒车掉头 `150°` 闭环 | 通过（`5cfbb0d`） | **调试中（未稳定闭环）** | 见下方 P0 已知问题 |
| 橘色伤员 / 黑色核心 / 多块混运 / 对手避让 | 部分宿主覆盖 | 未实车验证 | 排在 Phase 3–4 |

---

## 2. 当前已知问题与待定决策

| 优先级 | 问题 / 待定项 | 现象与代码位置 | 计划方向 |
| --- | --- | --- | --- |
| **P0** | 出发区越减速带易误判堵转/闪断原地转圈，推坡顶边沿易误入脱困（**越减速带已实车验证通过，推坡/脱困待整轮闭环验证**） | 已在 [rescue_mission.cpp](../User_File/3_Robot/Mission/rescue_mission.cpp) 与 [tsk_config_and_callback.cpp](../User_File/4_Task/tsk_config_and_callback.cpp) 将 `LAUNCH_CROSS_BUMPS` 与 `DROP_OPEN_AND_PUSH` 移出堵转脱困触发、越障距离放宽至 `0.75 m / 0.20 m/s` 并支持打断后按剩余距离续跑、推坡/倒车放宽至 `0.40 m / -0.35 m` 且顶停直入卸货倒车收尾、场中堵转时长放宽至 `1200 ms`、推力上限提至 `1.2 Nm`，并将 `ESCAPE_RECOVERY` 倒退升级为主方向 `-0.135 m/s` 叠加 `±0.45 rad/s` 左右摆退 `0.18 m` | 实车已完成出发区连过减速带及双舵机分态抬杆验证，后续上场跑完整推 `20 mm` 紫坡收尾与场中摆头倒退脱困闭环 |
| **P0** | 闭杆脱困/视觉恢复误跳回旧态 `CLOSE_GATE_VERIFY`（**代码已修，待实车验证**） | 已在 [rescue_mission.cpp](../User_File/3_Robot/Mission/rescue_mission.cpp) 与 [rescue_mission_escape.cpp](../User_File/3_Robot/Mission/rescue_mission_escape.cpp) 将闭杆分支改为保持平视直接返回 `MISSION_FIND_HOME` | 实车验证带货堵转脱困后能继续平视寻区 |
| **P1** | 找安全区定位策略与 9 点地面单应局部规划实车复验（已完成 Run 2 复盘第一批修复） | 实车 Run 1/Run 2 录像与时间线已验证底座骨架（越减速带 `4.15 s`、`Z4` 航向锁存误差 `5.8°`、无障碍 `PLAN: direct` 跑道拉正 `6.85 s`、推坡 `2.75 s`、零硬件异常）；并针对 Run 2 暴露的 4 项确定性缺陷完成第一批修复（`FIND_HOME` 原始出画方位 `VIS_FLAG_HOME_RAW_RIGHT` + `Home_Entry_Heading_Rad` 最短角防反向满圈、普通块膨胀缩至 `13.5 cm/+4.5 cm` + `20 cm/3帧` 滞回 + 防反拉保视野护栏 + `0.32 rad` 滚动绕障前进锥角、近视蓝垫 `cyan` 巨型误检过滤、分离 `-0.26 m / 1.50 rad` 同向脱离 + 孤立目标优先 + `INSPECT` 非浅蓝 3 帧防抖 + 出发区首次扫描方向） | 待重烧 STM32 与重新打包部署 MaixCAM 验证第一批提速效果；第二批计划推进外观无关对手避让三层闭环（白地空闲区大障碍检测 + 单应物理尺寸滤 LED + 宽障碍直切 `Start_Drop_Detour` 离视场弧线 + 带货堵转弧线绕侧翼） |
| **P2** | 卸货后实测入区确认与老协议字段收敛 | `DROP_OPEN_AND_PUSH` 已接入冲坡前闭杆低头复核（整框 `Validate_Corral()` + 框前 `VIS_FLAG_DROP_PATH_CLEAR` 无浅蓝危险块）→ 闭杆冲坡（`1513 µs`）→ 到位停稳抬杆（`2100 µs`）再倒车并用平视 `FAR` `VIS_FLAG_DROP_CONFIRMED` 做坡脚残留复核；已从 `vision.py` 移除旧版近视 `DropBaseline` 计算，协议层仍保留 `DROP_BASELINE_READY` / `GATE_OPEN_SETTLED_ACK` 位定义兼容 `ver=0x02` | Phase 2 结合上位机新 ROI（`near_corral_roi` / `near_drop_roi`）实车验证闭杆低头复核与推坡表现 |
| **P2** | 前向对手避让、后向走廊门控与脱困锁停均处于旁路/待恢复状态 | 当前 [rescue_mission_state.cpp](../User_File/3_Robot/Mission/rescue_mission_state.cpp) 中 `Available_Reverse_M()` 旁路了 `Proven_Rear_Clear_M`、`Is_Reverse_Clearance_Lost()` 恒假、`Validate_Corral()` 仅检 `corral_cyan_cnt` 不校验 `VIS_FLAG_CORRAL_SAFE`，[rescue_mission_escape.cpp](../User_File/3_Robot/Mission/rescue_mission_escape.cpp) `Start_Escape()` 未启用连续脱困上限锁停，`opponent_alert` 仅在 `ESCAPE_RECOVERY` Sub 0 中止倒车与停稳选急停 | Phase 4 结合实车场地表现，评估并补齐对方安全区/对手车前向避让，以及是否恢复连续脱困上限或后向安全走廊约束 |

---

## 3. 分阶段演进路线图

### Phase 1（当前焦点）：首单单绿全自动实车闭环

- **目标**：打通完整单趟及连续多趟绿色物资自动转运。
- **关键任务**：
  1. 上板实测出发区 `0.75 m / 0.20 m/s / 1.2 Nm` 越减速带、BMI088 角速度 PI 闭环、`1200 ms` 场中摆头倒退脱困与闭杆脱困直回 `FIND_HOME` 表现；
  2. 实车验证“远视屏蔽安全区内物块 + 卸货倒车后原地掉头 `150°`”；
  3. 调稳冲坡前闭杆低头复核（整框无浅蓝/未丢货 + 框前 `VIS_FLAG_DROP_PATH_CLEAR` 无浅蓝块）、闭杆（`1513 µs`）冲坡 `drop_push_distance_m (0.40 m)` 与到位抬杆（`2100 µs`）后 `drop_backout_distance_m (-0.35 m)`，并实测 `MISSION_APPROACH_HOME` 的 `BMI088` 跑道对正（`Z1/Z2` 朝图下、`Z3/Z4` 朝图上纵深发车），确认能从斜向拉正、完整拢住绿块推过 `20 mm` 紫坡并干净脱离（含顶边沿直接收尾）。
- **验收标准**：实车在 `LOAD:1` 下连续 3 次完成“发车越减速带 → 抓单绿 → 找本方安全区 → 推入物资半区 → 倒车掉头 → 搜索下一块”，无原地卡死、无回头抓已送达物块。

### Phase 2：找区效率与卸货稳定性提升

- **目标**：压缩单趟找区耗时，确保物资/伤员左右半区对准准确。
- **关键任务**：
  1. 按实车对比决定是否引入 `Z1~Z4` 纵深发车 + BMI088 南北主轴转向先验（保留原地旋转视觉扫描作为无条件兜底）；
  2. 实测不同场地位置下红/蓝安全区 20 mm 黑色中线分割精度与 `home_drop_bottom_y` 触发像素线；
  3. 实车验证同帧白地自适应 RGB 安全区判内（`zone_inside_sat_th = 0.25`）在现场光照下的稳定性，确认无误吞坡脚残留或误抓已入区物块。
- **验收标准**：从场地任意位置抓货后 `<= 8 s` 内锁定本方安全区，半区错位率为 0。

### Phase 3：高分目标扩展（橘色伤员 / 黑色核心 / 多块混运）

- **目标**：首单单绿解锁后稳定获取高分目标并提升单趟吞吐。
- **关键任务**：
  1. 实车验证 `first_green_unlocked` 解锁后的目标优先级（橘 15 分 > 黑 10 分 > 绿 5 分）；
  2. 验证橘色伤员单运直达本方**伤员半区**，且与物资混装时被 `Validate_Corral()` 稳定拦截并走 `BACK_OUT_SEPARATE` 剥离；
  3. 验证浅蓝危险块零误抓、零入框；
  4. 逐步将 `max_materials_per_trip` 从 `1` 放开到 `2..3`，验证绿/黑混运推坡不漏块。
- **验收标准**：全品类混合堆叠场景下零浅蓝入区、零混装扣分、橘色伤员与物资分半区准确投递。

### Phase 4：对抗避障与 3 分钟赛场压测

- **目标**：具备正式赛场对抗、抗光照变化与满 3 分钟稳定完赛能力。
- **关键任务**：
  1. 实车验证对手车与对方安全区避让策略（`VIS_FLAG_OPPONENT_NEAR` / `VIS_FLAG_OPPONENT_ZONE_NEAR`）；
  2. 补充实景正负样本微调 YOLO 模型（复杂顶光、背光、紧贴遮挡、安全区边缘）；
  3. 按 [calibration-and-bringup.md](calibration-and-bringup.md) 演练“赛前 3 分钟调试 + 裁判发令后一键启动 3 分钟无人干预完赛”。
- **验收标准**：连续多轮 3 分钟模拟赛零违规判负、零硬件复位、电量与链路保护正常。

---

## 4. 同步规则

- 完成某个任务、新增已知问题、改变架构/状态机/参数或调整阶段目标时，同步更新本文档与 [rescue-architecture.md](rescue-architecture.md)。
- 每次代码变更记录追加到 [changelog.md](changelog.md) 顶部。
