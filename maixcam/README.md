# MaixCAM 触屏版视觉与选边程序（纯 YOLO11n NPU + 白地自适应安全区判内）

本目录为运行在 **MaixCAM 触屏版（SG2002 / MaixPy v4）** 上的视觉识别、触屏选边/出发区设置与双串口通信程序（同时保留 **USB-C CDC `/dev/ttyACM*`** 与 **`UART1` `/dev/ttyS1`**），与 DM-MC02 STM32 固件共用二进制协议（`ver=0x02`）。

## 1. 硬件连接（双串口二选一，固件与 MaixCAM 均默认自动适配）

### 方式 A：USB-C 直连（USB CDC 虚拟串口）
- MaixCAM 切至 **USB Host 模式**，用 USB-C 数据线连接 DM-MC02 的 USB-C 口，系统识别出 `/dev/ttyACM0` 后自动通信。
- DM-MC02 USB-C 口含单向防倒灌二极管 `D14`，**不会向 MaixCAM 反向供电**，MaixCAM 仍需独立供电。

### 方式 B：硬件串口 `UART1` ↔ DM-MC02 `USART1`

| MaixCAM 引脚 | DM-MC02 引脚 | 说明 |
| --- | --- | --- |
| `A19`（`UART1_TX`） | `PA10`（`USART1_RX`） | 3.3 V TTL |
| `A18`（`UART1_RX`） | `PA9`（`USART1_TX`） | 3.3 V TTL |
| `GND` | `GND` | 共地 |
| 独立 5V BEC | **不与 MC02 `USART1` 跨接供电** | 防止舵机堵转拉塌 MaixCAM 供电 |

> `maixcam/config.json` 中 `serial_mode` 默认为 `"auto"`（检测到 `/dev/ttyACM*` 优先走 USB，拔线或未连接 USB 时自动退回 `/dev/ttyS1` 并支持 USB 断线自动重连）；也可设为 `"usb"` 或 `"uart"` 强制锁定单一链路。触屏顶部 HUD 末尾会显示当前链路（`USB` / `UART`）。

### MaixCAM-Pro 板载补光灯（低头近视自动开启）
- **控制引脚**：`B3` 复用为 `GPIOB3`（高电平点亮、低电平熄灭），通过 `maixcam/config.json` 中 `fill_light_on_near`（默认 `true`）、`fill_light_pin`（`"B3"`）与 `fill_light_gpio`（`"GPIOB3"`）配置。
- **触发逻辑**：`maixcam/main.py` 在收到 DM-MC02 遥测的 `TEL_FLAG_CAMERA_NEAR`（低头状态，包括自主围框核验 `INSPECT_CORRAL` 与 `BENCH 1M` 触屏 `PITCH -> CAM:NEAR`）时立即点亮补光灯，以便在舵机到位与排空帧缓冲期间让自动曝光提前收敛；离开低头状态、遥测静默超过 `1.5 s` 或程序退出时自动关灯。非 Pro 板或 `maix.gpio` 不可用时自动静默降级，不影响视觉主流程。

## 2. 纯 YOLO11n 视觉流水线（已移除旧 LAB 与光流冗余）

当前统一使用 **7 类 `v4` YOLO11n INT8 模型**（`maixcam/config.json` 默认指向 `/root/models/model_13000.mud`，缺失时启动即报错退出，不再静默回退纯 LAB）：

- **检测类别**：`green`、`black`、`orange`、`cyan`（覆盖天蓝与靛蓝危险块）、`red_zone`、`blue_zone`、`blackbar`（20 mm 黑色中线分隔条；模型若含 `opponent` / `purple_ramp` 同样自动映射）。
- **20 mm 中线定位**：`attach_zone_blackbar_dividers()` 选取中心落在安全区内、面积包含率 `>= 0.7` 且置信度最高的 YOLO `blackbar` 框中心（裁剪至 `[8%, 92%]`，阈值 `yolo_blackbar_conf_th = 0.35`，不参与物块跨类冲突）；未检出 `blackbar` 时由 `vision.py` 自动回退至 `home.cx`。
- **安全区内外精准判定（免调 LAB）**：`_is_block_inside_safe_zone()` 采用**同帧白地自适应 RGB 窄列核验**（`zone_inside_sat_th = 0.25`）——读取安全区下方（或上方兜底）相邻白地条带的中位 RGB 估算本帧冷暖白平衡增益，再扫描候选物块底边 `block.y2` 至 `zone.y2` 的窄列（自动扣除其他物块外框防遮挡串色），只认高饱和度的红/蓝垫面或紫色斜坡像素，既抗阴影/反光/偏色又不误吞斜视角外框套住的坡外白地物块；若将 `zone_inside_sat_th` 设为 `0.0`（或无 RGB 图），自动退回纯 YOLO 2D 内缩（底边内缩 `>= 35%`、左右内缩 `>= 8%`）。

## 3. 部署与启动

将 `maixcam/` 目录完整拷贝至 MaixCAM（推荐使用一键脚本 [deploy.sh](deploy.sh)，或按 [app.yaml](app.yaml) 通过 MaixVision 打包安装为独立 App `/maixapp/apps/<app_name>/`），模型文件（`.mud` 与 `.cvimodel` 同目录）拷贝至 `/root/models/`，然后任选以下方式部署或启动：

```bash
# 方式 0：PC 端 SSH 一键部署并注册到 MaixCAM 桌面（可选 --autostart 开机自启）
bash maixcam/deploy.sh <MaixCAM_IP> [--autostart]

# 方式 1：模块方式启动（在 maixcam/ 上一级目录）
python3 -m maixcam.main

# 方式 2：直接运行脚本 / MaixCAM 桌面 App 启动（支持任意 App 目录名，无需外层包名）
python3 /maixapp/apps/<app_name>/main.py
```

> 若通过 MaixVision 打包 App，请以 [app.yaml](app.yaml) 中的文件清单为准，确保同目录下包含 `main.py`、`config.py`、`config.json`、`debug_server.py`、`protocol.py`、`serial_link.py`、`ui.py`、`vision.py`、`yolo.py`（以及可选采图脚本，不能只上传单个 `main.py`）。

右侧触屏按钮（5 行大按钮）：
- `RED` / `BLUE`：选择本轮红/蓝方（DM-MC02 板载 WS2812 同步回显队色）。
- `Z1`~`Z4`：选择抽签出发区（再次点击已选区号可切回 `Z0` 纯视觉模式）。
- `MODE`（`MATCH` / `BENCH 1M`）：切换正式比赛模式与原版 1 m 直行台架测试模式。
- `LOAD:1..3`：首单解锁后每趟物资混运上限（默认 `1`，稳定后再开 `2` 或 `3`）。
- `GATE` / `PITCH`：仅在 `BENCH 1M` 未发车时生效，用于台架核验前杆开合和相机远/近俯仰端点。

裁判发令后按下 DM-MC02 实体按键 `PA15`，MC02 锁定配置并启动比赛，触屏按钮随之自动锁定。完整通信协议与故障码排查见 [docs/protocol-v1.md](../docs/protocol-v1.md) 与 [docs/calibration-and-bringup.md](../docs/calibration-and-bringup.md)。

### 3.1 PC 端图形化控制与抓图分析（直连 / SSH 隧道 / 自动发现）

`maixcam/main.py` 默认启动零依赖轻量 HTTP 调试服务 [debug_server.py](debug_server.py)（HTTP 调试端口默认 `8765`，并非 SSH 的 `22` 端口；同时监听 `UDP 8766` 响应局域网自动发现，并在未发车 `SETUP` 状态下于触屏左下角动态显示本机 `IP:8765`；平时不抓图零 JPEG 编码开销；发车 `LOCKED` 后自动只读并强制将补光灯复位为 `AUTO`）。在 PC 端直接运行（无需带 `--host` 参数）：

```bash
python tools/maixcam_gui.py
```

功能要点：
- **自动获取 IP 与连接方式**：打开后自动向局域网广播发现 MaixCAM 并填入 IP（也可直接在界面输入框手动填写 IP 或 `IP:端口`）；支持局域网 / 热点 / USB 虚拟网卡直连 `IP:8765`，或切至 **SSH 隧道**（经 SSH `22` 端口将远端 `8765` 转发到本地 `127.0.0.1:8765`，支持后台免密或弹出终端输一次密码 `root`，并自动绕过 Windows 系统代理）。
- **实时步骤遥测仪表盘、20 Hz 连续轨迹与时间线（零 JPEG 开销）**：STM32 20 Hz 遥测载荷扩展至 `46 B`（兼容解码 `36 B / 28 B` 旧帧），新增执行步骤码、子阶段、底盘期望速度/角速度指令、BMI088 实测角速度、峰值扭矩与堵转累计时长；MaixCAM 端以 20 Hz 缓存最近 `1000` 条状态/子步骤跳变（附当下视觉诱因快照）与 `400` 条 20 Hz 连续轨迹样本，通过 `/api/status?since_seq=&since_tel_seq=` 批量增量回传（维持轻量轮询频率零额外 HTTP 压力），同时提供 `24` 槽纯内存异常事件无叠框原图抓拍缓存 `/api/event_snapshots`（每类异常 `1.5 s` 冷却、零闪存写入）。
- **正式比赛自动录屏与结构化黑匣子（级联留存最近 10 场）**：控制台默认勾选「比赛自动录屏(留10个)」，当检测到车上按下 `PA15` 进入正式比赛（`config_locked=True` 且状态位于 `2..12`）时自动按 5 fps 拉取并烧录 `640×512` `.mp4` 视频至 `build/maixcam_videos/`，同步落盘同名帧黑匣子 `.jsonl`（首行自动写入 `/api/config` 配置快照，每唯一帧记录全量 `meta` 与 `timing`）、20 Hz `_telemetry20hz.csv` 与无叠框异常原图目录 `_events/`；停机时自动导出本场完整 `_timeline.csv`（含 `yaw_deg`、`pitch_target_us`、视觉诱因与底盘诊断列）并级联清理超额旧场次（保留最近 10 场），复用已有「连拍」帧不重复发请求，加载离线快照不误触发录屏。
- **帧对齐抓图、地面规划叠画与策略分析**：单帧抓拍 / `0.5~5 Hz` 连拍同步拉取与检测框严格对齐的 `raw.jpg` 与完整 `meta.json`（含 `blobs`、`vision_state`、`telemetry`、`ground_plan`、围框计数、安全区中线与解码后的全部标志位），`FAR` 视角可在画布实时叠画 9 点地面单应障碍膨胀圈（浅蓝/对手硬圈、普通块软圈）、垂直入坡前置点、亮绿规划轨迹与黄色 Pure Pursuit 前瞻点（画布图层栏「地面规划」可一键开关，并同步烧录进比赛自动录屏），鼠标悬停实时显示像素 `(x, y)` 对应水平偏角，支持保存至 `build/maixcam_snaps/` 并离线重新加载复盘。
- **远程赛前/台架控制**：不改 STM32 固件即可远程切队色/出发区/模式/`LOAD:1~3`，在 `BENCH 1M` 下远程控制前杆开合、相机俯仰、手动测试补光灯（`AUTO/ON/OFF`）及在线微调 `config.json` 关键参数（含 `zone_inside_sat_th`）。

## 4. YOLO11n 数据采集、训练与 INT8 量化部署流程

### 4.1 在 MaixCAM 上采集实景数据

使用单文件零依赖采图脚本（可直接上传至 MaixVision 单独运行，无需拷贝其他 `.py` 文件）：

```bash
python3 maixcam/capture_standalone.py
```

采图工具特性与保存目录（默认 `/root/rescue_dataset/`）：
- 相机一次性按高分辨率打开（默认 `FAR = 640×480`，`NEAR = 320×224`），切换远近档不重启 VI/VPSS。
- 保存路径：`/root/rescue_dataset/pos/pos_{far|near}_{ts_ms}_{seq:04d}.jpg` 与 `/root/rescue_dataset/neg/neg_{far|near}_{ts_ms}_{seq:04d}.jpg`。
- 右侧触屏按钮：`MODE:NEG / POS`（切换负/正样本目录）、`FAR 640 / NEAR 320`（切换视角标签与保存分辨率）、`SHOT`（单拍，绿框闪烁确认）、`AUTO:OFF/2HZ`（每 0.5 s 连拍）、`UNDO`（撤销删除本会话最近一张，红框闪烁确认）。

采样要点：
- 同时覆盖 **抬头远视（FAR）** 与 **低头近视（NEAR）**，以及不同色温/顶灯/侧窗光/阴影条件。
- 重点拍摄 **2~3 个同色或混色物块紧贴/半遮挡**、**物块压在红蓝区或紫坡上**、**浅蓝危险块只露一角** 的画面。
- 加入 15%~20% **纯负样本**（空地板、减速带、紫坡、车体履带阴影、围挡外人群脚步）。

### 4.2 PC 端训练与导出 ONNX

类别映射模板见 [yolo_dataset.yaml](yolo_dataset.yaml)（`0:green, 1:black, 2:orange, 3:cyan, 4:opponent`）。训练时务必**限制色相抖动 `hsv_h=0.01`**，避免绿/浅蓝、橘/红串类：

```bash
yolo detect train \
  model=yolo11n.pt \
  data=maixcam/yolo_dataset.yaml \
  imgsz=320 \
  epochs=120 \
  batch=32 \
  hsv_h=0.01 hsv_s=0.5 hsv_v=0.45 \
  degrees=8.0 translate=0.1 scale=0.4 fliplr=0.5

yolo export \
  model=runs/detect/train/weights/best.pt \
  format=onnx \
  imgsz=224,320 \
  opset=17 \
  simplify=True \
  dynamic=False
```

### 4.3 INT8 量化为 `.cvimodel` + `.mud`

使用 Sipeed **MaixHub 在线模型转换** 或本地 **TPU-MLIR** 将 ONNX 转为 SG2002（MaixCAM）INT8 模型：
- 从真实训练集抽取 **100~200 张**（涵盖远近视角与明暗光）作为 INT8 校准集。
- 将生成的 `rescue_yolo11n.mud` 与对应 `.cvimodel` 一并上传至 MaixCAM `/root/models/`。
- 在 `maixcam/config.json` 中确认：
  - `"frame_width": 320, "frame_height": 224`
  - `"yolo_arch": "yolo11"`, `"yolo_model_path": "/root/models/model_13000.mud"`（按实际部署文件名填写）
  - `"yolo_dual_buff": true`（当前实机默认开启以提升帧率，`main.py` 自动将俯仰/开合杆到位排空深度 `+1` 并用上一帧图像对齐 RGB 判内与调试抓图；如需严格单帧延迟可改为 `false`）。

## 5. 赛场 3 分钟调试标定

在 `maixcam/config.json`（若不存在可调用 `RescueVisionConfig().save(Path("maixcam/config.json"))` 生成）中快速核对：
1. `near_drop_roi`（杆前防浅蓝/冲突块区，实拍校准 `[24, 0, 256, 66]`）与 `near_corral_roi`（围框内腔区，实拍校准 `[30, 108, 236, 116]`）：在低头 `1000 µs` 视角下以白色前横杆及杆底缝隙为界分为上下两段；触屏预览与 PC 控制台在低头态下仅显示这两个功能框（隐藏废弃 `SWEEP` 与截断区中线）。
2. `material_half_on_left_red` / `material_half_on_left_blue`：核对本场红蓝安全区中“物资区/伤员区”的左右分布。
3. `zone_inside_sat_th`（默认 `0.25`）：同帧白地自适应 RGB 安全区判内饱和度阈值，通常无需现场标定；若场地白布严重反光/偏色，可通过 PC 控制台在 `0.15..0.35` 间微调或设为 `0.0` 退回纯 YOLO 2D 内缩。
