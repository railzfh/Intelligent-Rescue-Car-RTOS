# MaixCAM 触屏版视觉与选边程序（支持 YOLO11n + 轻量 LAB 混合模式）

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

## 2. 视觉后端模式（混合 YOLO 优先，一键回退 LAB）

在 `maixcam/config.json` 或赛前触屏右下角 `VIS:*` 按钮中可切换 3 种模式（发车锁定后禁止修改）：

| 模式 | 职责分工 | 适用场景 |
| --- | --- | --- |
| `hybrid`（默认推荐） | **YOLO NPU** 检绿/黑/橘/浅蓝块（`v4` 7 类模型中 `cyan` 覆盖天蓝与靛蓝两种块）、红/蓝安全区、`blackbar` 20 mm 中线分隔条与对手车；**轻量 LAB** 在 `blackbar` 漏检或切回旧 6 类模型时回退精修 20 mm 黑色分隔条，提取前缘紫坡条，并在低头近视 ROI 内保留 **LAB 浅蓝危险块兜底**（`hybrid_lab_unknown_backup` 默认 `false` 可按需开启） | 陌生赛场光照、黑块阴影干扰、同色物块贴合计数 |
| `yolo` | YOLO 主检 + LAB 红/蓝区与紫坡（关闭近视 LAB 浅蓝/未知兜底） | 赛场地板反光严重、LAB 浅蓝/地板误报偏高时 |
| `lab` | 原始纯 LAB 流程（`extract_blobs_from_maix_image`） | 未部署模型或比赛现场物块外观与训练集偏差较大时的 3 分钟紧急回退 |

> 若未找到 `yolo_model_path`（默认 `/root/models/rescue_yolo11n.mud`，当前 `config.json` 指向 `/root/models/model_13000.mud`）且 `yolo_fallback_to_lab=true`，程序会自动安全回退至 `LAB(FB)` 并在触屏 HUD 琥珀色提示。

### 2.1 5 类与 6/7 类（含安全区 / `blackbar`）YOLO 表面模式

`config.json` 中的 `yolo_use_lab_surfaces` 控制红/蓝安全区与紫色斜坡的提取方式：

- **`yolo_use_lab_surfaces: true`（5 类纯物块/对手模型）**：YOLO 负责绿/黑/橘/浅蓝块与对手车，红/蓝安全区与紫坡全部由整帧 LAB 提取。
- **`yolo_use_lab_surfaces: false`（当前 `config.json` 默认，适配 7 类 `v4` 含 `red_zone` / `blue_zone` / `blackbar` 模型，向后兼容旧 6 类 `model_12344.mud`）**：
  - 保留 YOLO 输出的整框安全区，通过 `refine_yolo_zone_with_lab()` 定位 `20 mm` 黑色分隔条 `divider_x`（**优先**取中心落在安全区内、面积包含率 `>= 0.7` 且置信度最高的 YOLO `blackbar` 框中心并裁剪至 `[8%, 92%]`，阈值 `yolo_blackbar_conf_th` 默认 `0.35` 且不参与物块跨类冲突；未检出或使用旧 6 类模型时回退 LAB 找左右色块间隙/中部竖直黑条，再回退 `home.cx`），并继续在区域底缘 `20%~80%` 宽度内提取前向紫色斜坡条。
  - **绝不对已由 YOLO 模型覆盖的安全区类别回退到整帧 LAB**，避免场地外红墙、蓝凳等误触发虚假安全区；仅对模型未包含的表面类别（例如 6/7 类模型中未训练的 `purple_ramp`）按需调用 LAB。
  - **远视安全区物块屏蔽**：`_collect_safe_zone_regions()` 收集红/蓝安全区及关联紫坡区域，`_select_best_target()` 按物块底边接地点 `(cx, y2)` 过滤已送达安全区内的物块，防止卸货后回头复抓；安全区前方的场中物块不会被误过滤。
  - 近视围框/扫杆保留轻量检查（当前 `config.json` 开启 `hybrid_lab_cyan_backup: true`、关闭 `hybrid_lab_unknown_backup: false`）。`far_lane_roi` / `far_lane_min_pixels` 当前仅保留在配置校验中，尚未接入远视推理流程。

纯 LAB 或模型缺失回退时，如果四边紫框连成一块，只有垫子下缘实测到连续紫色横条才认作前坡。仅剩左右侧边不会授权卸货；两块垫子间形状完整的黑色分隔条不算货物，超出分隔条的附着物仍按障碍处理。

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

右侧触屏按钮：
- `RED` / `BLUE`：选择本轮红/蓝方（DM-MC02 板载 WS2812 同步回显队色）。
- `Z1`~`Z4`：选择抽签出发区。
- `MODE`（`MATCH` / `BENCH 1M`）：切换正式比赛模式与原版 1 m 直行台架测试模式。
- `LOAD:1..3`：首单解锁后每趟物资混运上限（默认 `1`，稳定后再开 `2` 或 `3`）。
- `GATE` / `PITCH`：仅在 `BENCH 1M` 未发车时生效，用于台架核验前杆开合和相机远/近俯仰端点。
- `VIS:HYB` / `VIS:YOLO` / `VIS:LAB`：赛前切换视觉后端（若模型缺失会显示 `VIS:LAB(FB)`）。

裁判发令后按下 DM-MC02 实体按键 `PA15`，MC02 锁定配置并启动比赛，触屏按钮随之自动锁定。完整通信协议与故障码排查见 [docs/protocol-v1.md](../docs/protocol-v1.md) 与 [docs/calibration-and-bringup.md](../docs/calibration-and-bringup.md)。

### 3.1 PC 端图形化控制与抓图分析（直连 / SSH 隧道 / 自动发现）

`maixcam/main.py` 默认启动零依赖轻量 HTTP 调试服务 [debug_server.py](debug_server.py)（HTTP 调试端口默认 `8765`，并非 SSH 的 `22` 端口；同时监听 `UDP 8766` 响应局域网自动发现，并在未发车 `SETUP` 状态下于触屏左下角动态显示本机 `IP:8765`；平时不抓图零 JPEG 编码开销；发车 `LOCKED` 后自动只读并强制将补光灯复位为 `AUTO`）。在 PC 端直接运行（无需带 `--host` 参数）：

```bash
python tools/maixcam_gui.py
```

功能要点：
- **自动获取 IP 与连接方式**：打开后自动向局域网广播发现 MaixCAM 并填入 IP（也可直接在界面输入框手动填写 IP 或 `IP:端口`）；支持局域网 / 热点 / USB 虚拟网卡直连 `IP:8765`，或切至 **SSH 隧道**（经 SSH `22` 端口将远端 `8765` 转发到本地 `127.0.0.1:8765`，支持后台免密或弹出终端输一次密码 `root`，并自动绕过 Windows 系统代理）。
- **帧对齐抓图与策略分析**：单帧抓拍 / `0.5~5 Hz` 连拍同步拉取与检测框严格对齐的 `raw.jpg` 与完整 `meta.json`（含 `blobs`、`vision_state`、`telemetry`、围框计数、安全区中线与解码后的全部标志位），鼠标悬停实时显示像素 `(x, y)` 对应水平偏角，支持保存至 `build/maixcam_snaps/` 并离线重新加载复盘。
- **远程赛前/台架控制**：不改 STM32 固件即可远程切队色/出发区/模式/`LOAD:1~3`/`VIS` 后端，在 `BENCH 1M` 下远程控制前杆开合、相机俯仰、手动测试补光灯（`AUTO/ON/OFF`）及在线微调 `config.json` 关键参数。

## 4. YOLO11n 数据采集、训练与 INT8 量化部署流程

### 4.1 在 MaixCAM 上采集实景数据

仓库提供两种等价启动方式：

```bash
# 方式 A：项目内启动（读取 config.json 分辨率作为近视尺寸，转调 capture_standalone.py）
python3 -m maixcam.capture_dataset

# 方式 B：单文件零依赖启动（可直接上传至 MaixVision 单独运行，无需拷贝其他 .py 文件）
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
  - `"vision_backend": "hybrid"`, `"yolo_arch": "yolo11"`, `"yolo_model_path": "/root/models/model_13000.mud"`（按实际部署文件名填写）
  - `"yolo_dual_buff": true`（当前实机默认开启以提升帧率，`main.py` 自动将俯仰/开合杆到位排空深度 `+1` 并用上一帧图像对齐 LAB 与光流；如需严格单帧延迟可改为 `false`）。

## 5. 赛场 3 分钟调试标定

在 `maixcam/config.json`（若不存在可调用 `RescueVisionConfig().save(Path("maixcam/config.json"))` 生成）中快速核对：
1. `lab_thresholds`：混合模式下重点只需核对 **`red_zone`、`blue_zone`、`purple_ramp`**（以及近视兜底的 `cyan` 与 `arena_floor_lab`）；纯 `lab` 回退时才需全量标定。
2. `near_drop_roi`（杆前防浅蓝区，实拍校准 `[24, 0, 256, 66]`）与 `near_corral_roi`（围框内腔区，实拍校准 `[30, 108, 236, 116]`）：在低头 `1000 µs` 视角下以白色前横杆及杆底缝隙为界分为上下两段；触屏预览与 PC 控制台在低头态下仅显示这两个功能框（隐藏废弃 `SWEEP` 与截断区中线）。
3. `material_half_on_left_red` / `material_half_on_left_blue`：核对本场红蓝安全区中“物资区/伤员区”的左右分布。
