"""Lightweight on-device HTTP debug, snapshot, and remote-control server for MaixCAM.

Designed for zero external dependencies (Python stdlib only) and near-zero runtime
overhead on the vision loop:
  - Normal frames only swap an in-memory metadata dict reference (< 0.05 ms).
  - JPEG compression runs ONLY on demand when a PC client calls ``GET /api/snapshot``,
    capturing the exact ``aligned_img`` synchronized with ``blobs`` and ``vision_state``.
  - Mutating commands (``POST /api/control``, ``POST /api/config``) are queued and
    applied synchronously on the main loop, and rejected with HTTP 409 once DM-MC02
    asserts ``TEL_FLAG_CONFIG_LOCKED``.
"""
from __future__ import annotations

import base64
from dataclasses import asdict, dataclass, field
from http.server import BaseHTTPRequestHandler, HTTPServer, ThreadingHTTPServer
import json
import os
from pathlib import Path
import socket
import struct
import tempfile
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple
from urllib.parse import parse_qs, urlparse

try:
    import fcntl
except ImportError:  # Windows host tests
    fcntl = None  # type: ignore[assignment]

from .config import RescueVisionConfig
from .protocol import (
    FAULT_FLAG_BATTERY,
    FAULT_FLAG_CAN_TX,
    FAULT_FLAG_IMU_TIMEOUT,
    FAULT_FLAG_MOTOR_TIMEOUT,
    FAULT_FLAG_SERVO,
    FAULT_FLAG_UART_RX,
    FAULT_FLAG_VISION_TIMEOUT,
    MODE_BENCH_STRAIGHT,
    TEAM_BLUE,
    TEAM_RED,
    TEL_FLAG_BATTERY_OK,
    TEL_FLAG_CAMERA_NEAR,
    TEL_FLAG_CAMERA_SETTLED,
    TEL_FLAG_CARRYING_CASUALTY,
    TEL_FLAG_CONFIG_LOCKED,
    TEL_FLAG_DROP_PUSHING,
    TEL_FLAG_FIRST_GREEN_UNLOCKED,
    TEL_FLAG_GATE_CLOSED,
    TEL_FLAG_GATE_SETTLED,
    TEL_FLAG_IMU_OK,
    TEL_FLAG_LINK_ALIVE,
    TEL_FLAG_MOTORS_OK,
    TEL_FLAG_SETTLE_GEN_MASK,
    TEL_FLAG_SETTLE_GEN_SHIFT,
    TEL_FLAG_STALLED,
    TEL_FLAG_VISION_FRESH,
    Telemetry,
    VIS_FLAG_CORRAL_SAFE,
    VIS_FLAG_DROP_CONFIRMED,
    VIS_FLAG_DROP_PATH_CLEAR,
    VIS_FLAG_HOME_HALF_MATCH,
    VIS_FLAG_HOME_PLANNED,
    VIS_FLAG_HOME_RAW_RIGHT,
    VIS_FLAG_HOME_VALID,
    VIS_FLAG_MOTION_STALLED,
    VIS_FLAG_OPPONENT_NEAR,
    VIS_FLAG_OPPONENT_ZONE_NEAR,
    VIS_FLAG_RAMP_VISIBLE,
    VIS_FLAG_REAR_CLEAR,
    VIS_FLAG_SETTLE_GEN_MASK,
    VIS_FLAG_SETTLE_GEN_SHIFT,
    VIS_FLAG_SWEEP_CLEAR,
    VIS_FLAG_TARGET_HOOK_NEEDED,
    VIS_FLAG_TARGET_VALID,
    VisionState,
)
from .ui import MISSION_STATE_NAMES

_VIEW_NAMES = {0: "TR", 1: "FAR", 2: "NEAR"}
_TARGET_NAMES = {0: "NONE", 1: "GREEN", 2: "BLACK", 3: "ORANGE", 4: "CYAN"}
_TEAM_NAMES = {0: "UNSET", TEAM_RED: "RED", TEAM_BLUE: "BLUE"}
_MAX_POST_BYTES = 65536
_STEP_HISTORY_CAPACITY = 1000
_TEL_RING_CAPACITY = 400
_EVENT_SNAP_CAPACITY = 24
_EVENT_SNAP_COOLDOWN_S = 1.5
_EVENT_SNAP_MAX_RETURN = 4
_ACTIVE_MATCH_STATES = frozenset(range(2, 13))
_DROP_PRECHECK_ACTIVE_STEPS = frozenset({32, 33, 34, 35})

DRIVE_ACTION_NAMES: Dict[int, str] = {
    0: "IDLE",
    1: "KEEP",
    2: "VELOCITY",
    3: "DISTANCE",
    4: "TURN",
    5: "SOFT_STOP",
    6: "E_STOP",
    7: "BENCH_1M",
}

DROP_RECOVERY_NAMES: Dict[int, str] = {
    0: "NORMAL",
    1: "REPUSH",
    2: "REPOSITION",
    3: "RELOCATE",
}

# Maps Enum_Mission_Step_Code -> (code_name, cpp_func, zh_desc)
MISSION_STEP_META: Dict[int, Tuple[str, str, str]] = {
    0: ("NONE", "Update", "未初始化 / 等待首帧遥测"),
    1: ("HOLD_STANDSTILL_GATE", "Update [StandstillGate]", "倒车停稳硬件联锁等待"),
    2: ("HOLD_VISION_STALE", "Update [VisionStale]", "视觉断流/超时安全停轮"),
    3: ("PRE_BENCH_IDLE", "Step_Pre_Match", "赛前台架待命 (BENCH 1M)"),
    4: ("PRE_WAIT_SERVO", "Step_Pre_Match", "赛前等待开杆/平视舵机到位"),
    5: ("PRE_WAIT_FAR_FRAME", "Step_Pre_Match", "赛前等待到位后新 FAR 视觉帧"),
    6: ("PRE_WAIT_TEAM", "Step_Pre_Match", "赛前等待选择红/蓝队色"),
    7: ("PRE_READY", "Step_Pre_Match", "赛前就绪，等待 PA15 发车"),
    8: ("BENCH_RUNNING", "Update [Bench]", "台架 1m 定距直行运行中"),
    9: ("LAUNCH_CROSSING", "Step_Launch_Cross_Bumps", "发车越减速带直行中"),
    10: ("SEARCH_WAIT_FAR", "Step_Search_Target", "寻物：等待平视 FAR 到位"),
    11: ("SEARCH_SCAN", "Step_Search_Target", "寻物：原地旋转扫描目标"),
    12: ("APPROACH_WAIT_FAR", "Step_Approach_Target", "逼近物块：等待平视 FAR"),
    13: ("APPROACH_LOST_HOLD", "Step_Approach_Target", "逼近物块：短时丢帧停稳保持"),
    14: ("APPROACH_ALIGN", "Step_Approach_Target", "逼近物块：原地居中对准目标"),
    15: ("APPROACH_ADVANCE", "Step_Approach_Target", "逼近物块：动态俯仰追踪前进"),
    16: ("INSPECT_CREEP", "Step_Inspect_Corral [Sub 0]", "吞块核验：低头开杆补走 8cm"),
    17: ("INSPECT_WAIT_SETTLE", "Step_Inspect_Corral [Sub 1]", "吞块核验：等停稳/闭杆/低头到位"),
    18: ("INSPECT_WAIT_NEAR", "Step_Inspect_Corral [Sub 1]", "吞块核验：等近视 NEAR 有效帧"),
    19: ("INSPECT_CONFIRM", "Step_Inspect_Corral [Sub 1]", "吞块核验：连续 3 帧核验围框"),
    20: ("SEPARATE_OPEN_WAIT", "Step_Back_Out_Separate [Sub 0]", "分离退避：等停稳与抬杆到位"),
    21: ("SEPARATE_BACKOUT", "Step_Back_Out_Separate [Sub 1]", "分离退避：开杆右后弯退脱钩并清盲区"),
    22: ("SEPARATE_STANDSTILL", "Step_Back_Out_Separate [Sub 2]", "分离退避：倒车后停稳等待"),
    23: ("SEPARATE_TURN", "Step_Back_Out_Separate [Sub 3]", "分离退避：偏角转向重进"),
    24: ("FIND_HOME_WAIT_FAR", "Step_Find_Home", "寻安全区：等待平视 FAR 到位"),
    25: ("FIND_HOME_SCAN", "Step_Find_Home", "寻安全区：闭杆原地扫描"),
    26: ("APPROACH_HOME_WAIT_FAR", "Step_Approach_Home", "逼近安全区：等待平视 FAR"),
    27: ("APPROACH_HOME_LOST_HOLD", "Step_Approach_Home", "逼近安全区：短时丢帧保持"),
    28: ("APPROACH_HOME_ALIGN", "Step_Approach_Home", "逼近安全区：对准半区/跑道拉正"),
    29: ("APPROACH_HOME_ADVANCE", "Step_Approach_Home", "逼近安全区：带货进近至坡前线"),
    30: ("DROP_PRECHECK_WAIT", "Step_Drop_Open_And_Push [Sub 0]", "冲坡复核：等停稳/闭杆/低头到位"),
    31: ("DROP_PRECHECK_WAIT_NEAR", "Step_Drop_Open_And_Push [Sub 0]", "冲坡复核：等近视 NEAR 有效帧"),
    32: ("DROP_PRECHECK_VERIFY", "Step_Drop_Open_And_Push [Sub 0]", "冲坡复核：连续 3 帧核验框内与框前"),
    33: ("DROP_PRECHECK_BLOCKED", "Step_Drop_Open_And_Push [Sub 0]", "冲坡复核：框前受阻计数（拟绕角）"),
    34: ("DROP_PRECHECK_EMPTY", "Step_Drop_Open_And_Push [Sub 0]", "冲坡复核：疑似空框计数"),
    35: ("DROP_PRECHECK_EXCESS", "Step_Drop_Open_And_Push [Sub 0]", "冲坡复核：疑似超量/混装计数"),
    36: ("DROP_PUSHING", "Step_Drop_Open_And_Push [Sub 2]", "闭杆冲坡：直线推 0.40m 上紫坡"),
    37: ("DROP_OPEN_WAIT", "Step_Drop_Backout_Verify [Sub 0]", "卸货脱离：停稳并等抬杆 2100us 到位"),
    38: ("DROP_BACKOUT", "Step_Drop_Backout_Verify [Sub 1]", "卸货脱离：开杆直线倒车 0.35m"),
    39: ("DROP_VERIFY_WAIT", "Step_Drop_Backout_Verify [Sub 2]", "卸货核验：等停稳/抬杆/平视 FAR"),
    40: ("DROP_VERIFY_CLEAR", "Step_Drop_Backout_Verify [Sub 2]", "卸货核验：平视确认无残留计数"),
    41: ("DROP_VERIFY_RESIDUAL", "Step_Drop_Backout_Verify [Sub 2]", "卸货核验：检出坡脚残留计数"),
    42: ("DROP_TURN_AWAY", "Step_Drop_Backout_Verify [Sub 3]", "卸货完成：原地掉头 150° 离场"),
    43: ("ESCAPE_STOP_WAIT", "Step_Escape_Recovery [Sub 3]", "脱困/绕行：先急停等待车体停稳"),
    44: ("ESCAPE_REVERSE", "Step_Escape_Recovery [Sub 0]", "脱困/绕行：摆退或闭杆直退中"),
    45: ("ESCAPE_STANDSTILL", "Step_Escape_Recovery [Sub 1]", "脱困/绕行：倒退后停稳等待"),
    46: ("ESCAPE_TURN", "Step_Escape_Recovery [Sub 2]", "脱困/绕行：原地转向中"),
    47: ("ESCAPE_DETOUR_ARC", "Step_Escape_Recovery [Sub 4]", "闭杆弧线绕角：平滑圆弧绕近中"),
    48: ("ESCAPE_REPOS_FWD", "Step_Escape_Recovery [Sub 5]", "换角复推：闭杆偏角直行移出死角"),
    49: ("MATCH_FINISHED", "Step_Terminal_State", "比赛结束（停机，按 PA15 可重来）"),
    50: ("FAULT_STOP", "Step_Terminal_State", "故障锁停（硬件正常后按 PA15 可恢复）"),
    51: ("INSPECT_HOOK_SEAT", "Step_Inspect_Corral [Sub 2]", "左钩提取：顺时针轻偏压实进左钩槽"),
    52: ("INSPECT_HOOK_PULL", "Step_Inspect_Corral [Sub 3]", "左钩提取：带钩后退右转拉离并监测右杆净空"),
    53: ("INSPECT_HOOK_STOP", "Step_Inspect_Corral [Sub 4]", "左钩提取：拉离成功，停稳后再落杆复核"),
    54: ("SEPARATE_SWEEP_CLOSE", "Step_Back_Out_Separate [Sub 4]", "闭框左扫：停稳落杆准备拨散密集堆"),
    55: ("SEPARATE_SWEEP_TURN", "Step_Back_Out_Separate [Sub 5]", "闭框左扫：左侧固定杆向左旋转拨散外缘物块"),
    56: ("SEPARATE_SWEEP_RETREAT", "Step_Back_Out_Separate [Sub 6]", "闭框左扫：抬杆右后退位回看拨出单块"),
    57: ("SEPARATE_SWEEP_STANDSTILL", "Step_Back_Out_Separate [Sub 7]", "闭框左扫：退位刹停确认"),
}


def describe_mission_step(step_code: int, mission_state: int = 0, sub_phase: int = 0) -> Tuple[str, str, str]:
    """Return (code_name, cpp_func, zh_desc) for a telemetry mission_step_code."""
    entry = MISSION_STEP_META.get(int(step_code))
    if entry is not None:
        return entry
    state_name = MISSION_STATE_NAMES.get(int(mission_state), f"S{mission_state}")
    return (f"STEP_{int(step_code)}", f"{state_name} [Sub {int(sub_phase)}]", f"状态 {state_name} 子阶段 {int(sub_phase)}")

DISCOVERY_UDP_PORT = 8766
DISCOVERY_PROBE = b"MAIXCAM_RESCUE_DISCOVER_V1"


def _iface_priority(name: str) -> int:
    lower = name.lower()
    if lower.startswith(("wlan", "wl", "wifi")):
        return 0
    if lower.startswith(("usb", "rndis", "ncm")):
        return 1
    if lower.startswith(("eth", "en")):
        return 2
    return 3


def detect_local_ipv4s() -> List[str]:
    """Return active non-loopback IPv4 addresses (WiFi/USB/Ethernet prioritized, zero deps)."""
    found: List[Tuple[int, str]] = []
    seen: set[str] = set()

    def _add(ip: str, prio: int) -> None:
        if not ip or ip.startswith("127.") or ip == "0.0.0.0" or ip in seen:
            return
        seen.add(ip)
        # Demote link-local 169.254.x.x below routable LAN addresses.
        eff_prio = prio + (10 if ip.startswith("169.254.") else 0)
        found.append((eff_prio, ip))

    # 1. Linux ioctl SIOCGIFADDR enumerates wlan0 / usb0 / eth0 even without a default gateway.
    if fcntl is not None and hasattr(socket, "if_nameindex"):
        siocgifaddr = 0x8915
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                for _idx, ifname in socket.if_nameindex():
                    if ifname == "lo":
                        continue
                    try:
                        req = struct.pack("256s", ifname.encode("utf-8")[:15])
                        res = fcntl.ioctl(sock.fileno(), siocgifaddr, req)
                        ip = socket.inet_ntoa(res[20:24])
                        _add(ip, _iface_priority(ifname))
                    except OSError:
                        continue
        except OSError:
            pass

    # 2. Primary route lookup (does not transmit any packet over the network).
    for probe_ip in ("8.8.8.8", "192.168.1.1", "10.0.0.1"):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.connect((probe_ip, 80))
                _add(sock.getsockname()[0], 1)
                break
        except OSError:
            continue

    # 3. Hostname lookup fallback only on non-Linux hosts without SIOCGIFADDR when nothing was found.
    #    On Linux (MaixCAM/musl), SIOCGIFADDR already enumerates interfaces and getaddrinfo(hostname)
    #    can block for seconds waiting on offline DNS timeouts.
    if fcntl is None and not found:
        try:
            for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
                _add(str(info[4][0]), 4)
        except OSError:
            pass

    found.sort(key=lambda item: item[0])
    return [ip for _prio, ip in found]

_VIS_FLAG_BITS = (
    (VIS_FLAG_TARGET_VALID, "TARGET_VALID"),
    (VIS_FLAG_HOME_VALID, "HOME_VALID"),
    (VIS_FLAG_HOME_HALF_MATCH, "HOME_HALF_MATCH"),
    (VIS_FLAG_RAMP_VISIBLE, "RAMP_VISIBLE"),
    (VIS_FLAG_CORRAL_SAFE, "CORRAL_SAFE"),
    (VIS_FLAG_SWEEP_CLEAR, "SWEEP_CLEAR"),
    (VIS_FLAG_DROP_CONFIRMED, "DROP_CONFIRMED"),
    (VIS_FLAG_OPPONENT_NEAR, "OPPONENT_NEAR"),
    (VIS_FLAG_OPPONENT_ZONE_NEAR, "OPPONENT_ZONE_NEAR"),
    (VIS_FLAG_REAR_CLEAR, "REAR_CLEAR"),
    (VIS_FLAG_TARGET_HOOK_NEEDED, "TARGET_HOOK_NEEDED"),
    (VIS_FLAG_DROP_PATH_CLEAR, "DROP_PATH_CLEAR"),
    (VIS_FLAG_HOME_PLANNED, "HOME_PLANNED"),
    (VIS_FLAG_HOME_RAW_RIGHT, "HOME_RAW_RIGHT"),
)

_TEL_FLAG_BITS = (
    (TEL_FLAG_CONFIG_LOCKED, "CONFIG_LOCKED"),
    (TEL_FLAG_BATTERY_OK, "BATTERY_OK"),
    (TEL_FLAG_IMU_OK, "IMU_OK"),
    (TEL_FLAG_MOTORS_OK, "MOTORS_OK"),
    (TEL_FLAG_VISION_FRESH, "VISION_FRESH"),
    (TEL_FLAG_FIRST_GREEN_UNLOCKED, "FIRST_GREEN_UNLOCKED"),
    (TEL_FLAG_GATE_CLOSED, "GATE_CLOSED"),
    (TEL_FLAG_GATE_SETTLED, "GATE_SETTLED"),
    (TEL_FLAG_CAMERA_NEAR, "CAMERA_NEAR"),
    (TEL_FLAG_CAMERA_SETTLED, "CAMERA_SETTLED"),
    (TEL_FLAG_STALLED, "STALLED"),
    (TEL_FLAG_LINK_ALIVE, "LINK_ALIVE"),
    (TEL_FLAG_CARRYING_CASUALTY, "CARRYING_CASUALTY"),
    (TEL_FLAG_DROP_PUSHING, "DROP_PUSHING"),
)

_FAULT_FLAG_BITS = (
    (FAULT_FLAG_BATTERY, "BATTERY"),
    (FAULT_FLAG_MOTOR_TIMEOUT, "MOTOR_TIMEOUT"),
    (FAULT_FLAG_IMU_TIMEOUT, "IMU_TIMEOUT"),
    (FAULT_FLAG_CAN_TX, "CAN_TX"),
    (FAULT_FLAG_VISION_TIMEOUT, "VISION_TIMEOUT"),
    (FAULT_FLAG_SERVO, "SERVO"),
    (FAULT_FLAG_UART_RX, "UART_RX"),
)

TUNABLE_CONFIG_KEYS = frozenset(
    {
        "opponent_near_y",
        "opponent_zone_near_y",
        "material_half_on_left_red",
        "material_half_on_left_blue",
        "half_match_margin_px",
        "corral_align_half_w_px",
        "ramp_home_max_gap_px",
        "zone_inside_sat_th",
        "ground_planner_enabled",
        "ground_hazard_inflate_cm",
        "ground_block_inflate_cm",
        "ground_standoff_cm",
        "ground_lookahead_cm",
        "near_corral_roi",
        "near_sweep_roi",
        "near_drop_roi",
        "yolo_conf_th",
        "yolo_hazard_conf_th",
        "yolo_opponent_conf_th",
        "yolo_surface_conf_th",
        "yolo_blackbar_conf_th",
        "yolo_iou_th",
        "fill_light_on_near",
    }
)


def decode_flag_names(mask: int, table: Sequence[Tuple[int, str]]) -> List[str]:
    return [name for bit, name in table if mask & bit]


def encode_image_jpeg(img: Any, quality: int = 82) -> bytes:
    """Convert a MaixPy ``image.Image`` (or test stub) to JPEG bytes in memory."""
    q = max(20, min(95, int(quality)))
    to_jpeg = getattr(img, "to_jpeg", None)
    if callable(to_jpeg):
        try:
            encoded = to_jpeg(quality=q)
        except TypeError:
            encoded = to_jpeg()
        if isinstance(encoded, (bytes, bytearray)):
            return bytes(encoded)
        to_bytes = getattr(encoded, "to_bytes", None)
        if callable(to_bytes):
            return bytes(to_bytes())

    save_fn = getattr(img, "save", None)
    if callable(save_fn):
        tmp_path: Optional[str] = None
        try:
            fd, tmp_path = tempfile.mkstemp(prefix="maixcam_snap_", suffix=".jpg")
            os.close(fd)
            try:
                save_fn(tmp_path, quality=q)
            except TypeError:
                save_fn(tmp_path)
            return Path(tmp_path).read_bytes()
        except Exception:
            return b""
        finally:
            if tmp_path:
                try:
                    os.unlink(tmp_path)
                except OSError:
                    pass
    return b""


def _empty_vision_summary() -> Dict[str, Any]:
    return {
        "vis_seq": 0,
        "vis_view": "TR",
        "target_type": 0,
        "corral_g": 0,
        "corral_b": 0,
        "corral_o": 0,
        "corral_c": 0,
        "corral_u": 0,
        "home_err_mrad": 0,
        "raw_home_err_mrad": 0,
        "home_bottom_y": 0,
        "target_err_mrad": 0,
        "target_bottom_y": 0,
        "vis_flags": 0,
        "plan_mode": "",
    }


def build_vision_summary(
    vision_state: Any,
    ground_plan: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Build a compact dict summarizing vision decision context for step/telemetry logs."""
    if vision_state is None:
        return _empty_vision_summary()
    if isinstance(vision_state, dict):
        vis_seq = int(vision_state.get("frame_seq", 0) or 0)
        cam_view = int(vision_state.get("camera_view", 0) or 0)
        vis_view = str(vision_state.get("camera_view_name") or _VIEW_NAMES.get(cam_view, str(cam_view)))
        target_type = int(vision_state.get("target_type", 0) or 0)
        corral_g = int(vision_state.get("corral_green_cnt", 0) or 0)
        corral_b = int(vision_state.get("corral_black_cnt", 0) or 0)
        corral_o = int(vision_state.get("corral_orange_cnt", 0) or 0)
        corral_c = int(vision_state.get("corral_cyan_cnt", 0) or 0)
        corral_u = int(vision_state.get("corral_unknown_cnt", 0) or 0)
        home_err = int(vision_state.get("home_err_x_mrad", 0) or 0)
        home_y2 = int(vision_state.get("home_bottom_y", 0) or 0)
        target_err = int(vision_state.get("target_err_x_mrad", 0) or 0)
        target_y2 = int(vision_state.get("target_bottom_y", 0) or 0)
        vis_flags = int(vision_state.get("flags", 0) or 0)
    else:
        vis_seq = int(vision_state.frame_seq)
        vis_view = _VIEW_NAMES.get(int(vision_state.camera_view), str(vision_state.camera_view))
        target_type = int(vision_state.target_type)
        corral_g = int(vision_state.corral_green_cnt)
        corral_b = int(vision_state.corral_black_cnt)
        corral_o = int(vision_state.corral_orange_cnt)
        corral_c = int(vision_state.corral_cyan_cnt)
        corral_u = int(vision_state.corral_unknown_cnt)
        home_err = int(vision_state.home_err_x_mrad)
        home_y2 = int(vision_state.home_bottom_y)
        target_err = int(vision_state.target_err_x_mrad)
        target_y2 = int(vision_state.target_bottom_y)
        vis_flags = int(vision_state.flags)

    raw_home_err = home_err
    plan_mode = ""
    if isinstance(ground_plan, dict):
        if ground_plan.get("raw_home_err_mrad") is not None:
            try:
                raw_home_err = int(ground_plan["raw_home_err_mrad"])
            except (TypeError, ValueError):
                raw_home_err = home_err
        plan_mode = str(ground_plan.get("mode") or "")

    return {
        "vis_seq": vis_seq,
        "vis_view": vis_view,
        "target_type": target_type,
        "corral_g": corral_g,
        "corral_b": corral_b,
        "corral_o": corral_o,
        "corral_c": corral_c,
        "corral_u": corral_u,
        "home_err_mrad": home_err,
        "raw_home_err_mrad": raw_home_err,
        "home_bottom_y": home_y2,
        "target_err_mrad": target_err,
        "target_bottom_y": target_y2,
        "vis_flags": vis_flags,
        "plan_mode": plan_mode,
    }


def detect_anomaly_event_reason(
    *,
    config_locked: bool,
    mission_state: int,
    step_code: int,
    corral_cyan_cnt: int,
    prev_state: int,
    prev_step_code: int,
) -> Optional[str]:
    """Return a short event tag when an active match hits an anomaly worth preserving as raw JPEG."""
    if not config_locked or int(mission_state) not in _ACTIVE_MATCH_STATES:
        return None
    if int(corral_cyan_cnt) > 0:
        return "corral_cyan"
    if int(mission_state) == 6 and int(prev_state) != 6:
        return "enter_separate"
    if int(mission_state) == 12 and int(prev_state) != 12:
        return "enter_escape"
    if int(step_code) in _DROP_PRECHECK_ACTIVE_STEPS and int(prev_step_code) not in _DROP_PRECHECK_ACTIVE_STEPS:
        return "drop_precheck"
    if int(step_code) == 41 and int(prev_step_code) != 41:
        return "drop_residual"
    return None


def serialize_frame_meta(
    *,
    uptime_ms: int,
    fps: float,
    backend_tag: str,
    link_tag: str,
    serial_device: str,
    cfg: RescueVisionConfig,
    telemetry: Telemetry,
    vision_state: VisionState,
    blobs: Sequence[Any],
    ui: Any,
    light_mode: str,
    light_on: bool,
    light_available: bool,
    processor: Any = None,
    infer_ms: Optional[float] = None,
    loop_ms: Optional[float] = None,
    tel_age_ms: Optional[int] = None,
) -> Dict[str, Any]:
    """Build a JSON-serializable snapshot of detections, vision output, telemetry, and UI."""
    blob_items: List[Dict[str, Any]] = []
    drop_roi = cfg.near_drop_roi
    for idx, b in enumerate(blobs):
        est_bearing = processor.bearing_mrad(b.cx) if processor is not None else None
        in_drop = (
            int(b.x) < drop_roi[0] + drop_roi[2]
            and int(b.x2) > drop_roi[0]
            and int(b.y) < drop_roi[1] + drop_roi[3]
            and int(b.y2) > drop_roi[1]
        )
        blob_items.append(
            {
                "index": idx,
                "label": b.label,
                "x": int(b.x),
                "y": int(b.y),
                "w": int(b.w),
                "h": int(b.h),
                "x2": int(b.x2),
                "y2": int(b.y2),
                "cx": round(float(b.cx), 2),
                "cy": round(float(b.cy), 2),
                "pixels": int(b.pixels),
                "density": round(float(b.density), 3),
                "from_yolo": bool(b.from_yolo),
                "score": round(float(b.score), 4) if b.score is not None else None,
                "divider_x": round(float(b.divider_x), 2) if b.divider_x is not None else None,
                "in_corral": b.in_corral,
                "in_sweep": b.in_sweep,
                "in_drop": in_drop,
                "bearing_mrad": est_bearing,
            }
        )
    front_cyan_cnt = sum(1 for item in blob_items if item["label"] == "cyan" and item["in_drop"])

    tel_flags = int(telemetry.status_flags)
    vis_flags = int(vision_state.flags)
    fault_flags = int(telemetry.fault_flags)
    step_code = int(telemetry.mission_step_code)
    sub_phase = int(telemetry.mission_sub_phase)
    step_name, step_func, step_desc = describe_mission_step(step_code, telemetry.mission_state, sub_phase)
    drive_action = int(telemetry.drive_action)
    drop_recovery_mode = int(telemetry.drop_recovery_mode)
    return {
        "schema_version": 1,
        "timestamp_s": round(time.time(), 3),
        "uptime_ms": int(uptime_ms),
        "fps": round(float(fps), 2),
        "timing": {
            "infer_ms": round(float(infer_ms), 2) if infer_ms is not None else None,
            "loop_ms": round(float(loop_ms), 2) if loop_ms is not None else None,
            "tel_age_ms": int(tel_age_ms) if tel_age_ms is not None else None,
        },
        "backend": backend_tag,
        "link": {
            "tag": link_tag,
            "device": serial_device,
        },
        "light": {
            "mode": light_mode,
            "is_on": bool(light_on),
            "available": bool(light_available),
            "auto_on_near": bool(cfg.fill_light_on_near),
            "pin": cfg.fill_light_pin,
            "gpio": cfg.fill_light_gpio,
        },
        "camera": {
            "width": int(cfg.frame_width),
            "height": int(cfg.frame_height),
            "hfov_deg": float(cfg.camera_hfov_deg),
            "near_corral_roi": list(cfg.near_corral_roi),
            "near_sweep_roi": list(cfg.near_sweep_roi),
            "near_drop_roi": list(cfg.near_drop_roi),
            "zone_inside_sat_th": float(cfg.zone_inside_sat_th),
            "material_half_on_left_red": bool(cfg.material_half_on_left_red),
            "material_half_on_left_blue": bool(cfg.material_half_on_left_blue),
        },
        "telemetry": {
            "uptime_ms": int(telemetry.uptime_ms),
            "match_elapsed_ms": int(telemetry.match_elapsed_ms),
            "mission_state": int(telemetry.mission_state),
            "mission_state_name": MISSION_STATE_NAMES.get(
                telemetry.mission_state, f"S{telemetry.mission_state}"
            ),
            "mission_sub_phase": sub_phase,
            "mission_step_code": step_code,
            "mission_step_name": step_name,
            "mission_step_func": step_func,
            "mission_step_desc": step_desc,
            "drive_action": drive_action,
            "drive_action_name": DRIVE_ACTION_NAMES.get(drive_action, f"ACT_{drive_action}"),
            "step_progress": int(telemetry.step_progress),
            "drop_repush_count": int(telemetry.drop_repush_count),
            "drop_recovery_mode": drop_recovery_mode,
            "drop_recovery_mode_name": DROP_RECOVERY_NAMES.get(drop_recovery_mode, f"REC_{drop_recovery_mode}"),
            "pitch_target_us": int(telemetry.pitch_target_us),
            "team": int(telemetry.team),
            "team_name": _TEAM_NAMES.get(telemetry.team, str(telemetry.team)),
            "start_zone": int(telemetry.start_zone),
            "run_mode": int(telemetry.run_mode),
            "run_mode_name": "BENCH" if telemetry.run_mode == MODE_BENCH_STRAIGHT else "MATCH",
            "status_flags": tel_flags,
            "status_flag_names": decode_flag_names(tel_flags, _TEL_FLAG_BITS),
            "settle_gen": (tel_flags & TEL_FLAG_SETTLE_GEN_MASK) >> TEL_FLAG_SETTLE_GEN_SHIFT,
            "config_locked": bool(tel_flags & TEL_FLAG_CONFIG_LOCKED),
            "camera_near": bool(tel_flags & TEL_FLAG_CAMERA_NEAR),
            "camera_settled": bool(tel_flags & TEL_FLAG_CAMERA_SETTLED),
            "gate_closed": bool(tel_flags & TEL_FLAG_GATE_CLOSED),
            "gate_settled": bool(tel_flags & TEL_FLAG_GATE_SETTLED),
            "fault_flags": fault_flags,
            "fault_flag_names": decode_flag_names(fault_flags, _FAULT_FLAG_BITS),
            "battery_mv": int(telemetry.battery_mv),
            "battery_v": round(telemetry.battery_mv / 1000.0, 2),
            "yaw_cdeg": int(telemetry.yaw_cdeg),
            "yaw_deg": round(telemetry.yaw_cdeg / 100.0, 2),
            "vx_mm_s": int(telemetry.vx_mm_s),
            "omega_mrad_s": int(telemetry.omega_mrad_s),
            "cmd_vx_mm_s": int(telemetry.cmd_vx_mm_s),
            "cmd_omega_mrad_s": int(telemetry.cmd_omega_mrad_s),
            "imu_yaw_rate_mrad_s": int(telemetry.imu_yaw_rate_mrad_s),
            "max_motor_torque_mNm": int(telemetry.max_motor_torque_mNm),
            "stall_counter_ms": int(telemetry.stall_counter_ms),
            "delivered_green": int(telemetry.delivered_green),
            "delivered_black": int(telemetry.delivered_black),
            "delivered_orange": int(telemetry.delivered_orange),
            "max_materials_per_trip": int(telemetry.max_materials_per_trip),
        },
        "vision_state": {
            "frame_seq": int(vision_state.frame_seq),
            "camera_view": int(vision_state.camera_view),
            "camera_view_name": _VIEW_NAMES.get(vision_state.camera_view, str(vision_state.camera_view)),
            "target_type": int(vision_state.target_type),
            "target_type_name": _TARGET_NAMES.get(vision_state.target_type, str(vision_state.target_type)),
            "flags": vis_flags,
            "flag_names": decode_flag_names(vis_flags, _VIS_FLAG_BITS),
            "settle_gen": (vis_flags & VIS_FLAG_SETTLE_GEN_MASK) >> VIS_FLAG_SETTLE_GEN_SHIFT,
            "target_err_x_mrad": int(vision_state.target_err_x_mrad),
            "target_bottom_y": int(vision_state.target_bottom_y),
            "home_err_x_mrad": int(vision_state.home_err_x_mrad),
            "home_bottom_y": int(vision_state.home_bottom_y),
            "corral_green_cnt": int(vision_state.corral_green_cnt),
            "corral_black_cnt": int(vision_state.corral_black_cnt),
            "corral_orange_cnt": int(vision_state.corral_orange_cnt),
            "corral_cyan_cnt": int(vision_state.corral_cyan_cnt),
            "corral_unknown_cnt": int(vision_state.corral_unknown_cnt),
            "front_cyan_cnt": int(front_cyan_cnt),
            "front_path_cyan_clear": front_cyan_cnt == 0,
            "confidence": int(vision_state.confidence),
        },
        "ui": {
            "team": int(ui.config.team),
            "team_name": _TEAM_NAMES.get(ui.config.team, str(ui.config.team)),
            "start_zone": int(ui.config.start_zone),
            "run_mode": int(ui.config.run_mode),
            "run_mode_name": "BENCH" if ui.config.run_mode == MODE_BENCH_STRAIGHT else "MATCH",
            "max_materials_per_trip": int(ui.config.max_materials_per_trip),
            "vision_mode": str(ui.vision_mode),
            "bench_gate_closed": bool(ui.bench_gate_closed),
            "bench_camera_near": bool(ui.bench_camera_near),
        },
        "blobs": blob_items,
        "ground_plan": (
            processor.materialize_ground_plan_overlay()
            if hasattr(processor, "materialize_ground_plan_overlay")
            else getattr(processor, "last_ground_plan", None)
        ),
    }


_FLOAT_CONFIG_KEYS = frozenset(
    {
        "zone_inside_sat_th",
        "ground_hazard_inflate_cm",
        "ground_block_inflate_cm",
        "ground_standoff_cm",
        "ground_lookahead_cm",
        "yolo_conf_th",
        "yolo_hazard_conf_th",
        "yolo_opponent_conf_th",
        "yolo_surface_conf_th",
        "yolo_blackbar_conf_th",
        "yolo_iou_th",
    }
)


def apply_config_updates(
    cfg: RescueVisionConfig,
    updates: Dict[str, Any],
    *,
    save_path: Optional[Path] = None,
) -> Dict[str, Any]:
    """Validate and atomically apply tunable config updates, saving before mutating live config."""
    if not isinstance(updates, dict) or not updates:
        raise ValueError("updates must be a non-empty JSON object")
    unknown = [k for k in updates if k not in TUNABLE_CONFIG_KEYS]
    if unknown:
        raise ValueError(f"unsupported config keys: {', '.join(sorted(unknown))}")

    candidate = RescueVisionConfig(**asdict(cfg))
    for key, value in updates.items():
        setattr(candidate, key, list(value) if isinstance(value, tuple) else value)
    candidate.validate()
    for key in updates:
        if key in _FLOAT_CONFIG_KEYS:
            setattr(candidate, key, float(getattr(candidate, key)))

    if save_path is not None:
        candidate.save(save_path)

    applied: Dict[str, Any] = {}
    for key in updates:
        new_val = getattr(candidate, key)
        setattr(cfg, key, new_val)
        applied[key] = new_val
    return applied


@dataclass
class _PendingSnapshot:
    quality: int
    event: threading.Event = field(default_factory=threading.Event)
    meta: Optional[Dict[str, Any]] = None
    jpeg_bytes: bytes = b""
    error: Optional[str] = None


@dataclass
class PendingCommand:
    kind: str  # "control" or "config"
    payload: Dict[str, Any]
    event: threading.Event = field(default_factory=threading.Event)
    status_code: int = 200
    response: Dict[str, Any] = field(default_factory=dict)

    def resolve(self, status_code: int, response: Dict[str, Any]) -> None:
        self.status_code = int(status_code)
        self.response = dict(response)
        self.event.set()


class _QuietThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def server_bind(self) -> None:
        # Bypass HTTPServer.server_bind()'s socket.getfqdn() reverse-DNS lookup which stalls offline.
        HTTPServer.__bases__[0].server_bind(self)
        host, port = self.server_address[:2]
        self.server_name = str(host)
        self.server_port = int(port)


class MaixDebugServer:
    """Thread-safe HTTP server exposing frame snapshots and pre-match/bench control."""

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 8765,
        *,
        config_provider: Optional[Callable[[], Dict[str, Any]]] = None,
        request_timeout_s: float = 2.0,
        discovery_enabled: bool = True,
        discovery_port: int = DISCOVERY_UDP_PORT,
    ) -> None:
        self.host = host
        self.port = int(port)
        self.bound_port: int = 0
        self._discovery_enabled = bool(discovery_enabled)
        self._discovery_port = int(discovery_port)
        self.bound_discovery_port: int = 0
        self._config_provider = config_provider
        self._request_timeout_s = max(0.2, float(request_timeout_s))
        self._lock = threading.Lock()
        self._latest_meta: Optional[Dict[str, Any]] = None
        self._latest_vision_summary: Dict[str, Any] = _empty_vision_summary()
        self._step_history: List[Dict[str, Any]] = []
        self._step_seq: int = 0
        self._last_step_key: Optional[Tuple[int, int, int, int, int, int]] = None
        self._tel_ring: List[Dict[str, Any]] = []
        self._tel_seq: int = 0
        self._event_snaps: List[Dict[str, Any]] = []
        self._event_seq: int = 0
        self._event_last_ts: Dict[str, float] = {}
        self._event_prev_state: int = 0
        self._event_prev_step_code: int = 0
        self._snap_waiters: List[_PendingSnapshot] = []
        self._cmd_queue: List[PendingCommand] = []
        self._httpd: Optional[_QuietThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        self._disc_sock: Optional[socket.socket] = None
        self._disc_thread: Optional[threading.Thread] = None
        self._ip_thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._cached_ips: List[str] = []
        self._config_locked: bool = False
        self.running = False
        self.start_error: Optional[str] = None
        self.jpeg_encode_count = 0

    def set_config_locked(self, locked: bool) -> None:
        with self._lock:
            self._config_locked = bool(locked)

    def local_ips(self, refresh_interval_s: float = 5.0) -> List[str]:
        """Return cached non-loopback IPv4s without ever blocking the caller."""
        _ = refresh_interval_s
        with self._lock:
            return list(self._cached_ips)

    def display_address(self, refresh_interval_s: float = 5.0) -> str:
        """Return cached ``<ip>:<port>`` (or ``:<port>`` before first scan) without blocking."""
        if not self.running:
            return ""
        ips = self.local_ips(refresh_interval_s=refresh_interval_s)
        port = self.bound_port or self.port
        if ips:
            return f"{ips[0]}:{port}"
        return f":{port}"

    def _start_ip_refresh(self) -> None:
        def _loop() -> None:
            while self.running and not self._stop_event.is_set():
                with self._lock:
                    locked = self._config_locked
                if not locked:
                    ips: Optional[List[str]] = None
                    try:
                        ips = detect_local_ipv4s()
                    except Exception:
                        pass
                    if ips is not None:
                        with self._lock:
                            self._cached_ips = ips
                self._stop_event.wait(5.0)

        self._ip_thread = threading.Thread(target=_loop, name="maix-debug-ip", daemon=True)
        self._ip_thread.start()

    def _start_discovery(self) -> None:
        if not self._discovery_enabled:
            return
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", self._discovery_port))
            sock.settimeout(0.2)
        except OSError:
            return
        self._disc_sock = sock
        self.bound_discovery_port = int(sock.getsockname()[1])

        def _loop() -> None:
            hostname = socket.gethostname()
            while self.running:
                try:
                    data, addr = sock.recvfrom(256)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if data.strip() != DISCOVERY_PROBE:
                    continue
                reply = json.dumps(
                    {
                        "service": "maixcam_rescue",
                        "hostname": hostname,
                        "port": self.bound_port or self.port,
                        "ips": self.local_ips(refresh_interval_s=1.0),
                    },
                    ensure_ascii=False,
                ).encode("utf-8")
                try:
                    sock.sendto(reply, addr)
                except OSError:
                    pass

        self._disc_thread = threading.Thread(target=_loop, name="maix-debug-udp", daemon=True)
        self._disc_thread.start()

    def start(self) -> bool:
        if self.running:
            return True
        server_ref = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: Any) -> None:
                _ = (format, args)

            def _send_json(self, status_code: int, body: Dict[str, Any]) -> None:
                raw = json.dumps(body, ensure_ascii=False).encode("utf-8")
                self.send_response(status_code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(raw)

            def do_GET(self) -> None:
                parsed = urlparse(self.path)
                if parsed.path in ("/", "/api/status"):
                    qs = parse_qs(parsed.query)
                    since_seq = 0
                    try:
                        since_seq = max(0, int(qs.get("since_seq", ["0"])[0]))
                    except ValueError:
                        since_seq = 0
                    since_tel_seq: Optional[int] = None
                    if "since_tel_seq" in qs:
                        try:
                            since_tel_seq = max(0, int(qs["since_tel_seq"][0]))
                        except ValueError:
                            since_tel_seq = 0
                    meta, step_history, latest_seq = server_ref.get_status_snapshot(since_seq=since_seq)
                    if since_tel_seq is not None:
                        tel_samples, latest_tel_seq = server_ref.get_telemetry_samples(since_tel_seq=since_tel_seq)
                    else:
                        tel_samples = []
                        latest_tel_seq = server_ref.latest_telemetry_seq()
                    latest_event_seq = server_ref.latest_event_snap_seq()
                    self._send_json(
                        200,
                        {
                            "ok": True,
                            "ready": meta is not None,
                            "meta": meta,
                            "step_history": step_history,
                            "step_history_seq": latest_seq,
                            "telemetry_samples": tel_samples,
                            "telemetry_seq": latest_tel_seq,
                            "event_snap_seq": latest_event_seq,
                        },
                    )
                    return

                if parsed.path == "/api/event_snapshots":
                    qs = parse_qs(parsed.query)
                    since_event_seq = 0
                    try:
                        since_event_seq = max(0, int(qs.get("since_event_seq", ["0"])[0]))
                    except ValueError:
                        since_event_seq = 0
                    try:
                        limit = max(1, min(12, int(qs.get("limit", [str(_EVENT_SNAP_MAX_RETURN)])[0])))
                    except ValueError:
                        limit = _EVENT_SNAP_MAX_RETURN
                    events, latest_event_seq = server_ref.get_event_snapshots(
                        since_event_seq=since_event_seq, limit=limit
                    )
                    self._send_json(
                        200,
                        {
                            "ok": True,
                            "event_snap_seq": latest_event_seq,
                            "events": events,
                        },
                    )
                    return

                if parsed.path == "/api/config":
                    cfg_dict = server_ref._get_config_dict()
                    self._send_json(200, {"ok": True, "config": cfg_dict})
                    return

                if parsed.path == "/api/snapshot":
                    qs = parse_qs(parsed.query)
                    try:
                        quality = int(qs.get("quality", ["82"])[0])
                    except ValueError:
                        quality = 82
                    status, payload = server_ref._request_snapshot(quality)
                    self._send_json(status, payload)
                    return

                self._send_json(404, {"ok": False, "error": f"unknown path: {parsed.path}"})

            def do_POST(self) -> None:
                parsed = urlparse(self.path)
                if parsed.path not in ("/api/control", "/api/config"):
                    self._send_json(404, {"ok": False, "error": f"unknown path: {parsed.path}"})
                    return
                try:
                    content_len = int(self.headers.get("Content-Length", "0"))
                except ValueError:
                    self._send_json(400, {"ok": False, "error": "invalid Content-Length"})
                    return
                if content_len <= 0 or content_len > _MAX_POST_BYTES:
                    self._send_json(400, {"ok": False, "error": "body size out of bounds"})
                    return
                raw = self.rfile.read(content_len)
                try:
                    data = json.loads(raw.decode("utf-8"))
                except Exception as exc:
                    self._send_json(400, {"ok": False, "error": f"invalid JSON: {exc}"})
                    return
                if not isinstance(data, dict):
                    self._send_json(400, {"ok": False, "error": "JSON body must be an object"})
                    return

                kind = "control" if parsed.path == "/api/control" else "config"
                status, resp = server_ref._enqueue_command(kind, data)
                self._send_json(status, resp)

        try:
            httpd = _QuietThreadingHTTPServer((self.host, self.port), _Handler)
        except OSError as exc:
            self.start_error = str(exc)
            self.running = False
            return False

        self._httpd = httpd
        self.bound_port = int(httpd.server_address[1])
        self._stop_event.clear()
        self.running = True
        self._thread = threading.Thread(
            target=httpd.serve_forever,
            kwargs={"poll_interval": 0.05},
            name="maix-debug-http",
            daemon=True,
        )
        self._thread.start()
        self._start_ip_refresh()
        self._start_discovery()
        return True

    def stop(self) -> None:
        self.running = False
        self._stop_event.set()
        disc_sock = self._disc_sock
        self._disc_sock = None
        if disc_sock is not None:
            try:
                disc_sock.close()
            except OSError:
                pass
        disc_thread = self._disc_thread
        self._disc_thread = None
        if disc_thread is not None and disc_thread.is_alive():
            disc_thread.join(timeout=0.6)
        ip_thread = self._ip_thread
        self._ip_thread = None
        if ip_thread is not None and ip_thread.is_alive():
            ip_thread.join(timeout=0.5)
        with self._lock:
            waiters = list(self._snap_waiters)
            self._snap_waiters.clear()
            cmds = list(self._cmd_queue)
            self._cmd_queue.clear()
        for w in waiters:
            w.error = "server shutting down"
            w.event.set()
        for cmd in cmds:
            cmd.resolve(503, {"ok": False, "error": "server shutting down"})
        httpd = self._httpd
        self._httpd = None
        if httpd is not None:
            try:
                httpd.shutdown()
            except Exception:
                pass
            try:
                httpd.server_close()
            except Exception:
                pass
        thread = self._thread
        self._thread = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)

    def get_latest_meta(self) -> Optional[Dict[str, Any]]:
        with self._lock:
            return self._latest_meta

    def get_status_snapshot(self, *, since_seq: int = 0) -> Tuple[Optional[Dict[str, Any]], List[Dict[str, Any]], int]:
        with self._lock:
            meta = self._latest_meta
            if since_seq <= 0:
                hist = list(self._step_history)
            else:
                hist = [item for item in self._step_history if item["seq"] > since_seq]
            return meta, hist, self._step_seq

    def latest_telemetry_seq(self) -> int:
        with self._lock:
            return self._tel_seq

    def latest_event_snap_seq(self) -> int:
        with self._lock:
            return self._event_seq

    def get_telemetry_samples(self, *, since_tel_seq: int = 0) -> Tuple[List[Dict[str, Any]], int]:
        with self._lock:
            if since_tel_seq <= 0:
                samples = list(self._tel_ring)
            else:
                samples = [item for item in self._tel_ring if item["seq"] > since_tel_seq]
            return samples, self._tel_seq

    def get_event_snapshots(
        self, *, since_event_seq: int = 0, limit: int = _EVENT_SNAP_MAX_RETURN
    ) -> Tuple[List[Dict[str, Any]], int]:
        lim = max(1, int(limit))
        with self._lock:
            if since_event_seq <= 0:
                matched = list(self._event_snaps[-lim:])
            else:
                matched = [item for item in self._event_snaps if item["seq"] > since_event_seq][:lim]
            latest_seq = self._event_seq
        out: List[Dict[str, Any]] = []
        for item in matched:
            raw = item.get("jpeg_bytes") or b""
            copy = {k: v for k, v in item.items() if k != "jpeg_bytes"}
            copy["image_jpeg_b64"] = base64.b64encode(raw).decode("ascii")
            copy["image_bytes"] = len(raw)
            out.append(copy)
        return out, latest_seq

    def observe_vision_summary(self, vision_state: VisionState, *, processor: Any = None) -> None:
        """Keep latest vision trigger context fresh at full vision FPS (< 10 us)."""
        ground_plan = getattr(processor, "last_ground_plan", None) if processor is not None else None
        summary = build_vision_summary(vision_state, ground_plan=ground_plan)
        with self._lock:
            self._latest_vision_summary = summary

    def capture_event_snapshot_if_needed(
        self,
        aligned_img: Any,
        *,
        telemetry: Telemetry,
        vision_state: VisionState,
        processor: Any = None,
        quality: int = 82,
        now_monotonic: Optional[float] = None,
    ) -> Optional[int]:
        """In-memory raw-JPEG capture for rare match anomalies (zero flash I/O, per-reason cooldown)."""
        now_m = time.monotonic() if now_monotonic is None else float(now_monotonic)
        config_locked = bool(int(telemetry.status_flags) & TEL_FLAG_CONFIG_LOCKED)
        m_state = int(telemetry.mission_state)
        step_code = int(telemetry.mission_step_code)
        cyan_cnt = int(vision_state.corral_cyan_cnt)

        with self._lock:
            reason = detect_anomaly_event_reason(
                config_locked=config_locked,
                mission_state=m_state,
                step_code=step_code,
                corral_cyan_cnt=cyan_cnt,
                prev_state=self._event_prev_state,
                prev_step_code=self._event_prev_step_code,
            )
            self._event_prev_state = m_state
            self._event_prev_step_code = step_code
            if reason is None:
                return None
            last_t = self._event_last_ts.get(reason, -1e9)
            if (now_m - last_t) < _EVENT_SNAP_COOLDOWN_S:
                return None
            self._event_last_ts[reason] = now_m

        if aligned_img is None:
            return None
        jpeg_bytes = encode_image_jpeg(aligned_img, quality=max(20, min(95, int(quality))))
        if not jpeg_bytes:
            return None

        ground_plan = getattr(processor, "last_ground_plan", None) if processor is not None else None
        vis_summary = build_vision_summary(vision_state, ground_plan=ground_plan)
        step_name, step_func, _ = describe_mission_step(step_code, m_state, int(telemetry.mission_sub_phase))
        with self._lock:
            self._event_seq += 1
            self.jpeg_encode_count += 1
            seq = self._event_seq
            self._event_snaps.append(
                {
                    "seq": seq,
                    "reason": reason,
                    "timestamp_s": round(time.time(), 3),
                    "uptime_ms": int(telemetry.uptime_ms),
                    "match_elapsed_ms": int(telemetry.match_elapsed_ms),
                    "mission_state": m_state,
                    "mission_state_name": MISSION_STATE_NAMES.get(m_state, f"S{m_state}"),
                    "mission_sub_phase": int(telemetry.mission_sub_phase),
                    "mission_step_code": step_code,
                    "mission_step_name": step_name,
                    "mission_step_func": step_func,
                    "yaw_deg": round(float(telemetry.yaw_cdeg) / 100.0, 2),
                    "pitch_target_us": int(telemetry.pitch_target_us),
                    "vx_mm_s": int(telemetry.vx_mm_s),
                    "omega_mrad_s": int(telemetry.omega_mrad_s),
                    "vision": vis_summary,
                    "jpeg_bytes": jpeg_bytes,
                }
            )
            if len(self._event_snaps) > _EVENT_SNAP_CAPACITY:
                del self._event_snaps[:-_EVENT_SNAP_CAPACITY]
            return seq

    def _record_step_locked(
        self,
        *,
        uptime_ms: int,
        match_elapsed_ms: int,
        mission_state: int,
        sub_phase: int,
        step_code: int,
        drive_action: int,
        step_progress: int,
        drop_repush_count: int,
        drop_recovery_mode: int,
        fault_flags: int,
        vx_mm_s: int,
        omega_mrad_s: int,
        yaw_deg: float,
        pitch_target_us: int,
        cmd_vx_mm_s: int = 0,
        cmd_omega_mrad_s: int = 0,
        imu_yaw_rate_mrad_s: int = 0,
        max_motor_torque_mNm: int = 0,
        stall_counter_ms: int = 0,
    ) -> None:
        key = (mission_state, sub_phase, step_code, drop_recovery_mode, fault_flags, drop_repush_count)
        if key == self._last_step_key:
            # Update live progress on the latest entry in-place without flooding transitions.
            if self._step_history:
                latest = self._step_history[-1]
                if step_progress != latest["step_progress"] or drive_action != latest["drive_action"]:
                    updated = dict(latest)
                    updated["step_progress"] = int(step_progress)
                    updated["drive_action"] = int(drive_action)
                    updated["drive_action_name"] = DRIVE_ACTION_NAMES.get(drive_action, f"ACT_{drive_action}")
                    self._step_history[-1] = updated
            return

        self._last_step_key = key
        self._step_seq += 1
        step_name, step_func, step_desc = describe_mission_step(step_code, mission_state, sub_phase)
        if self._step_history:
            prev = self._step_history[-1]
            dt = max(0, int(uptime_ms) - int(prev["uptime_ms"])) if int(uptime_ms) >= int(prev["uptime_ms"]) else 0
            if prev.get("duration_ms") is None:
                prev_copy = dict(prev)
                prev_copy["duration_ms"] = dt
                self._step_history[-1] = prev_copy
        vis = self._latest_vision_summary
        entry = {
            "seq": self._step_seq,
            "timestamp_s": round(time.time(), 3),
            "uptime_ms": int(uptime_ms),
            "match_elapsed_ms": int(match_elapsed_ms),
            "mission_state": int(mission_state),
            "mission_state_name": MISSION_STATE_NAMES.get(mission_state, f"S{mission_state}"),
            "mission_sub_phase": int(sub_phase),
            "mission_step_code": int(step_code),
            "mission_step_name": step_name,
            "mission_step_func": step_func,
            "mission_step_desc": step_desc,
            "drive_action": int(drive_action),
            "drive_action_name": DRIVE_ACTION_NAMES.get(drive_action, f"ACT_{drive_action}"),
            "step_progress": int(step_progress),
            "drop_repush_count": int(drop_repush_count),
            "drop_recovery_mode": int(drop_recovery_mode),
            "drop_recovery_mode_name": DROP_RECOVERY_NAMES.get(drop_recovery_mode, f"REC_{drop_recovery_mode}"),
            "fault_flags": int(fault_flags),
            "vx_mm_s": int(vx_mm_s),
            "omega_mrad_s": int(omega_mrad_s),
            "cmd_vx_mm_s": int(cmd_vx_mm_s),
            "cmd_omega_mrad_s": int(cmd_omega_mrad_s),
            "imu_yaw_rate_mrad_s": int(imu_yaw_rate_mrad_s),
            "max_motor_torque_mNm": int(max_motor_torque_mNm),
            "stall_counter_ms": int(stall_counter_ms),
            "yaw_deg": round(float(yaw_deg), 2),
            "pitch_target_us": int(pitch_target_us),
            "vis_seq": int(vis["vis_seq"]),
            "vis_view": str(vis["vis_view"]),
            "corral_g": int(vis["corral_g"]),
            "corral_b": int(vis["corral_b"]),
            "corral_o": int(vis["corral_o"]),
            "corral_c": int(vis["corral_c"]),
            "corral_u": int(vis["corral_u"]),
            "home_err_mrad": int(vis["home_err_mrad"]),
            "raw_home_err_mrad": int(vis["raw_home_err_mrad"]),
            "home_bottom_y": int(vis["home_bottom_y"]),
            "target_err_mrad": int(vis["target_err_mrad"]),
            "target_bottom_y": int(vis["target_bottom_y"]),
            "vis_flags": int(vis["vis_flags"]),
            "plan_mode": str(vis["plan_mode"]),
            "duration_ms": None,
        }
        self._step_history.append(entry)
        if len(self._step_history) > _STEP_HISTORY_CAPACITY:
            del self._step_history[:-_STEP_HISTORY_CAPACITY]

    def observe_telemetry(self, tel: Telemetry) -> None:
        """Record 20 Hz telemetry transitions and ring-buffered continuous samples upon UART/USB receipt."""
        yaw_deg = round(float(tel.yaw_cdeg) / 100.0, 2)
        with self._lock:
            self._record_step_locked(
                uptime_ms=int(tel.uptime_ms),
                match_elapsed_ms=int(tel.match_elapsed_ms),
                mission_state=int(tel.mission_state),
                sub_phase=int(tel.mission_sub_phase),
                step_code=int(tel.mission_step_code),
                drive_action=int(tel.drive_action),
                step_progress=int(tel.step_progress),
                drop_repush_count=int(tel.drop_repush_count),
                drop_recovery_mode=int(tel.drop_recovery_mode),
                fault_flags=int(tel.fault_flags),
                vx_mm_s=int(tel.vx_mm_s),
                omega_mrad_s=int(tel.omega_mrad_s),
                yaw_deg=yaw_deg,
                pitch_target_us=int(tel.pitch_target_us),
                cmd_vx_mm_s=int(tel.cmd_vx_mm_s),
                cmd_omega_mrad_s=int(tel.cmd_omega_mrad_s),
                imu_yaw_rate_mrad_s=int(tel.imu_yaw_rate_mrad_s),
                max_motor_torque_mNm=int(tel.max_motor_torque_mNm),
                stall_counter_ms=int(tel.stall_counter_ms),
            )
            self._tel_seq += 1
            vis = self._latest_vision_summary
            self._tel_ring.append(
                {
                    "seq": self._tel_seq,
                    "timestamp_s": round(time.time(), 3),
                    "uptime_ms": int(tel.uptime_ms),
                    "match_elapsed_ms": int(tel.match_elapsed_ms),
                    "mission_state": int(tel.mission_state),
                    "mission_step_code": int(tel.mission_step_code),
                    "vx_mm_s": int(tel.vx_mm_s),
                    "omega_mrad_s": int(tel.omega_mrad_s),
                    "cmd_vx_mm_s": int(tel.cmd_vx_mm_s),
                    "cmd_omega_mrad_s": int(tel.cmd_omega_mrad_s),
                    "imu_yaw_rate_mrad_s": int(tel.imu_yaw_rate_mrad_s),
                    "max_motor_torque_mNm": int(tel.max_motor_torque_mNm),
                    "stall_counter_ms": int(tel.stall_counter_ms),
                    "yaw_deg": yaw_deg,
                    "pitch_target_us": int(tel.pitch_target_us),
                    "battery_mv": int(tel.battery_mv),
                    "status_flags": int(tel.status_flags),
                    "fault_flags": int(tel.fault_flags),
                    "vis_seq": int(vis["vis_seq"]),
                    "vis_view": str(vis["vis_view"]),
                    "target_type": int(vis.get("target_type", 0)),
                    "raw_home_err_mrad": int(vis["raw_home_err_mrad"]),
                    "home_err_mrad": int(vis["home_err_mrad"]),
                    "home_bottom_y": int(vis["home_bottom_y"]),
                    "target_err_mrad": int(vis["target_err_mrad"]),
                    "target_bottom_y": int(vis["target_bottom_y"]),
                    "corral_g": int(vis["corral_g"]),
                    "corral_b": int(vis["corral_b"]),
                    "corral_o": int(vis["corral_o"]),
                    "corral_c": int(vis["corral_c"]),
                    "corral_u": int(vis["corral_u"]),
                    "plan_mode": str(vis["plan_mode"]),
                    "vis_flags": int(vis["vis_flags"]),
                }
            )
            if len(self._tel_ring) > _TEL_RING_CAPACITY:
                del self._tel_ring[:-_TEL_RING_CAPACITY]

    @property
    def has_snapshot_waiters(self) -> bool:
        with self._lock:
            return bool(self._snap_waiters)

    def _get_config_dict(self) -> Dict[str, Any]:
        if self._config_provider is None:
            return {}
        try:
            return dict(self._config_provider())
        except Exception:
            return {}

    def _request_snapshot(self, quality: int) -> Tuple[int, Dict[str, Any]]:
        if not self.running:
            return 503, {"ok": False, "error": "debug server stopped"}
        waiter = _PendingSnapshot(quality=max(20, min(95, quality)))
        with self._lock:
            self._snap_waiters.append(waiter)
        if not waiter.event.wait(timeout=self._request_timeout_s):
            with self._lock:
                if waiter in self._snap_waiters:
                    self._snap_waiters.remove(waiter)
            return 504, {"ok": False, "error": "timed out waiting for next vision frame"}
        if waiter.error:
            return 503, {"ok": False, "error": waiter.error}
        return 200, {
            "ok": True,
            "meta": waiter.meta,
            "image_jpeg_b64": base64.b64encode(waiter.jpeg_bytes).decode("ascii"),
            "image_bytes": len(waiter.jpeg_bytes),
        }

    def _enqueue_command(self, kind: str, payload: Dict[str, Any]) -> Tuple[int, Dict[str, Any]]:
        if not self.running:
            return 503, {"ok": False, "error": "debug server stopped"}
        cmd = PendingCommand(kind=kind, payload=payload)
        with self._lock:
            self._cmd_queue.append(cmd)
        if not cmd.event.wait(timeout=self._request_timeout_s):
            with self._lock:
                if cmd in self._cmd_queue:
                    self._cmd_queue.remove(cmd)
            return 504, {"ok": False, "error": "timed out waiting for main loop command ack"}
        return cmd.status_code, cmd.response

    def pop_commands(self) -> List[PendingCommand]:
        with self._lock:
            if not self._cmd_queue:
                return []
            items = list(self._cmd_queue)
            self._cmd_queue.clear()
            return items

    def publish_frame(self, aligned_img: Any, meta: Dict[str, Any]) -> None:
        with self._lock:
            self._latest_meta = meta
            if isinstance(meta, dict):
                vis_dict = meta.get("vision_state")
                if isinstance(vis_dict, dict):
                    self._latest_vision_summary = build_vision_summary(
                        vis_dict,
                        ground_plan=meta.get("ground_plan") if isinstance(meta.get("ground_plan"), dict) else None,
                    )
            tel_dict = meta.get("telemetry") if isinstance(meta, dict) else None
            if isinstance(tel_dict, dict):
                self._record_step_locked(
                    uptime_ms=int(tel_dict.get("uptime_ms", 0)),
                    match_elapsed_ms=int(tel_dict.get("match_elapsed_ms", 0)),
                    mission_state=int(tel_dict.get("mission_state", 0)),
                    sub_phase=int(tel_dict.get("mission_sub_phase", 0)),
                    step_code=int(tel_dict.get("mission_step_code", 0)),
                    drive_action=int(tel_dict.get("drive_action", 0)),
                    step_progress=int(tel_dict.get("step_progress", 0)),
                    drop_repush_count=int(tel_dict.get("drop_repush_count", 0)),
                    drop_recovery_mode=int(tel_dict.get("drop_recovery_mode", 0)),
                    fault_flags=int(tel_dict.get("fault_flags", 0)),
                    vx_mm_s=int(tel_dict.get("vx_mm_s", 0)),
                    omega_mrad_s=int(tel_dict.get("omega_mrad_s", 0)),
                    yaw_deg=float(tel_dict.get("yaw_deg", 0.0)),
                    pitch_target_us=int(tel_dict.get("pitch_target_us", 0)),
                    cmd_vx_mm_s=int(tel_dict.get("cmd_vx_mm_s", 0)),
                    cmd_omega_mrad_s=int(tel_dict.get("cmd_omega_mrad_s", 0)),
                    imu_yaw_rate_mrad_s=int(tel_dict.get("imu_yaw_rate_mrad_s", 0)),
                    max_motor_torque_mNm=int(tel_dict.get("max_motor_torque_mNm", 0)),
                    stall_counter_ms=int(tel_dict.get("stall_counter_ms", 0)),
                )
            if not self._snap_waiters:
                return
            waiters = list(self._snap_waiters)
            self._snap_waiters.clear()

        quality = max(w.quality for w in waiters)
        jpeg_bytes = encode_image_jpeg(aligned_img, quality=quality)
        self.jpeg_encode_count += 1
        for w in waiters:
            w.meta = meta
            w.jpeg_bytes = jpeg_bytes
            w.event.set()
