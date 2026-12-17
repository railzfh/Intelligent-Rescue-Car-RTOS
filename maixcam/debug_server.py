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
    VIS_FLAG_DROP_BASELINE_READY,
    VIS_FLAG_DROP_CONFIRMED,
    VIS_FLAG_DROP_PATH_CLEAR,
    VIS_FLAG_GATE_OPEN_SETTLED_ACK,
    VIS_FLAG_HOME_HALF_MATCH,
    VIS_FLAG_HOME_VALID,
    VIS_FLAG_MOTION_STALLED,
    VIS_FLAG_OPPONENT_NEAR,
    VIS_FLAG_OPPONENT_ZONE_NEAR,
    VIS_FLAG_RAMP_VISIBLE,
    VIS_FLAG_REAR_CLEAR,
    VIS_FLAG_SETTLE_GEN_MASK,
    VIS_FLAG_SETTLE_GEN_SHIFT,
    VIS_FLAG_SWEEP_CLEAR,
    VIS_FLAG_TARGET_VALID,
    VisionState,
)
from .ui import MISSION_STATE_NAMES

_VIEW_NAMES = {0: "TR", 1: "FAR", 2: "NEAR"}
_TARGET_NAMES = {0: "NONE", 1: "GREEN", 2: "BLACK", 3: "ORANGE", 4: "CYAN"}
_TEAM_NAMES = {0: "UNSET", TEAM_RED: "RED", TEAM_BLUE: "BLUE"}
_MAX_POST_BYTES = 65536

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
    (VIS_FLAG_MOTION_STALLED, "MOTION_STALLED"),
    (VIS_FLAG_DROP_PATH_CLEAR, "DROP_PATH_CLEAR"),
    (VIS_FLAG_GATE_OPEN_SETTLED_ACK, "GATE_OPEN_SETTLED_ACK"),
    (VIS_FLAG_DROP_BASELINE_READY, "DROP_BASELINE_READY"),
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
        "near_corral_roi",
        "near_sweep_roi",
        "near_drop_roi",
        "near_ramp_band_y",
        "yolo_conf_th",
        "yolo_hazard_conf_th",
        "yolo_opponent_conf_th",
        "yolo_surface_conf_th",
        "yolo_blackbar_conf_th",
        "yolo_iou_th",
        "hybrid_lab_cyan_backup",
        "hybrid_lab_unknown_backup",
        "fill_light_on_near",
        "enable_motion_stall_estimator",
        "lab_thresholds",
        "arena_floor_lab",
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
    return {
        "schema_version": 1,
        "timestamp_s": round(time.time(), 3),
        "uptime_ms": int(uptime_ms),
        "fps": round(float(fps), 2),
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
            "near_ramp_band_y": list(cfg.near_ramp_band_y),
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
    }


_FLOAT_CONFIG_KEYS = frozenset(
    {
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
        if key == "lab_thresholds":
            if not isinstance(value, dict) or not value:
                raise ValueError("lab_thresholds update must be a non-empty JSON object")
            bad_labels = [str(k) for k in value if not isinstance(k, str) or k not in candidate.lab_thresholds]
            if bad_labels:
                raise ValueError(f"unsupported lab_thresholds keys: {', '.join(sorted(bad_labels))}")
            merged = dict(candidate.lab_thresholds)
            for lbl, band in value.items():
                merged[lbl] = list(band) if isinstance(band, tuple) else band
            candidate.lab_thresholds = merged
        else:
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
                    meta = server_ref.get_latest_meta()
                    self._send_json(200, {"ok": True, "ready": meta is not None, "meta": meta})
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
