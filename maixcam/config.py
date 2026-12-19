"""Calibration and runtime configuration for MaixCAM touchscreen vision."""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
import math
import os
from pathlib import Path
import tempfile
from typing import Any, Dict, List, Tuple

Rect = Tuple[int, int, int, int]  # (x, y, w, h) in camera frame pixels
_BOOL_CONFIG_FIELDS = (
    "fill_light_on_near",
    "debug_server_enabled",
    "material_half_on_left_red",
    "material_half_on_left_blue",
    "ground_planner_enabled",
    "yolo_dual_buff",
    "yolo_unknown_unmapped",
)

_DEFAULT_GROUND_H_FRONT_PX_TO_CM: List[List[float]] = [
    [-0.22510135, -0.39705446, 2008.04524917],
    [-7.57556274, 0.27745197, 1107.96587849],
    [-0.00373607, 0.3235119, -1.0],
]
_DEFAULT_GROUND_H_FRONT_CM_TO_PX: List[List[float]] = [
    [116.8322026, -211.45020594, 324.73619427],
    [3.81550763, -2.51673757, 4873.25261299],
    [0.79786849, -0.02420115, 1.0],
]


def _is_exact_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _is_finite_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


@dataclass
class RescueVisionConfig:
    frame_width: int = 320
    frame_height: int = 240
    camera_hfov_deg: float = 57.0

    serial_mode: str = "auto"  # "auto" (prefer USB CDC, fallback UART1), "usb", or "uart"
    usb_serial_device: str = ""  # Optional explicit path (e.g. "/dev/ttyACM0"); empty auto-scans /dev/ttyACM*
    uart_device: str = "/dev/ttyS1"
    uart_baud: int = 115200
    uart_tx_pin: str = "A19"
    uart_rx_pin: str = "A18"

    # MaixCAM-Pro onboard fill light (active-high GPIO on B3/GPIOB3), auto-enabled in NEAR (low-pitch) state.
    fill_light_on_near: bool = True
    fill_light_pin: str = "B3"
    fill_light_gpio: str = "GPIOB3"

    # Lightweight HTTP debug/control server (for PC GUI direct LAN/USB-RNDIS or SSH tunnel access).
    debug_server_enabled: bool = True
    debug_server_host: str = "0.0.0.0"
    debug_server_port: int = 8765

    # FAR-view vertical pixel thresholds (larger y2 = closer to the robot).
    opponent_near_y: int = 145
    opponent_zone_near_y: int = 150

    # Half-zone side convention when facing own safe zone from the arena center:
    # True means material half is on the LEFT of the 20 mm center divider, casualty on the RIGHT.
    material_half_on_left_red: bool = True
    material_half_on_left_blue: bool = True
    half_match_margin_px: int = 18
    corral_align_half_w_px: int = 24
    ramp_home_max_gap_px: int = 12

    # Same-frame white-floor adaptive RGB saturation threshold for safe-zone inside check.
    # Checks normalized relative saturation below block.y2; set to 0.0 to force pure-YOLO 2D inset fallback.
    zone_inside_sat_th: float = 0.25

    # FAR-view 9-point ground-plane homography local path planning (front-bar frame: +X forward, +Y left, cm).
    ground_planner_enabled: bool = True
    ground_l_front_cm: float = 19.0
    ground_car_width_cm: float = 23.0
    ground_standoff_cm: float = 32.0
    ground_hazard_inflate_cm: float = 22.0
    ground_block_inflate_cm: float = 18.0
    ground_opponent_inflate_cm: float = 32.0
    ground_lookahead_cm: float = 40.0
    ground_h_front_px_to_cm: List[List[float]] = field(
        default_factory=lambda: [list(row) for row in _DEFAULT_GROUND_H_FRONT_PX_TO_CM]
    )
    ground_h_front_cm_to_px: List[List[float]] = field(
        default_factory=lambda: [list(row) for row in _DEFAULT_GROUND_H_FRONT_CM_TO_PX]
    )

    # NEAR-view calibrated ROIs (camera pitched down onto corral mouth & front pre-push zone).
    near_corral_roi: List[int] = field(default_factory=lambda: [88, 128, 144, 96])
    near_sweep_roi: List[int] = field(default_factory=lambda: [232, 118, 64, 106])
    near_drop_roi: List[int] = field(default_factory=lambda: [40, 20, 240, 108])

    # Pure YOLO vision settings (MaixCAM SG2002 NPU, 320x224 INT8 7-class model recommended).
    yolo_arch: str = "yolo11"  # "yolo11", "yolov8", or "yolo5"
    yolo_model_path: str = "/root/models/model_13000.mud"
    yolo_dual_buff: bool = False
    yolo_conf_th: float = 0.45
    yolo_hazard_conf_th: float = 0.25
    yolo_opponent_conf_th: float = 0.40
    yolo_surface_conf_th: float = 0.40
    yolo_blackbar_conf_th: float = 0.35
    yolo_iou_th: float = 0.45
    yolo_cross_class_iou_th: float = 0.50
    yolo_ambiguous_score_margin: float = 0.10
    yolo_min_box_pixels: int = 36
    yolo_max_box_pixels: int = 24000
    yolo_unknown_unmapped: bool = True
    yolo_label_map: Dict[str, str] = field(
        default_factory=lambda: {
            "green": "green",
            "green_block": "green",
            "material_green": "green",
            "black": "black",
            "black_block": "black",
            "core": "black",
            "material_black": "black",
            "orange": "orange",
            "orange_block": "orange",
            "casualty": "orange",
            "cyan": "cyan",
            "cyan_block": "cyan",
            "hazard": "cyan",
            "danger": "cyan",
            "opponent": "opponent",
            "robot": "opponent",
            "car": "opponent",
            "red_zone": "red_zone",
            "blue_zone": "blue_zone",
            "purple_ramp": "purple_ramp",
            "ramp": "purple_ramp",
            "blackbar": "blackbar",
            "black_bar": "blackbar",
            "divider": "blackbar",
        }
    )

    def validate(self, target_capture_bottom_y: int = 211, home_drop_bottom_y: int = 198) -> None:
        if not (_is_exact_int(self.frame_width) and _is_exact_int(self.frame_height)):
            raise ValueError("frame dimensions must be integers")
        if self.frame_width <= 0 or self.frame_height <= 0:
            raise ValueError("frame dimensions must be positive")
        for name in _BOOL_CONFIG_FIELDS:
            if not isinstance(getattr(self, name), bool):
                raise ValueError(f"{name} must be a boolean")
        for name, thresh_y in (
            ("target_capture_bottom_y", target_capture_bottom_y),
            ("home_drop_bottom_y", home_drop_bottom_y),
        ):
            if not _is_exact_int(thresh_y) or not (0 < thresh_y <= self.frame_height):
                raise ValueError(
                    f"uncalibrated geometry: {name}={thresh_y} is outside frame height 1..{self.frame_height}"
                )
        for name in ("opponent_near_y", "opponent_zone_near_y"):
            val = getattr(self, name)
            if not _is_exact_int(val) or not (0 <= val <= self.frame_height):
                raise ValueError(f"{name} must be an integer in 0..{self.frame_height}, got {val!r}")
        for name in ("half_match_margin_px", "corral_align_half_w_px", "ramp_home_max_gap_px"):
            val = getattr(self, name)
            if not _is_exact_int(val) or val < 0:
                raise ValueError(f"{name} must be a non-negative integer, got {val!r}")
        if not _is_finite_number(self.zone_inside_sat_th) or not (0.0 <= float(self.zone_inside_sat_th) <= 1.0):
            raise ValueError(
                f"zone_inside_sat_th must be a finite number in [0, 1], got {self.zone_inside_sat_th!r}"
            )
        for name, lo, hi, allow_zero in (
            ("ground_l_front_cm", 0.0, 100.0, True),
            ("ground_car_width_cm", 0.0, 100.0, False),
            ("ground_standoff_cm", 0.0, 120.0, True),
            ("ground_hazard_inflate_cm", 0.0, 100.0, True),
            ("ground_block_inflate_cm", 0.0, 100.0, True),
            ("ground_opponent_inflate_cm", 0.0, 120.0, True),
            ("ground_lookahead_cm", 0.0, 200.0, False),
        ):
            val = getattr(self, name)
            if not _is_finite_number(val):
                raise ValueError(f"{name} must be a finite number, got {val!r}")
            fval = float(val)
            if (fval < lo if allow_zero else fval <= lo) or fval > hi:
                op = "[" if allow_zero else "("
                raise ValueError(f"{name} must be in {op}{lo}, {hi}], got {val!r}")
        for name in ("ground_h_front_px_to_cm", "ground_h_front_cm_to_px"):
            mat = getattr(self, name)
            if (
                not isinstance(mat, (list, tuple))
                or len(mat) != 3
                or not all(
                    isinstance(row, (list, tuple))
                    and len(row) == 3
                    and all(_is_finite_number(v) for v in row)
                    for row in mat
                )
            ):
                raise ValueError(f"{name} must be a 3x3 matrix of finite numbers")
        for name, roi in (
            ("near_corral_roi", self.near_corral_roi),
            ("near_sweep_roi", self.near_sweep_roi),
            ("near_drop_roi", self.near_drop_roi),
        ):
            if not isinstance(roi, (list, tuple)) or len(roi) != 4 or not all(_is_exact_int(v) for v in roi):
                raise ValueError(f"{name} must be [x, y, w, h] of 4 integers")
            if roi[2] <= 0 or roi[3] <= 0:
                raise ValueError(f"{name} must be [x, y, w, h] with positive size")
            if roi[0] < 0 or roi[1] < 0 or roi[0] + roi[2] > self.frame_width or roi[1] + roi[3] > self.frame_height:
                raise ValueError(f"{name}={roi} exceeds frame {self.frame_width}x{self.frame_height}")
        if self.serial_mode not in ("auto", "usb", "uart"):
            raise ValueError(f"unsupported serial_mode: {self.serial_mode!r}")
        if self.fill_light_on_near and (
            not isinstance(self.fill_light_pin, str)
            or not isinstance(self.fill_light_gpio, str)
            or not self.fill_light_pin.strip()
            or not self.fill_light_gpio.strip()
        ):
            raise ValueError("fill_light_pin and fill_light_gpio must be non-empty when fill_light_on_near is enabled")
        if self.debug_server_enabled:
            if not isinstance(self.debug_server_host, str) or not self.debug_server_host.strip():
                raise ValueError("debug_server_host must be non-empty when debug_server_enabled is true")
            if not _is_exact_int(self.debug_server_port) or not (1 <= self.debug_server_port <= 65535):
                raise ValueError(f"debug_server_port must be in [1, 65535], got {self.debug_server_port!r}")
        if self.yolo_arch not in ("yolo11", "yolov8", "yolo5"):
            raise ValueError(f"unsupported yolo_arch: {self.yolo_arch!r}")
        for name, value in (
            ("yolo_conf_th", self.yolo_conf_th),
            ("yolo_hazard_conf_th", self.yolo_hazard_conf_th),
            ("yolo_opponent_conf_th", self.yolo_opponent_conf_th),
            ("yolo_surface_conf_th", self.yolo_surface_conf_th),
            ("yolo_blackbar_conf_th", self.yolo_blackbar_conf_th),
            ("yolo_iou_th", self.yolo_iou_th),
            ("yolo_cross_class_iou_th", self.yolo_cross_class_iou_th),
        ):
            if not _is_finite_number(value) or not (0.0 < float(value) <= 1.0):
                raise ValueError(f"{name} must be a finite number in (0, 1], got {value!r}")
        if not _is_finite_number(self.yolo_ambiguous_score_margin) or float(self.yolo_ambiguous_score_margin) < 0.0:
            raise ValueError("yolo_ambiguous_score_margin must be non-negative")
        if (
            not _is_exact_int(self.yolo_min_box_pixels)
            or not _is_exact_int(self.yolo_max_box_pixels)
            or self.yolo_min_box_pixels <= 0
            or self.yolo_max_box_pixels < self.yolo_min_box_pixels
        ):
            raise ValueError("yolo box pixel bounds must satisfy 0 < min <= max")

    def save(self, path: Path) -> None:
        data = json.dumps(asdict(self), indent=2, ensure_ascii=False)
        parent = path.parent
        parent.mkdir(parents=True, exist_ok=True)
        fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=str(parent))
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as fh:
                fh.write(data)
                fh.flush()
                os.fsync(fh.fileno())
            os.replace(tmp_name, path)
        except BaseException:
            try:
                os.unlink(tmp_name)
            except OSError:
                pass
            raise

    @classmethod
    def load(cls, path: Path) -> "RescueVisionConfig":
        if not path.exists():
            return cls()
        raw = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(raw, dict):
            raise ValueError("config JSON must be an object")
        cfg = cls()
        for key, value in raw.items():
            if hasattr(cfg, key):
                setattr(cfg, key, value)
        return cfg
