"""Build and load the C++ SIL shared library wrapping unmodified firmware modules."""
from __future__ import annotations

import ctypes
from dataclasses import dataclass
import os
from pathlib import Path
import platform
import subprocess
from typing import List, Optional, Tuple

from maixcam.protocol import VisionState

REPO_ROOT = Path(__file__).resolve().parents[2]
SIM_DIR = Path(__file__).resolve().parent
BUILD_DIR = REPO_ROOT / "build" / "sim"

FIRMWARE_SOURCES = [
    SIM_DIR / "sil_bridge.cpp",
    REPO_ROOT / "User_File" / "3_Robot" / "Mission" / "rescue_mission.cpp",
    REPO_ROOT / "User_File" / "3_Robot" / "Drive" / "chassis_drive.cpp",
    REPO_ROOT / "User_File" / "3_Robot" / "Drive" / "straight_drive.cpp",
    REPO_ROOT / "User_File" / "2_Device" / "Servo" / "dvc_servo.cpp",
    REPO_ROOT / "User_File" / "1_Middleware" / "Protocol" / "rescue_protocol.cpp",
]

WATCH_HEADERS = [
    REPO_ROOT / "User_File" / "3_Robot" / "Mission" / "rescue_mission.h",
    REPO_ROOT / "User_File" / "3_Robot" / "Drive" / "chassis_drive.h",
    REPO_ROOT / "User_File" / "3_Robot" / "Drive" / "straight_drive.h",
    REPO_ROOT / "User_File" / "2_Device" / "Servo" / "dvc_servo.h",
    REPO_ROOT / "User_File" / "1_Middleware" / "Protocol" / "rescue_protocol.h",
]

MISSION_STATE_NAMES = {
    0: "PRE_MATCH",
    1: "BENCH_STRAIGHT",
    2: "LAUNCH_CROSS_BUMPS",
    3: "SEARCH_TARGET",
    4: "APPROACH_TARGET",
    5: "INSPECT_CORRAL",
    6: "BACK_OUT_SEPARATE",
    7: "CLOSE_GATE_VERIFY",
    8: "FIND_HOME",
    9: "APPROACH_HOME",
    10: "DROP_OPEN_AND_PUSH",
    11: "DROP_BACKOUT_VERIFY",
    12: "ESCAPE_RECOVERY",
    13: "MATCH_FINISHED",
    14: "FAULT_STOP",
}


class SilVisionStateC(ctypes.Structure):
    _fields_ = [
        ("frame_seq", ctypes.c_uint16),
        ("camera_view", ctypes.c_uint8),
        ("target_type", ctypes.c_uint8),
        ("flags", ctypes.c_uint16),
        ("target_err_x_mrad", ctypes.c_int16),
        ("target_bottom_y", ctypes.c_uint16),
        ("home_err_x_mrad", ctypes.c_int16),
        ("home_bottom_y", ctypes.c_uint16),
        ("corral_green_cnt", ctypes.c_uint8),
        ("corral_black_cnt", ctypes.c_uint8),
        ("corral_orange_cnt", ctypes.c_uint8),
        ("corral_cyan_cnt", ctypes.c_uint8),
        ("corral_unknown_cnt", ctypes.c_uint8),
        ("confidence", ctypes.c_uint8),
    ]


class SilPlantEnvC(ctypes.Structure):
    _fields_ = [
        ("button_pressed", ctypes.c_uint8),
        ("blocked_forward", ctypes.c_uint8),
        ("blocked_reverse", ctypes.c_uint8),
        ("blocked_turn", ctypes.c_uint8),
        ("linear_slip", ctypes.c_float),
        ("angular_slip", ctypes.c_float),
        ("yaw_drift_rad_s", ctypes.c_float),
        ("ext_load_right_nm", ctypes.c_float),
        ("ext_load_left_nm", ctypes.c_float),
        ("gyro_bias_rad_s", ctypes.c_float),
        ("gyro_noise_rad_s", ctypes.c_float),
    ]


class SilTacticOverrideC(ctypes.Structure):
    _fields_ = [
        ("active", ctypes.c_uint8),
        ("gate_closed", ctypes.c_uint8),
        ("camera_near", ctypes.c_uint8),
        ("enable_turn_pi", ctypes.c_uint8),
        ("pitch_us", ctypes.c_uint16),
        ("fast_exit_mode", ctypes.c_uint8),
        ("_pad0", ctypes.c_uint8),
        ("vx_mps", ctypes.c_float),
        ("omega_rad_s", ctypes.c_float),
        ("drop_push_min_m", ctypes.c_float),
    ]


class SilStepOutputC(ctypes.Structure):
    _fields_ = [
        ("now_ms", ctypes.c_uint32),
        ("match_elapsed_ms", ctypes.c_uint32),
        ("mission_state", ctypes.c_uint8),
        ("chassis_mode", ctypes.c_uint8),
        ("drive_action", ctypes.c_uint8),
        ("gate_closed_cmd", ctypes.c_uint8),
        ("camera_near_cmd", ctypes.c_uint8),
        ("pitch_track_active", ctypes.c_uint8),
        ("gate_settled", ctypes.c_uint8),
        ("camera_settled", ctypes.c_uint8),
        ("stalled", ctypes.c_uint8),
        ("wheels_still", ctypes.c_uint8),
        ("first_green_unlocked", ctypes.c_uint8),
        ("carrying_casualty", ctypes.c_uint8),
        ("delivered_green", ctypes.c_uint8),
        ("delivered_black", ctypes.c_uint8),
        ("delivered_orange", ctypes.c_uint8),
        ("consecutive_escapes", ctypes.c_uint8),
        ("pre_match_rx_fenced", ctypes.c_uint8),
        ("trans_count", ctypes.c_uint8),
        ("gate_us", ctypes.c_uint16),
        ("pitch_us", ctypes.c_uint16),
        ("telemetry_status_flags", ctypes.c_uint16),
        ("_pad0", ctypes.c_uint16),
        ("dx_local_m", ctypes.c_float),
        ("dy_local_m", ctypes.c_float),
        ("dtheta_rad", ctypes.c_float),
        ("vx_mps", ctypes.c_float),
        ("omega_rad_s", ctypes.c_float),
        ("wheel_speed_r", ctypes.c_float),
        ("wheel_speed_l", ctypes.c_float),
        ("torque_r", ctypes.c_float),
        ("torque_l", ctypes.c_float),
        ("imu_heading_rad", ctypes.c_float),
        ("proven_rear_clear_m", ctypes.c_float),
        ("trans_from", ctypes.c_uint8 * 8),
        ("trans_to", ctypes.c_uint8 * 8),
        ("trans_ms", ctypes.c_uint32 * 8),
    ]


@dataclass(frozen=True)
class FirmwareStepResult:
    now_ms: int
    match_elapsed_ms: int
    mission_state: int
    chassis_mode: int
    drive_action: int
    gate_closed_cmd: bool
    camera_near_cmd: bool
    pitch_track_active: bool
    gate_settled: bool
    camera_settled: bool
    stalled: bool
    wheels_still: bool
    first_green_unlocked: bool
    carrying_casualty: bool
    delivered_green: int
    delivered_black: int
    delivered_orange: int
    consecutive_escapes: int
    pre_match_rx_fenced: bool
    gate_us: int
    pitch_us: int
    telemetry_status_flags: int
    dx_local_m: float
    dy_local_m: float
    dtheta_rad: float
    vx_mps: float
    omega_rad_s: float
    wheel_speed_r: float
    wheel_speed_l: float
    torque_r: float
    torque_l: float
    imu_heading_rad: float
    proven_rear_clear_m: float
    transitions: Tuple[Tuple[int, int, int], ...]


_CACHED_LIB: Optional[ctypes.CDLL] = None


def _shared_lib_path() -> Path:
    suffix = ".dll" if platform.system() == "Windows" else ".so"
    return BUILD_DIR / f"rescue_sil{suffix}"


def ensure_sil_library(force_rebuild: bool = False) -> Path:
    """Compile build/sim/rescue_sil.{dll,so} from unmodified firmware sources if stale."""
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    out_path = _shared_lib_path()

    newest_src = max(p.stat().st_mtime for p in FIRMWARE_SOURCES + WATCH_HEADERS)
    if not force_rebuild and out_path.exists() and out_path.stat().st_mtime >= newest_src:
        return out_path

    cmd: List[str] = [
        "g++",
        "-std=c++17",
        "-O2",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-shared",
        "-I",
        str(REPO_ROOT / "User_File"),
    ]
    if platform.system() != "Windows":
        cmd.append("-fPIC")
    cmd.extend(str(p) for p in FIRMWARE_SOURCES)
    cmd.extend(["-o", str(out_path)])
    if platform.system() == "Windows":
        cmd.extend(["-static-libgcc", "-static-libstdc++"])

    proc = subprocess.run(cmd, cwd=str(REPO_ROOT), capture_output=True, text=True)
    if proc.returncode != 0:
        raise RuntimeError(
            f"Failed to build SIL firmware library:\nCMD: {' '.join(cmd)}\n"
            f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    return out_path


def _load_sil_lib(force_rebuild: bool = False) -> ctypes.CDLL:
    global _CACHED_LIB
    if _CACHED_LIB is not None and not force_rebuild:
        return _CACHED_LIB
    lib_path = ensure_sil_library(force_rebuild=force_rebuild)
    if platform.system() == "Windows" and hasattr(os, "add_dll_directory"):
        # Ensure MinGW runtime directory is searchable if needed.
        for candidate in (BUILD_DIR, Path(r"C:\mingw64\bin")):
            if candidate.exists():
                os.add_dll_directory(str(candidate))
    lib = ctypes.CDLL(str(lib_path))
    lib.sil_create.argtypes = []
    lib.sil_create.restype = ctypes.c_void_p
    lib.sil_destroy.argtypes = [ctypes.c_void_p]
    lib.sil_destroy.restype = None
    lib.sil_set_config.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint8,
        ctypes.c_uint8,
        ctypes.c_uint8,
        ctypes.c_uint8,
    ]
    lib.sil_set_config.restype = ctypes.c_uint8
    lib.sil_on_heartbeat.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint8, ctypes.c_uint8]
    lib.sil_on_heartbeat.restype = None
    lib.sil_on_vision_state.argtypes = [ctypes.c_void_p, ctypes.POINTER(SilVisionStateC)]
    lib.sil_on_vision_state.restype = ctypes.c_uint8
    lib.sil_step.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.POINTER(SilPlantEnvC),
        ctypes.POINTER(SilStepOutputC),
    ]
    lib.sil_step.restype = None
    lib.sil_set_tactic_override.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(SilTacticOverrideC),
    ]
    lib.sil_set_tactic_override.restype = None
    _CACHED_LIB = lib
    return lib


class SilFirmwareSession:
    """Isolated instance of the real C++ firmware state machine + chassis + servos."""

    def __init__(self, force_rebuild: bool = False) -> None:
        self._lib = _load_sil_lib(force_rebuild=force_rebuild)
        self._handle = self._lib.sil_create()
        if not self._handle:
            raise RuntimeError("sil_create() returned NULL")

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._lib.sil_destroy(self._handle)
            self._handle = None

    def __del__(self) -> None:
        self.close()

    def set_config(self, team: int, start_zone: int, run_mode: int = 0, max_materials: int = 1) -> bool:
        return bool(self._lib.sil_set_config(self._handle, team, start_zone, run_mode, max_materials))

    def send_heartbeat(self, vision_uptime_ms: int, camera_ok: int = 1, ui_state: int = 0) -> None:
        self._lib.sil_on_heartbeat(self._handle, vision_uptime_ms, camera_ok, ui_state)

    def set_tactic_override(
        self,
        *,
        active: bool = False,
        gate_closed: bool = False,
        camera_near: bool = False,
        enable_turn_pi: bool = False,
        pitch_us: int = 0,
        fast_exit_mode: int = 0,
        vx_mps: float = 0.0,
        omega_rad_s: float = 0.0,
        drop_push_min_m: float = 0.0,
    ) -> None:
        ovr = SilTacticOverrideC(
            active=1 if active else 0,
            gate_closed=1 if gate_closed else 0,
            camera_near=1 if camera_near else 0,
            enable_turn_pi=1 if enable_turn_pi else 0,
            pitch_us=int(pitch_us) & 0xFFFF,
            fast_exit_mode=int(fast_exit_mode) & 0xFF,
            _pad0=0,
            vx_mps=float(vx_mps),
            omega_rad_s=float(omega_rad_s),
            drop_push_min_m=float(drop_push_min_m),
        )
        self._lib.sil_set_tactic_override(self._handle, ctypes.byref(ovr))

    def send_vision_state(self, state: VisionState) -> bool:
        vis = SilVisionStateC(
            frame_seq=state.frame_seq & 0xFFFF,
            camera_view=state.camera_view & 0xFF,
            target_type=state.target_type & 0xFF,
            flags=state.flags & 0xFFFF,
            target_err_x_mrad=max(-32768, min(32767, int(state.target_err_x_mrad))),
            target_bottom_y=max(0, min(65535, int(state.target_bottom_y))),
            home_err_x_mrad=max(-32768, min(32767, int(state.home_err_x_mrad))),
            home_bottom_y=max(0, min(65535, int(state.home_bottom_y))),
            corral_green_cnt=state.corral_green_cnt & 0xFF,
            corral_black_cnt=state.corral_black_cnt & 0xFF,
            corral_orange_cnt=state.corral_orange_cnt & 0xFF,
            corral_cyan_cnt=state.corral_cyan_cnt & 0xFF,
            corral_unknown_cnt=state.corral_unknown_cnt & 0xFF,
            confidence=state.confidence & 0xFF,
        )
        return bool(self._lib.sil_on_vision_state(self._handle, ctypes.byref(vis)))

    def step(
        self,
        dt_ms: int,
        *,
        button_pressed: bool = False,
        blocked_forward: bool = False,
        blocked_reverse: bool = False,
        blocked_turn: bool = False,
        linear_slip: float = 0.0,
        angular_slip: float = 0.0,
        yaw_drift_rad_s: float = 0.0,
        ext_load_right_nm: float = 0.0,
        ext_load_left_nm: float = 0.0,
        gyro_bias_rad_s: float = 0.0,
        gyro_noise_rad_s: float = 0.0,
    ) -> FirmwareStepResult:
        env = SilPlantEnvC(
            button_pressed=1 if button_pressed else 0,
            blocked_forward=1 if blocked_forward else 0,
            blocked_reverse=1 if blocked_reverse else 0,
            blocked_turn=1 if blocked_turn else 0,
            linear_slip=float(linear_slip),
            angular_slip=float(angular_slip),
            yaw_drift_rad_s=float(yaw_drift_rad_s),
            ext_load_right_nm=float(ext_load_right_nm),
            ext_load_left_nm=float(ext_load_left_nm),
            gyro_bias_rad_s=float(gyro_bias_rad_s),
            gyro_noise_rad_s=float(gyro_noise_rad_s),
        )
        out = SilStepOutputC()
        self._lib.sil_step(self._handle, int(dt_ms), ctypes.byref(env), ctypes.byref(out))
        transitions = tuple(
            (int(out.trans_from[i]), int(out.trans_to[i]), int(out.trans_ms[i]))
            for i in range(int(out.trans_count))
        )
        return FirmwareStepResult(
            now_ms=int(out.now_ms),
            match_elapsed_ms=int(out.match_elapsed_ms),
            mission_state=int(out.mission_state),
            chassis_mode=int(out.chassis_mode),
            drive_action=int(out.drive_action),
            gate_closed_cmd=bool(out.gate_closed_cmd),
            camera_near_cmd=bool(out.camera_near_cmd),
            pitch_track_active=bool(out.pitch_track_active),
            gate_settled=bool(out.gate_settled),
            camera_settled=bool(out.camera_settled),
            stalled=bool(out.stalled),
            wheels_still=bool(out.wheels_still),
            first_green_unlocked=bool(out.first_green_unlocked),
            carrying_casualty=bool(out.carrying_casualty),
            delivered_green=int(out.delivered_green),
            delivered_black=int(out.delivered_black),
            delivered_orange=int(out.delivered_orange),
            consecutive_escapes=int(out.consecutive_escapes),
            pre_match_rx_fenced=bool(out.pre_match_rx_fenced),
            gate_us=int(out.gate_us),
            pitch_us=int(out.pitch_us),
            telemetry_status_flags=int(out.telemetry_status_flags),
            dx_local_m=float(out.dx_local_m),
            dy_local_m=float(out.dy_local_m),
            dtheta_rad=float(out.dtheta_rad),
            vx_mps=float(out.vx_mps),
            omega_rad_s=float(out.omega_rad_s),
            wheel_speed_r=float(out.wheel_speed_r),
            wheel_speed_l=float(out.wheel_speed_l),
            torque_r=float(out.torque_r),
            torque_l=float(out.torque_l),
            imu_heading_rad=float(out.imu_heading_rad),
            proven_rear_clear_m=float(out.proven_rear_clear_m),
            transitions=transitions,
        )
