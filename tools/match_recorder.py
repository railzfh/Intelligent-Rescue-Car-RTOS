"""PC-side match auto video & structured blackbox recorder (MP4 + JSONL + 20Hz CSV + timeline + raw event JPEGs)."""
from __future__ import annotations

import csv
from datetime import datetime
import json
from pathlib import Path
import re
import shutil
import time
from typing import Any, Dict, List, Optional, Sequence, TextIO, Tuple

try:
    import cv2
except ImportError:  # pragma: no cover - handled cleanly at runtime
    cv2 = None  # type: ignore[assignment]

try:
    import numpy as np
except ImportError:  # pragma: no cover - handled cleanly at runtime
    np = None  # type: ignore[assignment]

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_VIDEO_DIR = REPO_ROOT / "build" / "maixcam_videos"

# Active competition mission states:
# MISSION_LAUNCH_CROSS_BUMPS (2) .. MISSION_ESCAPE_RECOVERY (12).
# Excludes PRE_MATCH (0), BENCH_STRAIGHT (1), MATCH_FINISHED (13), FAULT_STOP (14).
ACTIVE_MATCH_STATES = frozenset(range(2, 13))
_DROP_PRECHECK_ACTIVE_STEPS = frozenset({32, 33, 34, 35})

_INACTIVE_STATE_NAMES = frozenset({"", "--", "PRE_MATCH", "BENCH_1M", "FINISHED", "FAULT"})
_SAFE_TOKEN_RE = re.compile(r"[^A-Za-z0-9]+")
_TRAILING_NUM_RE = re.compile(r"^(.*?)(?:_(\d+))?$")

STEP_TIMELINE_CSV_FIELDS: Tuple[str, ...] = (
    "seq",
    "uptime_ms",
    "match_elapsed_ms",
    "mission_state_name",
    "mission_sub_phase",
    "mission_step_code",
    "mission_step_name",
    "mission_step_func",
    "mission_step_desc",
    "drive_action_name",
    "step_progress",
    "drop_repush_count",
    "drop_recovery_mode_name",
    "fault_flags",
    "vx_mm_s",
    "omega_mrad_s",
    "cmd_vx_mm_s",
    "cmd_omega_mrad_s",
    "imu_yaw_rate_mrad_s",
    "max_motor_torque_mNm",
    "stall_counter_ms",
    "yaw_deg",
    "pitch_target_us",
    "vis_seq",
    "vis_view",
    "corral_g",
    "corral_b",
    "corral_o",
    "corral_c",
    "corral_u",
    "home_err_mrad",
    "raw_home_err_mrad",
    "home_bottom_y",
    "target_err_mrad",
    "target_bottom_y",
    "vis_flags",
    "plan_mode",
    "duration_ms",
)

TELEMETRY_20HZ_CSV_FIELDS: Tuple[str, ...] = (
    "seq",
    "timestamp_s",
    "uptime_ms",
    "match_elapsed_ms",
    "mission_state",
    "mission_step_code",
    "vx_mm_s",
    "omega_mrad_s",
    "cmd_vx_mm_s",
    "cmd_omega_mrad_s",
    "imu_yaw_rate_mrad_s",
    "max_motor_torque_mNm",
    "stall_counter_ms",
    "yaw_deg",
    "pitch_target_us",
    "battery_mv",
    "status_flags",
    "fault_flags",
    "vis_seq",
    "vis_view",
    "target_type",
    "raw_home_err_mrad",
    "home_err_mrad",
    "home_bottom_y",
    "target_err_mrad",
    "target_bottom_y",
    "corral_g",
    "corral_b",
    "corral_o",
    "corral_c",
    "corral_u",
    "plan_mode",
    "vis_flags",
)


def is_match_active(telemetry: Optional[Dict[str, Any]]) -> bool:
    """Return True iff telemetry indicates an active locked competition match."""
    if not isinstance(telemetry, dict) or not bool(telemetry.get("config_locked")):
        return False

    raw_state = telemetry.get("mission_state")
    if raw_state is not None and not isinstance(raw_state, bool):
        try:
            return int(raw_state) in ACTIVE_MATCH_STATES
        except (TypeError, ValueError):
            pass

    state_name = str(telemetry.get("mission_state_name") or "").strip().upper()
    return state_name not in _INACTIVE_STATE_NAMES


def detect_meta_anomaly_reason(
    meta: Optional[Dict[str, Any]],
    *,
    prev_state: int = 0,
    prev_step_code: int = 0,
) -> Optional[str]:
    """Return an anomaly event tag if a match meta snapshot warrants saving a raw unboxed JPEG."""
    if not isinstance(meta, dict):
        return None
    tel = meta.get("telemetry") or {}
    if not is_match_active(tel):
        return None
    vis = meta.get("vision_state") or {}
    try:
        m_state = int(tel.get("mission_state", 0) or 0)
    except (TypeError, ValueError):
        m_state = 0
    try:
        step_code = int(tel.get("mission_step_code", 0) or 0)
    except (TypeError, ValueError):
        step_code = 0
    try:
        cyan_cnt = int(vis.get("corral_cyan_cnt", 0) or 0)
    except (TypeError, ValueError):
        cyan_cnt = 0

    if cyan_cnt > 0:
        return "corral_cyan"
    if m_state == 6 and int(prev_state) != 6:
        return "enter_separate"
    if m_state == 12 and int(prev_state) != 12:
        return "enter_escape"
    if step_code in _DROP_PRECHECK_ACTIVE_STEPS and int(prev_step_code) not in _DROP_PRECHECK_ACTIVE_STEPS:
        return "drop_precheck"
    if step_code == 41 and int(prev_step_code) != 41:
        return "drop_residual"
    return None


def export_step_timeline_csv(path: Path, rows: Sequence[Dict[str, Any]]) -> Path:
    """Write step timeline rows to a UTF-8-SIG CSV using the canonical field order."""
    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8-sig", newline="") as fp:
        writer = csv.DictWriter(fp, fieldnames=STEP_TIMELINE_CSV_FIELDS, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            if isinstance(row, dict):
                writer.writerow(row)
    return out_path


def _companion_paths(mp4_path: Path) -> Tuple[Path, Path, Path, Path]:
    """Return (jsonl_path, timeline_csv_path, tel20hz_csv_path, events_dir) for a match MP4."""
    stem = mp4_path.stem
    parent = mp4_path.parent
    return (
        parent / f"{stem}.jsonl",
        parent / f"{stem}_timeline.csv",
        parent / f"{stem}_telemetry20hz.csv",
        parent / f"{stem}_events",
    )


def _remove_companion_artifacts(mp4_path: Path) -> None:
    jsonl_p, timeline_p, tel_p, events_dir = _companion_paths(mp4_path)
    for fpath in (jsonl_p, timeline_p, tel_p):
        try:
            if fpath.exists():
                fpath.unlink()
        except OSError:
            pass
    try:
        if events_dir.exists() and events_dir.is_dir():
            shutil.rmtree(events_dir, ignore_errors=True)
    except OSError:
        pass


def _safe_mtime_ns(path: Path) -> int:
    try:
        return path.stat().st_mtime_ns
    except OSError:
        return 0


def _name_sort_key(path: Path) -> Tuple[str, int, str]:
    m = _TRAILING_NUM_RE.match(path.stem)
    if m and m.group(2) is not None:
        return (m.group(1), int(m.group(2)), path.name)
    return (path.stem, 0, path.name)


def prune_old_videos(video_dir: Path, max_videos: int = 10) -> List[Path]:
    """Keep at most ``max_videos`` newest ``match_*.mp4`` files (and their companions) in ``video_dir``."""
    keep = max(0, int(max_videos))
    video_dir = Path(video_dir)
    if not video_dir.exists():
        return []

    candidates = [p for p in video_dir.glob("match_*.mp4") if p.is_file()]
    candidates.sort(key=lambda p: (_safe_mtime_ns(p), _name_sort_key(p)), reverse=True)

    deleted: List[Path] = []
    for old_path in candidates[keep:]:
        try:
            old_path.unlink()
            deleted.append(old_path)
            _remove_companion_artifacts(old_path)
        except OSError:
            continue
    return deleted


def _format_match_clock(elapsed_ms: int) -> str:
    ms = max(0, int(elapsed_ms))
    tenths = ms // 100
    mins = tenths // 600
    secs = (tenths % 600) // 10
    tenth = tenths % 10
    return f"{mins:02d}:{secs:02d}.{tenth}"


def _sanitize_filename_token(raw: Any, default: str = "UNSET") -> str:
    cleaned = _SAFE_TOKEN_RE.sub("", str(raw or "").strip().upper())
    return cleaned or default


def compose_video_frame_bgr(
    canvas_qimage: Any,
    meta: Optional[Dict[str, Any]],
    *,
    size: Tuple[int, int] = (640, 512),
) -> Any:
    """Compose a (w, h) BGR uint8 frame with camera+overlay on top and crisp Qt HUD footer below."""
    if np is None:
        raise RuntimeError("NumPy 未安装，无法合成比赛录像帧。")

    from PyQt6.QtCore import QPointF, QRectF, Qt
    from PyQt6.QtGui import QColor, QFont, QImage, QPainter, QPen

    w = max(64, int(size[0]))
    h = max(96, int(size[1]))
    hud_h = 64 if h >= 128 else max(32, h // 4)
    top_h = h - hud_h

    frame_img = QImage(w, h, QImage.Format.Format_RGB888)
    frame_img.fill(QColor(16, 20, 27))  # #10141b

    painter = QPainter(frame_img)
    painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
    painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)

    # 1. Top camera + overlay region (640x448 by default)
    if canvas_qimage is not None and not canvas_qimage.isNull() and canvas_qimage.width() > 0 and canvas_qimage.height() > 0:
        src_w = float(canvas_qimage.width())
        src_h = float(canvas_qimage.height())
        scale = min(w / src_w, top_h / src_h)
        dst_w = src_w * scale
        dst_h = src_h * scale
        dst_x = 0.5 * (w - dst_w)
        dst_y = 0.5 * (top_h - dst_h)
        painter.drawImage(QRectF(dst_x, dst_y, dst_w, dst_h), canvas_qimage)

    # 2. Bottom HUD strip (640x64 by default)
    hud_rect = QRectF(0.0, float(top_h), float(w), float(hud_h))
    painter.fillRect(hud_rect, QColor(13, 17, 23))  # #0d1117
    painter.setPen(QPen(QColor(43, 58, 85), 1.5))  # #2b3a55
    painter.drawLine(QPointF(0.0, float(top_h) + 0.5), QPointF(float(w), float(top_h) + 0.5))

    meta = meta or {}
    tel = meta.get("telemetry") or {}
    ui = meta.get("ui") or {}

    match_clock = _format_match_clock(int(tel.get("match_elapsed_ms", 0) or 0))
    team_name = tel.get("team_name") if tel.get("team") else ui.get("team_name", "UNSET")
    zone = int(tel.get("start_zone") or ui.get("start_zone") or 0)

    state_name = str(tel.get("mission_state_name") or "--")
    sub_phase = int(tel.get("mission_sub_phase", 0) or 0)
    step_name = str(tel.get("mission_step_name") or "")
    step_func = str(tel.get("mission_step_func") or state_name)
    step_desc = str(tel.get("mission_step_desc") or "")
    step_prog = int(tel.get("step_progress", 0) or 0)
    faults = int(tel.get("fault_flags", 0) or 0)

    prog_suffix = f" ({step_prog})" if step_prog > 0 else ""
    step_body = f"{step_func} — {step_desc}{prog_suffix}" if step_desc else f"{step_func}{prog_suffix}"
    line1 = f"MATCH {match_clock} | {team_name} Z{zone} | [{state_name}·S{sub_phase}] {step_body}"

    if faults or step_name in ("FAULT_STOP", "HOLD_VISION_STALE", "HOLD_STANDSTILL_GATE"):
        line1_color = QColor(248, 113, 113)  # #f87171 red
    elif state_name in ("ESCAPE", "SEPARATE") or any(
        k in step_name for k in ("BLOCKED", "RESIDUAL", "EMPTY", "EXCESS", "LOST_HOLD")
    ):
        line1_color = QColor(251, 191, 36)  # #fbbf24 amber
    elif step_name in ("DROP_PUSHING", "DROP_VERIFY_CLEAR", "MATCH_FINISHED"):
        line1_color = QColor(74, 222, 128)  # #4ade80 green
    else:
        line1_color = QColor(56, 189, 248)  # #38bdf8 sky blue

    drive_act = str(tel.get("drive_action_name") or "--")
    vx = int(tel.get("vx_mm_s", 0) or 0)
    omega = int(tel.get("omega_mrad_s", 0) or 0)
    yaw_deg = float(tel.get("yaw_deg", 0.0) or 0.0)
    del_g = int(tel.get("delivered_green", 0) or 0)
    del_b = int(tel.get("delivered_black", 0) or 0)
    del_o = int(tel.get("delivered_orange", 0) or 0)
    batt_v = float(tel.get("battery_v", 0.0) or 0.0)
    pitch_us = int(tel.get("pitch_target_us", 0) or 0)
    pitch_txt = f"{pitch_us}µs" if pitch_us > 0 else "--µs"
    line2 = (
        f"ACT:{drive_act} | v={vx} ω={omega} yaw={yaw_deg:.1f}° | "
        f"G:{del_g} B:{del_b} O:{del_o} | {batt_v:.1f}V | pitch:{pitch_txt} | FLT:0x{faults:x}"
    )

    pad_x = 10
    text_w = max(20, w - 2 * pad_x)
    half_h = hud_h * 0.5

    font1 = QFont("Microsoft YaHei UI", 10, QFont.Weight.Bold)
    painter.setFont(font1)
    painter.setPen(line1_color)
    elided1 = painter.fontMetrics().elidedText(line1, Qt.TextElideMode.ElideRight, text_w)
    painter.drawText(
        QRectF(float(pad_x), float(top_h) + 3.0, float(text_w), half_h - 3.0),
        Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft,
        elided1,
    )

    font2 = QFont("Consolas", 9)
    painter.setFont(font2)
    painter.setPen(QColor(203, 213, 225))  # #cbd5e1
    elided2 = painter.fontMetrics().elidedText(line2, Qt.TextElideMode.ElideRight, text_w)
    painter.drawText(
        QRectF(float(pad_x), float(top_h) + half_h, float(text_w), half_h - 3.0),
        Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft,
        elided2,
    )

    painter.end()

    # Convert Format_RGB888 (respecting bytesPerLine stride padding) to contiguous BGR numpy array.
    bpl = frame_img.bytesPerLine()
    ptr = frame_img.constBits()
    ptr.setsize(h * bpl)
    buf = np.frombuffer(ptr, dtype=np.uint8).reshape((h, bpl))
    rgb = buf[:, : w * 3].reshape((h, w, 3))
    return np.ascontiguousarray(rgb[:, :, ::-1])


class MatchVideoRecorder:
    """Records rendered match MP4 plus companion JSONL frame log, 20Hz CSV, timeline CSV, and raw event JPEGs."""

    def __init__(
        self,
        video_dir: Optional[Path] = None,
        *,
        max_videos: int = 10,
        fps: float = 5.0,
        frame_size: Tuple[int, int] = (640, 512),
    ) -> None:
        self.video_dir: Path = Path(video_dir) if video_dir is not None else DEFAULT_VIDEO_DIR
        self.max_videos: int = max(1, int(max_videos))
        self.fps: float = max(1.0, float(fps))
        self.frame_size: Tuple[int, int] = (max(64, int(frame_size[0])), max(64, int(frame_size[1])))

        self._writer: Any = None
        self._current_path: Optional[Path] = None
        self._jsonl_path: Optional[Path] = None
        self._jsonl_fp: Optional[TextIO] = None
        self._config_written: bool = False
        self._tel20hz_path: Optional[Path] = None
        self._tel20hz_fp: Optional[TextIO] = None
        self._tel20hz_writer: Any = None
        self._tel20hz_rows: int = 0
        self._tel20hz_last_seq: int = 0
        self._match_start_uptime_ms: Optional[int] = None
        self._events_dir: Optional[Path] = None
        self._events_saved: int = 0
        self._event_dedup: Dict[Tuple[str, str], int] = {}

        self.start_monotonic: float = 0.0
        self.last_write_monotonic: float = 0.0
        self.frames_written: int = 0
        self.unique_frames: int = 0
        self.jsonl_frames: int = 0
        self._last_stamp: str = ""
        self._same_stamp_seq: int = 0

    @property
    def is_recording(self) -> bool:
        return self._writer is not None

    @property
    def current_path(self) -> Optional[Path]:
        return self._current_path

    @property
    def current_jsonl_path(self) -> Optional[Path]:
        return self._jsonl_path

    @property
    def current_tel20hz_path(self) -> Optional[Path]:
        return self._tel20hz_path

    @property
    def current_events_dir(self) -> Optional[Path]:
        return self._events_dir

    @property
    def tel20hz_rows_written(self) -> int:
        return self._tel20hz_rows

    @property
    def events_saved(self) -> int:
        return self._events_saved

    def elapsed_seconds(self, now_monotonic: Optional[float] = None) -> float:
        if not self.is_recording:
            return 0.0
        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        return max(0.0, now - self.start_monotonic)

    def _next_video_path(self, meta: Optional[Dict[str, Any]]) -> Path:
        self.video_dir.mkdir(parents=True, exist_ok=True)
        meta = meta or {}
        tel = meta.get("telemetry") or {}
        ui = meta.get("ui") or {}

        team_raw = tel.get("team_name") if tel.get("team") else ui.get("team_name", "UNSET")
        team_tok = _sanitize_filename_token(team_raw, default="UNSET")
        zone_raw = tel.get("start_zone") if tel.get("start_zone") is not None else ui.get("start_zone", 0)
        try:
            zone = max(0, int(zone_raw or 0))
        except (TypeError, ValueError):
            zone = 0

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        if stamp == self._last_stamp:
            self._same_stamp_seq += 1
        else:
            self._last_stamp = stamp
            self._same_stamp_seq = 0

        base_stem = f"match_{stamp}_{team_tok}_Z{zone}"
        suffix = self._same_stamp_seq
        while True:
            stem = base_stem if suffix == 0 else f"{base_stem}_{suffix}"
            candidate = self.video_dir / f"{stem}.mp4"
            if not candidate.exists():
                self._same_stamp_seq = suffix
                return candidate
            suffix += 1

    def start(
        self,
        meta: Optional[Dict[str, Any]] = None,
        *,
        config_snapshot: Optional[Dict[str, Any]] = None,
        now_monotonic: Optional[float] = None,
    ) -> Path:
        """Start recording a new MP4 file and companion blackbox logs."""
        if self.is_recording:
            self.stop(now_monotonic=now_monotonic)

        if cv2 is None or np is None:
            raise RuntimeError("OpenCV (cv2) 或 NumPy 未安装，无法录制比赛 MP4 视频。")

        path = self._next_video_path(meta)
        w, h = self.frame_size
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        writer = cv2.VideoWriter(str(path), fourcc, float(self.fps), (w, h))
        if writer is None or not writer.isOpened():
            if writer is not None:
                try:
                    writer.release()
                except Exception:
                    pass
            try:
                if path.exists():
                    path.unlink()
            except OSError:
                pass
            raise RuntimeError(f"无法打开 OpenCV VideoWriter 写入文件: {path}")

        jsonl_p, _, tel20hz_p, events_dir = _companion_paths(path)
        jsonl_fp: Optional[TextIO] = None
        try:
            jsonl_fp = open(jsonl_p, "w", encoding="utf-8")
        except OSError:
            jsonl_fp = None

        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        self._writer = writer
        self._current_path = path
        self._jsonl_path = jsonl_p if jsonl_fp is not None else None
        self._jsonl_fp = jsonl_fp
        self._config_written = False
        self._tel20hz_path = tel20hz_p
        self._tel20hz_fp = None
        self._tel20hz_writer = None
        self._tel20hz_rows = 0
        self._tel20hz_last_seq = 0
        self._match_start_uptime_ms = None
        tel_start = (meta or {}).get("telemetry") or {}
        try:
            start_up = int(tel_start.get("uptime_ms") or 0)
            start_el = int(tel_start.get("match_elapsed_ms") or 0)
            if start_up > 0 and start_el >= 0 and start_up >= start_el:
                self._match_start_uptime_ms = max(0, start_up - start_el)
        except (TypeError, ValueError):
            self._match_start_uptime_ms = None
        self._events_dir = events_dir
        self._events_saved = 0
        self._event_dedup = {}

        self.start_monotonic = now
        self.last_write_monotonic = now
        self.frames_written = 0
        self.unique_frames = 0
        self.jsonl_frames = 0

        if isinstance(config_snapshot, dict) and config_snapshot:
            self.write_config_snapshot(config_snapshot)
        return path

    def write_config_snapshot(self, config_snapshot: Dict[str, Any]) -> bool:
        """Write a one-time active config header line into the match JSONL blackbox."""
        if not self.is_recording or self._jsonl_fp is None or self._config_written:
            return False
        if not isinstance(config_snapshot, dict) or not config_snapshot:
            return False
        rec = {
            "record_type": "config",
            "recorded_at": datetime.now().isoformat(timespec="seconds"),
            "video_file": self._current_path.name if self._current_path is not None else "",
            "config": config_snapshot,
        }
        try:
            self._jsonl_fp.write(json.dumps(rec, ensure_ascii=False) + "\n")
            self._jsonl_fp.flush()
            self._config_written = True
            return True
        except OSError:
            return False

    def write_bgr_frame(
        self,
        bgr_img: Any,
        *,
        meta: Optional[Dict[str, Any]] = None,
        now_monotonic: Optional[float] = None,
    ) -> int:
        """Write a BGR image frame with real-time slot pacing and optional JSONL meta record."""
        if self._writer is None:
            return 0
        if cv2 is None or np is None:
            return 0

        arr = np.asarray(bgr_img)
        if arr.ndim == 2:
            arr = cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
        elif arr.ndim == 3 and arr.shape[2] == 4:
            arr = cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
        elif arr.ndim != 3 or arr.shape[2] != 3:
            raise ValueError(f"Expected 3-channel BGR image, got shape {arr.shape}")

        w, h = self.frame_size
        if arr.shape[1] != w or arr.shape[0] != h:
            arr = cv2.resize(arr, (w, h), interpolation=cv2.INTER_AREA)
        if arr.dtype != np.uint8:
            arr = np.clip(arr, 0, 255).astype(np.uint8)
        arr = np.ascontiguousarray(arr)

        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        if self.unique_frames > 0:
            dt = max(0.0, now - self.last_write_monotonic)
            slots = max(1, min(5, int(round(dt * self.fps))))
        else:
            slots = 1

        frame_start_idx = self.frames_written
        for _ in range(slots):
            self._writer.write(arr)

        self.unique_frames += 1
        self.frames_written += slots
        self.last_write_monotonic = now

        if isinstance(meta, dict) and self._jsonl_fp is not None:
            rec = {
                "record_type": "frame",
                "unique_index": self.unique_frames,
                "video_frame": frame_start_idx,
                "video_t_s": round(frame_start_idx / self.fps, 3),
                "slots": slots,
                "meta": meta,
            }
            try:
                self._jsonl_fp.write(json.dumps(rec, ensure_ascii=False) + "\n")
                self._jsonl_fp.flush()
                self.jsonl_frames += 1
            except OSError:
                pass
        return slots

    def write_telemetry_samples(self, samples: Sequence[Dict[str, Any]]) -> int:
        """Append 20 Hz continuous telemetry rows to the companion CSV during an active match."""
        if not self.is_recording or self._tel20hz_path is None or not samples:
            return 0
        if self._tel20hz_fp is None:
            try:
                self._tel20hz_fp = open(self._tel20hz_path, "w", encoding="utf-8-sig", newline="")
                self._tel20hz_writer = csv.DictWriter(
                    self._tel20hz_fp, fieldnames=TELEMETRY_20HZ_CSV_FIELDS, extrasaction="ignore"
                )
                self._tel20hz_writer.writeheader()
            except OSError:
                self._tel20hz_fp = None
                self._tel20hz_writer = None
                return 0

        written = 0
        min_up = (self._match_start_uptime_ms - 250) if self._match_start_uptime_ms is not None else None
        for row in samples:
            if not isinstance(row, dict):
                continue
            seq = int(row.get("seq", 0) or 0)
            if seq > 0 and seq <= self._tel20hz_last_seq:
                continue
            if seq > self._tel20hz_last_seq:
                self._tel20hz_last_seq = seq
            if min_up is not None and row.get("uptime_ms") is not None:
                try:
                    if int(row["uptime_ms"]) < min_up:
                        continue
                except (TypeError, ValueError):
                    pass
            try:
                self._tel20hz_writer.writerow(row)
                written += 1
            except OSError:
                break
        if written > 0 and self._tel20hz_fp is not None:
            self._tel20hz_rows += written
            try:
                self._tel20hz_fp.flush()
            except OSError:
                pass
        return written

    def save_event_image(
        self,
        *,
        reason: str,
        image_bytes: bytes,
        meta_summary: Optional[Dict[str, Any]] = None,
        match_elapsed_ms: int = 0,
        source: str = "device",
        event_seq: Optional[int] = None,
    ) -> Optional[Path]:
        """Save a raw unboxed anomaly JPEG into ``<match>_events/`` with per-source 1 s deduplication.

        Device-side captures (``source="device"``) are never suppressed by an earlier PC fallback snapshot,
        while redundant PC fallback snapshots are skipped if a device capture for the same reason already landed.
        """
        if not self.is_recording or self._events_dir is None or not image_bytes:
            return None
        reason_tok = _sanitize_filename_token(reason, default="EVENT").lower()
        source_tok = _sanitize_filename_token(source, default="device").lower()
        ms_val = max(0, int(match_elapsed_ms))
        last_same = self._event_dedup.get((source_tok, reason_tok))
        if last_same is not None and abs(ms_val - last_same) < 1000:
            return None
        if source_tok != "device":
            last_dev = self._event_dedup.get(("device", reason_tok))
            if last_dev is not None and abs(ms_val - last_dev) < 1000:
                return None
        self._event_dedup[(source_tok, reason_tok)] = ms_val

        try:
            self._events_dir.mkdir(parents=True, exist_ok=True)
            self._events_saved += 1
            seq_tag = f"s{int(event_seq):03d}" if event_seq is not None else f"n{self._events_saved:03d}"
            fname = f"evt_{self._events_saved:03d}_{reason_tok}_{ms_val:06d}ms_{seq_tag}.jpg"
            out_path = self._events_dir / fname
            out_path.write_bytes(image_bytes)
            idx_rec = {
                "index": self._events_saved,
                "file": fname,
                "reason": reason_tok,
                "source": str(source),
                "event_seq": int(event_seq) if event_seq is not None else None,
                "match_elapsed_ms": ms_val,
                "saved_at": datetime.now().isoformat(timespec="milliseconds"),
                "meta": meta_summary or {},
            }
            with open(self._events_dir / "events_index.jsonl", "a", encoding="utf-8") as fp:
                fp.write(json.dumps(idx_rec, ensure_ascii=False) + "\n")
            return out_path
        except OSError:
            return None

    def stop(
        self,
        *,
        timeline_rows: Optional[Sequence[Dict[str, Any]]] = None,
        now_monotonic: Optional[float] = None,
    ) -> Optional[Dict[str, Any]]:
        """Finalize MP4 and companion logs, export match timeline CSV, drop empty files, and prune old sets."""
        if self._writer is None:
            return None

        writer = self._writer
        path = self._current_path
        jsonl_path = self._jsonl_path
        jsonl_fp = self._jsonl_fp
        tel20hz_path = self._tel20hz_path
        tel20hz_fp = self._tel20hz_fp
        tel20hz_rows = self._tel20hz_rows
        match_start_uptime_ms = self._match_start_uptime_ms
        events_dir = self._events_dir
        events_saved = self._events_saved
        jsonl_frames = self.jsonl_frames
        unique = self.unique_frames
        written = self.frames_written
        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        duration_s = max(0.0, now - self.start_monotonic)

        self._writer = None
        self._current_path = None
        self._jsonl_path = None
        self._jsonl_fp = None
        self._config_written = False
        self._tel20hz_path = None
        self._tel20hz_fp = None
        self._tel20hz_writer = None
        self._tel20hz_rows = 0
        self._tel20hz_last_seq = 0
        self._match_start_uptime_ms = None
        self._events_dir = None
        self._events_saved = 0
        self._event_dedup = {}
        self.frames_written = 0
        self.unique_frames = 0
        self.jsonl_frames = 0

        try:
            writer.release()
        except Exception:
            pass
        if jsonl_fp is not None:
            try:
                jsonl_fp.close()
            except OSError:
                pass
        if tel20hz_fp is not None:
            try:
                tel20hz_fp.close()
            except OSError:
                pass

        saved_path: Optional[Path] = path
        saved_jsonl: Optional[Path] = jsonl_path if (jsonl_path is not None and jsonl_path.exists()) else None
        saved_tel20hz: Optional[Path] = tel20hz_path if (tel20hz_rows > 0 and tel20hz_path is not None and tel20hz_path.exists()) else None
        saved_timeline: Optional[Path] = None
        exported_timeline_count = 0
        saved_events_dir: Optional[Path] = events_dir if (events_saved > 0 and events_dir is not None and events_dir.exists()) else None

        if written == 0 and path is not None:
            try:
                if path.exists():
                    path.unlink()
            except OSError:
                pass
            _remove_companion_artifacts(path)
            saved_path = None
            saved_jsonl = None
            saved_tel20hz = None
            saved_timeline = None
            saved_events_dir = None
            tel20hz_rows = 0
            events_saved = 0
            jsonl_frames = 0
        elif path is not None and timeline_rows:
            filtered_timeline = list(timeline_rows)
            if match_start_uptime_ms is not None:
                min_up = match_start_uptime_ms - 250
                kept_rows: List[Dict[str, Any]] = []
                for r in filtered_timeline:
                    if not isinstance(r, dict):
                        continue
                    raw_up = r.get("uptime_ms")
                    if raw_up is not None:
                        try:
                            if int(raw_up) < min_up:
                                continue
                        except (TypeError, ValueError):
                            pass
                    kept_rows.append(r)
                filtered_timeline = kept_rows
            if filtered_timeline:
                _, timeline_p, _, _ = _companion_paths(path)
                try:
                    saved_timeline = export_step_timeline_csv(timeline_p, filtered_timeline)
                except OSError:
                    saved_timeline = None
                exported_timeline_count = len(filtered_timeline) if saved_timeline is not None else 0
            else:
                exported_timeline_count = 0
        else:
            exported_timeline_count = 0

        pruned = prune_old_videos(self.video_dir, max_videos=self.max_videos)
        return {
            "path": saved_path,
            "jsonl_path": saved_jsonl,
            "jsonl_frames": jsonl_frames,
            "timeline_path": saved_timeline,
            "timeline_rows": exported_timeline_count,
            "tel20hz_path": saved_tel20hz,
            "tel20hz_rows": tel20hz_rows,
            "events_dir": saved_events_dir,
            "events_saved": events_saved,
            "unique_frames": unique,
            "written_frames": written,
            "duration_s": round(duration_s, 2),
            "pruned_count": len(pruned),
        }
