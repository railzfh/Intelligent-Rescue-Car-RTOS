"""PC-side match auto video recorder (renders camera+overlay+HUD into MP4, retains latest N)."""
from __future__ import annotations

from datetime import datetime
from pathlib import Path
import re
import time
from typing import Any, Dict, List, Optional, Tuple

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

_INACTIVE_STATE_NAMES = frozenset({"", "--", "PRE_MATCH", "BENCH_1M", "FINISHED", "FAULT"})
_SAFE_TOKEN_RE = re.compile(r"[^A-Za-z0-9]+")
_TRAILING_NUM_RE = re.compile(r"^(.*?)(?:_(\d+))?$")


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
    """Keep at most ``max_videos`` newest ``match_*.mp4`` files in ``video_dir``."""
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
    """Records rendered match frames to an MP4 file and prunes old recordings beyond ``max_videos``."""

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
        self.start_monotonic: float = 0.0
        self.last_write_monotonic: float = 0.0
        self.frames_written: int = 0
        self.unique_frames: int = 0
        self._last_stamp: str = ""
        self._same_stamp_seq: int = 0

    @property
    def is_recording(self) -> bool:
        return self._writer is not None

    @property
    def current_path(self) -> Optional[Path]:
        return self._current_path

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

    def start(self, meta: Optional[Dict[str, Any]] = None, *, now_monotonic: Optional[float] = None) -> Path:
        """Start recording a new MP4 file. Raises RuntimeError if OpenCV cannot open the writer."""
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

        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        self._writer = writer
        self._current_path = path
        self.start_monotonic = now
        self.last_write_monotonic = now
        self.frames_written = 0
        self.unique_frames = 0
        return path

    def write_bgr_frame(self, bgr_img: Any, *, now_monotonic: Optional[float] = None) -> int:
        """Write a BGR image frame with real-time slot pacing; returns frames written."""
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

        for _ in range(slots):
            self._writer.write(arr)

        self.unique_frames += 1
        self.frames_written += slots
        self.last_write_monotonic = now
        return slots

    def stop(self, *, now_monotonic: Optional[float] = None) -> Optional[Dict[str, Any]]:
        """Finalize and release current recording, drop 0-frame files, and prune old videos."""
        if self._writer is None:
            return None

        writer = self._writer
        path = self._current_path
        unique = self.unique_frames
        written = self.frames_written
        now = time.monotonic() if now_monotonic is None else float(now_monotonic)
        duration_s = max(0.0, now - self.start_monotonic)

        self._writer = None
        self._current_path = None
        self.frames_written = 0
        self.unique_frames = 0

        try:
            writer.release()
        except Exception:
            pass

        saved_path: Optional[Path] = path
        if written == 0 and path is not None:
            try:
                if path.exists():
                    path.unlink()
            except OSError:
                pass
            saved_path = None

        pruned = prune_old_videos(self.video_dir, max_videos=self.max_videos)
        return {
            "path": saved_path,
            "unique_frames": unique,
            "written_frames": written,
            "duration_s": round(duration_s, 2),
            "pruned_count": len(pruned),
        }
