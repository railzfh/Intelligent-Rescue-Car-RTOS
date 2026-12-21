"""PyQt6 desktop control & vision-analysis console for MaixCAM-Pro (Intelligent Rescue Car).

Usage:
    python tools/maixcam_gui.py
    python tools/maixcam_gui.py --host 192.168.137.2 --port 8765
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import sys
import threading
from typing import Any, Callable, Dict, List, Optional, Tuple

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from maixcam.vision import resolve_zone_divider_x
from tools.maixcam_client import (
    DISCOVERY_UDP_PORT,
    MaixClientError,
    MaixDebugClient,
    SshTunnelManager,
    discover_maixcam_devices,
    load_snapshot_bundle,
    pixel_bearing_mrad,
    save_snapshot_bundle,
)
from tools.match_recorder import (
    DEFAULT_VIDEO_DIR,
    MatchVideoRecorder,
    compose_video_frame_bgr,
    detect_meta_anomaly_reason,
    export_step_timeline_csv,
    is_match_active,
)

from PyQt6.QtCore import QBuffer, QIODevice, QPointF, QRectF, Qt, QTimer, QUrl, pyqtSignal
from PyQt6.QtGui import QColor, QDesktopServices, QFont, QImage, QMouseEvent, QPainter, QPen, QPixmap, QPolygonF
from PyQt6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

_LABEL_COLORS = {
    "green": QColor(46, 204, 113),
    "black": QColor(236, 240, 241),
    "orange": QColor(243, 156, 18),
    "cyan": QColor(0, 229, 255),
    "unknown": QColor(255, 71, 87),
    "opponent": QColor(255, 99, 72),
    "red_zone": QColor(231, 76, 60),
    "blue_zone": QColor(52, 152, 219),
    "purple_ramp": QColor(187, 107, 217),
    "blackbar": QColor(255, 240, 40),
}

_APP_STYLE = """
QMainWindow, QWidget {
    background-color: #161a22;
    color: #e6edf3;
    font-family: "Segoe UI", "Microsoft YaHei UI", sans-serif;
    font-size: 12px;
}
QGroupBox {
    border: 1px solid #2c3444;
    border-radius: 6px;
    margin-top: 10px;
    padding: 8px 6px 6px 6px;
    font-weight: 600;
    color: #9fb3c8;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 4px;
}
QPushButton {
    background-color: #263042;
    border: 1px solid #394760;
    border-radius: 5px;
    padding: 5px 10px;
    color: #edf2f7;
    font-weight: 600;
}
QPushButton:hover {
    background-color: #324058;
    border-color: #53698d;
}
QPushButton:pressed {
    background-color: #1f2736;
}
QPushButton:disabled {
    background-color: #1c212c;
    color: #5e6b7e;
    border-color: #252c38;
}
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox, QPlainTextEdit, QTableWidget {
    background-color: #10141b;
    border: 1px solid #2d3748;
    border-radius: 4px;
    padding: 3px 6px;
    color: #e6edf3;
}
QHeaderView::section {
    background-color: #1f2633;
    color: #9fb3c8;
    border: none;
    border-right: 1px solid #2d3748;
    padding: 4px;
    font-weight: 600;
}
QTabWidget::pane {
    border: 1px solid #2c3444;
    border-radius: 4px;
}
QTabBar::tab {
    background-color: #1e2532;
    color: #9fb3c8;
    padding: 6px 12px;
    border-top-left-radius: 4px;
    border-top-right-radius: 4px;
    margin-right: 2px;
}
QTabBar::tab:selected {
    background-color: #2b384e;
    color: #ffffff;
    font-weight: 600;
}
"""


class VisionCanvasWidget(QWidget):
    """Interactive image canvas drawing YOLO boxes, ROIs, zone divider, and cursor geometry."""

    blob_selected = pyqtSignal(int)
    cursor_moved = pyqtSignal(float, float, int)

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setMinimumSize(480, 336)
        self.setMouseTracking(True)
        self._image: Optional[QImage] = None
        self._meta: Dict[str, Any] = {}
        self._selected_blob_index: int = -1
        self._show_boxes = True
        self._show_rois = True
        self._show_divider = True
        self._show_guides = True
        self._show_ground_plan = True
        self._last_draw_rect = QRectF()

    def set_layers(
        self,
        *,
        boxes: bool,
        rois: bool,
        divider: bool,
        guides: bool,
        ground_plan: bool = True,
    ) -> None:
        self._show_boxes = boxes
        self._show_rois = rois
        self._show_divider = divider
        self._show_guides = guides
        self._show_ground_plan = ground_plan
        self.update()

    def set_selected_blob(self, index: int) -> None:
        self._selected_blob_index = index
        self.update()

    def set_snapshot(self, image_bytes: bytes, meta: Dict[str, Any]) -> None:
        self._meta = meta or {}
        if image_bytes:
            img = QImage()
            if img.loadFromData(image_bytes):
                self._image = img
            else:
                self._image = None
        else:
            self._image = None
        self._selected_blob_index = -1
        self.update()

    def _frame_dimensions(self) -> Tuple[int, int]:
        cam = self._meta.get("camera") or {}
        w = int(cam.get("width") or (self._image.width() if self._image is not None else 320))
        h = int(cam.get("height") or (self._image.height() if self._image is not None else 224))
        return max(1, w), max(1, h)

    def _compute_target_rect(self, target_w: int, target_h: int) -> QRectF:
        fw, fh = self._frame_dimensions()
        scale = min(target_w / float(fw), target_h / float(fh))
        dw = fw * scale
        dh = fh * scale
        ox = 0.5 * (target_w - dw)
        oy = 0.5 * (target_h - dh)
        return QRectF(ox, oy, dw, dh)

    def _draw_scene(self, painter: QPainter, rect: QRectF) -> None:
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)

        if self._image is not None:
            painter.drawPixmap(rect, QPixmap.fromImage(self._image), QRectF(self._image.rect()))
        else:
            painter.fillRect(rect, QColor(18, 22, 30))
            painter.setPen(QColor(120, 134, 156))
            painter.drawText(
                rect,
                Qt.AlignmentFlag.AlignCenter,
                "等待抓图...\n点击「单帧抓拍」或开启「自动连拍」",
            )

        if not self._meta:
            return

        fw, fh = self._frame_dimensions()
        sx = rect.width() / float(fw)
        sy = rect.height() / float(fh)
        ox, oy = rect.left(), rect.top()
        cam = self._meta.get("camera") or {}
        tel = self._meta.get("telemetry") or {}

        def map_x(px: float) -> float:
            return ox + px * sx

        def map_y(py: float) -> float:
            return oy + py * sy

        near_active = bool(tel.get("camera_near"))

        # 1. Center vertical crosshair
        if self._show_guides:
            pen_guide = QPen(QColor(148, 163, 184, 140), 1, Qt.PenStyle.DashLine)
            painter.setPen(pen_guide)
            cx = map_x(0.5 * fw)
            painter.drawLine(QPointF(cx, oy), QPointF(cx, rect.bottom()))

        # 2. Near-view two-zone split (only in NEAR view): FRONT (above bar) + CORRAL (inside bar)
        if self._show_rois and near_active:
            roi_specs = (
                ("FRONT", cam.get("near_drop_roi"), QColor(0, 229, 255, 220), Qt.PenStyle.DashLine),
                ("CORRAL", cam.get("near_corral_roi"), QColor(46, 204, 113, 220), Qt.PenStyle.SolidLine),
            )
            for name, roi, col, style in roi_specs:
                if not roi or len(roi) != 4:
                    continue
                painter.setPen(QPen(col, 1.8, style))
                r = QRectF(map_x(roi[0]), map_y(roi[1]), roi[2] * sx, roi[3] * sy)
                painter.drawRect(r)
                painter.drawText(QPointF(r.left() + 4, max(oy + 13.0, r.top() + 13.0)), name)

        # 3. Detection boxes + ground contact point + safe-zone divider
        blobs = self._meta.get("blobs") or []
        label_font = QFont("Consolas", 9, QFont.Weight.Bold)
        painter.setFont(label_font)
        for idx, b in enumerate(blobs):
            lbl = str(b.get("label", "unknown"))
            if near_active and lbl == "blackbar":
                continue
            bx, by, bw, bh = float(b["x"]), float(b["y"]), float(b["w"]), float(b["h"])
            r = QRectF(map_x(bx), map_y(by), max(2.0, bw * sx), max(2.0, bh * sy))
            is_sel = idx == self._selected_blob_index
            base_col = _LABEL_COLORS.get(lbl, QColor(241, 196, 15))

            if self._show_boxes or is_sel:
                pen_col = QColor(255, 234, 0) if is_sel else base_col
                width = 3.0 if is_sel else (2.4 if lbl in ("cyan", "unknown") else 1.8)
                painter.setPen(QPen(pen_col, width))
                painter.drawRect(r)

                score = b.get("score")
                src = "Y" if b.get("from_yolo") else "L"
                tag = f"#{idx} {lbl}({src})"
                if score is not None:
                    tag += f" {float(score):.2f}"
                if near_active:
                    if b.get("in_corral"):
                        tag += " [CORRAL]"
                    elif b.get("in_drop") and lbl in ("green", "black", "orange", "cyan"):
                        tag += " [FRONT]"
                elif lbl in ("green", "black", "orange", "cyan", "red_zone", "blue_zone", "purple_ramp"):
                    tag += f" y2={int(b.get('y2', round(by + bh)))}"

                tag_y = max(oy + 14.0, r.top() - 4.0)
                text_w = max(48.0, float(painter.fontMetrics().horizontalAdvance(tag)) + 8.0)
                bg_rect = QRectF(r.left(), tag_y - 12.0, text_w, 15.0)
                painter.fillRect(bg_rect, QColor(12, 16, 24, 195))
                painter.setPen(pen_col)
                painter.drawText(QPointF(r.left() + 3.0, tag_y), tag)

                # Ground-contact point (cx, y2) for blocks
                if lbl in ("green", "black", "orange", "cyan"):
                    gx = map_x(float(b.get("cx", bx + 0.5 * bw)))
                    gy = map_y(float(b.get("y2", by + bh)))
                    painter.setBrush(pen_col)
                    painter.drawEllipse(QPointF(gx, gy), 3.0, 3.0)
                    painter.setBrush(Qt.BrushStyle.NoBrush)

            if self._show_divider and (not near_active) and lbl in ("red_zone", "blue_zone"):
                div_val, div_mode = resolve_zone_divider_x(bx, bx + bw, b.get("divider_x"), int(fw))
                mat_left = bool(
                    cam.get("material_half_on_left_red", True)
                    if lbl == "red_zone"
                    else cam.get("material_half_on_left_blue", True)
                )
                left_lbl, right_lbl = ("MAT", "CAS") if mat_left else ("CAS", "MAT")
                mid_y = r.top() + 0.5 * r.height()
                if div_mode in ("left_clip", "right_clip"):
                    only_lbl = right_lbl if div_mode == "left_clip" else left_lbl
                    painter.setPen(QColor(255, 255, 255))
                    painter.drawText(QPointF(0.5 * (r.left() + r.right()) - 12.0, mid_y), only_lbl)
                else:
                    div_px = map_x(div_val)
                    div_col = QColor(255, 193, 7) if div_mode == "yolo" else QColor(255, 255, 255, 180)
                    painter.setPen(QPen(div_col, 2.0 if div_mode == "yolo" else 1.2, Qt.PenStyle.SolidLine))
                    painter.drawLine(QPointF(div_px, r.top()), QPointF(div_px, r.bottom()))
                    painter.setPen(QColor(255, 255, 255))
                    painter.drawText(QPointF(0.5 * (r.left() + div_px) - 12.0, mid_y), left_lbl)
                    painter.drawText(QPointF(0.5 * (div_px + r.right()) - 12.0, mid_y), right_lbl)

        # 4. FAR-view ground-plane homography local path plan overlay
        ground_plan = self._meta.get("ground_plan")
        if self._show_ground_plan and (not near_active) and isinstance(ground_plan, dict):
            painter.save()
            painter.setClipRect(rect)

            # 4a0. Solved true 66x36 cm safe-zone polygon, front ramp edge, center divider, and front-edge aim dot
            zone_quad = ground_plan.get("zone_quad_px") or []
            if len(zone_quad) >= 3:
                q_poly = QPolygonF([QPointF(map_x(float(pt[0])), map_y(float(pt[1]))) for pt in zone_quad])
                painter.setPen(QPen(QColor(0, 255, 255, 215), 1.8, Qt.PenStyle.SolidLine))
                painter.setBrush(QColor(0, 255, 255, 22))
                painter.drawPolygon(q_poly)
            zone_front = ground_plan.get("zone_front_edge_px") or []
            if len(zone_front) == 2:
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.setPen(QPen(QColor(255, 230, 0, 245), 2.8, Qt.PenStyle.SolidLine))
                painter.drawLine(
                    QPointF(map_x(float(zone_front[0][0])), map_y(float(zone_front[0][1]))),
                    QPointF(map_x(float(zone_front[1][0])), map_y(float(zone_front[1][1]))),
                )
            zone_div = ground_plan.get("zone_divider_px") or []
            if len(zone_div) == 2:
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.setPen(QPen(QColor(255, 165, 0, 225), 1.8, Qt.PenStyle.DashLine))
                painter.drawLine(
                    QPointF(map_x(float(zone_div[0][0])), map_y(float(zone_div[0][1]))),
                    QPointF(map_x(float(zone_div[1][0])), map_y(float(zone_div[1][1]))),
                )

            # 4a. Inflated ground obstacle rings (hard: cyan/red dashed; soft: amber dashed)
            for obs in ground_plan.get("obstacles") or []:
                edge_px = obs.get("edge_px") or []
                if len(edge_px) < 3:
                    continue
                kind = str(obs.get("kind", ""))
                is_hard = bool(obs.get("hard", kind in ("cyan", "opponent")))
                if kind == "cyan":
                    ring_pen = QPen(QColor(0, 229, 255, 225), 1.8, Qt.PenStyle.DashLine)
                    ring_fill = QColor(255, 71, 87, 38)
                elif is_hard:
                    ring_pen = QPen(QColor(255, 71, 87, 225), 1.8, Qt.PenStyle.DashLine)
                    ring_fill = QColor(255, 71, 87, 42)
                else:
                    ring_pen = QPen(QColor(245, 158, 11, 210), 1.5, Qt.PenStyle.DashLine)
                    ring_fill = QColor(245, 158, 11, 30)
                poly = QPolygonF([QPointF(map_x(float(pt[0])), map_y(float(pt[1]))) for pt in edge_px])
                painter.setPen(ring_pen)
                painter.setBrush(ring_fill)
                painter.drawPolygon(poly)

            # 4b. Planned ground polyline curve (bright lime-green thick line)
            path_px = ground_plan.get("path_px") or []
            if len(path_px) >= 2:
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.setPen(QPen(QColor(132, 255, 0, 235), 2.8, Qt.PenStyle.SolidLine))
                path_poly = QPolygonF([QPointF(map_x(float(pt[0])), map_y(float(pt[1]))) for pt in path_px])
                painter.drawPolyline(path_poly)

            # 4b2. Solved true front-edge aim dot (cyan/yellow bullseye)
            if ground_plan.get("zone_fit_ok"):
                hm_px = ground_plan.get("home_px")
                if isinstance(hm_px, (list, tuple)) and len(hm_px) == 2:
                    hx_pt = map_x(float(hm_px[0]))
                    hy_pt = map_y(float(hm_px[1]))
                    painter.setPen(QPen(QColor(15, 23, 42, 235), 1.6))
                    painter.setBrush(QColor(0, 255, 255, 245))
                    painter.drawEllipse(QPointF(hx_pt, hy_pt), 5.0, 5.0)

            # 4c. Stand-off point marker (magenta diamond)
            so_px = ground_plan.get("standoff_px")
            if isinstance(so_px, (list, tuple)) and len(so_px) == 2:
                sx_pt = map_x(float(so_px[0]))
                sy_pt = map_y(float(so_px[1]))
                d_rad = 6.0
                diamond = QPolygonF(
                    [
                        QPointF(sx_pt, sy_pt - d_rad),
                        QPointF(sx_pt + d_rad, sy_pt),
                        QPointF(sx_pt, sy_pt + d_rad),
                        QPointF(sx_pt - d_rad, sy_pt),
                    ]
                )
                painter.setPen(QPen(QColor(255, 255, 255, 230), 1.4))
                painter.setBrush(QColor(232, 121, 249, 230))
                painter.drawPolygon(diamond)

            # 4d. Pure Pursuit lookahead target dot (yellow circle)
            la_px = ground_plan.get("lookahead_px")
            if isinstance(la_px, (list, tuple)) and len(la_px) == 2:
                lx_pt = map_x(float(la_px[0]))
                ly_pt = map_y(float(la_px[1]))
                painter.setPen(QPen(QColor(15, 23, 42, 230), 1.5))
                painter.setBrush(QColor(250, 204, 21, 245))
                painter.drawEllipse(QPointF(lx_pt, ly_pt), 5.0, 5.0)

            # 4e. Compact top-left status badge
            mode = str(ground_plan.get("mode", "direct"))
            plan_err = int(ground_plan.get("planned_home_err_mrad", 0) or 0)
            raw_err = int(ground_plan.get("raw_home_err_mrad", 0) or 0)
            hard_clear = bool(ground_plan.get("hard_clear", True))
            fit_tag = ""
            if ground_plan.get("zone_fit_ok"):
                fit_tag = " | FIT+BB" if ground_plan.get("zone_fit_used_bb") else " | FIT"
            badge = f"PLAN: {mode} | err {plan_err:+d}mrad (raw {raw_err:+d}){fit_tag}"
            badge_font = QFont("Consolas", 9, QFont.Weight.Bold)
            painter.setFont(badge_font)
            badge_w = max(140.0, float(painter.fontMetrics().horizontalAdvance(badge)) + 12.0)
            badge_rect = QRectF(ox + 6.0, oy + 6.0, badge_w, 18.0)
            painter.fillRect(badge_rect, QColor(12, 16, 24, 205))
            badge_col = QColor(132, 255, 0) if hard_clear else QColor(248, 113, 113)
            painter.setPen(badge_col)
            painter.drawText(QPointF(ox + 12.0, oy + 19.0), badge)
            painter.restore()

    def paintEvent(self, event) -> None:
        _ = event
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor(11, 14, 20))
        rect = self._compute_target_rect(self.width(), self.height())
        self._last_draw_rect = rect
        self._draw_scene(painter, rect)
        painter.end()

    def render_overlay_qimage(self, scale: int = 2) -> QImage:
        fw, fh = self._frame_dimensions()
        out_img = QImage(fw * scale, fh * scale, QImage.Format.Format_ARGB32)
        out_img.fill(QColor(11, 14, 20))
        painter = QPainter(out_img)
        self._draw_scene(painter, QRectF(0, 0, out_img.width(), out_img.height()))
        painter.end()
        return out_img

    def render_overlay_png_bytes(self, scale: int = 2) -> bytes:
        out_img = self.render_overlay_qimage(scale=scale)
        buf = QBuffer()
        buf.open(QIODevice.OpenModeFlag.WriteOnly)
        out_img.save(buf, "PNG")
        return bytes(buf.data())

    def _widget_to_camera_px(self, pos: QPointF) -> Optional[Tuple[float, float]]:
        rect = self._last_draw_rect
        if rect.width() <= 1.0 or rect.height() <= 1.0 or not rect.contains(pos):
            return None
        fw, fh = self._frame_dimensions()
        px_x = (pos.x() - rect.left()) * fw / rect.width()
        px_y = (pos.y() - rect.top()) * fh / rect.height()
        return max(0.0, min(fw - 1.0, px_x)), max(0.0, min(fh - 1.0, px_y))

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        mapped = self._widget_to_camera_px(event.position())
        if mapped is not None:
            px_x, px_y = mapped
            bearing_mrad = pixel_bearing_mrad(px_x, self._meta.get("camera"))
            self.cursor_moved.emit(px_x, px_y, bearing_mrad)
        super().mouseMoveEvent(event)

    def mousePressEvent(self, event: QMouseEvent) -> None:
        if event.button() == Qt.MouseButton.LeftButton:
            mapped = self._widget_to_camera_px(event.position())
            if mapped is not None:
                px_x, px_y = mapped
                tel = self._meta.get("telemetry") or {}
                near_active = bool(tel.get("camera_near"))
                blobs = self._meta.get("blobs") or []
                hits: List[Tuple[int, int]] = []
                for idx, b in enumerate(blobs):
                    if near_active and str(b.get("label", "")) == "blackbar":
                        continue
                    if b["x"] <= px_x <= b["x"] + b["w"] and b["y"] <= px_y <= b["y"] + b["h"]:
                        hits.append((max(1, int(b["w"]) * int(b["h"])), idx))
                if hits:
                    hits.sort()
                    best_idx = hits[0][1]
                    self._selected_blob_index = best_idx
                    self.blob_selected.emit(best_idx)
                    self.update()
                else:
                    self._selected_blob_index = -1
                    self.blob_selected.emit(-1)
                    self.update()
        super().mousePressEvent(event)


class MaixCamGuiWindow(QMainWindow):
    """Main PC graphical console for MaixCAM snapshot analysis and remote control."""

    _async_result = pyqtSignal(str, bool, object)

    def __init__(
        self,
        *,
        initial_host: str = "",
        initial_port: int = 8765,
        save_dir: Optional[Path] = None,
        video_dir: Optional[Path] = None,
        auto_discover: bool = True,
    ) -> None:
        super().__init__()
        self.setWindowTitle("MaixCAM-Pro 救援小车视觉与远程控制台")
        self.resize(1360, 840)
        self.setStyleSheet(_APP_STYLE)

        self._tunnel = SshTunnelManager()
        self._save_dir = save_dir or (REPO_ROOT / "build" / "maixcam_snaps")
        if video_dir is not None:
            self._video_dir = Path(video_dir)
        elif save_dir is not None:
            self._video_dir = Path(save_dir) / "maixcam_videos"
        else:
            self._video_dir = DEFAULT_VIDEO_DIR
        self._recorder = MatchVideoRecorder(self._video_dir, max_videos=10, fps=5.0, frame_size=(640, 512))
        self._rec_start_failed = False
        self._cached_device_config: Optional[Dict[str, Any]] = None
        self._last_meta: Dict[str, Any] = {}
        self._latest_snapshot: Optional[Dict[str, Any]] = None
        self._inflight: set[str] = set()
        self._config_locked = False
        self._run_mode_is_bench = False
        self._status_poll_errored = False
        self._snapshot_poll_errored = False
        self._timeline_rows: List[Dict[str, Any]] = []
        self._timeline_last_seq: int = 0
        self._timeline_last_fallback_key: Optional[Tuple[Any, ...]] = None
        self._timeline_local_seq: int = 0
        self._tel_ring_last_seq: int = 0
        self._last_seen_tel_seq: int = 0
        self._event_snap_last_seq: int = 0
        self._last_seen_event_seq: int = 0
        self._rec_timeline_start_seq: int = 0
        self._rec_prev_state: int = 0
        self._rec_prev_step_code: int = 0
        self._auto_tel_started_for_match: bool = False

        self._live_timer = QTimer(self)
        self._live_timer.timeout.connect(self._on_live_tick)
        self._tel_timer = QTimer(self)
        self._tel_timer.timeout.connect(self._on_tel_tick)
        self._rec_timer = QTimer(self)
        self._rec_timer.timeout.connect(self._on_rec_tick)
        self._async_result.connect(self._handle_async_result)

        self._build_ui(initial_host, initial_port)
        self._on_conn_mode_changed()
        if auto_discover and not initial_host.strip():
            QTimer.singleShot(150, self.request_discover)

    def _build_ui(self, initial_host: str, initial_port: int) -> None:
        root = QWidget(self)
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(8, 8, 8, 8)
        outer.setSpacing(6)

        # ---- 1. Top Connection Bar ----
        conn_bar = QFrame()
        conn_bar.setStyleSheet("QFrame { background-color: #1c222e; border: 1px solid #2c3444; border-radius: 6px; }")
        conn_layout = QHBoxLayout(conn_bar)
        conn_layout.setContentsMargins(8, 6, 8, 6)
        conn_layout.setSpacing(6)

        self.cmb_conn_mode = QComboBox()
        self.cmb_conn_mode.addItems(["直连 (IP:调试端口)", "SSH 隧道 (经22转发)"])
        self.cmb_conn_mode.currentIndexChanged.connect(self._on_conn_mode_changed)

        self.cmb_host = QComboBox()
        self.cmb_host.setEditable(True)
        self.cmb_host.setInsertPolicy(QComboBox.InsertPolicy.NoInsert)
        self.cmb_host.setFixedWidth(165)
        self.edt_host = self.cmb_host.lineEdit()
        self.edt_host.setPlaceholderText("输入或自动发现 MaixCAM IP")
        if initial_host.strip():
            self.cmb_host.addItem(initial_host.strip())
            self.edt_host.setText(initial_host.strip())

        self.btn_discover = QPushButton("自动发现")
        self.btn_discover.setToolTip(f"向局域网广播 UDP {DISCOVERY_UDP_PORT} 自动搜索正在运行的 MaixCAM IP")
        self.btn_discover.clicked.connect(self.request_discover)

        self.spn_remote_port = QSpinBox()
        self.spn_remote_port.setRange(1, 65535)
        self.spn_remote_port.setValue(initial_port)
        self.spn_remote_port.setFixedWidth(68)
        self.spn_remote_port.setToolTip("MaixCAM 视觉程序内建的 HTTP 调试端口（默认 8765，不是 SSH 22 端口）")

        self.spn_ssh_port = QSpinBox()
        self.spn_ssh_port.setRange(1, 65535)
        self.spn_ssh_port.setValue(22)
        self.spn_ssh_port.setFixedWidth(56)
        self.spn_ssh_port.setToolTip("MaixCAM Linux SSH 端口（默认 22，仅 SSH 隧道模式使用）")

        self.edt_ssh_user = QLineEdit("root")
        self.edt_ssh_user.setFixedWidth(56)

        self.spn_local_port = QSpinBox()
        self.spn_local_port.setRange(1, 65535)
        self.spn_local_port.setValue(initial_port)
        self.spn_local_port.setFixedWidth(68)
        self.spn_local_port.setToolTip("电脑本机 127.0.0.1 的转发监听端口（默认 8765）")

        self.btn_ping = QPushButton("测试连接")
        self.btn_ping.clicked.connect(lambda _chk=False: self.request_status(silent=False))
        self.btn_tunnel_bg = QPushButton("后台建隧道")
        self.btn_tunnel_bg.clicked.connect(self._start_bg_tunnel)
        self.btn_tunnel_term = QPushButton("终端开隧道(输密码)")
        self.btn_tunnel_term.clicked.connect(self._start_term_tunnel)
        self.btn_tunnel_stop = QPushButton("断开隧道")
        self.btn_tunnel_stop.clicked.connect(self._stop_tunnel)

        self.lbl_conn_status = QLabel("未连接")
        self.lbl_conn_status.setStyleSheet("color: #f39c12; font-weight: 700; padding: 0 6px;")

        conn_layout.addWidget(QLabel("模式:"))
        conn_layout.addWidget(self.cmb_conn_mode)
        conn_layout.addWidget(QLabel("IP:"))
        conn_layout.addWidget(self.cmb_host)
        conn_layout.addWidget(self.btn_discover)
        conn_layout.addWidget(QLabel("调试端口:"))
        conn_layout.addWidget(self.spn_remote_port)
        self.lbl_ssh_port = QLabel("SSH端口:")
        self.lbl_ssh_user = QLabel("用户:")
        self.lbl_local_port = QLabel("本地端口:")
        conn_layout.addWidget(self.lbl_ssh_port)
        conn_layout.addWidget(self.spn_ssh_port)
        conn_layout.addWidget(self.lbl_ssh_user)
        conn_layout.addWidget(self.edt_ssh_user)
        conn_layout.addWidget(self.lbl_local_port)
        conn_layout.addWidget(self.spn_local_port)
        conn_layout.addWidget(self.btn_tunnel_bg)
        conn_layout.addWidget(self.btn_tunnel_term)
        conn_layout.addWidget(self.btn_tunnel_stop)
        conn_layout.addWidget(self.btn_ping)
        conn_layout.addStretch(1)
        conn_layout.addWidget(self.lbl_conn_status)
        outer.addWidget(conn_bar)

        # ---- 2. Live Telemetry Pill Strip ----
        hud_bar = QFrame()
        hud_bar.setStyleSheet("QFrame { background-color: #12161f; border: 1px solid #262e3d; border-radius: 5px; }")
        hud_layout = QHBoxLayout(hud_bar)
        hud_layout.setContentsMargins(10, 4, 10, 4)
        hud_layout.setSpacing(14)

        self.lbl_hud_team = QLabel("队色: --")
        self.lbl_hud_state = QLabel("状态: --")
        self.lbl_hud_lock = QLabel("SETUP")
        self.lbl_hud_view = QLabel("视角: --")
        self.lbl_hud_light = QLabel("补光: --")
        self.lbl_hud_batt = QLabel("电池: --V")
        self.lbl_hud_link = QLabel("链路: --")
        self.lbl_hud_fault = QLabel("故障: 0x0")
        for lbl in (
            self.lbl_hud_team,
            self.lbl_hud_state,
            self.lbl_hud_lock,
            self.lbl_hud_view,
            self.lbl_hud_light,
            self.lbl_hud_batt,
            self.lbl_hud_link,
            self.lbl_hud_fault,
        ):
            lbl.setStyleSheet("font-weight: 600; color: #cbd5e1;")
            hud_layout.addWidget(lbl)
        hud_layout.addStretch(1)
        outer.addWidget(hud_bar)

        # ---- 2b. Live Execution Step Banner (Zero-JPEG Telemetry Dashboard) ----
        step_bar = QFrame()
        step_bar.setStyleSheet("QFrame { background-color: #101826; border: 1px solid #2b3a55; border-radius: 6px; }")
        step_h = QHBoxLayout(step_bar)
        step_h.setContentsMargins(10, 6, 10, 6)
        step_h.setSpacing(10)

        step_text_v = QVBoxLayout()
        step_text_v.setContentsMargins(0, 0, 0, 0)
        step_text_v.setSpacing(2)
        self.lbl_step_main = QLabel("当前执行: 等待遥测连接...（开启右侧「遥测跟踪」可免抓图实时监控每一步）")
        self.lbl_step_main.setStyleSheet("font-size: 13px; font-weight: 700; color: #38bdf8;")
        self.lbl_step_detail = QLabel("动作: -- | 俯仰: --µs | 复推: 0 (NORMAL) | 门: -- | 相机: -- | 视觉: -- | 首单: --")
        self.lbl_step_detail.setStyleSheet("font-size: 11px; color: #94a3b8; font-family: Consolas, monospace;")
        step_text_v.addWidget(self.lbl_step_main)
        step_text_v.addWidget(self.lbl_step_detail)
        step_h.addLayout(step_text_v, 1)

        self.btn_tel_live = QPushButton("开启遥测跟踪")
        self.btn_tel_live.setCheckable(True)
        self.btn_tel_live.setToolTip("仅轮询 /api/status 轻量 JSON（不编码 JPEG，零视觉开销），实时跟踪小车当前运行函数与步骤时间线")
        self.btn_tel_live.toggled.connect(self._on_tel_live_toggled)

        self.cmb_tel_rate = QComboBox()
        self.cmb_tel_rate.addItems(["5 Hz (0.2s)", "2 Hz (0.5s)", "10 Hz (0.1s)", "1 Hz (1.0s)"])
        self.cmb_tel_rate.setCurrentIndex(0)
        self.cmb_tel_rate.setFixedWidth(100)
        self.cmb_tel_rate.currentIndexChanged.connect(self._update_tel_interval)

        step_h.addWidget(self.btn_tel_live)
        step_h.addWidget(self.cmb_tel_rate)
        outer.addWidget(step_bar)

        # ---- 3. Main Horizontal Splitter (Left Vision+Data | Right Controls) ----
        h_split = QSplitter(Qt.Orientation.Horizontal)
        outer.addWidget(h_split, 1)

        # Left vertical splitter: Canvas+Toolbar on top, Blobs/Telemetry/JSON tabs below
        left_split = QSplitter(Qt.Orientation.Vertical)
        h_split.addWidget(left_split)

        canvas_wrap = QWidget()
        canvas_v = QVBoxLayout(canvas_wrap)
        canvas_v.setContentsMargins(0, 0, 0, 0)
        canvas_v.setSpacing(5)

        self.canvas = VisionCanvasWidget()
        self.canvas.cursor_moved.connect(self._on_cursor_moved)
        self.canvas.blob_selected.connect(self._on_canvas_blob_selected)
        canvas_v.addWidget(self.canvas, 1)

        # Canvas action toolbar
        tb1 = QHBoxLayout()
        tb1.setSpacing(6)
        self.btn_grab = QPushButton("单帧抓拍")
        self.btn_grab.setStyleSheet("background-color: #1f6feb; border-color: #388bfd;")
        self.btn_grab.clicked.connect(lambda _chk=False: self.request_snapshot())

        self.btn_live = QPushButton("开启连拍")
        self.btn_live.setCheckable(True)
        self.btn_live.toggled.connect(self._on_live_toggled)

        self.cmb_live_rate = QComboBox()
        self.cmb_live_rate.addItems(["1 Hz (1.0s)", "2 Hz (0.5s)", "5 Hz (0.2s)", "0.5 Hz (2.0s)"])
        self.cmb_live_rate.setCurrentIndex(1)
        self.cmb_live_rate.currentIndexChanged.connect(self._update_live_interval)

        self.btn_save = QPushButton("保存本帧")
        self.btn_save.clicked.connect(self.save_current_snapshot)
        self.chk_auto_save = QCheckBox("连拍自动保存")
        self.btn_load = QPushButton("加载离线快照")
        self.btn_load.clicked.connect(self._load_offline_snapshot)
        self.btn_pick_dir = QPushButton("保存目录")
        self.btn_pick_dir.clicked.connect(self._pick_save_dir)

        self.chk_auto_record = QCheckBox("比赛自动录屏(留10个)")
        self.chk_auto_record.setChecked(True)
        self.chk_auto_record.setToolTip(
            "开启「遥测跟踪」或「连拍」后，检测到车上按 PA15 进入正式比赛自动开始录屏，"
            "再次按 PA15 / 3 分钟到 / 故障停机自动保存 .mp4，最多保留最近 10 个"
        )
        self.chk_auto_record.toggled.connect(self._on_auto_record_toggled)

        self.lbl_rec_status = QLabel("录屏: 待机")
        self.lbl_rec_status.setStyleSheet("color: #94a3b8; font-weight: 600; padding: 0 4px;")

        self.btn_open_videos = QPushButton("录像目录")
        self.btn_open_videos.setToolTip("打开电脑端自动保存的比赛录像目录（最多保留最近 10 个 .mp4）")
        self.btn_open_videos.clicked.connect(self._open_video_dir)

        tb1.addWidget(self.btn_grab)
        tb1.addWidget(self.btn_live)
        tb1.addWidget(self.cmb_live_rate)
        tb1.addWidget(self.btn_save)
        tb1.addWidget(self.chk_auto_save)
        tb1.addWidget(self.btn_load)
        tb1.addWidget(self.btn_pick_dir)
        tb1.addWidget(self.chk_auto_record)
        tb1.addWidget(self.lbl_rec_status)
        tb1.addWidget(self.btn_open_videos)
        tb1.addStretch(1)
        canvas_v.addLayout(tb1)

        # Layer checkboxes + live cursor pixel/geometry readout
        tb2 = QHBoxLayout()
        tb2.setSpacing(10)
        self.chk_boxes = QCheckBox("检测框")
        self.chk_boxes.setChecked(True)
        self.chk_rois = QCheckBox("近视 ROI")
        self.chk_rois.setChecked(True)
        self.chk_divider = QCheckBox("安全区中线")
        self.chk_divider.setChecked(True)
        self.chk_guides = QCheckBox("中心准星")
        self.chk_guides.setChecked(True)
        self.chk_ground_plan = QCheckBox("地面规划")
        self.chk_ground_plan.setChecked(True)
        for chk in (self.chk_boxes, self.chk_rois, self.chk_divider, self.chk_guides, self.chk_ground_plan):
            chk.toggled.connect(self._sync_canvas_layers)
            tb2.addWidget(chk)
        tb2.addStretch(1)
        self.lbl_cursor = QLabel("光标: px=(--, --) | 偏角: -- mrad")
        self.lbl_cursor.setStyleSheet("color: #7dd3fc; font-family: Consolas, monospace;")
        tb2.addWidget(self.lbl_cursor)
        canvas_v.addLayout(tb2)

        left_split.addWidget(canvas_wrap)

        # Bottom Data Tabs
        self.tabs = QTabWidget()
        self.tbl_blobs = QTableWidget(0, 8)
        self.tbl_blobs.setHorizontalHeaderLabels(
            ["#", "类别", "来源", "置信度", "框 (x,y,w,h)", "底中 (cx,y2)", "偏角 mrad", "围框/中线"]
        )
        self.tbl_blobs.verticalHeader().setVisible(False)
        self.tbl_blobs.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.tbl_blobs.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.tbl_blobs.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_blobs.horizontalHeader().setStretchLastSection(True)
        self.tbl_blobs.itemSelectionChanged.connect(self._on_table_selection_changed)
        self.tabs.addTab(self.tbl_blobs, "检测框 (0)")

        # Tab 1: Live Mission Execution Step Timeline
        timeline_tab = QWidget()
        tl_v = QVBoxLayout(timeline_tab)
        tl_v.setContentsMargins(4, 4, 4, 4)
        tl_v.setSpacing(4)
        tl_bar = QHBoxLayout()
        tl_bar.setSpacing(6)
        self.btn_timeline_clear = QPushButton("清空时间线")
        self.btn_timeline_clear.clicked.connect(self.clear_step_timeline)
        self.btn_timeline_export = QPushButton("导出 CSV")
        self.btn_timeline_export.clicked.connect(self._export_timeline_csv)
        self.chk_timeline_autoscroll = QCheckBox("自动滚动到最新")
        self.chk_timeline_autoscroll.setChecked(True)
        self.lbl_timeline_hint = QLabel("设备端 20 Hz 无丢帧缓存，切换状态/子阶段自动追加一行")
        self.lbl_timeline_hint.setStyleSheet("color: #94a3b8; font-size: 11px;")
        tl_bar.addWidget(self.btn_timeline_clear)
        tl_bar.addWidget(self.btn_timeline_export)
        tl_bar.addWidget(self.chk_timeline_autoscroll)
        tl_bar.addStretch(1)
        tl_bar.addWidget(self.lbl_timeline_hint)
        tl_v.addLayout(tl_bar)

        self.tbl_timeline = QTableWidget(0, 8)
        self.tbl_timeline.setHorizontalHeaderLabels(
            ["#", "赛时(s)", "主状态", "Sub", "当前执行函数 / 步骤说明", "底盘动作", "计数/恢复", "耗时 / 速度"]
        )
        self.tbl_timeline.verticalHeader().setVisible(False)
        self.tbl_timeline.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
        self.tbl_timeline.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self.tbl_timeline.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self.tbl_timeline.horizontalHeader().setSectionResizeMode(4, QHeaderView.ResizeMode.Stretch)
        tl_v.addWidget(self.tbl_timeline, 1)
        self.tabs.addTab(timeline_tab, "步骤时间线 (0)")

        self.txt_state = QPlainTextEdit()
        self.txt_state.setReadOnly(True)
        self.txt_state.setFont(QFont("Consolas", 10))
        self.tabs.addTab(self.txt_state, "视觉与遥测详情")

        json_tab = QWidget()
        json_v = QVBoxLayout(json_tab)
        json_v.setContentsMargins(4, 4, 4, 4)
        btn_copy_json = QPushButton("复制当前帧完整 JSON（可直接发给分析脚本）")
        btn_copy_json.clicked.connect(self._copy_json_to_clipboard)
        self.txt_json = QPlainTextEdit()
        self.txt_json.setReadOnly(True)
        self.txt_json.setFont(QFont("Consolas", 9))
        json_v.addWidget(btn_copy_json)
        json_v.addWidget(self.txt_json, 1)
        self.tabs.addTab(json_tab, "原始 JSON")

        left_split.addWidget(self.tabs)
        left_split.setSizes([500, 240])

        # ---- Right Scrollable Control Panel ----
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        right_panel = QWidget()
        right_v = QVBoxLayout(right_panel)
        right_v.setContentsMargins(4, 0, 4, 4)
        right_v.setSpacing(8)
        scroll.setWidget(right_panel)
        h_split.addWidget(scroll)
        h_split.setSizes([880, 450])

        # Group 1: Pre-match setup controls
        self.grp_prematch = QGroupBox("赛前配置（发车 LOCKED 后自动只读）")
        g1 = QGridLayout(self.grp_prematch)
        g1.setSpacing(6)
        self.btn_red = QPushButton("红方 RED")
        self.btn_red.setStyleSheet("background-color: #9e2a2b; border-color: #e05a5b;")
        self.btn_red.clicked.connect(lambda: self.send_control({"action": "set_team", "team": "red"}))
        self.btn_blue = QPushButton("蓝方 BLUE")
        self.btn_blue.setStyleSheet("background-color: #1d4ed8; border-color: #60a5fa;")
        self.btn_blue.clicked.connect(lambda: self.send_control({"action": "set_team", "team": "blue"}))
        g1.addWidget(self.btn_red, 0, 0, 1, 2)
        g1.addWidget(self.btn_blue, 0, 2, 1, 2)

        self.zone_buttons: List[QPushButton] = []
        for idx, z in enumerate((1, 2, 3, 4)):
            btn_z = QPushButton(f"Z{z}")
            btn_z.clicked.connect(lambda _chk=False, zone=z: self.send_control({"action": "set_zone", "zone": zone}))
            g1.addWidget(btn_z, 1, idx)
            self.zone_buttons.append(btn_z)

        self.btn_mode_match = QPushButton("比赛 MATCH")
        self.btn_mode_match.clicked.connect(lambda: self.send_control({"action": "set_mode", "mode": "match"}))
        self.btn_mode_bench = QPushButton("台架 BENCH 1M")
        self.btn_mode_bench.clicked.connect(lambda: self.send_control({"action": "set_mode", "mode": "bench"}))
        g1.addWidget(self.btn_mode_match, 2, 0, 1, 2)
        g1.addWidget(self.btn_mode_bench, 2, 2, 1, 2)

        for idx, cnt in enumerate((1, 2, 3)):
            btn_l = QPushButton(f"LOAD:{cnt}")
            btn_l.clicked.connect(lambda _chk=False, c=cnt: self.send_control({"action": "set_max_mat", "count": c}))
            g1.addWidget(btn_l, 3, idx)
        right_v.addWidget(self.grp_prematch)

        # Group 2: Bench actuator controls
        self.grp_bench = QGroupBox("台架执行器（切至 BENCH 1M 后生效）")
        g2 = QGridLayout(self.grp_bench)
        g2.setSpacing(6)
        self.btn_gate_open = QPushButton("前杆抬起 (OPEN)")
        self.btn_gate_open.clicked.connect(lambda: self.send_control({"action": "bench_gate", "state": "open"}))
        self.btn_gate_close = QPushButton("前杆放平 (CLOSED)")
        self.btn_gate_close.clicked.connect(lambda: self.send_control({"action": "bench_gate", "state": "closed"}))
        self.btn_pitch_far = QPushButton("相机平视 (FAR)")
        self.btn_pitch_far.clicked.connect(lambda: self.send_control({"action": "bench_pitch", "state": "far"}))
        self.btn_pitch_near = QPushButton("相机低头 (NEAR)")
        self.btn_pitch_near.clicked.connect(lambda: self.send_control({"action": "bench_pitch", "state": "near"}))
        g2.addWidget(self.btn_gate_open, 0, 0)
        g2.addWidget(self.btn_gate_close, 0, 1)
        g2.addWidget(self.btn_pitch_far, 1, 0)
        g2.addWidget(self.btn_pitch_near, 1, 1)
        right_v.addWidget(self.grp_bench)

        # Group 3: MaixCAM-Pro Fill Light controls
        self.grp_light = QGroupBox("MaixCAM-Pro 板载补光灯 (B3 / GPIOB3)")
        g3 = QHBoxLayout(self.grp_light)
        self.btn_light_auto = QPushButton("低头自动 (AUTO)")
        self.btn_light_auto.clicked.connect(lambda: self.send_control({"action": "set_light", "mode": "auto"}))
        self.btn_light_on = QPushButton("常亮 (ON)")
        self.btn_light_on.clicked.connect(lambda: self.send_control({"action": "set_light", "mode": "on"}))
        self.btn_light_off = QPushButton("关闭 (OFF)")
        self.btn_light_off.clicked.connect(lambda: self.send_control({"action": "set_light", "mode": "off"}))
        g3.addWidget(self.btn_light_auto)
        g3.addWidget(self.btn_light_on)
        g3.addWidget(self.btn_light_off)
        right_v.addWidget(self.grp_light)

        # Group 4: Live config tuning
        self.grp_cfg = QGroupBox("关键视觉参数在线微调")
        cfg_v = QVBoxLayout(self.grp_cfg)
        form = QFormLayout()
        form.setSpacing(5)

        self.spn_yolo_conf = QDoubleSpinBox()
        self.spn_yolo_conf.setRange(0.05, 0.99)
        self.spn_yolo_conf.setSingleStep(0.05)
        self.spn_yolo_conf.setValue(0.45)
        self.spn_hazard_conf = QDoubleSpinBox()
        self.spn_hazard_conf.setRange(0.05, 0.99)
        self.spn_hazard_conf.setSingleStep(0.05)
        self.spn_hazard_conf.setValue(0.25)
        self.spn_zone_sat_th = QDoubleSpinBox()
        self.spn_zone_sat_th.setRange(0.00, 0.95)
        self.spn_zone_sat_th.setSingleStep(0.05)
        self.spn_zone_sat_th.setValue(0.25)
        self.spn_zone_sat_th.setToolTip("同帧白地自适应 RGB 判内饱和度阈值；设为 0 则退回纯 YOLO 2D 内缩")
        self.edt_drop_roi = QLineEdit("24,0,256,66")
        self.edt_corral_roi = QLineEdit("30,108,236,116")
        self.chk_cfg_light_near = QCheckBox("低头自动开补光灯 (fill_light_on_near)")
        self.chk_cfg_light_near.setChecked(True)

        form.addRow("YOLO 置信度阈值:", self.spn_yolo_conf)
        form.addRow("浅蓝危险块阈值:", self.spn_hazard_conf)
        form.addRow("安全区判内阈值:", self.spn_zone_sat_th)
        form.addRow("杆前 ROI (x,y,w,h):", self.edt_drop_roi)
        form.addRow("围框 ROI (x,y,w,h):", self.edt_corral_roi)
        cfg_v.addLayout(form)
        cfg_v.addWidget(self.chk_cfg_light_near)

        cfg_btns = QHBoxLayout()
        self.btn_cfg_pull = QPushButton("拉取配置")
        self.btn_cfg_pull.clicked.connect(self.request_config)
        self.btn_cfg_apply = QPushButton("应用(内存)")
        self.btn_cfg_apply.clicked.connect(lambda: self._push_config(save=False))
        self.btn_cfg_save = QPushButton("应用并写盘")
        self.btn_cfg_save.clicked.connect(lambda: self._push_config(save=True))
        cfg_btns.addWidget(self.btn_cfg_pull)
        cfg_btns.addWidget(self.btn_cfg_apply)
        cfg_btns.addWidget(self.btn_cfg_save)
        cfg_v.addLayout(cfg_btns)
        right_v.addWidget(self.grp_cfg)

        # Group 5: Console log
        grp_log = QGroupBox("运行与操作日志")
        log_v = QVBoxLayout(grp_log)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(300)
        self.txt_log.setFont(QFont("Consolas", 9))
        self.txt_log.setMinimumHeight(130)
        log_v.addWidget(self.txt_log)
        right_v.addWidget(grp_log, 1)

        self._log(f"默认抓拍保存目录: {self._save_dir}")
        self._log(f"比赛录像保存目录: {self._video_dir} (最多保留 {self._recorder.max_videos} 个)")

    # ---- Connection & SSH helpers ----

    def _is_ssh_mode(self) -> bool:
        return self.cmb_conn_mode.currentIndex() == 1

    def _base_url(self, *, silent: bool = False) -> Optional[str]:
        if self._is_ssh_mode():
            return f"http://127.0.0.1:{self.spn_local_port.value()}"
        raw = self.edt_host.text().strip()
        if not raw:
            if not silent:
                self._log("请先在 IP 框输入 MaixCAM IP，或点击「自动发现」。")
            return None
        if raw.startswith(("http://", "https://")):
            return raw.rstrip("/")
        if ":" in raw and raw.count(":") == 1:
            h, p = raw.split(":", 1)
            if p.isdigit():
                return f"http://{h}:{p}"
        return f"http://{raw}:{self.spn_remote_port.value()}"

    def _on_conn_mode_changed(self) -> None:
        ssh_mode = self._is_ssh_mode()
        for w in (
            self.lbl_ssh_port,
            self.spn_ssh_port,
            self.lbl_ssh_user,
            self.edt_ssh_user,
            self.lbl_local_port,
            self.spn_local_port,
            self.btn_tunnel_bg,
            self.btn_tunnel_term,
            self.btn_tunnel_stop,
        ):
            w.setVisible(ssh_mode)

    def _start_bg_tunnel(self) -> None:
        host = self.edt_host.text().strip()
        user = self.edt_ssh_user.text().strip() or "root"
        lp = self.spn_local_port.value()
        rp = self.spn_remote_port.value()
        sp = self.spn_ssh_port.value()
        self._log(f"正在后台建立 SSH 隧道: {user}@{host}:{sp} (127.0.0.1:{lp} -> :{rp}) ...")
        self._run_async(
            "tunnel",
            lambda: self._tunnel.start_background(
                host, user=user, local_port=lp, remote_port=rp, ssh_port=sp
            ),
        )

    def _start_term_tunnel(self) -> None:
        ok, msg = self._tunnel.open_terminal_tunnel(
            self.edt_host.text().strip(),
            user=self.edt_ssh_user.text().strip() or "root",
            local_port=self.spn_local_port.value(),
            remote_port=self.spn_remote_port.value(),
            ssh_port=self.spn_ssh_port.value(),
        )
        self._log(msg)
        if not ok:
            QMessageBox.warning(self, "SSH 隧道", msg)

    def request_discover(self) -> None:
        self._log("正在局域网自动搜索 MaixCAM（UDP 8766）...")
        self._run_async("discover", lambda: discover_maixcam_devices(timeout_s=1.2))

    def _stop_tunnel(self) -> None:
        self._tunnel.stop()
        self._log("已关闭本程序托管的 SSH 隧道。")

    # ---- Async HTTP workers ----

    def _run_async(self, tag: str, fn: Callable[[], Any]) -> None:
        if tag in self._inflight:
            return
        self._inflight.add(tag)

        def _worker() -> None:
            try:
                res = fn()
                self._async_result.emit(tag, True, res)
            except Exception as exc:
                self._async_result.emit(tag, False, exc)

        threading.Thread(target=_worker, daemon=True).start()

    def request_status(self, *, silent: bool = False) -> None:
        url = self._base_url(silent=silent)
        if url is None:
            return
        since_seq = self._timeline_last_seq
        since_tel_seq: Optional[int] = self._tel_ring_last_seq if self._recorder.is_recording else None
        tag = "status_poll" if silent else "status"
        self._run_async(
            tag,
            lambda: MaixDebugClient(url, timeout_s=2.0).get_status(
                since_seq=since_seq, since_tel_seq=since_tel_seq
            ),
        )

    def request_event_snapshots(self, *, silent: bool = True) -> None:
        url = self._base_url(silent=silent)
        if url is None:
            return
        since_evt = self._event_snap_last_seq
        self._run_async(
            "event_snaps",
            lambda: MaixDebugClient(url, timeout_s=2.5).get_event_snapshots(since_event_seq=since_evt, limit=4),
        )

    def request_snapshot(self, *, quality: int = 84, silent: bool = False) -> None:
        if "snapshot" in self._inflight or "snapshot_poll" in self._inflight:
            return
        url = self._base_url(silent=silent)
        if url is None:
            return
        q = max(20, min(95, int(quality)))
        tag = "snapshot_poll" if silent else "snapshot"
        self._run_async(tag, lambda: MaixDebugClient(url, timeout_s=3.5).get_snapshot(quality=q))

    def request_config(self, *, silent: bool = False) -> None:
        url = self._base_url(silent=silent)
        if url is None:
            return
        tag = "config_get_silent" if silent else "config_get"
        self._run_async(tag, lambda: MaixDebugClient(url, timeout_s=2.5).get_config())

    def send_control(self, payload: Dict[str, Any]) -> None:
        url = self._base_url()
        if url is None:
            return
        self._run_async(
            f"ctrl:{payload.get('action', '')}",
            lambda: MaixDebugClient(url, timeout_s=2.5).send_control(payload),
        )

    def _parse_roi_text(self, text: str, name: str) -> List[int]:
        parts = [p.strip() for p in text.replace("，", ",").split(",") if p.strip()]
        if len(parts) != 4:
            raise ValueError(f"{name} 必须是 4 个整数 x,y,w,h")
        return [int(p) for p in parts]

    def _push_config(self, *, save: bool) -> None:
        try:
            updates = {
                "yolo_conf_th": round(float(self.spn_yolo_conf.value()), 3),
                "yolo_hazard_conf_th": round(float(self.spn_hazard_conf.value()), 3),
                "zone_inside_sat_th": round(float(self.spn_zone_sat_th.value()), 3),
                "near_drop_roi": self._parse_roi_text(self.edt_drop_roi.text(), "杆前 ROI"),
                "near_corral_roi": self._parse_roi_text(self.edt_corral_roi.text(), "围框 ROI"),
                "fill_light_on_near": bool(self.chk_cfg_light_near.isChecked()),
            }
        except ValueError as exc:
            QMessageBox.warning(self, "参数格式错误", str(exc))
            return
        url = self._base_url()
        if url is None:
            return
        self._run_async(
            "config_set",
            lambda: MaixDebugClient(url, timeout_s=3.0).update_config(updates, save=save),
        )

    def _handle_async_result(self, tag: str, ok: bool, payload: Any) -> None:
        self._inflight.discard(tag)
        if tag == "discover":
            if not ok:
                self._log(f"自动发现出错: {payload}")
                return
            devices = list(payload or [])
            if not devices:
                self._log("未搜索到 MaixCAM（请确认同局域网/热点且 MaixCAM 程序已运行，或看触屏左下角 IP 手动输入）。")
                return
            current_txt = self.edt_host.text().strip()
            existing = {self.cmb_host.itemText(i) for i in range(self.cmb_host.count())}
            for dev in devices:
                ip = str(dev["ip"])
                if ip not in existing:
                    self.cmb_host.addItem(ip)
                    existing.add(ip)
                self._log(f"发现设备: {ip}:{dev['port']} ({dev.get('hostname', 'maixcam')})")
            if not current_txt:
                self.edt_host.setText(str(devices[0]["ip"]))
                self.spn_remote_port.setValue(int(devices[0]["port"]))
                if not self._is_ssh_mode():
                    self.request_status()
            return

        if tag == "tunnel":
            if ok:
                t_ok, msg = payload
                self._log(msg)
                if t_ok:
                    self.request_status()
            else:
                self._log(f"隧道异常: {payload}")
            return

        if not ok:
            if tag in ("event_snaps", "config_get_silent"):
                return
            self.lbl_conn_status.setText("连接异常")
            self.lbl_conn_status.setStyleSheet("color: #ef4444; font-weight: 700; padding: 0 6px;")
            if tag == "status_poll":
                if not self._status_poll_errored:
                    self._status_poll_errored = True
                    self._log(f"[遥测跟踪] 连接中断: {payload}")
            elif tag == "snapshot_poll":
                if not self._snapshot_poll_errored:
                    self._snapshot_poll_errored = True
                    self._log(f"[比赛录屏] 抓帧中断: {payload}")
            else:
                self._log(f"[{tag}] 失败: {payload}")
            return

        if tag == "status_poll" and self._status_poll_errored:
            self._status_poll_errored = False
            self._log("[遥测跟踪] 已恢复连接。")
        if tag == "snapshot_poll" and self._snapshot_poll_errored:
            self._snapshot_poll_errored = False
            self._log("[比赛录屏] 抓帧已恢复。")
        self.lbl_conn_status.setText(f"已连接 ({self._base_url()})")
        self.lbl_conn_status.setStyleSheet("color: #22c55e; font-weight: 700; padding: 0 6px;")

        if tag in ("status", "status_poll"):
            meta = payload.get("meta")
            hist = payload.get("step_history")
            hist_seq = payload.get("step_history_seq")
            tel_seq_raw = payload.get("telemetry_seq")
            if tel_seq_raw is not None:
                tel_seq = max(0, int(tel_seq_raw))
                if tel_seq < self._last_seen_tel_seq:
                    self._tel_ring_last_seq = 0
                self._last_seen_tel_seq = tel_seq
            evt_seq_raw = payload.get("event_snap_seq")
            evt_seq = self._last_seen_event_seq
            if evt_seq_raw is not None:
                evt_seq = max(0, int(evt_seq_raw))
                if evt_seq < self._last_seen_event_seq:
                    self._event_snap_last_seq = 0
                self._last_seen_event_seq = evt_seq
            tel_samples = payload.get("telemetry_samples")
            if isinstance(tel_samples, list) and tel_samples:
                for sample in tel_samples:
                    if isinstance(sample, dict):
                        s_seq = int(sample.get("seq", 0) or 0)
                        if s_seq > self._tel_ring_last_seq:
                            self._tel_ring_last_seq = s_seq
                if self._recorder.is_recording:
                    self._recorder.write_telemetry_samples(tel_samples)
            if isinstance(hist, list):
                self.ingest_step_history(hist, latest_seq=hist_seq)
            if meta:
                self._apply_meta_to_ui(meta, allow_timeline_fallback=not isinstance(hist, list))
                if tag == "status":
                    self._log("状态同步成功。")
            elif tag == "status":
                self._log("服务在线，等待首帧视觉输出...")
            if self._recorder.is_recording and evt_seq > self._event_snap_last_seq:
                self.request_event_snapshots(silent=True)
            return

        if tag == "event_snaps":
            events = payload.get("events")
            if isinstance(events, list):
                for item in events:
                    if not isinstance(item, dict):
                        continue
                    e_seq = int(item.get("seq", 0) or 0)
                    if e_seq > self._event_snap_last_seq:
                        self._event_snap_last_seq = e_seq
                    if self._recorder.is_recording:
                        img_bytes = item.get("image_bytes") or b""
                        meta_copy = {k: v for k, v in item.items() if k not in ("image_bytes", "image_jpeg_b64")}
                        self._recorder.save_event_image(
                            reason=str(item.get("reason") or "event"),
                            image_bytes=img_bytes,
                            meta_summary=meta_copy,
                            match_elapsed_ms=int(item.get("match_elapsed_ms", 0) or 0),
                            source="device",
                            event_seq=e_seq if e_seq > 0 else None,
                        )
            return

        if tag in ("snapshot", "snapshot_poll"):
            self.apply_snapshot(
                payload,
                auto_save=(self.chk_auto_save.isChecked() and tag == "snapshot"),
                allow_timeline_fallback=(self._timeline_last_seq == 0),
            )
            return

        if tag in ("config_get", "config_get_silent"):
            cfg = payload.get("config") or {}
            if isinstance(cfg, dict) and cfg:
                self._cached_device_config = dict(cfg)
                if self._recorder.is_recording:
                    self._recorder.write_config_snapshot(cfg)
            if tag == "config_get":
                self._populate_config_form(cfg)
                self._log("已拉取设备 config.json 配置。")
            return

        if tag == "config_set":
            applied = payload.get("applied")
            if isinstance(applied, dict) and isinstance(self._cached_device_config, dict):
                self._cached_device_config.update(applied)
            saved = payload.get("saved", False)
            self._log(f"配置已应用{'并写入 config.json' if saved else '（仅内存生效）'}。")
            self.request_snapshot()
            return

        if tag.startswith("ctrl:"):
            self._log(f"指令成功 ({tag[5:]}): {json.dumps(payload, ensure_ascii=False)}")
            self.request_status()

    # ---- Snapshot rendering, selection & persistence ----

    def apply_snapshot(
        self,
        snapshot: Dict[str, Any],
        *,
        auto_save: bool = False,
        allow_timeline_fallback: bool = True,
        allow_auto_record: bool = True,
    ) -> None:
        self._latest_snapshot = snapshot
        meta = snapshot.get("meta") or {}
        image_bytes = snapshot.get("image_bytes") or b""
        self.canvas.set_snapshot(image_bytes, meta)
        self._apply_meta_to_ui(
            meta,
            allow_timeline_fallback=allow_timeline_fallback,
            allow_auto_record=allow_auto_record,
            has_fresh_frame=True,
        )
        if allow_auto_record and self._recorder.is_recording:
            self._record_current_canvas_frame(meta, raw_image_bytes=image_bytes)
        if auto_save:
            self.save_current_snapshot(silent=True)

    def _apply_meta_to_ui(
        self,
        meta: Dict[str, Any],
        *,
        allow_timeline_fallback: bool = True,
        allow_auto_record: bool = True,
        has_fresh_frame: bool = False,
    ) -> None:
        self._last_meta = meta or {}
        tel = meta.get("telemetry") or {}
        vis = meta.get("vision_state") or {}
        ui = meta.get("ui") or {}
        light = meta.get("light") or {}
        link = meta.get("link") or {}
        blobs = meta.get("blobs") or []

        team_name = tel.get("team_name") if tel.get("team") else ui.get("team_name", "UNSET")
        zone = tel.get("start_zone") or ui.get("start_zone", 0)
        locked = bool(tel.get("config_locked"))
        self._config_locked = locked
        self._run_mode_is_bench = (ui.get("run_mode_name") == "BENCH") or (tel.get("run_mode_name") == "BENCH")

        state_name = str(tel.get("mission_state_name", "--"))
        sub_phase = int(tel.get("mission_sub_phase", 0) or 0)
        step_code = int(tel.get("mission_step_code", 0) or 0)
        step_name = str(tel.get("mission_step_name") or "")
        step_func = str(tel.get("mission_step_func") or state_name)
        step_desc = str(tel.get("mission_step_desc") or "")
        drive_act = str(tel.get("drive_action_name") or "--")
        step_prog = int(tel.get("step_progress", 0) or 0)
        repush_cnt = int(tel.get("drop_repush_count", 0) or 0)
        rec_mode_name = str(tel.get("drop_recovery_mode_name") or "NORMAL")
        pitch_us = int(tel.get("pitch_target_us", 0) or 0)
        tel_flag_names = set(tel.get("status_flag_names") or [])

        self.lbl_hud_team.setText(f"队色: {team_name} Z{zone}")
        self.lbl_hud_state.setText(f"状态: {state_name}·S{sub_phase}")
        self.lbl_hud_lock.setText("LOCKED" if locked else "SETUP")
        self.lbl_hud_lock.setStyleSheet(
            "font-weight: 700; color: #f87171;" if locked else "font-weight: 700; color: #4ade80;"
        )
        self.lbl_hud_view.setText(
            f"视角: {vis.get('camera_view_name', '--')} ({'NEAR' if tel.get('camera_near') else 'FAR'})"
        )
        light_str = f"{'ON' if light.get('is_on') else 'OFF'}[{str(light.get('mode', 'auto')).upper()}]"
        self.lbl_hud_light.setText(f"补光: {light_str}")
        self.lbl_hud_light.setStyleSheet(
            "font-weight: 700; color: #facc15;" if light.get("is_on") else "font-weight: 600; color: #94a3b8;"
        )
        self.lbl_hud_batt.setText(f"电池: {tel.get('battery_v', 0.0):.2f}V")
        self.lbl_hud_link.setText(
            f"链路: {link.get('tag', '--')} | {meta.get('backend', '--')} {meta.get('fps', 0.0):.1f}fps"
        )
        faults = tel.get("fault_flags", 0)
        self.lbl_hud_fault.setText(f"故障: 0x{faults:x}")
        self.lbl_hud_fault.setStyleSheet(
            "font-weight: 700; color: #ef4444;" if faults else "font-weight: 600; color: #4ade80;"
        )

        # Live execution step dashboard banner
        prog_suffix = f" ({step_prog})" if step_prog > 0 else ""
        if step_desc:
            self.lbl_step_main.setText(
                f"当前执行: [{state_name} · Sub {sub_phase}] {step_func} — {step_desc}{prog_suffix}"
            )
        else:
            self.lbl_step_main.setText(f"当前执行: [{state_name} · Sub {sub_phase}] {step_func}{prog_suffix}")
        if faults or step_name in ("FAULT_STOP", "HOLD_VISION_STALE", "HOLD_STANDSTILL_GATE"):
            step_color = "#f87171"
        elif state_name in ("ESCAPE", "SEPARATE") or any(
            k in step_name for k in ("BLOCKED", "RESIDUAL", "EMPTY", "EXCESS", "LOST_HOLD")
        ):
            step_color = "#fbbf24"
        elif step_name in ("PRE_READY", "MATCH_FINISHED", "DROP_PUSHING", "DROP_VERIFY_CLEAR"):
            step_color = "#4ade80"
        else:
            step_color = "#38bdf8"
        self.lbl_step_main.setStyleSheet(f"font-size: 13px; font-weight: 700; color: {step_color};")

        gate_txt = f"{'闭' if tel.get('gate_closed') else '开'}·{'到位' if tel.get('gate_settled') else '动'}"
        cam_txt = f"{'NEAR' if tel.get('camera_near') else 'FAR'}·{'到位' if tel.get('camera_settled') else '动'}"
        vis_fresh_txt = "新鲜" if "VISION_FRESH" in tel_flag_names else "超时"
        first_txt = "已解锁" if "FIRST_GREEN_UNLOCKED" in tel_flag_names else "首单绿"
        cargo_txt = "伤员" if "CARRYING_CASUALTY" in tel_flag_names else "物资"
        stall_txt = " ⚠堵转" if "STALLED" in tel_flag_names else ""
        pitch_txt = f"{pitch_us}µs" if pitch_us > 0 else "--µs"
        self.lbl_step_detail.setText(
            f"动作: {drive_act} | 俯仰: {pitch_txt} | 复推: {repush_cnt} ({rec_mode_name}) | "
            f"门:{gate_txt} | 相机:{cam_txt} | 视觉:{vis_fresh_txt} | {first_txt}/{cargo_txt}{stall_txt}"
        )

        # Keep latest timeline row live-updated (or append synthetic entry for offline/legacy frames).
        if self._timeline_rows:
            last_row = self._timeline_rows[-1]
            if (
                last_row.get("mission_state_name") == state_name
                and int(last_row.get("mission_sub_phase", 0)) == sub_phase
                and int(last_row.get("mission_step_code", 0)) == step_code
            ):
                if step_prog != last_row.get("step_progress") or drive_act != last_row.get("drive_action_name"):
                    last_row["step_progress"] = step_prog
                    last_row["drive_action_name"] = drive_act
                    last_row["vx_mm_s"] = int(tel.get("vx_mm_s", 0) or 0)
                    last_row["omega_mrad_s"] = int(tel.get("omega_mrad_s", 0) or 0)
                    self._render_timeline_row(len(self._timeline_rows) - 1, last_row)
        if allow_timeline_fallback and tel:
            fb_key = (state_name, sub_phase, step_code, rec_mode_name, faults, repush_cnt)
            if fb_key != self._timeline_last_fallback_key:
                self._timeline_last_fallback_key = fb_key
                self._timeline_local_seq += 1
                self._append_timeline_entry(
                    {
                        "seq": self._timeline_local_seq,
                        "uptime_ms": int(tel.get("uptime_ms", 0) or 0),
                        "match_elapsed_ms": int(tel.get("match_elapsed_ms", 0) or 0),
                        "mission_state_name": state_name,
                        "mission_sub_phase": sub_phase,
                        "mission_step_code": step_code,
                        "mission_step_name": step_name,
                        "mission_step_func": step_func,
                        "mission_step_desc": step_desc,
                        "drive_action_name": drive_act,
                        "step_progress": step_prog,
                        "drop_repush_count": repush_cnt,
                        "drop_recovery_mode_name": rec_mode_name,
                        "fault_flags": faults,
                        "vx_mm_s": int(tel.get("vx_mm_s", 0) or 0),
                        "omega_mrad_s": int(tel.get("omega_mrad_s", 0) or 0),
                        "cmd_vx_mm_s": int(tel.get("cmd_vx_mm_s", 0) or 0),
                        "cmd_omega_mrad_s": int(tel.get("cmd_omega_mrad_s", 0) or 0),
                        "imu_yaw_rate_mrad_s": int(tel.get("imu_yaw_rate_mrad_s", 0) or 0),
                        "max_motor_torque_mNm": int(tel.get("max_motor_torque_mNm", 0) or 0),
                        "stall_counter_ms": int(tel.get("stall_counter_ms", 0) or 0),
                        "yaw_deg": float(tel.get("yaw_deg", 0.0) or 0.0),
                        "pitch_target_us": pitch_us,
                        "vis_seq": int(vis.get("frame_seq", 0) or 0),
                        "vis_view": str(vis.get("camera_view_name") or ""),
                        "corral_g": int(vis.get("corral_green_cnt", 0) or 0),
                        "corral_b": int(vis.get("corral_black_cnt", 0) or 0),
                        "corral_o": int(vis.get("corral_orange_cnt", 0) or 0),
                        "corral_c": int(vis.get("corral_cyan_cnt", 0) or 0),
                        "corral_u": int(vis.get("corral_unknown_cnt", 0) or 0),
                        "home_err_mrad": int(vis.get("home_err_x_mrad", 0) or 0),
                        "raw_home_err_mrad": int(
                            (meta.get("ground_plan") or {}).get("raw_home_err_mrad", vis.get("home_err_x_mrad", 0))
                            or 0
                        ),
                        "home_bottom_y": int(vis.get("home_bottom_y", 0) or 0),
                        "target_err_mrad": int(vis.get("target_err_x_mrad", 0) or 0),
                        "target_bottom_y": int(vis.get("target_bottom_y", 0) or 0),
                        "vis_flags": int(vis.get("flags", 0) or 0),
                        "plan_mode": str((meta.get("ground_plan") or {}).get("mode") or ""),
                        "duration_ms": None,
                    }
                )

        # Lock/enable control panels cleanly
        self.grp_prematch.setEnabled(not locked)
        self.grp_light.setEnabled(not locked)
        self.grp_cfg.setEnabled(not locked)
        self.grp_bench.setEnabled((not locked) and self._run_mode_is_bench)

        # Populate blobs table
        self.tabs.setTabText(0, f"检测框 ({len(blobs)})")
        self.tbl_blobs.blockSignals(True)
        self.tbl_blobs.setRowCount(len(blobs))
        for row, b in enumerate(blobs):
            score = b.get("score")
            score_txt = f"{float(score):.2f}" if score is not None else "-"
            extra_parts: List[str] = []
            if b.get("in_drop"):
                extra_parts.append("FRONT")
            if b.get("in_corral"):
                extra_parts.append("CORRAL")
            if b.get("divider_x") is not None:
                extra_parts.append(f"div={b['divider_x']:.1f}")
            bear_val = b.get("bearing_mrad")
            vals = (
                str(b.get("index", row)),
                str(b.get("label", "")),
                "YOLO" if b.get("from_yolo") else "LAB",
                score_txt,
                f"{b['x']},{b['y']},{b['w']}x{b['h']}",
                f"{b.get('cx', 0):.1f},{b.get('y2', 0)}",
                str(bear_val) if bear_val is not None else "-",
                " ".join(extra_parts) or "-",
            )
            for col, text in enumerate(vals):
                item = QTableWidgetItem(text)
                if col == 1:
                    col_q = _LABEL_COLORS.get(str(b.get("label", "")))
                    if col_q is not None:
                        item.setForeground(col_q)
                self.tbl_blobs.setItem(row, col, item)
        self.tbl_blobs.blockSignals(False)

        # Structured VisionState + Telemetry summary
        timing = meta.get("timing") or {}
        timing_txt = (
            f"infer={timing.get('infer_ms')}ms | loop={timing.get('loop_ms')}ms | tel_age={timing.get('tel_age_ms')}ms"
            if any(timing.get(k) is not None for k in ("infer_ms", "loop_ms", "tel_age_ms"))
            else "--"
        )
        lines = [
            f"=== VisionState (seq={vis.get('frame_seq')}, view={vis.get('camera_view_name')}, conf={vis.get('confidence')}) ===",
            f"  Target : {vis.get('target_type_name')} | err_x={vis.get('target_err_x_mrad')} mrad | y2={vis.get('target_bottom_y', '-')}",
            f"  Home   : err_x={vis.get('home_err_x_mrad')} mrad | y2={vis.get('home_bottom_y', '-')}",
            f"  Corral : G={vis.get('corral_green_cnt')} B={vis.get('corral_black_cnt')} O={vis.get('corral_orange_cnt')} C={vis.get('corral_cyan_cnt')} U={vis.get('corral_unknown_cnt')}",
            f"  Front  : cyan={vis.get('front_cyan_cnt', 0)} ({'CLEAR' if vis.get('front_path_cyan_clear', True) else 'HAZARD!'})",
            f"  Timing : {timing_txt}",
            f"  VIS Flags (0x{vis.get('flags', 0):04x}, gen={vis.get('settle_gen', 0)}): {', '.join(vis.get('flag_names') or ['NONE'])}",
            "",
            f"=== Telemetry (state={tel.get('mission_state_name')}, sub={sub_phase}, mode={tel.get('run_mode_name')}, match={tel.get('match_elapsed_ms', 0)/1000.0:.1f}s) ===",
            f"  Step   : {step_func} | {step_name or '-'} ({step_code}) — {step_desc or '-'}",
            f"  Action : {drive_act} | progress={step_prog} | repush={repush_cnt} ({rec_mode_name}) | pitch={pitch_txt}",
            f"  Chassis: vx={tel.get('vx_mm_s')} (cmd={tel.get('cmd_vx_mm_s', 0)}) mm/s | omega={tel.get('omega_mrad_s')} (cmd={tel.get('cmd_omega_mrad_s', 0)}, imu={tel.get('imu_yaw_rate_mrad_s', 0)}) mrad/s | yaw={tel.get('yaw_deg')} deg",
            f"  Load   : peak_torque={tel.get('max_motor_torque_mNm', 0)} mNm | stall_cnt={tel.get('stall_counter_ms', 0)} ms",
            f"  Score  : G={tel.get('delivered_green')} B={tel.get('delivered_black')} O={tel.get('delivered_orange')} | max_mat={tel.get('max_materials_per_trip')}",
            f"  Battery: {tel.get('battery_v')} V ({tel.get('battery_mv')} mV)",
            f"  TEL Flags (0x{tel.get('status_flags', 0):04x}, gen={tel.get('settle_gen', 0)}): {', '.join(tel.get('status_flag_names') or ['NONE'])}",
            f"  Faults    (0x{tel.get('fault_flags', 0):04x}): {', '.join(tel.get('fault_flag_names') or ['NONE'])}",
            "",
            f"=== Fill Light & UI ===",
            f"  Light  : mode={light.get('mode')} is_on={light.get('is_on')} available={light.get('available')} pin={light.get('pin')}/{light.get('gpio')}",
            f"  UI     : team={ui.get('team_name')} Z{ui.get('start_zone')} mode={ui.get('run_mode_name')} vis={ui.get('vision_mode')}",
        ]
        self.txt_state.setPlainText("\n".join(lines))
        self.txt_json.setPlainText(json.dumps(meta, indent=2, ensure_ascii=False))
        if allow_auto_record:
            self._update_match_recording(meta, has_fresh_frame=has_fresh_frame)

    def _populate_config_form(self, cfg: Dict[str, Any]) -> None:
        if "yolo_conf_th" in cfg:
            self.spn_yolo_conf.setValue(float(cfg["yolo_conf_th"]))
        if "yolo_hazard_conf_th" in cfg:
            self.spn_hazard_conf.setValue(float(cfg["yolo_hazard_conf_th"]))
        if "zone_inside_sat_th" in cfg:
            self.spn_zone_sat_th.setValue(float(cfg["zone_inside_sat_th"]))
        if isinstance(cfg.get("near_drop_roi"), list) and len(cfg["near_drop_roi"]) == 4:
            self.edt_drop_roi.setText(",".join(str(int(v)) for v in cfg["near_drop_roi"]))
        if isinstance(cfg.get("near_corral_roi"), list) and len(cfg["near_corral_roi"]) == 4:
            self.edt_corral_roi.setText(",".join(str(int(v)) for v in cfg["near_corral_roi"]))
        if "fill_light_on_near" in cfg:
            self.chk_cfg_light_near.setChecked(bool(cfg["fill_light_on_near"]))

    def _sync_canvas_layers(self) -> None:
        self.canvas.set_layers(
            boxes=self.chk_boxes.isChecked(),
            rois=self.chk_rois.isChecked(),
            divider=self.chk_divider.isChecked(),
            guides=self.chk_guides.isChecked(),
            ground_plan=self.chk_ground_plan.isChecked(),
        )

    def _on_cursor_moved(self, px_x: float, px_y: float, bearing_mrad: int) -> None:
        meta = (self._latest_snapshot or {}).get("meta") or {}
        tel = meta.get("telemetry") or {}
        if tel.get("camera_near"):
            cam = meta.get("camera") or {}
            zone_tag = "OUT"
            drop = cam.get("near_drop_roi")
            corral = cam.get("near_corral_roi")
            if corral and len(corral) == 4 and corral[0] <= px_x <= corral[0] + corral[2] and corral[1] <= px_y <= corral[1] + corral[3]:
                zone_tag = "CORRAL(围框内)"
            elif drop and len(drop) == 4 and drop[0] <= px_x <= drop[0] + drop[2] and drop[1] <= px_y <= drop[1] + drop[3]:
                zone_tag = "FRONT(杆前区)"
            self.lbl_cursor.setText(f"光标: px=({px_x:5.1f}, {px_y:5.1f}) | 区域: {zone_tag}")
        else:
            self.lbl_cursor.setText(
                f"光标: px=({px_x:5.1f}, {px_y:5.1f}) | 偏角: {bearing_mrad:+4d} mrad"
            )

    def _on_canvas_blob_selected(self, index: int) -> None:
        self.tbl_blobs.blockSignals(True)
        if 0 <= index < self.tbl_blobs.rowCount():
            self.tbl_blobs.selectRow(index)
        else:
            self.tbl_blobs.clearSelection()
        self.tbl_blobs.blockSignals(False)

    def _on_table_selection_changed(self) -> None:
        rows = self.tbl_blobs.selectionModel().selectedRows()
        self.canvas.set_selected_blob(rows[0].row() if rows else -1)

    def _live_interval_ms(self) -> int:
        return (1000, 500, 200, 2000)[self.cmb_live_rate.currentIndex()]

    def _update_live_interval(self) -> None:
        if self._live_timer.isActive():
            self._live_timer.setInterval(self._live_interval_ms())

    def _on_live_toggled(self, active: bool) -> None:
        if active:
            self.btn_live.setText("停止连拍")
            self._live_timer.start(self._live_interval_ms())
            self.request_snapshot()
        else:
            self.btn_live.setText("开启连拍")
            self._live_timer.stop()

    def _on_live_tick(self) -> None:
        self.request_snapshot()

    def _tel_interval_ms(self) -> int:
        return (200, 500, 100, 1000)[self.cmb_tel_rate.currentIndex()]

    def _update_tel_interval(self) -> None:
        if self._tel_timer.isActive():
            self._tel_timer.setInterval(self._tel_interval_ms())

    def _on_tel_live_toggled(self, active: bool) -> None:
        if active:
            self.btn_tel_live.setText("停止遥测跟踪")
            self.btn_tel_live.setStyleSheet("background-color: #15803d; border-color: #22c55e;")
            self._tel_timer.start(self._tel_interval_ms())
            self.request_status(silent=True)
        else:
            self.btn_tel_live.setText("开启遥测跟踪")
            self.btn_tel_live.setStyleSheet("")
            self._tel_timer.stop()

    def _on_tel_tick(self) -> None:
        self.request_status(silent=True)

    # ---- Match auto video recording ----

    def _refresh_rec_status_label(self) -> None:
        if self._recorder.is_recording:
            sec = int(self._recorder.elapsed_seconds())
            mm, ss = divmod(sec, 60)
            self.lbl_rec_status.setText(f"● 录屏中 {mm:02d}:{ss:02d} ({self._recorder.frames_written}帧)")
            self.lbl_rec_status.setStyleSheet("color: #ef4444; font-weight: 700; padding: 0 4px;")
        else:
            self.lbl_rec_status.setText("录屏: 待机")
            self.lbl_rec_status.setStyleSheet("color: #94a3b8; font-weight: 600; padding: 0 4px;")

    def _update_match_recording(self, meta: Dict[str, Any], *, has_fresh_frame: bool = False) -> None:
        tel = (meta or {}).get("telemetry") or {}
        want_record = self.chk_auto_record.isChecked() and is_match_active(tel)
        if want_record:
            if not self._recorder.is_recording and not self._rec_start_failed:
                try:
                    out_path = self._recorder.start(meta, config_snapshot=self._cached_device_config)
                except (RuntimeError, OSError) as exc:
                    self._rec_start_failed = True
                    self.lbl_rec_status.setText("录屏: 不可用")
                    self.lbl_rec_status.setStyleSheet("color: #fbbf24; font-weight: 700; padding: 0 4px;")
                    self._log(f"自动录屏启动失败: {exc}")
                    return
                self._tel_ring_last_seq = max(0, self._last_seen_tel_seq - 20)
                self._event_snap_last_seq = self._last_seen_event_seq
                self._rec_timeline_start_seq = max(0, self._timeline_last_seq - 1)
                self._rec_prev_state = 0
                self._rec_prev_step_code = 0
                self._rec_timer.start(200)
                if not self._tel_timer.isActive() and self._base_url(silent=True) is not None:
                    self._tel_timer.start(200)
                    self._auto_tel_started_for_match = True
                if self._cached_device_config is None and self._base_url(silent=True) is not None:
                    self.request_config(silent=True)
                self._refresh_rec_status_label()
                self._log(f"比赛开始，已启动自动录屏与黑匣子落盘: {out_path}")
                if not has_fresh_frame and not self._live_timer.isActive() and self._base_url(silent=True) is not None:
                    self.request_snapshot(quality=75, silent=True)
        else:
            self._rec_start_failed = False
            if self._recorder.is_recording:
                reason = "比赛结束" if self.chk_auto_record.isChecked() else "已关闭自动录屏"
                self._stop_match_recording(reason=reason)

    def _stop_match_recording(self, *, reason: str = "比赛结束") -> Optional[Dict[str, Any]]:
        self._rec_timer.stop()
        if self._auto_tel_started_for_match:
            self._auto_tel_started_for_match = False
            if not self.btn_tel_live.isChecked():
                self._tel_timer.stop()
        if self._rec_timeline_start_seq > 0:
            match_rows = [
                r for r in self._timeline_rows if int(r.get("seq", 0) or 0) >= self._rec_timeline_start_seq
            ]
        else:
            match_rows = list(self._timeline_rows)
        summary = self._recorder.stop(timeline_rows=match_rows)
        self._refresh_rec_status_label()
        if summary is None:
            return None
        saved_path = summary.get("path")
        if saved_path is not None:
            pruned_n = int(summary.get("pruned_count") or 0)
            extras: List[str] = []
            if summary.get("jsonl_path") is not None:
                extras.append(f"JSONL:{summary.get('jsonl_frames', 0)}帧")
            if summary.get("tel20hz_rows", 0) > 0:
                extras.append(f"20Hz:{summary['tel20hz_rows']}行")
            if summary.get("timeline_rows", 0) > 0:
                extras.append(f"时间线:{summary['timeline_rows']}步")
            if summary.get("events_saved", 0) > 0:
                extras.append(f"异常原图:{summary['events_saved']}张")
            if pruned_n > 0:
                extras.append(f"已清理{pruned_n}场旧档")
            extra_note = (" | " + ", ".join(extras)) if extras else ""
            self._log(
                f"{reason}，已保存视频 ({summary['written_frames']}帧 / {summary['unique_frames']}张, "
                f"{summary['duration_s']:.1f}s{extra_note}): {saved_path}"
            )
        else:
            self._log(f"{reason}，未收到有效画面帧，已清理空录像。")
        return summary

    def _record_current_canvas_frame(self, meta: Dict[str, Any], *, raw_image_bytes: bytes = b"") -> None:
        if not self._recorder.is_recording:
            return
        try:
            canvas_qimg = self.canvas.render_overlay_qimage(scale=2)
            bgr = compose_video_frame_bgr(canvas_qimg, meta, size=self._recorder.frame_size)
            self._recorder.write_bgr_frame(bgr, meta=meta)
            tel = (meta or {}).get("telemetry") or {}
            reason = detect_meta_anomaly_reason(
                meta, prev_state=self._rec_prev_state, prev_step_code=self._rec_prev_step_code
            )
            try:
                self._rec_prev_state = int(tel.get("mission_state", 0) or 0)
                self._rec_prev_step_code = int(tel.get("mission_step_code", 0) or 0)
            except (TypeError, ValueError):
                pass
            if reason is not None and raw_image_bytes:
                self._recorder.save_event_image(
                    reason=reason,
                    image_bytes=raw_image_bytes,
                    meta_summary={
                        "telemetry": tel,
                        "vision_state": (meta or {}).get("vision_state") or {},
                        "ground_plan": (meta or {}).get("ground_plan"),
                    },
                    match_elapsed_ms=int(tel.get("match_elapsed_ms", 0) or 0),
                    source="pc_snapshot",
                )
            self._refresh_rec_status_label()
        except Exception as exc:
            self._log(f"录屏写帧失败: {exc}")

    def _on_rec_tick(self) -> None:
        if not self._recorder.is_recording:
            self._rec_timer.stop()
            return
        self._refresh_rec_status_label()
        if not self._live_timer.isActive() and self._base_url(silent=True) is not None:
            self.request_snapshot(quality=75, silent=True)

    def _on_auto_record_toggled(self, checked: bool) -> None:
        self._rec_start_failed = False
        if not checked:
            if self._recorder.is_recording:
                self._stop_match_recording(reason="已手动停止自动录屏")
        elif self._last_meta:
            self._update_match_recording(self._last_meta)

    def _open_video_dir(self) -> None:
        self._video_dir.mkdir(parents=True, exist_ok=True)
        self._log(f"比赛录像目录: {self._video_dir}")
        if os.environ.get("QT_QPA_PLATFORM") == "offscreen":
            return
        if sys.platform == "win32":
            try:
                os.startfile(str(self._video_dir))
                return
            except OSError:
                pass
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(self._video_dir)))

    # ---- Mission step timeline helpers ----

    def clear_step_timeline(self) -> None:
        self._timeline_rows.clear()
        self._timeline_last_fallback_key = None
        self.tbl_timeline.setRowCount(0)
        self.tabs.setTabText(1, "步骤时间线 (0)")

    def ingest_step_history(
        self, entries: List[Dict[str, Any]], *, latest_seq: Optional[int] = None
    ) -> None:
        if latest_seq is not None and int(latest_seq) < self._timeline_last_seq:
            # MaixCAM process restarted and reset its monotonic sequence counter.
            self._timeline_last_seq = 0
        for raw in entries:
            if not isinstance(raw, dict):
                continue
            seq = int(raw.get("seq", 0) or 0)
            if seq > 0 and seq <= self._timeline_last_seq:
                continue
            if seq > self._timeline_last_seq:
                self._timeline_last_seq = seq
            self._append_timeline_entry(dict(raw))
        if latest_seq is not None and int(latest_seq) > self._timeline_last_seq:
            self._timeline_last_seq = int(latest_seq)

    def _append_timeline_entry(self, entry: Dict[str, Any]) -> None:
        # Backfill duration of previous row if it was still open.
        if self._timeline_rows:
            prev = self._timeline_rows[-1]
            if prev.get("duration_ms") is None:
                dt = int(entry.get("uptime_ms", 0) or 0) - int(prev.get("uptime_ms", 0) or 0)
                if dt >= 0:
                    prev["duration_ms"] = dt
                    self._render_timeline_row(len(self._timeline_rows) - 1, prev)

        self._timeline_rows.append(entry)
        max_rows = 1000
        if len(self._timeline_rows) > max_rows:
            drop_n = len(self._timeline_rows) - max_rows
            del self._timeline_rows[:drop_n]
            for _ in range(drop_n):
                self.tbl_timeline.removeRow(0)

        row_idx = self.tbl_timeline.rowCount()
        self.tbl_timeline.insertRow(row_idx)
        self._render_timeline_row(row_idx, entry)
        self.tabs.setTabText(1, f"步骤时间线 ({len(self._timeline_rows)})")
        if self.chk_timeline_autoscroll.isChecked():
            self.tbl_timeline.scrollToBottom()

    def _render_timeline_row(self, row_idx: int, entry: Dict[str, Any]) -> None:
        seq = int(entry.get("seq", row_idx + 1) or (row_idx + 1))
        match_s = float(entry.get("match_elapsed_ms", 0) or 0) / 1000.0
        state_name = str(entry.get("mission_state_name", "--"))
        sub_phase = int(entry.get("mission_sub_phase", 0) or 0)
        func = str(entry.get("mission_step_func") or state_name)
        desc = str(entry.get("mission_step_desc") or entry.get("mission_step_name") or "")
        step_text = f"{func} — {desc}" if desc else func
        act_name = str(entry.get("drive_action_name") or "--")
        prog = int(entry.get("step_progress", 0) or 0)
        repush = int(entry.get("drop_repush_count", 0) or 0)
        rec_name = str(entry.get("drop_recovery_mode_name") or "NORMAL")
        cnt_parts: List[str] = []
        if prog > 0:
            cnt_parts.append(f"cnt={prog}")
        if repush > 0 or rec_name != "NORMAL":
            cnt_parts.append(f"R{repush}/{rec_name}")
        faults = int(entry.get("fault_flags", 0) or 0)
        if faults:
            cnt_parts.append(f"FLT=0x{faults:x}")
        dur = entry.get("duration_ms")
        dur_txt = f"{int(dur)}ms" if dur is not None else "运行中"
        vx = int(entry.get("vx_mm_s", 0) or 0)
        om = int(entry.get("omega_mrad_s", 0) or 0)
        vals = (
            str(seq),
            f"{match_s:5.2f}",
            state_name,
            str(sub_phase),
            step_text,
            act_name,
            " ".join(cnt_parts) or "-",
            f"{dur_txt} | v={vx} ω={om}",
        )
        step_name = str(entry.get("mission_step_name") or "")
        row_color: Optional[QColor] = None
        if faults or step_name in ("FAULT_STOP", "HOLD_VISION_STALE", "HOLD_STANDSTILL_GATE"):
            row_color = QColor(248, 113, 113)
        elif state_name in ("ESCAPE", "SEPARATE") or any(
            k in step_name for k in ("BLOCKED", "RESIDUAL", "EMPTY", "EXCESS")
        ):
            row_color = QColor(251, 191, 36)
        elif step_name in ("DROP_PUSHING", "DROP_VERIFY_CLEAR", "MATCH_FINISHED"):
            row_color = QColor(74, 222, 128)
        for col, text in enumerate(vals):
            item = QTableWidgetItem(text)
            if row_color is not None and col in (2, 4, 6):
                item.setForeground(row_color)
            self.tbl_timeline.setItem(row_idx, col, item)

    def _export_timeline_csv(self) -> None:
        if not self._timeline_rows:
            QMessageBox.information(self, "导出时间线", "当前时间线为空，请先连接小车或开启「遥测跟踪」。")
            return
        self._save_dir.mkdir(parents=True, exist_ok=True)
        default_name = f"step_timeline_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        out_path, _ = QFileDialog.getSaveFileName(
            self,
            "导出步骤时间线 CSV",
            str(self._save_dir / default_name),
            "CSV (*.csv)",
        )
        if not out_path:
            return
        try:
            export_step_timeline_csv(Path(out_path), self._timeline_rows)
        except OSError as exc:
            QMessageBox.warning(self, "导出失败", f"无法写入 CSV 文件（可能被占用）:\n{exc}")
            return
        self._log(f"已导出步骤时间线 CSV ({len(self._timeline_rows)} 条): {out_path}")

    def save_current_snapshot(self, *, silent: bool = False) -> Optional[Path]:
        if self._latest_snapshot is None:
            if not silent:
                QMessageBox.information(self, "保存本帧", "当前没有可保存的抓拍帧，请先抓拍。")
            return None
        overlay_png = self.canvas.render_overlay_png_bytes(scale=2)
        saved_dir = save_snapshot_bundle(self._save_dir, self._latest_snapshot, overlay_png_bytes=overlay_png)
        self._log(f"已保存抓拍包: {saved_dir}")
        return saved_dir

    def _pick_save_dir(self) -> None:
        chosen = QFileDialog.getExistingDirectory(self, "选择抓拍保存目录", str(self._save_dir))
        if chosen:
            self._save_dir = Path(chosen)
            self._log(f"保存目录已切换为: {self._save_dir}")

    def _load_offline_snapshot(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "打开已保存的快照 meta.json",
            str(self._save_dir),
            "Snapshot Meta (meta.json);;JSON (*.json)",
        )
        if not path:
            return
        try:
            bundle = load_snapshot_bundle(Path(path))
            self.apply_snapshot(bundle, auto_save=False, allow_auto_record=False)
            self._log(f"已加载离线快照: {path}")
        except Exception as exc:
            QMessageBox.warning(self, "加载失败", str(exc))

    def _copy_json_to_clipboard(self) -> None:
        QApplication.clipboard().setText(self.txt_json.toPlainText())
        self._log("已复制当前帧 meta.json 到剪贴板。")

    def _log(self, text: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        self.txt_log.appendPlainText(f"[{ts}] {text}")

    def closeEvent(self, event) -> None:
        self._live_timer.stop()
        self._tel_timer.stop()
        self._rec_timer.stop()
        if self._recorder.is_recording:
            self._stop_match_recording(reason="窗口关闭")
        self._tunnel.stop()
        super().closeEvent(event)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="MaixCAM-Pro 图形化抓图与远程调试控制台")
    parser.add_argument("--host", default="", help="可选：预设 MaixCAM IP（留空则自动发现或界面手动输入）")
    parser.add_argument("--port", type=int, default=8765, help="MaixCAM HTTP 调试端口 (默认 8765，非 SSH 22 端口)")
    parser.add_argument("--save-dir", type=Path, default=None, help="抓拍保存根目录")
    args = parser.parse_args(argv)

    app = QApplication(sys.argv)
    win = MaixCamGuiWindow(
        initial_host=args.host,
        initial_port=args.port,
        save_dir=args.save_dir,
    )
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
