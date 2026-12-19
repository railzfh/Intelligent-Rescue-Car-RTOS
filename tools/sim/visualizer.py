"""Dual-pane OpenCV visualizer (2D arena + 320x224 virtual MaixCAM + HUD) for SIL simulation."""
from __future__ import annotations

import math
from pathlib import Path
import time
from typing import Optional, Tuple

import cv2
import numpy as np

from maixcam.protocol import (
    CAMERA_VIEW_FAR,
    CAMERA_VIEW_NEAR,
    TEAM_RED,
    VIS_FLAG_HOME_VALID,
    VIS_FLAG_TARGET_VALID,
)

from .arena import (
    ARENA_SIZE_MM,
    BLUE_RAMP_FRONT,
    BLUE_ZONE_DIVIDER,
    BLUE_ZONE_INNER,
    BLUE_ZONE_OUTER,
    RED_RAMP_FRONT,
    RED_ZONE_DIVIDER,
    RED_ZONE_INNER,
    RED_ZONE_OUTER,
    Rect2D,
    SPEED_BUMPS,
    START_ZONES,
)
from .firmware_bridge import MISSION_STATE_NAMES
from .simulator import SilSimulator, SimFrameSnapshot

# BGR colors for OpenCV drawing.
_BLOCK_BGR = {
    "green": (55, 190, 55),
    "black": (40, 40, 45),
    "orange": (25, 135, 250),
    "cyan": (235, 215, 40),
    "unknown": (190, 80, 190),
    "red_zone": (75, 75, 220),
    "blue_zone": (220, 110, 55),
    "purple_ramp": (185, 75, 175),
    "opponent": (160, 60, 130),
}


def _w2p(x_mm: float, y_mm: float, panel_size: int = 600) -> Tuple[int, int]:
    scale = panel_size / ARENA_SIZE_MM
    px = int(round(x_mm * scale))
    py = int(round((ARENA_SIZE_MM - y_mm) * scale))
    return px, py


def _draw_rect_world(
    canvas: np.ndarray,
    rect: Rect2D,
    color: Tuple[int, int, int],
    thickness: int = -1,
    panel_size: int = 600,
) -> None:
    p1 = _w2p(rect.x1, rect.y2, panel_size)
    p2 = _w2p(rect.x2, rect.y1, panel_size)
    cv2.rectangle(canvas, p1, p2, color, thickness)


def render_composite_frame(sim: SilSimulator, snap: SimFrameSnapshot, speed: float = 1.0, paused: bool = False) -> np.ndarray:
    """Render 1040x600 BGR composite frame: 600x600 top-down arena + 440x600 virtual camera & HUD."""
    arena_px = 600
    right_w = 440
    canvas = np.full((arena_px, arena_px + right_w, 3), (242, 242, 242), dtype=np.uint8)
    left = canvas[:, :arena_px]
    right = canvas[:, arena_px:]
    right[:] = (28, 30, 36)

    # 1. Arena grid (500 mm spacing).
    for mm in range(500, int(ARENA_SIZE_MM), 500):
        p_h1, p_h2 = _w2p(0.0, float(mm), arena_px), _w2p(ARENA_SIZE_MM, float(mm), arena_px)
        p_v1, p_v2 = _w2p(float(mm), 0.0, arena_px), _w2p(float(mm), ARENA_SIZE_MM, arena_px)
        cv2.line(left, p_h1, p_h2, (220, 220, 220), 1)
        cv2.line(left, p_v1, p_v2, (220, 220, 220), 1)

    # 2. Safe zones (purple ramps + red/blue inner mats + 20 mm black dividers).
    _draw_rect_world(left, RED_ZONE_OUTER, (195, 115, 195), -1, arena_px)
    _draw_rect_world(left, RED_ZONE_INNER, (150, 150, 245), -1, arena_px)
    _draw_rect_world(left, RED_ZONE_DIVIDER, (30, 30, 30), -1, arena_px)
    _draw_rect_world(left, RED_RAMP_FRONT, (170, 70, 170), 1, arena_px)

    _draw_rect_world(left, BLUE_ZONE_OUTER, (195, 115, 195), -1, arena_px)
    _draw_rect_world(left, BLUE_ZONE_INNER, (245, 175, 130), -1, arena_px)
    _draw_rect_world(left, BLUE_ZONE_DIVIDER, (30, 30, 30), -1, arena_px)
    _draw_rect_world(left, BLUE_RAMP_FRONT, (170, 70, 170), 1, arena_px)

    cv2.putText(left, "RED MAT", _w2p(1230, 2820, arena_px), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (50, 30, 120), 1)
    cv2.putText(left, "RED CAS", _w2p(1545, 2820, arena_px), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (50, 30, 120), 1)
    cv2.putText(left, "BLUE CAS", _w2p(1220, 170, arena_px), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (120, 50, 20), 1)
    cv2.putText(left, "BLUE MAT", _w2p(1540, 170, arena_px), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (120, 50, 20), 1)

    # 3. Start zones Z1..Z4 & speed bumps.
    for zid, zrect in START_ZONES.items():
        _draw_rect_world(left, zrect, (220, 170, 235), -1, arena_px)
        _draw_rect_world(left, zrect, (150, 70, 170), 1, arena_px)
        cv2.putText(
            left, f"Z{zid}", _w2p(zrect.cx - 40, zrect.cy - 20, arena_px),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (90, 20, 100), 1,
        )
    for bump in SPEED_BUMPS:
        _draw_rect_world(left, bump, (175, 175, 185), -1, arena_px)

    # 4. Robot trajectory trail.
    traj = sim.arena.trajectory
    if len(traj) >= 2:
        pts = np.array([_w2p(x, y, arena_px) for x, y in traj[-600:]], dtype=np.int32)
        cv2.polylines(left, [pts], False, (190, 165, 95), 1, cv2.LINE_AA)

    # 5. Blocks (oriented 50x50 mm cubes).
    for blk in sim.arena.blocks:
        bc, bs = math.cos(blk.phi), math.sin(blk.phi)
        h = blk.radius
        pts = np.array(
            [
                _w2p(blk.x - h * bc + h * bs, blk.y - h * bs - h * bc, arena_px),
                _w2p(blk.x + h * bc + h * bs, blk.y + h * bs - h * bc, arena_px),
                _w2p(blk.x + h * bc - h * bs, blk.y + h * bs + h * bc, arena_px),
                _w2p(blk.x - h * bc - h * bs, blk.y - h * bs + h * bc, arena_px),
            ],
            dtype=np.int32,
        )
        col = _BLOCK_BGR.get(blk.label, (120, 120, 120))
        cv2.fillPoly(left, [pts], col)
        border = (0, 0, 200) if blk.label == "cyan" else (25, 25, 25)
        cv2.polylines(left, [pts], True, border, 1, cv2.LINE_AA)

    # 6. Opponent robot (if active — shape-accurate polygon: wedge / wide_plow / box).
    opp = sim.arena.opponent
    if opp.active:
        oc, os_ = math.cos(opp.theta), math.sin(opp.theta)
        opoly = np.array(
            [_w2p(opp.x + lx * oc - ly * os_, opp.y + lx * os_ + ly * oc, arena_px) for lx, ly in opp.local_polygon()],
            dtype=np.int32,
        )
        opp_col = (
            (180, 45, 165)
            if opp.shape == "wedge"
            else (
                (45, 115, 175)
                if opp.shape == "wide_plow"
                else ((105, 115, 125) if opp.mode == "stuck_mid" else (140, 50, 120))
            )
        )
        cv2.fillPoly(left, [opoly], opp_col)
        cv2.polylines(left, [opoly], True, (35, 10, 45), 2, cv2.LINE_AA)
        op = _w2p(opp.x, opp.y, arena_px)
        tip = _w2p(opp.x + 145.0 * oc, opp.y + 145.0 * os_, arena_px)
        cv2.line(left, op, tip, (255, 255, 255), 2)
        tag = "STK" if opp.mode == "stuck_mid" else {"wedge": "WDG", "wide_plow": "PLW"}.get(opp.shape, "OPP")
        cv2.putText(left, tag, (op[0] - 14, op[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (255, 255, 255), 1)
        if sim.profile.opponent_detect_prob <= 0.0:
            cv2.putText(left, "YOLO-BLIND", (op[0] - 32, op[1] - 24), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (60, 40, 210), 1)

    # 7. Ego robot (camera FOV frustum + chassis + corral wings + live gate bar).
    r = sim.arena.robot
    g = sim.scenario.geometry
    c, s = math.cos(r.theta), math.sin(r.theta)

    def to_world_px(lx: float, ly: float) -> Tuple[int, int]:
        return _w2p(r.x + lx * c - ly * s, r.y + lx * s + ly * c, arena_px)

    # FOV cone lines (68 deg HFOV).
    half_fov = 0.5 * math.radians(g.camera_hfov_deg)
    fov_len = 850.0 if snap.fw.pitch_us >= 1100 else 280.0
    cam_pt = to_world_px(g.camera_x_mm, 0.0)
    fov_l = _w2p(
        r.x + g.camera_x_mm * c + fov_len * math.cos(r.theta + half_fov),
        r.y + g.camera_x_mm * s + fov_len * math.sin(r.theta + half_fov),
        arena_px,
    )
    fov_r = _w2p(
        r.x + g.camera_x_mm * c + fov_len * math.cos(r.theta - half_fov),
        r.y + g.camera_x_mm * s + fov_len * math.sin(r.theta - half_fov),
        arena_px,
    )
    cv2.line(left, cam_pt, fov_l, (170, 200, 235), 1, cv2.LINE_AA)
    cv2.line(left, cam_pt, fov_r, (170, 200, 235), 1, cv2.LINE_AA)

    chassis_poly = np.array(
        [
            to_world_px(g.chassis_rear_mm, -g.chassis_half_w_mm),
            to_world_px(g.chassis_front_mm, -g.chassis_half_w_mm),
            to_world_px(g.chassis_front_mm, g.chassis_half_w_mm),
            to_world_px(g.chassis_rear_mm, g.chassis_half_w_mm),
        ],
        dtype=np.int32,
    )
    body_col = (80, 95, 195) if sim.scenario.team == TEAM_RED else (195, 115, 70)
    cv2.fillPoly(left, [chassis_poly], body_col)
    cv2.polylines(left, [chassis_poly], True, (25, 25, 25), 2)

    # Asymmetric corral arms matching real-car hardware:
    # 1) Fixed left bar (blue, always down) + 20 mm rightward inward hook.
    y_l = g.left_wall_y_inner
    y_r = g.right_wall_y_inner
    t = g.corral_bar_thick_mm

    def draw_local_box(x1: float, y1: float, x2: float, y2: float, color: Tuple[int, int, int], fill: bool = True) -> None:
        poly = np.array(
            [to_world_px(x1, y1), to_world_px(x2, y1), to_world_px(x2, y2), to_world_px(x1, y2)],
            dtype=np.int32,
        )
        if fill:
            cv2.fillPoly(left, [poly], color)
        else:
            cv2.polylines(left, [poly], True, color, 1, cv2.LINE_AA)

    draw_local_box(g.chassis_front_mm, y_l, g.left_hook_x_outer, y_l + t, (205, 115, 35), fill=True)
    draw_local_box(g.left_hook_x_inner, y_l - g.left_hook_inward_mm, g.left_hook_x_outer, y_l + t, (205, 115, 35), fill=True)

    # 2) Movable L-shaped right+front bar (solid orange when closed; faint green outline when lifted open).
    gate_closed = snap.fw.gate_us <= g.gate_closed_threshold_us
    arm_col = (20, 145, 245) if gate_closed else (95, 205, 115)
    draw_local_box(g.chassis_front_mm, y_r - t, g.front_bar_x_outer, y_r, arm_col, fill=gate_closed)
    draw_local_box(
        g.corral_front_mm,
        y_r - t,
        g.front_bar_x_outer,
        y_r + g.front_bar_clear_len_mm,
        arm_col,
        fill=gate_closed,
    )

    # Heading arrow.
    cv2.arrowedLine(left, to_world_px(-30.0, 0.0), to_world_px(95.0, 0.0), (255, 255, 255), 2, tipLength=0.35)
    cv2.rectangle(left, (0, 0), (arena_px - 1, arena_px - 1), (40, 40, 40), 2)

    # 8. Right-top: Virtual 320x224 MaixCAM display.
    cam_x0, cam_y0 = 60, 14
    fw, fh = g.frame_width, g.frame_height
    cam_img = np.full((fh, fw, 3), (225, 225, 225), dtype=np.uint8)
    proj = snap.proj
    if proj is not None:
        hy = max(0, min(fh, int(round(proj.horizon_y))))
        if hy > 0:
            cam_img[:hy, :] = (205, 195, 185)
        cv2.line(cam_img, (0, hy), (fw - 1, hy), (130, 130, 140), 1)
        for b in proj.blobs:
            col = _BLOCK_BGR.get(b.label, (160, 160, 160))
            if b.label in ("red_zone", "blue_zone", "purple_ramp"):
                cv2.rectangle(cam_img, (b.x, b.y), (b.x2, b.y2), col, -1)
                if b.divider_x is not None:
                    dx = int(round(b.divider_x))
                    cv2.line(cam_img, (dx, b.y), (dx, b.y2), (20, 20, 20), 2)
            else:
                cv2.rectangle(cam_img, (b.x, b.y), (b.x2, b.y2), col, 2)
                cv2.putText(
                    cam_img, b.label[:3].upper(), (b.x, max(10, b.y - 2)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.34, col, 1,
                )

    # Draw near_corral_roi & center crosshair.
    croi = sim.vision_cfg.near_corral_roi
    is_near = snap.vis is not None and snap.vis.camera_view == CAMERA_VIEW_NEAR
    roi_col = (0, 230, 0) if is_near else (0, 190, 220)
    cv2.rectangle(cam_img, (croi[0], croi[1]), (croi[0] + croi[2], croi[1] + croi[3]), roi_col, 1)
    cv2.line(cam_img, (fw // 2, 0), (fw // 2, fh - 1), (140, 140, 140), 1)

    if snap.vis is not None:
        hfov_rad = math.radians(g.camera_hfov_deg)
        if snap.vis.flags & VIS_FLAG_TARGET_VALID:
            tx = int(round(0.5 * fw * (1.0 - (snap.vis.target_err_x_mrad * 0.001) / (0.5 * hfov_rad))))
            cv2.line(cam_img, (tx, 0), (tx, fh - 1), (0, 255, 80), 1)
        if snap.vis.flags & VIS_FLAG_HOME_VALID:
            hx = int(round(0.5 * fw * (1.0 - (snap.vis.home_err_x_mrad * 0.001) / (0.5 * hfov_rad))))
            cv2.line(cam_img, (hx, 0), (hx, fh - 1), (0, 140, 255), 1)

    if proj is not None and (proj.outage_active or proj.frame_dropped):
        tag = "VISION OUTAGE" if proj.outage_active else "FRAME DROPPED"
        cv2.putText(cam_img, tag, (72, 118), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

    right[cam_y0 : cam_y0 + fh, cam_x0 : cam_x0 + fw] = cam_img
    cv2.rectangle(right, (cam_x0 - 1, cam_y0 - 1), (cam_x0 + fw, cam_y0 + fh), (120, 125, 135), 1)

    # 9. Right-bottom HUD text.
    y = cam_y0 + fh + 22
    st_name = MISSION_STATE_NAMES.get(snap.fw.mission_state, str(snap.fw.mission_state))
    team_name = "RED" if sim.scenario.team == TEAM_RED else "BLUE"
    view_name = "TR"
    if snap.vis is not None:
        view_name = {0: "TR", 1: "FAR", 2: "NEAR"}.get(snap.vis.camera_view, "?")

    lines = [
        (f"{st_name}  ({snap.match_elapsed_ms/1000.0:5.1f}s / {sim.scenario.duration_s:.0f}s)", (80, 240, 255), 0.52),
        (
            f"Team:{team_name} Z{sim.scenario.start_zone} LOAD:{sim.scenario.max_materials_per_trip} "
            f"Prof:{sim.profile.name}  x{speed:.0f}" + (" [PAUSED]" if paused else ""),
            (215, 220, 230),
            0.42,
        ),
        (
            f"Gate:{snap.fw.gate_us}us({'CL' if snap.fw.gate_closed_cmd else 'OP'}) "
            f"Pitch:{snap.fw.pitch_us}us({'TRK' if snap.fw.pitch_track_active else view_name}) "
            f"Stall:{int(snap.fw.stalled)}",
            (200, 230, 200),
            0.42,
        ),
        (
            f"Vx:{snap.fw.vx_mps:+.2f}m/s  W:{snap.fw.omega_rad_s:+.2f}rad/s  Esc:{snap.fw.consecutive_escapes}",
            (190, 200, 215),
            0.42,
        ),
        (
            f"TRUE SCORE: {snap.referee.true_score}  FirstGreen:{'OK' if snap.referee.first_green_legal else 'NO'}",
            (90, 255, 130) if snap.referee.first_green_legal else (180, 210, 255),
            0.50,
        ),
        (
            f"Scored (G/B/O): {snap.referee.scored_green}/{snap.referee.scored_black}/{snap.referee.scored_orange}  "
            f"FW: {snap.fw.delivered_green}/{snap.fw.delivered_black}/{snap.fw.delivered_orange}",
            (220, 225, 235),
            0.42,
        ),
        (
            f"Corral GT: G={snap.corral_gt['green']} B={snap.corral_gt['black']} "
            f"O={snap.corral_gt['orange']} C={snap.corral_gt['cyan']}",
            (210, 215, 225),
            0.42,
        ),
        (
            f"WrongHalf:{snap.referee.wrong_half_blocks} Ramp:{snap.referee.stranded_on_ramp} "
            f"CyanZone:{snap.referee.cyan_in_zone} OppZone:{snap.referee.blocks_in_opp_zone}",
            (90, 120, 255) if (snap.referee.cyan_in_zone or snap.referee.wrong_half_blocks) else (190, 200, 210),
            0.41,
        ),
    ]
    for txt, col, sc in lines:
        cv2.putText(right, txt, (14, y), cv2.FONT_HERSHEY_SIMPLEX, sc, col, 1, cv2.LINE_AA)
        y += 23

    # Show up to 5 latest rule violations.
    y += 6
    cv2.putText(right, "Rule Audit:", (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (170, 180, 195), 1)
    y += 20
    if not snap.referee.violations:
        cv2.putText(right, "  (no violations)", (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (110, 210, 130), 1)
    else:
        for v in snap.referee.violations[-5:]:
            col = (70, 90, 255) if v.severity == "hard" else (60, 200, 255)
            msg = f"  [{v.time_ms/1000:.1f}s] {v.code}"
            cv2.putText(right, msg[:48], (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.39, col, 1)
            y += 18

    cv2.putText(
        right,
        "[SPACE] Pause  [+/-] Speed  [S] Step  [Q] Quit",
        (14, arena_px - 12),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.38,
        (145, 155, 170),
        1,
    )
    return canvas


class LiveVisualizer:
    """Interactive OpenCV window callback for SilSimulator.run()."""

    def __init__(self, initial_speed: float = 4.0, window_name: str = "Intelligent Rescue Car — 2D/2.5D SIL") -> None:
        self.speed = max(0.5, float(initial_speed))
        self.window_name = window_name
        self.paused = False
        self._step_once = False
        self._last_draw_wall = time.perf_counter()
        self._last_sim_ms = 0

    def __call__(self, sim: SilSimulator, snap: SimFrameSnapshot) -> bool:
        now_wall = time.perf_counter()
        sim_delta_ms = snap.now_ms - self._last_sim_ms
        # Throttle rendering to ~30 fps while honoring playback speed.
        target_wall_dt = (sim_delta_ms / 1000.0) / max(0.25, self.speed)
        if not self.paused and (now_wall - self._last_draw_wall) < min(target_wall_dt, 0.030):
            return True

        while True:
            frame = render_composite_frame(sim, snap, speed=self.speed, paused=self.paused)
            cv2.imshow(self.window_name, frame)
            wait_ms = 25 if self.paused else max(1, int(round(max(0.001, target_wall_dt - (time.perf_counter() - self._last_draw_wall)) * 1000.0)))
            key = cv2.waitKey(min(wait_ms, 50)) & 0xFF
            if key in (ord("q"), ord("Q"), 27):
                cv2.destroyWindow(self.window_name)
                return False
            if key == ord(" "):
                self.paused = not self.paused
            elif key in (ord("+"), ord("=")):
                self.speed = min(32.0, self.speed * 1.5)
            elif key in (ord("-"), ord("_")):
                self.speed = max(0.5, self.speed / 1.5)
            elif key in (ord("s"), ord("S")) and self.paused:
                self._step_once = True
                break
            if not self.paused:
                break

        self._last_draw_wall = time.perf_counter()
        self._last_sim_ms = snap.now_ms
        return True

    def close(self) -> None:
        try:
            cv2.destroyWindow(self.window_name)
        except cv2.error:
            pass


def save_snapshot_png(sim: SilSimulator, snap: SimFrameSnapshot, output_path: Path) -> Path:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    frame = render_composite_frame(sim, snap, speed=1.0, paused=False)
    cv2.imwrite(str(output_path), frame)
    return output_path
