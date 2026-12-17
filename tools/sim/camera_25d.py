"""2.5D pinhole camera projection, dirty-vision noise injection, and MaixCAM settle-drain model."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import random
from typing import Deque, List, Optional, Sequence, Tuple

from maixcam.protocol import (
    TEL_FLAG_CAMERA_NEAR,
    TEL_FLAG_CAMERA_SETTLED,
    TEL_FLAG_GATE_CLOSED,
    TEL_FLAG_GATE_SETTLED,
    TEL_FLAG_SETTLE_GEN_MASK,
    TEL_FLAG_SETTLE_GEN_SHIFT,
)
from maixcam.vision import Blob

from .arena import (
    Arena2D,
    BLUE_RAMP_FRONT,
    BLUE_ZONE_INNER,
    RED_RAMP_FRONT,
    RED_ZONE_INNER,
    Rect2D,
)
from .config import DisturbanceProfile, RobotGeometry


@dataclass(frozen=True)
class ProjectedView:
    blobs: List[Blob]
    pitch_down_deg: float
    horizon_y: float
    outage_active: bool = False
    frame_dropped: bool = False


def _clip_polygon_near_z(
    pts_cam: Sequence[Tuple[float, float, float]], z_min: float = 20.0
) -> List[Tuple[float, float, float]]:
    """Sutherland-Hodgman clip of a 3D polygon in camera coordinates against z >= z_min."""
    if not pts_cam:
        return []
    out: List[Tuple[float, float, float]] = []
    n = len(pts_cam)
    for i in range(n):
        a = pts_cam[i]
        b = pts_cam[(i + 1) % n]
        a_in = a[2] >= z_min
        b_in = b[2] >= z_min
        if a_in and b_in:
            out.append(b)
        elif a_in and not b_in:
            t = (z_min - a[2]) / (b[2] - a[2])
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), z_min))
        elif not a_in and b_in:
            t = (z_min - a[2]) / (b[2] - a[2])
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), z_min))
            out.append(b)
    return out


class Camera25D:
    """Projects 2D arena + height into 320x224 MaixCAM Blobs using live firmware pitch_us."""

    def __init__(self, geom: RobotGeometry, profile: DisturbanceProfile, rng: random.Random) -> None:
        self.geom = geom
        self.profile = profile
        self.rng = rng
        self.fw = geom.frame_width
        self.fh = geom.frame_height
        self.cx0 = 0.5 * self.fw
        self.cy0 = 0.5 * self.fh
        self.fx = self.cx0 / math.tan(0.5 * math.radians(geom.camera_hfov_deg))
        self.fy = self.fx

        # Optional extra NPU/camera pipeline delay buffer (for dirty_stress testing).
        self._delay_queue: Deque[ProjectedView] = deque()
        self._outage_until_ms: int = 0

    def _world_to_cam(
        self,
        wx: float,
        wy: float,
        wz: float,
        cam_wx: float,
        cam_wy: float,
        cos_t: float,
        sin_t: float,
        cos_p: float,
        sin_p: float,
    ) -> Tuple[float, float, float]:
        dx = wx - cam_wx
        dy = wy - cam_wy
        fwd = dx * cos_t + dy * sin_t
        left = -dx * sin_t + dy * cos_t
        down = self.geom.camera_height_mm - wz
        z_cam = fwd * cos_p + down * sin_p
        y_cam = -fwd * sin_p + down * cos_p
        x_cam = -left
        return (x_cam, y_cam, z_cam)

    def _project_pt(self, pt_cam: Tuple[float, float, float]) -> Tuple[float, float]:
        x_c, y_c, z_c = pt_cam
        u = self.cx0 + self.fx * (x_c / z_c)
        v = self.cy0 + self.fy * (y_c / z_c)
        return (u, v)

    def _project_ground_rect(
        self,
        rect: Rect2D,
        z_height: float,
        cam_wx: float,
        cam_wy: float,
        cos_t: float,
        sin_t: float,
        cos_p: float,
        sin_p: float,
    ) -> Optional[Tuple[int, int, int, int, float]]:
        corners_w = [
            (rect.x1, rect.y1, 0.0),
            (rect.x2, rect.y1, 0.0),
            (rect.x2, rect.y2, 0.0),
            (rect.x1, rect.y2, 0.0),
        ]
        if z_height > 0.0:
            top_w = [
                (rect.x1, rect.y1, z_height),
                (rect.x2, rect.y1, z_height),
                (rect.x2, rect.y2, z_height),
                (rect.x1, rect.y2, z_height),
            ]
        else:
            top_w = []

        polys = [corners_w] + ([top_w] if top_w else [])
        us: List[float] = []
        vs: List[float] = []
        zs: List[float] = []
        for poly in polys:
            cam_pts = [
                self._world_to_cam(wx, wy, wz, cam_wx, cam_wy, cos_t, sin_t, cos_p, sin_p)
                for wx, wy, wz in poly
            ]
            clipped = _clip_polygon_near_z(cam_pts, z_min=20.0)
            for p in clipped:
                u, v = self._project_pt(p)
                us.append(u)
                vs.append(v)
                zs.append(p[2])
        if not us:
            return None
        x1 = max(0, min(self.fw - 1, int(math.floor(min(us)))))
        y1 = max(0, min(self.fh - 1, int(math.floor(min(vs)))))
        x2 = max(0, min(self.fw, int(math.ceil(max(us)))))
        y2 = max(0, min(self.fh, int(math.ceil(max(vs)))))
        if x2 <= x1 + 1 or y2 <= y1 + 1:
            return None
        return (x1, y1, x2 - x1, y2 - y1, min(zs))

    def _project_box_3d(
        self,
        cx: float,
        cy: float,
        half_w: float,
        half_l: float,
        height: float,
        cam_wx: float,
        cam_wy: float,
        cos_t: float,
        sin_t: float,
        cos_p: float,
        sin_p: float,
        yaw_rad: float = 0.0,
    ) -> Optional[Tuple[int, int, int, int, float]]:
        cyaw = math.cos(yaw_rad)
        syaw = math.sin(yaw_rad)
        xy_corners = (
            (cx - half_w * cyaw + half_l * syaw, cy - half_w * syaw - half_l * cyaw),
            (cx + half_w * cyaw + half_l * syaw, cy + half_w * syaw - half_l * cyaw),
            (cx + half_w * cyaw - half_l * syaw, cy + half_w * syaw + half_l * cyaw),
            (cx - half_w * cyaw - half_l * syaw, cy - half_w * syaw + half_l * cyaw),
        )
        cam_pts = [
            self._world_to_cam(wx, wy, wz, cam_wx, cam_wy, cos_t, sin_t, cos_p, sin_p)
            for wx, wy in xy_corners
            for wz in (0.0, height)
        ]
        front_pts = [p for p in cam_pts if p[2] > 20.0]
        if len(front_pts) < 2:
            return None
        us: List[float] = []
        vs: List[float] = []
        for p in front_pts:
            u, v = self._project_pt(p)
            us.append(u)
            vs.append(v)
        x1 = max(0, min(self.fw - 1, int(math.floor(min(us)))))
        y1 = max(0, min(self.fh - 1, int(math.floor(min(vs)))))
        x2 = max(0, min(self.fw, int(math.ceil(max(us)))))
        y2 = max(0, min(self.fh, int(math.ceil(max(vs)))))
        if x2 <= x1 + 1 or y2 <= y1 + 1:
            return None
        min_z = min(p[2] for p in front_pts)
        return (x1, y1, x2 - x1, y2 - y1, min_z)

    def _jitter_rect(self, x: int, y: int, w: int, h: int, sigma: float) -> Tuple[int, int, int, int]:
        if sigma <= 0.0:
            return x, y, w, h
        dx = int(round(self.rng.gauss(0.0, sigma)))
        dy = int(round(self.rng.gauss(0.0, sigma)))
        dw = int(round(self.rng.gauss(0.0, sigma * 0.4)))
        dh = int(round(self.rng.gauss(0.0, sigma * 0.4)))
        nx = max(0, min(self.fw - 2, x + dx))
        ny = max(0, min(self.fh - 2, y + dy))
        nw = max(2, min(self.fw - nx, w + dw))
        nh = max(2, min(self.fh - ny, h + dh))
        return nx, ny, nw, nh

    def capture(self, arena: Arena2D, pitch_us: int, now_ms: int, dt_ms: int) -> ProjectedView:
        """Render synthetic YOLO/Hybrid detections from current 2D world and apply dirty-env noise."""
        p = self.profile
        # Check burst vision outage (simulates NPU stall / serial glitch / glare blackout).
        if now_ms < self._outage_until_ms:
            return ProjectedView(blobs=[], pitch_down_deg=self.geom.pitch_down_deg_from_us(pitch_us),
                                 horizon_y=40.0, outage_active=True, frame_dropped=True)
        if p.outage_prob_per_s > 0.0 and self.rng.random() < p.outage_prob_per_s * (dt_ms * 0.001):
            dur = self.rng.randint(p.outage_dur_ms[0], p.outage_dur_ms[1])
            self._outage_until_ms = now_ms + dur
            return ProjectedView(blobs=[], pitch_down_deg=self.geom.pitch_down_deg_from_us(pitch_us),
                                 horizon_y=40.0, outage_active=True, frame_dropped=True)

        pitch_deg = self.geom.pitch_down_deg_from_us(pitch_us)
        pitch_rad = math.radians(pitch_deg)
        cos_p, sin_p = math.cos(pitch_rad), math.sin(pitch_rad)
        horizon_y = self.cy0 - self.fy * math.tan(pitch_rad)

        rx, ry, theta = arena.robot.x, arena.robot.y, arena.robot.theta
        cos_t, sin_t = math.cos(theta), math.sin(theta)
        cam_wx = rx + self.geom.camera_x_mm * cos_t
        cam_wy = ry + self.geom.camera_x_mm * sin_t

        blobs: List[Blob] = []

        # 1. Safe zones + 20 mm black divider projection.
        for label, zrect, ramp_rect in (
            ("red_zone", RED_ZONE_INNER, RED_RAMP_FRONT),
            ("blue_zone", BLUE_ZONE_INNER, BLUE_RAMP_FRONT),
        ):
            if p.zone_miss_prob > 0.0 and self.rng.random() < p.zone_miss_prob:
                continue
            proj = self._project_ground_rect(zrect, 0.0, cam_wx, cam_wy, cos_t, sin_t, cos_p, sin_p)
            if proj is not None:
                x, y, w, h, _ = proj
                x, y, w, h = self._jitter_rect(x, y, w, h, p.bbox_jitter_px * 0.6)
                px = w * h
                # Project black divider midpoint onto image x.
                div_front = self._world_to_cam(
                    zrect.cx, zrect.y1 if label == "red_zone" else zrect.y2, 0.0,
                    cam_wx, cam_wy, cos_t, sin_t, cos_p, sin_p,
                )
                div_back = self._world_to_cam(
                    zrect.cx, zrect.y2 if label == "red_zone" else zrect.y1, 0.0,
                    cam_wx, cam_wy, cos_t, sin_t, cos_p, sin_p,
                )
                clipped_div = _clip_polygon_near_z([div_front, div_back], z_min=20.0)
                divider_x: Optional[float] = None
                if clipped_div:
                    div_us = [self._project_pt(pt)[0] for pt in clipped_div]
                    divider_x = sum(div_us) / len(div_us)
                    if p.zone_divider_noise_px > 0.0:
                        divider_x += self.rng.gauss(0.0, p.zone_divider_noise_px)
                    divider_x = max(float(x + 2), min(float(x + w - 2), divider_x))
                blobs.append(
                    Blob(
                        label=label,
                        x=x,
                        y=y,
                        w=w,
                        h=h,
                        pixels=px,
                        density=0.92,
                        from_yolo=True,
                        score=0.90,
                        divider_x=divider_x,
                    )
                )

            # Front purple ramp strip (20 mm height).
            if not (p.ramp_occlude_prob > 0.0 and self.rng.random() < p.ramp_occlude_prob):
                rproj = self._project_ground_rect(ramp_rect, 20.0, cam_wx, cam_wy, cos_t, sin_t, cos_p, sin_p)
                if rproj is not None:
                    rx1, ry1, rw, rh, _ = rproj
                    rx1, ry1, rw, rh = self._jitter_rect(rx1, ry1, rw, rh, p.bbox_jitter_px * 0.5)
                    blobs.append(
                        Blob(
                            label="purple_ramp",
                            x=rx1,
                            y=ry1,
                            w=rw,
                            h=rh,
                            pixels=rw * rh,
                            density=0.88,
                            from_yolo=True,
                            score=0.85,
                        )
                    )

        # 2. Project dynamic objects (opponent + 20 blocks) front-to-back for occlusion.
        dynamic_items: List[Tuple[float, str, int, int, int, int]] = []
        if arena.opponent.active:
            opp = arena.opponent
            if opp.shape == "wedge":
                opp_hw, opp_hl = 140.0, 110.0
            elif opp.shape == "wide_plow":
                opp_hw, opp_hl = 130.0, 145.0
            else:
                opp_hw, opp_hl = 115.0, 115.0
            oproj = self._project_box_3d(
                opp.x, opp.y, opp_hw, opp_hl, 150.0,
                cam_wx, cam_wy, cos_t, sin_t, cos_p, sin_p,
                yaw_rad=opp.theta,
            )
            if oproj is not None:
                ox, oy, ow, oh, oz = oproj
                dynamic_items.append((oz, "opponent", ox, oy, ow, oh))

        half_b = 0.5 * self.geom.block_size_mm
        for blk in arena.blocks:
            bproj = self._project_box_3d(
                blk.x, blk.y, half_b, half_b, self.geom.block_height_mm,
                cam_wx, cam_wy, cos_t, sin_t, cos_p, sin_p,
                yaw_rad=blk.phi,
            )
            if bproj is not None:
                bx, by, bw, bh, bz = bproj
                dynamic_items.append((bz, blk.label, bx, by, bw, bh))

        dynamic_items.sort(key=lambda item: item[0])
        occluders: List[Tuple[int, int, int, int]] = []
        block_labels = ("green", "black", "orange", "cyan")

        for z_cam, lbl, x, y, w, h in dynamic_items:
            # Check occlusion by closer objects.
            area = max(1, w * h)
            max_cover = 0.0
            for ox1, oy1, ox2, oy2 in occluders:
                ix1 = max(x, ox1)
                iy1 = max(y, oy1)
                ix2 = min(x + w, ox2)
                iy2 = min(y + h, oy2)
                if ix2 > ix1 and iy2 > iy1:
                    cover = ((ix2 - ix1) * (iy2 - iy1)) / float(area)
                    if cover > max_cover:
                        max_cover = cover
            if max_cover > 0.72:
                continue
            # Opponent ALWAYS physically occludes blocks behind it even when YOLO fails to recognize it!
            occluders.append((x, y, x + w, y + h))

            # Apply realistic YOLO opponent blindness & occasional false-class glint on unseen opponents.
            if lbl == "opponent":
                if p.opponent_detect_prob <= 0.0 or (p.opponent_detect_prob < 1.0 and self.rng.random() >= p.opponent_detect_prob):
                    if p.opponent_false_class_prob > 0.0 and self.rng.random() < p.opponent_false_class_prob:
                        # Unrecognized opponent's colored chassis/wedge occasionally flickers as a spurious
                        # black/orange sub-patch to stress-test vision filtering!
                        sub_w = max(8, int(w * 0.45))
                        sub_h = max(8, int(h * 0.45))
                        sub_x = x + (w - sub_w) // 2
                        sub_y = y + (h - sub_h)
                        jx, jy, jw, jh = self._jitter_rect(sub_x, sub_y, sub_w, sub_h, p.bbox_jitter_px)
                        blobs.append(
                            Blob(
                                label=self.rng.choice(("black", "orange")),
                                x=jx,
                                y=jy,
                                w=jw,
                                h=jh,
                                pixels=jw * jh,
                                density=0.80,
                                from_yolo=True,
                                score=0.52,
                            )
                        )
                    continue

            # Apply dirty-environment detection misses & class noise.
            if lbl == "cyan":
                if p.cyan_miss_prob > 0.0 and self.rng.random() < p.cyan_miss_prob:
                    continue
            elif lbl in ("green", "black", "orange"):
                if p.target_miss_prob > 0.0 and self.rng.random() < p.target_miss_prob:
                    continue

            det_label = lbl
            if lbl in block_labels and p.wrong_class_prob > 0.0 and self.rng.random() < p.wrong_class_prob:
                det_label = self.rng.choice([c for c in block_labels if c != lbl])

            jx, jy, jw, jh = self._jitter_rect(x, y, w, h, p.bbox_jitter_px)
            jpx = jw * jh
            blobs.append(
                Blob(
                    label=det_label,
                    x=jx,
                    y=jy,
                    w=jw,
                    h=jh,
                    pixels=jpx,
                    density=0.90,
                    from_yolo=True,
                    score=max(0.46, min(0.98, 0.92 - 0.00015 * z_cam)),
                )
            )

        view = ProjectedView(
            blobs=blobs,
            pitch_down_deg=pitch_deg,
            horizon_y=horizon_y,
            outage_active=False,
            frame_dropped=False,
        )

        # Apply configurable extra frame latency (pipeline delay).
        if p.extra_delay_frames > 0:
            self._delay_queue.append(view)
            while len(self._delay_queue) > p.extra_delay_frames + 1:
                self._delay_queue.popleft()
            view = self._delay_queue[0]

        if p.frame_drop_prob > 0.0 and self.rng.random() < p.frame_drop_prob:
            return ProjectedView(
                blobs=view.blobs,
                pitch_down_deg=view.pitch_down_deg,
                horizon_y=view.horizon_y,
                outage_active=False,
                frame_dropped=True,
            )
        return view


class MaixcamDrainModel:
    """Faithful replica of the telemetry-driven camera drain & settle-gen fence in maixcam/main.py."""

    def __init__(self, drain_depth: int = 5) -> None:
        # _CAMERA_BUFF_NUM(3) + 1 in-flight + 1 dual_buff = 5 frames (mirrors maixcam/main.py).
        self.drain_depth = drain_depth
        self.prev_camera_near = False
        self.prev_camera_settled = False
        self.prev_gate_open_settled = False
        self.prev_gate_closed_settled = False
        self.fenced_pre_match_gen = 0
        self.fenced_gate_close_gen = 0
        self.fenced_gate_open_gen = 0
        self.pre_match_drain = 0
        self.gate_close_drain = 0
        self.gate_open_drain = 0
        self.cam_settle_drain = drain_depth
        self.gate_settle_drain = 0

    def observe_telemetry(self, status_flags: int) -> None:
        cam_near = bool(status_flags & TEL_FLAG_CAMERA_NEAR)
        cam_settled = bool(status_flags & TEL_FLAG_CAMERA_SETTLED)
        g_closed = bool(status_flags & TEL_FLAG_GATE_CLOSED)
        g_settled = bool(status_flags & TEL_FLAG_GATE_SETTLED)
        g_open_settled = (not g_closed) and g_settled
        g_closed_settled = g_closed and g_settled
        tel_gen = (status_flags & TEL_FLAG_SETTLE_GEN_MASK) >> TEL_FLAG_SETTLE_GEN_SHIFT

        if cam_near != self.prev_camera_near or not cam_settled:
            self.cam_settle_drain = self.drain_depth
            self.prev_camera_near = cam_near
        elif cam_settled and not self.prev_camera_settled:
            self.cam_settle_drain = self.drain_depth
        self.prev_camera_settled = cam_settled

        if not g_settled:
            self.gate_settle_drain = 0
        elif (g_open_settled and not self.prev_gate_open_settled) or (
            g_closed_settled and not self.prev_gate_closed_settled
        ):
            self.gate_settle_drain = self.drain_depth
        self.prev_gate_open_settled = g_open_settled
        self.prev_gate_closed_settled = g_closed_settled

        pm_ready = (not cam_near) and cam_settled and g_open_settled and (1 <= tel_gen <= 3)
        if not pm_ready:
            self.fenced_pre_match_gen = 0
            self.pre_match_drain = 0
        elif tel_gen != self.fenced_pre_match_gen:
            self.fenced_pre_match_gen = tel_gen
            self.pre_match_drain = self.drain_depth

        gc_ready = cam_near and cam_settled and g_closed_settled and (1 <= tel_gen <= 3)
        if not gc_ready:
            self.fenced_gate_close_gen = 0
            self.gate_close_drain = 0
        elif tel_gen != self.fenced_gate_close_gen:
            self.fenced_gate_close_gen = tel_gen
            self.gate_close_drain = self.drain_depth

        go_ready = cam_near and cam_settled and g_open_settled and (1 <= tel_gen <= 3)
        if not go_ready:
            self.fenced_gate_open_gen = 0
            self.gate_open_drain = 0
        elif tel_gen != self.fenced_gate_open_gen:
            self.fenced_gate_open_gen = tel_gen
            self.gate_open_drain = self.drain_depth

    def step_frame(self, status_flags: int) -> Tuple[bool, bool, int, int]:
        """Advance one camera capture tick; return (eff_cam_settled, eff_gate_settled, pm_gen, gate_gen)."""
        cam_near = bool(status_flags & TEL_FLAG_CAMERA_NEAR)
        cam_settled = bool(status_flags & TEL_FLAG_CAMERA_SETTLED)
        g_closed = bool(status_flags & TEL_FLAG_GATE_CLOSED)
        g_settled = bool(status_flags & TEL_FLAG_GATE_SETTLED)
        g_open_settled = (not g_closed) and g_settled
        g_closed_settled = g_closed and g_settled
        tel_gen = (status_flags & TEL_FLAG_SETTLE_GEN_MASK) >> TEL_FLAG_SETTLE_GEN_SHIFT

        draining_cam = self.cam_settle_drain > 0
        if draining_cam:
            self.cam_settle_drain -= 1
        draining_gate = self.gate_settle_drain > 0
        if draining_gate:
            self.gate_settle_drain -= 1
        draining_pm = self.pre_match_drain > 0
        if draining_pm:
            self.pre_match_drain -= 1
        draining_gc = self.gate_close_drain > 0
        if draining_gc:
            self.gate_close_drain -= 1
        draining_go = self.gate_open_drain > 0
        if draining_go:
            self.gate_open_drain -= 1

        eff_cam = cam_settled and (not draining_cam) and (not draining_pm)
        eff_gate = (
            g_settled
            and (not draining_gate)
            and (not draining_pm)
            and (not draining_gc)
            and (not draining_go)
        )

        pm_ready = (not cam_near) and cam_settled and g_open_settled and (1 <= tel_gen <= 3)
        eff_pm_gen = (
            tel_gen if (pm_ready and eff_cam and eff_gate and self.fenced_pre_match_gen == tel_gen) else 0
        )

        gc_ready = cam_near and cam_settled and g_closed_settled and (1 <= tel_gen <= 3)
        go_ready = cam_near and cam_settled and g_open_settled and (1 <= tel_gen <= 3)
        if gc_ready and eff_cam and eff_gate and self.fenced_gate_close_gen == tel_gen:
            eff_gate_gen = tel_gen
        elif go_ready and eff_cam and eff_gate and self.fenced_gate_open_gen == tel_gen:
            eff_gate_gen = tel_gen
        else:
            eff_gate_gen = 0
        return eff_cam, eff_gate, eff_pm_gen, eff_gate_gen
