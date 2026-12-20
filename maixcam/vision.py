"""Vision decision pipeline for single-axis pitch MaixCAM on Intelligent Rescue Car.

Consumes canonical YOLO detections (``Blob``) plus optional RGB888 frame crops for
same-frame white-floor adaptive safe-zone checks, and outputs compact ``VisionState``
frames for DM-MC02. Fully testable on desktop Python with zero MaixPy/OpenCV deps.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from .config import RescueVisionConfig
from .protocol import (
    CAMERA_VIEW_FAR,
    CAMERA_VIEW_NEAR,
    CAMERA_VIEW_TRANSITION,
    MISSION_APPROACH_HOME,
    MISSION_APPROACH_TARGET,
    MISSION_BENCH_STRAIGHT,
    MISSION_DROP_BACKOUT_VERIFY,
    MISSION_DROP_OPEN_AND_PUSH,
    MISSION_FIND_HOME,
    MISSION_PRE_MATCH,
    MISSION_SEARCH_TARGET,
    TARGET_BLACK_CORE,
    TARGET_CYAN_HAZARD,
    TARGET_GREEN_MATERIAL,
    TARGET_NONE,
    TARGET_ORANGE_CASUALTY,
    TEAM_BLUE,
    TEAM_RED,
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
    VIS_FLAG_PRE_MATCH_GEN_SHIFT,
    VIS_FLAG_RAMP_VISIBLE,
    VIS_FLAG_REAR_CLEAR,
    VIS_FLAG_SETTLE_GEN_SHIFT,
    VIS_FLAG_SWEEP_CLEAR,
    VIS_FLAG_TARGET_HOOK_NEEDED,
    VIS_FLAG_TARGET_VALID,
    VisionState,
)


@dataclass(frozen=True)
class Blob:
    label: str  # green, black, orange, cyan, unknown, red_zone, blue_zone, purple_ramp, blackbar, opponent
    x: int
    y: int
    w: int
    h: int
    pixels: int
    density: float = 1.0  # pixels / (w * h)
    in_corral: Optional[bool] = None
    in_sweep: Optional[bool] = None
    from_yolo: bool = True
    score: Optional[float] = None
    divider_x: Optional[float] = None

    @property
    def cx(self) -> float:
        return self.x + 0.5 * self.w

    @property
    def cy(self) -> float:
        return self.y + 0.5 * self.h

    @property
    def x2(self) -> int:
        return self.x + self.w

    @property
    def y2(self) -> int:
        return self.y + self.h


def _rects_intersect(ax: int, ay: int, aw: int, ah: int, bx: int, by: int, bw: int, bh: int) -> bool:
    return ax < bx + bw and ax + aw > bx and ay < by + bh and ay + ah > by


def _rect_intersection(
    ax: int, ay: int, aw: int, ah: int, bx: int, by: int, bw: int, bh: int
) -> Optional[Tuple[int, int, int, int]]:
    ix1 = max(ax, bx)
    iy1 = max(ay, by)
    ix2 = min(ax + aw, bx + bw)
    iy2 = min(ay + ah, by + bh)
    if ix2 <= ix1 or iy2 <= iy1:
        return None
    return (ix1, iy1, ix2, iy2)


def _blob_in_roi(blob: Blob, roi: Sequence[int]) -> bool:
    return _rects_intersect(blob.x, blob.y, blob.w, blob.h, roi[0], roi[1], roi[2], roi[3])


def _label_to_target_type(label: str) -> int:
    mapping = {
        "green": TARGET_GREEN_MATERIAL,
        "black": TARGET_BLACK_CORE,
        "orange": TARGET_ORANGE_CASUALTY,
        "cyan": TARGET_CYAN_HAZARD,
    }
    return mapping.get(label, TARGET_NONE)


def _read_rgb888_crop(img, x: int, y: int, w: int, h: int) -> Optional[bytes]:
    """Read an RGB888 byte buffer for ``(x, y, w, h)`` from a MaixPy Image (or test stub)."""
    if img is None or w <= 0 or h <= 0:
        return None
    crop_fn = getattr(img, "crop", None)
    if not callable(crop_fn):
        return None
    try:
        sub = crop_fn(x, y, w, h)
        to_bytes_fn = getattr(sub, "to_bytes", None)
        if not callable(to_bytes_fn):
            return None
        raw = to_bytes_fn()
    except Exception:
        return None
    if not isinstance(raw, (bytes, bytearray, memoryview)):
        return None
    if len(raw) != w * h * 3:
        return None
    return raw if isinstance(raw, bytes) else bytes(raw)


def _point_in_any_rect(px: int, py: int, rects: Sequence[Tuple[int, int, int, int]]) -> bool:
    for rx1, ry1, rx2, ry2 in rects:
        if rx1 <= px < rx2 and ry1 <= py < ry2:
            return True
    return False


_GROUND_ANTI_FLIP_MAX_RAD = 1.80
_GROUND_DETOUR_HYST_CM = 20.0
_GROUND_DIRECT_RESET_FRAMES = 3
_GROUND_FAN_OFFSETS_CM = (-65.0, -45.0, -28.0, 28.0, 45.0, 65.0)
_GROUND_OBS_MEM_TTL_S = 6.0
_GROUND_OBS_MEM_MAX = 12


def _wrap_angle_rad(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return math.pi if wrapped <= -math.pi else wrapped


def _project_h(
    h_mat: Sequence[Sequence[float]],
    x: float,
    y: float,
) -> Optional[Tuple[float, float]]:
    """Apply a 3x3 homography matrix in pure Python, rejecting invalid/behind-plane denominators."""
    w = h_mat[2][0] * x + h_mat[2][1] * y + h_mat[2][2]
    if w <= 1e-6 or not math.isfinite(w):
        return None
    ox = (h_mat[0][0] * x + h_mat[0][1] * y + h_mat[0][2]) / w
    oy = (h_mat[1][0] * x + h_mat[1][1] * y + h_mat[1][2]) / w
    if not (math.isfinite(ox) and math.isfinite(oy)):
        return None
    return ox, oy


def _project_px_to_cm(
    h_mat: Sequence[Sequence[float]],
    u: float,
    v: float,
) -> Optional[Tuple[float, float]]:
    """Project image pixel (u, v) onto front-bar ground plane (dx, dy) cm within valid arena range."""
    pt = _project_h(h_mat, u, v)
    if pt is None:
        return None
    dx, dy = pt
    if not (5.0 <= dx <= 260.0 and abs(dy) <= 180.0):
        return None
    return dx, dy


def _seg_point_dist(ax: float, ay: float, bx: float, by: float, ox: float, oy: float) -> float:
    abx = bx - ax
    aby = by - ay
    ab2 = abx * abx + aby * aby
    if ab2 <= 1e-9:
        return math.hypot(ox - ax, oy - ay)
    t = ((ox - ax) * abx + (oy - ay) * aby) / ab2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    return math.hypot(ox - (ax + t * abx), oy - (ay + t * aby))


def _polyline_penetration(
    pts: Sequence[Tuple[float, float]],
    obstacles: Sequence[Tuple[float, float, float, str, bool]],
    max_hard_pen: Optional[float] = None,
) -> Tuple[float, float]:
    """Return total (hard_penetration_cm, soft_penetration_cm) across all obstacle circles."""
    hard_pen = 0.0
    soft_pen = 0.0
    n_seg = len(pts) - 1
    segs = []
    for i in range(n_seg):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        abx = bx - ax
        aby = by - ay
        ab2 = abx * abx + aby * aby
        segs.append(
            (
                ax,
                ay,
                abx,
                aby,
                ab2,
                ax if ax < bx else bx,
                bx if ax < bx else ax,
                ay if ay < by else by,
                by if ay < by else ay,
            )
        )
    sqrt = math.sqrt
    for ox, oy, r_cm, _kind, is_hard in obstacles:
        r2 = r_cm * r_cm
        min_d2 = r2
        for ax, ay, abx, aby, ab2, min_x, max_x, min_y, max_y in segs:
            if ox < min_x - r_cm or ox > max_x + r_cm or oy < min_y - r_cm or oy > max_y + r_cm:
                continue
            if ab2 <= 1e-9:
                dx = ox - ax
                dy = oy - ay
            else:
                t = ((ox - ax) * abx + (oy - ay) * aby) / ab2
                if t <= 0.0:
                    dx = ox - ax
                    dy = oy - ay
                elif t >= 1.0:
                    dx = ox - (ax + abx)
                    dy = oy - (ay + aby)
                else:
                    dx = ox - (ax + t * abx)
                    dy = oy - (ay + t * aby)
            d2 = dx * dx + dy * dy
            if d2 < min_d2:
                min_d2 = d2
        if min_d2 < r2:
            pen = r_cm - sqrt(min_d2)
            if is_hard:
                hard_pen += pen
                if max_hard_pen is not None and hard_pen > max_hard_pen:
                    return hard_pen, soft_pen
            else:
                soft_pen += pen
    return hard_pen, soft_pen


def _polyline_length(pts: Sequence[Tuple[float, float]]) -> float:
    total = 0.0
    for i in range(len(pts) - 1):
        total += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
    return total


def _pure_pursuit_lookahead(
    pts: Sequence[Tuple[float, float]],
    lookahead_cm: float,
) -> Tuple[float, float]:
    """Find first outward crossing of the lookahead circle centered at (0, 0) along polyline."""
    r2 = lookahead_cm * lookahead_cm
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        da2 = ax * ax + ay * ay
        db2 = bx * bx + by * by
        if da2 <= r2 < db2:
            dx = bx - ax
            dy = by - ay
            a = dx * dx + dy * dy
            if a <= 1e-9:
                continue
            b_half = ax * dx + ay * dy
            c = da2 - r2
            disc = max(0.0, b_half * b_half - a * c)
            t = (-b_half + math.sqrt(disc)) / a
            t = max(0.0, min(1.0, t))
            return ax + t * dx, ay + t * dy
    return pts[-1]


def _safe_pure_pursuit_lookahead(
    pts: Sequence[Tuple[float, float]],
    obstacles: Sequence[Tuple[float, float, float, str, bool]],
    lookahead_cm: float,
    is_detour: bool,
) -> Tuple[float, float]:
    """Compute lookahead point; tighten lookahead only when chord would clip a hard obstacle."""
    _ = is_detour
    l_eff = lookahead_cm
    lx, ly = _pure_pursuit_lookahead(pts, l_eff)
    hard_obs = [o for o in obstacles if o[4]]
    if not hard_obs:
        return lx, ly
    hp, _ = _polyline_penetration([(0.0, 0.0), (lx, ly)], hard_obs)
    if hp <= 1e-6:
        return lx, ly
    for l_try in (24.0, 20.0, 16.0, 12.0):
        if l_try >= l_eff:
            continue
        tx, ty = _pure_pursuit_lookahead(pts, l_try)
        thp, _ = _polyline_penetration([(0.0, 0.0), (tx, ty)], hard_obs)
        if thp < hp:
            lx, ly, hp = tx, ty, thp
            if hp <= 1e-6:
                break
    return lx, ly


def _sample_polyline_px(
    pts: Sequence[Tuple[float, float]],
    h_cm_to_px: Sequence[Sequence[float]],
    *,
    step_cm: float = 4.0,
    min_dx_cm: float = 22.0,
) -> List[List[float]]:
    """Subdivide a ground polyline and project visible forward segments back to camera pixels."""
    out: List[List[float]] = []

    def _emit(gx: float, gy: float) -> None:
        if gx < min_dx_cm:
            return
        px = _project_h(h_cm_to_px, gx, gy)
        if px is None:
            return
        pt = [round(px[0], 1), round(px[1], 1)]
        if not out or out[-1] != pt:
            out.append(pt)

    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        if ax < min_dx_cm and bx < min_dx_cm:
            continue
        if ax < min_dx_cm <= bx:
            t_cut = (min_dx_cm - ax) / max(1e-9, bx - ax)
            ax = min_dx_cm
            ay = ay + t_cut * (by - ay)
        elif bx < min_dx_cm <= ax:
            t_cut = (min_dx_cm - ax) / min(-1e-9, bx - ax)
            bx = min_dx_cm
            by = ay + t_cut * (by - ay)
        seg_len = math.hypot(bx - ax, by - ay)
        steps = max(1, int(math.ceil(seg_len / max(1.0, step_cm))))
        for k in range(steps + 1):
            frac = k / float(steps)
            _emit(ax + frac * (bx - ax), ay + frac * (by - ay))
    return out


def _project_circle_ring_px(
    ox: float,
    oy: float,
    r_cm: float,
    h_cm_to_px: Sequence[Sequence[float]],
    *,
    num_pts: int = 24,
    min_dx_cm: float = 10.0,
) -> List[List[float]]:
    """Project a ground-plane obstacle circle onto camera pixels for visualization."""
    ring: List[List[float]] = []
    step = (2.0 * math.pi) / float(num_pts)
    for k in range(num_pts):
        ang = k * step
        gx = ox + r_cm * math.cos(ang)
        gy = oy + r_cm * math.sin(ang)
        if gx < min_dx_cm:
            continue
        px = _project_h(h_cm_to_px, gx, gy)
        if px is not None:
            ring.append([round(px[0], 1), round(px[1], 1)])
    return ring


_GROUND_PLANNER_STATES = frozenset(
    {
        MISSION_PRE_MATCH,
        MISSION_BENCH_STRAIGHT,
        MISSION_FIND_HOME,
        MISSION_APPROACH_HOME,
    }
)
_TARGET_LOCK_STATES = frozenset({MISSION_SEARCH_TARGET, MISSION_APPROACH_TARGET})
_TARGET_HAZARD_CLEARANCE_CM = 20.0
_TARGET_HAZARD_MIN_SCORE = 0.45
_TARGET_LOCK_RADIUS_PX = 60.0
_TARGET_LOCK_BONUS_PX = 50.0
_TARGET_CLOSE_LOCK_MIN_Y2 = 140
_TARGET_CLOSE_LOCK_Y2_MARGIN = 25
_HOME_HALF_AIM_INWARD_FRAC = 0.62
_GROUND_CORRIDOR_CAND_MARGIN_CM = 35.0
_GROUND_STANDOFF_MAX_STEER_NEAR_RAD = 0.26
_GROUND_STANDOFF_MAX_STEER_FAR_RAD = 0.28
_RESIDUAL_MAX_DX_CM = 85.0
_RESIDUAL_MAX_ABS_DY_CM = 45.0

# Calibrated real-car 20 mm left-hook entry axis from bench snapshots (snap_20261221_002608..002945):
# - FAR 1310 us (snap_002708: cx=97.5, y2=224) -> dx=26.68 cm, dy=+6.07 cm left of centerline.
# - Dynamic pitch 1300 -> 1000 us blends seamlessly from H_front(41 cm, +6 cm)=115 px down to
#   snap_002633 (pitch=1000 us, cx=83.0, y2=115) clearing the white left hook tip (x=0..44).
_HOOK_ENTRY_DY_CM = 6.0
_HOOK_FAR_TRANSITION_AIM_X = 115.0
_HOOK_NEAR_AIM_X = 83.0
_HOOK_PITCH_FAR_US = 1300.0
_HOOK_PITCH_NEAR_US = 1000.0

# Physical safe-zone geometry (660 x 360 mm outer purple ramp, 20 x 300 mm center black divider)
_SAFE_ZONE_OUTER_W_CM = 66.0
_SAFE_ZONE_OUTER_D_CM = 36.0
_SAFE_ZONE_DIVIDER_HALF_W_CM = 1.0
_SAFE_ZONE_DIVIDER_HALF_D_CM = 15.0
_SAFE_ZONE_SOLVE_MAX_THETA_RAD = math.radians(82.0)
_SAFE_ZONE_SIDE_CLIP_PX = 9.0
_SAFE_ZONE_VERT_CLIP_PX = 4.0
_SAFE_ZONE_SINGLE_CLIP_MIN_W_PX = 55.0
_SAFE_ZONE_CAM_BOTTOM_DX_CM = 26.6


def _clip_poly_dx_min(
    pts: Sequence[Tuple[float, float]],
    dmin: float = 5.0,
) -> List[Tuple[float, float]]:
    """Sutherland-Hodgman clip a ground-plane polygon to ``dx >= dmin`` ahead of the camera."""
    if not pts:
        return []
    out: List[Tuple[float, float]] = []
    px, py = pts[-1]
    pin = px >= dmin
    for cx, cy in pts:
        cin = cx >= dmin
        if cin != pin:
            t = (dmin - px) / (cx - px)
            out.append((dmin, py + t * (cy - py)))
        if cin:
            out.append((cx, cy))
        px, py, pin = cx, cy, cin
    return out


def _clip_poly_rect(
    pts: Sequence[Tuple[float, float]],
    fw: float,
    fh: float,
) -> List[Tuple[float, float]]:
    """Sutherland-Hodgman clip a 2D pixel polygon against ``[0, fw] x [0, fh]``."""
    cur_pts: List[Tuple[float, float]] = list(pts)
    for edge in range(4):
        if not cur_pts:
            return cur_pts
        out: List[Tuple[float, float]] = []
        px, py = cur_pts[-1]
        if edge == 0:
            pin = px >= 0.0
        elif edge == 1:
            pin = px <= fw
        elif edge == 2:
            pin = py >= 0.0
        else:
            pin = py <= fh
        for cx, cy in cur_pts:
            if edge == 0:
                cin = cx >= 0.0
            elif edge == 1:
                cin = cx <= fw
            elif edge == 2:
                cin = cy >= 0.0
            else:
                cin = cy <= fh
            if cin != pin:
                if edge == 0:
                    t = (0.0 - px) / (cx - px)
                    out.append((0.0, py + t * (cy - py)))
                elif edge == 1:
                    t = (fw - px) / (cx - px)
                    out.append((fw, py + t * (cy - py)))
                elif edge == 2:
                    t = (0.0 - py) / (cy - py)
                    out.append((px + t * (cx - px), 0.0))
                else:
                    t = (fh - py) / (cy - py)
                    out.append((px + t * (cx - px), fh))
            if cin:
                out.append((cx, cy))
            px, py, pin = cx, cy, cin
        cur_pts = out
    return cur_pts


def _clip_segment_dx_min(
    a: Tuple[float, float],
    b: Tuple[float, float],
    dmin: float = 5.0,
) -> Optional[Tuple[Tuple[float, float], Tuple[float, float]]]:
    ax, ay = a
    bx, by = b
    if ax < dmin and bx < dmin:
        return None
    if ax < dmin <= bx:
        t = (dmin - ax) / max(1e-9, bx - ax)
        ax, ay = dmin, ay + t * (by - ay)
    elif bx < dmin <= ax:
        t = (dmin - ax) / min(-1e-9, bx - ax)
        bx, by = dmin, ay + t * (by - ay)
    return (ax, ay), (bx, by)


def _clip_segment_rect(
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    fw: float,
    fh: float,
) -> Optional[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """Liang-Barsky clip of a 2D pixel segment against ``[0, fw] x [0, fh]``."""
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    t0 = 0.0
    t1 = 1.0
    for p, q in (
        (-dx, p0[0]),
        (dx, fw - p0[0]),
        (-dy, p0[1]),
        (dy, fh - p0[1]),
    ):
        if abs(p) < 1e-12:
            if q < 0.0:
                return None
        else:
            r = q / p
            if p < 0.0:
                if r > t1:
                    return None
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    return None
                if r < t1:
                    t1 = r
    return (
        (p0[0] + t0 * dx, p0[1] + t0 * dy),
        (p0[0] + t1 * dx, p0[1] + t1 * dy),
    )


def _box_iou_xyxy(
    a: Tuple[float, float, float, float],
    b: Tuple[float, float, float, float],
) -> float:
    ix1 = max(a[0], b[0])
    iy1 = max(a[1], b[1])
    ix2 = min(a[2], b[2])
    iy2 = min(a[3], b[3])
    if ix2 <= ix1 or iy2 <= iy1:
        return 0.0
    inter = (ix2 - ix1) * (iy2 - iy1)
    area_a = max(1e-6, (a[2] - a[0]) * (a[3] - a[1]))
    area_b = max(1e-6, (b[2] - b[0]) * (b[3] - b[1]))
    return inter / max(1e-6, area_a + area_b - inter)


def _project_zone_overlay_px(
    corners_cm: Sequence[Tuple[float, float]],
    divider_cm: Tuple[Tuple[float, float], Tuple[float, float]],
    h_cm_to_px: Sequence[Sequence[float]],
    fw: float,
    fh: float,
) -> Tuple[List[List[float]], List[List[float]], List[List[float]]]:
    """Project solved 66x36 cm safe-zone quad, front ramp edge, and center divider to viewport pixels."""
    quad_px: List[List[float]] = []
    poly_cm = _clip_poly_dx_min(corners_cm, 5.0)
    if len(poly_cm) >= 3:
        raw_px: List[Tuple[float, float]] = []
        ok = True
        for gx, gy in poly_cm:
            p = _project_h(h_cm_to_px, gx, gy)
            if p is None:
                ok = False
                break
            raw_px.append(p)
        if ok:
            clipped = _clip_poly_rect(raw_px, fw, fh)
            if len(clipped) >= 3:
                quad_px = [[round(u, 1), round(v, 1)] for u, v in clipped]

    front_px: List[List[float]] = []
    if len(corners_cm) >= 2:
        fseg_cm = _clip_segment_dx_min(corners_cm[0], corners_cm[1], 5.0)
        if fseg_cm is not None:
            p0 = _project_h(h_cm_to_px, fseg_cm[0][0], fseg_cm[0][1])
            p1 = _project_h(h_cm_to_px, fseg_cm[1][0], fseg_cm[1][1])
            if p0 is not None and p1 is not None:
                fseg_px = _clip_segment_rect(p0, p1, fw, fh)
                if fseg_px is not None:
                    front_px = [
                        [round(fseg_px[0][0], 1), round(fseg_px[0][1], 1)],
                        [round(fseg_px[1][0], 1), round(fseg_px[1][1], 1)],
                    ]

    div_px: List[List[float]] = []
    dseg_cm = _clip_segment_dx_min(divider_cm[0], divider_cm[1], 5.0)
    if dseg_cm is not None:
        d0 = _project_h(h_cm_to_px, dseg_cm[0][0], dseg_cm[0][1])
        d1 = _project_h(h_cm_to_px, dseg_cm[1][0], dseg_cm[1][1])
        if d0 is not None and d1 is not None:
            dseg_px = _clip_segment_rect(d0, d1, fw, fh)
            if dseg_px is not None:
                div_px = [
                    [round(dseg_px[0][0], 1), round(dseg_px[0][1], 1)],
                    [round(dseg_px[1][0], 1), round(dseg_px[1][1], 1)],
                ]
    return quad_px, front_px, div_px


def _solve_safe_zone_pose_2dof(
    home: Blob,
    theta_in: float,
    h_px_to_cm: Sequence[Sequence[float]],
    h_cm_to_px: Sequence[Sequence[float]],
    fw: float,
    fh: float,
    *,
    blackbar: Optional[Blob] = None,
    warm_center_cm: Optional[Tuple[float, float]] = None,
) -> Optional[
    Tuple[
        float,
        float,
        Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float], Tuple[float, float]],
        Tuple[Tuple[float, float], Tuple[float, float]],
        float,
        float,
        bool,
    ]
]:
    """Invert the physical 66x36 cm safe-zone center ``(cx, cy)`` from IMU normal + YOLO bbox.

    Uses pure-Python 2-DOF damped Gauss-Newton (Levenberg-Marquardt) matching the viewport-clipped
    bounding box of the known 66x36 cm safe-zone outer ramp (and optional 2x30 cm center blackbar)
    projected through calibrated homography ``h_cm_to_px``. Returns
    ``(cx_cm, cy_cm, (FL, FR, BR, BL), (DF, DB), rms_px, iou, used_blackbar)`` or ``None`` when
    the view is ill-conditioned or inconsistent with physical safe-zone geometry.
    """
    if abs(theta_in) > _SAFE_ZONE_SOLVE_MAX_THETA_RAD:
        return None
    x1 = float(home.x)
    y1 = float(home.y)
    x2 = float(home.x2)
    y2 = float(home.y2)
    lclip = x1 <= _SAFE_ZONE_SIDE_CLIP_PX
    rclip = x2 >= fw - _SAFE_ZONE_SIDE_CLIP_PX
    tclip = y1 <= _SAFE_ZONE_VERT_CLIP_PX
    bclip = y2 >= fh - _SAFE_ZONE_VERT_CLIP_PX

    bb_ok = bool(
        blackbar is not None
        and blackbar.w > 0
        and blackbar.h > 0
        and (float(blackbar.x) > 6.0 or float(blackbar.x2) < fw - 6.0)
    )
    if lclip and rclip and not bb_ok:
        return None

    nx = math.cos(theta_in)
    ny = math.sin(theta_in)
    tx = ny
    ty = -nx
    hw = 0.5 * _SAFE_ZONE_OUTER_W_CM
    hd = 0.5 * _SAFE_ZONE_OUTER_D_CM
    offs = (
        (-hd * nx - hw * tx, -hd * ny - hw * ty),  # FL (front-left)
        (-hd * nx + hw * tx, -hd * ny + hw * ty),  # FR (front-right)
        (hd * nx + hw * tx, hd * ny + hw * ty),    # BR (back-right)
        (hd * nx - hw * tx, hd * ny - hw * ty),    # BL (back-left)
    )
    bb_hw = _SAFE_ZONE_DIVIDER_HALF_W_CM
    bb_hd = _SAFE_ZONE_DIVIDER_HALF_D_CM
    bb_offs = (
        (-bb_hd * nx - bb_hw * tx, -bb_hd * ny - bb_hw * ty),
        (-bb_hd * nx + bb_hw * tx, -bb_hd * ny + bb_hw * ty),
        (bb_hd * nx + bb_hw * tx, bb_hd * ny + bb_hw * ty),
        (bb_hd * nx - bb_hw * tx, bb_hd * ny - bb_hw * ty),
    )

    def _run(use_bb: bool):
        if lclip and rclip and not use_bb:
            return None
        if (lclip or rclip) and not use_bb and float(home.w) < _SAFE_ZONE_SINGLE_CLIP_MIN_W_PX:
            return None
        w_bot = 0.85 if (not lclip and not rclip) else 0.30
        w_top = 1.1 if use_bb else 1.5
        if use_bb and blackbar is not None:
            bb_x1 = float(blackbar.x)
            bb_y1 = float(blackbar.y)
            bb_x2 = float(blackbar.x2)
            bb_y2 = float(blackbar.y2)
            bb_lc = bb_x1 <= 6.0
            bb_rc = bb_x2 >= fw - 6.0
            bb_tc = bb_y1 <= _SAFE_ZONE_VERT_CLIP_PX
            bb_bc = bb_y2 >= fh - _SAFE_ZONE_VERT_CLIP_PX
        else:
            bb_x1 = bb_y1 = bb_x2 = bb_y2 = 0.0
            bb_lc = bb_rc = bb_tc = bb_bc = True

        def eval_r(cx: float, cy: float):
            poly_cm = _clip_poly_dx_min([(cx + dx, cy + dy) for dx, dy in offs], 5.0)
            if len(poly_cm) < 3:
                return None
            px_pts: List[Tuple[float, float]] = []
            for gx, gy in poly_cm:
                p = _project_h(h_cm_to_px, gx, gy)
                if p is None:
                    return None
                px_pts.append(p)
            clipped = _clip_poly_rect(px_pts, fw, fh)
            if len(clipped) < 3:
                return None
            ux1 = ux2 = px_pts[0][0]
            uy1 = uy2 = px_pts[0][1]
            for u, v in px_pts[1:]:
                if u < ux1:
                    ux1 = u
                elif u > ux2:
                    ux2 = u
                if v < uy1:
                    uy1 = v
                elif v > uy2:
                    uy2 = v
            px1 = px2 = clipped[0][0]
            py1 = py2 = clipped[0][1]
            for u, v in clipped[1:]:
                if u < px1:
                    px1 = u
                elif u > px2:
                    px2 = u
                if v < py1:
                    py1 = v
                elif v > py2:
                    py2 = v
            # For unclipped horizontal edges, compare against unclipped extrema so the solver
            # cannot cheat by sliding the zone off-screen where viewport clipping saturates to 0/fw.
            r: List[float] = []
            if not lclip:
                r.append(min(px1, ux1) - x1)
            if not rclip:
                r.append(max(px2, ux2) - x2)
            if not tclip:
                r.append((min(py1, uy1) - y1) * w_top)
            if not bclip:
                b_edge = max(py2, uy2) if (not lclip and not rclip) else py2
                r.append((b_edge - y2) * w_bot)
            bb_err = 0.0
            if use_bb:
                bpoly = _clip_poly_dx_min([(cx + dx, cy + dy) for dx, dy in bb_offs], 5.0)
                if len(bpoly) < 3:
                    return None
                bpx: List[Tuple[float, float]] = []
                for gx, gy in bpoly:
                    p = _project_h(h_cm_to_px, gx, gy)
                    if p is None:
                        return None
                    bpx.append(p)
                bc = _clip_poly_rect(bpx, fw, fh)
                if len(bc) < 3:
                    return None
                bu1 = bu2 = bc[0][0]
                bv1 = bv2 = bc[0][1]
                for u, v in bc[1:]:
                    if u < bu1:
                        bu1 = u
                    elif u > bu2:
                        bu2 = u
                    if v < bv1:
                        bv1 = v
                    elif v > bv2:
                        bv2 = v
                br: List[float] = []
                if not bb_lc:
                    br.append((bu1 - bb_x1) * 1.4)
                if not bb_rc:
                    br.append((bu2 - bb_x2) * 1.4)
                if not bb_tc:
                    br.append((bv1 - bb_y1) * 1.4)
                if not bb_bc:
                    br.append((bv2 - bb_y2) * 1.4)
                if br:
                    bb_err = math.sqrt(sum((v / 1.4) ** 2 for v in br) / float(len(br)))
                    r.extend(br)
            return r, (px1, py1, px2, py2), bb_err

        if use_bb and blackbar is not None:
            init_pt = _project_h(h_px_to_cm, 0.5 * (bb_x1 + bb_x2), 0.5 * (bb_y1 + bb_y2))
        else:
            init_pt = _project_h(h_px_to_cm, 0.5 * (x1 + x2), 0.5 * (y1 + y2))
        if init_pt is None or not (10.0 <= init_pt[0] <= 240.0):
            init_pt = (70.0, 0.0)
        cx, cy = init_pt
        best = eval_r(cx, cy)
        if warm_center_cm is not None and 10.0 <= warm_center_cm[0] <= 240.0:
            warm_eval = eval_r(warm_center_cm[0], warm_center_cm[1])
            if warm_eval is not None and (
                best is None
                or sum(v * v for v in warm_eval[0]) < sum(v * v for v in best[0])
            ):
                cx, cy = warm_center_cm
                best = warm_eval
        if best is None or len(best[0]) < 2:
            return None

        lam = 0.01
        for _ in range(10):
            r0 = best[0]
            cost0 = sum(v * v for v in r0)
            eps = 0.05
            resx = eval_r(cx + eps, cy)
            resy = eval_r(cx, cy + eps)
            if resx is None or resy is None or len(resx[0]) != len(r0) or len(resy[0]) != len(r0):
                break
            a00 = a01 = a11 = b0 = b1 = 0.0
            inv_e = 1.0 / eps
            for v0, vx, vy in zip(r0, resx[0], resy[0]):
                jx = (vx - v0) * inv_e
                jy = (vy - v0) * inv_e
                a00 += jx * jx
                a01 += jx * jy
                a11 += jy * jy
                b0 -= jx * v0
                b1 -= jy * v0
            a00 += lam
            a11 += lam
            det = a00 * a11 - a01 * a01
            if abs(det) < 1e-10:
                break
            dx = (a11 * b0 - a01 * b1) / det
            dy = (-a01 * b0 + a00 * b1) / det
            sn = math.hypot(dx, dy)
            if sn > 25.0:
                scale_step = 25.0 / sn
                dx *= scale_step
                dy *= scale_step
            res1 = eval_r(cx + dx, cy + dy)
            if res1 is not None and len(res1[0]) == len(r0) and sum(v * v for v in res1[0]) < cost0:
                cx += dx
                cy += dy
                best = res1
                lam = max(1e-4, lam * 0.5)
                if sn < 0.05:
                    break
            else:
                lam = min(1e3, lam * 4.0)

        r_fin, fbox, bb_err = best
        if not (12.0 <= cx <= 260.0 and abs(cy) <= 170.0):
            return None
        iou = _box_iou_xyxy((x1, y1, x2, y2), fbox)
        rms = math.sqrt(sum(v * v for v in r_fin) / float(len(r_fin)))
        if use_bb:
            if iou < 0.30 or rms > 28.0 or bb_err > 16.0:
                return None
        else:
            if iou < 0.35 or rms > 16.0:
                return None

        corners = (
            (cx + offs[0][0], cy + offs[0][1]),
            (cx + offs[1][0], cy + offs[1][1]),
            (cx + offs[2][0], cy + offs[2][1]),
            (cx + offs[3][0], cy + offs[3][1]),
        )
        divider = (
            (cx - bb_hd * nx, cy - bb_hd * ny),
            (cx + bb_hd * nx, cy + bb_hd * ny),
        )
        return (cx, cy, corners, divider, rms, iou, use_bb)

    if bb_ok:
        res_bb = _run(True)
        if res_bb is not None:
            return res_bb
    return _run(False)


def resolve_zone_divider_x(
    x1: float,
    x2: float,
    divider_x: Optional[float],
    frame_width: int,
) -> Tuple[float, str]:
    """Resolve safe-zone divider x: YOLO blackbar first, then single-side edge clip, else box center."""
    if divider_x is not None:
        return float(divider_x), "yolo"
    fw = max(1, int(frame_width))
    edge_px = 4.0
    opp_clear_px = max(24.0, 0.075 * float(fw))
    if x1 <= edge_px and x2 <= float(fw) - opp_clear_px:
        return max(0.0, float(x1)), "left_clip"
    if x2 >= float(fw) - edge_px and x1 >= opp_clear_px:
        return min(float(fw), float(x2)), "right_clip"
    return 0.5 * (float(x1) + float(x2)), "center"


class RescueVisionProcessor:
    """Converts YOLO frame blobs + MC02 context into compact VisionState frames."""

    def __init__(self, config: RescueVisionConfig) -> None:
        config.validate()
        self.cfg = config
        self._frame_seq = 0
        self._prev_config_locked: bool = False
        self._launch_yaw_rad: Optional[float] = None
        self._home_entry_yaw_rad: Optional[float] = None
        self._prev_detour_side: Optional[str] = None
        self._prev_plan_steer_rad: Optional[float] = None
        self._direct_clear_streak: int = 0
        self._obs_memory: List[Tuple[float, float, float, str, bool, float, int]] = []
        self._prev_ground_now_ms: Optional[int] = None
        self._prev_ground_yaw_rad: Optional[float] = None
        self._prev_zone_center_cm: Optional[Tuple[float, float]] = None
        self._last_target_hint: Optional[Tuple[str, float, float]] = None
        self._last_selected_crowded: bool = False
        self._hook_target_latched: bool = False
        self.last_target_hook_needed: bool = False
        self._last_plan_overlay_ctx: Optional[
            Tuple[
                List[Tuple[float, float]],
                List[Tuple[float, float, float, str, bool]],
                Tuple[float, float],
                Tuple[float, float],
                Tuple[float, float],
                Sequence[Sequence[float]],
                Optional[
                    Tuple[
                        Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float], Tuple[float, float]],
                        Tuple[Tuple[float, float], Tuple[float, float]],
                    ]
                ],
            ]
        ] = None
        self.last_ground_plan: Optional[Dict[str, Any]] = None

    def _reset_ground_planner_state(self) -> None:
        self._prev_detour_side = None
        self._prev_plan_steer_rad = None
        self._direct_clear_streak = 0
        self._obs_memory.clear()
        self._prev_ground_now_ms = None
        self._prev_ground_yaw_rad = None
        self._prev_zone_center_cm = None

    def materialize_ground_plan_overlay(self) -> Optional[Dict[str, Any]]:
        """Lazily populate GUI-only pixel rings/polylines/zone-quad on ``last_ground_plan`` when polled."""
        plan = self.last_ground_plan
        ctx = self._last_plan_overlay_ctx
        if plan is None or ctx is None:
            return plan
        best_pts, obstacles, (hx, hy), (sx, sy), (lx, ly), h_cm_to_px, zone_geom = ctx
        home_px_pt = _project_h(h_cm_to_px, hx, hy)
        standoff_px_pt = _project_h(h_cm_to_px, sx, sy) if sx >= 10.0 else None
        lookahead_px_pt = _project_h(h_cm_to_px, lx, ly) if lx >= 10.0 else None
        plan["home_px"] = [round(home_px_pt[0], 1), round(home_px_pt[1], 1)] if home_px_pt is not None else None
        plan["standoff_px"] = (
            [round(standoff_px_pt[0], 1), round(standoff_px_pt[1], 1)] if standoff_px_pt is not None else None
        )
        plan["lookahead_px"] = (
            [round(lookahead_px_pt[0], 1), round(lookahead_px_pt[1], 1)] if lookahead_px_pt is not None else None
        )
        plan["path_px"] = _sample_polyline_px(best_pts, h_cm_to_px)
        if zone_geom is not None:
            q_px, f_px, d_px = _project_zone_overlay_px(
                zone_geom[0],
                zone_geom[1],
                h_cm_to_px,
                float(self.cfg.frame_width),
                float(self.cfg.frame_height),
            )
            plan["zone_quad_px"] = q_px
            plan["zone_front_edge_px"] = f_px
            plan["zone_divider_px"] = d_px
        obs_meta = plan.get("obstacles") or []
        for idx, (ox, oy, r_cm, _kind, _is_hard) in enumerate(obstacles):
            if idx >= len(obs_meta):
                break
            c_px = _project_h(h_cm_to_px, ox, oy) if ox >= 10.0 else None
            obs_meta[idx]["px"] = [round(c_px[0], 1), round(c_px[1], 1)] if c_px is not None else None
            obs_meta[idx]["edge_px"] = _project_circle_ring_px(ox, oy, r_cm, h_cm_to_px)
        self._last_plan_overlay_ctx = None
        return plan

    def bearing_mrad(self, cx: float) -> int:
        # Positive error means target is to the LEFT of image center (matches +omega CCW).
        half_w = 0.5 * self.cfg.frame_width
        norm = (half_w - cx) / max(1.0, half_w)
        hfov_rad = math.radians(self.cfg.camera_hfov_deg)
        return int(round(norm * 0.5 * hfov_rad * 1000.0))

    def _hook_aim_x(self, blob: Blob, pitch_target_us: int) -> float:
        """Compute horizontal aim pixel ``cx`` aligning ``blob`` with the 20 mm left-hook entry path."""
        if 0 < pitch_target_us < int(_HOOK_PITCH_FAR_US):
            span = max(1.0, _HOOK_PITCH_FAR_US - _HOOK_PITCH_NEAR_US)
            t = max(0.0, min(1.0, (_HOOK_PITCH_FAR_US - float(pitch_target_us)) / span))
            return _HOOK_FAR_TRANSITION_AIM_X + t * (_HOOK_NEAR_AIM_X - _HOOK_FAR_TRANSITION_AIM_X)
        pt_cm = _project_px_to_cm(self.cfg.ground_h_front_px_to_cm, blob.cx, float(blob.y2))
        if pt_cm is not None and 12.0 <= pt_cm[0] <= 200.0:
            aim_px = _project_h(self.cfg.ground_h_front_cm_to_px, pt_cm[0], _HOOK_ENTRY_DY_CM)
            if aim_px is not None:
                return max(60.0, min(155.0, float(aim_px[0])))
        return _HOOK_FAR_TRANSITION_AIM_X

    def _is_valid_target_block(self, blob: Blob) -> bool:
        if blob.label not in ("green", "black", "orange"):
            return False
        if blob.pixels < self.cfg.yolo_min_box_pixels or blob.pixels > self.cfg.yolo_max_box_pixels:
            return False
        aspect = max(blob.w, blob.h) / max(1, min(blob.w, blob.h))
        return aspect <= 4.0

    def _min_zone_pixels(self) -> int:
        return max(self.cfg.yolo_min_box_pixels, 200)

    def _valid_safe_zones(self, zones: Sequence[Blob]) -> List[Blob]:
        min_px = self._min_zone_pixels()
        return [z for z in zones if z.label in ("red_zone", "blue_zone") and z.pixels >= min_px]

    def _estimate_zone_floor_wb(
        self,
        aligned_img,
        zone: Blob,
        all_block_excl: Sequence[Tuple[int, int, int, int]],
        fw: int,
        fh: int,
    ) -> Tuple[float, float]:
        """Estimate same-frame white-floor (R/G, B/G) gains from the arena strip adjacent to ``zone``."""
        scale = fh / 224.0
        gap = max(2, int(round(2.0 * scale)))
        band = max(14, int(round(14.0 * scale)))
        fy1 = min(fh - 1, int(zone.y2) + gap)
        fy2 = min(fh, int(zone.y2) + band)
        if fy2 - fy1 < 3:
            fy1 = max(0, int(zone.y) - band)
            fy2 = max(0, int(zone.y) - gap)
        fx1 = max(0, min(fw, int(zone.x)))
        fx2 = max(0, min(fw, int(zone.x2)))
        sw = fx2 - fx1
        sh = fy2 - fy1
        if sw < 5 or sh < 2:
            return 1.0, 1.0
        raw = _read_rgb888_crop(aligned_img, fx1, fy1, sw, sh)
        if raw is None:
            return 1.0, 1.0

        local_excl = [r for r in all_block_excl if r[0] < fx2 and r[2] > fx1 and r[1] < fy2 and r[3] > fy1]
        x_step = max(1, sw // 48)
        y_step = max(1, sh // 6)
        rs: List[int] = []
        gs: List[int] = []
        bs: List[int] = []
        for dy in range(0, sh, y_step):
            py = fy1 + dy
            row_off = dy * sw
            for dx in range(0, sw, x_step):
                if local_excl and _point_in_any_rect(fx1 + dx, py, local_excl):
                    continue
                off = (row_off + dx) * 3
                rs.append(raw[off])
                gs.append(raw[off + 1])
                bs.append(raw[off + 2])
        if len(rs) < 16:
            return 1.0, 1.0
        rs.sort()
        gs.sort()
        bs.sort()
        mid = len(rs) // 2
        med_g = gs[mid]
        if med_g < 15:
            return 1.0, 1.0
        rg = max(0.70, min(1.45, rs[mid] / float(med_g)))
        bg = max(0.70, min(1.45, bs[mid] / float(med_g)))
        return rg, bg

    @staticmethod
    def _inside_zone_2d_inset(block: Blob, zone: Blob, bot_frac: float = 0.35, side_frac: float = 0.08) -> bool:
        rel_bot = (zone.y2 - block.y2) / max(1.0, float(zone.h))
        rel_side = min(block.cx - zone.x, zone.x2 - block.cx) / max(1.0, float(zone.w))
        return rel_bot >= bot_frac and rel_side >= side_frac

    def _is_block_inside_safe_zone(
        self,
        block: Blob,
        zone_blobs: Sequence[Blob],
        ramps: Sequence[Blob] = (),
        all_blocks: Sequence[Blob] = (),
        aligned_img=None,
        floor_wb_cache: Optional[Dict[int, Tuple[float, float]]] = None,
        inside_cache: Optional[Dict[int, bool]] = None,
    ) -> bool:
        """Check whether a block rests inside a red/blue safe zone rather than on the outer white floor.

        When RGB888 frame pixels are available and ``zone_inside_sat_th > 0``, samples a narrow
        column directly below ``block.y2`` to ``zone.y2`` (masking out other detected blocks),
        normalizes each pixel against the same-frame white floor adjacent to the safe zone, and
        checks whether enough colored mat/purple-ramp pixels lie below the block's base. Falls back
        to pure-YOLO 2D inset (``bot >= 35%`` and ``side >= 8%``) when ``zone_inside_sat_th == 0``
        or no RGB888 image crop is available.
        """
        blk_key = id(block)
        if inside_cache is not None and blk_key in inside_cache:
            return inside_cache[blk_key]

        def _finish(result: bool) -> bool:
            if inside_cache is not None:
                inside_cache[blk_key] = result
            return result

        if any(r.x <= block.cx <= r.x2 and r.y <= block.y2 <= r.y2 for r in ramps):
            return _finish(True)

        hit_zones = [z for z in zone_blobs if z.x <= block.cx <= z.x2 and z.y <= block.y2 <= z.y2]
        if not hit_zones:
            return _finish(False)

        sat_th = float(self.cfg.zone_inside_sat_th)
        if sat_th <= 0.0 or aligned_img is None or not callable(getattr(aligned_img, "crop", None)):
            return _finish(any(self._inside_zone_2d_inset(block, z) for z in hit_zones))

        fw = int(self.cfg.frame_width)
        fh = int(self.cfg.frame_height)
        scale = fh / 224.0
        step = max(1, int(round(scale)))
        pad = max(2, int(round(2.0 * scale)))

        all_excl: List[Tuple[int, int, int, int]] = []
        other_excl: List[Tuple[int, int, int, int]] = []
        for ob in all_blocks:
            rect = (
                max(0, int(ob.x) - pad),
                max(0, int(ob.y) - pad),
                min(fw, int(ob.x2) + pad),
                min(fh, int(ob.y2) + pad),
            )
            all_excl.append(rect)
            if ob is not block:
                other_excl.append(rect)

        wb_cache = floor_wb_cache if floor_wb_cache is not None else {}

        for z in hit_zones:
            half_w = max(2, int(round(0.35 * block.w)))
            cx1 = max(0, max(int(z.x), int(round(block.cx)) - half_w))
            cx2 = min(fw, min(int(z.x2), int(round(block.cx)) + half_w))
            cy1 = max(0, min(fh, int(block.y2) + max(1, int(round(scale)))))
            cy2 = min(fh, int(z.y2) + max(2, int(round(2.0 * scale))))
            cw = cx2 - cx1
            ch = cy2 - cy1
            if cw <= 0 or ch <= 0:
                continue

            raw = _read_rgb888_crop(aligned_img, cx1, cy1, cw, ch)
            if raw is None:
                if self._inside_zone_2d_inset(block, z):
                    return _finish(True)
                continue

            z_key = id(z)
            wb = wb_cache.get(z_key)
            if wb is None:
                wb = self._estimate_zone_floor_wb(aligned_img, z, all_excl, fw, fh)
                wb_cache[z_key] = wb
            inv_rg = 1.0 / wb[0]
            inv_bg = 1.0 / wb[1]

            local_excl = [r for r in other_excl if r[0] < cx2 and r[2] > cx1 and r[1] < cy2 and r[3] > cy1]
            # Adaptive subsampling keeps SG2002 pure-Python scan <= ~150 pixels even on close-up zones
            # while keeping y_step <= 3*step so thin purple ramp rims are never skipped.
            x_step = max(step, cw // 8)
            y_step = max(step, min(3 * step, ch // 18))
            sw_eff = (cw + x_step - 1) // x_step
            min_valid = max(4, sw_eff)
            min_hits = max(4, int(round(max(1.0, 1.5 * scale / float(y_step)) * sw_eff)))

            n_valid = 0
            hits = 0
            for dy in range(0, ch, y_step):
                py = cy1 + dy
                row_off = dy * cw
                for dx in range(0, cw, x_step):
                    if local_excl and _point_in_any_rect(cx1 + dx, py, local_excl):
                        continue
                    n_valid += 1
                    off = (row_off + dx) * 3
                    rn = raw[off] * inv_rg
                    gn = float(raw[off + 1])
                    bn = raw[off + 2] * inv_bg
                    pmax = rn if rn >= gn else gn
                    if bn > pmax:
                        pmax = bn
                    if pmax < 18.0:
                        continue
                    pmin = rn if rn <= gn else gn
                    if bn < pmin:
                        pmin = bn
                    denom = pmax if pmax > 20.0 else 20.0
                    if (pmax - pmin) < sat_th * denom:
                        continue
                    if gn > rn * 1.18 and gn > bn * 1.18:
                        continue
                    hits += 1
                if hits >= min_hits and n_valid >= min_valid:
                    return _finish(True)

            if n_valid < min_valid:
                # Fully occluded below by another block -> fallback to deep-inside 2D geometry.
                if self._inside_zone_2d_inset(block, z, bot_frac=0.45, side_frac=0.12):
                    return _finish(True)
                continue

            if hits >= min_hits:
                return _finish(True)

        return _finish(False)

    def _collect_front_residual_blocks(
        self,
        blocks: List[Blob],
        hazards: List[Blob],
        home: Optional[Blob],
        zone_blobs: Sequence[Blob],
        ramps: Sequence[Blob],
        first_green_unlocked: bool,
        carrying_casualty: bool,
        aligned_img=None,
        floor_wb_cache: Optional[Dict[int, Tuple[float, float]]] = None,
        zone_inside_cache: Optional[Dict[int, bool]] = None,
    ) -> List[Blob]:
        """Collect un-pushed cargo-colored blocks still outside the safe zone ahead of the robot."""
        if not first_green_unlocked:
            expected_labels = ("green",)
        elif carrying_casualty:
            expected_labels = ("orange",)
        else:
            expected_labels = ("green", "black")

        h_px_to_cm = self.cfg.ground_h_front_px_to_cm
        min_y2_fallback = 115
        all_blocks = blocks + hazards
        residuals: List[Blob] = []
        for b in blocks:
            if b.label not in expected_labels:
                continue
            if abs(self.bearing_mrad(b.cx)) > 385:
                continue
            b_cm = _project_px_to_cm(h_px_to_cm, b.cx, float(b.y2))
            if b_cm is not None:
                bx, by = b_cm
                # Use calibrated ground coordinates instead of home.y2 - 24 so oblique views
                # (where the near corner of home stretches home.y2 down) never miss outside blocks.
                if not (0.0 <= bx <= _RESIDUAL_MAX_DX_CM and abs(by) <= _RESIDUAL_MAX_ABS_DY_CM):
                    continue
            elif b.y2 < min_y2_fallback:
                continue
            if self._is_block_inside_safe_zone(
                b, zone_blobs, ramps, all_blocks, aligned_img, floor_wb_cache, zone_inside_cache
            ):
                continue
            residuals.append(b)
        return residuals

    def _select_best_target(
        self,
        blocks: List[Blob],
        first_green_unlocked: bool,
        hazards: List[Blob],
        zone_blobs: Sequence[Blob] = (),
        ramps: Sequence[Blob] = (),
        aligned_img=None,
        floor_wb_cache: Optional[Dict[int, Tuple[float, float]]] = None,
        max_materials_per_trip: int = 1,
        unknowns: Sequence[Blob] = (),
        allow_close_cross_class_lock: bool = False,
        zone_inside_cache: Optional[Dict[int, bool]] = None,
    ) -> Optional[Blob]:
        # Rule priority: before unlock ONLY green; after unlock orange (15) > black (10) > green (5).
        priority = {"orange": 3, "black": 2, "green": 1}
        all_blocks = list(blocks) + list(hazards) + list(unknowns)
        floor_neighbors = [
            o
            for o in (list(blocks) + list(unknowns))
            if not self._is_block_inside_safe_zone(
                o, zone_blobs, ramps, all_blocks, aligned_img, floor_wb_cache, zone_inside_cache
            )
        ]
        penalize_crowded = (not first_green_unlocked) or (int(max_materials_per_trip) <= 1)
        h_px_to_cm = self.cfg.ground_h_front_px_to_cm
        # Ignore low-confidence edge cyan flicker (<0.45) in FAR target selection so brief false alarms
        # do not trigger multi-second target ping-pong; NEAR corral & detour planning stay fail-closed.
        reliable_hazards = [
            hz for hz in hazards if hz.score is None or float(hz.score) >= _TARGET_HAZARD_MIN_SCORE
        ]
        hazard_cms: List[Optional[Tuple[float, float]]] = []
        for hz in reliable_hazards:
            pt = _project_px_to_cm(h_px_to_cm, hz.cx, float(hz.y2))
            if pt is not None and 12.0 <= pt[0] <= 170.0:
                hazard_cms.append(pt)
            else:
                hazard_cms.append(None)
        prev_hint = self._last_target_hint
        scored_candidates: List[Tuple[bool, int, int, int, int, float, Blob]] = []
        locked_close_y2: Optional[int] = None
        neighbor_cms: Dict[int, Optional[Tuple[float, float]]] = {}
        for other in floor_neighbors:
            neighbor_cms[id(other)] = _project_px_to_cm(h_px_to_cm, other.cx, float(other.y2))
        for b in blocks:
            if b.label not in priority:
                continue
            if not first_green_unlocked and b.label != "green":
                continue
            # Use bottom-center ground-contact point (refined via white-floor adaptive RGB column)
            # so foreground blocks standing in front of a safe zone aren't falsely excluded.
            if self._is_block_inside_safe_zone(
                b, zone_blobs, ramps, all_blocks, aligned_img, floor_wb_cache, zone_inside_cache
            ):
                continue
            is_locked = bool(
                prev_hint is not None
                and b.label == prev_hint[0]
                and math.hypot(b.cx - prev_hint[1], float(b.y2) - prev_hint[2]) <= _TARGET_LOCK_RADIUS_PX
            )
            b_cm = _project_px_to_cm(h_px_to_cm, b.cx, float(b.y2))
            b_cm_valid = b_cm is not None and 12.0 <= b_cm[0] <= 170.0
            hazard_penalty = 0
            for hz, hz_cm in zip(reliable_hazards, hazard_cms):
                px_close = (
                    abs(b.cx - hz.cx) < max(42.0, 0.85 * float(b.w + hz.w))
                    and abs(b.cy - hz.cy) < max(36.0, 0.80 * float(b.h + hz.h))
                )
                cm_close = False
                if b_cm_valid and b_cm is not None and hz_cm is not None:
                    if math.hypot(b_cm[0] - hz_cm[0], b_cm[1] - hz_cm[1]) <= _TARGET_HAZARD_CLEARANCE_CM:
                        cm_close = True
                if px_close or cm_close:
                    hazard_penalty = 1
                    break
            crowd_penalty = 0
            if penalize_crowded or b.label == "orange":
                # Give currently locked target modest hysteresis across the crowd-distance boundary
                # so neighbor jitter around ~14 cm does not flip targets every frame.
                crowd_px_scale = 0.85 if is_locked else 1.0
                crowd_cm_lim = 11.5 if is_locked else 14.0
                for other in floor_neighbors:
                    if other is b:
                        continue
                    px_close = (
                        abs(b.cx - other.cx) < crowd_px_scale * max(36.0, 0.75 * float(b.w + other.w))
                        and abs(b.cy - other.cy) < crowd_px_scale * max(28.0, 0.70 * float(b.h + other.h))
                    )
                    cm_close = False
                    if b_cm is not None:
                        o_cm = neighbor_cms.get(id(other))
                        if o_cm is not None and math.hypot(b_cm[0] - o_cm[0], b_cm[1] - o_cm[1]) <= crowd_cm_lim:
                            cm_close = True
                    if px_close or cm_close:
                        crowd_penalty = 1
                        break
            # Among crowded/hazard-adjacent candidates, prefer the right-edge block (open clearance on
            # its right side for the movable closing bar during left-hook extraction).
            right_blocked = 0
            if crowd_penalty > 0 or hazard_penalty > 0:
                rb_scale = 0.85 if is_locked else 1.0
                for other in floor_neighbors:
                    if other is b:
                        continue
                    dx_px = other.cx - b.cx
                    px_right = (
                        dx_px > 0.15 * float(b.w)
                        and dx_px < rb_scale * max(72.0, 1.5 * float(b.w + other.w))
                        and abs(other.cy - b.cy) < rb_scale * max(36.0, 0.9 * float(b.h + other.h))
                    )
                    cm_right = False
                    if b_cm_valid and b_cm is not None:
                        o_cm = neighbor_cms.get(id(other))
                        if (
                            o_cm is not None
                            and (b_cm[1] - o_cm[1]) > 1.5
                            and abs(b_cm[0] - o_cm[0]) <= rb_scale * 10.0
                            and math.hypot(b_cm[0] - o_cm[0], b_cm[1] - o_cm[1]) <= rb_scale * 18.0
                        ):
                            cm_right = True
                    if px_right or cm_right:
                        right_blocked = 1
                        break
                if right_blocked == 0:
                    for hz, hz_cm in zip(reliable_hazards, hazard_cms):
                        dx_px = hz.cx - b.cx
                        px_right = (
                            dx_px > 0.15 * float(b.w)
                            and dx_px < rb_scale * max(72.0, 1.5 * float(b.w + hz.w))
                            and abs(hz.cy - b.cy) < rb_scale * max(36.0, 0.9 * float(b.h + hz.h))
                        )
                        cm_right = (
                            b_cm_valid
                            and b_cm is not None
                            and hz_cm is not None
                            and (b_cm[1] - hz_cm[1]) > 1.5
                            and abs(b_cm[0] - hz_cm[0]) <= rb_scale * 10.0
                            and math.hypot(b_cm[0] - hz_cm[0], b_cm[1] - hz_cm[1]) <= rb_scale * 18.0
                        )
                        if px_right or cm_right:
                            right_blocked = 1
                            break
            y_dist_px = max(0, int(self.cfg.frame_height) - int(b.y2))
            x_off_px = abs(b.cx - 0.5 * self.cfg.frame_width)
            dist_cost = y_dist_px + 0.5 * x_off_px
            if is_locked:
                dist_cost -= _TARGET_LOCK_BONUS_PX
                if (
                    allow_close_cross_class_lock
                    and hazard_penalty == 0
                    and crowd_penalty == 0
                    and int(b.y2) >= _TARGET_CLOSE_LOCK_MIN_Y2
                ):
                    if locked_close_y2 is None or int(b.y2) > locked_close_y2:
                        locked_close_y2 = int(b.y2)
            scored_candidates.append(
                (
                    is_locked,
                    -priority[b.label],
                    hazard_penalty,
                    crowd_penalty,
                    right_blocked,
                    dist_cost,
                    b,
                )
            )
        if not scored_candidates:
            self._last_selected_crowded = False
            return None
        candidates: List[Tuple[int, int, int, int, int, float, Blob]] = []
        for _is_locked, neg_prio, hazard_penalty, crowd_penalty, right_blocked, dist_cost, b in scored_candidates:
            # Once a safe target is locked close to the bumper (y2 >= 140), do not let a farther
            # higher-priority class snatch steering away at the last moment and shove the block into the gate arm.
            cross_class_far_defer = (
                1
                if (
                    locked_close_y2 is not None
                    and prev_hint is not None
                    and b.label != prev_hint[0]
                    and int(b.y2) < locked_close_y2 - _TARGET_CLOSE_LOCK_Y2_MARGIN
                )
                else 0
            )
            candidates.append(
                (cross_class_far_defer, neg_prio, hazard_penalty, crowd_penalty, right_blocked, dist_cost, b)
            )
        candidates.sort(key=lambda item: (item[0], item[1], item[2], item[3], item[4], item[5]))
        winner = candidates[0]
        self._last_selected_crowded = bool(winner[2] > 0 or winner[3] > 0)
        return winner[6]

    def _target_half_bounds(self, home: Blob, team: int, carrying_casualty: bool) -> Tuple[float, float, float]:
        """Return (target_x1, target_x2, aim_x) past the 20 mm divider for the active cargo half."""
        material_left = (
            self.cfg.material_half_on_left_red if team == TEAM_RED else self.cfg.material_half_on_left_blue
        )
        want_left = (not carrying_casualty) if material_left else carrying_casualty
        divider_x, _div_src = resolve_zone_divider_x(
            float(home.x), float(home.x2), home.divider_x, int(self.cfg.frame_width)
        )
        margin = float(self.cfg.half_match_margin_px)
        if want_left:
            aim_x = float(home.x) + _HOME_HALF_AIM_INWARD_FRAC * (divider_x - float(home.x))
            return float(home.x), divider_x - margin, aim_x
        aim_x = float(home.x2) - _HOME_HALF_AIM_INWARD_FRAC * (float(home.x2) - divider_x)
        return divider_x + margin, float(home.x2), aim_x

    def _select_own_home_blob(self, own_zones: List[Blob]) -> Optional[Blob]:
        """Select the highest-confidence valid YOLO safe-zone blob."""
        min_px = self._min_zone_pixels()
        valid = [z for z in own_zones if z.pixels >= min_px]
        if not valid:
            return None
        return max(valid, key=lambda z: (z.score or 0.0, z.pixels))

    def _evaluate_home_zone(
        self,
        zones: List[Blob],
        ramps: List[Blob],
        team: int,
        carrying_casualty: bool,
    ) -> Tuple[Optional[Blob], Optional[Blob], bool, bool, int, int]:
        own_label = "red_zone" if team == TEAM_RED else ("blue_zone" if team == TEAM_BLUE else "")
        opp_label = "blue_zone" if team == TEAM_RED else ("red_zone" if team == TEAM_BLUE else "")

        min_px = self._min_zone_pixels()
        own_zones = [z for z in zones if z.label == own_label]
        opp_zones = [z for z in zones if z.label == opp_label and z.pixels >= min_px]
        opp_near = any(z.y2 >= self.cfg.opponent_zone_near_y for z in opp_zones)

        home = self._select_own_home_blob(own_zones)
        if home is None:
            return None, None, False, opp_near, 0, 0
        half_x1, half_x2, aim_x = self._target_half_bounds(home, team, carrying_casualty)
        home_err_mrad = self.bearing_mrad(aim_x)

        max_gap = max(0, int(self.cfg.ramp_home_max_gap_px))
        min_ramp_y = max(home.y + int(0.35 * home.h), home.y2 - max_gap)
        assoc_ramps = [
            r
            for r in ramps
            if r.x < home.x2
            and r.x2 > home.x
            and r.y > home.y + int(0.35 * home.h)
            and r.y >= home.y2 - r.h - max_gap
            and r.y <= home.y2 + max_gap
            and r.y2 >= min_ramp_y
        ]
        assoc_ramp = assoc_ramps[0] if len(assoc_ramps) == 1 else None
        ramp_y = assoc_ramp.y2 if assoc_ramp is not None else home.y2
        home_bottom_y = max(0, min(int(self.cfg.frame_height), int(ramp_y)))

        center_x = 0.5 * self.cfg.frame_width
        half_corral = float(self.cfg.corral_align_half_w_px)
        half_matches = (
            half_x2 > half_x1
            and (center_x - half_corral) >= half_x1
            and (center_x + half_corral) <= half_x2
        )

        return home, assoc_ramp, half_matches, opp_near, home_err_mrad, home_bottom_y

    def _collect_drop_path_hazards(
        self,
        home: Optional[Blob],
        assoc_ramp: Optional[Blob],
        hazards: List[Blob],
    ) -> List[Blob]:
        # 冲坡前低头复核仅检查框前 near_drop_roi 及可见时的安全区/紫坡/衔接走廊无危险块，
        # 不因低头视角过近导致 home 或 assoc_ramp 出画/漏检而误将 VIS_FLAG_DROP_PATH_CLEAR 置 0。
        corral_roi = self.cfg.near_corral_roi
        drop_roi = self.cfg.near_drop_roi
        top_y = min(drop_roi[1], corral_roi[1])
        bot_y = max(drop_roi[1] + drop_roi[3], corral_roi[1] + corral_roi[3])
        if home is not None:
            top_y = min(top_y, home.y)
            bot_y = max(bot_y, home.y2)
        corridor_roi = [corral_roi[0], top_y, corral_roi[2], max(1, bot_y - top_y)]
        ramp_inner_y = (
            min(home.y2, assoc_ramp.y)
            if (home is not None and assoc_ramp is not None)
            else (assoc_ramp.y if assoc_ramp is not None else 0)
        )
        ramp_bot_y = assoc_ramp.y2 if assoc_ramp is not None else 0
        blocking: List[Blob] = []
        for bad in hazards:
            in_home = home is not None and _rects_intersect(bad.x, bad.y, bad.w, bad.h, home.x, home.y, home.w, home.h)
            on_ramp = assoc_ramp is not None and bad.y < ramp_bot_y and bad.y2 > ramp_inner_y
            if in_home or on_ramp or _blob_in_roi(bad, drop_roi) or _blob_in_roi(bad, corridor_roi):
                blocking.append(bad)
        return blocking

    def _collect_front_conflicting_blocks(
        self,
        zone_blobs: Sequence[Blob],
        ramps: Sequence[Blob],
        blocks: List[Blob],
        hazards: List[Blob],
        first_green_unlocked: bool,
        carrying_casualty: bool,
        aligned_img=None,
        floor_wb_cache: Optional[Dict[int, Tuple[float, float]]] = None,
        zone_inside_cache: Optional[Dict[int, bool]] = None,
    ) -> List[Blob]:
        """Collect conflicting blocks in near_drop_roi outside the corral and safe zones/ramps."""
        if not first_green_unlocked:
            conflict_labels = ("green", "black", "orange")
        elif carrying_casualty:
            conflict_labels = ("green", "black")
        else:
            conflict_labels = ("orange",)

        corral_roi = self.cfg.near_corral_roi
        drop_roi = self.cfg.near_drop_roi
        all_blocks = blocks + hazards
        blocking: List[Blob] = []
        for b in blocks:
            if b.label not in conflict_labels:
                continue
            in_corral = b.in_corral if b.in_corral is not None else _blob_in_roi(b, corral_roi)
            if in_corral or not _blob_in_roi(b, drop_roi):
                continue
            # Use bottom-center ground contact so a block standing on the floor in front of
            # the ramp is still caught even when its upper edge overlaps the zone/ramp box.
            if self._is_block_inside_safe_zone(
                b, zone_blobs, ramps, all_blocks, aligned_img, floor_wb_cache, zone_inside_cache
            ):
                continue
            blocking.append(b)
        return blocking

    def _is_near_blue_mat_cyan_fp(self, blob: Blob, zones: Sequence[Blob]) -> bool:
        """Reject huge NEAR-view blue_zone mat slabs misclassified as cyan while keeping real cyan blocks fail-closed."""
        if blob.label != "cyan":
            return False
        corral_top = float(self.cfg.near_corral_roi[1])
        blob_area = max(1, blob.w * blob.h)
        # Rule A: cyan slab heavily overlapping a detected blue_zone mat in NEAR view.
        for z in zones:
            if z.label != "blue_zone":
                continue
            ix1 = max(blob.x, z.x)
            iy1 = max(blob.y, z.y)
            ix2 = min(blob.x2, z.x2)
            iy2 = min(blob.y2, z.y2)
            if ix2 > ix1 and iy2 > iy1:
                inter_area = (ix2 - ix1) * (iy2 - iy1)
                if (inter_area * 2 >= blob_area) and (
                    blob.w >= 85 or blob.h >= 85 or blob.pixels >= 6000
                ):
                    return True
        # Rule B: blue_zone dropped out in NEAR view, leaving a huge mat slab pinned to top border
        # (either above corral or extending deep down across the frame from y <= 12 with h >= 140).
        if blob.y <= 12 and (
            (blob.cy < corral_top and (blob.w >= 110 or blob.h >= 100 or blob.pixels >= 9000))
            or (blob.h >= 140 and (blob.w >= 100 or blob_area >= 14000))
        ):
            return True
        return False

    def _update_launch_heading_latch(
        self,
        *,
        config_locked: bool,
        mission_state: Optional[int],
        team: int,
        start_zone: int,
        yaw_cdeg: Optional[int],
    ) -> None:
        """Latch launch yaw on config_locked False->True matching rescue_mission.cpp Z1..Z4 convention."""
        if (not config_locked) or (mission_state == MISSION_PRE_MATCH):
            self._prev_config_locked = False
            self._launch_yaw_rad = None
            self._home_entry_yaw_rad = None
            if mission_state == MISSION_PRE_MATCH:
                self._reset_ground_planner_state()
            return
        if not self._prev_config_locked:
            self._prev_config_locked = True
            if yaw_cdeg is not None and start_zone in (1, 2, 3, 4) and team in (TEAM_RED, TEAM_BLUE):
                launch_yaw = _wrap_angle_rad(math.radians(float(yaw_cdeg) / 100.0))
                self._launch_yaw_rad = launch_yaw
                launch_faces_north = start_zone in (3, 4)
                home_entry_north = team == TEAM_RED
                offset_rad = 0.0 if (launch_faces_north == home_entry_north) else math.pi
                self._home_entry_yaw_rad = _wrap_angle_rad(launch_yaw + offset_rad)
            else:
                self._launch_yaw_rad = None
                self._home_entry_yaw_rad = None

    def _propagate_obs_memory(
        self,
        *,
        vis_obstacles: Sequence[Tuple[float, float, float, str, bool]],
        yaw_cdeg: Optional[int],
        vx_mm_s: int,
        now_ms: Optional[int],
        max_obs_dx: float,
    ) -> Tuple[List[Tuple[float, float, float, str, bool]], List[Tuple[float, float, float, str, bool]]]:
        """Propagate short-term out-of-FOV obstacles using IMU delta-yaw and wheel odometry."""
        if now_ms is None:
            self._obs_memory.clear()
            self._prev_ground_now_ms = None
            self._prev_ground_yaw_rad = None
            return list(vis_obstacles), []

        cur_yaw = math.radians(float(yaw_cdeg) / 100.0) if yaw_cdeg is not None else None
        dt_s = 0.0
        if self._prev_ground_now_ms is not None:
            raw_dt = (int(now_ms) - self._prev_ground_now_ms) / 1000.0
            if raw_dt < 0.0 or raw_dt > 1.5:
                self._obs_memory.clear()
                dt_s = 0.0
            else:
                dt_s = min(0.25, raw_dt)

        dyaw = (
            _wrap_angle_rad(cur_yaw - self._prev_ground_yaw_rad)
            if (cur_yaw is not None and self._prev_ground_yaw_rad is not None)
            else 0.0
        )
        ds_cm = (float(vx_mm_s) * 0.1) * dt_s
        c_ang = math.cos(dyaw)
        s_ang = math.sin(dyaw)
        l_front = float(self.cfg.ground_l_front_cm)
        h_cm_to_px = self.cfg.ground_h_front_cm_to_px
        fw = float(self.cfg.frame_width)
        fh = float(self.cfg.frame_height)

        kept_mem: List[Tuple[float, float, float, str, bool, float, int]] = []
        active_mem_obs: List[Tuple[float, float, float, str, bool]] = []
        for ox, oy, r_cm, kind, is_hard, age_s, unseen_in_fov in self._obs_memory:
            age_s += dt_s
            if age_s > _GROUND_OBS_MEM_TTL_S:
                continue
            cx = ox + l_front - ds_cm
            cy = oy
            nx = cx * c_ang + cy * s_ang - l_front
            ny = -cx * s_ang + cy * c_ang
            if nx < -20.0 or nx > 180.0 or abs(ny) > 120.0:
                continue
            if any(math.hypot(nx - vx, ny - vy) <= 15.0 for vx, vy, _r, _k, _h in vis_obstacles):
                continue
            px = _project_h(h_cm_to_px, nx, ny) if nx > 20.0 else None
            in_interior = bool(
                px is not None and 28.0 <= px[0] <= (fw - 28.0) and 20.0 <= px[1] <= (fh - 20.0)
            )
            if in_interior:
                unseen_in_fov += 1
                if unseen_in_fov >= 2:
                    continue
            else:
                unseen_in_fov = 0
            kept_mem.append((nx, ny, r_cm, kind, is_hard, age_s, unseen_in_fov))
            if -20.0 <= nx <= max_obs_dx:
                active_mem_obs.append((nx, ny, r_cm, kind, is_hard))

        next_mem = [(ox, oy, r, k, h, 0.0, 0) for ox, oy, r, k, h in vis_obstacles] + kept_mem
        self._obs_memory = next_mem[:_GROUND_OBS_MEM_MAX]
        self._prev_ground_now_ms = int(now_ms)
        self._prev_ground_yaw_rad = cur_yaw
        return list(vis_obstacles) + active_mem_obs, active_mem_obs

    def _plan_home_ground_approach(
        self,
        *,
        home: Blob,
        team: int,
        start_zone: int,
        carrying_casualty: bool,
        raw_home_err_mrad: int,
        yaw_cdeg: Optional[int],
        vx_mm_s: int,
        now_ms: Optional[int],
        blocks: Sequence[Blob],
        hazards: Sequence[Blob],
        unknowns: Sequence[Blob],
        opponents: Sequence[Blob],
        zone_blobs: Sequence[Blob],
        ramps: Sequence[Blob],
        blackbars: Sequence[Blob] = (),
        aligned_img=None,
        floor_wb_cache: Optional[Dict[int, Tuple[float, float]]] = None,
        zone_inside_cache: Optional[Dict[int, bool]] = None,
        build_overlay: bool = True,
    ) -> Optional[Tuple[int, Dict[str, Any], Optional[int]]]:
        """Plan a ground-plane safe-zone approach and return (planned_err_mrad, plan_meta, solved_home_bottom_y)."""
        h_px_to_cm = self.cfg.ground_h_front_px_to_cm
        h_cm_to_px = self.cfg.ground_h_front_cm_to_px
        fw = float(self.cfg.frame_width)
        fh = float(self.cfg.frame_height)
        _half_x1, _half_x2, aim_x = self._target_half_bounds(home, team, carrying_casualty)
        bbox_home_cm = _project_px_to_cm(h_px_to_cm, aim_x, float(home.y2))

        # Ramp inward normal direction theta_in in robot frame (+X forward, +Y left, +yaw CCW).
        radial_ref = bbox_home_cm if bbox_home_cm is not None else _project_h(h_px_to_cm, home.cx, float(home.y2))
        radial_theta = (
            math.atan2(radial_ref[1], radial_ref[0])
            if (radial_ref is not None and radial_ref[0] > 1.0)
            else (float(raw_home_err_mrad) * 0.001)
        )
        theta_in = radial_theta
        imu_theta_valid = False
        if (
            self._launch_yaw_rad is not None
            and self._home_entry_yaw_rad is not None
            and yaw_cdeg is not None
            and start_zone in (1, 2, 3, 4)
            and team in (TEAM_RED, TEAM_BLUE)
        ):
            cur_yaw_rad = math.radians(float(yaw_cdeg) / 100.0)
            cand_theta = _wrap_angle_rad(self._home_entry_yaw_rad - cur_yaw_rad)
            if abs(_wrap_angle_rad(radial_theta - cand_theta)) <= _GROUND_ANTI_FLIP_MAX_RAD:
                theta_in = cand_theta
                imu_theta_valid = True

        # Match optional YOLO blackbar divider inside this home zone for tighter 2-DOF pose fitting.
        matched_bb: Optional[Blob] = None
        if blackbars:
            cand_bbs = [
                bb
                for bb in blackbars
                if bb.w > 0
                and bb.h > 0
                and bb.x < home.x2
                and bb.x2 > home.x
                and bb.y < home.y2
                and bb.y2 > home.y
            ]
            if cand_bbs:
                if home.divider_x is not None:
                    matched_bb = min(
                        cand_bbs,
                        key=lambda bb: (abs(bb.cx - float(home.divider_x)), -(bb.score or 0.0)),
                    )
                else:
                    matched_bb = max(cand_bbs, key=lambda bb: (bb.score or 0.0, bb.pixels))

        # 2-DOF physical 66x36 cm safe-zone true-edge inverse solver (requires IMU ramp orientation).
        zone_fit = None
        if imu_theta_valid:
            zone_fit = _solve_safe_zone_pose_2dof(
                home,
                theta_in,
                h_px_to_cm,
                h_cm_to_px,
                fw,
                fh,
                blackbar=matched_bb,
                warm_center_cm=self._prev_zone_center_cm,
            )

        solved_home_bottom_y: Optional[int] = None
        zone_geom_ctx: Optional[
            Tuple[
                Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float], Tuple[float, float]],
                Tuple[Tuple[float, float], Tuple[float, float]],
            ]
        ] = None
        if zone_fit is not None:
            zcx, zcy, z_corners, z_divider, z_rms, z_iou, z_used_bb = zone_fit
            nx_z = math.cos(theta_in)
            ny_z = math.sin(theta_in)
            tx_z = ny_z
            ty_z = -nx_z
            material_left = (
                self.cfg.material_half_on_left_red if team == TEAM_RED else self.cfg.material_half_on_left_blue
            )
            want_left = (not carrying_casualty) if material_left else carrying_casualty
            half_span = 0.5 * _SAFE_ZONE_OUTER_W_CM
            inward_t = (1.0 - _HOME_HALF_AIM_INWARD_FRAC) * half_span
            s_t = -inward_t if want_left else inward_t
            half_d = 0.5 * _SAFE_ZONE_OUTER_D_CM
            fit_hx = zcx - half_d * nx_z + s_t * tx_z
            fit_hy = zcy - half_d * ny_z + s_t * ty_z
            if 10.0 <= fit_hx <= 240.0:
                hx, hy = fit_hx, fit_hy
                self._prev_zone_center_cm = (zcx, zcy)
                zone_geom_ctx = (z_corners, z_divider)
                if hx <= _SAFE_ZONE_CAM_BOTTOM_DX_CM:
                    solved_home_bottom_y = int(self.cfg.frame_height)
                else:
                    aim_px = _project_h(h_cm_to_px, hx, hy)
                    if aim_px is not None:
                        solved_home_bottom_y = max(0, min(int(self.cfg.frame_height), int(round(aim_px[1]))))
                    else:
                        solved_home_bottom_y = int(self.cfg.frame_height)
            else:
                zone_fit = None

        if zone_fit is None:
            self._prev_zone_center_cm = None
            if bbox_home_cm is None:
                return None
            hx, hy = bbox_home_cm
            if hx < 12.0 or hx > 240.0:
                return None

        # Stand-off runway entry point along the ramp inward normal:
        # Far (> standoff + 12 cm) uses full standoff along the ramp normal (no extra lateral
        # over-steer swing that amplifies small IMU drift); closer in (52 -> 30 cm) smoothly tapers
        # to home, and bisection keeps direct Pure Pursuit steering inside STM32's 320 mrad cone.
        l_front = float(self.cfg.ground_l_front_cm)
        # Close to the ramp (< 55 cm), taper steering lever from chassis center toward the
        # front corral so final half-meter centering is not attenuated by +l_front.
        l_steer = l_front * max(0.0, min(1.0, (hx - 25.0) / 30.0))
        standoff = float(self.cfg.ground_standoff_cm)
        taper_start = max(52.0, standoff + 12.0)
        taper_end = 30.0
        w_so = max(0.0, min(1.0, (hx - taper_end) / max(10.0, taper_start - taper_end)))
        standoff_eff = standoff * w_so
        cos_th = math.cos(theta_in)
        sin_th = math.sin(theta_in)
        home_ang = math.atan2(hy, hx + l_steer)
        if standoff_eff > 0.0 and cos_th > 1e-3:
            min_sx = max(18.0, 0.35 * hx)
            max_d_x = max(0.0, (hx - min_sx) / cos_th)
            standoff_eff = min(standoff_eff, max_d_x)
        sx = hx - standoff_eff * cos_th
        sy = hy - standoff_eff * sin_th
        # Prevent standoff from pushing direct Pure Pursuit steering outside STM32's 320 mrad
        # forward rolling cone (which would stop vx=0 and trigger an in-place spin-out trap).
        lookahead_cm = float(self.cfg.ground_lookahead_cm)
        max_so_steer = max(
            _GROUND_STANDOFF_MAX_STEER_NEAR_RAD if hx < 60.0 else _GROUND_STANDOFF_MAX_STEER_FAR_RAD,
            abs(home_ang),
        )

        def _direct_so_steer(mx: float, my: float) -> float:
            d_pt = math.hypot(mx, my)
            if d_pt > lookahead_cm and d_pt > 1e-6:
                sc = lookahead_cm / d_pt
                return math.atan2(my * sc, mx * sc + l_steer)
            return math.atan2(my, mx + l_steer)

        if standoff_eff > 1.0 and abs(_direct_so_steer(sx, sy)) > max_so_steer:
            lo_t, hi_t = 0.0, 1.0
            for _ in range(10):
                mid_t = 0.5 * (lo_t + hi_t)
                mx = hx + mid_t * (sx - hx)
                my = hy + mid_t * (sy - hy)
                if abs(_direct_so_steer(mx, my)) <= max_so_steer:
                    lo_t = mid_t
                else:
                    hi_t = mid_t
            sx = hx + lo_t * (sx - hx)
            sy = hy + lo_t * (sy - hy)

        # Collect floor obstacles outside safe zones inside the approach corridor.
        max_obs_dx = min(170.0, hx + 15.0)
        all_blocks = list(blocks) + list(hazards) + list(unknowns)
        obstacles: List[Tuple[float, float, float, str, bool]] = []
        r_hazard = float(self.cfg.ground_hazard_inflate_cm)
        r_block = float(self.cfg.ground_block_inflate_cm)
        r_opp = float(self.cfg.ground_opponent_inflate_cm)

        def _try_add_obstacle(blob: Blob, radius_cm: float, kind: str, is_hard: bool, check_zone: bool) -> None:
            if radius_cm <= 0.0:
                return
            if check_zone and self._is_block_inside_safe_zone(
                blob, zone_blobs, ramps, all_blocks, aligned_img, floor_wb_cache, zone_inside_cache
            ):
                return
            pt = _project_px_to_cm(h_px_to_cm, blob.cx, float(blob.y2))
            if pt is None:
                return
            ox, oy = pt
            if 18.0 <= ox <= max_obs_dx:
                obstacles.append((ox, oy, radius_cm, kind, is_hard))

        for b in hazards:
            _try_add_obstacle(b, r_hazard, "cyan", True, True)
        for b in opponents:
            _try_add_obstacle(b, r_opp, "opponent", True, False)
        for b in blocks:
            _try_add_obstacle(b, r_block, b.label, False, True)
        for b in unknowns:
            _try_add_obstacle(b, r_block, "unknown", False, True)

        obstacles, remembered_obs = self._propagate_obs_memory(
            vis_obstacles=obstacles,
            yaw_cdeg=yaw_cdeg,
            vx_mm_s=vx_mm_s,
            now_ms=now_ms,
            max_obs_dx=max_obs_dx,
        )
        n_vis_obs = len(obstacles) - len(remembered_obs)

        # Build candidate polylines: direct + true-tangent obstacle bypasses + symmetric lateral fan.
        use_standoff_pt = math.hypot(hx - sx, hy - sy) >= 1.5
        direct_pts: List[Tuple[float, float]] = (
            [(0.0, 0.0), (sx, sy), (hx, hy)] if use_standoff_pt else [(0.0, 0.0), (hx, hy)]
        )
        direct_hp, direct_sp = _polyline_penetration(direct_pts, obstacles)
        direct_is_clear = direct_hp <= 1e-6 and direct_sp <= 1e-6
        standoff_blocked = any(
            math.hypot(sx - ox, sy - oy) < r_cm for ox, oy, r_cm, _k, _h in obstacles
        )

        best_mode = "direct"
        best_side: Optional[str] = None
        best_pts = direct_pts
        best_hp = direct_hp
        best_sp = direct_sp

        if not direct_is_clear:
            candidates: List[Tuple[str, Optional[str], List[Tuple[float, float]]]] = [
                ("direct", None, direct_pts)
            ]

            for ox, oy, r_cm, _kind, is_hard in obstacles:
                if ox < -12.0:
                    continue
                if not is_hard:
                    min_d = min(
                        _seg_point_dist(direct_pts[i][0], direct_pts[i][1], direct_pts[i + 1][0], direct_pts[i + 1][1], ox, oy)
                        for i in range(len(direct_pts) - 1)
                    )
                    if min_d > r_cm + _GROUND_CORRIDOR_CAND_MARGIN_CM:
                        continue
                shoulder_pad = 7.0 if is_hard else 4.5
                for sign in (1.0, -1.0):
                    side = "left" if sign > 0.0 else "right"
                    mode = f"detour_{side}"
                    wy = max(-110.0, min(110.0, oy + sign * (r_cm + shoulder_pad)))
                    w1x = max(6.0, ox - 1.05 * r_cm)
                    w2x = min(hx - 2.0, ox + 1.15 * r_cm)
                    has_shoulder = w2x > w1x + 2.0
                    if ox >= 6.0:
                        w_mid = (ox, wy)
                        if use_standoff_pt:
                            candidates.append((mode, side, [(0.0, 0.0), w_mid, (sx, sy), (hx, hy)]))
                            w2s = min(sx, w2x)
                            if has_shoulder and w2s > w1x + 2.0:
                                candidates.append((mode, side, [(0.0, 0.0), (w1x, wy), (w2s, wy), (sx, sy), (hx, hy)]))
                        if (not use_standoff_pt) or standoff_blocked or ox + r_cm >= sx:
                            candidates.append((mode, side, [(0.0, 0.0), w_mid, (hx, hy)]))
                            if has_shoulder:
                                candidates.append((mode, side, [(0.0, 0.0), (w1x, wy), (w2x, wy), (hx, hy)]))
                    else:
                        exit_x = max(12.0, ox + 1.15 * r_cm)
                        if use_standoff_pt and exit_x < sx:
                            candidates.append((mode, side, [(0.0, 0.0), (exit_x, wy), (sx, sy), (hx, hy)]))
                        candidates.append((mode, side, [(0.0, 0.0), (exit_x, wy), (hx, hy)]))

            mid_x = max(12.0, 0.5 * sx)
            mid_hx = max(12.0, 0.5 * hx)
            for dy_off in _GROUND_FAN_OFFSETS_CM:
                side = "left" if dy_off > 0.0 else "right"
                mode = f"detour_{side}"
                if use_standoff_pt:
                    wy_s = max(-110.0, min(110.0, 0.5 * sy + dy_off))
                    candidates.append((mode, side, [(0.0, 0.0), (mid_x, wy_s), (sx, sy), (hx, hy)]))
                if (not use_standoff_pt) or standoff_blocked:
                    wy_h = max(-110.0, min(110.0, 0.5 * hy + dy_off))
                    candidates.append((mode, side, [(0.0, 0.0), (mid_hx, wy_h), (hx, hy)]))

            # Evaluate candidates: strict hard-clearance priority (cyan/opponent), then continuous soft+length+turn cost.
            best_key: Optional[Tuple[float, float]] = None
            for mode, side, pts in candidates:
                hp_limit = (best_key[0] + 1e-3) if best_key is not None else None
                hp, sp = _polyline_penetration(pts, obstacles, max_hard_pen=hp_limit)
                hp_key = 0.0 if hp <= 1e-6 else round(hp, 3)
                if best_key is not None and hp_key > best_key[0]:
                    continue
                length = _polyline_length(pts)
                last_dx = pts[-1][0] - pts[-2][0]
                last_dy = pts[-1][1] - pts[-2][1]
                if math.hypot(last_dx, last_dy) > 1e-6:
                    entry_ang = math.atan2(last_dy, last_dx)
                else:
                    entry_ang = theta_in
                entry_err = abs(_wrap_angle_rad(entry_ang - theta_in))
                init_ang_signed = math.atan2(pts[1][1], pts[1][0] + l_front)
                init_ang = abs(init_ang_signed)
                hyst_bonus = (
                    _GROUND_DETOUR_HYST_CM
                    if (self._prev_detour_side is not None and side == self._prev_detour_side)
                    else 0.0
                )
                cont_pen = (
                    8.0 * abs(init_ang_signed - self._prev_plan_steer_rad)
                    if self._prev_plan_steer_rad is not None
                    else 0.0
                )
                cost = length + 20.0 * sp + 12.0 * entry_err + 18.0 * init_ang + cont_pen - hyst_bonus
                key = (hp_key, cost)
                if best_key is None or key < best_key:
                    best_key = key
                    best_mode = mode
                    best_side = side
                    best_pts = pts
                    best_hp = hp
                    best_sp = sp

        if best_side is not None:
            self._prev_detour_side = best_side
            self._direct_clear_streak = 0
        else:
            self._direct_clear_streak += 1
            if self._direct_clear_streak >= _GROUND_DIRECT_RESET_FRAMES:
                self._prev_detour_side = None

        # Safe Pure Pursuit lookahead & chassis-center steering strictly tied to the drawn planned polyline
        # (no hidden post-blend override) with non-inverting FOV keep-in-view bound.
        lx, ly = _safe_pure_pursuit_lookahead(
            best_pts,
            obstacles,
            float(self.cfg.ground_lookahead_cm),
            best_mode != "direct",
        )
        steer_l = l_steer if best_mode == "direct" else l_front
        steer_rad = math.atan2(ly, lx + steer_l)
        self._prev_plan_steer_rad = steer_rad
        planned_err_mrad = int(round(steer_rad * 1000.0))
        max_fov_off_mrad = int(round(math.radians(max(18.0, self.cfg.camera_hfov_deg * 0.5 - 7.5)) * 1000.0))
        if best_mode == "detour_left" and planned_err_mrad > 0:
            # Keep home glued inside the right FOV cliff without violently jerking back:
            # -70..0 mrad stays inside STM32 deadband (full forward glide), and >= -120 mrad
            # only applies a gentle rolling keep-in-view arc (well inside 320 mrad forward cone)
            # when home approaches the very edge of the 57 deg camera FOV.
            upper = max(-120, raw_home_err_mrad + max_fov_off_mrad)
            planned_err_mrad = min(upper, planned_err_mrad)
        elif best_mode == "detour_right" and planned_err_mrad < 0:
            lower = min(120, raw_home_err_mrad - max_fov_off_mrad)
            planned_err_mrad = max(lower, planned_err_mrad)
        else:
            planned_err_mrad = max(
                raw_home_err_mrad - max_fov_off_mrad,
                min(raw_home_err_mrad + max_fov_off_mrad, planned_err_mrad),
            )
        planned_err_mrad = max(-600, min(600, planned_err_mrad))

        obs_meta: List[Dict[str, Any]] = []
        zone_quad_px: List[List[float]] = []
        zone_front_edge_px: List[List[float]] = []
        zone_divider_px: List[List[float]] = []
        if build_overlay:
            home_px_pt = _project_h(h_cm_to_px, hx, hy)
            standoff_px_pt = _project_h(h_cm_to_px, sx, sy) if sx >= 10.0 else None
            lookahead_px_pt = _project_h(h_cm_to_px, lx, ly) if lx >= 10.0 else None
            if zone_geom_ctx is not None:
                zone_quad_px, zone_front_edge_px, zone_divider_px = _project_zone_overlay_px(
                    zone_geom_ctx[0],
                    zone_geom_ctx[1],
                    h_cm_to_px,
                    fw,
                    fh,
                )
            for idx, (ox, oy, r_cm, kind, is_hard) in enumerate(obstacles):
                c_px = _project_h(h_cm_to_px, ox, oy) if ox >= 10.0 else None
                obs_meta.append(
                    {
                        "dx": round(ox, 2),
                        "dy": round(oy, 2),
                        "r_cm": round(r_cm, 2),
                        "kind": kind,
                        "hard": bool(is_hard),
                        "remembered": bool(idx >= n_vis_obs),
                        "px": [round(c_px[0], 1), round(c_px[1], 1)] if c_px is not None else None,
                        "edge_px": _project_circle_ring_px(ox, oy, r_cm, h_cm_to_px),
                    }
                )
            path_px = _sample_polyline_px(best_pts, h_cm_to_px)
            self._last_plan_overlay_ctx = None
        else:
            home_px_pt = None
            standoff_px_pt = None
            lookahead_px_pt = None
            for idx, (ox, oy, r_cm, kind, is_hard) in enumerate(obstacles):
                obs_meta.append(
                    {
                        "dx": round(ox, 2),
                        "dy": round(oy, 2),
                        "r_cm": round(r_cm, 2),
                        "kind": kind,
                        "hard": bool(is_hard),
                        "remembered": bool(idx >= n_vis_obs),
                        "px": None,
                        "edge_px": [],
                    }
                )
            path_px = []
            self._last_plan_overlay_ctx = (
                list(best_pts),
                list(obstacles),
                (hx, hy),
                (sx, sy),
                (lx, ly),
                h_cm_to_px,
                zone_geom_ctx,
            )

        plan_meta: Dict[str, Any] = {
            "mode": best_mode,
            "raw_home_err_mrad": int(raw_home_err_mrad),
            "planned_home_err_mrad": int(planned_err_mrad),
            "entry_normal_deg": round(math.degrees(theta_in), 1),
            "hard_clear": bool(best_hp <= 1e-6),
            "soft_clear": bool(best_sp <= 1e-6),
            "home_cm": [round(hx, 2), round(hy, 2)],
            "standoff_cm": [round(sx, 2), round(sy, 2)],
            "lookahead_cm": [round(lx, 2), round(ly, 2)],
            "home_px": [round(home_px_pt[0], 1), round(home_px_pt[1], 1)] if home_px_pt is not None else None,
            "standoff_px": [round(standoff_px_pt[0], 1), round(standoff_px_pt[1], 1)]
            if standoff_px_pt is not None
            else None,
            "lookahead_px": [round(lookahead_px_pt[0], 1), round(lookahead_px_pt[1], 1)]
            if lookahead_px_pt is not None
            else None,
            "path_px": path_px,
            "obstacles": obs_meta,
            "zone_fit_ok": bool(zone_fit is not None),
            "zone_center_cm": [round(zone_fit[0], 2), round(zone_fit[1], 2)] if zone_fit is not None else None,
            "zone_fit_rms_px": round(zone_fit[4], 2) if zone_fit is not None else None,
            "zone_fit_iou": round(zone_fit[5], 3) if zone_fit is not None else None,
            "zone_fit_used_bb": bool(zone_fit[6]) if zone_fit is not None else False,
            "zone_quad_px": zone_quad_px,
            "zone_front_edge_px": zone_front_edge_px,
            "zone_divider_px": zone_divider_px,
        }
        return planned_err_mrad, plan_meta, solved_home_bottom_y

    def process(
        self,
        blobs: Iterable[Blob],
        camera_near_cmd: bool,
        camera_settled: bool,
        team: int,
        first_green_unlocked: bool,
        carrying_casualty: bool = False,
        max_materials_per_trip: int = 1,
        motion_stalled: bool = False,
        rear_clear: bool = False,
        mission_state: Optional[int] = None,
        gate_closed: Optional[bool] = None,
        gate_settled: Optional[bool] = None,
        drop_pushing: bool = False,
        wheels_moving: bool = False,
        pre_match_settle_gen: int = 0,
        gate_settle_gen: int = 0,
        aligned_img=None,
        start_zone: int = 0,
        yaw_cdeg: Optional[int] = None,
        config_locked: bool = False,
        vx_mm_s: int = 0,
        now_ms: Optional[int] = None,
        build_plan_overlay: bool = True,
        pitch_target_us: int = 0,
        drop_recovery_mode: int = 0,
    ) -> VisionState:
        _ = wheels_moving
        self._frame_seq = (self._frame_seq + 1) & 0xFFFF
        self.last_ground_plan = None
        self._last_plan_overlay_ctx = None
        self.last_target_hook_needed = False
        self._update_launch_heading_latch(
            config_locked=config_locked,
            mission_state=mission_state,
            team=team,
            start_zone=start_zone,
            yaw_cdeg=yaw_cdeg,
        )
        view = CAMERA_VIEW_TRANSITION
        if camera_settled:
            view = CAMERA_VIEW_NEAR if camera_near_cmd else CAMERA_VIEW_FAR
        if view != CAMERA_VIEW_FAR:
            self._reset_ground_planner_state()
            self._last_target_hint = None
            self._hook_target_latched = False

        hazards: List[Blob] = []
        blocks: List[Blob] = []
        unknowns: List[Blob] = []
        opponents: List[Blob] = []
        zones: List[Blob] = []
        ramps: List[Blob] = []
        blackbars: List[Blob] = []
        opponent_near = False
        yolo_min_px = self.cfg.yolo_min_box_pixels
        opp_near_y = self.cfg.opponent_near_y
        for b in blobs:
            lbl = b.label
            if lbl == "cyan":
                if b.pixels >= yolo_min_px:
                    hazards.append(b)
            elif lbl in ("green", "black", "orange"):
                if self._is_valid_target_block(b):
                    blocks.append(b)
                elif b.pixels >= yolo_min_px:
                    unknowns.append(b)
            elif lbl == "unknown":
                if b.pixels >= yolo_min_px:
                    unknowns.append(b)
            elif lbl in ("red_zone", "blue_zone"):
                zones.append(b)
            elif lbl == "purple_ramp":
                if b.pixels >= yolo_min_px:
                    ramps.append(b)
            elif lbl == "blackbar":
                if b.w > 0 and b.h > 0:
                    blackbars.append(b)
            elif lbl == "opponent":
                if b.pixels >= yolo_min_px:
                    opponents.append(b)
                    if b.y2 >= opp_near_y:
                        opponent_near = True

        flags = 0
        if rear_clear:
            flags |= VIS_FLAG_REAR_CLEAR
        if ramps:
            flags |= VIS_FLAG_RAMP_VISIBLE
        if opponent_near:
            flags |= VIS_FLAG_OPPONENT_NEAR
        if motion_stalled:
            flags |= VIS_FLAG_MOTION_STALLED

        state = VisionState(frame_seq=self._frame_seq, camera_view=view, confidence=0)

        home, assoc_ramp, half_match, opp_zone_near, home_err, home_bottom_y = self._evaluate_home_zone(
            zones, ramps, team, carrying_casualty
        )
        if opp_zone_near:
            flags |= VIS_FLAG_OPPONENT_ZONE_NEAR
        if home is not None:
            flags |= VIS_FLAG_HOME_VALID
            state.home_err_x_mrad = home_err
            state.home_bottom_y = home_bottom_y
            if half_match:
                flags |= VIS_FLAG_HOME_HALF_MATCH

        floor_wb_cache: Dict[int, Tuple[float, float]] = {}
        zone_inside_cache: Dict[int, bool] = {}

        if view == CAMERA_VIEW_FAR:
            if (
                not camera_near_cmd
                and camera_settled
                and gate_closed is False
                and gate_settled is True
                and 1 <= pre_match_settle_gen <= 3
            ):
                flags |= (pre_match_settle_gen & 0x3) << VIS_FLAG_PRE_MATCH_GEN_SHIFT
            zone_blobs = self._valid_safe_zones(zones)
            planner_state_ok = (mission_state is None) or (mission_state in _GROUND_PLANNER_STATES)
            if not planner_state_ok:
                self._reset_ground_planner_state()
            elif home is not None and self.cfg.ground_planner_enabled:
                plan_res = self._plan_home_ground_approach(
                    home=home,
                    team=team,
                    start_zone=start_zone,
                    carrying_casualty=carrying_casualty,
                    raw_home_err_mrad=home_err,
                    yaw_cdeg=yaw_cdeg,
                    vx_mm_s=vx_mm_s,
                    now_ms=now_ms,
                    blocks=blocks,
                    hazards=hazards,
                    unknowns=unknowns,
                    opponents=opponents,
                    zone_blobs=zone_blobs,
                    ramps=ramps,
                    blackbars=blackbars,
                    aligned_img=aligned_img,
                    floor_wb_cache=floor_wb_cache,
                    zone_inside_cache=zone_inside_cache,
                    build_overlay=build_plan_overlay,
                )
                if plan_res is not None:
                    planned_err, plan_meta, solved_home_bottom_y = plan_res
                    state.home_err_x_mrad = planned_err
                    if solved_home_bottom_y is not None:
                        state.home_bottom_y = solved_home_bottom_y
                    flags |= VIS_FLAG_HOME_PLANNED
                    if home_err < 0:
                        flags |= VIS_FLAG_HOME_RAW_RIGHT
                    self.last_ground_plan = plan_meta
            residuals: List[Blob] = []
            if mission_state == MISSION_DROP_BACKOUT_VERIFY:
                residuals = self._collect_front_residual_blocks(
                    blocks=blocks,
                    hazards=hazards,
                    home=home,
                    zone_blobs=zone_blobs,
                    ramps=ramps,
                    first_green_unlocked=first_green_unlocked,
                    carrying_casualty=carrying_casualty,
                    aligned_img=aligned_img,
                    floor_wb_cache=floor_wb_cache,
                    zone_inside_cache=zone_inside_cache,
                )
                if not residuals:
                    flags |= VIS_FLAG_DROP_CONFIRMED
            if mission_state is not None and mission_state not in _TARGET_LOCK_STATES:
                self._last_target_hint = None
                self._hook_target_latched = False
            prev_hint_before_select = self._last_target_hint
            if residuals:
                self._last_selected_crowded = False
                best = min(
                    residuals,
                    key=lambda b: (
                        abs(self.bearing_mrad(b.cx)),
                        max(0, int(self.cfg.frame_height) - int(b.y2)),
                    ),
                )
            else:
                best = self._select_best_target(
                    blocks,
                    first_green_unlocked,
                    hazards,
                    zone_blobs,
                    ramps,
                    aligned_img=aligned_img,
                    floor_wb_cache=floor_wb_cache,
                    max_materials_per_trip=max_materials_per_trip,
                    unknowns=unknowns,
                    allow_close_cross_class_lock=(mission_state == MISSION_APPROACH_TARGET),
                    zone_inside_cache=zone_inside_cache,
                )
            if best is not None:
                same_locked = bool(
                    prev_hint_before_select is not None
                    and best.label == prev_hint_before_select[0]
                    and math.hypot(best.cx - prev_hint_before_select[1], float(best.y2) - prev_hint_before_select[2])
                    <= _TARGET_LOCK_RADIUS_PX
                )
                if mission_state is None or mission_state in _TARGET_LOCK_STATES:
                    self._last_target_hint = (best.label, float(best.cx), float(best.y2))
                flags |= VIS_FLAG_TARGET_VALID
                state.target_type = _label_to_target_type(best.label)
                hook_context_ok = (
                    (mission_state in _TARGET_LOCK_STATES)
                    and (int(drop_recovery_mode) == 0)
                    and (not residuals)
                )
                if hook_context_ok:
                    need_hook_now = (not first_green_unlocked) or self._last_selected_crowded
                    if need_hook_now:
                        self._hook_target_latched = True
                    elif not (
                        0 < int(pitch_target_us) < 1250
                        and self._hook_target_latched
                        and (same_locked or mission_state == MISSION_APPROACH_TARGET)
                    ):
                        self._hook_target_latched = False
                else:
                    self._hook_target_latched = False
                if self._hook_target_latched:
                    flags |= VIS_FLAG_TARGET_HOOK_NEEDED
                    self.last_target_hook_needed = True
                    aim_x = self._hook_aim_x(best, int(pitch_target_us))
                    shifted_err = self.bearing_mrad(best.cx) - self.bearing_mrad(aim_x)
                    state.target_err_x_mrad = max(-600, min(600, int(shifted_err)))
                else:
                    state.target_err_x_mrad = self.bearing_mrad(best.cx)
                state.target_bottom_y = max(0, min(int(self.cfg.frame_height), int(best.y2)))
                state.confidence = (
                    max(1, min(100, int(round(best.score * 100.0))))
                    if best.score is not None
                    else 90
                )
            elif home is not None:
                self._last_target_hint = None
                self._hook_target_latched = False
                state.confidence = 85
            else:
                self._last_target_hint = None
                self._hook_target_latched = False
                state.confidence = 70

        elif view == CAMERA_VIEW_NEAR:
            self._reset_ground_planner_state()
            self._last_target_hint = None
            corral_roi = self.cfg.near_corral_roi
            sweep_roi = self.cfg.near_sweep_roi
            near_hazards = [b for b in hazards if not self._is_near_blue_mat_cyan_fp(b, zones)]
            green_cnt = 0
            black_cnt = 0
            orange_cnt = 0
            cyan_cnt = 0
            unknown_cnt = 0
            sweep_occupied = False

            for b in blocks:
                if b.in_corral if b.in_corral is not None else _blob_in_roi(b, corral_roi):
                    if b.label == "green":
                        green_cnt += 1
                    elif b.label == "black":
                        black_cnt += 1
                    elif b.label == "orange":
                        orange_cnt += 1
                if not sweep_occupied and (b.in_sweep if b.in_sweep is not None else _blob_in_roi(b, sweep_roi)):
                    sweep_occupied = True

            for b in near_hazards:
                if b.in_corral if b.in_corral is not None else _blob_in_roi(b, corral_roi):
                    cyan_cnt += 1
                if not sweep_occupied and (b.in_sweep if b.in_sweep is not None else _blob_in_roi(b, sweep_roi)):
                    sweep_occupied = True

            for b in unknowns:
                if b.in_corral if b.in_corral is not None else _blob_in_roi(b, corral_roi):
                    unknown_cnt += 1
                if not sweep_occupied and (b.in_sweep if b.in_sweep is not None else _blob_in_roi(b, sweep_roi)):
                    sweep_occupied = True

            state.corral_green_cnt = min(255, green_cnt)
            state.corral_black_cnt = min(255, black_cnt)
            state.corral_orange_cnt = min(255, orange_cnt)
            state.corral_cyan_cnt = min(255, cyan_cnt)
            state.corral_unknown_cnt = min(255, unknown_cnt)

            if cyan_cnt == 0 and unknown_cnt == 0:
                flags |= VIS_FLAG_CORRAL_SAFE
            if not sweep_occupied:
                flags |= VIS_FLAG_SWEEP_CLEAR

            blocking_hazards = self._collect_drop_path_hazards(home, assoc_ramp, near_hazards)
            blocking_conflicts: List[Blob] = []
            if (
                gate_closed is True
                and mission_state == MISSION_DROP_OPEN_AND_PUSH
                and not drop_pushing
            ):
                zone_blobs = self._valid_safe_zones(zones)
                blocking_conflicts = self._collect_front_conflicting_blocks(
                    zone_blobs=zone_blobs,
                    ramps=ramps,
                    blocks=blocks,
                    hazards=near_hazards,
                    first_green_unlocked=first_green_unlocked,
                    carrying_casualty=carrying_casualty,
                    aligned_img=aligned_img,
                    floor_wb_cache=floor_wb_cache,
                    zone_inside_cache=zone_inside_cache,
                )
            if not blocking_hazards and not blocking_conflicts:
                flags |= VIS_FLAG_DROP_PATH_CLEAR
            else:
                blockers = blocking_hazards + blocking_conflicts
                mean_cx = sum(b.cx for b in blockers) / float(len(blockers))
                state.target_err_x_mrad = self.bearing_mrad(mean_cx)

            if gate_closed is True and gate_settled is True and 1 <= gate_settle_gen <= 3:
                flags |= (gate_settle_gen & 0x3) << VIS_FLAG_SETTLE_GEN_SHIFT

            state.confidence = 92

        state.flags = flags
        return state
