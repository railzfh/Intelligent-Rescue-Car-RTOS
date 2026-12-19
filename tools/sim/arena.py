"""2D official 3000x3000 mm rescue arena, rigid-body corral/block physics, and rule auditor."""
from __future__ import annotations

from dataclasses import dataclass, field
import math
import random
from typing import Dict, List, Optional, Sequence, Tuple

from maixcam.protocol import TEAM_BLUE, TEAM_RED

from .config import DisturbanceProfile, RobotGeometry, ScenarioConfig

ARENA_SIZE_MM = 3000.0


@dataclass(frozen=True)
class Rect2D:
    x1: float
    y1: float
    x2: float
    y2: float

    @property
    def cx(self) -> float:
        return 0.5 * (self.x1 + self.x2)

    @property
    def cy(self) -> float:
        return 0.5 * (self.y1 + self.y2)

    @property
    def w(self) -> float:
        return self.x2 - self.x1

    @property
    def h(self) -> float:
        return self.y2 - self.y1

    def contains_point(self, x: float, y: float, margin: float = 0.0) -> bool:
        return (self.x1 + margin) <= x <= (self.x2 - margin) and (self.y1 + margin) <= y <= (self.y2 - margin)

    def intersects_circle(self, x: float, y: float, r: float) -> bool:
        nx = max(self.x1, min(self.x2, x))
        ny = max(self.y1, min(self.y2, y))
        return (x - nx) ** 2 + (y - ny) ** 2 <= r * r


# Official Figure 6-8 arena layout (mm):
# North (y = 3000): RED safe zone; South (y = 0): BLUE safe zone.
# Inner mat: 600 x 300 mm; outer purple ramp frame: 660 x 360 mm; 20 mm black divider at x = 1500.
RED_ZONE_OUTER = Rect2D(1170.0, 2640.0, 1830.0, 3000.0)
RED_ZONE_INNER = Rect2D(1200.0, 2670.0, 1800.0, 2970.0)
RED_ZONE_DIVIDER = Rect2D(1490.0, 2670.0, 1510.0, 2970.0)
RED_ZONE_MATERIAL = Rect2D(1200.0, 2670.0, 1490.0, 2970.0)  # Left half facing North
RED_ZONE_CASUALTY = Rect2D(1510.0, 2670.0, 1800.0, 2970.0)  # Right half facing North
RED_RAMP_FRONT = Rect2D(1170.0, 2640.0, 1830.0, 2670.0)

BLUE_ZONE_OUTER = Rect2D(1170.0, 0.0, 1830.0, 360.0)
BLUE_ZONE_INNER = Rect2D(1200.0, 30.0, 1800.0, 330.0)
BLUE_ZONE_DIVIDER = Rect2D(1490.0, 30.0, 1510.0, 330.0)
BLUE_ZONE_MATERIAL = Rect2D(1510.0, 30.0, 1800.0, 330.0)  # Left half facing South
BLUE_ZONE_CASUALTY = Rect2D(1200.0, 30.0, 1490.0, 330.0)  # Right half facing South
BLUE_RAMP_FRONT = Rect2D(1170.0, 330.0, 1830.0, 360.0)

START_ZONES: Dict[int, Rect2D] = {
    1: Rect2D(0.0, 2700.0, 300.0, 3000.0),      # Z1: NW, near Red
    2: Rect2D(2700.0, 2700.0, 3000.0, 3000.0),  # Z2: NE, near Red
    3: Rect2D(0.0, 0.0, 300.0, 300.0),          # Z3: SW, near Blue
    4: Rect2D(2700.0, 0.0, 3000.0, 300.0),      # Z4: SE, near Blue
}


def build_speed_bumps() -> List[Rect2D]:
    """3 strips (300 x 60 mm, 50 mm gap) on each arena-facing side of Z1..Z4."""
    bumps: List[Rect2D] = []
    # Offsets from 300 mm zone edge: [0..60], [110..170], [220..280]
    offsets = (0.0, 110.0, 220.0)
    bar_w = 60.0
    # Z1 (NW): South edge (x in [0,300], y going down from 2700) & East edge (y in [2700,3000], x going right from 300)
    for d in offsets:
        bumps.append(Rect2D(0.0, 2700.0 - d - bar_w, 300.0, 2700.0 - d))
        bumps.append(Rect2D(300.0 + d, 2700.0, 300.0 + d + bar_w, 3000.0))
    # Z2 (NE)
    for d in offsets:
        bumps.append(Rect2D(2700.0, 2700.0 - d - bar_w, 3000.0, 2700.0 - d))
        bumps.append(Rect2D(2700.0 - d - bar_w, 2700.0, 2700.0 - d, 3000.0))
    # Z3 (SW)
    for d in offsets:
        bumps.append(Rect2D(0.0, 300.0 + d, 300.0, 300.0 + d + bar_w))
        bumps.append(Rect2D(300.0 + d, 0.0, 300.0 + d + bar_w, 300.0))
    # Z4 (SE)
    for d in offsets:
        bumps.append(Rect2D(2700.0, 300.0 + d, 3000.0, 300.0 + d + bar_w))
        bumps.append(Rect2D(2700.0 - d - bar_w, 0.0, 2700.0 - d, 300.0))
    return bumps


SPEED_BUMPS: Tuple[Rect2D, ...] = tuple(build_speed_bumps())


@dataclass
class Block:
    block_id: int
    label: str  # green, black, orange, cyan
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    radius: float = 25.0  # half-size (25 mm -> 50x50 mm square block)
    phi: float = 0.0  # orientation in world frame (radians)
    omega: float = 0.0  # angular velocity (rad/s)
    last_touched_by: str = "none"  # "none", "ego", or "opponent" (fair referee attribution)


@dataclass
class RobotPose:
    x: float
    y: float
    theta: float  # radians, 0=+x (East), +pi/2=+y (North), +omega=CCW (left)
    vx_mps: float = 0.0
    omega_rad_s: float = 0.0


@dataclass
class OpponentRobot:
    active: bool = False
    x: float = 1500.0
    y: float = 1500.0
    theta: float = 0.0
    radius: float = 125.0
    speed_mm_s: float = 160.0
    mode: str = "patrol"
    shape: str = "box"  # box, wedge, wide_plow
    opp_is_red: bool = False
    waypoints: List[Tuple[float, float]] = field(default_factory=list)
    wp_idx: int = 0
    ai_phase: int = 0
    ai_timer_s: float = 0.0
    target_xy: Tuple[float, float] = (1500.0, 1500.0)
    target_block_id: int = -1
    first_green_done: bool = False
    blitz_done: bool = False
    stuck_style: str = "twitch"  # "twitch" (oscillate/stall) or "spin" (lost-vision circle)
    anchor_xy: Tuple[float, float] = (1500.0, 1500.0)

    def local_polygon(self) -> Tuple[Tuple[float, float], ...]:
        """CCW vertices in opponent local frame (used for both 2D SAT physics and visualizer)."""
        if self.shape == "wedge":
            # Sharp 45-deg V-nose snowplow wedge (splits dense 20-block clusters left & right).
            return (
                (-105.0, -100.0),
                (65.0, -110.0),
                (175.0, 0.0),
                (65.0, 110.0),
                (-105.0, 100.0),
            )
        if self.shape == "wide_plow":
            # Wide 290 mm front bulldozer plow bar + chassis hull.
            return (
                (-105.0, -105.0),
                (95.0, -105.0),
                (95.0, -145.0),
                (150.0, -145.0),
                (150.0, 145.0),
                (95.0, 145.0),
                (95.0, 105.0),
                (-105.0, 105.0),
            )
        return (
            (-110.0, -110.0),
            (115.0, -110.0),
            (115.0, 110.0),
            (-110.0, 110.0),
        )

    def local_collision_boxes(self) -> Tuple[Tuple[float, float, float, float], ...]:
        """Axis-aligned local boxes for box/wide_plow shapes (wedge uses exact convex polygon SAT)."""
        if self.shape == "wide_plow":
            return (
                (-105.0, -105.0, 95.0, 105.0),
                (95.0, -145.0, 150.0, 145.0),
            )
        return ((-110.0, -110.0, 115.0, 110.0),)


@dataclass
class RuleViolation:
    time_ms: int
    code: str
    detail: str
    severity: str = "hard"  # hard (DQ/red-line) or warn


@dataclass
class RefereeSnapshot:
    true_score: int
    first_green_legal: bool
    scored_green: int
    scored_black: int
    scored_orange: int
    wrong_half_blocks: int
    stranded_on_ramp: int
    cyan_in_zone: int
    blocks_in_opp_zone: int
    violations: List[RuleViolation]
    first_green_time_ms: Optional[int]


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _square_corners(
    cx: float, cy: float, h: float, c: float, s: float
) -> Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float], Tuple[float, float]]:
    hc = h * c
    hs = h * s
    return (
        (cx - hc + hs, cy - hs - hc),
        (cx + hc + hs, cy + hs - hc),
        (cx + hc - hs, cy + hs + hc),
        (cx - hc - hs, cy - hs + hc),
    )


def _resolve_square_vs_local_aabb(
    lx: float,
    ly: float,
    h: float,
    lphi: float,
    bx1: float,
    by1: float,
    bx2: float,
    by2: float,
) -> Tuple[float, float, float, bool]:
    """2D SAT + rigid-body contact resolution for an oriented square vs axis-aligned wall/hook box.

    Returns (new_lx, new_ly, new_lphi, hit). Uses exact uniform-square inertia I = (2/3) * h^2
    so off-center pushes (e.g. 20 mm front-left hook) produce realistic torque and slip/lock behavior.
    """
    c = math.cos(lphi)
    s = math.sin(lphi)
    ac = abs(c)
    as_ = abs(s)
    sh = h * (ac + as_)

    bcx = 0.5 * (bx1 + bx2)
    bcy = 0.5 * (by1 + by2)
    bhx = 0.5 * (bx2 - bx1)
    bhy = 0.5 * (by2 - by1)

    dx = lx - bcx
    dy = ly - bcy

    # Fast AABB pre-reject before testing rotated axes.
    pen_x = bhx + sh - abs(dx)
    if pen_x <= 0.0:
        return lx, ly, lphi, False
    pen_y = bhy + sh - abs(dy)
    if pen_y <= 0.0:
        return lx, ly, lphi, False

    pen_u = (bhx * ac + bhy * as_) + h - abs(dx * c + dy * s)
    if pen_u <= 0.0:
        return lx, ly, lphi, False
    pen_v = (bhx * as_ + bhy * ac) + h - abs(-dx * s + dy * c)
    if pen_v <= 0.0:
        return lx, ly, lphi, False

    # Select minimum-penetration axis (tiny preference for flat wall faces on near-ties).
    best_pen = pen_x
    axis_id = 0
    if pen_y < best_pen:
        best_pen = pen_y
        axis_id = 1
    if pen_u + 1e-4 < best_pen:
        best_pen = pen_u
        axis_id = 2
    if pen_v + 1e-4 < best_pen:
        best_pen = pen_v
        axis_id = 3

    if axis_id == 0:
        nx = 1.0 if dx >= 0.0 else -1.0
        ny = 0.0
    elif axis_id == 1:
        nx = 0.0
        ny = 1.0 if dy >= 0.0 else -1.0
    elif axis_id == 2:
        sgn = 1.0 if (dx * c + dy * s) >= 0.0 else -1.0
        nx, ny = sgn * c, sgn * s
    else:
        sgn = 1.0 if (-dx * s + dy * c) >= 0.0 else -1.0
        nx, ny = -sgn * s, sgn * c

    # Compute physical contact point (cx, cy) by clipping incident edge onto reference face.
    tol = 1.5
    if axis_id == 0:
        x_face = bx2 if nx > 0.0 else bx1
        sq_pts = _square_corners(lx, ly, h, c, s)
        depths = [-(px * nx) for px, _ in sq_pts]
        max_d = max(depths)
        ys = [sq_pts[i][1] for i in range(4) if depths[i] >= max_d - tol]
        lo = max(by1, min(ys))
        hi = min(by2, max(ys))
        cy = 0.5 * (lo + hi) if hi >= lo else _clamp(0.5 * (min(ys) + max(ys)), by1, by2)
        cx = x_face
    elif axis_id == 1:
        y_face = by2 if ny > 0.0 else by1
        sq_pts = _square_corners(lx, ly, h, c, s)
        depths = [-(py * ny) for _, py in sq_pts]
        max_d = max(depths)
        xs = [sq_pts[i][0] for i in range(4) if depths[i] >= max_d - tol]
        lo = max(bx1, min(xs))
        hi = min(bx2, max(xs))
        cx = 0.5 * (lo + hi) if hi >= lo else _clamp(0.5 * (min(xs) + max(xs)), bx1, bx2)
        cy = y_face
    else:
        # Box corner(s) penetrating a flat face of the square: project deepest AABB corner(s).
        box_pts = ((bx1, by1), (bx2, by1), (bx2, by2), (bx1, by2))
        projs = [px * nx + py * ny for px, py in box_pts]
        max_p = max(projs)
        tx, ty = -ny, nx
        t_vals = [
            (box_pts[i][0] - lx) * tx + (box_pts[i][1] - ly) * ty
            for i in range(4)
            if projs[i] >= max_p - tol
        ]
        lo = max(-h, min(t_vals))
        hi = min(h, max(t_vals))
        t_mid = 0.5 * (lo + hi) if hi >= lo else _clamp(0.5 * (min(t_vals) + max(t_vals)), -h, h)
        cx = lx - h * nx + t_mid * tx
        cy = ly - h * ny + t_mid * ty

    # Rigid-body positional + angular separation (mass m = 1, uniform square inertia I = (2/3) h^2).
    inertia = (2.0 / 3.0) * h * h
    rx = cx - lx
    ry = cy - ly
    r_cross_n = rx * ny - ry * nx
    lam = best_pen / (1.0 + (r_cross_n * r_cross_n) / inertia)
    return lx + lam * nx, ly + lam * ny, _wrap_angle(lphi + lam * r_cross_n / inertia), True


def _resolve_square_vs_convex_poly(
    lx: float,
    ly: float,
    h: float,
    lphi: float,
    poly_ccw: Sequence[Tuple[float, float]],
) -> Tuple[float, float, float, bool]:
    """2D SAT + rigid-body separation for an oriented square vs a CCW convex polygon (e.g. sharp wedge)."""
    c = math.cos(lphi)
    s = math.sin(lphi)
    sq_pts = _square_corners(lx, ly, h, c, s)

    # Candidate separating axes: 2 square axes + outward normals of each convex polygon edge.
    axes: List[Tuple[float, float]] = [(c, s), (-s, c)]
    n_v = len(poly_ccw)
    for i in range(n_v):
        x1, y1 = poly_ccw[i]
        x2, y2 = poly_ccw[(i + 1) % n_v]
        ex, ey = x2 - x1, y2 - y1
        elen = math.hypot(ex, ey)
        if elen > 1e-6:
            # Outward normal for CCW polygon edge (ex, ey) is (ey, -ex).
            axes.append((ey / elen, -ex / elen))

    best_pen = float("inf")
    best_nx, best_ny = 1.0, 0.0
    for ax, ay in axes:
        p_min = min(px * ax + py * ay for px, py in poly_ccw)
        p_max = max(px * ax + py * ay for px, py in poly_ccw)
        s_min = min(qx * ax + qy * ay for qx, qy in sq_pts)
        s_max = max(qx * ax + qy * ay for qx, qy in sq_pts)
        overlap = min(p_max, s_max) - max(p_min, s_min)
        if overlap <= 0.0:
            return lx, ly, lphi, False
        if overlap < best_pen:
            best_pen = overlap
            best_nx, best_ny = ax, ay

    # Orient normal from polygon center toward square center.
    pcx = sum(p[0] for p in poly_ccw) / float(n_v)
    pcy = sum(p[1] for p in poly_ccw) / float(n_v)
    if (lx - pcx) * best_nx + (ly - pcy) * best_ny < 0.0:
        best_nx, best_ny = -best_nx, -best_ny

    # Contact point from deepest penetrating square corner(s) along (-best_nx, -best_ny).
    depths = [-(qx * best_nx + qy * best_ny) for qx, qy in sq_pts]
    max_d = max(depths)
    hit_pts = [sq_pts[i] for i in range(4) if depths[i] >= max_d - 2.0]
    cx = sum(p[0] for p in hit_pts) / float(len(hit_pts))
    cy = sum(p[1] for p in hit_pts) / float(len(hit_pts))

    inertia = (2.0 / 3.0) * h * h
    r_cross_n = (cx - lx) * best_ny - (cy - ly) * best_nx
    lam = best_pen / (1.0 + (r_cross_n * r_cross_n) / inertia)
    return lx + lam * best_nx, ly + lam * best_ny, _wrap_angle(lphi + lam * r_cross_n / inertia), True


def _resolve_square_vs_square(a: Block, b: Block) -> bool:
    """2D SAT + rigid-body separation for two 50x50 mm oriented square blocks."""
    ha = a.radius
    hb = b.radius
    bound = 1.42 * (ha + hb)
    dx = b.x - a.x
    if dx >= bound or dx <= -bound:
        return False
    dy = b.y - a.y
    if dy >= bound or dy <= -bound:
        return False

    ca, sa = math.cos(a.phi), math.sin(a.phi)
    cb, sb = math.cos(b.phi), math.sin(b.phi)
    # Cosine/sine of relative angle (b.phi - a.phi)
    cr = ca * cb + sa * sb
    sr = abs(ca * sb - sa * cb)
    acr = abs(cr)

    # 4 candidate axes: a's u, a's v, b's u, b's v.
    p0 = ha + hb * (acr + sr) - abs(dx * ca + dy * sa)
    if p0 <= 0.0:
        return False
    p1 = ha + hb * (sr + acr) - abs(-dx * sa + dy * ca)
    if p1 <= 0.0:
        return False
    p2 = hb + ha * (acr + sr) - abs(dx * cb + dy * sb)
    if p2 <= 0.0:
        return False
    p3 = hb + ha * (sr + acr) - abs(-dx * sb + dy * cb)
    if p3 <= 0.0:
        return False

    best_pen = p0
    axis_id = 0
    if p1 < best_pen:
        best_pen = p1
        axis_id = 1
    if p2 < best_pen:
        best_pen = p2
        axis_id = 2
    if p3 < best_pen:
        best_pen = p3
        axis_id = 3

    if axis_id == 0:
        nx, ny = ca, sa
    elif axis_id == 1:
        nx, ny = -sa, ca
    elif axis_id == 2:
        nx, ny = cb, sb
    else:
        nx, ny = -sb, cb

    if dx * nx + dy * ny < 0.0:
        nx, ny = -nx, -ny

    # Contact point from deepest corner(s) of incident square clipped to reference face.
    tol = 1.5
    tx, ty = -ny, nx
    if axis_id in (0, 1):
        # Reference face belongs to A; find deepest corners of B along (-nx, -ny).
        pts = _square_corners(b.x, b.y, hb, cb, sb)
        depths = [-(px * nx + py * ny) for px, py in pts]
        max_d = max(depths)
        t_vals = [(pts[i][0] - a.x) * tx + (pts[i][1] - a.y) * ty for i in range(4) if depths[i] >= max_d - tol]
        lo = max(-ha, min(t_vals))
        hi = min(ha, max(t_vals))
        t_mid = 0.5 * (lo + hi) if hi >= lo else _clamp(0.5 * (min(t_vals) + max(t_vals)), -ha, ha)
        cx = a.x + ha * nx + t_mid * tx
        cy = a.y + ha * ny + t_mid * ty
    else:
        # Reference face belongs to B; find deepest corners of A along (+nx, +ny).
        pts = _square_corners(a.x, a.y, ha, ca, sa)
        depths = [px * nx + py * ny for px, py in pts]
        max_d = max(depths)
        t_vals = [(pts[i][0] - b.x) * tx + (pts[i][1] - b.y) * ty for i in range(4) if depths[i] >= max_d - tol]
        lo = max(-hb, min(t_vals))
        hi = min(hb, max(t_vals))
        t_mid = 0.5 * (lo + hi) if hi >= lo else _clamp(0.5 * (min(t_vals) + max(t_vals)), -hb, hb)
        cx = b.x - hb * nx + t_mid * tx
        cy = b.y - hb * ny + t_mid * ty

    inertia_a = (2.0 / 3.0) * ha * ha
    inertia_b = (2.0 / 3.0) * hb * hb
    ra_cn = (cx - a.x) * ny - (cy - a.y) * nx
    rb_cn = (cx - b.x) * ny - (cy - b.y) * nx
    lam = best_pen / (2.0 + (ra_cn * ra_cn) / inertia_a + (rb_cn * rb_cn) / inertia_b)

    a.x -= lam * nx
    a.y -= lam * ny
    a.phi = _wrap_angle(a.phi - lam * ra_cn / inertia_a)
    b.x += lam * nx
    b.y += lam * ny
    b.phi = _wrap_angle(b.phi + lam * rb_cn / inertia_b)
    return True


def create_block_layout(
    layout: str,
    block_size_mm: float,
    rng: random.Random,
    jitter_mm: float = 0.0,
) -> List[Block]:
    """Generate official or diagnostic block layouts on the 3000x3000 mm arena."""
    r = 0.5 * block_size_mm
    step = block_size_mm + 2.0  # tightly touching with 2 mm tolerance
    cx, cy = 1500.0, 1500.0
    raw: List[Tuple[str, float, float]] = []

    if layout == "phase1_greens":
        # 6 accessible green blocks in the central arena (mirrors Phase 1 real-car testing).
        coords = [
            (-180.0, 120.0),
            (0.0, 180.0),
            (180.0, 120.0),
            (-180.0, -120.0),
            (0.0, -180.0),
            (180.0, -120.0),
        ]
        for dx, dy in coords:
            raw.append(("green", cx + dx, cy + dy))

    elif layout == "cyan_trap":
        # Stress layout: green & high-value blocks flanked closely by cyan hazards.
        rows = [
            ("cyan", -1.2, 1.0),
            ("green", 0.0, 1.0),
            ("cyan", 1.2, 1.0),
            ("orange", -1.2, 0.0),
            ("green", 0.0, 0.0),
            ("black", 1.2, 0.0),
            ("cyan", -1.2, -1.0),
            ("green", 0.0, -1.0),
            ("cyan", 1.2, -1.0),
            ("green", -3.0, 2.2),
            ("green", 3.0, -2.2),
            ("orange", 2.8, 2.0),
        ]
        for lbl, gx, gy in rows:
            raw.append((lbl, cx + gx * step * 1.15, cy + gy * step * 1.15))

    elif layout == "scattered_midgame":
        # 20 blocks dispersed across a 1200x1000 mm central field (mid-match after collisions).
        labels = ["green"] * 8 + ["black"] * 4 + ["orange"] * 4 + ["cyan"] * 4
        rng.shuffle(labels)
        placed: List[Tuple[float, float]] = []
        for lbl in labels:
            for _ in range(200):
                px = cx + rng.uniform(-650.0, 650.0)
                py = cy + rng.uniform(-550.0, 550.0)
                if all(math.hypot(px - ox, py - oy) >= block_size_mm * 1.45 for ox, oy in placed):
                    placed.append((px, py))
                    raw.append((lbl, px, py))
                    break

    else:
        # Official 20-block tightly packed symmetric center cluster:
        # Inner 4x2 = 8 green; outer 12 tightly touching = 4 black, 4 cyan, 4 orange.
        # Symmetric North/South and East/West so Red and Blue face identical difficulty.
        grid = [
            # Row y = +1.5 (North outer: 4 blocks)
            (-1.5, 1.5, "orange"),
            (-0.5, 1.5, "black"),
            (0.5, 1.5, "cyan"),
            (1.5, 1.5, "orange"),
            # Row y = +0.5 (Upper core: cyan, 4 green, black)
            (-2.5, 0.5, "cyan"),
            (-1.5, 0.5, "green"),
            (-0.5, 0.5, "green"),
            (0.5, 0.5, "green"),
            (1.5, 0.5, "green"),
            (2.5, 0.5, "black"),
            # Row y = -0.5 (Lower core: black, 4 green, cyan)
            (-2.5, -0.5, "black"),
            (-1.5, -0.5, "green"),
            (-0.5, -0.5, "green"),
            (0.5, -0.5, "green"),
            (1.5, -0.5, "green"),
            (2.5, -0.5, "cyan"),
            # Row y = -1.5 (South outer: 4 blocks)
            (-1.5, -1.5, "orange"),
            (-0.5, -1.5, "cyan"),
            (0.5, -1.5, "black"),
            (1.5, -1.5, "orange"),
        ]
        for gx, gy, lbl in grid:
            raw.append((lbl, cx + gx * step, cy + gy * step))

    blocks: List[Block] = []
    for idx, (lbl, x, y) in enumerate(raw):
        jx = rng.uniform(-jitter_mm, jitter_mm) if jitter_mm > 0.0 else 0.0
        jy = rng.uniform(-jitter_mm, jitter_mm) if jitter_mm > 0.0 else 0.0
        blocks.append(
            Block(
                block_id=idx,
                label=lbl,
                x=_clamp(x + jx, r + 20.0, ARENA_SIZE_MM - r - 20.0),
                y=_clamp(y + jy, r + 20.0, ARENA_SIZE_MM - r - 20.0),
                radius=r,
            )
        )

    # Separate any jitter-induced overlaps before match starts.
    for _ in range(12):
        for i in range(len(blocks)):
            for j in range(i + 1, len(blocks)):
                a, b = blocks[i], blocks[j]
                dx, dy = b.x - a.x, b.y - a.y
                min_d = a.radius + b.radius + 1.0
                d = math.hypot(dx, dy)
                if d < min_d:
                    nx, ny = (dx / d, dy / d) if d > 1e-6 else (1.0, 0.0)
                    push = 0.5 * (min_d - d)
                    a.x -= nx * push
                    a.y -= ny * push
                    b.x += nx * push
                    b.y += ny * push
    return blocks


def initial_robot_pose(scenario: ScenarioConfig, rng: random.Random) -> RobotPose:
    zone = START_ZONES[scenario.start_zone]
    cx, cy = zone.cx, zone.cy
    if scenario.start_heading_mode == "center":
        base_theta = math.atan2(1500.0 - cy, 1500.0 - cx)
    elif scenario.start_heading_mode == "side":
        # Along North/South wall toward safe zone corridor.
        base_theta = 0.0 if scenario.start_zone in (1, 3) else math.pi
    else:
        # Depth launch per rescue-architecture.md: Z1/Z2 face South, Z3/Z4 face North.
        base_theta = -0.5 * math.pi if scenario.start_zone in (1, 2) else 0.5 * math.pi

    noise_deg = scenario.resolved_profile().start_yaw_noise_deg
    theta = _wrap_angle(base_theta + math.radians(rng.uniform(-noise_deg, noise_deg)))
    return RobotPose(x=cx, y=cy, theta=theta)


def create_opponent(scenario: ScenarioConfig) -> OpponentRobot:
    prof = scenario.resolved_profile()
    mode = prof.opponent_mode
    if mode == "none":
        return OpponentRobot(active=False)

    # Start opponent in opposite corner.
    opp_zone = {1: 4, 2: 3, 3: 2, 4: 1}[scenario.start_zone]
    z = START_ZONES[opp_zone]
    opp_is_red = scenario.team != TEAM_RED
    shape = prof.opponent_shape

    speed = 160.0
    radius = 125.0
    wps: List[Tuple[float, float]] = []
    opp_rng = random.Random(scenario.seed ^ 0x51C0DE)
    stuck_style = "twitch"
    anchor_xy = (1500.0, 1500.0)
    if mode == "wedge_rammer":
        shape = "wedge"
        speed = 380.0  # Fast ~0.38 m/s sharp-nose opening blitz, then switches to normal 1v1 scoring!
        radius = 135.0
        # Single opening blitz straight through center cluster (1500, 1500) + 260 mm overshoot.
        dx, dy = 1500.0 - z.cx, 1500.0 - z.cy
        d = max(1.0, math.hypot(dx, dy))
        tx = _clamp(1500.0 + (dx / d) * 260.0, 400.0, 2600.0)
        ty = _clamp(1500.0 + (dy / d) * 260.0, 450.0, 2550.0)
        wps = [(tx, ty)]
    elif mode == "wide_plow":
        shape = "wide_plow"
        speed = 250.0
        radius = 150.0
        wps = [(1500.0, 1500.0)]
    elif mode == "collector":
        speed = 270.0
        radius = 125.0
        wps = [(1500.0, 1500.0)]
    elif mode == "stuck_mid":
        # Poorly-coded 1v1 opponent: drives into midfield cluster then stalls/twitches or spins forever.
        shape = "box"
        speed = 200.0
        radius = 125.0
        ax = 1500.0 + opp_rng.uniform(-210.0, 210.0)
        ay = 1500.0 + opp_rng.uniform(-210.0, 210.0)
        anchor_xy = (ax, ay)
        stuck_style = "twitch" if (scenario.seed % 2 == 0) else "spin"
        wps = [anchor_xy]
    elif mode == "zone_harasser":
        speed = 230.0
        radius = 125.0
        own_y = 2280.0 if scenario.team == TEAM_RED else 720.0
        wps = [(1100.0, own_y), (1900.0, own_y), (1500.0, 1650.0 if scenario.team == TEAM_RED else 1350.0)]
    elif mode == "zone_blocker":
        own_y = 2350.0 if scenario.team == TEAM_RED else 650.0
        wps = [(1150.0, own_y), (1850.0, own_y), (1500.0, 1500.0)]
    elif mode == "aggressive":
        wps = [
            (1500.0, 1500.0),
            (1200.0, 1800.0),
            (1800.0, 1800.0),
            (1800.0, 1200.0),
            (1200.0, 1200.0),
        ]
    else:
        # Patrol around central cluster and across midfield.
        wps = [
            (1500.0, 1950.0),
            (1950.0, 1500.0),
            (1500.0, 1050.0),
            (1050.0, 1500.0),
        ]
    return OpponentRobot(
        active=True,
        x=z.cx,
        y=z.cy,
        theta=math.atan2(wps[0][1] - z.cy, wps[0][0] - z.cx),
        radius=radius,
        speed_mm_s=speed,
        mode=mode,
        shape=shape,
        opp_is_red=opp_is_red,
        waypoints=wps,
        target_xy=wps[0],
        stuck_style=stuck_style,
        anchor_xy=anchor_xy,
    )


class MatchReferee:
    """Ground-truth competition rule auditor independent of firmware claims."""

    def __init__(self, team: int) -> None:
        self.team = team
        self.own_outer = RED_ZONE_OUTER if team == TEAM_RED else BLUE_ZONE_OUTER
        self.own_inner = RED_ZONE_INNER if team == TEAM_RED else BLUE_ZONE_INNER
        self.own_mat = RED_ZONE_MATERIAL if team == TEAM_RED else BLUE_ZONE_MATERIAL
        self.own_cas = RED_ZONE_CASUALTY if team == TEAM_RED else BLUE_ZONE_CASUALTY
        self.opp_outer = BLUE_ZONE_OUTER if team == TEAM_RED else RED_ZONE_OUTER
        self.opp_inner = BLUE_ZONE_INNER if team == TEAM_RED else RED_ZONE_INNER

        self.violations: List[RuleViolation] = []
        self._seen_violation_keys: set[str] = set()
        self._blocks_in_own_zone: set[int] = set()
        self.first_green_legal: bool = False
        self.first_green_time_ms: Optional[int] = None
        self._first_delivery_checked: bool = False
        self._last_opp_collision_ms: int = -10000

    def _add_violation(self, time_ms: int, code: str, key: str, detail: str, severity: str = "hard") -> None:
        if key in self._seen_violation_keys:
            return
        self._seen_violation_keys.add(key)
        self.violations.append(RuleViolation(time_ms=time_ms, code=code, detail=detail, severity=severity))

    def _block_zone_status(self, b: Block) -> str:
        """Return own_mat, own_cas, own_divider, own_ramp, opp_zone, or field."""
        # Full-entry check inside inner safe-zone mat (block center past ramp crest by radius*0.6).
        inset_y = b.radius * 0.6
        if self.team == TEAM_RED:
            fully_in_own = (
                self.own_inner.x1 <= b.x <= self.own_inner.x2
                and (self.own_inner.y1 + inset_y) <= b.y <= self.own_inner.y2
            )
            if fully_in_own:
                if b.x <= RED_ZONE_DIVIDER.x1:
                    return "own_mat"
                if b.x >= RED_ZONE_DIVIDER.x2:
                    return "own_cas"
                return "own_divider"
        else:
            fully_in_own = (
                self.own_inner.x1 <= b.x <= self.own_inner.x2
                and self.own_inner.y1 <= b.y <= (self.own_inner.y2 - inset_y)
            )
            if fully_in_own:
                if b.x >= BLUE_ZONE_DIVIDER.x2:
                    return "own_mat"
                if b.x <= BLUE_ZONE_DIVIDER.x1:
                    return "own_cas"
                return "own_divider"

        if self.own_outer.contains_point(b.x, b.y):
            return "own_ramp"
        if self.opp_outer.contains_point(b.x, b.y):
            return "opp_zone"
        return "field"

    def update(
        self,
        now_ms: int,
        robot: RobotPose,
        blocks: Sequence[Block],
        opponent_collided: bool,
    ) -> None:
        if self.opp_inner.contains_point(robot.x, robot.y):
            self._add_violation(
                now_ms,
                "ROBOT_IN_OPP_ZONE",
                "robot_in_opp_zone",
                f"Robot entered opponent safe zone at ({robot.x:.0f}, {robot.y:.0f})",
            )
        if opponent_collided and (now_ms - self._last_opp_collision_ms) >= 1500:
            self._last_opp_collision_ms = now_ms
            self._add_violation(
                now_ms,
                "OPPONENT_COLLISION",
                f"opp_col_{now_ms // 1500}",
                f"Robot collided with opponent at ({robot.x:.0f}, {robot.y:.0f})",
                severity="warn",
            )

        newly_entered: List[Tuple[Block, str]] = []
        for b in blocks:
            st = self._block_zone_status(b)
            if st in ("own_mat", "own_cas", "own_divider"):
                if b.last_touched_by == "opponent":
                    continue
                if b.label == "cyan":
                    self._add_violation(
                        now_ms,
                        "CYAN_IN_SAFE_ZONE",
                        f"cyan_own_{b.block_id}",
                        f"Cyan hazard #{b.block_id} entered own safe zone ({st})",
                    )
                if b.block_id not in self._blocks_in_own_zone:
                    self._blocks_in_own_zone.add(b.block_id)
                    newly_entered.append((b, st))
                if b.label in ("green", "black") and st == "own_cas":
                    self._add_violation(
                        now_ms,
                        "WRONG_HALF",
                        f"wrong_half_{b.block_id}",
                        f"{b.label} block #{b.block_id} placed in casualty half",
                    )
                elif b.label == "orange" and st == "own_mat":
                    self._add_violation(
                        now_ms,
                        "WRONG_HALF",
                        f"wrong_half_{b.block_id}",
                        f"orange casualty #{b.block_id} placed in material half",
                    )
            elif st == "opp_zone":
                if b.last_touched_by != "opponent":
                    if b.label == "cyan":
                        self._add_violation(
                            now_ms,
                            "CYAN_IN_SAFE_ZONE",
                            f"cyan_opp_{b.block_id}",
                            f"Cyan hazard #{b.block_id} pushed into opponent safe zone",
                        )
                    else:
                        self._add_violation(
                            now_ms,
                            "BLOCK_IN_OPP_ZONE",
                            f"opp_blk_{b.block_id}",
                            f"{b.label} block #{b.block_id} pushed into opponent safe zone",
                            severity="warn",
                        )

        if newly_entered and not self._first_delivery_checked:
            self._first_delivery_checked = True
            if len(newly_entered) == 1 and newly_entered[0][0].label == "green" and newly_entered[0][1] == "own_mat":
                self.first_green_legal = True
                self.first_green_time_ms = now_ms
            else:
                desc = ", ".join(f"{b.label}@{st}" for b, st in newly_entered)
                self._add_violation(
                    now_ms,
                    "FIRST_GREEN_VIOLATION",
                    "first_green_violation",
                    f"First safe-zone entry was not single green in material half: {desc}",
                )

    def snapshot(self, blocks: Sequence[Block]) -> RefereeSnapshot:
        scored_g = 0
        scored_b = 0
        scored_o = 0
        wrong_half = 0
        on_ramp = 0
        cyan_in = 0
        opp_in = 0
        for b in blocks:
            st = self._block_zone_status(b)
            if st in ("own_mat", "own_cas", "own_divider", "own_ramp") and b.last_touched_by == "opponent":
                continue
            if st == "own_mat":
                if b.label == "green":
                    scored_g += 1
                elif b.label == "black":
                    scored_b += 1
                elif b.label == "orange":
                    wrong_half += 1
                elif b.label == "cyan":
                    cyan_in += 1
            elif st == "own_cas":
                if b.label == "orange":
                    scored_o += 1
                elif b.label in ("green", "black"):
                    wrong_half += 1
                elif b.label == "cyan":
                    cyan_in += 1
            elif st == "own_divider":
                if b.label == "cyan":
                    cyan_in += 1
                else:
                    wrong_half += 1
            elif st == "own_ramp":
                on_ramp += 1
            elif st == "opp_zone":
                if b.last_touched_by != "opponent":
                    if b.label == "cyan":
                        cyan_in += 1
                    else:
                        opp_in += 1

        score = 5 * scored_g + 10 * scored_b + 15 * scored_o if self.first_green_legal else 0
        return RefereeSnapshot(
            true_score=score,
            first_green_legal=self.first_green_legal,
            scored_green=scored_g,
            scored_black=scored_b,
            scored_orange=scored_o,
            wrong_half_blocks=wrong_half,
            stranded_on_ramp=on_ramp,
            cyan_in_zone=cyan_in,
            blocks_in_opp_zone=opp_in,
            violations=list(self.violations),
            first_green_time_ms=self.first_green_time_ms,
        )


@dataclass
class StepContactFeedback:
    blocked_forward: bool = False
    blocked_reverse: bool = False
    blocked_turn: bool = False
    ext_load_right_nm: float = 0.0
    ext_load_left_nm: float = 0.0
    yaw_drift_rad_s: float = 0.0
    on_speed_bump: bool = False
    on_purple_ramp: bool = False
    opponent_collided: bool = False


class Arena2D:
    """2D rigid-body arena, robot+corral+gate collision solver, and disturbance physics."""

    def __init__(self, scenario: ScenarioConfig, rng: random.Random) -> None:
        self.scenario = scenario
        self.geom: RobotGeometry = scenario.geometry
        self.profile: DisturbanceProfile = scenario.resolved_profile()
        self.rng = rng

        self.robot = initial_robot_pose(scenario, rng)
        self.blocks: List[Block] = create_block_layout(
            scenario.layout,
            self.geom.block_size_mm,
            rng,
            jitter_mm=self.profile.block_pos_jitter_mm,
        )
        self.opponent = create_opponent(scenario)
        self.referee = MatchReferee(scenario.team)
        self.trajectory: List[Tuple[float, float]] = [(self.robot.x, self.robot.y)]

        # Persistent random snag state (simulates catching a ramp corner / track snag in dirty mode).
        self._snag_remaining_ms: int = 0
        self._snag_side: int = 0  # 0=both, 1=right, 2=left
        # Persistent asymmetric heading drift sign per run.
        self._drift_sign: float = rng.choice([-1.0, 1.0])

    def corral_ground_truth_counts(self) -> Dict[str, int]:
        """Count blocks physically inside the robot corral pocket right now."""
        c = math.cos(self.robot.theta)
        s = math.sin(self.robot.theta)
        g = self.geom
        counts = {"green": 0, "black": 0, "orange": 0, "cyan": 0}
        for b in self.blocks:
            dx = b.x - self.robot.x
            dy = b.y - self.robot.y
            lx = dx * c + dy * s
            ly = -dx * s + dy * c
            if (
                g.chassis_front_mm - 5.0 <= lx <= g.corral_front_mm + 5.0
                and (g.right_wall_y_inner - 5.0) <= ly <= (g.left_wall_y_inner + 5.0)
            ):
                counts[b.label] += 1
        return counts

    def _robot_footprint_corners_world(self, x: float, y: float, theta: float) -> List[Tuple[float, float]]:
        c, s = math.cos(theta), math.sin(theta)
        g = self.geom
        t = g.corral_bar_thick_mm
        local = [
            (g.chassis_rear_mm, -g.chassis_half_w_mm),
            (g.chassis_rear_mm, g.chassis_half_w_mm),
            (g.chassis_front_mm, g.chassis_half_w_mm),
            (g.front_bar_x_outer, g.left_wall_y_inner + t),
            (g.front_bar_x_outer, g.right_wall_y_inner - t),
            (g.chassis_front_mm, -g.chassis_half_w_mm),
        ]
        return [(x + lx * c - ly * s, y + lx * s + ly * c) for lx, ly in local]

    def _move_opp_toward(self, opp: OpponentRobot, tx: float, ty: float, dt_s: float, speed_scale: float = 1.0) -> float:
        dx, dy = tx - opp.x, ty - opp.y
        dist = math.hypot(dx, dy)
        if dist > 1e-3:
            desired_theta = math.atan2(dy, dx)
            # Smooth yaw turn rate (~2.8 rad/s) so opponent turns realistically rather than teleport-spinning.
            dth = _wrap_angle(desired_theta - opp.theta)
            max_turn = 2.8 * dt_s
            opp.theta = _wrap_angle(opp.theta + _clamp(dth, -max_turn, max_turn))
            if abs(dth) < 0.75:
                step = min(dist, opp.speed_mm_s * speed_scale * dt_s)
                nx = opp.x + math.cos(opp.theta) * step
                ny = opp.y + math.sin(opp.theta) * step
                nx = _clamp(nx, opp.radius + 25.0, ARENA_SIZE_MM - opp.radius - 25.0)
                ny = _clamp(ny, opp.radius + 25.0, ARENA_SIZE_MM - opp.radius - 25.0)
                # Opponent stays legally outside ego safe-zone outer ramp frame.
                ego_outer = self.referee.own_outer
                if not ego_outer.intersects_circle(nx, ny, opp.radius * 0.75):
                    opp.x, opp.y = nx, ny
                else:
                    # Slide laterally around ego safe zone instead of entering it.
                    opp.x = _clamp(nx + (60.0 if nx >= 1500.0 else -60.0) * dt_s * 3.0, opp.radius + 25.0, ARENA_SIZE_MM - opp.radius - 25.0)
        return math.hypot(tx - opp.x, ty - opp.y)

    def _step_opponent(self, dt_s: float) -> None:
        opp = self.opponent
        if not opp.active:
            return
        opp.ai_timer_s += dt_s
        opp_zone_mat = RED_ZONE_MATERIAL if opp.opp_is_red else BLUE_ZONE_MATERIAL
        opp_zone_cas = RED_ZONE_CASUALTY if opp.opp_is_red else BLUE_ZONE_CASUALTY

        if opp.mode == "stuck_mid":
            # Poorly-coded 1v1 opponent: enters midfield cluster, then malfunctions (twitches back/forth
            # or spins in tight lost-vision circles), becoming a persistent live obstacle in midfield.
            if opp.ai_phase == 0:
                rem = self._move_opp_toward(opp, opp.anchor_xy[0], opp.anchor_xy[1], dt_s, speed_scale=1.0)
                if rem < 65.0 or opp.ai_timer_s > 9.5:
                    opp.ai_phase = 1
                    opp.ai_timer_s = 0.0
            else:
                ax, ay = opp.anchor_xy
                if opp.stuck_style == "spin":
                    # Lost-vision tight spin / wobble around midfield anchor.
                    opp.theta = _wrap_angle(opp.theta + 0.95 * dt_s)
                    nx = opp.x + math.cos(opp.theta) * 32.0 * dt_s
                    ny = opp.y + math.sin(opp.theta) * 32.0 * dt_s
                    if math.hypot(nx - ax, ny - ay) <= 135.0:
                        opp.x, opp.y = nx, ny
                else:
                    # Jammed back-and-forth twitch loop (stalls 1.1 s, twitches fwd/rev 1.5 s).
                    cyc = opp.ai_timer_s % 2.6
                    if 1.1 <= cyc < 1.85:
                        opp.theta = _wrap_angle(opp.theta + 0.42 * dt_s)
                        nx = opp.x + math.cos(opp.theta) * 40.0 * dt_s
                        ny = opp.y + math.sin(opp.theta) * 40.0 * dt_s
                        if math.hypot(nx - ax, ny - ay) <= 135.0:
                            opp.x, opp.y = nx, ny
                    elif cyc >= 1.85:
                        opp.theta = _wrap_angle(opp.theta - 0.42 * dt_s)
                        nx = opp.x - math.cos(opp.theta) * 40.0 * dt_s
                        ny = opp.y - math.sin(opp.theta) * 40.0 * dt_s
                        if math.hypot(nx - ax, ny - ay) <= 135.0:
                            opp.x, opp.y = nx, ny
            return

        if opp.mode == "wedge_rammer" and not opp.blitz_done:
            # Single fast opening blitz straight through center cluster to split 20 blocks apart,
            # then immediately transitions into normal 1v1 scoring (first green -> high-value blocks)!
            rem = self._move_opp_toward(opp, opp.target_xy[0], opp.target_xy[1], dt_s, speed_scale=1.0)
            if rem < 60.0 or opp.ai_timer_s > 9.0:
                opp.blitz_done = True
                opp.speed_mm_s = 280.0
                opp.ai_phase = 0
                opp.ai_timer_s = 0.0
                opp.target_block_id = -1
            return

        if opp.mode in ("wide_plow", "collector", "wedge_rammer"):
            # True 1v1 competing robot: selects legal field block, aligns behind it relative to opponent's
            # safe zone, and pushes it into opponent's safe zone!
            def _pick_target_block() -> Optional[Block]:
                cands = [
                    b for b in self.blocks
                    if b.label != "cyan"
                    and not RED_ZONE_OUTER.contains_point(b.x, b.y)
                    and not BLUE_ZONE_OUTER.contains_point(b.x, b.y)
                ]
                if not cands:
                    return None
                if opp.mode in ("collector", "wedge_rammer") and not opp.first_green_done:
                    greens = [b for b in cands if b.label == "green"]
                    if greens:
                        cands = greens
                prio = {"orange": 3, "black": 2, "green": 1}
                return max(
                    cands,
                    key=lambda b: (
                        prio.get(b.label, 0) if (opp.mode in ("collector", "wedge_rammer") and opp.first_green_done) else 1,
                        -math.hypot(b.x - opp.x, b.y - opp.y) * 0.002,
                    ),
                )

            blk = next((b for b in self.blocks if b.block_id == opp.target_block_id), None)
            if blk is None or RED_ZONE_OUTER.contains_point(blk.x, blk.y) or BLUE_ZONE_OUTER.contains_point(blk.x, blk.y):
                if blk is not None and (
                    (opp.opp_is_red and RED_ZONE_INNER.contains_point(blk.x, blk.y))
                    or ((not opp.opp_is_red) and BLUE_ZONE_INNER.contains_point(blk.x, blk.y))
                ):
                    if blk.label == "green":
                        opp.first_green_done = True
                blk = _pick_target_block()
                opp.target_block_id = blk.block_id if blk is not None else -1
                opp.ai_phase = 0
                opp.ai_timer_s = 0.0

            if blk is None:
                self._move_opp_toward(opp, 1500.0, 1500.0, dt_s, speed_scale=0.6)
                return

            goal_rect = opp_zone_cas if blk.label == "orange" else opp_zone_mat
            gx, gy = goal_rect.cx, goal_rect.cy
            vx, vy = gx - blk.x, gy - blk.y
            vd = max(1.0, math.hypot(vx, vy))
            ux, uy = vx / vd, vy / vd

            if opp.ai_phase == 0:
                # Stage 240 mm behind the block along the push line toward opponent's safe zone.
                sx = _clamp(blk.x - ux * 240.0, 220.0, 2780.0)
                sy = _clamp(blk.y - uy * 240.0, 220.0, 2780.0)
                rem = self._move_opp_toward(opp, sx, sy, dt_s, speed_scale=1.0)
                if rem < 65.0 or opp.ai_timer_s > 7.5:
                    opp.ai_phase = 1
                    opp.ai_timer_s = 0.0
            else:
                # Push block toward opponent's safe zone!
                rem = self._move_opp_toward(opp, gx, gy, dt_s, speed_scale=0.85)
                if rem < 170.0 or opp.ai_timer_s > 9.0:
                    opp.target_block_id = -1
                    opp.ai_phase = 0
                    opp.ai_timer_s = 0.0
            return

        # Default waypoint-following modes (patrol, aggressive, zone_blocker, zone_harasser).
        if not opp.waypoints:
            return
        tx, ty = opp.waypoints[opp.wp_idx]
        dist = math.hypot(tx - opp.x, ty - opp.y)
        if dist < 55.0:
            opp.wp_idx = (opp.wp_idx + 1) % len(opp.waypoints)
            tx, ty = opp.waypoints[opp.wp_idx]
        self._move_opp_toward(opp, tx, ty, dt_s, speed_scale=1.0)

    def step_physics(
        self,
        now_ms: int,
        dt_ms: int,
        dx_local_m: float,
        dy_local_m: float,
        dtheta_rad: float,
        vx_mps: float,
        omega_rad_s: float,
        gate_us: int,
    ) -> StepContactFeedback:
        """Apply chassis motion to 2D world, resolve corral/block/wall/opponent contacts."""
        dt_s = dt_ms * 0.001
        fb = StepContactFeedback()
        g = self.geom
        gate_closed_phys = gate_us <= g.gate_closed_threshold_us

        # 1. Integrate candidate robot pose from local-body displacement.
        c0, s0 = math.cos(self.robot.theta), math.sin(self.robot.theta)
        req_dx_w = (dx_local_m * c0 - dy_local_m * s0) * 1000.0
        req_dy_w = (dx_local_m * s0 + dy_local_m * c0) * 1000.0
        cand_x = self.robot.x + req_dx_w
        cand_y = self.robot.y + req_dy_w
        cand_theta = _wrap_angle(self.robot.theta + dtheta_rad)

        # 2. Enforce arena boundary walls against the robot polygon.
        corners = self._robot_footprint_corners_world(cand_x, cand_y, cand_theta)
        min_x = min(px for px, _ in corners)
        max_x = max(px for px, _ in corners)
        min_y = min(py for _, py in corners)
        max_y = max(py for _, py in corners)
        wall_corr_x = 0.0
        wall_corr_y = 0.0
        if min_x < 0.0:
            wall_corr_x = -min_x
        elif max_x > ARENA_SIZE_MM:
            wall_corr_x = ARENA_SIZE_MM - max_x
        if min_y < 0.0:
            wall_corr_y = -min_y
        elif max_y > ARENA_SIZE_MM:
            wall_corr_y = ARENA_SIZE_MM - max_y

        cand_x += wall_corr_x
        cand_y += wall_corr_y

        # 3. Step opponent & check robot-opponent collision.
        self._step_opponent(dt_s)
        opp_corr_x = 0.0
        opp_corr_y = 0.0
        if self.opponent.active:
            odx = cand_x - self.opponent.x
            ody = cand_y - self.opponent.y
            od = math.hypot(odx, ody)
            min_sep = 165.0 + self.opponent.radius
            if od < min_sep:
                fb.opponent_collided = True
                nx, ny = (odx / od, ody / od) if od > 1e-6 else (1.0, 0.0)
                push = min_sep - od
                opp_corr_x = nx * push
                opp_corr_y = ny * push
                cand_x = _clamp(cand_x + opp_corr_x, 120.0, ARENA_SIZE_MM - 120.0)
                cand_y = _clamp(cand_y + opp_corr_y, 120.0, ARENA_SIZE_MM - 120.0)

        # Determine if robot motion was physically blocked along forward/reverse axis.
        total_corr_x = wall_corr_x + opp_corr_x
        total_corr_y = wall_corr_y + opp_corr_y
        corr_mag = math.hypot(total_corr_x, total_corr_y)
        if corr_mag > 0.5:
            # Project correction onto robot forward axis.
            fwd_x, fwd_y = math.cos(cand_theta), math.sin(cand_theta)
            corr_fwd = total_corr_x * fwd_x + total_corr_y * fwd_y
            if corr_fwd < -0.4 and (dx_local_m > 1e-4 or vx_mps > 0.01):
                fb.blocked_forward = True
            if corr_fwd > 0.4 and (dx_local_m < -1e-4 or vx_mps < -0.01):
                fb.blocked_reverse = True
            if abs(dtheta_rad) > 0.002 and corr_mag > 2.5:
                # Corner jammed while turning against a wall.
                cand_theta = self.robot.theta + 0.25 * dtheta_rad
                fb.blocked_turn = True

        prev_x, prev_y, prev_theta = self.robot.x, self.robot.y, self.robot.theta
        self.robot.x = cand_x
        self.robot.y = cand_y
        self.robot.theta = cand_theta
        self.robot.vx_mps = vx_mps
        self.robot.omega_rad_s = omega_rad_s

        if math.hypot(self.robot.x - self.trajectory[-1][0], self.robot.y - self.trajectory[-1][1]) >= 18.0:
            self.trajectory.append((self.robot.x, self.robot.y))

        # 4 & 5. Substepped 2D rigid-body contact resolution (asymmetric blue+orange corral vs
        #        oriented 50x50 mm square blocks, block vs block, opponent vs block, arena walls).
        #        Fixed left bar (85 mm + 20 mm inward hook) is ALWAYS at ground height.
        #        Movable L-shaped right+front bar (100 mm x 150 mm) is present ONLY when gate is closed.
        y_l = g.left_wall_y_inner
        y_r = g.right_wall_y_inner
        t = g.corral_bar_thick_mm
        boxes_local = [
            (g.chassis_rear_mm, -g.chassis_half_w_mm, g.chassis_front_mm, g.chassis_half_w_mm),
            # Fixed left bar (always down)
            (g.chassis_front_mm, y_l, g.left_hook_x_outer, y_l + t),
            # Fixed front-left inward hook (~20 mm rightward, always down)
            (g.left_hook_x_inner, y_l - g.left_hook_inward_mm, g.left_hook_x_outer, y_l + t),
        ]
        if gate_closed_phys:
            # Movable L-shaped right wall + front cross-bar (single pitch servo, drop together)
            boxes_local.append((g.chassis_front_mm, y_r - t, g.front_bar_x_outer, y_r))
            boxes_local.append(
                (g.corral_front_mm, y_r - t, g.front_bar_x_outer, y_r + g.front_bar_clear_len_mm)
            )

        n_sub = 2
        sub_dt = dt_s / float(n_sub)
        step_dx = self.robot.x - prev_x
        step_dy = self.robot.y - prev_y
        step_dtheta = _wrap_angle(self.robot.theta - prev_theta)
        pushed_block_ids: set[int] = set()
        step_ego_touched: set[int] = set()
        step_opp_touched: set[int] = set()
        n_blk = len(self.blocks)

        for sub in range(1, n_sub + 1):
            frac = sub / float(n_sub)
            rx_sub = prev_x + step_dx * frac
            ry_sub = prev_y + step_dy * frac
            rth_sub = _wrap_angle(prev_theta + step_dtheta * frac)
            c_sub, s_sub = math.cos(rth_sub), math.sin(rth_sub)

            pre_states = []
            for b in self.blocks:
                # Dry competition-mat friction damps free sliding & spin quickly.
                b.x += b.vx * sub_dt
                b.y += b.vy * sub_dt
                b.phi = _wrap_angle(b.phi + b.omega * sub_dt)
                b.vx *= 0.40
                b.vy *= 0.40
                b.omega *= 0.30
                pre_states.append((b.x, b.y, b.phi))

            # Broad-phase filter: only blocks within 300 mm of robot can contact robot walls.
            near_robot_blocks = [
                b
                for b in self.blocks
                if abs(b.x - rx_sub) < 300.0 and abs(b.y - ry_sub) < 300.0
            ]
            # Broad-phase pair list: only block pairs within 90 mm can collide during this substep.
            near_pairs: List[Tuple[Block, Block]] = []
            for i in range(n_blk):
                a = self.blocks[i]
                ax, ay = a.x, a.y
                for j in range(i + 1, n_blk):
                    bj = self.blocks[j]
                    if abs(bj.x - ax) < 90.0 and abs(bj.y - ay) < 90.0:
                        near_pairs.append((a, bj))

            for _ in range(6):
                any_contact = False
                for b in near_robot_blocks:
                    # Robot body + asymmetric corral vs oriented square block in robot local frame.
                    dx = b.x - rx_sub
                    dy = b.y - ry_sub
                    lx = dx * c_sub + dy * s_sub
                    ly = -dx * s_sub + dy * c_sub
                    lphi = _wrap_angle(b.phi - rth_sub)
                    hit_any = False
                    for bx1, by1, bx2, by2 in boxes_local:
                        nlx, nly, nlphi, hit = _resolve_square_vs_local_aabb(
                            lx, ly, b.radius, lphi, bx1, by1, bx2, by2
                        )
                        if hit:
                            lx, ly, lphi = nlx, nly, nlphi
                            hit_any = True
                    if hit_any:
                        any_contact = True
                        pushed_block_ids.add(b.block_id)
                        b.last_touched_by = "ego"
                        step_ego_touched.add(b.block_id)
                        b.x = rx_sub + lx * c_sub - ly * s_sub
                        b.y = ry_sub + lx * s_sub + ly * c_sub
                        b.phi = _wrap_angle(rth_sub + lphi)

                # Opponent vs oriented square block (shape-accurate SAT: sharp wedge splits blocks laterally!).
                if self.opponent.active:
                    ox, oy = self.opponent.x, self.opponent.y
                    co, so = math.cos(self.opponent.theta), math.sin(self.opponent.theta)
                    is_wedge = self.opponent.shape == "wedge"
                    opp_poly = self.opponent.local_polygon() if is_wedge else ()
                    opp_boxes = () if is_wedge else self.opponent.local_collision_boxes()
                    reach = 260.0
                    for b in self.blocks:
                        odx = b.x - ox
                        ody = b.y - oy
                        if abs(odx) >= reach or abs(ody) >= reach:
                            continue
                        blx = odx * co + ody * so
                        bly = -odx * so + ody * co
                        blphi = _wrap_angle(b.phi - self.opponent.theta)
                        ohit = False
                        if is_wedge:
                            nblx, nbly, nblphi, ohit = _resolve_square_vs_convex_poly(
                                blx, bly, b.radius, blphi, opp_poly
                            )
                            if ohit:
                                blx, bly, blphi = nblx, nbly, nblphi
                        else:
                            for bx1, by1, bx2, by2 in opp_boxes:
                                nblx, nbly, nblphi, h1 = _resolve_square_vs_local_aabb(
                                    blx, bly, b.radius, blphi, bx1, by1, bx2, by2
                                )
                                if h1:
                                    blx, bly, blphi = nblx, nbly, nblphi
                                    ohit = True
                        if ohit:
                            any_contact = True
                            b.last_touched_by = "opponent"
                            step_opp_touched.add(b.block_id)
                            b.x = ox + blx * co - bly * so
                            b.y = oy + blx * so + bly * co
                            b.phi = _wrap_angle(self.opponent.theta + blphi)

                # Oriented square vs oriented square block collisions.
                for a, bj in near_pairs:
                    if _resolve_square_vs_square(a, bj):
                        any_contact = True
                        # Propagate push attribution across bulldozed block chains.
                        if a.block_id in step_opp_touched and bj.block_id not in step_ego_touched:
                            bj.last_touched_by = "opponent"
                            step_opp_touched.add(bj.block_id)
                        elif bj.block_id in step_opp_touched and a.block_id not in step_ego_touched:
                            a.last_touched_by = "opponent"
                            step_opp_touched.add(a.block_id)
                        elif a.block_id in step_ego_touched and bj.block_id not in step_opp_touched:
                            bj.last_touched_by = "ego"
                            step_ego_touched.add(bj.block_id)
                        elif bj.block_id in step_ego_touched and a.block_id not in step_opp_touched:
                            a.last_touched_by = "ego"
                            step_ego_touched.add(a.block_id)
                        else:
                            va2 = a.vx * a.vx + a.vy * a.vy
                            vb2 = bj.vx * bj.vx + bj.vy * bj.vy
                            if a.last_touched_by != "none" and va2 > vb2 + 100.0:
                                bj.last_touched_by = a.last_touched_by
                            elif bj.last_touched_by != "none" and vb2 > va2 + 100.0:
                                a.last_touched_by = bj.last_touched_by

                # Arena boundary walls vs oriented square blocks.
                for b in self.blocks:
                    if b.x < 40.0 or b.x > ARENA_SIZE_MM - 40.0 or b.y < 40.0 or b.y > ARENA_SIZE_MM - 40.0:
                        ext = b.radius * (abs(math.cos(b.phi)) + abs(math.sin(b.phi)))
                        b.x = _clamp(b.x, ext, ARENA_SIZE_MM - ext)
                        b.y = _clamp(b.y, ext, ARENA_SIZE_MM - ext)

                if not any_contact:
                    break

            # Transfer mild post-contact velocity & spin from substep impulse.
            inv_sub_dt = 1.0 / max(1e-4, sub_dt)
            for idx, b in enumerate(self.blocks):
                px0, py0, pphi0 = pre_states[idx]
                ddx = b.x - px0
                ddy = b.y - py0
                ddphi = _wrap_angle(b.phi - pphi0)
                if ddx * ddx + ddy * ddy > 1e-4:
                    b.vx = 0.22 * ddx * inv_sub_dt
                    b.vy = 0.22 * ddy * inv_sub_dt
                if abs(ddphi) > 1e-4:
                    b.omega = 0.20 * ddphi * inv_sub_dt

        pushed_blocks = len(pushed_block_ids)
        c_now, s_now = math.cos(self.robot.theta), math.sin(self.robot.theta)

        # 6. Purple 20 mm triangular ramp ridge gravity effect on blocks sitting ON the slope.
        repel_mm = self.profile.ramp_slope_repel_mps * 1000.0 * dt_s
        for b in self.blocks:
            if RED_RAMP_FRONT.contains_point(b.x, b.y):
                # Crest at y = 2655: outer half rolls South, inner half drops North into safe zone.
                b.y += repel_mm if b.y >= 2655.0 else -repel_mm
            elif BLUE_RAMP_FRONT.contains_point(b.x, b.y):
                # Crest at y = 345: outer half rolls North, inner half drops South into safe zone.
                b.y += -repel_mm if b.y <= 345.0 else repel_mm

        # 7. Compute external resistance loads & yaw disturbances (speed bumps, purple ramps, pile push, snags).
        front_x = self.robot.x + 120.0 * c_now
        front_y = self.robot.y + 120.0 * s_now
        fb.on_speed_bump = any(
            bump.intersects_circle(self.robot.x, self.robot.y, 110.0) for bump in SPEED_BUMPS
        )
        fb.on_purple_ramp = (
            RED_ZONE_OUTER.intersects_circle(front_x, front_y, 70.0)
            and not RED_ZONE_INNER.contains_point(front_x, front_y, margin=30.0)
        ) or (
            BLUE_ZONE_OUTER.intersects_circle(front_x, front_y, 70.0)
            and not BLUE_ZONE_INNER.contains_point(front_x, front_y, margin=30.0)
        )

        base_load = 0.02 * min(pushed_blocks, 6)
        if fb.on_speed_bump:
            base_load += 0.12
        if fb.on_purple_ramp:
            base_load += self.profile.ramp_drag_nm
        if fb.opponent_collided:
            # Realistic physical crash load + lateral yaw shove felt by onboard motors & BMI088 IMU
            # even when YOLO cannot visually identify the opponent robot!
            base_load += 0.45
        fb.ext_load_right_nm = base_load
        fb.ext_load_left_nm = base_load

        # Yaw disturbance: persistent track asymmetry + transient speed bump kick + opponent shove.
        yaw_dist = self._drift_sign * self.profile.heading_drift_rad_s
        if fb.on_speed_bump and abs(vx_mps) > 0.02:
            yaw_dist += self.rng.uniform(-self.profile.bump_yaw_kick_rad_s, self.profile.bump_yaw_kick_rad_s)
        if fb.opponent_collided:
            # Shove yaw direction away from side of impact.
            odx = self.opponent.x - self.robot.x
            ody = self.opponent.y - self.robot.y
            side_y = -odx * s_now + ody * c_now
            yaw_dist += (-1.15 if side_y >= 0.0 else 1.15)
        fb.yaw_drift_rad_s = yaw_dist

        # Random track/corral snag injection in dirty_stress / adversarial profiles.
        if self._snag_remaining_ms > 0:
            self._snag_remaining_ms = max(0, self._snag_remaining_ms - dt_ms)
            if self._snag_side in (0, 1):
                fb.ext_load_right_nm += 0.85
            if self._snag_side in (0, 2):
                fb.ext_load_left_nm += 0.85
            if self._snag_side == 0:
                fb.blocked_forward = True
        elif self.profile.random_snag_prob_per_s > 0.0 and (abs(vx_mps) > 0.03 or abs(omega_rad_s) > 0.2):
            if self.rng.random() < self.profile.random_snag_prob_per_s * dt_s:
                lo, hi = self.profile.random_snag_dur_ms
                self._snag_remaining_ms = self.rng.randint(lo, hi)
                self._snag_side = self.rng.choice([0, 1, 2])

        # 8. Update competition referee with ground-truth state.
        self.referee.update(now_ms, self.robot, self.blocks, fb.opponent_collided)
        return fb
