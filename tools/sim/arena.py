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
    radius: float = 25.0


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
    waypoints: List[Tuple[float, float]] = field(default_factory=list)
    wp_idx: int = 0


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


def _push_circle_out_of_local_box(
    lx: float, ly: float, r: float, x1: float, y1: float, x2: float, y2: float
) -> Tuple[float, float, bool]:
    """Resolve circle (lx, ly, r) against axis-aligned box [x1,x2]x[y1,y2] in local frame."""
    nx = _clamp(lx, x1, x2)
    ny = _clamp(ly, y1, y2)
    dx = lx - nx
    dy = ly - ny
    dist_sq = dx * dx + dy * dy
    if dist_sq >= r * r:
        return lx, ly, False
    if dist_sq > 1e-9:
        dist = math.sqrt(dist_sq)
        push = r - dist
        return lx + (dx / dist) * push, ly + (dy / dist) * push, True
    # Center is strictly inside box: push out along nearest edge.
    pen_left = lx - x1
    pen_right = x2 - lx
    pen_bot = ly - y1
    pen_top = y2 - ly
    m = min(pen_left, pen_right, pen_bot, pen_top)
    if m == pen_left:
        return x1 - r, ly, True
    if m == pen_right:
        return x2 + r, ly, True
    if m == pen_bot:
        return lx, y1 - r, True
    return lx, y2 + r, True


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
    mode = scenario.resolved_profile().opponent_mode
    if mode == "none":
        return OpponentRobot(active=False)

    # Start opponent in opposite corner.
    opp_zone = {1: 4, 2: 3, 3: 2, 4: 1}[scenario.start_zone]
    z = START_ZONES[opp_zone]
    if mode == "zone_blocker":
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
        waypoints=wps,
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
        counts = {"green": 0, "black": 0, "orange": 0, "cyan": 0}
        for b in self.blocks:
            dx = b.x - self.robot.x
            dy = b.y - self.robot.y
            lx = dx * c + dy * s
            ly = -dx * s + dy * c
            if (
                self.geom.chassis_front_mm - 5.0 <= lx <= self.geom.corral_front_mm + 5.0
                and abs(ly) <= self.geom.corral_inner_half_w_mm + 5.0
            ):
                counts[b.label] += 1
        return counts

    def _robot_footprint_corners_world(self, x: float, y: float, theta: float) -> List[Tuple[float, float]]:
        c, s = math.cos(theta), math.sin(theta)
        g = self.geom
        local = [
            (g.chassis_rear_mm, -g.chassis_half_w_mm),
            (g.chassis_rear_mm, g.chassis_half_w_mm),
            (g.chassis_front_mm, g.chassis_half_w_mm),
            (g.corral_front_mm, g.corral_inner_half_w_mm + g.corral_wing_thick_mm),
            (g.corral_front_mm, -(g.corral_inner_half_w_mm + g.corral_wing_thick_mm)),
            (g.chassis_front_mm, -g.chassis_half_w_mm),
        ]
        return [(x + lx * c - ly * s, y + lx * s + ly * c) for lx, ly in local]

    def _step_opponent(self, dt_s: float) -> None:
        opp = self.opponent
        if not opp.active or not opp.waypoints:
            return
        tx, ty = opp.waypoints[opp.wp_idx]
        dx, dy = tx - opp.x, ty - opp.y
        dist = math.hypot(dx, dy)
        if dist < 45.0:
            opp.wp_idx = (opp.wp_idx + 1) % len(opp.waypoints)
            tx, ty = opp.waypoints[opp.wp_idx]
            dx, dy = tx - opp.x, ty - opp.y
            dist = math.hypot(dx, dy)
        if dist > 1e-3:
            step = min(dist, opp.speed_mm_s * dt_s)
            opp.theta = math.atan2(dy, dx)
            nx = opp.x + (dx / dist) * step
            ny = opp.y + (dy / dist) * step
            # Keep opponent away from colliding through walls.
            opp.x = _clamp(nx, opp.radius + 20.0, ARENA_SIZE_MM - opp.radius - 20.0)
            opp.y = _clamp(ny, opp.radius + 20.0, ARENA_SIZE_MM - opp.radius - 20.0)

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

        # 4. Carry friction for blocks seated inside the corral when robot moves/turns.
        c_prev, s_prev = math.cos(prev_theta), math.sin(prev_theta)
        c_now, s_now = math.cos(self.robot.theta), math.sin(self.robot.theta)
        for b in self.blocks:
            # Floor friction damps free block sliding quickly on competition mat.
            b.x += b.vx * dt_s
            b.y += b.vy * dt_s
            b.vx *= 0.45
            b.vy *= 0.45

            # Check if block was inside corral pocket before this step: apply mild floor-carry coupling
            # when gate is closed so blocks ride smoothly during in-place turns.
            if gate_closed_phys:
                dxp = b.x - prev_x
                dyp = b.y - prev_y
                lxp = dxp * c_prev + dyp * s_prev
                lyp = -dxp * s_prev + dyp * c_prev
                if (
                    g.chassis_front_mm - 5.0 <= lxp <= g.corral_front_mm + 5.0
                    and abs(lyp) <= g.corral_inner_half_w_mm + 5.0
                ):
                    target_wx = self.robot.x + lxp * c_now - lyp * s_now
                    target_wy = self.robot.y + lxp * s_now + lyp * c_now
                    b.x += 0.65 * (target_wx - b.x)
                    b.y += 0.65 * (target_wy - b.y)

        # 5. Iterative rigid-body contact resolution (robot hull + corral wings + closed gate vs blocks,
        #    block vs block, opponent vs block, purple ramp slope repulsion, arena walls).
        boxes_local = [
            (g.chassis_rear_mm, -g.chassis_half_w_mm, g.chassis_front_mm, g.chassis_half_w_mm),
            (
                g.chassis_front_mm,
                g.corral_inner_half_w_mm,
                g.corral_front_mm,
                g.corral_inner_half_w_mm + g.corral_wing_thick_mm,
            ),
            (
                g.chassis_front_mm,
                -(g.corral_inner_half_w_mm + g.corral_wing_thick_mm),
                g.corral_front_mm,
                -g.corral_inner_half_w_mm,
            ),
        ]
        if gate_closed_phys:
            boxes_local.append(
                (
                    g.corral_front_mm - 6.0,
                    -g.corral_inner_half_w_mm,
                    g.corral_front_mm + 6.0,
                    g.corral_inner_half_w_mm,
                )
            )

        pushed_blocks = 0
        for it in range(8):
            for b in self.blocks:
                # Robot body vs block in robot local frame.
                dx = b.x - self.robot.x
                dy = b.y - self.robot.y
                lx = dx * c_now + dy * s_now
                ly = -dx * s_now + dy * c_now
                hit_any = False
                for bx1, by1, bx2, by2 in boxes_local:
                    nlx, nly, hit = _push_circle_out_of_local_box(lx, ly, b.radius, bx1, by1, bx2, by2)
                    if hit:
                        lx, ly = nlx, nly
                        hit_any = True
                if hit_any:
                    if it == 0:
                        pushed_blocks += 1
                    new_wx = self.robot.x + lx * c_now - ly * s_now
                    new_wy = self.robot.y + lx * s_now + ly * c_now
                    if it == 0:
                        b.vx = (new_wx - b.x) / max(1e-3, dt_s) * 0.25
                        b.vy = (new_wy - b.y) / max(1e-3, dt_s) * 0.25
                    b.x, b.y = new_wx, new_wy

                # Opponent vs block.
                if self.opponent.active:
                    odx = b.x - self.opponent.x
                    ody = b.y - self.opponent.y
                    od = math.hypot(odx, ody)
                    min_d = b.radius + self.opponent.radius
                    if od < min_d:
                        nx, ny = (odx / od, ody / od) if od > 1e-6 else (1.0, 0.0)
                        b.x = self.opponent.x + nx * min_d
                        b.y = self.opponent.y + ny * min_d

            # Block vs block collisions (fast AABB reject before sqrt).
            n_blk = len(self.blocks)
            for i in range(n_blk):
                a = self.blocks[i]
                ax, ay, ar = a.x, a.y, a.radius
                for j in range(i + 1, n_blk):
                    b = self.blocks[j]
                    min_d = ar + b.radius
                    dx = b.x - ax
                    if dx >= min_d or dx <= -min_d:
                        continue
                    dy = b.y - ay
                    if dy >= min_d or dy <= -min_d:
                        continue
                    d2 = dx * dx + dy * dy
                    if d2 < min_d * min_d:
                        d = math.sqrt(d2)
                        nx, ny = (dx / d, dy / d) if d > 1e-6 else (1.0, 0.0)
                        push = 0.5 * (min_d - d)
                        ax -= nx * push
                        ay -= ny * push
                        a.x = ax
                        a.y = ay
                        b.x += nx * push
                        b.y += ny * push

            # Arena walls vs blocks.
            for b in self.blocks:
                b.x = _clamp(b.x, b.radius, ARENA_SIZE_MM - b.radius)
                b.y = _clamp(b.y, b.radius, ARENA_SIZE_MM - b.radius)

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
        fb.ext_load_right_nm = base_load
        fb.ext_load_left_nm = base_load

        # Yaw disturbance: persistent track asymmetry + transient speed bump kick.
        yaw_dist = self._drift_sign * self.profile.heading_drift_rad_s
        if fb.on_speed_bump and abs(vx_mps) > 0.02:
            yaw_dist += self.rng.uniform(-self.profile.bump_yaw_kick_rad_s, self.profile.bump_yaw_kick_rad_s)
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
