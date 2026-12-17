"""Simulation-only tactical strategy variants (A/B/C/D/E) for apples-to-apples SIL A/B evaluation.

All strategies run on the EXACT same unmodified C++ firmware modules (Class_Rescue_Mission,
Class_Chassis_Drive, Class_Wheel_LADRC, Class_Servo_Controller), real hardware gate/pitch interlock
(>=1150 us when gate open), real MaixCAM drain model, real Arena2D asymmetric 160x100 mm corral +
20 mm left-hook + 50x50 mm rotating square physics, and ground-truth MatchReferee.

No strategy ever reads ground-truth arena positions; every decision uses only synthetic camera blobs
and firmware telemetry/IMU feedback.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import random
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from maixcam.config import RescueVisionConfig
from maixcam.protocol import (
    CAMERA_VIEW_FAR,
    CAMERA_VIEW_NEAR,
    TARGET_BLACK_CORE,
    TARGET_GREEN_MATERIAL,
    TARGET_ORANGE_CASUALTY,
    TEL_FLAG_CAMERA_NEAR,
    TEL_FLAG_CARRYING_CASUALTY,
    TEL_FLAG_CONFIG_LOCKED,
    TEL_FLAG_DROP_PUSHING,
    TEL_FLAG_FIRST_GREEN_UNLOCKED,
    TEL_FLAG_GATE_CLOSED,
    VIS_FLAG_HOME_VALID,
    VIS_FLAG_OPPONENT_ZONE_NEAR,
    VIS_FLAG_TARGET_VALID,
    VisionState,
)
from maixcam.vision import Blob, RescueVisionProcessor, _rects_intersect

from .arena import Arena2D, StepContactFeedback
from .camera_25d import Camera25D, MaixcamDrainModel, ProjectedView
from .config import ScenarioConfig
from .firmware_bridge import FirmwareStepResult, MISSION_STATE_NAMES, REPO_ROOT, SilFirmwareSession
from .simulator import (
    STATE_APPROACH_HOME,
    STATE_APPROACH_TARGET,
    STATE_BACK_OUT_SEPARATE,
    STATE_DROP_OPEN_AND_PUSH,
    STATE_ESCAPE_RECOVERY,
    STATE_FAULT_STOP,
    STATE_FIND_HOME,
    STATE_INSPECT_CORRAL,
    STATE_MATCH_FINISHED,
    STATE_PRE_MATCH,
    STATE_SEARCH_TARGET,
    SimFrameSnapshot,
    SimRunReport,
)

STATE_LAUNCH_CROSS_BUMPS = 2


@dataclass(frozen=True)
class StrategySpec:
    code: str
    name: str
    description: str
    max_materials_after_unlock: int = 1
    opening_ram: bool = False
    isolation_sort: bool = False
    right_edge_prefer: bool = False
    left_hook_bias_mm: float = 0.0
    use_left_hook_extract: bool = False
    use_closed_corner_sweep: bool = False
    sweep_on_crowded_approach: bool = False
    sweep_after_reject_escalate: bool = False
    use_left_arc_backout: bool = False
    use_cyan_delivery_sidestep: bool = False
    enable_turn_pi: bool = False
    # Strategy F (E2) refinements (all default off -> A..E remain bit-for-bit unchanged):
    use_zero_freeze_exit: bool = False
    use_slip_adaptive_hook: bool = False
    use_buried_first_green_peel: bool = False
    use_anti_wrong_half_home: bool = False
    use_opponent_evade: bool = False
    use_imu_home_prior: bool = False
    skip_hook_on_clean_multiload: bool = False
    drop_push_min_m: float = 0.0
    # Strategy G (Blind-Opponent Resilient + Scattered Fast-Grab):
    use_blind_contact_evade: bool = False
    fast_isolated_grab: bool = False
    # Real-photo 57 deg camera calibration + pre-drop closed-gate NEAR safety check (Strategy H):
    use_calibrated_corral_roi: bool = False
    use_pre_drop_near_check: bool = False
    # Ported from real-car branch feat/railzfh/closed-gate-drop-push (A2 runway align + closed-gate drop):
    use_bmi088_runway_align: bool = False
    runway_gain: float = 0.80
    runway_max_bias_rad: float = 0.30
    runway_far_mm: float = 380.0
    runway_near_mm: float = 220.0
    use_closed_gate_drop_push: bool = False
    closed_drop_push_m: float = 0.40
    closed_drop_rev_m: float = 0.35
    closed_drop_rev_omega: float = 0.0
    closed_drop_fast: bool = False
    use_oblique_push_comp: bool = False
    use_imu_zupt: bool = False


STRATEGIES: Dict[str, StrategySpec] = {
    "A": StrategySpec(
        code="A",
        name="Baseline (Current)",
        description="Unmodified current firmware & vision (LOAD:1, straight +/-25.8 deg backout).",
        max_materials_after_unlock=1,
    ),
    "B": StrategySpec(
        code="B",
        name="Opening Ram",
        description="Control group: charge straight through cluster center once after speed bumps, then baseline.",
        max_materials_after_unlock=1,
        opening_ram=True,
    ),
    "C": StrategySpec(
        code="C",
        name="Closed Corner Sweep",
        description="Isolation sort + on-demand closed-frame corner rotation sweep + left-arc anti-oscillation backout + LOAD:2.",
        max_materials_after_unlock=2,
        isolation_sort=True,
        use_closed_corner_sweep=True,
        sweep_on_crowded_approach=True,
        use_left_arc_backout=True,
    ),
    "D": StrategySpec(
        code="D",
        name="2cm Left-Hook Extract",
        description="Isolation/right-edge sort + left-entry aim + 20mm left-hook Rev+Right extract + clear-sweep close + left-arc backout + LOAD:2.",
        max_materials_after_unlock=2,
        isolation_sort=True,
        right_edge_prefer=True,
        left_hook_bias_mm=34.0,
        use_left_hook_extract=True,
        use_left_arc_backout=True,
        use_calibrated_corral_roi=True,
    ),
    "E": StrategySpec(
        code="E",
        name="C+D Hybrid + Sidestep + TurnPI",
        description="2cm left-hook single extract + auto closed-corner sweep escalation + cyan delivery sidestep + Turn-PI + LOAD:2.",
        max_materials_after_unlock=2,
        isolation_sort=True,
        right_edge_prefer=True,
        left_hook_bias_mm=34.0,
        use_left_hook_extract=True,
        use_closed_corner_sweep=True,
        sweep_on_crowded_approach=False,
        sweep_after_reject_escalate=True,
        use_left_arc_backout=True,
        use_cyan_delivery_sidestep=True,
        enable_turn_pi=True,
        use_calibrated_corral_roi=True,
    ),
    "F": StrategySpec(
        code="F",
        name="E2 SafeDrop+ZeroFreeze+ImuHome",
        description=(
            "E + 0ms INSPECT abort + gentle anti-divider home aim & 0.40m push + "
            "IMU shortest-way FIND_HOME prior + active opponent evade + LOAD:3."
        ),
        max_materials_after_unlock=3,
        isolation_sort=True,
        right_edge_prefer=True,
        left_hook_bias_mm=34.0,
        use_left_hook_extract=True,
        use_closed_corner_sweep=True,
        sweep_on_crowded_approach=False,
        sweep_after_reject_escalate=True,
        use_left_arc_backout=True,
        use_cyan_delivery_sidestep=True,
        enable_turn_pi=True,
        use_zero_freeze_exit=True,
        use_slip_adaptive_hook=False,
        use_buried_first_green_peel=False,
        use_anti_wrong_half_home=True,
        use_opponent_evade=True,
        use_imu_home_prior=True,
        skip_hook_on_clean_multiload=False,
        drop_push_min_m=0.40,
        use_calibrated_corral_roi=True,
    ),
    "G": StrategySpec(
        code="G",
        name="F + BlindOppUnstick + FastIso",
        description=(
            "F + zero-YOLO blind-contact unstick (motor torque/stall + IMU shove sidestep, "
            "cargo-safe) + direct fast grab on wedge-scattered isolated blocks."
        ),
        max_materials_after_unlock=3,
        isolation_sort=True,
        right_edge_prefer=True,
        left_hook_bias_mm=34.0,
        use_left_hook_extract=True,
        use_closed_corner_sweep=True,
        sweep_on_crowded_approach=False,
        sweep_after_reject_escalate=True,
        use_left_arc_backout=True,
        use_cyan_delivery_sidestep=True,
        enable_turn_pi=True,
        use_zero_freeze_exit=True,
        use_slip_adaptive_hook=False,
        use_buried_first_green_peel=False,
        use_anti_wrong_half_home=True,
        use_opponent_evade=True,
        use_imu_home_prior=True,
        skip_hook_on_clean_multiload=False,
        drop_push_min_m=0.40,
        use_blind_contact_evade=True,
        fast_isolated_grab=True,
        use_calibrated_corral_roi=True,
    ),
    "H": StrategySpec(
        code="H",
        name="G + PreDropClosedNearCheck",
        description=(
            "G + closed-gate NEAR safety inspection right before ramp drop push: verifies entire "
            "corral interior & blocks drop + sidesteps if cyan/conflict sits in front of front bar!"
        ),
        max_materials_after_unlock=3,
        isolation_sort=True,
        right_edge_prefer=True,
        left_hook_bias_mm=34.0,
        use_left_hook_extract=True,
        use_closed_corner_sweep=True,
        sweep_on_crowded_approach=False,
        sweep_after_reject_escalate=True,
        use_left_arc_backout=True,
        use_cyan_delivery_sidestep=True,
        enable_turn_pi=True,
        use_zero_freeze_exit=True,
        use_slip_adaptive_hook=False,
        use_buried_first_green_peel=False,
        use_anti_wrong_half_home=True,
        use_opponent_evade=True,
        use_imu_home_prior=True,
        skip_hook_on_clean_multiload=False,
        drop_push_min_m=0.40,
        use_blind_contact_evade=True,
        fast_isolated_grab=True,
        use_calibrated_corral_roi=True,
        use_pre_drop_near_check=True,
    ),
    "A2": StrategySpec(
        code="A2",
        name="RealCar A2 (Runway+ClosedDrop)",
        description=(
            "Baseline LOAD:1 + real-car feat/railzfh/closed-gate-drop-push upgrades: "
            "BMI088 smooth runway align (0.80, +/-0.30 rad, 380->220mm) + closed-gate NEAR pre-drop check "
            "+ closed-gate 0.40m push -> lift gate & settle -> straight -0.35m backout."
        ),
        max_materials_after_unlock=1,
        use_calibrated_corral_roi=True,
        use_pre_drop_near_check=True,
        use_bmi088_runway_align=True,
        runway_max_bias_rad=0.30,
        use_closed_gate_drop_push=True,
        closed_drop_rev_omega=0.0,
    ),
    "I": StrategySpec(
        code="I",
        name="F + A2 Runway+ClosedDrop+PreChk",
        description=(
            "Best-of-both: F core (20mm hook + corner sweep + TurnPI + LOAD:3 + IMU home prior) "
            "+ exact real-car A2 BMI088 smooth runway align (0.80, +/-0.30 rad, 380->220mm) "
            "+ pre-drop closed-gate cyan check + exact real-car closed-gate 0.40m heading-held push "
            "-> lift gate & settle -> straight heading-held -0.35m backout."
        ),
        max_materials_after_unlock=3,
        isolation_sort=True,
        right_edge_prefer=True,
        left_hook_bias_mm=34.0,
        use_left_hook_extract=True,
        use_closed_corner_sweep=True,
        sweep_on_crowded_approach=False,
        sweep_after_reject_escalate=True,
        use_left_arc_backout=True,
        use_cyan_delivery_sidestep=True,
        enable_turn_pi=True,
        use_zero_freeze_exit=True,
        use_slip_adaptive_hook=False,
        use_buried_first_green_peel=False,
        use_anti_wrong_half_home=True,
        use_opponent_evade=True,
        use_imu_home_prior=True,
        skip_hook_on_clean_multiload=False,
        drop_push_min_m=0.40,
        use_calibrated_corral_roi=True,
        use_pre_drop_near_check=True,
        use_bmi088_runway_align=True,
        runway_gain=0.80,
        runway_max_bias_rad=0.30,
        runway_far_mm=380.0,
        runway_near_mm=220.0,
        use_closed_gate_drop_push=True,
        closed_drop_push_m=0.40,
        closed_drop_rev_m=0.35,
        closed_drop_rev_omega=0.0,
        closed_drop_fast=True,
        use_oblique_push_comp=False,
        use_imu_zupt=False,
    ),
    "J": StrategySpec(
        code="J",
        name="F + A2 Runway + PreChk (Open)",
        description=(
            "F core + exact real-car A2 BMI088 smooth runway align (0.80, +/-0.30 rad, 380->220mm) "
            "+ closed-gate NEAR pre-drop safety check -> lift gate before 0.40m heading-held push "
            "(avoids closed-bar bulldozing stray ramp blocks into WRONG_HALF / FIRST_GREEN_VIOLATION)."
        ),
        max_materials_after_unlock=3,
        isolation_sort=True,
        right_edge_prefer=True,
        left_hook_bias_mm=34.0,
        use_left_hook_extract=True,
        use_closed_corner_sweep=True,
        sweep_on_crowded_approach=False,
        sweep_after_reject_escalate=True,
        use_left_arc_backout=True,
        use_cyan_delivery_sidestep=True,
        enable_turn_pi=True,
        use_zero_freeze_exit=True,
        use_slip_adaptive_hook=False,
        use_buried_first_green_peel=False,
        use_anti_wrong_half_home=True,
        use_opponent_evade=True,
        use_imu_home_prior=True,
        skip_hook_on_clean_multiload=False,
        drop_push_min_m=0.40,
        use_calibrated_corral_roi=True,
        use_pre_drop_near_check=True,
        use_bmi088_runway_align=True,
        runway_gain=0.80,
        runway_max_bias_rad=0.30,
        runway_far_mm=380.0,
        runway_near_mm=220.0,
        use_closed_gate_drop_push=False,
    ),
}


# Open-gate lowest safe pitch (1150 us -> 31.4 deg) ROIs verified by calibrated 57-deg Camera25D:
# - Hooked block at (175, +66) projects to x=[15, 110], y=[170, 224].
# - Movable right L-arm sweep zone (175, -43..-68) projects to x=[175, 320], y=[168, 224].
_OPEN_POCKET_ROI = (8, 172, 166, 52)  # x in [8, 174], y in [172, 224]
_OPEN_RIGHT_SWEEP_ROI = (175, 168, 145, 56)  # x in [175, 320], y in [168, 224]

# Real-photo calibrated NEAR (50.2 deg) ROIs measured directly from snap_20261216_225600_732 & 225517_215:
# - Full white corral interior (incl. 20 mm left hook & front inner bar): x in [18, 258], y in [76, 224].
# - Strip directly in front of closed front bar up to purple ramp: x in [10, 300], y in [0, 84].
_REAL_NEAR_CORRAL_ROI = (18, 76, 240, 148)
_REAL_NEAR_FRONT_HAZARD_ROI = (10, 0, 290, 84)


class TacticalVisionProcessor(RescueVisionProcessor):
    """Subclass of real RescueVisionProcessor adding isolation/right-edge sorting, left-hook aim bias,
    and delivery-lane cyan sidestep using ONLY synthetic camera blobs."""

    def __init__(self, config: RescueVisionConfig, spec: StrategySpec) -> None:
        super().__init__(config)
        self.spec = spec
        self._cur_max_materials = spec.max_materials_after_unlock
        self.last_target_crowded: bool = False
        self.last_target_cyan_near: bool = False
        self.last_target_orange_near: bool = False
        self.last_target_buried: bool = False
        self.last_target_right_clear: bool = True
        self.last_target_is_single_mode: bool = True
        self.last_any_cluster_err_mrad: Optional[int] = None
        self.last_any_cluster_dist_mm: int = 3000
        self.last_lane_cyan_err_mrad: Optional[int] = None
        self.last_lane_hazard_dist_mm: int = 9999
        self.last_opp_err_mrad: Optional[int] = None
        self.last_opp_y2: int = 0
        self.last_open_pocket_counts: Dict[str, int] = {"green": 0, "black": 0, "orange": 0, "cyan": 0}
        self.last_open_right_clear: bool = True
        self.last_pre_drop_corral_counts: Dict[str, int] = {"green": 0, "black": 0, "orange": 0, "cyan": 0}
        self.last_pre_drop_front_cyan: bool = False
        self.last_pre_drop_front_conflict: bool = False
        self.last_pre_drop_hazard_err_mrad: int = 0
        self.pre_drop_verified: bool = False
        self.imu_heading_rad: float = 0.0
        self.home_entry_heading_rad: float = 0.0
        self.home_heading_valid: bool = False
        self._locked_target: Optional[Tuple[str, float, float]] = None
        self._in_approach_target: bool = False

    def _zone_half_bounds(
        self, home: Blob, team: int, carrying_casualty: bool
    ) -> Tuple[Tuple[float, float], Tuple[float, float], float]:
        target_bounds, other_bounds, aim_x = super()._zone_half_bounds(home, team, carrying_casualty)
        if not self.spec.use_anti_wrong_half_home or self.spec.use_bmi088_runway_align:
            return target_bounds, other_bounds, aim_x
        divider_x = float(home.divider_x) if home.divider_x is not None else home.cx
        # Gentle 6% half-width (~18 mm) shift away from the 20 mm black divider (avoids WRONG_HALF without hugging outer wall).
        if aim_x < divider_x:
            aim_x = 0.56 * float(home.x) + 0.44 * divider_x
        else:
            aim_x = 0.44 * divider_x + 0.56 * float(home.x2)
        return target_bounds, other_bounds, aim_x

    def _select_best_target(
        self,
        blocks: List[Blob],
        first_green_unlocked: bool,
        hazards: List[Blob],
        excluded_regions: Sequence[Tuple[int, int, int, int]] = (),
    ) -> Optional[Blob]:
        if not self.spec.isolation_sort:
            best = super()._select_best_target(blocks, first_green_unlocked, hazards, excluded_regions)
            self.last_target_crowded = False
            self.last_target_cyan_near = False
            self.last_target_right_clear = True
            return best

        priority = {"orange": 3, "black": 2, "green": 1}
        all_field_blocks = [
            b
            for b in (blocks + hazards)
            if not any(rx1 <= b.cx <= rx2 and ry1 <= b.y2 <= ry2 for rx1, ry1, rx2, ry2 in excluded_regions)
        ]

        candidates: List[Tuple[int, int, int, int, float, Blob, bool, bool, bool]] = []
        for b in blocks:
            if b.label not in priority:
                continue
            if not first_green_unlocked and b.label != "green":
                continue
            if any(rx1 <= b.cx <= rx2 and ry1 <= b.y2 <= ry2 for rx1, ry1, rx2, ry2 in excluded_regions):
                continue

            single_needed = (
                (not first_green_unlocked)
                or (b.label == "orange")
                or (self._cur_max_materials <= 1)
            )

            cyan_near = False
            for hz in hazards:
                if abs(b.cx - hz.cx) < 46 and abs(b.cy - hz.cy) < 38:
                    cyan_near = True
                    break

            close_neighbors = 0
            incompatible_neighbors = 0
            orange_near = False
            blocked_in_front = False
            right_blocked = False
            for ob in all_field_blocks:
                if ob is b:
                    continue
                gap_x = max(0, max(ob.x - b.x2, b.x - ob.x2))
                gap_y = max(0, max(ob.y - b.y2, b.y - ob.y2))
                if gap_x <= 24 and gap_y <= 22:
                    close_neighbors += 1
                    if ob.label == "orange":
                        orange_near = True
                    if ob.label == "cyan" or (b.label == "orange") or (ob.label == "orange"):
                        incompatible_neighbors += 1
                    if ob.cx > b.cx and (ob.x - b.x2) <= 28 and abs(ob.cy - b.cy) <= max(24, int(0.8 * b.h)):
                        right_blocked = True
                # Detect a closer non-green outer-ring block sitting directly in front of a buried green.
                if (
                    (not first_green_unlocked)
                    and ob.label != "green"
                    and ob.y2 > b.y2 + 6
                    and min(ob.x2, b.x2) - max(ob.x, b.x) >= -14
                    and (ob.y - b.y2) <= 26
                ):
                    blocked_in_front = True

            # Soft isolation tier:
            # - Before first green / solo orange: strongly prefer 0 neighbors, then 1, then >=2.
            # - In F (when 2cm left-hook is active after unlock): a 15-pt orange with <=1 non-cyan neighbor
            #   is easily single-extracted by our left hook, so treat its crowd_tier as 0 so it beats 5-pt greens!
            # - After unlock on green/black with LOAD:2..3: only penalize cyan/orange neighbors!
            if single_needed:
                crowd_tier = min(3, close_neighbors)
                if (
                    self.spec.use_anti_wrong_half_home
                    and first_green_unlocked
                    and b.label == "orange"
                    and (not cyan_near)
                    and close_neighbors <= 1
                ):
                    crowd_tier = 0
                hazard_tier = 1 if cyan_near else 0
            else:
                crowd_tier = min(2, incompatible_neighbors)
                hazard_tier = 1 if cyan_near else 0

            right_pen = 1 if (self.spec.right_edge_prefer and single_needed and right_blocked) else 0
            dist_mm = self.estimate_far_distance_mm(b.y2)

            # After unlock, prefer higher value (orange > black > green), EXCEPT prefer a clean isolated
            # material over a cyan-surrounded orange so we don't stall chasing a trapped casualty.
            eff_prio = -priority[b.label]
            if first_green_unlocked and b.label == "orange" and (cyan_near or close_neighbors >= 2):
                eff_prio = 0  # demote crowded/cyan-guarded orange behind clean black/green

            # Image-space target-lock hysteresis during APPROACH_TARGET so robot commits to its chosen
            # target and never ping-pongs between two cyan-free blocks when crowd flickers mid-turn.
            # IMPORTANT: hazard_tier stays BEFORE lock_tier so a cyan hazard ALWAYS breaks lock!
            lock_tier = 1
            stick_bonus = 0.0
            lock_radius = 52.0 if self.spec.use_anti_wrong_half_home else 42.0
            if self._in_approach_target and self._locked_target is not None:
                lt_lbl, lt_cx, lt_cy = self._locked_target
                if lt_lbl == b.label and math.hypot(b.cx - lt_cx, b.cy - lt_cy) <= lock_radius:
                    if self.spec.use_anti_wrong_half_home:
                        lock_tier = 0
                    stick_bonus = -180.0
                    if crowd_tier == 1:
                        crowd_tier = 0
                    right_pen = 0

            candidates.append(
                (
                    hazard_tier,
                    lock_tier,
                    crowd_tier,
                    eff_prio,
                    right_pen,
                    dist_mm + 0.45 * abs(self.bearing_mrad(b.cx)) + stick_bonus,
                    b,
                    (close_neighbors > 0) or cyan_near,
                    cyan_near,
                    not right_blocked,
                    orange_near,
                    blocked_in_front or (close_neighbors >= 2),
                )
            )

        if not candidates:
            self.last_target_crowded = False
            self.last_target_cyan_near = False
            self.last_target_orange_near = False
            self.last_target_buried = False
            self.last_target_right_clear = True
            self._locked_target = None
            return None

        candidates.sort(key=lambda item: (item[0], item[1], item[2], item[3], item[4], item[5]))
        best = candidates[0]
        self.last_target_crowded = best[7]
        self.last_target_cyan_near = best[8]
        self.last_target_right_clear = best[9]
        self.last_target_orange_near = best[10]
        self.last_target_buried = best[11]
        self._locked_target = (best[6].label, best[6].cx, best[6].cy)
        return best[6]

    def inspect_open_gate_frame(self, blobs: Sequence[Blob]) -> Tuple[Dict[str, int], bool]:
        """Inspect open-gate 1150 us frame for hooked block pocket + right movable-arm sweep clearance."""
        counts = {"green": 0, "black": 0, "orange": 0, "cyan": 0}
        right_clear = True
        px, py, pw, ph = _OPEN_POCKET_ROI
        sx, sy, sw, sh = _OPEN_RIGHT_SWEEP_ROI
        for b in blobs:
            if b.label not in counts:
                continue
            # Only near-range blocks sitting in the lower half (inside or right beside bay).
            if b.y2 < 178:
                continue
            if _rects_intersect(b.x, b.y, b.w, b.h, sx, sy, sw, sh):
                # Check meaningful overlap into right movable-arm sweep zone (not tiny graze of left block).
                ix1 = max(b.x, sx)
                ix2 = min(b.x2, sx + sw)
                if (ix2 - ix1) >= 14:
                    right_clear = False
            if _rects_intersect(b.x, b.y, b.w, b.h, px, py, pw, ph):
                # Require center or substantial horizontal overlap inside pocket ROI.
                ix1 = max(b.x, px)
                ix2 = min(b.x2, px + pw)
                if (ix2 - ix1) >= 18:
                    counts[b.label] += 1
        self.last_open_pocket_counts = counts
        self.last_open_right_clear = right_clear
        return counts, right_clear

    def inspect_near_pre_drop_frame(
        self,
        blobs: Sequence[Blob],
        first_green_unlocked: bool,
        carrying_casualty: bool,
    ) -> Tuple[Dict[str, int], bool, bool, int]:
        """Inspect closed-gate NEAR (50.2 deg) frame right before ramp push:
        1) Entire white corral interior (_REAL_NEAR_CORRAL_ROI) for cargo & cyan;
        2) Strip directly ahead of closed front bar (_REAL_NEAR_FRONT_HAZARD_ROI) for cyan / conflicting blocks.
        """
        counts = {"green": 0, "black": 0, "orange": 0, "cyan": 0}
        cx, cy, cw, ch = _REAL_NEAR_CORRAL_ROI
        fx, fy, fw, fh = _REAL_NEAR_FRONT_HAZARD_ROI

        zones = [b for b in blobs if b.label in ("red_zone", "blue_zone")]
        front_cyan = False
        front_conflict = False
        hazard_err = 0
        best_haz_y2 = -1

        conflict_labels = set()
        if not first_green_unlocked:
            conflict_labels.update({"black", "orange", "green"})
        elif carrying_casualty:
            conflict_labels.update({"green", "black"})
        else:
            conflict_labels.add("orange")

        for b in blobs:
            if b.label not in counts or b.pixels < 36:
                continue
            in_corral = _rects_intersect(b.x, b.y, b.w, b.h, cx, cy, cw, ch) and b.cy >= cy + 4
            if in_corral:
                counts[b.label] += 1
                continue
            # Check strip directly in front of the closed front bar (between front bar & purple ramp).
            if _rects_intersect(b.x, b.y, b.w, b.h, fx, fy, fw, fh) and b.y2 <= cy + 14:
                in_safe_zone_mat = any(
                    z.x <= b.cx <= z.x2 and z.y <= b.y2 <= z.y2 + 4 for z in zones
                )
                if b.label == "cyan":
                    if not in_safe_zone_mat:
                        front_cyan = True
                        if b.y2 > best_haz_y2:
                            best_haz_y2 = b.y2
                            hazard_err = self.bearing_mrad(b.cx)
                elif (b.label in conflict_labels) and (not in_safe_zone_mat):
                    front_conflict = True
                    if (not front_cyan) and b.y2 > best_haz_y2:
                        best_haz_y2 = b.y2
                        hazard_err = self.bearing_mrad(b.cx)

        self.last_pre_drop_corral_counts = counts
        self.last_pre_drop_front_cyan = front_cyan
        self.last_pre_drop_front_conflict = front_conflict
        self.last_pre_drop_hazard_err_mrad = hazard_err
        return counts, front_cyan, front_conflict, hazard_err

    def process(self, blobs: Sequence[Blob], **kwargs) -> VisionState:
        self._cur_max_materials = int(kwargs.get("max_materials_per_trip", 1))
        first_green_unlocked = bool(kwargs.get("first_green_unlocked", False))
        carrying_casualty = bool(kwargs.get("carrying_casualty", False))
        mission_state = int(kwargs.get("mission_state", 0))
        camera_near_cmd = bool(kwargs.get("camera_near_cmd", False))
        self._in_approach_target = (mission_state == STATE_APPROACH_TARGET) and (not camera_near_cmd)
        if not self._in_approach_target:
            self._locked_target = None

        # Update open-gate pocket/sweep status from raw blobs (used by Strategy D/E/F/G/H during 1150 us pull).
        self.inspect_open_gate_frame(blobs)
        # Update closed-gate NEAR pre-drop safety status (used by Strategy H right before ramp push).
        if camera_near_cmd:
            self.inspect_near_pre_drop_frame(blobs, first_green_unlocked, carrying_casualty)

        # Compute general cluster centroid & forward-lane obstacle check from FAR view blobs.
        block_blobs = [b for b in blobs if b.label in ("green", "black", "orange", "cyan") and b.pixels >= 40]
        if block_blobs:
            avg_cx = sum(b.cx for b in block_blobs) / float(len(block_blobs))
            self.last_any_cluster_err_mrad = self.bearing_mrad(avg_cx)
            self.last_any_cluster_dist_mm = min(self.estimate_far_distance_mm(b.y2) for b in block_blobs)
        else:
            self.last_any_cluster_err_mrad = None
            self.last_any_cluster_dist_mm = 3000

        # Check narrow forward corridor (far_lane_roi) during home delivery so closed front bar
        # sidesteps cyan ALWAYS, and also sidesteps field bystanders that would cause FIRST_GREEN_VIOLATION
        # or WRONG_HALF when bulldozed into the safe zone!
        # IMPORTANT: Exclude blocks ALREADY inside safe zones / purple ramps (own delivered blocks!).
        zones_raw = [b for b in blobs if b.label in ("red_zone", "blue_zone")]
        ramps_raw = [b for b in blobs if b.label == "purple_ramp"]
        zone_excluded = self._collect_safe_zone_regions(zones_raw, ramps_raw) if self.spec.use_anti_wrong_half_home else []

        lx, ly, lw, lh = self.cfg.far_lane_roi
        avoid_labels = {"cyan"}
        if not first_green_unlocked:
            avoid_labels.update({"orange", "black", "green"})
        elif carrying_casualty:
            avoid_labels.update({"green", "black"})
        else:
            avoid_labels.add("orange")

        lane_hazard: Optional[int] = None
        lane_hazard_dist = 9999
        for b in blobs:
            if b.label not in avoid_labels:
                continue
            if zone_excluded and any(
                rx1 <= b.cx <= rx2 and ry1 <= b.y2 <= ry2 for rx1, ry1, rx2, ry2 in zone_excluded
            ):
                continue
            if _rects_intersect(b.x, b.y, b.w, b.h, lx, ly, lw, lh):
                d = self.estimate_far_distance_mm(b.y2)
                if d <= 400 and d < lane_hazard_dist:
                    lane_hazard_dist = d
                    lane_hazard = self.bearing_mrad(b.cx)
        self.last_lane_cyan_err_mrad = lane_hazard
        self.last_lane_hazard_dist_mm = lane_hazard_dist

        # Track closest near opponent blob for Strategy F active forward opponent evasion.
        opp_blobs = [b for b in blobs if b.label == "opponent" and b.pixels >= 400]
        if opp_blobs:
            closest_opp = max(opp_blobs, key=lambda ob: ob.y2)
            self.last_opp_err_mrad = self.bearing_mrad(closest_opp.cx)
            self.last_opp_y2 = closest_opp.y2
        else:
            self.last_opp_err_mrad = None
            self.last_opp_y2 = 0

        vis = super().process(blobs=blobs, **kwargs)

        # 1) Strategy D/E/F/G left-entry aiming bias for single-block / crowded grabs so target enters cleanly
        #    at ly ~ +22 mm (inside open mouth, clear of the 20 mm hook outer tip at y=+60 mm).
        if (
            self.spec.fast_isolated_grab
            and first_green_unlocked
            and (vis.target_type != TARGET_ORANGE_CASUALTY)
            and (not self.last_target_crowded)
            and (not self.last_target_cyan_near)
            and (not self.last_target_orange_near)
        ):
            # After first green is unlocked, genuinely isolated open-space green/black material blocks
            # (e.g. scattered by a wedge/collector opponent) can be aimed dead-center and grabbed directly
            # without 3.5 s hook pull-back, while solo 15-pt orange & 1st green keep full left-hook safety!
            single_mode = False
        elif self.spec.skip_hook_on_clean_multiload and first_green_unlocked and self._cur_max_materials >= 2:
            single_mode = (
                (vis.target_type == TARGET_ORANGE_CASUALTY)
                or self.last_target_cyan_near
                or self.last_target_orange_near
            )
        else:
            single_mode = (
                (not first_green_unlocked)
                or (vis.target_type == TARGET_ORANGE_CASUALTY)
                or self.last_target_crowded
                or (self._cur_max_materials <= 1)
            )
        self.last_target_is_single_mode = single_mode
        if (
            self.spec.left_hook_bias_mm > 0.0
            and (not camera_near_cmd)
            and (vis.flags & VIS_FLAG_TARGET_VALID)
            and single_mode
            and mission_state in (STATE_SEARCH_TARGET, STATE_APPROACH_TARGET)
        ):
            dist = max(175.0, float(vis.target_dist_mm))
            bias_mrad = int(round(math.atan2(self.spec.left_hook_bias_mm, dist) * 1000.0))
            vis = VisionState(
                frame_seq=vis.frame_seq,
                camera_view=vis.camera_view,
                target_type=vis.target_type,
                flags=vis.flags,
                target_err_x_mrad=max(-1500, min(1500, vis.target_err_x_mrad - bias_mrad)),
                target_dist_mm=vis.target_dist_mm,
                home_err_x_mrad=vis.home_err_x_mrad,
                home_dist_mm=vis.home_dist_mm,
                corral_green_cnt=vis.corral_green_cnt,
                corral_black_cnt=vis.corral_black_cnt,
                corral_orange_cnt=vis.corral_orange_cnt,
                corral_cyan_cnt=vis.corral_cyan_cnt,
                corral_unknown_cnt=vis.corral_unknown_cnt,
                confidence=vis.confidence,
            )

        # 2) Strategy E/F delivery-path obstacle sidestep + anti-WRONG_HALF final heading gate.
        if (
            self.spec.use_cyan_delivery_sidestep
            and (not camera_near_cmd)
            and mission_state == STATE_APPROACH_HOME
            and (vis.flags & VIS_FLAG_HOME_VALID)
            and vis.home_dist_mm > 220
            and lane_hazard is not None
        ):
            # In F (anti-wrong-half), steer within forward-drive cone (+/-165 mrad) so robot advances
            # diagonally around the obstacle instead of stopping at linear=0 and oscillating!
            if self.spec.use_anti_wrong_half_home:
                target_steer = -165 if lane_hazard >= 0 else 165
                new_home_err = target_steer if abs(vis.home_err_x_mrad) < 220 else vis.home_err_x_mrad
            else:
                steer_offset = -440 if lane_hazard >= 0 else 440
                new_home_err = max(-1500, min(1500, vis.home_err_x_mrad + steer_offset))
            vis = VisionState(
                frame_seq=vis.frame_seq,
                camera_view=vis.camera_view,
                target_type=vis.target_type,
                flags=vis.flags,
                target_err_x_mrad=vis.target_err_x_mrad,
                target_dist_mm=vis.target_dist_mm,
                home_err_x_mrad=new_home_err,
                home_dist_mm=vis.home_dist_mm,
                corral_green_cnt=vis.corral_green_cnt,
                corral_black_cnt=vis.corral_black_cnt,
                corral_orange_cnt=vis.corral_orange_cnt,
                corral_cyan_cnt=vis.corral_cyan_cnt,
                corral_unknown_cnt=vis.corral_unknown_cnt,
                confidence=vis.confidence,
            )

        if (
            self.spec.use_anti_wrong_half_home
            and (not camera_near_cmd)
            and mission_state == STATE_APPROACH_HOME
            and (vis.flags & VIS_FLAG_HOME_VALID)
            and lane_hazard is None
            and 0 < vis.home_dist_mm <= 195
            and abs(vis.home_err_x_mrad) > 125
        ):
            # Require <= +/-7.2 deg alignment before DROP_OPEN_AND_PUSH triggers (only when lane is clear).
            vis = VisionState(
                frame_seq=vis.frame_seq,
                camera_view=vis.camera_view,
                target_type=vis.target_type,
                flags=vis.flags,
                target_err_x_mrad=vis.target_err_x_mrad,
                target_dist_mm=vis.target_dist_mm,
                home_err_x_mrad=vis.home_err_x_mrad,
                home_dist_mm=215,
                corral_green_cnt=vis.corral_green_cnt,
                corral_black_cnt=vis.corral_black_cnt,
                corral_orange_cnt=vis.corral_orange_cnt,
                corral_cyan_cnt=vis.corral_cyan_cnt,
                corral_unknown_cnt=vis.corral_unknown_cnt,
                confidence=vis.confidence,
            )

        # 3) Ported from real-car feat/railzfh/closed-gate-drop-push: BMI088 smooth runway-approach alignment!
        #    Computes world line-of-sight angle deviation alpha = wrap(heading + vis_err - home_entry_heading)
        #    and adds a tapered steering bias (gain=0.80, capped to +/-runway_max_bias_rad, decaying linearly
        #    to 0 from 380 mm -> 220 mm) so oblique flank entries curve smoothly onto the perpendicular runway!
        if (
            self.spec.use_bmi088_runway_align
            and self.home_heading_valid
            and (not camera_near_cmd)
            and mission_state in (STATE_FIND_HOME, STATE_APPROACH_HOME)
            and (vis.flags & VIS_FLAG_HOME_VALID)
            and lane_hazard is None
            and vis.home_dist_mm > self.spec.runway_near_mm
        ):
            vis_err_rad = vis.home_err_x_mrad * 0.001
            if abs(vis_err_rad) <= 0.42:
                alpha = (self.imu_heading_rad + vis_err_rad) - self.home_entry_heading_rad
                while alpha > math.pi:
                    alpha -= 2.0 * math.pi
                while alpha < -math.pi:
                    alpha += 2.0 * math.pi
                if abs(alpha) <= 1.80:
                    span_mm = max(1.0, self.spec.runway_far_mm - self.spec.runway_near_mm)
                    dist_w = min(1.0, max(0.0, (vis.home_dist_mm - self.spec.runway_near_mm) / span_mm))
                    raw_bias = max(
                        -self.spec.runway_max_bias_rad,
                        min(self.spec.runway_max_bias_rad, self.spec.runway_gain * alpha),
                    )
                    bias_mrad = int(round(dist_w * raw_bias * 1000.0))
                    new_err = max(-1500, min(1500, vis.home_err_x_mrad + bias_mrad))
                    vis = VisionState(
                        frame_seq=vis.frame_seq,
                        camera_view=vis.camera_view,
                        target_type=vis.target_type,
                        flags=vis.flags,
                        target_err_x_mrad=vis.target_err_x_mrad,
                        target_dist_mm=vis.target_dist_mm,
                        home_err_x_mrad=new_err,
                        home_dist_mm=vis.home_dist_mm,
                        corral_green_cnt=vis.corral_green_cnt,
                        corral_black_cnt=vis.corral_black_cnt,
                        corral_orange_cnt=vis.corral_orange_cnt,
                        corral_cyan_cnt=vis.corral_cyan_cnt,
                        corral_unknown_cnt=vis.corral_unknown_cnt,
                        confidence=vis.confidence,
                    )

        if (
            self.spec.use_pre_drop_near_check
            and (not camera_near_cmd)
            and mission_state == STATE_APPROACH_HOME
            and (vis.flags & VIS_FLAG_HOME_VALID)
            and (not self.pre_drop_verified)
            and 0 < vis.home_dist_mm <= 205
        ):
            # Hold home_dist_mm just outside DROP_OPEN_AND_PUSH threshold (190 mm) until closed-gate
            # NEAR pre-drop safety inspection confirms corral & front-of-bar area are cyan-free!
            vis = VisionState(
                frame_seq=vis.frame_seq,
                camera_view=vis.camera_view,
                target_type=vis.target_type,
                flags=vis.flags,
                target_err_x_mrad=vis.target_err_x_mrad,
                target_dist_mm=vis.target_dist_mm,
                home_err_x_mrad=vis.home_err_x_mrad,
                home_dist_mm=205,
                corral_green_cnt=vis.corral_green_cnt,
                corral_black_cnt=vis.corral_black_cnt,
                corral_orange_cnt=vis.corral_orange_cnt,
                corral_cyan_cnt=vis.corral_cyan_cnt,
                corral_unknown_cnt=vis.corral_unknown_cnt,
                confidence=vis.confidence,
            )

        return vis


def _is_legal_open_pocket(counts: Dict[str, int], first_green_unlocked: bool, max_materials: int) -> bool:
    g, b, o, c = counts["green"], counts["black"], counts["orange"], counts["cyan"]
    if c > 0:
        return False
    if not first_green_unlocked:
        return g == 1 and b == 0 and o == 0
    if o > 0:
        return o == 1 and g == 0 and b == 0
    return 1 <= (g + b) <= max(1, min(3, max_materials))


class TacticalSilSimulator:
    """Closed-loop SIL runner for Strategy A/B/C/D/E on identical physics, vision, and referee."""

    def __init__(
        self,
        scenario: ScenarioConfig,
        strategy_code: str = "A",
        vision_config_path: Optional[Path] = None,
    ) -> None:
        if strategy_code not in STRATEGIES:
            raise ValueError(f"Unknown strategy {strategy_code!r}; expected one of {sorted(STRATEGIES)}")
        self.spec = STRATEGIES[strategy_code]
        # Respect strategy's post-first-green LOAD setting while keeping identical arena/seed/profile.
        self.scenario = ScenarioConfig(
            team=scenario.team,
            start_zone=scenario.start_zone,
            max_materials_per_trip=self.spec.max_materials_after_unlock,
            layout=scenario.layout,
            profile_name=scenario.profile_name,
            seed=scenario.seed,
            duration_s=scenario.duration_s,
            physics_dt_ms=scenario.physics_dt_ms,
            vision_period_ms=scenario.vision_period_ms,
            start_heading_mode=scenario.start_heading_mode,
            geometry=scenario.geometry,
            custom_profile=scenario.custom_profile,
        )
        self.profile = self.scenario.resolved_profile()
        self.rng = random.Random(self.scenario.seed)

        cfg_path = vision_config_path or (REPO_ROOT / "maixcam" / "config.json")
        self.vision_cfg = RescueVisionConfig.load(cfg_path)
        if self.spec.use_calibrated_corral_roi:
            # Align in-memory vision config to real-photo calibrated 57 deg lens & full corral interior
            # without modifying maixcam/config.json on disk (Baseline A keeps unmodified config.json).
            self.vision_cfg.camera_hfov_deg = self.scenario.geometry.camera_hfov_deg
            self.vision_cfg.near_corral_roi = list(_REAL_NEAR_CORRAL_ROI)
        self.vision_cfg.validate()

        self.arena = Arena2D(self.scenario, self.rng)
        self.camera = Camera25D(self.scenario.geometry, self.profile, self.rng)
        self.drain = MaixcamDrainModel(drain_depth=5)
        self.processor = TacticalVisionProcessor(self.vision_cfg, self.spec)
        self.fw = SilFirmwareSession()

        self.fw.set_config(
            team=self.scenario.team,
            start_zone=self.scenario.start_zone,
            run_mode=0,
            max_materials=self.scenario.max_materials_per_trip,
        )
        if self.spec.enable_turn_pi or self.spec.drop_push_min_m > 0.0:
            self.fw.set_tactic_override(
                active=False,
                enable_turn_pi=self.spec.enable_turn_pi,
                drop_push_min_m=self.spec.drop_push_min_m,
            )

    def close(self) -> None:
        self.fw.close()

    def run(
        self,
        on_frame: Optional[Callable[["TacticalSilSimulator", SimFrameSnapshot], bool]] = None,
    ) -> SimRunReport:
        dt_ms = self.scenario.physics_dt_ms
        vis_period_ms = self.scenario.vision_period_ms
        hb_period_ms = 200
        tel_period_ms = 50
        max_match_ms = int(round(self.scenario.duration_s * 1000.0))

        contact = StepContactFeedback()
        latest_tel_flags = 0
        latest_mission_state = STATE_PRE_MATCH
        latest_vis: Optional[VisionState] = None
        latest_proj: Optional[ProjectedView] = None
        last_fw: Optional[FirmwareStepResult] = None

        next_hb_ms = 0
        next_tel_ms = 0
        next_vis_ms = 0
        next_launch_try_ms = 450

        launched = False
        match_start_wall_ms: Optional[int] = None
        state_time_ms: Dict[int, int] = {}
        transition_counts: Dict[str, int] = {}
        events: List[Tuple[int, str]] = []

        cur_state_streak_state = STATE_PRE_MATCH
        cur_state_streak_ms = 0
        longest_state_name = "PRE_MATCH"
        longest_state_ms = 0

        trips_to_drop = 0
        inspect_attempts = 0
        backout_count = 0
        escape_count = 0
        search_approach_bounces = 0
        find_home_approach_bounces = 0
        vision_sent = 0
        vision_dropped = 0
        fault_stop_from: Optional[str] = None
        fault_stop_time_ms: Optional[int] = None

        # Tactical maneuver state machine (purely observation-driven).
        maneuver: Optional[str] = None
        man_start_ms: int = 0
        man_sub: int = 0
        man_dir: float = 1.0
        man_clear_streak: int = 0
        man_clear_window: List[bool] = []
        man_last_vis_seq: int = -1
        man_yaw_start: float = 0.0
        man_odom_m: float = 0.0
        man_keep_gate_closed: bool = False
        opening_ram_done: bool = False
        last_sweep_ms: int = -10000
        last_opp_evade_ms: int = -10000
        last_lane_dodge_ms: int = -10000
        last_blind_evade_ms: int = -10000
        last_opp_zone_seen_ms: int = -10000
        pre_drop_verified_until_ms: int = 0
        pre_drop_frames_ok: int = 0
        pre_drop_dodge_count: int = 0
        closed_drop_turn_sign: float = 1.0
        closed_drop_eff_push_m: float = 0.40
        closed_drop_eff_rev_m: float = 0.35
        blind_contact_ms: int = 0
        blind_shove_ms: int = 0
        blind_shove_dir: float = 1.0
        blind_alt_sign: float = 1.0
        swept_since_last_inspect: bool = False
        recent_rejects: int = 0
        sweep_dir_sign: float = 1.0
        hook_active_single_mode: bool = True

        # Roadmap P1: known launch N/S axis prior from start_zone (Z1/Z2 launch South, Z3/Z4 launch North)
        # combined with onboard BMI088 relative yaw (zero ground truth!).
        # For Red (North zone): Z1/Z2 need +pi from launch heading; Z3/Z4 need 0 from launch heading.
        # For Blue (South zone): Z1/Z2 need 0 from launch heading; Z3/Z4 need +pi from launch heading.
        launch_faces_south = self.scenario.start_zone in (1, 2)
        home_is_north = self.scenario.team == 1  # TEAM_RED = 1
        home_rel_yaw_prior = math.pi if (launch_faces_south == home_is_north) else 0.0
        launch_imu_yaw: float = 0.0
        imu_home_turn_done_for_trip: bool = False
        zupt_bias_rad_s: float = 0.0
        zupt_bias_samples: int = 0
        zupt_corr_rad: float = 0.0
        prev_raw_imu_rad: Optional[float] = None
        corr_imu_heading_rad: float = 0.0

        def wrap_pi(a: float) -> float:
            while a > math.pi:
                a -= 2.0 * math.pi
            while a < -math.pi:
                a += 2.0 * math.pi
            return a
        def set_ovr(**kw) -> None:
            self.fw.set_tactic_override(
                enable_turn_pi=self.spec.enable_turn_pi,
                drop_push_min_m=self.spec.drop_push_min_m,
                **kw,
            )

        def start_maneuver(name: str, now_ms: int, direction: float = 1.0, keep_gate: bool = False) -> None:
            nonlocal maneuver, man_start_ms, man_sub, man_dir, man_clear_streak, man_clear_window
            nonlocal man_yaw_start, man_odom_m, man_keep_gate_closed
            maneuver = name
            man_start_ms = now_ms
            man_sub = 0
            man_dir = direction
            man_clear_streak = 0
            man_clear_window = []
            man_yaw_start = last_fw.imu_heading_rad if last_fw is not None else 0.0
            man_odom_m = 0.0
            man_keep_gate_closed = keep_gate
            events.append((now_ms, f"TACTIC:{name}"))

        def release_maneuver(fast_exit_mode: int = 0) -> None:
            nonlocal maneuver
            maneuver = None
            set_ovr(active=False, fast_exit_mode=fast_exit_mode)

        def send_reject_frame_for_inspect_exit() -> None:
            """Advance monotonic frame_seq with an explicit NEAR reject so INSPECT transitions to BACK_OUT."""
            self.processor._frame_seq = (self.processor._frame_seq + 1) & 0xFFFF
            rej = VisionState(
                frame_seq=self.processor._frame_seq,
                camera_view=CAMERA_VIEW_NEAR,
                target_type=0,
                flags=0,
                target_err_x_mrad=0,
                target_dist_mm=0,
                home_err_x_mrad=0,
                home_dist_mm=0,
                corral_green_cnt=0,
                corral_black_cnt=0,
                corral_orange_cnt=0,
                corral_cyan_cnt=1,
                corral_unknown_cnt=0,
                confidence=90,
            )
            self.fw.send_vision_state(rej)

        now_ms = 0
        hard_limit_ms = max_match_ms + 5000

        try:
            while now_ms < hard_limit_ms:
                # 0. Update active tactical override command before stepping firmware/plant.
                if maneuver is not None and last_fw is not None:
                    elapsed_m = now_ms - man_start_ms
                    if maneuver == "B_RAM":
                        if man_sub == 0:
                            # Aim toward center cluster with open gate & FAR view.
                            err = self.processor.last_any_cluster_err_mrad
                            if err is not None and abs(err) <= 130:
                                man_sub = 1
                                man_start_ms = now_ms
                                self.fw.set_tactic_override(
                                    active=True, gate_closed=True, camera_near=False,
                                    enable_turn_pi=self.spec.enable_turn_pi, vx_mps=0.0, omega_rad_s=0.0,
                                )
                            elif elapsed_m >= 4500:
                                opening_ram_done = True
                                release_maneuver(0)
                            else:
                                w = (0.75 if err >= 0 else -0.75) if err is not None else 0.90
                                self.fw.set_tactic_override(
                                    active=True, gate_closed=False, camera_near=False,
                                    enable_turn_pi=self.spec.enable_turn_pi, vx_mps=0.0, omega_rad_s=w,
                                )
                        elif man_sub == 1:
                            # Wait 250ms for gate close, then ram straight into pile at 0.19 m/s.
                            if elapsed_m < 250:
                                self.fw.set_tactic_override(
                                    active=True, gate_closed=True, camera_near=False,
                                    enable_turn_pi=self.spec.enable_turn_pi, vx_mps=0.0, omega_rad_s=0.0,
                                )
                            elif elapsed_m < 4200 and not last_fw.stalled:
                                err = self.processor.last_any_cluster_err_mrad
                                w = max(-0.4, min(0.4, 0.0012 * err)) if err is not None else 0.0
                                self.fw.set_tactic_override(
                                    active=True, gate_closed=True, camera_near=False,
                                    enable_turn_pi=self.spec.enable_turn_pi, vx_mps=0.19, omega_rad_s=w,
                                )
                            else:
                                man_sub = 2
                                man_start_ms = now_ms
                                self.fw.set_tactic_override(
                                    active=True, gate_closed=False, camera_near=False,
                                    enable_turn_pi=self.spec.enable_turn_pi, vx_mps=-0.13, omega_rad_s=0.0,
                                )
                        else:
                            # Reverse out & open gate.
                            if elapsed_m < 1900:
                                self.fw.set_tactic_override(
                                    active=True, gate_closed=False, camera_near=False,
                                    enable_turn_pi=self.spec.enable_turn_pi, vx_mps=-0.13, omega_rad_s=0.0,
                                )
                            else:
                                opening_ram_done = True
                                release_maneuver(0)

                    elif maneuver == "IMU_HOME_TURN":
                        # Roadmap P1: shortest-way turn toward own N/S safe zone using onboard BMI088 heading prior;
                        # hands off immediately to vision once VIS_FLAG_HOME_VALID locks on or heading aligns!
                        home_seen = (
                            latest_vis is not None
                            and latest_vis.camera_view == CAMERA_VIEW_FAR
                            and bool(latest_vis.flags & VIS_FLAG_HOME_VALID)
                        )
                        target_imu = launch_imu_yaw + home_rel_yaw_prior
                        yaw_err = wrap_pi(target_imu - corr_imu_heading_rad)
                        if home_seen or abs(yaw_err) <= 0.32 or elapsed_m >= 2800:
                            imu_home_turn_done_for_trip = True
                            release_maneuver(0)
                        else:
                            w_cmd = 0.95 if yaw_err >= 0.0 else -0.95
                            set_ovr(active=True, gate_closed=True, camera_near=False, vx_mps=0.0, omega_rad_s=w_cmd)

                    elif maneuver == "BLIND_UNSTICK":
                        # Zero-YOLO-opponent-label cargo-aware blind physical contact evasion:
                        # - When CARRYING cargo (gate closed, FIND_HOME/APPROACH_HOME): 3-phase lateral bypass
                        #   arc routes around an invisible blocker (harasser / wide_plow) instead of slamming
                        #   back into it, inhibiting forward arc whenever opponent safe zone is near!
                        # - When EMPTY-HANDED (SEARCH/APPROACH_TARGET): crisp 560 ms back+turn ONLY (zero
                        #   blind forward lunge so we never wander into opp_zone or scatter targets).
                        opp_zone_near = (now_ms - last_opp_zone_seen_ms) < 1200 or (
                            latest_vis is not None
                            and bool(latest_vis.flags & VIS_FLAG_OPPONENT_ZONE_NEAR)
                        )
                        if not man_keep_gate_closed:
                            if elapsed_m < 560:
                                set_ovr(
                                    active=True,
                                    gate_closed=False,
                                    camera_near=False,
                                    vx_mps=-0.12,
                                    omega_rad_s=man_dir * 0.90,
                                )
                            else:
                                last_blind_evade_ms = now_ms
                                blind_contact_ms = 0
                                blind_shove_ms = 0
                                release_maneuver(0)
                        elif elapsed_m < 480:
                            set_ovr(
                                active=True,
                                gate_closed=True,
                                camera_near=False,
                                vx_mps=-0.11,
                                omega_rad_s=man_dir * 0.85,
                            )
                        elif elapsed_m < 1050:
                            if opp_zone_near:
                                set_ovr(
                                    active=True,
                                    gate_closed=True,
                                    camera_near=False,
                                    vx_mps=-0.08,
                                    omega_rad_s=man_dir * 0.95,
                                )
                            else:
                                set_ovr(
                                    active=True,
                                    gate_closed=True,
                                    camera_near=False,
                                    vx_mps=0.13,
                                    omega_rad_s=-man_dir * 0.30,
                                )
                        elif elapsed_m < 1350:
                            set_ovr(
                                active=True,
                                gate_closed=True,
                                camera_near=False,
                                vx_mps=-0.04 if opp_zone_near else 0.05,
                                omega_rad_s=(man_dir * 0.95) if opp_zone_near else (-man_dir * 0.70),
                            )
                        else:
                            last_blind_evade_ms = now_ms
                            blind_contact_ms = 0
                            blind_shove_ms = 0
                            release_maneuver(0)

                    elif maneuver == "LANE_DODGE":
                        # Crisp closed-gate forward diagonal arc around a cyan/bystander dead ahead in APPROACH_HOME.
                        if elapsed_m < 420:
                            set_ovr(active=True, gate_closed=True, camera_near=False, vx_mps=0.02, omega_rad_s=man_dir * 0.90)
                        elif elapsed_m < 1250:
                            set_ovr(active=True, gate_closed=True, camera_near=False, vx_mps=0.14, omega_rad_s=0.0)
                        elif elapsed_m < 1650:
                            set_ovr(active=True, gate_closed=True, camera_near=False, vx_mps=0.06, omega_rad_s=-man_dir * 0.85)
                        else:
                            last_lane_dodge_ms = now_ms
                            release_maneuver(0)

                    elif maneuver == "PRE_DROP_CHECK":
                        # Strategy H: stay CLOSED-GATE, pitch down to full NEAR (50.2 deg) right before ramp
                        # drop push, inspect entire calibrated corral interior + strip directly ahead of closed
                        # front bar for CYAN hazards! Never open gate while firmware remains in APPROACH_HOME.
                        if man_sub == 0:
                            set_ovr(active=True, gate_closed=True, camera_near=True, vx_mps=0.0, omega_rad_s=0.0)
                            cur_seq = latest_vis.frame_seq if latest_vis is not None else -1
                            if (
                                last_fw.pitch_us <= 940
                                and latest_vis is not None
                                and latest_vis.camera_view == CAMERA_VIEW_NEAR
                                and cur_seq != man_last_vis_seq
                            ):
                                man_last_vis_seq = cur_seq
                                c_cnts = self.processor.last_pre_drop_corral_counts
                                front_cyan = self.processor.last_pre_drop_front_cyan
                                front_conflict = self.processor.last_pre_drop_front_conflict
                                haz_err = self.processor.last_pre_drop_hazard_err_mrad
                                # Hard block if ANY cyan inside corral or directly ahead of closed front bar!
                                # For closed-gate ramp push, ALSO block any stray conflicting block in front
                                # of the closed front bar (which sits 60 mm ahead of our cargo and would cross
                                # into the safe zone first -> FIRST_GREEN_VIOLATION / WRONG_HALF!).
                                block_conflict = (
                                    self.spec.use_closed_gate_drop_push
                                    and front_conflict
                                    and pre_drop_dodge_count < 2
                                )
                                if c_cnts["cyan"] > 0 or front_cyan or block_conflict:
                                    pre_drop_dodge_count += 1
                                    dodge_dir = -1.0 if haz_err >= 0 else 1.0
                                    start_maneuver("PRE_DROP_DODGE", now_ms, direction=dodge_dir, keep_gate=True)
                                else:
                                    pre_drop_frames_ok += 1
                                    if pre_drop_frames_ok >= 2:
                                        man_sub = 1
                                        man_start_ms = now_ms
                            elif elapsed_m >= 950:
                                if self.processor.last_pre_drop_front_cyan or self.processor.last_pre_drop_corral_counts["cyan"] > 0:
                                    dodge_dir = -1.0 if self.processor.last_pre_drop_hazard_err_mrad >= 0 else 1.0
                                    start_maneuver("PRE_DROP_DODGE", now_ms, direction=dodge_dir, keep_gate=True)
                                else:
                                    man_sub = 1
                                    man_start_ms = now_ms
                        else:
                            # Lift camera back to FAR while keeping gate closed; wait for actual FAR frame
                            # before releasing so APPROACH_HOME never bounces into FIND_HOME/IMU_HOME_TURN!
                            set_ovr(active=True, gate_closed=True, camera_near=False, vx_mps=0.0, omega_rad_s=0.0)
                            far_ready = (
                                latest_vis is not None
                                and latest_vis.camera_view == CAMERA_VIEW_FAR
                                and last_fw.pitch_us >= 1260
                            )
                            if (far_ready and elapsed_m >= 220) or elapsed_m >= 700:
                                pre_drop_verified_until_ms = now_ms + 3500
                                self.processor.pre_drop_verified = True
                                release_maneuver(0)

                    elif maneuver == "PRE_DROP_DODGE":
                        # Crisp closed-gate back-off & lateral sidestep away from front cyan hazard.
                        if elapsed_m < 620:
                            set_ovr(active=True, gate_closed=True, camera_near=False, vx_mps=-0.12, omega_rad_s=man_dir * 0.72)
                        elif elapsed_m < 1260:
                            set_ovr(active=True, gate_closed=True, camera_near=False, vx_mps=0.13, omega_rad_s=-man_dir * 0.25)
                        elif elapsed_m < 1600:
                            set_ovr(active=True, gate_closed=True, camera_near=False, vx_mps=0.03, omega_rad_s=-man_dir * 0.80)
                        else:
                            last_lane_dodge_ms = now_ms
                            release_maneuver(0)

                    elif maneuver == "CLOSED_DROP_PUSH":
                        # Ported from real-car feat/railzfh/closed-gate-drop-push:
                        # Sub 0: Keep gate CLOSED (1513 us) while pushing 0.40 m over 20 mm purple ramp;
                        # Sub 1: Stop wheels, lift movable L-bar (2100 us) & wait gate_settled;
                        # Sub 2: Reverse -0.35 m cleanly out (straight or gentle left-arc to avoid 20 mm hook drag);
                        # Sub 3: Execute 150-deg IMU turn away, then hand off via fast_exit_mode=4 to credit delivery!
                        if man_sub == 0:
                            # Mirror real-car Class_Chassis_Drive::Start_Distance() BMI088 heading hold
                            # during closed-gate ramp push so uneven ramp drag / block hits never twist us
                            # across the black divider into WRONG_HALF!
                            man_odom_m += 0.5 * 0.0261 * (last_fw.wheel_speed_r + last_fw.wheel_speed_l) * (dt_ms * 0.001)
                            push_v = 0.185 if self.spec.closed_drop_fast else 0.165
                            hold_w = max(-0.65, min(0.65, 2.0 * (man_yaw_start - last_fw.imu_heading_rad)))
                            if man_odom_m >= closed_drop_eff_push_m or last_fw.stalled or elapsed_m >= 3800:
                                man_sub = 1
                                man_start_ms = now_ms
                                set_ovr(active=True, gate_closed=False, camera_near=False, vx_mps=0.0, omega_rad_s=0.0)
                            else:
                                set_ovr(active=True, gate_closed=True, camera_near=False, vx_mps=push_v, omega_rad_s=hold_w)
                        elif man_sub == 1:
                            set_ovr(active=True, gate_closed=False, camera_near=False, vx_mps=0.0, omega_rad_s=0.0)
                            if (
                                (last_fw.wheels_still and last_fw.gate_us >= 2050 and last_fw.gate_settled)
                                or elapsed_m >= 1000
                            ):
                                man_sub = 2
                                man_start_ms = now_ms
                                man_odom_m = 0.0
                                man_yaw_start = last_fw.imu_heading_rad
                        elif man_sub == 2:
                            man_odom_m += 0.5 * 0.0261 * (last_fw.wheel_speed_r + last_fw.wheel_speed_l) * (dt_ms * 0.001)
                            rev_v = -0.165 if self.spec.closed_drop_fast else -0.135
                            if abs(self.spec.closed_drop_rev_omega) > 1e-3 and man_odom_m > -0.09:
                                # Brief 90 mm (~5 deg) left-unhook nudge clears the 20 mm left hook without
                                # swinging the rear chassis into the safe-zone divider or neighboring blocks!
                                rev_w = self.spec.closed_drop_rev_omega
                                man_yaw_start = last_fw.imu_heading_rad
                            else:
                                rev_w = max(-0.55, min(0.55, 1.8 * (man_yaw_start - last_fw.imu_heading_rad)))
                            if man_odom_m <= -closed_drop_eff_rev_m or elapsed_m >= 3400:
                                man_sub = 3
                                man_start_ms = now_ms
                                man_yaw_start = last_fw.imu_heading_rad
                                set_ovr(active=True, gate_closed=False, camera_near=False, vx_mps=0.0, omega_rad_s=0.0)
                            else:
                                set_ovr(
                                    active=True,
                                    gate_closed=False,
                                    camera_near=False,
                                    vx_mps=rev_v,
                                    omega_rad_s=rev_w,
                                )
                        else:
                            yaw_delta = abs(last_fw.imu_heading_rad - man_yaw_start)
                            turn_goal = 2.40 if self.spec.closed_drop_fast else 2.55
                            turn_w = 1.15 if self.spec.closed_drop_fast else 0.95
                            if yaw_delta >= turn_goal or elapsed_m >= 4000:
                                release_maneuver(fast_exit_mode=4)
                            else:
                                set_ovr(
                                    active=True,
                                    gate_closed=False,
                                    camera_near=False,
                                    vx_mps=0.0,
                                    omega_rad_s=man_dir * turn_w,
                                )

                    elif maneuver == "OPP_EVADE":
                        # Active forward opponent evasion using ONLY camera opponent blob (keeps gate closed if carrying).
                        if elapsed_m < 650:
                            set_ovr(
                                active=True,
                                gate_closed=man_keep_gate_closed,
                                camera_near=False,
                                vx_mps=-0.09,
                                omega_rad_s=man_dir * 0.90,
                            )
                        elif elapsed_m < 1050:
                            set_ovr(
                                active=True,
                                gate_closed=man_keep_gate_closed,
                                camera_near=False,
                                vx_mps=0.04,
                                omega_rad_s=man_dir * 0.75,
                            )
                        else:
                            last_opp_evade_ms = now_ms
                            release_maneuver(0)

                    elif maneuver == "C_SWEEP":
                        # Closed-frame corner rotation sweep beside cluster edge (Idea 1).
                        if man_sub == 0:
                            # Close gate and offset slightly at cluster edge so front corner sweeps outer 1-2 blocks.
                            yaw_delta = abs(last_fw.imu_heading_rad - man_yaw_start)
                            sub0_done = (
                                (yaw_delta >= 0.24 or elapsed_m >= 620)
                                if self.spec.use_slip_adaptive_hook
                                else (elapsed_m >= 550)
                            )
                            if not sub0_done:
                                set_ovr(
                                    active=True, gate_closed=True, camera_near=False,
                                    vx_mps=0.035, omega_rad_s=-man_dir * 0.60,
                                )
                            else:
                                man_sub = 1
                                man_start_ms = now_ms
                                man_yaw_start = last_fw.imu_heading_rad
                        elif man_sub == 1:
                            # Sharp ~65 deg closed-frame sweep across outer corner blocks (IMU-measured in F).
                            yaw_delta = abs(last_fw.imu_heading_rad - man_yaw_start)
                            sub1_done = (
                                (yaw_delta >= 1.15 or elapsed_m >= 1650 or last_fw.stalled)
                                if self.spec.use_slip_adaptive_hook
                                else (elapsed_m >= 1300 or last_fw.stalled)
                            )
                            if not sub1_done:
                                set_ovr(
                                    active=True, gate_closed=True, camera_near=False,
                                    vx_mps=0.02, omega_rad_s=man_dir * 0.95,
                                )
                            else:
                                man_sub = 2
                                man_start_ms = now_ms
                        elif man_sub == 2:
                            # Open gate & back off gently while swinging back toward freshly isolated edge blocks.
                            if elapsed_m < 900:
                                set_ovr(
                                    active=True, gate_closed=False, camera_near=False,
                                    vx_mps=-0.10, omega_rad_s=-man_dir * 0.45,
                                )
                            else:
                                last_sweep_ms = now_ms
                                swept_since_last_inspect = True
                                recent_rejects = 0
                                if last_fw.mission_state == STATE_INSPECT_CORRAL and self.spec.use_zero_freeze_exit:
                                    # Enter INSPECT Sub 1 first (fast_exit_mode=1), then inject reject frame next tick.
                                    set_ovr(active=False, fast_exit_mode=1)
                                    maneuver = "F_FAST_ABORT"
                                    man_start_ms = now_ms
                                elif last_fw.mission_state == STATE_BACK_OUT_SEPARATE:
                                    release_maneuver(2)
                                else:
                                    release_maneuver(0)

                    elif maneuver == "LEFT_BACKOUT":
                        # Anti-oscillation left-arc shed (releases blocks off 20 mm left hook out open right side)
                        # followed by unidirectional ~65 deg re-angle to attack a fresh face of the cluster.
                        if man_sub == 0:
                            if elapsed_m < 260:
                                set_ovr(active=True, gate_closed=False, camera_near=False, vx_mps=0.0, omega_rad_s=0.0)
                            elif elapsed_m < 1650:
                                # Simultaneous reverse + LEFT turn (+omega) cleanly dumps even cyan off 20 mm hook.
                                set_ovr(active=True, gate_closed=False, camera_near=False, vx_mps=-0.11, omega_rad_s=+0.52)
                            else:
                                man_sub = 1
                                man_start_ms = now_ms
                                man_yaw_start = last_fw.imu_heading_rad
                        elif man_sub == 1:
                            # Unidirectional large turn (~60 deg) instead of +/-25.8 deg oscillation.
                            yaw_delta = abs(last_fw.imu_heading_rad - man_yaw_start)
                            sub1_done = (
                                (yaw_delta >= 1.05 or elapsed_m >= 1450)
                                if self.spec.use_slip_adaptive_hook
                                else (elapsed_m >= 1100)
                            )
                            if not sub1_done:
                                set_ovr(active=True, gate_closed=False, camera_near=False, vx_mps=0.0, omega_rad_s=+0.95)
                            else:
                                release_maneuver(2)

                    elif maneuver == "D_HOOK":
                        # Verified 3-phase 20 mm left-hook single-block extraction (respecting 1150 us open-gate interlock!):
                        # Sub 0: Open-gate creep to seat target behind 20 mm hook (lx ~ 170 mm).
                        # Sub 1: Right-pivot seat sliding target flush into (175, +54).
                        # Sub 2: Simultaneous Rev+Right pull (vx = -0.11, omega = -0.45) watching 1150 us right-sweep ROI.
                        # Sub 3: Stop & drop orange L-arm (1513 us), hand off directly to mission INSPECT Sub 1 verify!
                        if man_sub == 0:
                            # Onboard wheel encoder distance (wheel_radius_m = 0.0261 m).
                            man_odom_m += 0.5 * 0.0261 * (last_fw.wheel_speed_r + last_fw.wheel_speed_l) * (dt_ms * 0.001)
                            creep_done = (
                                (man_odom_m >= 0.092 or elapsed_m >= 1150 or last_fw.stalled)
                                if self.spec.use_slip_adaptive_hook
                                else (elapsed_m >= 720 or last_fw.stalled)
                            )
                            if not creep_done:
                                set_ovr(
                                    active=True, gate_closed=False, camera_near=False, pitch_us=1150,
                                    vx_mps=0.11, omega_rad_s=0.0,
                                )
                            else:
                                man_sub = 1
                                man_start_ms = now_ms
                                man_yaw_start = last_fw.imu_heading_rad
                        elif man_sub == 1:
                            yaw_delta = abs(last_fw.imu_heading_rad - man_yaw_start)
                            seat_done = (
                                (yaw_delta >= 0.21 or elapsed_m >= 680)
                                if self.spec.use_slip_adaptive_hook
                                else (elapsed_m >= 320)
                            )
                            if not seat_done:
                                set_ovr(
                                    active=True, gate_closed=False, camera_near=False, pitch_us=1150,
                                    vx_mps=0.0, omega_rad_s=-0.75,
                                )
                            else:
                                man_sub = 2
                                man_start_ms = now_ms
                                man_clear_streak = 0
                                man_clear_window = []
                                man_last_vis_seq = latest_vis.frame_seq if latest_vis is not None else -1
                        elif man_sub == 2:
                            # Pull backward + right while monitoring open-gate 1150 us pocket & right-sweep clearance.
                            cur_seq = latest_vis.frame_seq if latest_vis is not None else -1
                            if cur_seq != man_last_vis_seq and elapsed_m >= 480:
                                man_last_vis_seq = cur_seq
                                cnts = self.processor.last_open_pocket_counts
                                legal = _is_legal_open_pocket(
                                    cnts,
                                    last_fw.first_green_unlocked,
                                    self.scenario.max_materials_per_trip,
                                )
                                frame_ok = legal and self.processor.last_open_right_clear
                                if self.spec.use_slip_adaptive_hook:
                                    # Fail-closed immediately on any cyan; tolerate 1-frame miss jitter via 2-of-3 window.
                                    if cnts["cyan"] > 0 or not self.processor.last_open_right_clear:
                                        man_clear_window.clear()
                                    else:
                                        man_clear_window.append(frame_ok)
                                        if len(man_clear_window) > 3:
                                            man_clear_window.pop(0)
                                    man_clear_streak = sum(1 for ok in man_clear_window if ok)
                                else:
                                    man_clear_streak = (man_clear_streak + 1) if frame_ok else 0

                            if man_clear_streak >= 2:
                                man_sub = 3
                                man_start_ms = now_ms
                                set_ovr(
                                    active=True, gate_closed=True, camera_near=True, pitch_us=0,
                                    vx_mps=0.0, omega_rad_s=0.0,
                                )
                            elif elapsed_m < (1650 if self.spec.use_slip_adaptive_hook else 1750):
                                set_ovr(
                                    active=True, gate_closed=False, camera_near=False, pitch_us=1150,
                                    vx_mps=-0.11, omega_rad_s=-0.45,
                                )
                            else:
                                # Check if pocket is legal right at timeout even if single frame jittered.
                                legal = _is_legal_open_pocket(
                                    self.processor.last_open_pocket_counts,
                                    last_fw.first_green_unlocked,
                                    self.scenario.max_materials_per_trip,
                                )
                                if legal and self.processor.last_open_right_clear:
                                    man_sub = 3
                                    man_start_ms = now_ms
                                    set_ovr(
                                        active=True, gate_closed=True, camera_near=True, pitch_us=0,
                                        vx_mps=0.0, omega_rad_s=0.0,
                                    )
                                else:
                                    # Failed extraction: in F, if pile is jammed (recent_rejects >= 1), immediately
                                    # run C_SWEEP RIGHT AT THE CLUSTER EDGE instead of backing into empty air first!
                                    recent_rejects += 1
                                    if (
                                        self.spec.use_zero_freeze_exit
                                        and self.spec.use_closed_corner_sweep
                                        and recent_rejects >= 2
                                        and (now_ms - last_sweep_ms) >= 5000
                                    ):
                                        sweep_dir_sign = -sweep_dir_sign
                                        start_maneuver("C_SWEEP", now_ms, direction=sweep_dir_sign)
                                    else:
                                        man_sub = 4
                                        man_start_ms = now_ms
                                        man_yaw_start = last_fw.imu_heading_rad
                        elif man_sub == 3:
                            # Stop & drop orange L-arm; once wheels stopped & gate settled, hand back to INSPECT Sub 1!
                            set_ovr(
                                active=True, gate_closed=True, camera_near=True, pitch_us=0,
                                vx_mps=0.0, omega_rad_s=0.0,
                            )
                            if elapsed_m >= 450 and last_fw.wheels_still:
                                release_maneuver(fast_exit_mode=1)
                        else:
                            # Sub 4: clean left-arc shed on failed hook pull, then exit INSPECT -> SEARCH.
                            shed_ms = 850 if self.spec.use_zero_freeze_exit else 1100
                            turn_end_ms = 1650 if self.spec.use_zero_freeze_exit else 2100
                            if elapsed_m < shed_ms:
                                set_ovr(
                                    active=True, gate_closed=False, camera_near=False, pitch_us=0,
                                    vx_mps=-0.11, omega_rad_s=+0.55,
                                )
                            elif elapsed_m < turn_end_ms:
                                set_ovr(
                                    active=True, gate_closed=False, camera_near=False, pitch_us=0,
                                    vx_mps=0.0, omega_rad_s=+0.95,
                                )
                            else:
                                if self.spec.use_zero_freeze_exit:
                                    # Step 1: advance INSPECT Sub 0 -> Sub 1 cleanly; Step 2 (next tick) rejects Sub 1 -> SEARCH!
                                    set_ovr(active=False, fast_exit_mode=1)
                                    maneuver = "F_FAST_ABORT"
                                    man_start_ms = now_ms
                                else:
                                    send_reject_frame_for_inspect_exit()
                                    set_ovr(active=False, fast_exit_mode=1)
                                    maneuver = "D_ABORT_HANDOFF"
                                    man_start_ms = now_ms

                    elif maneuver == "F_FAST_ABORT":
                        # Now guaranteed to be in INSPECT Sub 1: send monotonic NEAR reject frame + exit to SEARCH in 0 ms!
                        if last_fw.mission_state == STATE_INSPECT_CORRAL:
                            send_reject_frame_for_inspect_exit()
                            release_maneuver(fast_exit_mode=3)
                        elif last_fw.mission_state == STATE_BACK_OUT_SEPARATE:
                            release_maneuver(fast_exit_mode=2)
                        else:
                            release_maneuver(0)

                    elif maneuver == "D_ABORT_HANDOFF":
                        # Wait 1-2 ticks for INSPECT Sub 1 to see reject frame and enter BACK_OUT, then exit BACK_OUT.
                        if last_fw.mission_state == STATE_BACK_OUT_SEPARATE:
                            release_maneuver(fast_exit_mode=2)
                        elif elapsed_m >= 300:
                            release_maneuver(0)

                # 1. Press PA15 once pre-match FAR vision has settled.
                press_btn = False
                if (not launched) and now_ms >= next_launch_try_ms and latest_vis is not None:
                    press_btn = True
                    next_launch_try_ms = now_ms + 200

                gyro_noise = (
                    self.rng.gauss(0.0, self.profile.gyro_noise_rad_s)
                    if self.profile.gyro_noise_rad_s > 0.0
                    else 0.0
                )

                fw_res = self.fw.step(
                    dt_ms,
                    button_pressed=press_btn,
                    blocked_forward=contact.blocked_forward,
                    blocked_reverse=contact.blocked_reverse,
                    blocked_turn=contact.blocked_turn,
                    linear_slip=self.profile.linear_slip,
                    angular_slip=self.profile.angular_slip,
                    yaw_drift_rad_s=contact.yaw_drift_rad_s,
                    ext_load_right_nm=contact.ext_load_right_nm,
                    ext_load_left_nm=contact.ext_load_left_nm,
                    gyro_bias_rad_s=self.profile.gyro_bias_rad_s,
                    gyro_noise_rad_s=gyro_noise,
                )
                last_fw = fw_res
                now_ms = fw_res.now_ms

                # Online Zero-Velocity Update (ZUPT) for BMI088 Z-axis gyro bias cancellation:
                # Uses ONLY onboard wheels_still & raw imu_heading_rad increments (zero ground truth!)
                # so 0.010 rad/s temperature drift (~103 deg over 180s) never corrupts runway alignment!
                if self.spec.use_imu_zupt:
                    dt_s = dt_ms * 0.001
                    if prev_raw_imu_rad is not None:
                        d_raw = fw_res.imu_heading_rad - prev_raw_imu_rad
                        if (
                            fw_res.wheels_still
                            and abs(fw_res.wheel_speed_l) < 0.02
                            and abs(fw_res.wheel_speed_r) < 0.02
                        ):
                            inst_bias = d_raw / dt_s
                            if abs(inst_bias) <= 0.05:
                                zupt_bias_samples += 1
                                alpha_z = max(0.015, 1.0 / float(zupt_bias_samples))
                                zupt_bias_rad_s = (1.0 - alpha_z) * zupt_bias_rad_s + alpha_z * inst_bias
                        zupt_corr_rad += zupt_bias_rad_s * dt_s
                    prev_raw_imu_rad = fw_res.imu_heading_rad
                    corr_imu_heading_rad = fw_res.imu_heading_rad - zupt_corr_rad
                else:
                    corr_imu_heading_rad = fw_res.imu_heading_rad

                # Track exact 1 ms state transitions & trigger event-driven tactical maneuvers!
                for st_from, st_to, st_ms in fw_res.transitions:
                    fn = MISSION_STATE_NAMES.get(st_from, str(st_from))
                    tn = MISSION_STATE_NAMES.get(st_to, str(st_to))
                    key = f"{fn}->{tn}"
                    transition_counts[key] = transition_counts.get(key, 0) + 1
                    events.append((st_ms, key))
                    if st_from == STATE_PRE_MATCH and st_to != STATE_PRE_MATCH:
                        launched = True
                        match_start_wall_ms = st_ms
                        launch_imu_yaw = corr_imu_heading_rad
                        self.processor.home_entry_heading_rad = wrap_pi(launch_imu_yaw + home_rel_yaw_prior)
                        self.processor.home_heading_valid = True
                    if st_to == STATE_FIND_HOME:
                        imu_home_turn_done_for_trip = False
                        if maneuver is None and self.spec.use_imu_home_prior and (not imu_home_turn_done_for_trip):
                            target_imu = launch_imu_yaw + home_rel_yaw_prior
                            if abs(wrap_pi(target_imu - corr_imu_heading_rad)) > 0.45:
                                start_maneuver("IMU_HOME_TURN", now_ms)
                    if st_to == STATE_DROP_OPEN_AND_PUSH:
                        trips_to_drop += 1
                        recent_rejects = 0
                        pre_drop_dodge_count = 0
                        pre_drop_verified_until_ms = 0
                        self.processor.pre_drop_verified = False
                        if maneuver is None and self.spec.use_closed_gate_drop_push:
                            closed_drop_turn_sign = -closed_drop_turn_sign
                            if self.spec.use_oblique_push_comp and self.processor.home_heading_valid:
                                entry_err = abs(wrap_pi(fw_res.imu_heading_rad - self.processor.home_entry_heading_rad))
                                cos_e = max(0.72, math.cos(entry_err)) if entry_err < 1.2 else 1.0
                                closed_drop_eff_push_m = min(0.56, self.spec.closed_drop_push_m / cos_e)
                                closed_drop_eff_rev_m = min(0.48, max(self.spec.closed_drop_rev_m, closed_drop_eff_push_m - 0.05))
                            else:
                                # On Trip 1 (!first_green_unlocked), give +30 mm slip margin (0.43 m) so
                                # the critical first green never strands short on the purple ramp under
                                # 10% track slip, while Trips 2+ stay at crisp 0.40 m to avoid bulldozing
                                # previously delivered cargo across the black divider!
                                trip1_extra = 0.03 if (self.spec.closed_drop_fast and not fw_res.first_green_unlocked) else 0.0
                                closed_drop_eff_push_m = self.spec.closed_drop_push_m + trip1_extra
                                closed_drop_eff_rev_m = self.spec.closed_drop_rev_m + trip1_extra
                            start_maneuver("CLOSED_DROP_PUSH", now_ms, direction=closed_drop_turn_sign, keep_gate=True)
                    elif st_to == STATE_INSPECT_CORRAL:
                        inspect_attempts += 1
                        swept_since_last_inspect = False
                        hook_active_single_mode = self.processor.last_target_is_single_mode
                        if (
                            self.spec.fast_isolated_grab
                            and fw_res.first_green_unlocked
                            and (not hook_active_single_mode)
                            and (not self.processor.last_target_crowded)
                            and (not self.processor.last_target_cyan_near)
                            and (not self.processor.last_target_orange_near)
                        ):
                            should_hook = False
                        else:
                            should_hook = (
                                (not fw_res.first_green_unlocked)
                                or hook_active_single_mode
                                or (
                                    (not self.spec.skip_hook_on_clean_multiload)
                                    and self.processor.last_target_crowded
                                )
                            )
                        if maneuver is None and self.spec.use_left_hook_extract and should_hook:
                            start_maneuver("D_HOOK", now_ms)
                    elif st_to == STATE_BACK_OUT_SEPARATE:
                        backout_count += 1
                        recent_rejects += 1
                        if maneuver is None:
                            if (
                                self.spec.use_closed_corner_sweep
                                and self.spec.sweep_after_reject_escalate
                                and recent_rejects >= 2
                                and (now_ms - last_sweep_ms) >= 7000
                            ):
                                sweep_dir_sign = -sweep_dir_sign
                                start_maneuver("C_SWEEP", now_ms, direction=sweep_dir_sign)
                            elif self.spec.use_left_arc_backout:
                                start_maneuver("LEFT_BACKOUT", now_ms)
                    elif st_to == STATE_ESCAPE_RECOVERY:
                        escape_count += 1
                    elif st_from == STATE_APPROACH_TARGET and st_to == STATE_SEARCH_TARGET:
                        search_approach_bounces += 1
                    elif st_from == STATE_APPROACH_HOME and st_to == STATE_FIND_HOME:
                        find_home_approach_bounces += 1
                    elif st_to == STATE_FAULT_STOP and fault_stop_time_ms is None:
                        fault_stop_from = fn
                        fault_stop_time_ms = st_ms
                    elif (
                        st_from == STATE_LAUNCH_CROSS_BUMPS
                        and st_to == STATE_SEARCH_TARGET
                        and self.spec.opening_ram
                        and not opening_ram_done
                        and maneuver is None
                    ):
                        start_maneuver("B_RAM", now_ms)

                if latest_vis is not None and bool(latest_vis.flags & VIS_FLAG_OPPONENT_ZONE_NEAR):
                    last_opp_zone_seen_ms = now_ms

                self.processor.imu_heading_rad = corr_imu_heading_rad
                self.processor.pre_drop_verified = now_ms < pre_drop_verified_until_ms

                # Strategy H: Closed-gate NEAR safety inspection right before entering DROP_OPEN_AND_PUSH!
                if (
                    maneuver is None
                    and self.spec.use_pre_drop_near_check
                    and fw_res.mission_state == STATE_APPROACH_HOME
                    and latest_vis is not None
                    and latest_vis.camera_view == CAMERA_VIEW_FAR
                    and bool(latest_vis.flags & VIS_FLAG_HOME_VALID)
                    and 0 < latest_vis.home_dist_mm <= 215
                    and abs(latest_vis.home_err_x_mrad) <= 185
                    and now_ms >= pre_drop_verified_until_ms
                ):
                    pre_drop_frames_ok = 0
                    man_last_vis_seq = latest_vis.frame_seq
                    start_maneuver("PRE_DROP_CHECK", now_ms, keep_gate=True)

                # Strategy G zero-YOLO blind physical contact & IMU-shove detection (works at 0% opponent YOLO!).
                # Strictly uses onboard telemetry only (never reads simulator profile/ground-truth).
                if (
                    maneuver is None
                    and self.spec.use_blind_contact_evade
                    and fw_res.mission_state
                    in (STATE_SEARCH_TARGET, STATE_APPROACH_TARGET, STATE_FIND_HOME, STATE_APPROACH_HOME)
                    and (now_ms - last_blind_evade_ms) >= 2600
                ):
                    near_own_ramp = (
                        fw_res.mission_state == STATE_APPROACH_HOME
                        and latest_vis is not None
                        and bool(latest_vis.flags & VIS_FLAG_HOME_VALID)
                        and 0 < latest_vis.home_dist_mm <= 360
                    )
                    wheel_est_w = 0.0261 * (fw_res.wheel_speed_r - fw_res.wheel_speed_l) / 0.22
                    # 1) Head-on pinning against an invisible robot (high motor torque + near-zero wheel speed).
                    hi_tq = max(abs(fw_res.torque_r), abs(fw_res.torque_l)) >= 0.85
                    low_spd = max(abs(fw_res.wheel_speed_r), abs(fw_res.wheel_speed_l)) <= 0.6
                    if (not near_own_ramp) and abs(fw_res.vx_mps) >= 0.02 and (fw_res.stalled or (hi_tq and low_spd)):
                        blind_contact_ms += dt_ms
                    else:
                        blind_contact_ms = max(0, blind_contact_ms - dt_ms)

                    # 2) Uncommanded BMI088 lateral yaw shove (invisible opponent T-bone / side-swipe!).
                    # Only check when wheels are NOT commanding a sharp spin (|wheel_est_w| <= 0.40),
                    # giving a clean 6x SNR vs max dirty-floor drift (~0.18 rad/s) with zero slip dependence.
                    yaw_mismatch = fw_res.omega_rad_s - 0.72 * wheel_est_w
                    if (
                        abs(wheel_est_w) <= 0.40
                        and abs(yaw_mismatch) >= 0.90
                        and (now_ms - match_start_wall_ms) >= 4500
                    ):
                        blind_shove_ms += dt_ms
                        blind_shove_dir = 1.0 if yaw_mismatch >= 0.0 else -1.0
                    else:
                        blind_shove_ms = max(0, blind_shove_ms - dt_ms)

                    if blind_contact_ms >= 340 or blind_shove_ms >= 100:
                        keep_g = fw_res.mission_state in (STATE_FIND_HOME, STATE_APPROACH_HOME)
                        if blind_shove_ms >= 100:
                            ev_dir = blind_shove_dir
                        else:
                            blind_alt_sign = -blind_alt_sign
                            ev_dir = blind_alt_sign
                        start_maneuver("BLIND_UNSTICK", now_ms, direction=ev_dir, keep_gate=keep_g)
                else:
                    blind_contact_ms = 0
                    blind_shove_ms = 0

                # Strategy F crisp forward diagonal dodge when a roadblock (cyan or bystander) sits dead ahead
                # (< 340 mm) during APPROACH_HOME so closed front bar arcs cleanly past without oscillating!
                if (
                    maneuver is None
                    and self.spec.use_anti_wrong_half_home
                    and fw_res.mission_state == STATE_APPROACH_HOME
                    and latest_vis is not None
                    and (latest_vis.flags & VIS_FLAG_HOME_VALID)
                    and latest_vis.home_dist_mm > 220
                    and self.processor.last_lane_cyan_err_mrad is not None
                    and abs(self.processor.last_lane_cyan_err_mrad) <= 150
                    and self.processor.last_lane_hazard_dist_mm <= 340
                    and (now_ms - last_lane_dodge_ms) >= 3200
                ):
                    dodge_dir = -1.0 if self.processor.last_lane_cyan_err_mrad >= 0 else 1.0
                    start_maneuver("LANE_DODGE", now_ms, direction=dodge_dir)

                # Strategy F active forward opponent evasion ONLY when opponent is genuinely imminent (< ~280 mm).
                if (
                    maneuver is None
                    and self.spec.use_opponent_evade
                    and fw_res.mission_state
                    in (STATE_SEARCH_TARGET, STATE_APPROACH_TARGET, STATE_FIND_HOME, STATE_APPROACH_HOME)
                    and self.processor.last_opp_err_mrad is not None
                    and abs(self.processor.last_opp_err_mrad) <= 340
                    and self.processor.last_opp_y2 >= 188
                    and (now_ms - last_opp_evade_ms) >= 3000
                ):
                    evade_dir = -1.0 if self.processor.last_opp_err_mrad >= 0 else 1.0
                    keep_g = fw_res.mission_state in (STATE_FIND_HOME, STATE_APPROACH_HOME)
                    start_maneuver("OPP_EVADE", now_ms, direction=evade_dir, keep_gate=keep_g)

                # Strategy F surgical first-exposure corner peel ONLY when first green is visibly buried
                # behind an untouched outer ring (skips automatically on scattered/open layouts!).
                if (
                    maneuver is None
                    and self.spec.use_buried_first_green_peel
                    and (not fw_res.first_green_unlocked)
                    and (not swept_since_last_inspect)
                    and fw_res.mission_state == STATE_APPROACH_TARGET
                    and latest_vis is not None
                    and (latest_vis.flags & VIS_FLAG_TARGET_VALID)
                    and 0 < latest_vis.target_dist_mm <= 245
                    and self.processor.last_target_buried
                    and (now_ms - last_sweep_ms) >= 6500
                ):
                    sweep_dir_sign = -sweep_dir_sign
                    start_maneuver("C_SWEEP", now_ms, direction=sweep_dir_sign)

                # Strategy C on-demand closed-frame corner sweep when approaching a crowded target
                # (at most once before actually attempting a grab, so it never loops endlessly).
                if (
                    maneuver is None
                    and self.spec.use_closed_corner_sweep
                    and self.spec.sweep_on_crowded_approach
                    and (not swept_since_last_inspect)
                    and fw_res.mission_state == STATE_APPROACH_TARGET
                    and latest_vis is not None
                    and (latest_vis.flags & VIS_FLAG_TARGET_VALID)
                    and 0 < latest_vis.target_dist_mm <= 265
                    and (self.processor.last_target_crowded or recent_rejects >= 1)
                    and ((not fw_res.first_green_unlocked) or self.processor.last_target_is_single_mode)
                    and (now_ms - last_sweep_ms) >= 6500
                ):
                    sweep_dir_sign = -sweep_dir_sign
                    start_maneuver("C_SWEEP", now_ms, direction=sweep_dir_sign)

                # State duration accounting (after launch).
                st = fw_res.mission_state
                if launched and st not in (STATE_MATCH_FINISHED, STATE_FAULT_STOP):
                    state_time_ms[st] = state_time_ms.get(st, 0) + dt_ms
                    if st == cur_state_streak_state:
                        cur_state_streak_ms += dt_ms
                    else:
                        cur_state_streak_state = st
                        cur_state_streak_ms = dt_ms
                    if cur_state_streak_ms > longest_state_ms:
                        longest_state_ms = cur_state_streak_ms
                        longest_state_name = MISSION_STATE_NAMES.get(st, str(st))

                # 2. Step 2D arena physics & competition referee.
                contact = self.arena.step_physics(
                    now_ms=now_ms,
                    dt_ms=dt_ms,
                    dx_local_m=fw_res.dx_local_m,
                    dy_local_m=fw_res.dy_local_m,
                    dtheta_rad=fw_res.dtheta_rad,
                    vx_mps=fw_res.vx_mps,
                    omega_rad_s=fw_res.omega_rad_s,
                    gate_us=fw_res.gate_us,
                )

                # 3. 20 Hz telemetry feedback from DM-MC02 -> MaixCAM drain model.
                if now_ms >= next_tel_ms:
                    next_tel_ms = now_ms + tel_period_ms
                    latest_tel_flags = fw_res.telemetry_status_flags
                    latest_mission_state = fw_res.mission_state
                    self.drain.observe_telemetry(latest_tel_flags)

                # 4. 5 Hz heartbeat MaixCAM -> DM-MC02.
                if now_ms >= next_hb_ms:
                    next_hb_ms = now_ms + hb_period_ms
                    ui_locked = 1 if (latest_tel_flags & TEL_FLAG_CONFIG_LOCKED) else 0
                    self.fw.send_heartbeat(now_ms, 1, ui_locked)

                # 5. 20 Hz virtual camera projection + TacticalVisionProcessor (real RescueVisionProcessor subclass).
                if now_ms >= next_vis_ms:
                    next_vis_ms = now_ms + vis_period_ms
                    proj = self.camera.capture(self.arena, fw_res.pitch_us, now_ms, vis_period_ms)
                    latest_proj = proj
                    if not proj.outage_active:
                        eff_cam, eff_gate, eff_pm_gen, eff_gate_gen = self.drain.step_frame(latest_tel_flags)
                        vis_state = self.processor.process(
                            blobs=proj.blobs,
                            camera_near_cmd=bool(latest_tel_flags & TEL_FLAG_CAMERA_NEAR),
                            camera_settled=eff_cam,
                            team=self.scenario.team,
                            first_green_unlocked=bool(latest_tel_flags & TEL_FLAG_FIRST_GREEN_UNLOCKED),
                            carrying_casualty=bool(latest_tel_flags & TEL_FLAG_CARRYING_CASUALTY),
                            max_materials_per_trip=self.scenario.max_materials_per_trip,
                            motion_stalled=False,
                            rear_clear=False,
                            mission_state=latest_mission_state,
                            gate_closed=bool(latest_tel_flags & TEL_FLAG_GATE_CLOSED),
                            gate_settled=eff_gate,
                            drop_pushing=bool(latest_tel_flags & TEL_FLAG_DROP_PUSHING),
                            pre_match_settle_gen=eff_pm_gen,
                            gate_settle_gen=eff_gate_gen,
                        )
                        latest_vis = vis_state
                        if proj.frame_dropped:
                            vision_dropped += 1
                        else:
                            self.fw.send_vision_state(vis_state)
                            vision_sent += 1
                    else:
                        vision_dropped += 1

                if on_frame is not None:
                    snap = SimFrameSnapshot(
                        now_ms=now_ms,
                        match_elapsed_ms=fw_res.match_elapsed_ms,
                        fw=fw_res,
                        vis=latest_vis,
                        proj=latest_proj,
                        contact=contact,
                        referee=self.arena.referee.snapshot(self.arena.blocks),
                        corral_gt=self.arena.corral_ground_truth_counts(),
                    )
                    if not on_frame(self, snap):
                        break

                if launched:
                    if st in (STATE_MATCH_FINISHED, STATE_FAULT_STOP):
                        break
                    if fw_res.match_elapsed_ms >= max_match_ms:
                        break
                elif now_ms >= 5000:
                    break
        finally:
            self.close()

        ref = self.arena.referee.snapshot(self.arena.blocks)
        fw_g = last_fw.delivered_green if last_fw else 0
        fw_b = last_fw.delivered_black if last_fw else 0
        fw_o = last_fw.delivered_orange if last_fw else 0
        fw_total = fw_g + fw_b + fw_o
        ref_scored_total = ref.scored_green + ref.scored_black + ref.scored_orange
        phantom = max(0, fw_total - ref_scored_total)

        first_green_s: Optional[float] = None
        if ref.first_green_time_ms is not None and match_start_wall_ms is not None:
            first_green_s = max(0.0, (ref.first_green_time_ms - match_start_wall_ms) / 1000.0)
        elif ref.first_green_time_ms is not None:
            first_green_s = ref.first_green_time_ms / 1000.0

        fault_time_s: Optional[float] = None
        if fault_stop_time_ms is not None:
            base = match_start_wall_ms if match_start_wall_ms is not None else 0
            fault_time_s = max(0.0, (fault_stop_time_ms - base) / 1000.0)

        final_st = MISSION_STATE_NAMES.get(last_fw.mission_state, str(last_fw.mission_state)) if last_fw else "UNKNOWN"
        elapsed_s = (last_fw.match_elapsed_ms / 1000.0) if last_fw else 0.0

        return SimRunReport(
            scenario=self.scenario,
            launched=launched,
            match_elapsed_s=elapsed_s,
            final_state=final_st,
            fault_stop_hit=(final_st == "FAULT_STOP"),
            fault_stop_from=fault_stop_from,
            fault_stop_time_s=fault_time_s,
            true_score=ref.true_score,
            first_green_legal=ref.first_green_legal,
            first_green_time_s=first_green_s,
            scored_green=ref.scored_green,
            scored_black=ref.scored_black,
            scored_orange=ref.scored_orange,
            fw_delivered_green=fw_g,
            fw_delivered_black=fw_b,
            fw_delivered_orange=fw_o,
            wrong_half_blocks=ref.wrong_half_blocks,
            stranded_on_ramp=ref.stranded_on_ramp,
            cyan_in_zone=ref.cyan_in_zone,
            blocks_in_opp_zone=ref.blocks_in_opp_zone,
            phantom_deliveries=phantom,
            trips_to_drop=trips_to_drop,
            inspect_attempts=inspect_attempts,
            backout_count=backout_count,
            escape_count=escape_count,
            search_approach_bounces=search_approach_bounces,
            find_home_approach_bounces=find_home_approach_bounces,
            vision_frames_sent=vision_sent,
            vision_frames_dropped=vision_dropped,
            longest_state_name=longest_state_name,
            longest_state_s=longest_state_ms / 1000.0,
            state_time_s={
                MISSION_STATE_NAMES.get(k, str(k)): round(v / 1000.0, 2)
                for k, v in sorted(state_time_ms.items(), key=lambda kv: -kv[1])
            },
            transition_counts=transition_counts,
            violations=ref.violations,
            events=events,
        )
