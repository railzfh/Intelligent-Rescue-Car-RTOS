"""Vision decision pipeline for single-axis pitch MaixCAM on Intelligent Rescue Car.

Consumes canonical YOLO detections (``Blob``) plus optional RGB888 frame crops for
same-frame white-floor adaptive safe-zone checks, and outputs compact ``VisionState``
frames for DM-MC02. Fully testable on desktop Python with zero MaixPy/OpenCV deps.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from .config import RescueVisionConfig
from .protocol import (
    CAMERA_VIEW_FAR,
    CAMERA_VIEW_NEAR,
    CAMERA_VIEW_TRANSITION,
    MISSION_DROP_BACKOUT_VERIFY,
    MISSION_DROP_OPEN_AND_PUSH,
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
    VIS_FLAG_HOME_VALID,
    VIS_FLAG_MOTION_STALLED,
    VIS_FLAG_OPPONENT_NEAR,
    VIS_FLAG_OPPONENT_ZONE_NEAR,
    VIS_FLAG_PRE_MATCH_GEN_SHIFT,
    VIS_FLAG_RAMP_VISIBLE,
    VIS_FLAG_REAR_CLEAR,
    VIS_FLAG_SETTLE_GEN_SHIFT,
    VIS_FLAG_SWEEP_CLEAR,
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


class RescueVisionProcessor:
    """Converts YOLO frame blobs + MC02 context into compact VisionState frames."""

    def __init__(self, config: RescueVisionConfig) -> None:
        config.validate()
        self.cfg = config
        self._frame_seq = 0

    def bearing_mrad(self, cx: float) -> int:
        # Positive error means target is to the LEFT of image center (matches +omega CCW).
        half_w = 0.5 * self.cfg.frame_width
        norm = (half_w - cx) / max(1.0, half_w)
        hfov_rad = math.radians(self.cfg.camera_hfov_deg)
        return int(round(norm * 0.5 * hfov_rad * 1000.0))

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
    ) -> bool:
        """Check whether a block rests inside a red/blue safe zone rather than on the outer white floor.

        When RGB888 frame pixels are available and ``zone_inside_sat_th > 0``, samples a narrow
        column directly below ``block.y2`` to ``zone.y2`` (masking out other detected blocks),
        normalizes each pixel against the same-frame white floor adjacent to the safe zone, and
        checks whether enough colored mat/purple-ramp pixels lie below the block's base. Falls back
        to pure-YOLO 2D inset (``bot >= 35%`` and ``side >= 8%``) when ``zone_inside_sat_th == 0``
        or no RGB888 image crop is available.
        """
        if any(r.x <= block.cx <= r.x2 and r.y <= block.y2 <= r.y2 for r in ramps):
            return True

        hit_zones = [z for z in zone_blobs if z.x <= block.cx <= z.x2 and z.y <= block.y2 <= z.y2]
        if not hit_zones:
            return False

        sat_th = float(self.cfg.zone_inside_sat_th)
        if sat_th <= 0.0 or aligned_img is None or not callable(getattr(aligned_img, "crop", None)):
            return any(self._inside_zone_2d_inset(block, z) for z in hit_zones)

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
                    return True
                continue

            z_key = id(z)
            wb = wb_cache.get(z_key)
            if wb is None:
                wb = self._estimate_zone_floor_wb(aligned_img, z, all_excl, fw, fh)
                wb_cache[z_key] = wb
            inv_rg = 1.0 / wb[0]
            inv_bg = 1.0 / wb[1]

            local_excl = [r for r in other_excl if r[0] < cx2 and r[2] > cx1 and r[1] < cy2 and r[3] > cy1]
            n_valid = 0
            hits = 0
            for dy in range(0, ch, step):
                py = cy1 + dy
                row_off = dy * cw
                for dx in range(0, cw, step):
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

            sw_eff = (cw + step - 1) // step
            min_valid = max(4, sw_eff)
            if n_valid < min_valid:
                # Fully occluded below by another block -> fallback to deep-inside 2D geometry.
                if self._inside_zone_2d_inset(block, z, bot_frac=0.45, side_frac=0.12):
                    return True
                continue

            min_hits = max(5, int(round(1.5 * sw_eff * (scale / float(step)))))
            if hits >= min_hits:
                return True

        return False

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
    ) -> List[Blob]:
        """Collect un-pushed cargo-colored blocks still outside the safe zone ahead of the robot."""
        if not first_green_unlocked:
            expected_labels = ("green",)
        elif carrying_casualty:
            expected_labels = ("orange",)
        else:
            expected_labels = ("green", "black")

        min_y2 = max(115, int(home.y2) - 24) if home is not None else 120
        all_blocks = blocks + hazards
        residuals: List[Blob] = []
        for b in blocks:
            if b.label not in expected_labels:
                continue
            if b.y2 < min_y2:
                continue
            if abs(self.bearing_mrad(b.cx)) > 385:
                continue
            if self._is_block_inside_safe_zone(b, zone_blobs, ramps, all_blocks, aligned_img, floor_wb_cache):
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
    ) -> Optional[Blob]:
        # Rule priority: before unlock ONLY green; after unlock orange (15) > black (10) > green (5).
        priority = {"orange": 3, "black": 2, "green": 1}
        all_blocks = blocks + hazards
        candidates: List[Tuple[int, int, float, Blob]] = []
        for b in blocks:
            if b.label not in priority:
                continue
            if not first_green_unlocked and b.label != "green":
                continue
            # Use bottom-center ground-contact point (refined via white-floor adaptive RGB column)
            # so foreground blocks standing in front of a safe zone aren't falsely excluded.
            if self._is_block_inside_safe_zone(b, zone_blobs, ramps, all_blocks, aligned_img, floor_wb_cache):
                continue
            hazard_penalty = 0
            for hz in hazards:
                if abs(b.cx - hz.cx) < 42 and abs(b.cy - hz.cy) < 36:
                    hazard_penalty = 1
                    break
            y_dist_px = max(0, int(self.cfg.frame_height) - int(b.y2))
            x_off_px = abs(b.cx - 0.5 * self.cfg.frame_width)
            candidates.append(
                (
                    -priority[b.label],
                    hazard_penalty,
                    y_dist_px + 0.5 * x_off_px,
                    b,
                )
            )
        if not candidates:
            return None
        candidates.sort(key=lambda item: (item[0], item[1], item[2]))
        return candidates[0][3]

    def _target_half_bounds(self, home: Blob, team: int, carrying_casualty: bool) -> Tuple[float, float, float]:
        """Return (target_x1, target_x2, aim_x) past the 20 mm divider for the active cargo half."""
        material_left = (
            self.cfg.material_half_on_left_red if team == TEAM_RED else self.cfg.material_half_on_left_blue
        )
        want_left = (not carrying_casualty) if material_left else carrying_casualty
        divider_x = float(home.divider_x) if home.divider_x is not None else home.cx
        margin = float(self.cfg.half_match_margin_px)
        if want_left:
            return float(home.x), divider_x - margin, 0.5 * (home.x + divider_x)
        return divider_x + margin, float(home.x2), 0.5 * (divider_x + home.x2)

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
            if self._is_block_inside_safe_zone(b, zone_blobs, ramps, all_blocks, aligned_img, floor_wb_cache):
                continue
            blocking.append(b)
        return blocking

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
    ) -> VisionState:
        _ = (max_materials_per_trip, wheels_moving)
        self._frame_seq = (self._frame_seq + 1) & 0xFFFF
        view = CAMERA_VIEW_TRANSITION
        if camera_settled:
            view = CAMERA_VIEW_NEAR if camera_near_cmd else CAMERA_VIEW_FAR

        hazards: List[Blob] = []
        blocks: List[Blob] = []
        unknowns: List[Blob] = []
        zones: List[Blob] = []
        ramps: List[Blob] = []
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
            elif lbl == "opponent":
                if b.pixels >= yolo_min_px and b.y2 >= opp_near_y:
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
                )
                if not residuals:
                    flags |= VIS_FLAG_DROP_CONFIRMED
            if residuals:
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
                )
            if best is not None:
                flags |= VIS_FLAG_TARGET_VALID
                state.target_type = _label_to_target_type(best.label)
                state.target_err_x_mrad = self.bearing_mrad(best.cx)
                state.target_bottom_y = max(0, min(int(self.cfg.frame_height), int(best.y2)))
                state.confidence = (
                    max(1, min(100, int(round(best.score * 100.0))))
                    if best.score is not None
                    else 90
                )
            elif home is not None:
                state.confidence = 85
            else:
                state.confidence = 70

        elif view == CAMERA_VIEW_NEAR:
            corral_roi = self.cfg.near_corral_roi
            sweep_roi = self.cfg.near_sweep_roi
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

            for b in hazards:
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

            blocking_hazards = self._collect_drop_path_hazards(home, assoc_ramp, hazards)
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
                    hazards=hazards,
                    first_green_unlocked=first_green_unlocked,
                    carrying_casualty=carrying_casualty,
                    aligned_img=aligned_img,
                    floor_wb_cache=floor_wb_cache,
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
