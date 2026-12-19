"""Pure YOLO11/YOLOv8/YOLOv5 NPU extractor for MaixCAM (SG2002).

Separates pure Python conflict resolution, box-to-Blob conversion, blackbar divider
matching, and dual-buffer frame alignment (fully testable on desktop Python) from
the thin MaixPy ``maix.nn`` NPU wrapper.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, List, Optional, Sequence, Tuple

from .config import RescueVisionConfig
from .vision import Blob, _rect_intersection, _rects_intersect

_SURFACE_LABELS = ("red_zone", "blue_zone", "purple_ramp")
_CONFLICT_LABELS = ("green", "black", "orange", "cyan", "unknown")


@dataclass(frozen=True)
class YoloDetection:
    """Normalized 2D detection in frame pixel coordinates."""

    x: int
    y: int
    w: int
    h: int
    label: str
    score: float
    class_id: int = -1
    raw_label: str = ""

    @property
    def x2(self) -> int:
        return self.x + self.w

    @property
    def y2(self) -> int:
        return self.y + self.h

    @property
    def area(self) -> int:
        return max(0, self.w) * max(0, self.h)

    @property
    def cx(self) -> float:
        return self.x + 0.5 * self.w

    @property
    def cy(self) -> float:
        return self.y + 0.5 * self.h


def _read_attr(obj: Any, name: str, default: Any = 0) -> Any:
    val = getattr(obj, name, default)
    return val() if callable(val) else val


def box_iou(ax: int, ay: int, aw: int, ah: int, bx: int, by: int, bw: int, bh: int) -> float:
    inter = _rect_intersection(ax, ay, aw, ah, bx, by, bw, bh)
    if inter is None:
        return 0.0
    ia = (inter[2] - inter[0]) * (inter[3] - inter[1])
    union = max(1, aw * ah + bw * bh - ia)
    return ia / float(union)


def normalize_yolo_label(raw_label: str, cfg: RescueVisionConfig) -> Optional[str]:
    key = raw_label.strip().lower().replace("-", "_").replace(" ", "_")
    mapped = cfg.yolo_label_map.get(key)
    if mapped is not None:
        return mapped
    return "unknown" if cfg.yolo_unknown_unmapped else None


def min_yolo_detect_conf(cfg: RescueVisionConfig) -> float:
    return min(
        cfg.yolo_conf_th,
        cfg.yolo_hazard_conf_th,
        cfg.yolo_opponent_conf_th,
        cfg.yolo_surface_conf_th,
        cfg.yolo_blackbar_conf_th,
    )


def threshold_for_label(label: str, cfg: RescueVisionConfig) -> float:
    if label in ("cyan", "unknown"):
        return cfg.yolo_hazard_conf_th
    if label == "opponent":
        return cfg.yolo_opponent_conf_th
    if label in _SURFACE_LABELS:
        return cfg.yolo_surface_conf_th
    if label == "blackbar":
        return cfg.yolo_blackbar_conf_th
    return cfg.yolo_conf_th


def resolve_cross_class_conflicts(
    detections: Sequence[YoloDetection],
    cfg: RescueVisionConfig,
) -> List[YoloDetection]:
    """Filter per-class confidence thresholds and enforce fail-closed cross-class rules.

    Safety rules:
      1. Cyan hazard detections use the lower ``yolo_hazard_conf_th`` and NEVER lose
         to an overlapping green/black/orange box (IoU >= ``yolo_cross_class_iou_th``).
      2. If two different non-cyan block classes overlap strongly with nearly tied scores
         (margin < ``yolo_ambiguous_score_margin``), emit an ``unknown`` obstacle instead
         of guessing.
      3. Surfaces (zones/ramp), ``blackbar``, and ``opponent`` detections are resolved
         independently so blocks sitting on safe zones or dividers are never suppressed.
    """
    filtered: List[YoloDetection] = []
    for det in detections:
        if det.w <= 0 or det.h <= 0:
            continue
        if det.score < threshold_for_label(det.label, cfg):
            continue
        filtered.append(det)

    passthrough = [d for d in filtered if d.label not in _CONFLICT_LABELS]
    cyans = [d for d in filtered if d.label == "cyan"]
    unknowns = [d for d in filtered if d.label == "unknown"]
    non_cyan_blocks = [d for d in filtered if d.label in ("green", "black", "orange")]

    # Rule 1: Cyan hazard always overrides overlapping non-cyan block boxes.
    surviving_blocks: List[YoloDetection] = []
    for blk in non_cyan_blocks:
        if any(
            box_iou(blk.x, blk.y, blk.w, blk.h, cy.x, cy.y, cy.w, cy.h) >= cfg.yolo_cross_class_iou_th
            for cy in cyans
        ):
            continue
        surviving_blocks.append(blk)

    # Rule 2: Resolve cross-class overlaps among green/black/orange.
    ordered = sorted(surviving_blocks, key=lambda d: d.score, reverse=True)
    consumed = [False] * len(ordered)
    resolved_blocks: List[YoloDetection] = []
    resolved_unknowns: List[YoloDetection] = list(unknowns)

    for i, a in enumerate(ordered):
        if consumed[i]:
            continue
        ambiguous_group = [a]
        for j in range(i + 1, len(ordered)):
            if consumed[j]:
                continue
            b = ordered[j]
            if b.label == a.label:
                continue
            if box_iou(a.x, a.y, a.w, a.h, b.x, b.y, b.w, b.h) >= cfg.yolo_cross_class_iou_th:
                consumed[j] = True
                if (a.score - b.score) < cfg.yolo_ambiguous_score_margin:
                    ambiguous_group.append(b)
        consumed[i] = True
        if len(ambiguous_group) > 1:
            ux1 = min(d.x for d in ambiguous_group)
            uy1 = min(d.y for d in ambiguous_group)
            ux2 = max(d.x2 for d in ambiguous_group)
            uy2 = max(d.y2 for d in ambiguous_group)
            resolved_unknowns.append(
                YoloDetection(
                    x=ux1,
                    y=uy1,
                    w=max(1, ux2 - ux1),
                    h=max(1, uy2 - uy1),
                    label="unknown",
                    score=max(d.score for d in ambiguous_group),
                    raw_label="ambiguous:" + "/".join(sorted({d.label for d in ambiguous_group})),
                )
            )
        else:
            resolved_blocks.append(a)

    return passthrough + cyans + resolved_blocks + resolved_unknowns


def _box_in_corral(x: int, y: int, w: int, h: int, label: str, roi: Sequence[int]) -> bool:
    inter = _rect_intersection(x, y, w, h, roi[0], roi[1], roi[2], roi[3])
    if inter is None:
        return False
    area = max(1, w * h)
    inter_area = (inter[2] - inter[0]) * (inter[3] - inter[1])
    cx = x + 0.5 * w
    cy = y + 0.5 * h
    cx_in = roi[0] <= cx < roi[0] + roi[2]
    cy_in = roi[1] <= cy < roi[1] + roi[3]
    if label in ("cyan", "unknown"):
        # Hazards & unknowns fail closed when centered in X/Y with the corral or overlapping
        # >= 5%, while ignoring tiny diagonal box clips from outside front-corner blocks
        # (which remain strictly blocked by near_drop_roi / corridor_roi).
        return cx_in or cy_in or (inter_area * 20 >= area)
    if cx_in and cy_in:
        return True
    if cx_in:
        # Block pushed tight against the front horizontal white bar: require >= 25% of box
        # area inside corral_roi so outside front-bar boxes extending past y1 are rejected.
        return inter_area * 4 >= area
    # Center horizontally outside corral side walls (e.g., outside front-right corner block):
    # reject bounding-box corner grazes unless >= 40% of the box lies inside corral_roi.
    return inter_area * 5 >= area * 2


def detections_to_blobs(
    detections: Sequence[YoloDetection],
    cfg: RescueVisionConfig,
) -> List[Blob]:
    """Clamp YOLO boxes to frame bounds and convert to canonical ``Blob`` objects."""
    fw, fh = cfg.frame_width, cfg.frame_height
    corral_roi = cfg.near_corral_roi
    sweep_roi = cfg.near_sweep_roi
    blobs: List[Blob] = []

    for det in detections:
        x1 = max(0, min(fw, int(det.x)))
        y1 = max(0, min(fh, int(det.y)))
        x2 = max(0, min(fw, int(det.x + det.w)))
        y2 = max(0, min(fh, int(det.y + det.h)))
        w = x2 - x1
        h = y2 - y1
        if w <= 0 or h <= 0:
            continue
        area = w * h
        in_corral: Optional[bool] = None
        in_sweep: Optional[bool] = None
        if det.label in _CONFLICT_LABELS:
            in_corral = _box_in_corral(x1, y1, w, h, det.label, corral_roi)
            in_sweep = _rects_intersect(x1, y1, w, h, sweep_roi[0], sweep_roi[1], sweep_roi[2], sweep_roi[3])
        blobs.append(
            Blob(
                label=det.label,
                x=x1,
                y=y1,
                w=w,
                h=h,
                pixels=area,
                density=1.0,
                in_corral=in_corral,
                in_sweep=in_sweep,
                from_yolo=True,
                score=float(det.score),
            )
        )
    return blobs


def _match_zone_blackbar_divider(
    zx1: int,
    zy1: int,
    zw: int,
    zh: int,
    blackbars: Sequence[Blob],
) -> Optional[float]:
    """Select the highest-scoring ``blackbar`` inside a clipped safe zone and clamp its ``cx``."""
    zx2 = zx1 + zw
    zy2 = zy1 + zh
    best_rank: Optional[Tuple[float, float, int]] = None
    best_cx: Optional[float] = None
    for bb in blackbars:
        if bb.label != "blackbar" or bb.w <= 0 or bb.h <= 0:
            continue
        cx = bb.cx
        cy = bb.cy
        if not (zx1 <= cx <= zx2 and zy1 <= cy <= zy2):
            continue
        inter = _rect_intersection(zx1, zy1, zw, zh, bb.x, bb.y, bb.w, bb.h)
        if inter is None:
            continue
        inter_area = (inter[2] - inter[0]) * (inter[3] - inter[1])
        bb_area = bb.w * bb.h
        if inter_area * 10 < bb_area * 7:
            continue
        score = float(bb.score) if bb.score is not None else 0.0
        containment = inter_area / float(bb_area)
        rank = (score, containment, bb_area)
        if best_rank is None or rank > best_rank:
            best_rank = rank
            best_cx = float(cx)
    if best_cx is None:
        return None
    return max(zx1 + 0.08 * zw, min(zx1 + 0.92 * zw, best_cx))


def attach_zone_blackbar_dividers(blobs: Sequence[Blob], cfg: RescueVisionConfig) -> List[Blob]:
    """Attach matched YOLO ``blackbar`` ``divider_x`` onto ``red_zone``/``blue_zone`` blobs."""
    blackbars = [b for b in blobs if b.label == "blackbar"]
    if not blackbars:
        return list(blobs)
    fw, fh = cfg.frame_width, cfg.frame_height
    out: List[Blob] = []
    for b in blobs:
        if b.label in ("red_zone", "blue_zone"):
            zx1 = max(0, min(fw - 1, b.x))
            zy1 = max(0, min(fh - 1, b.y))
            zx2 = max(zx1 + 1, min(fw, b.x2))
            zy2 = max(zy1 + 1, min(fh, b.y2))
            divider_x = _match_zone_blackbar_divider(zx1, zy1, zx2 - zx1, zy2 - zy1, blackbars)
            if divider_x is not None:
                out.append(
                    Blob(
                        label=b.label,
                        x=b.x,
                        y=b.y,
                        w=b.w,
                        h=b.h,
                        pixels=b.pixels,
                        density=b.density,
                        in_corral=b.in_corral,
                        in_sweep=b.in_sweep,
                        from_yolo=b.from_yolo,
                        score=b.score,
                        divider_x=divider_x,
                    )
                )
                continue
        out.append(b)
    return out


class MaixYoloAdapter:
    """Thin adapter around MaixPy ``maix.nn.YOLO11`` / ``YOLOv8`` / ``YOLO5``."""

    def __init__(
        self,
        model_path: str,
        arch: str = "yolo11",
        dual_buff: bool = False,
        detector: Any = None,
    ) -> None:
        self.model_path = model_path
        self.arch = arch
        self.dual_buff = bool(dual_buff)
        if detector is not None:
            self._detector = detector
        else:
            from maix import nn

            cls_map = {
                "yolo11": "YOLO11",
                "yolov8": "YOLOv8",
                "yolo5": "YOLO5",
            }
            cls_name = cls_map.get(arch)
            if cls_name is None or not hasattr(nn, cls_name):
                raise RuntimeError(f"MaixPy maix.nn does not provide {cls_name!r} for arch {arch!r}")
            model_file = Path(model_path)
            if not model_file.exists():
                raise FileNotFoundError(f"YOLO model file not found: {model_path}")
            detector_cls = getattr(nn, cls_name)
            self._detector = detector_cls(model=str(model_file), dual_buff=self.dual_buff)

    @property
    def labels(self) -> Sequence[str]:
        return getattr(self._detector, "labels", ())

    def input_width(self) -> Optional[int]:
        fn = getattr(self._detector, "input_width", None)
        return int(fn()) if callable(fn) else None

    def input_height(self) -> Optional[int]:
        fn = getattr(self._detector, "input_height", None)
        return int(fn()) if callable(fn) else None

    def input_format(self) -> Any:
        fn = getattr(self._detector, "input_format", None)
        return fn() if callable(fn) else None

    def detect(self, img: Any, cfg: RescueVisionConfig) -> List[YoloDetection]:
        raw_objs = self._detector.detect(
            img,
            conf_th=min_yolo_detect_conf(cfg),
            iou_th=cfg.yolo_iou_th,
        )
        labels = self.labels
        out: List[YoloDetection] = []
        for obj in raw_objs or ():
            cid = int(_read_attr(obj, "class_id", -1))
            raw_lbl = str(_read_attr(obj, "label", ""))
            if not raw_lbl and 0 <= cid < len(labels):
                raw_lbl = str(labels[cid])
            mapped = normalize_yolo_label(raw_lbl, cfg)
            if mapped is None:
                continue
            out.append(
                YoloDetection(
                    x=int(_read_attr(obj, "x", 0)),
                    y=int(_read_attr(obj, "y", 0)),
                    w=int(_read_attr(obj, "w", 0)),
                    h=int(_read_attr(obj, "h", 0)),
                    label=mapped,
                    score=float(_read_attr(obj, "score", 0.0)),
                    class_id=cid,
                    raw_label=raw_lbl,
                )
            )
        return out


class HybridVisionExtractor:
    """Pure-YOLO NPU frame extractor with ``blackbar`` divider matching and ``dual_buff`` alignment."""

    def __init__(
        self,
        cfg: RescueVisionConfig,
        detector: Optional[MaixYoloAdapter] = None,
        load_error: Optional[str] = None,
    ) -> None:
        if detector is None:
            raise RuntimeError(load_error or "YOLO detector is required (LAB fallback has been removed)")
        self.cfg = cfg
        self.detector = detector
        self._prev_img: Any = None

    @property
    def active_backend(self) -> str:
        return "yolo"

    @property
    def uses_yolo(self) -> bool:
        return True

    @property
    def uses_dual_buff(self) -> bool:
        return bool(self.detector.dual_buff)

    @property
    def pipeline_delay_frames(self) -> int:
        return 1 if self.uses_dual_buff else 0

    @property
    def status_tag(self) -> str:
        return "YOLO"

    def reset_pipeline(self) -> None:
        self._prev_img = None

    def extract(self, img: Any) -> Tuple[List[Blob], Any, bool]:
        """Extract canonical YOLO ``Blob`` objects for the current frame.

        Returns ``(blobs, aligned_img, frame_ready)`` where ``aligned_img`` is the exact
        image that ``blobs`` correspond to (``prev_img`` under ``dual_buff=True``, else ``img``).
        Always runs ``detector.detect(img)`` so settle drains genuinely flush the internal
        NPU pipeline buffer.
        """
        raw_dets = self.detector.detect(img, self.cfg)
        if self.uses_dual_buff:
            aligned_img = self._prev_img
            self._prev_img = img
            if aligned_img is None:
                # Cold-start priming frame: result belongs to no valid frame yet.
                return [], img, False
        else:
            aligned_img = img

        resolved = resolve_cross_class_conflicts(raw_dets, self.cfg)
        blobs = detections_to_blobs(resolved, self.cfg)
        blobs = attach_zone_blackbar_dividers(blobs, self.cfg)
        return blobs, aligned_img, True


def build_hybrid_extractor(
    cfg: RescueVisionConfig,
    detector: Optional[MaixYoloAdapter] = None,
) -> HybridVisionExtractor:
    """Create a pure-YOLO extractor, failing fast when the configured model is unavailable."""
    if detector is not None:
        return HybridVisionExtractor(cfg, detector=detector)
    adapter = MaixYoloAdapter(
        model_path=cfg.yolo_model_path,
        arch=cfg.yolo_arch,
        dual_buff=cfg.yolo_dual_buff,
    )
    return HybridVisionExtractor(cfg, detector=adapter)
