"""Unit tests for MaixCAM YOLO11/YOLOv8 + lightweight LAB hybrid vision pipeline."""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

REPO_ROOT = Path(__file__).resolve().parents[1]
TESTS_DIR = Path(__file__).resolve().parent
for _p in (str(REPO_ROOT), str(TESTS_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import maixcam.main as maix_main
from maixcam.config import RescueVisionConfig
from maixcam.main import _camera_drain_frames, _effective_drain_frames
from maixcam.protocol import (
    CAMERA_VIEW_FAR,
    CAMERA_VIEW_TRANSITION,
    MISSION_DROP_BACKOUT_VERIFY,
    MISSION_DROP_OPEN_AND_PUSH,
    RescueProtocolParser,
    TARGET_GREEN_MATERIAL,
    TARGET_ORANGE_CASUALTY,
    TEAM_BLUE,
    TEAM_RED,
    TEL_FLAG_CAMERA_NEAR,
    TEL_FLAG_CAMERA_SETTLED,
    TEL_FLAG_CONFIG_LOCKED,
    TEL_FLAG_GATE_SETTLED,
    TEL_FLAG_PRE_MATCH_GEN_SHIFT,
    Telemetry,
    VIS_FLAG_CORRAL_SAFE,
    VIS_FLAG_DROP_BASELINE_READY,
    VIS_FLAG_DROP_CONFIRMED,
    VIS_FLAG_DROP_PATH_CLEAR,
    VIS_FLAG_HOME_HALF_MATCH,
    VIS_FLAG_HOME_VALID,
    VIS_FLAG_OPPONENT_NEAR,
    VIS_FLAG_PRE_MATCH_GEN_MASK,
    VIS_FLAG_PRE_MATCH_GEN_SHIFT,
    VIS_FLAG_SWEEP_CLEAR,
    VIS_FLAG_TARGET_VALID,
    decode_vision_state,
    encode_telemetry,
)
from maixcam.ui import TouchUIController, render_touch_overlay
from maixcam.vision import Blob, RescueVisionProcessor
from maixcam.yolo import (
    HybridVisionExtractor,
    MaixYoloAdapter,
    YoloDetection,
    build_hybrid_extractor,
    detections_to_blobs,
    min_yolo_detect_conf,
    normalize_yolo_label,
    refine_yolo_zone_with_lab,
    resolve_cross_class_conflicts,
    threshold_for_label,
)
from test_maixcam_protocol_and_vision import _FakeMaixImage, _FakeMaixBinaryImage


class _FakeRawYoloObj:
    def __init__(self, x: int, y: int, w: int, h: int, class_id: int, score: float) -> None:
        self.x = x
        self.y = y
        self.w = w
        self.h = h
        self.class_id = class_id
        self.score = score


class _FakeMaixYoloDetector:
    """Simulates maix.nn.YOLO11 with optional 1-frame dual_buff pipeline latency."""

    def __init__(
        self,
        labels: list[str],
        per_image_outputs: dict[int, list[_FakeRawYoloObj]],
        dual_buff: bool = False,
        input_w: int = 320,
        input_h: int = 224,
    ) -> None:
        self.labels = labels
        self._outputs = per_image_outputs
        self.dual_buff = dual_buff
        self._input_w = input_w
        self._input_h = input_h
        self._pending: list[_FakeRawYoloObj] = []
        self.detect_calls: list[tuple[int, float, float]] = []

    def input_width(self) -> int:
        return self._input_w

    def input_height(self) -> int:
        return self._input_h

    def input_format(self) -> str:
        return "FMT_RGB888"

    def detect(self, img, conf_th: float = 0.5, iou_th: float = 0.45):
        self.detect_calls.append((id(img), conf_th, iou_th))
        raw = [o for o in self._outputs.get(id(img), []) if o.score >= conf_th]
        if self.dual_buff:
            out = self._pending
            self._pending = raw
            return out
        return raw


class TestMaixcamYoloHybrid(unittest.TestCase):
    def test_config_validation_and_roundtrip_320x224(self) -> None:
        cfg = RescueVisionConfig(frame_width=320, frame_height=224, vision_backend="hybrid", yolo_arch="yolo11")
        cfg.validate()
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "config.json"
            cfg.save(p)
            loaded = RescueVisionConfig.load(p)
            loaded.validate()
            self.assertEqual(loaded.frame_height, 224)
            self.assertEqual(loaded.vision_backend, "hybrid")
            self.assertEqual(loaded.yolo_arch, "yolo11")
            self.assertAlmostEqual(loaded.yolo_hazard_conf_th, 0.25)

        bad = RescueVisionConfig(vision_backend="invalid")
        with self.assertRaises(ValueError):
            bad.validate()
        bad_arch = RescueVisionConfig(yolo_arch="yolov3")
        with self.assertRaises(ValueError):
            bad_arch.validate()
        bad_conf = RescueVisionConfig(yolo_hazard_conf_th=0.0)
        with self.assertRaises(ValueError):
            bad_conf.validate()

    def test_label_normalization_and_unmapped_fail_closed(self) -> None:
        cfg = RescueVisionConfig()
        self.assertEqual(normalize_yolo_label("Green-Block", cfg), "green")
        self.assertEqual(normalize_yolo_label("casualty", cfg), "orange")
        self.assertEqual(normalize_yolo_label("HAZARD", cfg), "cyan")
        self.assertEqual(normalize_yolo_label("mystery_debris", cfg), "unknown")

        cfg.yolo_unknown_unmapped = False
        self.assertIsNone(normalize_yolo_label("mystery_debris", cfg))

    def test_cross_class_conflict_cyan_overrides_green_and_ambiguous_becomes_unknown(self) -> None:
        cfg = RescueVisionConfig()
        # 1. Low-confidence cyan (0.30 >= 0.25) MUST suppress overlapping high-confidence green (0.85).
        dets = [
            YoloDetection(120, 150, 30, 30, "green", 0.85),
            YoloDetection(122, 151, 29, 29, "cyan", 0.30),
        ]
        resolved = resolve_cross_class_conflicts(dets, cfg)
        self.assertEqual([d.label for d in resolved], ["cyan"])

        # 2. Ambiguous green (0.62) vs black (0.58) within margin (< 0.10) -> fail-closed "unknown".
        amb = [
            YoloDetection(120, 150, 28, 28, "green", 0.62),
            YoloDetection(121, 150, 28, 28, "black", 0.58),
        ]
        resolved_amb = resolve_cross_class_conflicts(amb, cfg)
        self.assertEqual([d.label for d in resolved_amb], ["unknown"])

        # 3. Clear margin green (0.85) vs black (0.50) -> keeps green.
        clear = [
            YoloDetection(120, 150, 28, 28, "green", 0.85),
            YoloDetection(121, 150, 28, 28, "black", 0.50),
        ]
        resolved_clear = resolve_cross_class_conflicts(clear, cfg)
        self.assertEqual([d.label for d in resolved_clear], ["green"])

        # 4. Block sitting on red_zone / purple_ramp is never suppressed by surface boxes.
        on_surface = [
            YoloDetection(40, 20, 240, 75, "red_zone", 0.90),
            YoloDetection(60, 40, 26, 26, "green", 0.80),
        ]
        resolved_surf = resolve_cross_class_conflicts(on_surface, cfg)
        self.assertEqual(sorted(d.label for d in resolved_surf), ["green", "red_zone"])

    def test_touching_same_color_blocks_stay_separate_and_large_closeup_is_valid(self) -> None:
        cfg = RescueVisionConfig(frame_width=320, frame_height=224)
        # Two touching green blocks in near_corral_roi [88, 128, 144, 96]: LAB merges them, YOLO counts 2!
        dets = [
            YoloDetection(100, 145, 36, 36, "green", 0.88),
            YoloDetection(136, 145, 36, 36, "green", 0.84),
        ]
        blobs = detections_to_blobs(resolve_cross_class_conflicts(dets, cfg), cfg)
        state = RescueVisionProcessor(cfg).process(
            blobs,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
            max_materials_per_trip=3,
        )
        self.assertEqual(state.corral_green_cnt, 2)
        self.assertTrue(bool(state.flags & VIS_FLAG_CORRAL_SAFE))
        self.assertTrue(bool(state.flags & VIS_FLAG_SWEEP_CLEAR))

        # Close-up YOLO block with area 110x100 = 11000 px (> LAB max_block_pixels=9500) remains valid!
        big_det = [YoloDetection(105, 124, 110, 100, "green", 0.91)]
        big_blobs = detections_to_blobs(big_det, cfg)
        st_big = RescueVisionProcessor(cfg).process(
            big_blobs,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
        )
        self.assertEqual(st_big.corral_green_cnt, 1)
        self.assertEqual(st_big.corral_unknown_cnt, 0)
        self.assertTrue(bool(st_big.flags & VIS_FLAG_CORRAL_SAFE))

    def test_far_view_small_yolo_target_confidence_and_opponent_alert(self) -> None:
        cfg = RescueVisionConfig(frame_width=320, frame_height=224)
        dets = [
            YoloDetection(155, 80, 8, 7, "green", 0.77),  # 56 px (< LAB min 90, >= YOLO min 36)
            YoloDetection(20, 110, 42, 42, "opponent", 0.68),  # 1764 px (< LAB opp 2200), y2=152 >= 145
        ]
        blobs = detections_to_blobs(resolve_cross_class_conflicts(dets, cfg), cfg)
        st = RescueVisionProcessor(cfg).process(
            blobs,
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
        )
        self.assertTrue(bool(st.flags & VIS_FLAG_TARGET_VALID))
        self.assertEqual(st.target_type, TARGET_GREEN_MATERIAL)
        self.assertEqual(st.confidence, 77)
        self.assertTrue(bool(st.flags & VIS_FLAG_OPPONENT_NEAR))

    def test_corral_graze_filtering_vs_fail_closed_hazard_graze(self) -> None:
        cfg = RescueVisionConfig(frame_width=320, frame_height=224)
        # near_corral_roi = [88, 128, 144, 96] -> x in [88, 232).
        # Green box grazes 1 px inside x=88 (area overlap = 1*20 = 20 < 25, center outside) -> NOT counted.
        # Cyan box grazes 1 px inside x=88 -> MUST still fail closed (corral_cyan_cnt = 1)!
        dets = [
            YoloDetection(69, 150, 20, 20, "green", 0.80),  # x2=89 -> 1x20=20 px overlap (< 25 and < 15% of 400=60)
            YoloDetection(69, 180, 20, 20, "cyan", 0.30),   # x2=89 -> 1 px graze into corral
        ]
        blobs = detections_to_blobs(resolve_cross_class_conflicts(dets, cfg), cfg)
        st = RescueVisionProcessor(cfg).process(
            blobs,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
        )
        self.assertEqual(st.corral_green_cnt, 0)
        self.assertEqual(st.corral_cyan_cnt, 1)
        self.assertFalse(bool(st.flags & VIS_FLAG_CORRAL_SAFE))

    def test_outside_front_right_corner_block_triggers_front_guard_not_corral_overflow(self) -> None:
        cfg = RescueVisionConfig(
            frame_width=320,
            frame_height=224,
            near_corral_roi=[30, 108, 236, 116],
            near_drop_roi=[24, 0, 256, 66],
            vision_backend="hybrid",
            hybrid_lab_unknown_backup=False,
        )
        proc = RescueVisionProcessor(cfg)

        # 1. Real-snapshot geometry (snap_20261217_130744_560): green inside corral + orange outside
        #    front-right corner (7.8% corner clip into corral_roi, 812 px inside near_drop_roi).
        #    MUST NOT inflate corral_orange_cnt; MUST clear VIS_FLAG_DROP_PATH_CLEAR for closed-gate escape.
        dets_orange = [
            YoloDetection(19, 125, 84, 87, "green", 0.89),
            YoloDetection(252, 37, 68, 114, "orange", 0.92),
        ]
        blobs_orange = detections_to_blobs(resolve_cross_class_conflicts(dets_orange, cfg), cfg)
        st_orange = proc.process(
            blobs_orange,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
            drop_pushing=False,
        )
        self.assertEqual(st_orange.corral_green_cnt, 1)
        self.assertEqual(st_orange.corral_orange_cnt, 0)
        self.assertFalse(bool(st_orange.flags & VIS_FLAG_DROP_PATH_CLEAR))
        self.assertLess(st_orange.target_err_x_mrad, -100)  # Blocker on right -> negative bearing

        # 2. Real-snapshot geometry (snap_20261217_130657_772): outside front-right cyan corner clip
        #    (0.6% corner clip into corral_roi, inside near_drop_roi) MUST NOT falsely open gate as
        #    in-corral cyan, while STILL strictly blocking VIS_FLAG_DROP_PATH_CLEAR.
        dets_cyan = [
            YoloDetection(19, 125, 84, 87, "green", 0.89),
            YoloDetection(263, 48, 55, 68, "cyan", 0.92),
        ]
        blobs_cyan = detections_to_blobs(resolve_cross_class_conflicts(dets_cyan, cfg), cfg)
        st_cyan = proc.process(
            blobs_cyan,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
            drop_pushing=False,
        )
        self.assertEqual(st_cyan.corral_green_cnt, 1)
        self.assertEqual(st_cyan.corral_cyan_cnt, 0)
        self.assertFalse(bool(st_cyan.flags & VIS_FLAG_DROP_PATH_CLEAR))
        self.assertLess(st_cyan.target_err_x_mrad, -100)  # Front-right cyan -> negative bearing

        # 3. True inside-corral green block pressed tight against front white bar (snap_20261217_121922_194:
        #    47.9% overlap, cx inside corral) remains counted as inside corral.
        dets_front_inside = [YoloDetection(136, 71, 64, 71, "green", 0.89)]
        blobs_front_inside = detections_to_blobs(resolve_cross_class_conflicts(dets_front_inside, cfg), cfg)
        st_front_inside = proc.process(
            blobs_front_inside,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
            drop_pushing=False,
        )
        self.assertEqual(st_front_inside.corral_green_cnt, 1)
        self.assertTrue(bool(st_front_inside.flags & VIS_FLAG_DROP_PATH_CLEAR))
        self.assertEqual(st_front_inside.target_err_x_mrad, 0)

        # 4. Outside front-left block reports positive blocker bearing (> 0) so firmware curves RIGHT.
        dets_front_left = [
            YoloDetection(136, 130, 64, 71, "green", 0.89),
            YoloDetection(30, 10, 56, 50, "orange", 0.90),
        ]
        blobs_front_left = detections_to_blobs(resolve_cross_class_conflicts(dets_front_left, cfg), cfg)
        st_front_left = proc.process(
            blobs_front_left,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
            drop_pushing=False,
        )
        self.assertEqual(st_front_left.corral_green_cnt, 1)
        self.assertEqual(st_front_left.corral_orange_cnt, 0)
        self.assertFalse(bool(st_front_left.flags & VIS_FLAG_DROP_PATH_CLEAR))
        self.assertGreater(st_front_left.target_err_x_mrad, 100)

        # 5. Outside front-center block whose YOLO box extends slightly past y=108 (< 25% overlap)
        #    is NOT counted in corral and still triggers front conflict guard.
        dets_tall_front = [
            YoloDetection(19, 125, 84, 87, "green", 0.89),
            YoloDetection(130, 15, 70, 103, "orange", 0.90),
        ]
        blobs_tall_front = detections_to_blobs(resolve_cross_class_conflicts(dets_tall_front, cfg), cfg)
        st_tall_front = proc.process(
            blobs_tall_front,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
            drop_pushing=False,
        )
        self.assertEqual(st_tall_front.corral_green_cnt, 1)
        self.assertEqual(st_tall_front.corral_orange_cnt, 0)
        self.assertFalse(bool(st_tall_front.flags & VIS_FLAG_DROP_PATH_CLEAR))

    def test_hybrid_near_view_lab_cyan_and_unknown_safety_net_and_drop_confirm(self) -> None:
        cfg = RescueVisionConfig(frame_width=320, frame_height=224)
        floor = (85, 0, 0)
        red_zone = (45, 55, 20)
        purple_ramp = (45, 40, -35)
        green_lab = (55, -35, 30)
        cyan_lab = (65, -32, -24)
        unknown_lab = (55, 5, 85)
        labels = ["green", "black", "orange", "cyan", "opponent"]

        # Pre-push frame: red safe zone positioned so frame center (x=160) aligns inside its LEFT
        # (material) half [100, 192], plus associated purple ramp and 1 green block in corral.
        pre_img = _FakeMaixImage(320, 224, floor)
        pre_img.fill_rect(100, 20, 220, 75, red_zone)
        pre_img.fill_rect(100, 95, 220, 15, purple_ramp)
        pre_img.fill_rect(140, 150, 24, 24, green_lab)

        # Post-push frame: green block moved into left half (material half) of red zone; corral empty.
        post_img = _FakeMaixImage(320, 224, floor)
        post_img.fill_rect(100, 20, 220, 75, red_zone)
        post_img.fill_rect(100, 95, 220, 15, purple_ramp)
        post_img.fill_rect(140, 40, 24, 24, green_lab)

        # Hazard-miss frame: YOLO misses a cyan corner peeking into near_sweep_roi [232, 118, 64, 106].
        cyan_miss_img = _FakeMaixImage(320, 224, floor)
        cyan_miss_img.fill_rect(140, 150, 24, 24, green_lab)
        cyan_miss_img.fill_rect(240, 150, 12, 10, cyan_lab)  # 120 px cyan in sweep ROI

        # Unknown-obstacle frame: YOLO detects green block, misses an unknown object in corral.
        unk_img = _FakeMaixImage(320, 224, floor)
        unk_img.fill_rect(140, 150, 24, 24, green_lab)
        unk_img.fill_rect(100, 150, 12, 10, unknown_lab)  # 120 px unknown in corral

        # Both YOLO and LAB see the same cyan block in corral -> MUST NOT double-count (count == 1).
        cyan_both_img = _FakeMaixImage(320, 224, floor)
        cyan_both_img.fill_rect(140, 150, 20, 20, cyan_lab)

        fake_det = _FakeMaixYoloDetector(
            labels=labels,
            per_image_outputs={
                id(pre_img): [_FakeRawYoloObj(140, 150, 24, 24, 0, 0.90)],
                id(post_img): [_FakeRawYoloObj(140, 40, 24, 24, 0, 0.88)],
                id(cyan_miss_img): [_FakeRawYoloObj(140, 150, 24, 24, 0, 0.90)],
                id(unk_img): [_FakeRawYoloObj(140, 150, 24, 24, 0, 0.90)],
                id(cyan_both_img): [_FakeRawYoloObj(140, 150, 20, 20, 3, 0.65)],
            },
            dual_buff=False,
        )
        adapter = MaixYoloAdapter("stub.mud", dual_buff=False, detector=fake_det)
        extractor = HybridVisionExtractor(cfg, detector=adapter)
        processor = RescueVisionProcessor(cfg)

        # 1. Pre-push baseline ready + zero false unknown from YOLO green block.
        pre_blobs, aligned_pre, ready = extractor.extract(pre_img, scan_unknown_near=True)
        self.assertTrue(ready)
        self.assertIs(aligned_pre, pre_img)
        st_pre = processor.process(
            pre_blobs,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
        )
        self.assertEqual(st_pre.corral_green_cnt, 1)
        self.assertEqual(st_pre.corral_unknown_cnt, 0)
        self.assertTrue(bool(st_pre.flags & VIS_FLAG_HOME_VALID))
        self.assertTrue(bool(st_pre.flags & VIS_FLAG_HOME_HALF_MATCH))
        self.assertTrue(bool(st_pre.flags & VIS_FLAG_DROP_PATH_CLEAR))
        self.assertTrue(bool(st_pre.flags & VIS_FLAG_DROP_BASELINE_READY))

        # 2. Post-push drop confirmation succeeds cleanly.
        post_blobs, _, _ = extractor.extract(post_img, scan_unknown_near=True)
        st_post = processor.process(
            post_blobs,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            gate_closed=False,
            gate_settled=True,
        )
        self.assertEqual(st_post.corral_green_cnt, 0)
        self.assertTrue(bool(st_post.flags & VIS_FLAG_DROP_CONFIRMED))

        # 3. LAB cyan safety net catches YOLO miss in sweep ROI.
        cm_blobs, _, _ = extractor.extract(cyan_miss_img, scan_unknown_near=True)
        st_cm = RescueVisionProcessor(cfg).process(
            cm_blobs, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False
        )
        self.assertFalse(bool(st_cm.flags & VIS_FLAG_SWEEP_CLEAR))

        # 4. LAB unknown safety net catches unmodeled obstacle in corral.
        uk_blobs, _, _ = extractor.extract(unk_img, scan_unknown_near=True)
        st_uk = RescueVisionProcessor(cfg).process(
            uk_blobs, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False
        )
        self.assertEqual(st_uk.corral_green_cnt, 1)
        self.assertEqual(st_uk.corral_unknown_cnt, 1)
        self.assertFalse(bool(st_uk.flags & VIS_FLAG_CORRAL_SAFE))

        # 5. YOLO + LAB agreeing on cyan does not double-count.
        cb_blobs, _, _ = extractor.extract(cyan_both_img, scan_unknown_near=True)
        st_cb = RescueVisionProcessor(cfg).process(
            cb_blobs, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False
        )
        self.assertEqual(st_cb.corral_cyan_cnt, 1)
        self.assertFalse(bool(st_cb.flags & VIS_FLAG_CORRAL_SAFE))

    def test_dual_buff_prev_frame_alignment_and_drain_depth(self) -> None:
        cfg = RescueVisionConfig(frame_width=320, frame_height=224, yolo_dual_buff=True)
        floor = (85, 0, 0)
        cyan_lab = (65, -32, -24)
        green_lab = (55, -35, 30)
        labels = ["green", "black", "orange", "cyan", "opponent"]

        # Frame 1 (pre-settle): contains cyan hazard.
        f1 = _FakeMaixImage(320, 224, floor)
        f1.fill_rect(140, 150, 20, 20, cyan_lab)
        # Frame 2 (post-settle): contains only 1 clean green block.
        f2 = _FakeMaixImage(320, 224, floor)
        f2.fill_rect(140, 150, 20, 20, green_lab)
        # Frame 3: empty floor.
        f3 = _FakeMaixImage(320, 224, floor)

        fake_det = _FakeMaixYoloDetector(
            labels=labels,
            per_image_outputs={
                id(f1): [_FakeRawYoloObj(140, 150, 20, 20, 3, 0.80)],
                id(f2): [_FakeRawYoloObj(140, 150, 20, 20, 0, 0.90)],
                id(f3): [],
            },
            dual_buff=True,
        )
        adapter = MaixYoloAdapter("stub.mud", dual_buff=True, detector=fake_det)
        extractor = HybridVisionExtractor(cfg, detector=adapter)

        fake_cam = SimpleNamespace(buff_num=3)
        self.assertEqual(_camera_drain_frames(fake_cam), 4)
        self.assertEqual(extractor.pipeline_delay_frames, 1)
        self.assertEqual(_effective_drain_frames(fake_cam, extractor), 5)

        # Call 1 (cold start): primes NPU with f1, not ready yet.
        b1, _, ready1 = extractor.extract(f1, scan_unknown_near=True)
        self.assertFalse(ready1)
        self.assertEqual(b1, [])

        # Call 2 (pass f2): returns detections for f1 AND aligns LAB against f1 (cyan only, no green!).
        b2, aligned2, ready2 = extractor.extract(f2, scan_unknown_near=True)
        self.assertTrue(ready2)
        self.assertIs(aligned2, f1)
        st2 = RescueVisionProcessor(cfg).process(
            b2, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False
        )
        self.assertEqual(st2.corral_cyan_cnt, 1)
        self.assertEqual(st2.corral_green_cnt, 0)

        # Call 3 (pass f3): returns detections for f2 AND aligns LAB against f2 (green=1, cyan=0, safe!).
        b3, aligned3, ready3 = extractor.extract(f3, scan_unknown_near=True)
        self.assertTrue(ready3)
        self.assertIs(aligned3, f2)
        st3 = RescueVisionProcessor(cfg).process(
            b3, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False
        )
        self.assertEqual(st3.corral_green_cnt, 1)
        self.assertEqual(st3.corral_cyan_cnt, 0)
        self.assertEqual(st3.corral_unknown_cnt, 0)
        self.assertTrue(bool(st3.flags & VIS_FLAG_CORRAL_SAFE))

    def test_missing_model_graceful_fallback_and_strict_error(self) -> None:
        cfg_fb = RescueVisionConfig(
            vision_backend="hybrid",
            yolo_model_path="/nonexistent/path/rescue_yolo11n.mud",
            yolo_fallback_to_lab=True,
        )
        ext = build_hybrid_extractor(cfg_fb)
        self.assertEqual(ext.active_backend, "lab")
        self.assertTrue(ext.fallback_active)
        self.assertEqual(ext.status_tag, "LAB(FB)")
        self.assertEqual(ext.pipeline_delay_frames, 0)

        cfg_strict = RescueVisionConfig(
            vision_backend="hybrid",
            yolo_model_path="/nonexistent/path/rescue_yolo11n.mud",
            yolo_fallback_to_lab=False,
        )
        with self.assertRaises(Exception):
            build_hybrid_extractor(cfg_strict)

    def test_touch_ui_vision_mode_toggle_and_lock(self) -> None:
        ui = TouchUIController(width=552, height=368, vision_mode="hybrid")
        btn = next(b for b in ui.buttons if b.button_id == "vision_mode")
        self.assertLessEqual(btn.y + btn.h, ui.height)
        cx, cy = btn.x + btn.w // 2, btn.y + btn.h // 2

        tel_open = Telemetry(status_flags=0)
        self.assertEqual(ui.handle_touch(cx, cy, True, tel_open), "vision_mode")
        self.assertEqual(ui.vision_mode, "yolo")
        self.assertTrue(ui.vision_mode_dirty)
        ui.handle_touch(cx, cy, False, tel_open)

        self.assertEqual(ui.handle_touch(cx, cy, True, tel_open), "vision_mode")
        self.assertEqual(ui.vision_mode, "lab")
        ui.handle_touch(cx, cy, False, tel_open)

        self.assertEqual(ui.handle_touch(cx, cy, True, tel_open), "vision_mode")
        self.assertEqual(ui.vision_mode, "hybrid")
        ui.handle_touch(cx, cy, False, tel_open)

        # Locked after launch -> touch ignored.
        tel_locked = Telemetry(status_flags=TEL_FLAG_CONFIG_LOCKED)
        self.assertEqual(ui.handle_touch(cx, cy, True, tel_locked), "locked")
        self.assertEqual(ui.vision_mode, "hybrid")

    def test_run_maixcam_end_to_end_with_yolo11_dual_buff_drain(self) -> None:
        """End-to-end run_maixcam() with YOLO11 dual_buff=True MUST drain buff_num+2 frames before acking gen=1."""
        floor = (85, 0, 0)
        # 4 pre-settle frames contain a green block; 2 post-settle fresh frames are empty.
        pre_frames = [_FakeMaixImage(320, 224, floor) for _ in range(4)]
        fresh_frames = [_FakeMaixImage(320, 224, floor) for _ in range(2)]
        for fr in pre_frames + fresh_frames:
            fr.resize = lambda *_: fr  # type: ignore[attr-defined]
        all_frames = pre_frames + fresh_frames

        outputs = {id(fr): [_FakeRawYoloObj(145, 130, 24, 24, 0, 0.90)] for fr in pre_frames}
        outputs.update({id(fr): [] for fr in fresh_frames})
        fake_det = _FakeMaixYoloDetector(
            labels=["green", "black", "orange", "cyan", "opponent"],
            per_image_outputs=outputs,
            dual_buff=True,
        )

        payload_gen1 = encode_telemetry(
            1,
            Telemetry(
                team=TEAM_RED,
                start_zone=1,
                status_flags=(
                    TEL_FLAG_CAMERA_SETTLED
                    | TEL_FLAG_GATE_SETTLED
                    | (1 << TEL_FLAG_PRE_MATCH_GEN_SHIFT)
                ),
            ),
        )
        written: list[bytes] = []
        cam_obj = SimpleNamespace(read=iter(all_frames).__next__, buff_num=3)
        n_iters = len(all_frames)  # 6 reads: 1 priming + 4 drained emissions + 1 fresh post-settle emission
        fake_maix = SimpleNamespace(
            app=SimpleNamespace(need_exit=iter([False] * n_iters + [True]).__next__),
            camera=SimpleNamespace(Camera=lambda *_a, **_k: cam_obj),
            display=SimpleNamespace(
                Display=lambda: SimpleNamespace(width=lambda: 552, height=lambda: 368, show=lambda _: None)
            ),
            pinmap=SimpleNamespace(set_pin_function=lambda *_: None),
            touchscreen=SimpleNamespace(TouchScreen=lambda: SimpleNamespace(read=lambda: (0, 0, False))),
            uart=SimpleNamespace(UART=lambda *_: SimpleNamespace(read=lambda: payload_gen1, write=written.append)),
            nn=SimpleNamespace(YOLO11=lambda model, dual_buff=False: fake_det),
        )

        with tempfile.TemporaryDirectory() as tmp:
            mud_path = Path(tmp) / "rescue_yolo11n.mud"
            mud_path.write_text("[basic]\ntype=cvimodel\n", encoding="utf-8")
            cfg_path = Path(tmp) / "config.json"
            cfg = RescueVisionConfig(
                frame_width=320,
                frame_height=224,
                vision_backend="hybrid",
                yolo_arch="yolo11",
                yolo_model_path=str(mud_path),
                yolo_dual_buff=True,
            )
            cfg.save(cfg_path)

            mono_seq = iter([0.0] + [1.0 + 0.06 * i for i in range(n_iters)]).__next__
            with (
                patch.dict(sys.modules, {"maix": fake_maix}),
                patch.object(maix_main, "time", SimpleNamespace(monotonic=mono_seq)),
                patch.object(maix_main, "_extract_motion_grid", return_value=[0] * (16 * 12)),
                patch.object(maix_main, "render_touch_overlay"),
            ):
                maix_main.run_maixcam(config_path=cfg_path)

        parser = RescueProtocolParser()
        states = [
            vs
            for raw_tx in written
            for fr in parser.feed(raw_tx)
            if (vs := decode_vision_state(fr)) is not None
        ]
        # Priming frame skipped -> 5 emitted VisionStates: 4 drained (gen=0, TRANSITION) + 1 fresh (gen=1, FAR, empty).
        self.assertEqual(len(states), 5)
        for idx in range(4):
            echo_gen = (states[idx].flags & VIS_FLAG_PRE_MATCH_GEN_MASK) >> VIS_FLAG_PRE_MATCH_GEN_SHIFT
            self.assertEqual(echo_gen, 0, msg=f"drain emission {idx}")
            self.assertEqual(states[idx].camera_view, CAMERA_VIEW_TRANSITION, msg=f"drain emission {idx}")
            self.assertEqual(states[idx].target_type, 0, msg=f"drain emission {idx}")
        final_gen = (states[-1].flags & VIS_FLAG_PRE_MATCH_GEN_MASK) >> VIS_FLAG_PRE_MATCH_GEN_SHIFT
        self.assertEqual(final_gen, 1)
        self.assertEqual(states[-1].camera_view, CAMERA_VIEW_FAR)
        self.assertEqual(states[-1].target_type, 0)

    def test_direct_script_launch_in_arbitrary_app_dir(self) -> None:
        """MaixCAM App launcher runs `python3 /maixapp/apps/<name>/main.py` directly with no parent package."""
        src_dir = REPO_ROOT / "maixcam"
        app_files = (
            "main.py",
            "capture_dataset.py",
            "capture_standalone.py",
            "config.py",
            "debug_server.py",
            "protocol.py",
            "serial_link.py",
            "ui.py",
            "vision.py",
            "yolo.py",
        )
        with tempfile.TemporaryDirectory() as tmp:
            # Intentionally omit __init__.py and use a non-'maixcam' folder name matching /maixapp/apps/test1128.
            app_dir = Path(tmp) / "test1128"
            app_dir.mkdir()
            for fname in app_files:
                shutil.copy2(src_dir / fname, app_dir / fname)

            probe = (
                "import runpy, sys\n"
                f"ns = runpy.run_path({str(app_dir / 'main.py')!r}, run_name='not_main')\n"
                "assert callable(ns['run_maixcam'])\n"
                "assert ns['RescueVisionConfig'].__module__ == '_maixcam_app.config'\n"
                "assert ns['TouchUIController'].__module__ == '_maixcam_app.ui'\n"
                "assert ns['RescueVisionProcessor'].__module__ == '_maixcam_app.vision'\n"
                "assert ns['HybridVisionExtractor'].__module__ == '_maixcam_app.yolo'\n"
                f"cap = runpy.run_path({str(app_dir / 'capture_dataset.py')!r}, run_name='not_main')\n"
                "assert callable(cap['run_capture'])\n"
                "assert cap['RescueVisionConfig'] is ns['RescueVisionConfig']\n"
            )
            res = subprocess.run(
                [sys.executable, "-c", probe],
                cwd=tmp,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, msg=f"stdout={res.stdout}\nstderr={res.stderr}")

            # Also execute `python <app_dir>/main.py` as __main__ with a minimal fake `maix` module.
            site_stub = Path(tmp) / "stub"
            site_stub.mkdir()
            (site_stub / "maix.py").write_text(
                "from types import SimpleNamespace\n"
                "app = SimpleNamespace(need_exit=lambda: True)\n"
                "camera = SimpleNamespace(Camera=lambda *a, **k: SimpleNamespace(read=lambda: None, buff_num=3))\n"
                "display = SimpleNamespace(Display=lambda: SimpleNamespace(width=lambda: 552, height=lambda: 368, show=lambda _: None))\n"
                "pinmap = SimpleNamespace(set_pin_function=lambda *a: None)\n"
                "touchscreen = SimpleNamespace(TouchScreen=lambda: SimpleNamespace(read=lambda: (0, 0, False)))\n"
                "uart = SimpleNamespace(UART=lambda *a: SimpleNamespace(read=lambda: b'', write=lambda _: None))\n",
                encoding="utf-8",
            )
            env_cmd = (
                f"import os, subprocess, sys; "
                f"env = dict(os.environ, PYTHONPATH={str(site_stub)!r}); "
                f"r = subprocess.run([sys.executable, {str(app_dir / 'main.py')!r}], cwd={str(app_dir)!r}, env=env, capture_output=True, text=True); "
                f"print(r.stdout); sys.stderr.write(r.stderr); sys.exit(r.returncode)"
            )
            res_main = subprocess.run(
                [sys.executable, "-c", env_cmd],
                cwd=tmp,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res_main.returncode, 0, msg=f"stdout={res_main.stdout}\nstderr={res_main.stderr}")
            self.assertIn("[maixcam]", res_main.stdout)

    def test_six_class_yolo_whole_zone_black_divider_and_3d_purple_frame_ramp(self) -> None:
        """6-class YOLO whole-zone box + 4-sided 3D purple frame + shifted 20 mm black divider."""
        cfg = RescueVisionConfig(
            frame_width=320,
            frame_height=224,
            vision_backend="hybrid",
            yolo_use_lab_surfaces=False,
        )
        floor = (85, 0, 0)
        red_lab = (45, 55, 20)
        purple_lab = (45, 40, -35)
        black_lab = (10, 0, 0)
        green_lab = (55, -35, 30)
        unknown_lab = (55, 5, 85)
        labels = ["green", "black", "orange", "cyan", "red_zone", "blue_zone"]

        def _make_3d_red_zone_frame(div_x: int = 204, fill_red: bool = True) -> _FakeMaixBinaryImage:
            # Whole 3D safe zone box x=80..310 (w=230, cx=195), y=20..120 (h=100).
            # 4-sided 10-px purple frame surrounds interior; 12-px black divider sits shifted at div_x.
            im = _FakeMaixBinaryImage(320, 224, floor)
            im.fill_rect(80, 20, 230, 10, purple_lab)    # top purple bar
            im.fill_rect(80, 110, 230, 10, purple_lab)   # bottom (front approach) purple ramp
            im.fill_rect(80, 20, 10, 100, purple_lab)    # left purple wall
            im.fill_rect(300, 20, 10, 100, purple_lab)   # right purple wall
            if fill_red:
                im.fill_rect(90, 30, div_x - 6 - 90, 80, red_lab)        # left half
                im.fill_rect(div_x + 6, 30, 300 - (div_x + 6), 80, red_lab)  # right half
            im.fill_rect(div_x - 6, 30, 12, 80, black_lab)  # 20 mm black center divider
            return im

        # 1. Pre-push frame: 1 green in corral; shifted divider at x=204 -> material left half [80, 186]
        #    contains full corral alignment footprint [136, 184] (whereas unshifted cx=195 -> [80, 177] would miss!).
        pre_img = _make_3d_red_zone_frame(div_x=204, fill_red=True)
        pre_img.fill_rect(140, 150, 24, 24, green_lab)

        # 2. Post-push straddling front purple ramp (y=96..118 crosses y=110) -> MUST NOT confirm!
        straddle_ramp_img = _make_3d_red_zone_frame(div_x=204, fill_red=True)
        straddle_ramp_img.fill_rect(120, 96, 24, 22, green_lab)

        # 3. Post-push straddling shifted black divider (x=185..209 crosses 204-18=186) -> MUST NOT confirm!
        straddle_div_img = _make_3d_red_zone_frame(div_x=204, fill_red=True)
        straddle_div_img.fill_rect(185, 50, 24, 24, green_lab)

        # 4. Post-push cleanly inside left material half [80, 186] past front ramp y=110 -> CONFIRMED!
        clean_drop_img = _make_3d_red_zone_frame(div_x=204, fill_red=True)
        clean_drop_img.fill_rect(120, 50, 24, 24, green_lab)

        # 5. Black-bar fallback when red mat LAB is off-calibration (only black divider + purple frame match).
        black_bar_only_img = _make_3d_red_zone_frame(div_x=204, fill_red=False)

        # 6. Red wall in background with ZERO YOLO zone detections -> MUST NOT leak red_zone from LAB!
        red_wall_img = _FakeMaixImage(320, 224, floor)
        red_wall_img.fill_rect(20, 10, 200, 60, red_lab)

        # 7. Near-view 4-sided 3D purple frame overlapping near_corral_roi: clean ramp gives 0 unknown,
        #    foreign unknown object sitting ON TOP of the ramp/zone IS still caught!
        near_ramp_clean = _FakeMaixBinaryImage(320, 224, floor)
        near_ramp_clean.fill_rect(80, 36, 230, 10, purple_lab)
        near_ramp_clean.fill_rect(80, 126, 230, 14, purple_lab)  # overlaps near_corral_roi y=128..140
        near_ramp_clean.fill_rect(80, 36, 10, 104, purple_lab)
        near_ramp_clean.fill_rect(300, 36, 10, 104, purple_lab)
        near_ramp_clean.fill_rect(90, 46, 210, 80, red_lab)

        near_ramp_unk = _FakeMaixBinaryImage(320, 224, floor)
        near_ramp_unk.fill_rect(80, 36, 230, 10, purple_lab)
        near_ramp_unk.fill_rect(80, 126, 230, 14, purple_lab)
        near_ramp_unk.fill_rect(80, 36, 10, 104, purple_lab)
        near_ramp_unk.fill_rect(300, 36, 10, 104, purple_lab)
        near_ramp_unk.fill_rect(90, 46, 210, 80, red_lab)
        near_ramp_unk.fill_rect(140, 128, 16, 12, unknown_lab)  # foreign object on top of ramp inside corral!

        zone_det = _FakeRawYoloObj(80, 20, 230, 100, 4, 0.94)  # class 4 = red_zone
        near_zone_det = _FakeRawYoloObj(80, 36, 230, 104, 4, 0.93)
        fake_det = _FakeMaixYoloDetector(
            labels=labels,
            per_image_outputs={
                id(pre_img): [zone_det, _FakeRawYoloObj(140, 150, 24, 24, 0, 0.92)],
                id(straddle_ramp_img): [zone_det, _FakeRawYoloObj(120, 96, 24, 22, 0, 0.90)],
                id(straddle_div_img): [zone_det, _FakeRawYoloObj(185, 50, 24, 24, 0, 0.90)],
                id(clean_drop_img): [zone_det, _FakeRawYoloObj(120, 50, 24, 24, 0, 0.91)],
                id(black_bar_only_img): [zone_det],
                id(red_wall_img): [],
                id(near_ramp_clean): [near_zone_det],
                id(near_ramp_unk): [near_zone_det],
            },
            dual_buff=False,
        )
        extractor = HybridVisionExtractor(cfg, detector=MaixYoloAdapter("stub.mud", detector=fake_det))
        proc = RescueVisionProcessor(cfg)

        pre_blobs, _, _ = extractor.extract(pre_img, scan_unknown_near=True)
        rz_pre = next(b for b in pre_blobs if b.label == "red_zone")
        rp_pre = next(b for b in pre_blobs if b.label == "purple_ramp")
        self.assertIsNotNone(rz_pre.divider_x)
        self.assertAlmostEqual(rz_pre.divider_x, 204.0, delta=1.5)
        self.assertGreaterEqual(rp_pre.y, 108)
        self.assertLessEqual(rp_pre.y, 112)

        st_pre = proc.process(
            pre_blobs,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
        )
        self.assertTrue(bool(st_pre.flags & VIS_FLAG_HOME_VALID))
        self.assertTrue(bool(st_pre.flags & VIS_FLAG_HOME_HALF_MATCH))
        self.assertTrue(bool(st_pre.flags & VIS_FLAG_DROP_PATH_CLEAR))
        self.assertTrue(bool(st_pre.flags & VIS_FLAG_DROP_BASELINE_READY))

        sr_blobs, _, _ = extractor.extract(straddle_ramp_img, scan_unknown_near=True)
        st_sr = proc.process(
            sr_blobs, True, True, TEAM_RED, False, mission_state=MISSION_DROP_BACKOUT_VERIFY, gate_closed=False
        )
        self.assertFalse(bool(st_sr.flags & VIS_FLAG_DROP_CONFIRMED))

        sd_blobs, _, _ = extractor.extract(straddle_div_img, scan_unknown_near=True)
        st_sd = proc.process(
            sd_blobs, True, True, TEAM_RED, False, mission_state=MISSION_DROP_BACKOUT_VERIFY, gate_closed=False
        )
        self.assertFalse(bool(st_sd.flags & VIS_FLAG_DROP_CONFIRMED))

        ok_blobs, _, _ = extractor.extract(clean_drop_img, scan_unknown_near=True)
        st_ok = proc.process(
            ok_blobs, True, True, TEAM_RED, False, mission_state=MISSION_DROP_BACKOUT_VERIFY, gate_closed=False
        )
        self.assertTrue(bool(st_ok.flags & VIS_FLAG_DROP_CONFIRMED))

        bb_blobs, _, _ = extractor.extract(black_bar_only_img, scan_unknown_near=False)
        rz_bb = next(b for b in bb_blobs if b.label == "red_zone")
        self.assertIsNotNone(rz_bb.divider_x)
        self.assertAlmostEqual(rz_bb.divider_x, 204.0, delta=1.5)

        rw_blobs, _, _ = extractor.extract(red_wall_img, scan_unknown_near=False)
        self.assertEqual([b for b in rw_blobs if b.label == "red_zone"], [])
        st_rw = RescueVisionProcessor(cfg).process(rw_blobs, False, True, TEAM_RED, False)
        self.assertFalse(bool(st_rw.flags & VIS_FLAG_HOME_VALID))

        nrc_blobs, _, _ = extractor.extract(near_ramp_clean, scan_unknown_near=True)
        st_nrc = RescueVisionProcessor(cfg).process(nrc_blobs, True, True, TEAM_RED, False)
        self.assertEqual(st_nrc.corral_unknown_cnt, 0)
        self.assertTrue(bool(st_nrc.flags & VIS_FLAG_CORRAL_SAFE))

        nru_blobs, _, _ = extractor.extract(near_ramp_unk, scan_unknown_near=True)
        st_nru = RescueVisionProcessor(cfg).process(nru_blobs, True, True, TEAM_RED, False)
        self.assertGreaterEqual(st_nru.corral_unknown_cnt, 1)
        self.assertFalse(bool(st_nru.flags & VIS_FLAG_CORRAL_SAFE))

        # Foreign obstacle on the approach ramp inside near_drop_roi blocks drop authorization.
        pre_img.fill_rect(145, 110, 12, 10, unknown_lab)
        blocked, _, _ = extractor.extract(pre_img, scan_unknown_near=True)
        status = RescueVisionProcessor(cfg).process(
            blocked, True, True, TEAM_RED, False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_closed=True, gate_settled=True,
        )
        self.assertFalse(status.flags & (VIS_FLAG_DROP_PATH_CLEAR | VIS_FLAG_DROP_BASELINE_READY))
        pre_img.fill_rect(145, 110, 12, 10, purple_lab)

    def test_lab_and_missing_model_use_front_edge_of_connected_purple_frame(self) -> None:
        img = _FakeMaixBinaryImage(320, 224, (85, 0, 0))
        img.fill_rect(80, 20, 230, 100, (45, 40, -35))
        img.fill_rect(90, 30, 210, 80, (45, 55, 20))
        img.fill_rect(198, 30, 12, 80, (10, 0, 0))
        img.fill_rect(140, 150, 24, 24, (55, -35, 30))
        for requested in ("lab", "hybrid"):
            cfg = RescueVisionConfig(vision_backend=requested)
            ext = HybridVisionExtractor(cfg, detector=None)
            def status():
                blobs, aligned, _ = ext.extract(img, scan_unknown_near=True)
                return RescueVisionProcessor(cfg).process(
                    blobs, True, True, TEAM_RED, False, mission_state=MISSION_DROP_OPEN_AND_PUSH,
                    gate_closed=True, gate_settled=True, aligned_img=aligned)
            with self.subTest(backend=requested):
                img.fill_rect(80, 110, 230, 10, (45, 40, -35))
                allowed = VIS_FLAG_DROP_PATH_CLEAR | VIS_FLAG_DROP_BASELINE_READY
                self.assertEqual(status().flags & allowed, allowed)
                img.fill_rect(210, 58, 12, 10, (10, 0, 0))  # foreign piece touching divider
                self.assertFalse(status().flags & allowed)
                img.fill_rect(210, 58, 12, 10, (45, 55, 20))
                img.fill_rect(145, 110, 12, 10, (55, 5, 85))
                self.assertFalse(status().flags & allowed)
                # Without a front edge, the other three connected sides aren't a ramp.
                img.fill_rect(90, 110, 210, 10, (85, 0, 0))
                self.assertFalse(status().flags & allowed)

    def test_pure_lab_fallback_merges_black_divider_split_zone_halves(self) -> None:
        """In pure LAB mode, two red_zone halves split by the 20 mm black divider merge into one home."""
        cfg = RescueVisionConfig(frame_width=320, frame_height=224, vision_backend="lab")
        floor = (85, 0, 0)
        red_lab = (45, 55, 20)
        black_lab = (10, 0, 0)
        img = _FakeMaixImage(320, 224, floor)
        # Left half x=100..198 (98x80), black divider x=198..210, right half x=210..308 (98x80).
        img.fill_rect(100, 20, 98, 80, red_lab)
        img.fill_rect(198, 20, 12, 80, black_lab)
        img.fill_rect(210, 20, 98, 80, red_lab)

        ext = HybridVisionExtractor(cfg, detector=None)
        blobs, _, _ = ext.extract(img, scan_unknown_near=False)
        self.assertEqual(sum(b.label == "red_zone" for b in blobs), 2)

        # Frame center x=160 fits inside merged left material half [100, 204-18=186] (footprint [136, 184]).
        st_mat = RescueVisionProcessor(cfg).process(
            blobs, False, True, TEAM_RED, True, carrying_casualty=False
        )
        self.assertTrue(bool(st_mat.flags & VIS_FLAG_HOME_VALID))
        self.assertTrue(bool(st_mat.flags & VIS_FLAG_HOME_HALF_MATCH))

        # Same pose when carrying casualty (needs RIGHT half [222, 308]) MUST report half_match=False.
        st_cas = RescueVisionProcessor(cfg).process(
            blobs, False, True, TEAM_RED, True, carrying_casualty=True
        )
        self.assertTrue(bool(st_cas.flags & VIS_FLAG_HOME_VALID))
        self.assertFalse(bool(st_cas.flags & VIS_FLAG_HOME_HALF_MATCH))

    def test_repo_maixcam_config_json_valid_for_7cls_model(self) -> None:
        cfg_path = REPO_ROOT / "maixcam" / "config.json"
        self.assertTrue(cfg_path.exists())
        cfg = RescueVisionConfig.load(cfg_path)
        cfg.validate()
        self.assertEqual((cfg.frame_width, cfg.frame_height), (320, 224))
        self.assertAlmostEqual(cfg.camera_hfov_deg, 57.0)
        self.assertEqual(cfg.serial_mode, "auto")
        self.assertEqual(cfg.vision_backend, "hybrid")
        self.assertEqual(cfg.yolo_arch, "yolo11")
        self.assertEqual(cfg.yolo_model_path, "/root/models/model_13000.mud")
        self.assertAlmostEqual(cfg.yolo_blackbar_conf_th, 0.35)
        self.assertEqual(cfg.yolo_label_map.get("blackbar"), "blackbar")
        self.assertEqual(cfg.near_drop_roi, [24, 0, 256, 66])
        self.assertEqual(cfg.near_corral_roi, [30, 108, 236, 116])
        self.assertTrue(cfg.yolo_dual_buff)
        self.assertFalse(cfg.yolo_use_lab_surfaces)

        # Off-center close-up blue_zone with black divider near left ~12% edge must still localize divider_x.
        from maixcam.yolo import refine_yolo_zone_with_lab
        from maixcam.vision import Blob as _Blob

        im_oblique = _FakeMaixBinaryImage(320, 224, (85, 0, 0))
        im_oblique.fill_rect(0, 94, 286, 128, (40, 2, -45))      # blue_zone mat
        im_oblique.fill_rect(28, 102, 16, 110, (10, 0, 0))       # 20 mm black divider shifted to x=36 (~12.6% of w)
        z_in = _Blob("blue_zone", 0, 94, 286, 128, 36608, 1.0, from_yolo=True, score=0.84)
        z_ref, _ = refine_yolo_zone_with_lab(im_oblique, z_in, cfg, extract_front_ramp=False)
        self.assertIsNotNone(z_ref.divider_x)
        self.assertAlmostEqual(z_ref.divider_x, 36.0, delta=4.0)

        bad_cfg = RescueVisionConfig(frame_width=320, frame_height=224, serial_mode="invalid")
        with self.assertRaises(ValueError):
            bad_cfg.validate()

    def test_seven_class_blackbar_divider_conflicts_and_ui(self) -> None:
        """7-class v4 blackbar maps cleanly, skips block conflicts, drives divider_x with LAB fallback, and hides in NEAR."""
        cfg = RescueVisionConfig(
            frame_width=320,
            frame_height=224,
            vision_backend="hybrid",
            yolo_use_lab_surfaces=False,
            hybrid_lab_unknown_backup=False,
        )
        for alias in ("blackbar", "Black_Bar", "black-bar", "divider"):
            self.assertEqual(normalize_yolo_label(alias, cfg), "blackbar")
        self.assertEqual(normalize_yolo_label("mystery_obj", cfg), "unknown")

        self.assertAlmostEqual(threshold_for_label("blackbar", cfg), 0.35)
        cfg_low_bb = RescueVisionConfig(
            yolo_conf_th=0.5,
            yolo_hazard_conf_th=0.4,
            yolo_opponent_conf_th=0.45,
            yolo_surface_conf_th=0.42,
            yolo_blackbar_conf_th=0.18,
        )
        self.assertAlmostEqual(min_yolo_detect_conf(cfg_low_bb), 0.18)
        for bad_th in (0.0, -0.1, 1.05, True, float("nan")):
            with self.assertRaises(ValueError):
                RescueVisionConfig(yolo_blackbar_conf_th=bad_th).validate()  # type: ignore[arg-type]

        # blackbar below threshold is dropped; overlapping blackbar NEVER suppresses a block or emits unknown.
        resolved = resolve_cross_class_conflicts(
            [
                YoloDetection(100, 40, 20, 20, "black", 0.72),
                YoloDetection(100, 40, 20, 20, "blackbar", 0.88),
                YoloDetection(140, 40, 10, 40, "blackbar", 0.34),
            ],
            cfg,
        )
        self.assertEqual(sorted(d.label for d in resolved), ["black", "blackbar"])

        floor = (85, 0, 0)
        red_lab = (45, 55, 20)
        purple_lab = (45, 40, -35)
        black_lab = (10, 0, 0)
        img = _FakeMaixBinaryImage(320, 224, floor)
        # Zone x=80..280 (w=200), y=20..120 (h=100); LAB divider sits at x=204, front purple ramp at y=110..120.
        img.fill_rect(80, 20, 200, 10, purple_lab)
        img.fill_rect(80, 110, 200, 10, purple_lab)
        img.fill_rect(80, 20, 10, 100, purple_lab)
        img.fill_rect(270, 20, 10, 100, purple_lab)
        img.fill_rect(90, 30, 108, 80, red_lab)
        img.fill_rect(198, 30, 12, 80, black_lab)
        img.fill_rect(210, 30, 60, 80, red_lab)

        labels_7 = ["green", "black", "orange", "cyan", "red_zone", "blue_zone", "blackbar"]
        zone_det = _FakeRawYoloObj(80, 20, 200, 100, 4, 0.95)
        # Candidates: outside (0.99), low containment 6/10 (0.98), valid exact 7/10 at x=120 (0.60), winner at cx=162 (0.85).
        img_match = img
        img_clamp = _FakeMaixBinaryImage(320, 224, floor)
        img_fallback = _FakeMaixBinaryImage(320, 224, floor)
        img_fallback.fill_rect(90, 30, 108, 80, red_lab)
        img_fallback.fill_rect(198, 30, 12, 80, black_lab)
        img_fallback.fill_rect(210, 30, 60, 80, red_lab)
        fake_det = _FakeMaixYoloDetector(
            labels=labels_7,
            per_image_outputs={
                id(img_match): [
                    zone_det,
                    _FakeRawYoloObj(10, 30, 10, 50, 6, 0.99),   # outside zone
                    _FakeRawYoloObj(76, 30, 10, 50, 6, 0.98),   # containment 4/10 < 0.7 (also center outside)
                    _FakeRawYoloObj(150, 0, 10, 50, 6, 0.97),   # center (155,25) inside, containment 30/50 = 0.6 < 0.7
                    _FakeRawYoloObj(120, 5, 10, 50, 6, 0.60),   # center (125,30) inside, containment 35/50 = 0.7 exact
                    _FakeRawYoloObj(156, 32, 12, 68, 6, 0.85),  # center (162,66) inside, containment 1.0 -> winner
                    _FakeRawYoloObj(154, 48, 16, 16, 1, 0.75),  # black block touching divider
                ],
                id(img_clamp): [
                    zone_det,
                    _FakeRawYoloObj(80, 30, 4, 60, 6, 0.80),    # cx=82 -> clamped to 80 + 0.08*200 = 96
                ],
                id(img_fallback): [
                    zone_det,
                    _FakeRawYoloObj(156, 32, 12, 68, 6, 0.20),  # below threshold -> LAB fallback
                ],
            },
        )
        ext = HybridVisionExtractor(cfg, detector=MaixYoloAdapter("stub.mud", detector=fake_det))

        blobs, _, ready = ext.extract(img_match, scan_unknown_near=False)
        self.assertTrue(ready)
        rz = next(b for b in blobs if b.label == "red_zone")
        self.assertAlmostEqual(rz.divider_x, 162.0)
        self.assertTrue(any(b.label == "purple_ramp" for b in blobs))
        self.assertTrue(any(b.label == "black" for b in blobs))
        self.assertTrue(any(b.label == "blackbar" for b in blobs))
        self.assertFalse(any(b.label == "unknown" for b in blobs))

        blobs_clamp, _, _ = ext.extract(img_clamp, scan_unknown_near=False)
        self.assertAlmostEqual(next(b for b in blobs_clamp if b.label == "red_zone").divider_x, 96.0)

        blobs_fb, _, _ = ext.extract(img_fallback, scan_unknown_near=False)
        rz_fb = next(b for b in blobs_fb if b.label == "red_zone")
        self.assertIsNotNone(rz_fb.divider_x)
        self.assertAlmostEqual(rz_fb.divider_x, 204.0, delta=1.5)

        # extract_front_ramp=False with matched blackbar skips LAB blob scanning completely;
        # also verify exact 7/10 containment acceptance, 6/10 rejection, and right-edge 92% clamp.
        with patch("maixcam.yolo._find_blobs_fast", side_effect=AssertionError("LAB should be skipped")):
            z_in = Blob("red_zone", 80, 20, 200, 100, 20000, 1.0, from_yolo=True, score=0.95)
            bb = Blob("blackbar", 156, 32, 12, 68, 816, 1.0, from_yolo=True, score=0.85)
            z_out, ramp_out = refine_yolo_zone_with_lab(img_match, z_in, cfg, extract_front_ramp=False, blackbars=[bb])
            self.assertAlmostEqual(z_out.divider_x, 162.0)
            self.assertIsNone(ramp_out)

            bb_60 = Blob("blackbar", 150, 0, 10, 50, 500, 1.0, from_yolo=True, score=0.99)   # 30/50 = 0.6 < 0.7
            bb_70 = Blob("blackbar", 120, 5, 10, 50, 500, 1.0, from_yolo=True, score=0.60)   # 35/50 = 0.7 exact
            z_70, _ = refine_yolo_zone_with_lab(img_match, z_in, cfg, extract_front_ramp=False, blackbars=[bb_60, bb_70])
            self.assertAlmostEqual(z_70.divider_x, 125.0)

            bb_right = Blob("blackbar", 276, 30, 4, 60, 240, 1.0, from_yolo=True, score=0.80)  # cx=278 -> 80+0.92*200=264
            z_r, _ = refine_yolo_zone_with_lab(img_match, z_in, cfg, extract_front_ramp=False, blackbars=[bb_right])
            self.assertAlmostEqual(z_r.divider_x, 264.0)

        # yolo_use_lab_surfaces=True drops stray blackbar detections alongside YOLO surfaces.
        cfg_lab_surf = RescueVisionConfig(
            frame_width=320, frame_height=224, vision_backend="hybrid", yolo_use_lab_surfaces=True
        )
        ext_lab = HybridVisionExtractor(cfg_lab_surf, detector=MaixYoloAdapter("stub.mud", detector=fake_det))
        blobs_lab, _, _ = ext_lab.extract(img_match, scan_unknown_near=False)
        self.assertFalse(any(b.label == "blackbar" for b in blobs_lab))

        # RescueVisionProcessor ignores blackbar in both FAR and NEAR (even inside corral/drop ROIs).
        near_bb_corral = Blob("blackbar", 130, 140, 12, 50, 600, 1.0, from_yolo=True, score=0.9)
        near_bb_drop = Blob("blackbar", 130, 20, 12, 40, 480, 1.0, from_yolo=True, score=0.9)
        proc = RescueVisionProcessor(cfg)
        for cam_near in (False, True):
            st = proc.process(
                [near_bb_corral, near_bb_drop],
                camera_near_cmd=cam_near,
                camera_settled=True,
                team=TEAM_RED,
                first_green_unlocked=False,
            )
            self.assertEqual((st.corral_green_cnt, st.corral_black_cnt, st.corral_orange_cnt), (0, 0, 0))
            self.assertEqual((st.corral_cyan_cnt, st.corral_unknown_cnt), (0, 0))
            self.assertEqual(st.target_type, 0)
            self.assertFalse(bool(st.flags & (VIS_FLAG_TARGET_VALID | VIS_FLAG_HOME_VALID)))
            if cam_near:
                self.assertTrue(bool(st.flags & VIS_FLAG_CORRAL_SAFE))
                self.assertTrue(bool(st.flags & VIS_FLAG_DROP_PATH_CLEAR))

        # UI overlay draws blackbar as yellow "bar:..." in FAR (distinct from "blac:...") and hides it in NEAR.
        ui_ctrl = TouchUIController(width=320, height=224)
        sample_blobs = [
            Blob("black", 40, 40, 20, 20, 400, 1.0, from_yolo=True, score=0.90),
            Blob("blackbar", 156, 32, 12, 68, 816, 1.0, from_yolo=True, score=0.80),
        ]
        fake_maix_ui = SimpleNamespace(
            image=SimpleNamespace(Color=SimpleNamespace(from_rgb=lambda r, g, b: (r, g, b)))
        )

        def _render_strings(near: bool) -> list[tuple[str, tuple[int, int, int]]]:
            drawn: list[tuple[str, tuple[int, int, int]]] = []
            canvas = SimpleNamespace(
                draw_rect=lambda *_a, **_k: None,
                draw_line=lambda *_a, **_k: None,
                draw_string=lambda _x, _y, text, color=(0, 0, 0), **_k: drawn.append((text, color)),
            )
            tel = Telemetry(status_flags=TEL_FLAG_CAMERA_NEAR if near else 0)
            with patch.dict(sys.modules, {"maix": fake_maix_ui}):
                render_touch_overlay(canvas, ui_ctrl, tel, blobs=sample_blobs, cfg=cfg)
            return drawn

        far_texts = _render_strings(near=False)
        self.assertIn(("bar:0.80", (255, 240, 40)), far_texts)
        self.assertTrue(any(t == "blac:0.90" for t, _ in far_texts))
        near_texts = _render_strings(near=True)
        self.assertFalse(any(t.startswith("bar:") for t, _ in near_texts))

    def test_dual_serial_transport_auto_usb_uart_and_reconnect(self) -> None:
        """Auto mode prefers USB CDC, falls back to UART1, and reconnects on /dev/ttyACM* drop."""
        from maixcam.serial_link import DualSerialTransport

        class _FakePort:
            def __init__(self, dev: str) -> None:
                self.dev = dev
                self.closed = False
                self.fail_io = False
                self.rx = b""
                self.tx: list[bytes] = []

            def read(self) -> bytes:
                if self.fail_io:
                    raise OSError("usb hangup")
                out, self.rx = self.rx, b""
                return out

            def write(self, data: bytes) -> None:
                if self.fail_io:
                    raise OSError("usb hangup")
                self.tx.append(bytes(data))

            def close(self) -> None:
                self.closed = True

        usb_devs: list[str] = ["/dev/ttyACM0"]
        opened_usb: list[_FakePort] = []
        opened_uart: list[_FakePort] = []
        pin_calls: list[tuple[str, str]] = []

        def _open_usb(dev: str, _baud: int) -> _FakePort:
            p = _FakePort(dev)
            opened_usb.append(p)
            return p

        def _open_uart(dev: str, _baud: int) -> _FakePort:
            p = _FakePort(dev)
            opened_uart.append(p)
            return p

        uart_mod = SimpleNamespace(UART=_open_uart)
        pinmap_mod = SimpleNamespace(set_pin_function=lambda pin, fn: pin_calls.append((pin, fn)))

        # 1. Auto mode with USB present -> opens /dev/ttyACM0 immediately.
        cfg = RescueVisionConfig(frame_width=320, frame_height=224, serial_mode="auto")
        tr = DualSerialTransport(
            cfg,
            uart_mod,
            pinmap_mod,
            usb_scanner=lambda: list(usb_devs),
            usb_opener=_open_usb,
            rescan_interval_s=0.5,
            uart_idle_switch_s=0.6,
        )
        self.assertEqual(tr.active_kind, "USB")
        self.assertEqual(tr.link_tag, "USB")
        self.assertEqual(tr.active_device, "/dev/ttyACM0")
        self.assertEqual(len(opened_uart), 0)
        gen0 = tr.generation

        # 2. USB disconnects mid-run -> closes USB fd, falls back to UART1, bumps generation.
        usb_devs.clear()
        opened_usb[-1].fail_io = True
        self.assertEqual(tr.read(now_s=1.0), b"")
        self.assertTrue(opened_usb[-1].closed)
        self.assertEqual(tr.active_kind, "UART")
        self.assertEqual(tr.link_tag, "UART")
        self.assertEqual(tr.active_device, "/dev/ttyS1")
        self.assertGreater(tr.generation, gen0)
        self.assertEqual(pin_calls, [("A19", "UART1_TX"), ("A18", "UART1_RX")])

        # 3. While UART1 actively receives valid telemetry, USB appearing does NOT yank active UART.
        tr.mark_rx_valid(now_s=1.4)
        usb_devs.append("/dev/ttyACM1")
        tr.service(now_s=1.6)
        self.assertEqual(tr.active_kind, "UART")

        # 4. Once UART1 goes silent >= 0.6s, auto mode promotes back to re-enumerated /dev/ttyACM1.
        tr.service(now_s=2.2)
        self.assertEqual(tr.active_kind, "USB")
        self.assertEqual(tr.active_device, "/dev/ttyACM1")
        self.assertTrue(opened_uart[-1].closed)
        tr.write(b"\xaa\x55", now_s=2.3)
        self.assertEqual(opened_usb[-1].tx, [b"\xaa\x55"])
        tr.close()
        self.assertTrue(opened_usb[-1].closed)

        # 5. Forced "usb" mode tolerates missing device without crashing and connects when plugged in.
        usb_devs.clear()
        cfg_usb = RescueVisionConfig(frame_width=320, frame_height=224, serial_mode="usb")
        tr_usb = DualSerialTransport(
            cfg_usb,
            uart_mod,
            pinmap_mod,
            usb_scanner=lambda: list(usb_devs),
            usb_opener=_open_usb,
            rescan_interval_s=0.5,
        )
        self.assertEqual(tr_usb.active_kind, "NONE")
        self.assertEqual(tr_usb.link_tag, "USB?")
        self.assertEqual(tr_usb.read(now_s=0.2), b"")
        usb_devs.append("/dev/ttyACM0")
        tr_usb.service(now_s=1.0)
        self.assertEqual(tr_usb.active_kind, "USB")
        self.assertEqual(tr_usb.active_device, "/dev/ttyACM0")

        # 6. Forced "uart" mode stays on UART1 even when /dev/ttyACM0 exists.
        cfg_uart = RescueVisionConfig(frame_width=320, frame_height=224, serial_mode="uart")
        tr_uart = DualSerialTransport(
            cfg_uart,
            uart_mod,
            pinmap_mod,
            usb_scanner=lambda: ["/dev/ttyACM0"],
            usb_opener=_open_usb,
            rescan_interval_s=0.5,
        )
        self.assertEqual(tr_uart.active_kind, "UART")
        tr_uart.service(now_s=2.0)
        self.assertEqual(tr_uart.active_kind, "UART")

    def test_far_drop_backout_front_residual_and_mat_base_check(self) -> None:
        """FAR DROP_BACKOUT_VERIFY flags un-pushed front residual blocks and uses foot LAB mat check on oblique zones."""
        cfg = RescueVisionConfig(frame_width=320, frame_height=224, camera_hfov_deg=57.0)
        proc = RescueVisionProcessor(cfg)

        # Real snapshot geometry from snap_20261218_164220_579:
        # #2 green sits on white floor right outside front-left ramp corner (y2=173, bearing=+64 mrad);
        # #3 orange (y2=151) & #4 green (y2=138) sit on white floor inside oblique red_zone AABB (y2=152).
        red_zone = Blob("red_zone", 87, 56, 233, 96, 22368, 1.0, from_yolo=True, score=0.88, divider_x=231.5)
        ramp = Blob("purple_ramp", 169, 107, 86, 37, 902, 0.28, from_yolo=False)
        green_stuck = Blob("green", 123, 134, 33, 39, 1287, 1.0, from_yolo=True, score=0.88)
        orange_outside = Blob("orange", 236, 107, 43, 44, 1892, 1.0, from_yolo=True, score=0.88)
        green_far_right = Blob("green", 274, 108, 29, 30, 870, 1.0, from_yolo=True, score=0.88)

        class _FakeFootImg:
            def __init__(self, mat_rects: list[tuple[int, int, int, int]], purple_rects: list[tuple[int, int, int, int]] | None = None) -> None:
                self._mat_rects = mat_rects
                self._purple_rects = purple_rects or []

            def find_blobs(self, thresholds, roi=(0, 0, 320, 224), **_kwargs):
                th = thresholds[0]
                is_red = th == tuple(cfg.lab_thresholds["red_zone"])
                is_purple = th == tuple(cfg.lab_thresholds["purple_ramp"])
                rects = self._mat_rects if is_red else (self._purple_rects if is_purple else [])
                rx, ry, rw, rh = roi
                out = []
                for mx1, my1, mx2, my2 in rects:
                    ix1, iy1 = max(rx, mx1), max(ry, my1)
                    ix2, iy2 = min(rx + rw, mx2), min(ry + rh, my2)
                    if ix2 > ix1 and iy2 > iy1:
                        px = (ix2 - ix1) * (iy2 - iy1)
                        out.append(SimpleNamespace(pixels=lambda p=px: p))
                return out

        # 1. Pure-floor snapshot: #2 green is a front residual -> VIS_FLAG_DROP_CONFIRMED=0, target points at #2 green.
        white_floor_img = _FakeFootImg(mat_rects=[(105, 65, 220, 118)])
        st_res = proc.process(
            [red_zone, ramp, green_stuck, orange_outside, green_far_right],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            carrying_casualty=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            aligned_img=white_floor_img,
        )
        self.assertFalse(bool(st_res.flags & VIS_FLAG_DROP_CONFIRMED))
        self.assertTrue(bool(st_res.flags & VIS_FLAG_TARGET_VALID))
        self.assertEqual(st_res.target_type, TARGET_GREEN_MATERIAL)
        self.assertEqual(st_res.target_err_x_mrad, proc.bearing_mrad(green_stuck.cx))

        # 2. Same oblique floor image when delivering orange casualty (unlocked): #3 orange is on white floor
        #    (0 red-mat pixels under y2=151) and within +/-22 deg -> caught as residual, NOT swallowed by red_zone AABB!
        st_orange_res = proc.process(
            [red_zone, ramp, orange_outside, green_far_right],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
            carrying_casualty=True,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            aligned_img=white_floor_img,
        )
        self.assertFalse(bool(st_orange_res.flags & VIS_FLAG_DROP_CONFIRMED))
        self.assertEqual(st_orange_res.target_type, TARGET_ORANGE_CASUALTY)
        self.assertEqual(st_orange_res.target_err_x_mrad, proc.bearing_mrad(orange_outside.cx))

        # 3. Once the green block IS pushed inside the red mat (mat pixels right below y2), and only far-right
        #    green (#4 at -399 mrad, outside +/-385 mrad sector) remains outside -> VIS_FLAG_DROP_CONFIRMED=1!
        green_in_mat = Blob("green", 140, 75, 28, 30, 840, 1.0, from_yolo=True, score=0.88)
        st_ok = proc.process(
            [red_zone, ramp, green_in_mat, orange_outside, green_far_right],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            carrying_casualty=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            aligned_img=white_floor_img,
        )
        self.assertTrue(bool(st_ok.flags & VIS_FLAG_DROP_CONFIRMED))

        # 4. Block pushed just inside the inner front rim of the mat (purple ramp below y2, red mat on its side)
        #    also counts as inside safe zone -> VIS_FLAG_DROP_CONFIRMED=1.
        green_inner_rim = Blob("green", 140, 92, 28, 30, 840, 1.0, from_yolo=True, score=0.88)
        inner_rim_img = _FakeFootImg(
            mat_rects=[(100, 70, 220, 122)],
            purple_rects=[(100, 122, 220, 134)],
        )
        st_rim = proc.process(
            [red_zone, ramp, green_inner_rim],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            carrying_casualty=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            aligned_img=inner_rim_img,
        )
        self.assertTrue(bool(st_rim.flags & VIS_FLAG_DROP_CONFIRMED))

        # 5. FAR normal search (non-backout) must NOT set VIS_FLAG_DROP_CONFIRMED, and oblique white-floor
        #    #3 orange is eligible when unlocked instead of being falsely filtered out by red_zone AABB.
        st_search = proc.process(
            [red_zone, ramp, green_stuck, orange_outside],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
            carrying_casualty=False,
            aligned_img=white_floor_img,
        )
        self.assertFalse(bool(st_search.flags & VIS_FLAG_DROP_CONFIRMED))
        self.assertEqual(st_search.target_type, TARGET_ORANGE_CASUALTY)


if __name__ == "__main__":
    unittest.main()
