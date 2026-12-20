"""Unit tests for MaixCAM pure-YOLO vision pipeline and adaptive RGB safe-zone checks."""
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
    MISSION_APPROACH_HOME,
    MISSION_APPROACH_TARGET,
    MISSION_DROP_BACKOUT_VERIFY,
    MISSION_DROP_OPEN_AND_PUSH,
    RescueProtocolParser,
    TARGET_BLACK_CORE,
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
    VIS_FLAG_DROP_CONFIRMED,
    VIS_FLAG_DROP_PATH_CLEAR,
    VIS_FLAG_HOME_HALF_MATCH,
    VIS_FLAG_HOME_VALID,
    VIS_FLAG_OPPONENT_NEAR,
    VIS_FLAG_PRE_MATCH_GEN_MASK,
    VIS_FLAG_PRE_MATCH_GEN_SHIFT,
    VIS_FLAG_SWEEP_CLEAR,
    VIS_FLAG_TARGET_HOOK_NEEDED,
    VIS_FLAG_TARGET_VALID,
    decode_vision_state,
    encode_telemetry,
)
from maixcam.ui import TouchUIController, render_touch_overlay
from maixcam.vision import Blob, RescueVisionProcessor, resolve_zone_divider_x
from maixcam.yolo import (
    HybridVisionExtractor,
    MaixYoloAdapter,
    YoloDetection,
    attach_zone_blackbar_dividers,
    build_hybrid_extractor,
    detections_to_blobs,
    min_yolo_detect_conf,
    normalize_yolo_label,
    resolve_cross_class_conflicts,
    threshold_for_label,
)
from test_maixcam_protocol_and_vision import _FakeRgbImage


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
        cfg = RescueVisionConfig(frame_width=320, frame_height=224, yolo_arch="yolo11", zone_inside_sat_th=0.25)
        cfg.validate()
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "config.json"
            cfg.save(p)
            loaded = RescueVisionConfig.load(p)
            loaded.validate()
            self.assertEqual(loaded.frame_height, 224)
            self.assertEqual(loaded.yolo_arch, "yolo11")
            self.assertAlmostEqual(loaded.yolo_hazard_conf_th, 0.25)
            self.assertAlmostEqual(loaded.zone_inside_sat_th, 0.25)

        bad_arch = RescueVisionConfig(yolo_arch="yolov3")
        with self.assertRaises(ValueError):
            bad_arch.validate()
        bad_conf = RescueVisionConfig(yolo_hazard_conf_th=0.0)
        with self.assertRaises(ValueError):
            bad_conf.validate()
        bad_sat = RescueVisionConfig(zone_inside_sat_th=-0.1)
        with self.assertRaises(ValueError):
            bad_sat.validate()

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

    def test_dual_buff_prev_frame_alignment_and_drain_depth(self) -> None:
        cfg = RescueVisionConfig(frame_width=320, frame_height=224, yolo_dual_buff=True)
        labels = ["green", "black", "orange", "cyan", "opponent"]

        # Frame 1 (pre-settle): contains cyan hazard.
        f1 = _FakeRgbImage(320, 224, (200, 200, 200), tag="f1")
        # Frame 2 (post-settle): contains only 1 clean green block.
        f2 = _FakeRgbImage(320, 224, (200, 200, 200), tag="f2")
        # Frame 3: empty floor.
        f3 = _FakeRgbImage(320, 224, (200, 200, 200), tag="f3")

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
        self.assertEqual(extractor.status_tag, "YOLO")

        # Call 1 (cold start): primes NPU with f1, not ready yet.
        b1, _, ready1 = extractor.extract(f1)
        self.assertFalse(ready1)
        self.assertEqual(b1, [])

        # Call 2 (pass f2): returns detections for f1 AND aligns image to f1.
        b2, aligned2, ready2 = extractor.extract(f2)
        self.assertTrue(ready2)
        self.assertIs(aligned2, f1)
        st2 = RescueVisionProcessor(cfg).process(
            b2, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False
        )
        self.assertEqual(st2.corral_cyan_cnt, 1)
        self.assertEqual(st2.corral_green_cnt, 0)

        # Call 3 (pass f3): returns detections for f2 AND aligns image to f2.
        b3, aligned3, ready3 = extractor.extract(f3)
        self.assertTrue(ready3)
        self.assertIs(aligned3, f2)
        st3 = RescueVisionProcessor(cfg).process(
            b3, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False
        )
        self.assertEqual(st3.corral_green_cnt, 1)
        self.assertEqual(st3.corral_cyan_cnt, 0)
        self.assertEqual(st3.corral_unknown_cnt, 0)
        self.assertTrue(bool(st3.flags & VIS_FLAG_CORRAL_SAFE))

    def test_missing_model_fails_fast_without_lab_fallback(self) -> None:
        cfg_missing = RescueVisionConfig(yolo_model_path="/nonexistent/path/model_13000.mud")
        with self.assertRaises(Exception):
            build_hybrid_extractor(cfg_missing)
        with self.assertRaises(RuntimeError):
            HybridVisionExtractor(cfg_missing, detector=None)

    def test_touch_ui_five_row_layout_and_lock(self) -> None:
        ui = TouchUIController(width=552, height=368)
        self.assertEqual(ui.vision_mode, "yolo")
        self.assertFalse(any(b.button_id == "vision_mode" for b in ui.buttons))
        for btn in ui.buttons:
            self.assertLessEqual(btn.y + btn.h, ui.height)
        btn_red = next(b for b in ui.buttons if b.button_id == "team_red")
        tel_locked = Telemetry(status_flags=TEL_FLAG_CONFIG_LOCKED)
        self.assertEqual(ui.handle_touch(btn_red.x + 5, btn_red.y + 5, True, tel_locked), "locked")

    def test_run_maixcam_end_to_end_with_yolo11_dual_buff_drain(self) -> None:
        """End-to-end run_maixcam() with YOLO11 dual_buff=True MUST drain buff_num+2 frames before acking gen=1."""
        # 4 pre-settle frames contain a green block; 2 post-settle fresh frames are empty.
        pre_frames = [_FakeRgbImage(320, 224) for _ in range(4)]
        fresh_frames = [_FakeRgbImage(320, 224) for _ in range(2)]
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
            mud_path = Path(tmp) / "model_13000.mud"
            mud_path.write_text("[basic]\ntype=cvimodel\n", encoding="utf-8")
            cfg_path = Path(tmp) / "config.json"
            cfg = RescueVisionConfig(
                frame_width=320,
                frame_height=224,
                yolo_arch="yolo11",
                yolo_model_path=str(mud_path),
                yolo_dual_buff=True,
            )
            cfg.save(cfg_path)

            mono_seq = iter([0.0] + [1.0 + 0.06 * i for i in range(n_iters)]).__next__
            with (
                patch.dict(sys.modules, {"maix": fake_maix}),
                patch.object(maix_main, "time", SimpleNamespace(monotonic=mono_seq)),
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

            mud_path = app_dir / "model.mud"
            mud_path.write_text("[basic]\ntype=cvimodel\n", encoding="utf-8")
            RescueVisionConfig(
                frame_width=320,
                frame_height=224,
                yolo_model_path=str(mud_path),
                debug_server_enabled=False,
            ).save(app_dir / "config.json")

            probe = (
                "import runpy\n"
                f"ns = runpy.run_path({str(app_dir / 'main.py')!r}, run_name='not_main')\n"
                "assert callable(ns['run_maixcam'])\n"
                "assert ns['RescueVisionConfig'].__module__ == '_maixcam_app.config'\n"
                "assert ns['TouchUIController'].__module__ == '_maixcam_app.ui'\n"
                "assert ns['RescueVisionProcessor'].__module__ == '_maixcam_app.vision'\n"
                "assert ns['HybridVisionExtractor'].__module__ == '_maixcam_app.yolo'\n"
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
                "class _FakeDet:\n"
                "    labels = ['green']\n"
                "    def __init__(self, model='', dual_buff=False): self.dual_buff = dual_buff\n"
                "    def input_format(self): return 'FMT_RGB888'\n"
                "    def detect(self, *_a, **_k): return []\n"
                "app = SimpleNamespace(need_exit=lambda: True)\n"
                "camera = SimpleNamespace(Camera=lambda *a, **k: SimpleNamespace(read=lambda: None, buff_num=3))\n"
                "display = SimpleNamespace(Display=lambda: SimpleNamespace(width=lambda: 552, height=lambda: 368, show=lambda _: None))\n"
                "pinmap = SimpleNamespace(set_pin_function=lambda *a: None)\n"
                "touchscreen = SimpleNamespace(TouchScreen=lambda: SimpleNamespace(read=lambda: (0, 0, False)))\n"
                "uart = SimpleNamespace(UART=lambda *a: SimpleNamespace(read=lambda: b'', write=lambda _: None))\n"
                "nn = SimpleNamespace(YOLO11=_FakeDet)\n",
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

    def test_repo_maixcam_config_json_valid_for_7cls_model(self) -> None:
        cfg_path = REPO_ROOT / "maixcam" / "config.json"
        self.assertTrue(cfg_path.exists())
        cfg = RescueVisionConfig.load(cfg_path)
        cfg.validate()
        self.assertEqual((cfg.frame_width, cfg.frame_height), (320, 224))
        self.assertAlmostEqual(cfg.camera_hfov_deg, 57.0)
        self.assertEqual(cfg.serial_mode, "auto")
        self.assertEqual(cfg.yolo_arch, "yolo11")
        self.assertEqual(cfg.yolo_model_path, "/root/models/model_13000.mud")
        self.assertAlmostEqual(cfg.yolo_blackbar_conf_th, 0.35)
        self.assertAlmostEqual(cfg.zone_inside_sat_th, 0.25)
        self.assertEqual(cfg.yolo_label_map.get("blackbar"), "blackbar")
        self.assertEqual(cfg.near_drop_roi, [24, 0, 256, 66])
        self.assertEqual(cfg.near_corral_roi, [30, 108, 236, 116])
        self.assertTrue(cfg.yolo_dual_buff)
        for removed in ("lab_thresholds", "arena_floor_lab", "vision_backend", "near_ramp_band_y", "enable_motion_stall_estimator"):
            self.assertFalse(hasattr(cfg, removed))

        bad_cfg = RescueVisionConfig(frame_width=320, frame_height=224, serial_mode="invalid")
        with self.assertRaises(ValueError):
            bad_cfg.validate()

    def test_seven_class_blackbar_divider_conflicts_and_ui(self) -> None:
        """7-class v4 blackbar maps cleanly, skips block conflicts, drives divider_x purely from YOLO, and hides in NEAR."""
        cfg = RescueVisionConfig(frame_width=320, frame_height=224)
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

        labels_7 = ["green", "black", "orange", "cyan", "red_zone", "blue_zone", "blackbar"]
        zone_det = _FakeRawYoloObj(80, 20, 200, 100, 4, 0.95)
        img_match = _FakeRgbImage(320, 224)
        img_clamp = _FakeRgbImage(320, 224)
        img_no_bb = _FakeRgbImage(320, 224)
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
                id(img_no_bb): [
                    zone_det,
                    _FakeRawYoloObj(156, 32, 12, 68, 6, 0.20),  # below threshold -> divider_x=None (uses zone.cx)
                ],
            },
        )
        ext = HybridVisionExtractor(cfg, detector=MaixYoloAdapter("stub.mud", detector=fake_det))

        blobs, _, ready = ext.extract(img_match)
        self.assertTrue(ready)
        rz = next(b for b in blobs if b.label == "red_zone")
        self.assertAlmostEqual(rz.divider_x, 162.0)
        self.assertTrue(any(b.label == "black" for b in blobs))
        self.assertTrue(any(b.label == "blackbar" for b in blobs))
        self.assertFalse(any(b.label == "unknown" for b in blobs))

        blobs_clamp, _, _ = ext.extract(img_clamp)
        self.assertAlmostEqual(next(b for b in blobs_clamp if b.label == "red_zone").divider_x, 96.0)

        blobs_no_bb, _, _ = ext.extract(img_no_bb)
        rz_no_bb = next(b for b in blobs_no_bb if b.label == "red_zone")
        self.assertIsNone(rz_no_bb.divider_x)

        # Direct unit check of exact 7/10 containment acceptance, 6/10 rejection, and right-edge 92% clamp.
        z_in = Blob("red_zone", 80, 20, 200, 100, 20000, 1.0, from_yolo=True, score=0.95)
        bb_60 = Blob("blackbar", 150, 0, 10, 50, 500, 1.0, from_yolo=True, score=0.99)   # 30/50 = 0.6 < 0.7
        bb_70 = Blob("blackbar", 120, 5, 10, 50, 500, 1.0, from_yolo=True, score=0.60)   # 35/50 = 0.7 exact
        out_70 = attach_zone_blackbar_dividers([z_in, bb_60, bb_70], cfg)
        self.assertAlmostEqual(next(b for b in out_70 if b.label == "red_zone").divider_x, 125.0)

        bb_right = Blob("blackbar", 276, 30, 4, 60, 240, 1.0, from_yolo=True, score=0.80)  # cx=278 -> 80+0.92*200=264
        out_r = attach_zone_blackbar_dividers([z_in, bb_right], cfg)
        self.assertAlmostEqual(next(b for b in out_r if b.label == "red_zone").divider_x, 264.0)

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

    def test_edge_clipped_zone_missing_blackbar_uses_outer_edge_not_center(self) -> None:
        """Missing blackbar on a single-edge-clipped safe zone treats visible part as the inner half, not center split."""
        cfg = RescueVisionConfig()
        proc = RescueVisionProcessor(cfg)

        # 1. Left-clipped (match 161215 vf=561): x=0..81, blackbar scrolled off left edge -> visible is right (CAS) half.
        bz_left_clip = Blob("blue_zone", 0, 26, 81, 56, 4536, 1.0, from_yolo=True, score=0.84)
        self.assertEqual(resolve_zone_divider_x(0, 81, None, 320), (0.0, "left_clip"))
        x1_c, x2_c, aim_c = proc._target_half_bounds(bz_left_clip, TEAM_BLUE, carrying_casualty=True)
        self.assertAlmostEqual(x1_c, 18.0)
        self.assertAlmostEqual(x2_c, 81.0)
        self.assertAlmostEqual(aim_c, 81.0 - 0.62 * 81.0)  # inward-biased CAS half (keeps zone ~4/5 in frame, away from right outer ramp)
        # If carrying material (left half) while only CAS is visible on left edge, aim at x=0 (turn left) and no match.
        x1_m, x2_m, aim_m = proc._target_half_bounds(bz_left_clip, TEAM_BLUE, carrying_casualty=False)
        self.assertLess(x2_m, x1_m)
        self.assertAlmostEqual(aim_m, 0.0)

        # 2. Right-clipped (match 161215 vf=126): x=250..320, blackbar off right edge -> visible is left (MAT) half.
        bz_right_clip = Blob("blue_zone", 250, 24, 70, 42, 2940, 1.0, from_yolo=True, score=0.84)
        self.assertEqual(resolve_zone_divider_x(250, 320, None, 320), (320.0, "right_clip"))
        _, _, aim_mat = proc._target_half_bounds(bz_right_clip, TEAM_BLUE, carrying_casualty=False)
        self.assertAlmostEqual(aim_mat, 250.0 + 0.62 * 70.0)  # inward-biased MAT half (away from left outer ramp)
        x1_rc, x2_rc, aim_rc = proc._target_half_bounds(bz_right_clip, TEAM_BLUE, carrying_casualty=True)
        self.assertLess(x2_rc, x1_rc)
        self.assertAlmostEqual(aim_rc, 320.0)

        # 2b. Full safe zone with YOLO blackbar (match 200425 drop precheck): aim biases inward (62% from outer edge)
        #     on both MAT and CAS halves while staying well clear of the 20 mm blackbar margin.
        bz_full = Blob("blue_zone", 10, 100, 300, 120, 36000, 1.0, from_yolo=True, score=0.88, divider_x=160.0)
        x1_fm, x2_fm, aim_fm = proc._target_half_bounds(bz_full, TEAM_BLUE, carrying_casualty=False)
        self.assertAlmostEqual(aim_fm, 10.0 + 0.62 * 150.0)
        self.assertGreater(aim_fm, 0.5 * (10.0 + 160.0))
        self.assertLess(aim_fm, x2_fm)
        x1_fc, x2_fc, aim_fc = proc._target_half_bounds(bz_full, TEAM_BLUE, carrying_casualty=True)
        self.assertAlmostEqual(aim_fc, 310.0 - 0.62 * 150.0)
        self.assertLess(aim_fc, 0.5 * (160.0 + 310.0))
        self.assertGreater(aim_fc, x1_fc)

        # 3. Real YOLO blackbar always takes precedence even when edge-clipped.
        self.assertEqual(resolve_zone_divider_x(0, 87, 10.5, 320), (10.5, "yolo"))

        # 4. Unclipped full zone or full-width close-up (vf=175: 0..305) still falls back to box center.
        self.assertEqual(resolve_zone_divider_x(60, 240, None, 320), (150.0, "center"))
        self.assertEqual(resolve_zone_divider_x(0, 305, None, 320), (152.5, "center"))

        # 5. Touch UI overlay hides fake center divider line and labels only the visible half when edge-clipped.
        ui_ctrl = TouchUIController(width=320, height=224)
        fake_maix_ui = SimpleNamespace(
            image=SimpleNamespace(Color=SimpleNamespace(from_rgb=lambda r, g, b: (r, g, b)))
        )
        drawn_texts: list[str] = []
        drawn_lines: list[tuple[int, int, int, int]] = []
        canvas = SimpleNamespace(
            draw_rect=lambda *_a, **_k: None,
            draw_line=lambda x1, y1, x2, y2, **_k: drawn_lines.append((x1, y1, x2, y2)),
            draw_string=lambda _x, _y, text, **_k: drawn_texts.append(text),
        )
        with patch.dict(sys.modules, {"maix": fake_maix_ui}):
            render_touch_overlay(canvas, ui_ctrl, Telemetry(status_flags=0), blobs=[bz_left_clip], cfg=cfg)
        self.assertEqual(drawn_lines, [])
        self.assertIn("CAS", drawn_texts)
        self.assertNotIn("MAT", drawn_texts)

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

    def test_far_drop_backout_front_residual_and_adaptive_rgb_zone_check(self) -> None:
        """FAR DROP_BACKOUT_VERIFY flags un-pushed residuals using white-floor adaptive RGB column checks."""
        cfg = RescueVisionConfig(frame_width=320, frame_height=224, camera_hfov_deg=57.0, zone_inside_sat_th=0.25)
        proc = RescueVisionProcessor(cfg)

        # Real snapshot geometry from snap_20261218_164220_579:
        # #2 green sits on white floor right outside front-left ramp corner (y2=173, bearing=+64 mrad);
        # #3 orange (y2=151) & #4 green (y2=138) sit on white floor inside oblique red_zone AABB (y2=152).
        red_zone = Blob("red_zone", 87, 56, 233, 96, 22368, 1.0, from_yolo=True, score=0.88, divider_x=231.5)
        green_stuck = Blob("green", 123, 134, 33, 39, 1287, 1.0, from_yolo=True, score=0.88)
        orange_outside = Blob("orange", 236, 107, 43, 44, 1892, 1.0, from_yolo=True, score=0.88)
        green_far_right = Blob("green", 274, 108, 29, 30, 870, 1.0, from_yolo=True, score=0.88)

        def _make_scene(
            *,
            floor_rgb: tuple[int, int, int] = (205, 205, 205),
            mat_rgb: tuple[int, int, int] = (185, 42, 48),
            ramp_rgb: tuple[int, int, int] = (88, 36, 118),
        ) -> _FakeRgbImage:
            im = _FakeRgbImage(320, 224, floor_rgb)
            im.fill_rect(105, 65, 115, 53, mat_rgb)   # oblique red mat [105..220, 65..118]
            im.fill_rect(100, 118, 125, 16, ramp_rgb)  # 3D purple front ramp [100..225, 118..134]
            return im

        scene_img = _make_scene()

        # 1. Pure-floor snapshot: #2 green is a front residual -> VIS_FLAG_DROP_CONFIRMED=0, target points at #2 green.
        st_res = proc.process(
            [red_zone, green_stuck, orange_outside, green_far_right],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            carrying_casualty=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            aligned_img=scene_img,
        )
        self.assertFalse(bool(st_res.flags & VIS_FLAG_DROP_CONFIRMED))
        self.assertTrue(bool(st_res.flags & VIS_FLAG_TARGET_VALID))
        self.assertEqual(st_res.target_type, TARGET_GREEN_MATERIAL)
        self.assertEqual(st_res.target_err_x_mrad, proc.bearing_mrad(green_stuck.cx))

        # 2. Same oblique floor image when delivering orange casualty (unlocked): #3 orange is on white floor
        #    inside red_zone AABB -> caught as residual, NOT swallowed by red_zone AABB!
        st_orange_res = proc.process(
            [red_zone, orange_outside, green_far_right],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
            carrying_casualty=True,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            aligned_img=scene_img,
        )
        self.assertFalse(bool(st_orange_res.flags & VIS_FLAG_DROP_CONFIRMED))
        self.assertEqual(st_orange_res.target_type, TARGET_ORANGE_CASUALTY)
        self.assertEqual(st_orange_res.target_err_x_mrad, proc.bearing_mrad(orange_outside.cx))

        # 3. Once the green block IS pushed onto the red mat (and only far-right green outside +/-385 mrad remains)
        #    -> VIS_FLAG_DROP_CONFIRMED=1!
        green_in_mat = Blob("green", 140, 75, 28, 30, 840, 1.0, from_yolo=True, score=0.88)
        st_ok = proc.process(
            [red_zone, green_in_mat, orange_outside, green_far_right],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            carrying_casualty=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            aligned_img=scene_img,
        )
        self.assertTrue(bool(st_ok.flags & VIS_FLAG_DROP_CONFIRMED))

        # 4. Block pushed just inside inner front rim (dark purple ramp directly below y2) -> inside -> CONFIRMED=1!
        green_inner_rim = Blob("green", 140, 92, 28, 30, 840, 1.0, from_yolo=True, score=0.88)
        st_rim = proc.process(
            [red_zone, green_inner_rim],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            carrying_casualty=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            aligned_img=scene_img,
        )
        self.assertTrue(bool(st_rim.flags & VIS_FLAG_DROP_CONFIRMED))

        # 5. Foreground cyan block directly below an outside block is masked out via all_blocks so it NEVER
        #    causes the outside block to be misclassified as "inside safe zone".
        cyan_fg = Blob("cyan", 240, 128, 30, 26, 780, 1.0, from_yolo=True, score=0.85)
        orange_above_cyan = Blob("orange", 242, 95, 26, 30, 780, 1.0, from_yolo=True, score=0.88)
        cyan_img = _make_scene()
        cyan_img.fill_rect(240, 128, 30, 26, (50, 155, 225))
        self.assertFalse(
            proc._is_block_inside_safe_zone(
                orange_above_cyan, [red_zone], (), [orange_above_cyan, cyan_fg], cyan_img
            )
        )

        # 6. White-balance shifts (warm tungsten, cool LED, dim shadow, yellow-tinted canvas) stay invariant!
        lighting_cases = (
            ("warm_wb", (245, 200, 155), (225, 42, 36), (110, 36, 92)),
            ("cool_wb", (165, 200, 245), (150, 42, 60), (72, 36, 145)),
            ("dim_0.45", (92, 92, 92), (82, 20, 22), (42, 18, 56)),
            ("yellow_canvas", (215, 205, 172), (185, 42, 48), (88, 36, 118)),
        )
        for name, f_rgb, m_rgb, r_rgb in lighting_cases:
            with self.subTest(lighting=name):
                im_l = _make_scene(floor_rgb=f_rgb, mat_rgb=m_rgb, ramp_rgb=r_rgb)
                self.assertTrue(proc._is_block_inside_safe_zone(green_in_mat, [red_zone], (), [green_in_mat], im_l))
                self.assertTrue(proc._is_block_inside_safe_zone(green_inner_rim, [red_zone], (), [green_inner_rim], im_l))
                self.assertFalse(proc._is_block_inside_safe_zone(orange_outside, [red_zone], (), [orange_outside], im_l))

        # 7. zone_inside_sat_th=0.0 disables RGB sampling and falls back cleanly to pure-YOLO 2D inset.
        proc_2d = RescueVisionProcessor(
            RescueVisionConfig(frame_width=320, frame_height=224, zone_inside_sat_th=0.0)
        )
        # green_in_mat: y2=105 -> rel_bot=(152-105)/96=0.49 >= 0.35, rel_side=0.29 >= 0.08 -> True
        self.assertTrue(proc_2d._is_block_inside_safe_zone(green_in_mat, [red_zone], (), [green_in_mat], scene_img))
        # orange_outside: y2=151 -> rel_bot=1/96=0.01 < 0.35 -> False
        self.assertFalse(proc_2d._is_block_inside_safe_zone(orange_outside, [red_zone], (), [orange_outside], scene_img))

        # 8. FAR normal search (non-backout) must NOT set VIS_FLAG_DROP_CONFIRMED, and oblique white-floor
        #    #3 orange is eligible when unlocked instead of being falsely filtered out by red_zone AABB.
        st_search = proc.process(
            [red_zone, green_stuck, orange_outside],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
            carrying_casualty=False,
            aligned_img=scene_img,
        )
        self.assertFalse(bool(st_search.flags & VIS_FLAG_DROP_CONFIRMED))
        self.assertEqual(st_search.target_type, TARGET_ORANGE_CASUALTY)

        # 9. Reproduce 152520 DROP #2 (vf=513, 64 deg oblique): near corner of blue_zone stretches
        #    home.y2 to 211 px while an un-pushed orange block sits on the white floor at y2=158 px (~39 cm).
        #    Ground-homography residual check MUST catch it (VIS_FLAG_DROP_CONFIRMED == 0) instead of
        #    dropping it via the old pixel threshold home.y2 - 24 = 187 px!
        oblique_blue = Blob("blue_zone", 0, 76, 135, 135, 135 * 135, 1.0, from_yolo=True, score=0.77)
        outside_orange = Blob("orange", 100, 109, 45, 49, 45 * 49, 1.0, from_yolo=True, score=0.92)
        oblique_img = _FakeRgbImage(320, 224, (205, 205, 205))
        oblique_img.fill_rect(0, 82, 92, 105, (42, 118, 195))  # slanted blue mat on far left only
        st_obl_res = proc.process(
            [oblique_blue, outside_orange],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
            carrying_casualty=True,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            aligned_img=oblique_img,
        )
        self.assertFalse(bool(st_obl_res.flags & VIS_FLAG_DROP_CONFIRMED))
        self.assertEqual(st_obl_res.target_type, TARGET_ORANGE_CASUALTY)
        self.assertEqual(st_obl_res.target_err_x_mrad, proc.bearing_mrad(outside_orange.cx))

        # Far unrelated orange (> 85 cm away, e.g. y2=70) on the far arena floor must NOT trigger false residual.
        far_orange = Blob("orange", 150, 50, 20, 20, 400, 1.0, from_yolo=True, score=0.88)
        st_far_clear = proc.process(
            [oblique_blue, far_orange],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
            carrying_casualty=True,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
            aligned_img=oblique_img,
        )
        self.assertTrue(bool(st_far_clear.flags & VIS_FLAG_DROP_CONFIRMED))

    def test_close_target_lock_and_no_extra_black_filter(self) -> None:
        """Close-range lock prevents far cross-class hijack; black uses standard thresholds with no extra filter."""
        cfg = RescueVisionConfig(frame_width=320, frame_height=224)
        proc = RescueVisionProcessor(cfg)

        # 1. Lock a centered close green block (y2=178), then introduce a farther black core (y2=95):
        #    close-range lock keeps steering on the close green so it isn't shoved into the gate arm.
        green_close = Blob("green", 142, 118, 47, 60, 2820, 1.0, from_yolo=True, score=0.922)
        st_init = proc.process(
            [green_close],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
            mission_state=MISSION_APPROACH_TARGET,
        )
        self.assertEqual(st_init.target_type, TARGET_GREEN_MATERIAL)
        self.assertEqual(st_init.target_bottom_y, 178)

        real_far_black = Blob("black", 90, 79, 16, 16, 256, 1.0, from_yolo=True, score=0.773)
        st_locked = proc.process(
            [green_close, real_far_black],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
            mission_state=MISSION_APPROACH_TARGET,
        )
        self.assertEqual(st_locked.target_type, TARGET_GREEN_MATERIAL)
        self.assertEqual(st_locked.target_bottom_y, 178)

        # 2. Without a close locked target, black detections above standard yolo_conf_th (0.45) and
        #    yolo_min_box_pixels (36) pass directly in both FAR and NEAR with no extra black-only filter.
        proc_fresh = RescueVisionProcessor(cfg)
        low_score_black = Blob("black", 148, 56, 9, 9, 81, 1.0, from_yolo=True, score=0.504)
        far_green = Blob("green", 210, 50, 20, 22, 440, 1.0, from_yolo=True, score=0.88)
        st_far_black = proc_fresh.process(
            [far_green, low_score_black],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
            mission_state=MISSION_APPROACH_TARGET,
        )
        self.assertEqual(st_far_black.target_type, TARGET_BLACK_CORE)

        near_small_black = Blob("black", 131, 115, 15, 15, 225, 1.0, in_corral=True, in_sweep=False, from_yolo=True, score=0.504)
        st_near_black = proc_fresh.process(
            [near_small_black],
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
        )
        self.assertEqual(st_near_black.corral_black_cnt, 1)
        self.assertEqual(st_near_black.corral_unknown_cnt, 0)

    def test_inside_safe_zone_frame_cache_avoids_redundant_rgb_crops(self) -> None:
        """Per-frame zone_inside_cache eliminates 3x redundant RGB pixel scans across planner and target selector."""
        cfg = RescueVisionConfig(frame_width=320, frame_height=224, camera_hfov_deg=57.0, zone_inside_sat_th=0.25)
        proc = RescueVisionProcessor(cfg)

        base_img = _FakeRgbImage(320, 224, (205, 205, 205))
        base_img.fill_rect(45, 70, 225, 115, (185, 42, 48))
        base_img.fill_rect(40, 185, 235, 14, (88, 36, 118))

        class _CountingImg:
            def __init__(self, inner: _FakeRgbImage) -> None:
                self._inner = inner
                self.crop_calls = 0

            def crop(self, x: int, y: int, w: int, h: int):
                self.crop_calls += 1
                return self._inner.crop(x, y, w, h)

        counting_img = _CountingImg(base_img)
        red_zone = Blob("red_zone", 35, 65, 245, 140, 245 * 140, 1.0, from_yolo=True, score=0.90)
        inside_g1 = Blob("green", 80, 82, 34, 34, 34 * 34, 1.0, from_yolo=True, score=0.90)
        inside_o1 = Blob("orange", 185, 86, 34, 34, 34 * 34, 1.0, from_yolo=True, score=0.90)
        outside_g = Blob("green", 25, 170, 26, 28, 26 * 28, 1.0, from_yolo=True, score=0.88)

        st = proc.process(
            [red_zone, inside_g1, inside_o1, outside_g],
            aligned_img=counting_img,
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
            mission_state=MISSION_APPROACH_HOME,
        )
        # All 3 blocks (inside_g1, inside_o1, and floor-edge outside_g) overlap red_zone AABB:
        # 3 block crops (1 each via zone_inside_cache) + 1 floor white-balance crop = 4 total
        # (without caching this ran 3x per block = 10 crops and thousands of pure-Python pixel iterations).
        self.assertEqual(counting_img.crop_calls, 4)
        self.assertTrue(bool(st.flags & VIS_FLAG_TARGET_VALID))
        self.assertEqual(st.target_type, TARGET_GREEN_MATERIAL)
        self.assertEqual(st.target_bottom_y, outside_g.y2)

    def test_left_hook_targeting_calibrated_snapshots_and_right_edge_prefer(self) -> None:
        """Calibrated D_HOOK targeting: first-green forced hook, unlocked isolated skip, right-edge prefer, and 4-snapshot check."""
        cfg = RescueVisionConfig.load(Path(__file__).resolve().parents[1] / "maixcam" / "config.json")
        proc = RescueVisionProcessor(cfg)

        # 1. Snap 3 (snap_20261221_002708_336, FAR 1310 us): green at (69,191,57x33 -> cx=97.5, y2=224)
        #    sits directly on the real-car +6.0 cm left-hook entry line -> first green MUST set
        #    VIS_FLAG_TARGET_HOOK_NEEDED and aim err ~0 mrad!
        snap3_green = Blob("green", 69, 191, 57, 33, 1881, 1.0, from_yolo=True, score=0.88)
        st_snap3 = proc.process(
            [snap3_green],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_APPROACH_TARGET,
            pitch_target_us=1310,
        )
        self.assertTrue(bool(st_snap3.flags & VIS_FLAG_TARGET_HOOK_NEEDED))
        self.assertLessEqual(abs(st_snap3.target_err_x_mrad), 15)

        # 2. Snap 2 (snap_20261221_002633_069, low-pitch 1000 us): green at (48,39,70x76 -> cx=83.0, y2=115)
        #    right at left-hook mouth (blind in 1310 us FAR!) -> err == 0 mrad at pitch_target_us=1000!
        snap2_green = Blob("green", 48, 39, 70, 76, 5320, 1.0, from_yolo=True, score=0.91)
        st_snap2 = proc.process(
            [snap2_green],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_APPROACH_TARGET,
            pitch_target_us=1000,
        )
        self.assertTrue(bool(st_snap2.flags & VIS_FLAG_TARGET_HOOK_NEEDED))
        self.assertEqual(st_snap2.target_err_x_mrad, 0)

        # 3. Drop recovery (residual at ramp foot) skips left-hook aiming offset even before first green unlock.
        st_repush = proc.process(
            [snap3_green],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_APPROACH_TARGET,
            pitch_target_us=1310,
            drop_recovery_mode=1,
        )
        self.assertFalse(bool(st_repush.flags & VIS_FLAG_TARGET_HOOK_NEEDED))
        self.assertEqual(st_repush.target_err_x_mrad, proc.bearing_mrad(snap3_green.cx))

        # 4. After first-green unlock, genuinely isolated block skips D_HOOK (0 offset, flag=0).
        proc_unlocked = RescueVisionProcessor(cfg)
        isolated_green = Blob("green", 145, 110, 30, 30, 900, 1.0, from_yolo=True, score=0.92)
        st_iso = proc_unlocked.process(
            [isolated_green],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
            mission_state=MISSION_APPROACH_TARGET,
            pitch_target_us=1310,
        )
        self.assertFalse(bool(st_iso.flags & VIS_FLAG_TARGET_HOOK_NEEDED))
        self.assertEqual(st_iso.target_err_x_mrad, proc_unlocked.bearing_mrad(isolated_green.cx))

        # 5. After unlock, crowded 2-block cluster picks the RIGHT-EDGE block (open clearance for right arm),
        #    enables VIS_FLAG_TARGET_HOOK_NEEDED, and keeps hook latched even if left neighbor leaves FOV at low pitch!
        proc_crowd = RescueVisionProcessor(cfg)
        left_blk = Blob("green", 110, 110, 32, 32, 1024, 1.0, from_yolo=True, score=0.91)   # cx=126 (right blocked)
        right_blk = Blob("green", 146, 110, 32, 32, 1024, 1.0, from_yolo=True, score=0.91)  # cx=162 (right open!)
        st_crowd = proc_crowd.process(
            [left_blk, right_blk],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
            mission_state=MISSION_APPROACH_TARGET,
            pitch_target_us=1310,
        )
        self.assertTrue(bool(st_crowd.flags & VIS_FLAG_TARGET_HOOK_NEEDED))
        # Must select right_blk (cx=162) over left_blk (cx=126), so aiming onto left-hook line (< 130 px) gives negative err (turn right).
        self.assertLess(st_crowd.target_err_x_mrad, -70)
        # Neighbor exits frame during low-pitch tracking (pitch=1080 us) -> stays latched in hook mode!
        st_low_latch = proc_crowd.process(
            [Blob("green", 60, 42, 68, 74, 5032, 1.0, from_yolo=True, score=0.91)],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
            mission_state=MISSION_APPROACH_TARGET,
            pitch_target_us=1080,
        )
        self.assertTrue(bool(st_low_latch.flags & VIS_FLAG_TARGET_HOOK_NEEDED))

        # 6. Snap 1 (seated behind left hook) & Snap 4 (right closing-bar critical) in NEAR 1000 us view!
        snap1_det = detections_to_blobs([YoloDetection(1, 86, 85, 78, "green", 0.914)], cfg)
        st_near1 = proc.process(
            snap1_det,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
        )
        self.assertEqual(st_near1.corral_green_cnt, 1)
        self.assertTrue(bool(st_near1.flags & VIS_FLAG_CORRAL_SAFE))
        self.assertTrue(bool(st_near1.flags & VIS_FLAG_SWEEP_CLEAR))

        snap4_det = detections_to_blobs([YoloDetection(189, 73, 75, 64, "green", 0.914)], cfg)
        st_near4 = proc.process(
            snap4_det,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
        )
        self.assertEqual(st_near4.corral_green_cnt, 1)
        self.assertFalse(bool(st_near4.flags & VIS_FLAG_SWEEP_CLEAR))

        # Slightly farther-forward right-front block (y=48..108) is ALSO caught by widened near_sweep_roi=[224,96,72,128].
        fwd_right_det = detections_to_blobs([YoloDetection(210, 48, 70, 60, "green", 0.90)], cfg)
        st_near_fwd = proc.process(
            fwd_right_det,
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
        )
        self.assertFalse(bool(st_near_fwd.flags & VIS_FLAG_SWEEP_CLEAR))


if __name__ == "__main__":
    unittest.main()
