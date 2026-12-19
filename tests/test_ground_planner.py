"""Unit tests for FAR-view 9-point ground-plane homography local path planning."""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import unittest

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from maixcam.config import RescueVisionConfig
from maixcam.debug_server import apply_config_updates, serialize_frame_meta
from maixcam.protocol import (
    CAMERA_VIEW_FAR,
    CAMERA_VIEW_NEAR,
    MISSION_APPROACH_HOME,
    MISSION_PRE_MATCH,
    TEAM_BLUE,
    TEAM_RED,
    TEL_FLAG_CAMERA_SETTLED,
    TEL_FLAG_CONFIG_LOCKED,
    TEL_FLAG_GATE_CLOSED,
    TEL_FLAG_GATE_SETTLED,
    Telemetry,
    VIS_FLAG_DROP_BASELINE_READY,
    VIS_FLAG_GATE_OPEN_SETTLED_ACK,
    VIS_FLAG_HOME_PLANNED,
    VIS_FLAG_HOME_RAW_RIGHT,
    VIS_FLAG_HOME_VALID,
)
from maixcam.ui import TouchUIController
from maixcam.vision import Blob, RescueVisionProcessor, _project_h, _project_px_to_cm


def _cm_to_px(cfg: RescueVisionConfig, dx_cm: float, dy_cm: float) -> tuple[float, float]:
    pt = _project_h(cfg.ground_h_front_cm_to_px, dx_cm, dy_cm)
    assert pt is not None, f"failed to project ({dx_cm}, {dy_cm})"
    return pt


def _make_home_at_cm(cfg: RescueVisionConfig, dx_cm: float, dy_cm: float, *, label: str = "red_zone") -> Blob:
    """Create a synthetic safe-zone blob whose left (material) half aim point projects to (dx_cm, dy_cm)."""
    aim_u, aim_v = _cm_to_px(cfg, dx_cm, dy_cm)
    # For left material half, aim_x = 0.5 * (x + divider_x) = x + 0.25 * w when divider_x = cx.
    w = 96
    h = 44
    x = int(round(aim_u - 0.25 * w))
    y = int(round(aim_v - h))
    return Blob(label, x, y, w, h, w * h, from_yolo=True, score=0.95)


def _make_block_at_cm(
    cfg: RescueVisionConfig,
    label: str,
    dx_cm: float,
    dy_cm: float,
    *,
    w: int = 20,
    h: int = 20,
) -> Blob:
    u, v = _cm_to_px(cfg, dx_cm, dy_cm)
    x = int(round(u - 0.5 * w))
    y = int(round(v - h))
    return Blob(label, x, y, w, h, w * h, from_yolo=True, score=0.90)


class GroundPlannerTest(unittest.TestCase):
    def setUp(self) -> None:
        self.cfg = RescueVisionConfig.load(REPO_ROOT / "maixcam" / "config.json")
        self.cfg.validate()
        self.proc = RescueVisionProcessor(self.cfg)

    def test_protocol_flag_alias_and_config_validation(self) -> None:
        self.assertEqual(VIS_FLAG_HOME_PLANNED, 1 << 12)
        self.assertEqual(VIS_FLAG_HOME_PLANNED, VIS_FLAG_GATE_OPEN_SETTLED_ACK)
        self.assertEqual(VIS_FLAG_HOME_RAW_RIGHT, 1 << 13)
        self.assertEqual(VIS_FLAG_HOME_RAW_RIGHT, VIS_FLAG_DROP_BASELINE_READY)

        # Tunable config updates succeed and reject invalid types/ranges.
        applied = apply_config_updates(
            self.cfg,
            {
                "ground_planner_enabled": False,
                "ground_hazard_inflate_cm": 24,
                "ground_block_inflate_cm": 16.5,
                "ground_standoff_cm": 30.0,
                "ground_lookahead_cm": 38.0,
            },
        )
        self.assertFalse(applied["ground_planner_enabled"])
        self.assertIsInstance(applied["ground_hazard_inflate_cm"], float)
        self.assertAlmostEqual(self.cfg.ground_hazard_inflate_cm, 24.0)

        for bad in (
            {"ground_planner_enabled": 1},
            {"ground_hazard_inflate_cm": -1.0},
            {"ground_block_inflate_cm": float("nan")},
            {"ground_standoff_cm": 200.0},
            {"ground_lookahead_cm": 0.0},
        ):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    apply_config_updates(self.cfg, bad)

        bad_cfg = RescueVisionConfig(ground_h_front_px_to_cm=[[1.0, 0.0], [0.0, 1.0]])
        with self.assertRaises(ValueError):
            bad_cfg.validate()

    def test_camera_yaw_elimination_straight_ahead_u153(self) -> None:
        # With calibrated -2.99 deg camera yaw, straight ahead on the floor lands near u=153
        # (raw pixel bearing ~ +22 mrad), whereas homography ground planning yields ~0 mrad.
        w, h = 96, 40
        aim_u = 153.0
        home_y2 = 180
        home = Blob("red_zone", int(round(aim_u - 0.25 * w)), home_y2 - h, w, h, w * h, from_yolo=True, score=0.95)
        st = self.proc.process(
            [home],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        self.assertEqual(st.camera_view, CAMERA_VIEW_FAR)
        self.assertTrue(st.flags & VIS_FLAG_HOME_VALID)
        self.assertTrue(st.flags & VIS_FLAG_HOME_PLANNED)
        plan = self.proc.last_ground_plan
        self.assertIsNotNone(plan)
        assert plan is not None
        self.assertEqual(plan["mode"], "direct")
        self.assertGreater(plan["raw_home_err_mrad"], 15)
        self.assertLessEqual(abs(st.home_err_x_mrad), 6)
        self.assertEqual(st.home_err_x_mrad, plan["planned_home_err_mrad"])

    def test_cyan_dead_ahead_triggers_hard_clear_detour(self) -> None:
        home = _make_home_at_cm(self.cfg, 100.0, 0.0)
        cyan = _make_block_at_cm(self.cfg, "cyan", 52.0, 0.0)
        st = self.proc.process(
            [home, cyan],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        self.assertTrue(st.flags & VIS_FLAG_HOME_PLANNED)
        plan = self.proc.last_ground_plan
        self.assertIsNotNone(plan)
        assert plan is not None
        self.assertIn(plan["mode"], ("detour_left", "detour_right"))
        self.assertTrue(plan["hard_clear"])
        self.assertGreater(abs(st.home_err_x_mrad), 180)
        self.assertEqual(len(plan["obstacles"]), 1)
        self.assertEqual(plan["obstacles"][0]["kind"], "cyan")
        self.assertTrue(plan["obstacles"][0]["hard"])
        self.assertGreaterEqual(len(plan["obstacles"][0]["edge_px"]), 8)
        self.assertGreaterEqual(len(plan["path_px"]), 2)

        # Even when cyan sits right on top of the nominal stand-off point (hx=80, standoff=32 -> sx=48),
        # planner still finds a cyan-clear detour without touching cyan.
        proc2 = RescueVisionProcessor(self.cfg)
        home_near_so = _make_home_at_cm(self.cfg, 80.0, 0.0)
        cyan_on_so = _make_block_at_cm(self.cfg, "cyan", 49.0, 0.0)
        st2 = proc2.process(
            [home_near_so, cyan_on_so],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        self.assertTrue(st2.flags & VIS_FLAG_HOME_PLANNED)
        assert proc2.last_ground_plan is not None
        self.assertTrue(proc2.last_ground_plan["hard_clear"])
        self.assertIn(proc2.last_ground_plan["mode"], ("detour_left", "detour_right"))

    def test_soft_non_cyan_detour_and_boxed_in_never_hits_cyan(self) -> None:
        home = _make_home_at_cm(self.cfg, 100.0, 0.0)
        green = _make_block_at_cm(self.cfg, "green", 52.0, 0.0)
        st_soft = self.proc.process(
            [home, green],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        self.assertTrue(st_soft.flags & VIS_FLAG_HOME_PLANNED)
        plan_soft = self.proc.last_ground_plan
        assert plan_soft is not None
        self.assertIn(plan_soft["mode"], ("detour_left", "detour_right"))
        self.assertTrue(plan_soft["hard_clear"])
        self.assertTrue(plan_soft["soft_clear"])

        # Box in all side detours with a wall of cyan hazards while leaving a narrow center slot
        # containing a soft green block: planner MUST take the soft pass and NEVER touch cyan.
        proc_box = RescueVisionProcessor(self.cfg)
        cyan_wall = [
            _make_block_at_cm(self.cfg, "cyan", 52.0, y_cm)
            for y_cm in (-96.0, -72.0, -48.0, -24.0, 24.0, 48.0, 72.0, 96.0)
        ]
        st_box = proc_box.process(
            [home, green, *cyan_wall],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        self.assertTrue(st_box.flags & VIS_FLAG_HOME_PLANNED)
        plan_box = proc_box.last_ground_plan
        assert plan_box is not None
        self.assertTrue(plan_box["hard_clear"])
        self.assertFalse(plan_box["soft_clear"])
        self.assertLess(abs(st_box.home_err_x_mrad), 120)

        # Opponent is treated as a hard obstacle with larger inflation radius.
        proc_opp = RescueVisionProcessor(self.cfg)
        opp = _make_block_at_cm(self.cfg, "opponent", 60.0, 0.0, w=36, h=36)
        proc_opp.process(
            [home, opp],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        assert proc_opp.last_ground_plan is not None
        self.assertTrue(proc_opp.last_ground_plan["hard_clear"])
        self.assertEqual(proc_opp.last_ground_plan["obstacles"][0]["kind"], "opponent")
        self.assertAlmostEqual(proc_opp.last_ground_plan["obstacles"][0]["r_cm"], self.cfg.ground_opponent_inflate_cm)

    def test_directional_hysteresis_prevents_chatter_and_resets_when_clear(self) -> None:
        home = _make_home_at_cm(self.cfg, 100.0, 0.0)

        # Frame 1: cyan slightly left (+1.5 cm) -> right detour is slightly shorter -> latches "right".
        self.proc.process(
            [home, _make_block_at_cm(self.cfg, "cyan", 52.0, 1.5)],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        assert self.proc.last_ground_plan is not None
        self.assertEqual(self.proc.last_ground_plan["mode"], "detour_right")

        # Frame 2: cyan jitters across centerline to -1.5 cm -> 20 cm hysteresis holds "detour_right".
        self.proc.process(
            [home, _make_block_at_cm(self.cfg, "cyan", 52.0, -1.5)],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        assert self.proc.last_ground_plan is not None
        self.assertEqual(self.proc.last_ground_plan["mode"], "detour_right")

        # Frame 2b: single-frame direct flicker MUST NOT wipe out remembered detour side.
        self.proc.process(
            [home],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        assert self.proc.last_ground_plan is not None
        self.assertEqual(self.proc.last_ground_plan["mode"], "direct")
        self.assertEqual(self.proc._prev_detour_side, "right")

        # Frame 2c: cyan reappears slightly across centerline -> still remembers "right" (no flip!).
        self.proc.process(
            [home, _make_block_at_cm(self.cfg, "cyan", 52.0, -1.5)],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        assert self.proc.last_ground_plan is not None
        self.assertEqual(self.proc.last_ground_plan["mode"], "detour_right")

        # Frame 3: cyan moves strongly right (-16 cm) -> cleanly switches to "detour_left".
        self.proc.process(
            [home, _make_block_at_cm(self.cfg, "cyan", 52.0, -16.0)],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        assert self.proc.last_ground_plan is not None
        self.assertEqual(self.proc.last_ground_plan["mode"], "detour_left")

        # Frame 4: obstacle cleared for 3 consecutive frames -> immediately "direct" and clears side on frame 3.
        for _ in range(3):
            self.proc.process(
                [home],
                camera_near_cmd=False,
                camera_settled=True,
                team=TEAM_RED,
                first_green_unlocked=True,
            )
            assert self.proc.last_ground_plan is not None
            self.assertEqual(self.proc.last_ground_plan["mode"], "direct")
        self.assertIsNone(self.proc._prev_detour_side)

    def test_launch_heading_latch_standoff_normal_and_antiflip_guard(self) -> None:
        home = _make_home_at_cm(self.cfg, 90.0, 0.0)

        # Pre-match (unlocked) establishes False state, then launch in Z1 (RED):
        # Z1 faces South (-90 deg = -9000 cdeg), RED home entry is North (+90 deg = +9000 cdeg).
        self.proc.process(
            [home],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            mission_state=MISSION_PRE_MATCH,
            start_zone=1,
            yaw_cdeg=-9000,
            config_locked=False,
        )
        # Transition False -> True latches launch_yaw = -90 deg -> home_entry_yaw = +90 deg.
        self.proc.process(
            [],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
            mission_state=MISSION_APPROACH_HOME,
            start_zone=1,
            yaw_cdeg=-9000,
            config_locked=True,
        )

        # Oblique approach from East of RED zone: robot faces NW (+135 deg = +13500 cdeg) straight at zone.
        # In robot frame, North ramp normal is -45 deg -> stand-off shifts LEFT (+Y), steering LEFT (> 0 mrad).
        st_obl = self.proc.process(
            [home],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
            mission_state=MISSION_APPROACH_HOME,
            start_zone=1,
            yaw_cdeg=13500,
            config_locked=True,
        )
        assert self.proc.last_ground_plan is not None
        self.assertAlmostEqual(self.proc.last_ground_plan["entry_normal_deg"], -45.0, delta=1.5)
        sx, sy = self.proc.last_ground_plan["standoff_cm"]
        self.assertGreater(sy, 18.0)
        self.assertLess(sx, 75.0)
        self.assertGreater(st_obl.home_err_x_mrad, 150)

        # 180-deg flipped orientation (yaw = -90 deg -> cand_theta = 180 deg > 1.80 rad):
        # anti-flip guard falls back cleanly to radial normal (~0 deg).
        st_flip = self.proc.process(
            [home],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
            mission_state=MISSION_APPROACH_HOME,
            start_zone=1,
            yaw_cdeg=-9000,
            config_locked=True,
        )
        assert self.proc.last_ground_plan is not None
        self.assertLess(abs(self.proc.last_ground_plan["entry_normal_deg"]), 5.0)
        self.assertLess(abs(st_flip.home_err_x_mrad), 20)

        # Close to ramp (hx <= standoff + 6 -> ~30 cm): stand-off smoothly blends onto home for final centering.
        home_close = _make_home_at_cm(self.cfg, 30.0, 0.0)
        self.proc.process(
            [home_close],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
            mission_state=MISSION_APPROACH_HOME,
            start_zone=1,
            yaw_cdeg=13500,
            config_locked=True,
        )
        assert self.proc.last_ground_plan is not None
        cx, cy = self.proc.last_ground_plan["standoff_cm"]
        hx, hy = self.proc.last_ground_plan["home_cm"]
        self.assertLess(math.hypot(cx - hx, cy - hy), 8.0)

        # Reset via MISSION_PRE_MATCH clears latched launch yaw (Z3 + BLUE re-latches +180 deg offset).
        self.proc.process(
            [home],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_PRE_MATCH,
            start_zone=3,
            yaw_cdeg=9000,
            config_locked=True,
        )
        self.assertIsNone(self.proc._launch_yaw_rad)

    def test_snapshot_replay_and_meta_serialization(self) -> None:
        snap_meta_path = REPO_ROOT / "build" / "maixcam_snaps" / "snap_20261218_164220_579" / "meta.json"
        if snap_meta_path.exists():
            raw_meta = json.loads(snap_meta_path.read_text(encoding="utf-8"))
            blobs = [
                Blob(
                    label=str(b["label"]),
                    x=int(b["x"]),
                    y=int(b["y"]),
                    w=int(b["w"]),
                    h=int(b["h"]),
                    pixels=int(b.get("pixels", max(1, int(b["w"]) * int(b["h"])))),
                    from_yolo=bool(b.get("from_yolo", True)),
                    score=b.get("score"),
                    divider_x=b.get("divider_x"),
                )
                for b in raw_meta.get("blobs", [])
            ]
            tel_d = raw_meta.get("telemetry", {})
            team = int(tel_d.get("team") or TEAM_RED)
            start_zone = int(tel_d.get("start_zone") or 0)
            yaw_cdeg = int(tel_d.get("yaw_cdeg") or 0)
        else:
            # Synthetic FAR scene matching real 320x224 calibration geometry:
            # RED zone ahead, delivered green inside zone (excluded), cyan hazard blocking approach.
            home = _make_home_at_cm(self.cfg, 95.0, 2.0, label="red_zone")
            delivered_in_zone = Blob("green", home.x + 24, home.y + 8, 16, 16, 256, from_yolo=True, score=0.88)
            floor_cyan = _make_block_at_cm(self.cfg, "cyan", 50.0, 1.0)
            blobs = [home, delivered_in_zone, floor_cyan]
            team = TEAM_RED
            start_zone = 0
            yaw_cdeg = 0

        st = self.proc.process(
            blobs,
            camera_near_cmd=False,
            camera_settled=True,
            team=team,
            first_green_unlocked=True,
            start_zone=start_zone,
            yaw_cdeg=yaw_cdeg,
            config_locked=False,
        )
        if st.flags & VIS_FLAG_HOME_VALID:
            self.assertTrue(st.flags & VIS_FLAG_HOME_PLANNED)
            self.assertIsNotNone(self.proc.last_ground_plan)
            if not snap_meta_path.exists():
                assert self.proc.last_ground_plan is not None
                # Delivered green inside red_zone must NOT appear as an obstacle; floor cyan must.
                kinds = [o["kind"] for o in self.proc.last_ground_plan["obstacles"]]
                self.assertEqual(kinds, ["cyan"])
                self.assertTrue(self.proc.last_ground_plan["hard_clear"])

        ui = TouchUIController(480, 640)
        tel = Telemetry(
            team=team,
            start_zone=start_zone,
            yaw_cdeg=yaw_cdeg,
            status_flags=TEL_FLAG_CAMERA_SETTLED | TEL_FLAG_GATE_CLOSED | TEL_FLAG_GATE_SETTLED,
        )
        meta = serialize_frame_meta(
            uptime_ms=1000,
            fps=20.0,
            backend_tag="YOLO",
            link_tag="USB",
            serial_device="/dev/ttyACM0",
            cfg=self.cfg,
            telemetry=tel,
            vision_state=st,
            blobs=blobs,
            ui=ui,
            light_mode="auto",
            light_on=False,
            light_available=True,
            processor=self.proc,
        )
        # Ensure complete JSON serializability and HOME_PLANNED flag naming.
        encoded = json.dumps(meta, ensure_ascii=False)
        self.assertIn("ground_plan", encoded)
        if st.flags & VIS_FLAG_HOME_PLANNED:
            self.assertIn("HOME_PLANNED", meta["vision_state"]["flag_names"])
            self.assertIsInstance(meta["ground_plan"], dict)

    def test_disabled_planner_and_near_view_clear_plan(self) -> None:
        disabled_cfg = RescueVisionConfig.load(REPO_ROOT / "maixcam" / "config.json")
        disabled_cfg.ground_planner_enabled = False
        proc = RescueVisionProcessor(disabled_cfg)
        home = _make_home_at_cm(disabled_cfg, 80.0, 0.0)
        cyan = _make_block_at_cm(disabled_cfg, "cyan", 48.0, 0.0)
        st = proc.process(
            [home, cyan],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        self.assertTrue(st.flags & VIS_FLAG_HOME_VALID)
        self.assertFalse(st.flags & VIS_FLAG_HOME_PLANNED)
        self.assertIsNone(proc.last_ground_plan)

        # Enabled processor produces a plan in FAR, then clears it cleanly in NEAR view or when home vanishes.
        st_far = self.proc.process(
            [home, cyan],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        self.assertTrue(st_far.flags & VIS_FLAG_HOME_PLANNED)
        self.assertIsNotNone(self.proc.last_ground_plan)

        st_near = self.proc.process(
            [home, cyan],
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        self.assertEqual(st_near.camera_view, CAMERA_VIEW_NEAR)
        self.assertFalse(st_near.flags & VIS_FLAG_HOME_PLANNED)
        self.assertIsNone(self.proc.last_ground_plan)

        # Out-of-range horizon home fails gracefully to raw pixel bearing.
        far_horizon_home = Blob("red_zone", 100, 0, 80, 12, 960, from_yolo=True, score=0.9)
        self.assertIsNone(_project_px_to_cm(self.cfg.ground_h_front_px_to_cm, 120.0, 12.0))
        st_oob = self.proc.process(
            [far_horizon_home],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=True,
        )
        self.assertTrue(st_oob.flags & VIS_FLAG_HOME_VALID)
        self.assertFalse(st_oob.flags & VIS_FLAG_HOME_PLANNED)
        self.assertIsNone(self.proc.last_ground_plan)

    def test_closed_loop_kinematic_detour_and_ego_memory(self) -> None:
        """Full 20 Hz closed-loop simulation using STM32 APPROACH_HOME velocity/deadband law."""
        cfg = self.cfg
        l_front = cfg.ground_l_front_cm
        h_c2p = cfg.ground_h_front_cm_to_px

        def world_to_front(wx: float, wy: float, rx: float, ry: float, ryaw: float) -> tuple[float, float]:
            dx, dy = wx - rx, wy - ry
            c, s = math.cos(ryaw), math.sin(ryaw)
            return c * dx + s * dy - l_front, -s * dx + c * dy

        scenarios = [
            ("oblique_clear", 0.0, -50.0, math.radians(35.0), (120.0, 0.0), []),
            ("cyan_dead_ahead", 0.0, 0.0, 0.0, (120.0, 0.0), [("cyan", 70.0, 0.0)]),
            ("green_soft_ahead", 0.0, 0.0, 0.0, (120.0, 0.0), [("green", 70.0, 0.0)]),
            ("arena_run2_black_ahead", 0.0, 0.0, 0.0, (105.0, 0.0), [("black", 64.0, -2.0)]),
            ("cyan_oblique", 0.0, -40.0, math.radians(22.0), (120.0, 0.0), [("cyan", 65.0, -15.0)]),
            ("two_block_slalom", 0.0, 0.0, 0.0, (130.0, 0.0), [("cyan", 65.0, 8.0), ("green", 90.0, -18.0)]),
        ]

        for name, rx, ry, ryaw, home_w, obs_list in scenarios:
            with self.subTest(scenario=name):
                proc = RescueVisionProcessor(cfg)
                # Latch launch yaw = 0 rad (Z3 faces North, RED enters North).
                proc.process(
                    [],
                    camera_near_cmd=False,
                    camera_settled=True,
                    team=TEAM_RED,
                    first_green_unlocked=True,
                    start_zone=3,
                    yaw_cdeg=0,
                    config_locked=True,
                    vx_mm_s=0,
                    now_ms=0,
                )
                dt = 0.05
                vx_mm_s = 0
                min_cyan_front = 999.0
                reached = False
                lost_frames = 0
                for step in range(1, 320):
                    hx, hy = world_to_front(home_w[0], home_w[1], rx, ry, ryaw)
                    hp = _project_h(h_c2p, hx, hy) if hx > 25.0 else None
                    blobs: list[Blob] = []
                    home_in_fov = bool(hp and 10.0 <= hp[0] <= 310.0 and 10.0 <= hp[1] <= 223.0)
                    if home_in_fov and hp is not None:
                        w, h = 96, 44
                        blobs.append(
                            Blob("red_zone", int(round(hp[0] - 0.25 * w)), int(round(hp[1] - h)), w, h, w * h, from_yolo=True, score=0.95)
                        )
                    for kind, oxw, oyw in obs_list:
                        if kind == "cyan":
                            d_front = math.hypot(oxw - (rx + l_front * math.cos(ryaw)), oyw - (ry + l_front * math.sin(ryaw)))
                            min_cyan_front = min(min_cyan_front, d_front)
                        ox, oy = world_to_front(oxw, oyw, rx, ry, ryaw)
                        op = _project_h(h_c2p, ox, oy) if ox > 25.0 else None
                        if op and 0.0 <= op[0] <= 320.0 and 0.0 <= op[1] <= 223.0:
                            blobs.append(
                                Blob(kind, int(round(op[0] - 10.0)), int(round(op[1] - 20.0)), 20, 20, 400, from_yolo=True, score=0.90)
                            )
                    st = proc.process(
                        blobs,
                        camera_near_cmd=False,
                        camera_settled=True,
                        team=TEAM_RED,
                        first_green_unlocked=True,
                        mission_state=MISSION_APPROACH_HOME,
                        start_zone=3,
                        yaw_cdeg=int(round(math.degrees(ryaw) * 100.0)),
                        config_locked=True,
                        vx_mm_s=vx_mm_s,
                        now_ms=step * 50,
                    )
                    if not home_in_fov:
                        lost_frames += 1
                        vx_mm_s = 0
                        continue
                    self.assertTrue(st.flags & VIS_FLAG_HOME_PLANNED)
                    err = st.home_err_x_mrad / 1000.0
                    if st.home_bottom_y >= 198 and abs(err) <= 0.18:
                        reached = True
                        break
                    fwd_cone = 0.32 if (st.flags & VIS_FLAG_HOME_PLANNED) else 0.18
                    v_cm_s = (0.15 - (0.15 - 0.052) * (abs(err) / fwd_cone)) * 100.0 if abs(err) <= fwd_cone else 0.0
                    omega = (
                        max(0.08 if v_cm_s > 0.0 else 0.20, min(0.95, 1.60 * abs(err))) * (1.0 if err >= 0.0 else -1.0)
                        if abs(err) > 0.07
                        else 0.0
                    )
                    rx += v_cm_s * math.cos(ryaw) * dt
                    ry += v_cm_s * math.sin(ryaw) * dt
                    ryaw += omega * dt
                    vx_mm_s = int(round(v_cm_s * 10.0))

                self.assertTrue(reached, msg=f"scenario {name} failed to reach drop zone")
                self.assertEqual(lost_frames, 0, msg=f"scenario {name} lost home from FOV ({lost_frames} frames)")
                if any(k == "cyan" for k, _, _ in obs_list):
                    # Robot half-width (11.5 cm) + block half-width (2.5 cm) = 14.0 cm collision boundary.
                    self.assertGreater(min_cyan_front, 14.5, msg=f"scenario {name} clipped cyan ({min_cyan_front:.1f} cm)")

    def test_fov_guard_never_inverts_detour_sign_and_sets_raw_right_flag(self) -> None:
        """Reproduce arena Run 2 01:45.3 / 01:52.4: detour_left near right FOV cliff stays inside gentle rolling bound."""
        # Place home far right in image (raw_home_err < -400 mrad) and black block on right-center forcing detour_left.
        home_right = _make_home_at_cm(self.cfg, 95.0, -58.0, label="blue_zone")
        black_blk = _make_block_at_cm(self.cfg, "black", 45.0, -14.0)
        st = self.proc.process(
            [home_right, black_blk],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
        )
        self.assertTrue(st.flags & VIS_FLAG_HOME_PLANNED)
        self.assertTrue(st.flags & VIS_FLAG_HOME_RAW_RIGHT)
        plan = self.proc.last_ground_plan
        assert plan is not None
        self.assertLess(plan["raw_home_err_mrad"], -367)
        if plan["mode"] == "detour_left":
            # Bounded >= -120 mrad (well inside STM32 320 mrad rolling forward cone) so it never slams brakes/jerks back!
            self.assertGreaterEqual(st.home_err_x_mrad, -120)

        # Home on LEFT side of image clears VIS_FLAG_HOME_RAW_RIGHT.
        proc_l = RescueVisionProcessor(self.cfg)
        home_left = _make_home_at_cm(self.cfg, 95.0, +35.0, label="blue_zone")
        st_l = proc_l.process(
            [home_left],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
        )
        self.assertTrue(st_l.flags & VIS_FLAG_HOME_PLANNED)
        self.assertFalse(st_l.flags & VIS_FLAG_HOME_RAW_RIGHT)


if __name__ == "__main__":
    unittest.main()
