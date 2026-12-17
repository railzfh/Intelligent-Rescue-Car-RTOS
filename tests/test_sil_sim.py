"""Tests for the read-only 2D/2.5D SIL simulator (real C++ firmware + real RescueVisionProcessor)."""
from __future__ import annotations

import importlib.util
import math
import random
import shutil
import unittest

from maixcam.protocol import TEAM_BLUE, TEAM_RED

from tools.sim.arena import Arena2D, Block, MatchReferee, RobotPose
from tools.sim.config import ScenarioConfig
from tools.sim.firmware_bridge import MISSION_STATE_NAMES, SilFirmwareSession
from tools.sim.simulator import SilSimulator

HAS_GPP = shutil.which("g++") is not None
HAS_CV2_NUMPY = (
    importlib.util.find_spec("cv2") is not None and importlib.util.find_spec("numpy") is not None
)


class RefereeRuleAuditTest(unittest.TestCase):
    def test_referee_catches_redline_violations(self) -> None:
        ref = MatchReferee(TEAM_RED)
        robot = RobotPose(x=1500.0, y=1500.0, theta=0.0)

        # First entry is orange instead of single green -> FIRST_GREEN_VIOLATION + WRONG_HALF
        blocks = [Block(0, "orange", 1350.0, 2820.0)]
        ref.update(1000, robot, blocks, opponent_collided=False)
        snap = ref.snapshot(blocks)
        codes = {v.code for v in snap.violations}
        self.assertFalse(snap.first_green_legal)
        self.assertEqual(snap.true_score, 0)
        self.assertIn("FIRST_GREEN_VIOLATION", codes)
        self.assertIn("WRONG_HALF", codes)

        # Cyan entering own safe zone + robot entering opponent safe zone -> hard violations
        blocks.append(Block(1, "cyan", 1650.0, 2820.0))
        opp_robot = RobotPose(x=1500.0, y=180.0, theta=0.0)
        ref.update(2000, opp_robot, blocks, opponent_collided=True)
        snap2 = ref.snapshot(blocks)
        codes2 = {v.code for v in snap2.violations}
        self.assertIn("CYAN_IN_SAFE_ZONE", codes2)
        self.assertIn("ROBOT_IN_OPP_ZONE", codes2)
        self.assertIn("OPPONENT_COLLISION", codes2)
        self.assertEqual(snap2.cyan_in_zone, 1)

    def test_referee_scores_legal_first_green_and_high_value(self) -> None:
        ref = MatchReferee(TEAM_BLUE)
        robot = RobotPose(x=1500.0, y=1500.0, theta=0.0)

        # Blue material half is East (x in [1510, 1800], y in [30, 330]).
        blocks = [Block(0, "green", 1650.0, 180.0)]
        ref.update(5000, robot, blocks, opponent_collided=False)
        snap = ref.snapshot(blocks)
        self.assertTrue(snap.first_green_legal)
        self.assertEqual(snap.true_score, 5)
        self.assertEqual(snap.violations, [])

        # Add black core in material half (+10) and orange casualty in casualty half West (+15).
        blocks.extend(
            [
                Block(1, "black", 1700.0, 180.0),
                Block(2, "orange", 1350.0, 180.0),
            ]
        )
        ref.update(10000, robot, blocks, opponent_collided=False)
        snap2 = ref.snapshot(blocks)
        self.assertEqual(snap2.true_score, 30)
        self.assertEqual(snap2.scored_green, 1)
        self.assertEqual(snap2.scored_black, 1)
        self.assertEqual(snap2.scored_orange, 1)
        self.assertEqual(snap2.violations, [])

    def test_referee_does_not_blame_ego_for_opponent_blocks_in_opp_zone(self) -> None:
        ref = MatchReferee(TEAM_RED)
        robot = RobotPose(x=1500.0, y=1500.0, theta=0.0)
        # Blocks pushed by opponent into opponent's own (Blue) safe zone or accidentally into ego's
        # (Red) safe zone must NOT fault ego robot or grant ego free points.
        opp_cyan = Block(0, "cyan", 1500.0, 180.0, last_touched_by="opponent")
        opp_green = Block(1, "green", 1650.0, 180.0, last_touched_by="opponent")
        opp_in_own = Block(3, "orange", 1350.0, 2820.0, last_touched_by="opponent")
        ref.update(3000, robot, [opp_cyan, opp_green, opp_in_own], opponent_collided=False)
        snap = ref.snapshot([opp_cyan, opp_green, opp_in_own])
        self.assertEqual(snap.violations, [])
        self.assertEqual(snap.cyan_in_zone, 0)
        self.assertEqual(snap.blocks_in_opp_zone, 0)
        self.assertEqual(snap.wrong_half_blocks, 0)
        self.assertFalse(snap.first_green_legal)

        # However, if our ego robot pushes a cyan block into opponent's safe zone, referee MUST catch it!
        ego_cyan = Block(2, "cyan", 1400.0, 180.0, last_touched_by="ego")
        ref.update(4000, robot, [opp_cyan, opp_green, opp_in_own, ego_cyan], opponent_collided=False)
        snap2 = ref.snapshot([opp_cyan, opp_green, opp_in_own, ego_cyan])
        codes = {v.code for v in snap2.violations}
        self.assertIn("CYAN_IN_SAFE_ZONE", codes)
        self.assertEqual(snap2.cyan_in_zone, 1)


class AsymmetricCorralPhysicsTest(unittest.TestCase):
    def _make_clean_arena(self) -> Arena2D:
        sc = ScenarioConfig(team=TEAM_RED, start_zone=1, layout="phase1_greens", profile_name="clean", seed=1)
        arena = Arena2D(sc, random.Random(1))
        arena.robot = RobotPose(x=1500.0, y=1500.0, theta=0.0)
        return arena

    def test_open_gate_leaves_right_open_and_left_fixed(self) -> None:
        arena = self._make_clean_arena()
        g = arena.geom
        # Block sits just outside the movable right bar's centerline (ly = right_wall_y_inner - 5).
        y_r_test = g.right_wall_y_inner - 5.0
        # Block sits just outside the fixed left bar's centerline (ly = left_wall_y_inner + 5).
        y_l_test = g.left_wall_y_inner + 5.0
        blk_right = Block(0, "green", 1500.0 + 160.0, 1500.0 + y_r_test)
        blk_left = Block(1, "black", 1500.0 + 160.0, 1500.0 + y_l_test)
        arena.blocks = [blk_right, blk_left]

        # Step with gate OPEN (2100 us): right block is untouched, left block is pushed out by fixed left bar.
        arena.step_physics(20, 20, 0.0, 0.0, 0.0, 0.0, 0.0, gate_us=2100)
        self.assertAlmostEqual(blk_right.y, 1500.0 + y_r_test, delta=0.5)
        self.assertGreater(blk_left.y, 1500.0 + g.left_wall_y_inner + 20.0)

        # Now close gate (1513 us): movable right L-bar drops down and pushes blk_right outward.
        arena.step_physics(40, 20, 0.0, 0.0, 0.0, 0.0, 0.0, gate_us=1513)
        self.assertLess(blk_right.y, 1500.0 + g.right_wall_y_inner - 20.0)

    def test_left_hook_reverse_right_holds_while_straight_and_left_release(self) -> None:
        def run_maneuver(vx_mps: float, omega_rad_s: float, with_cyan: bool = False):
            arena = self._make_clean_arena()
            g = arena.geom
            # Seat 50x50 mm block flush in front-left corner behind the 20 mm hook:
            # left wall inner y_l -> block center y_l - 26; hook inner x=200 -> block center x=174.
            y_seat = g.left_wall_y_inner - 26.0
            blk = Block(0, "green", 1500.0 + 174.0, 1500.0 + y_seat)
            arena.blocks = [blk]
            if with_cyan:
                arena.blocks.append(Block(1, "cyan", 1500.0 + 174.0, 1500.0 + y_seat - 52.0))
            dt_ms = 20
            for step in range(50):  # 1.0 s
                arena.step_physics(
                    (step + 1) * dt_ms,
                    dt_ms,
                    vx_mps * (dt_ms * 0.001),
                    0.0,
                    omega_rad_s * (dt_ms * 0.001),
                    vx_mps,
                    omega_rad_s,
                    gate_us=2100,
                )
            dx = blk.x - arena.robot.x
            dy = blk.y - arena.robot.y
            c, s = math.cos(arena.robot.theta), math.sin(arena.robot.theta)
            lx = dx * c + dy * s
            ly = -dx * s + dy * c
            disp = math.hypot(blk.x - 1674.0, blk.y - (1500.0 + y_seat))
            return lx, ly, disp, arena.corral_ground_truth_counts(), g

        # 1) Simultaneous reverse + RIGHT turn locks green into the 20 mm hook & clears adjacent cyan.
        lx_r, ly_r, disp_r, gt_r, g = run_maneuver(vx_mps=-0.11, omega_rad_s=-0.45, with_cyan=True)
        self.assertGreater(disp_r, 80.0)
        self.assertGreaterEqual(lx_r, 150.0)
        self.assertLessEqual(lx_r, 195.0)
        self.assertGreaterEqual(ly_r, g.left_wall_y_inner - 40.0)
        self.assertEqual(gt_r["green"], 1)
        self.assertEqual(gt_r["cyan"], 0)

        # 2) Pure straight reverse twists off the off-center 20 mm hook.
        _, _, _, gt_s, _ = run_maneuver(vx_mps=-0.11, omega_rad_s=0.0)
        self.assertEqual(gt_s["green"], 0)

        # 3) Reverse + LEFT turn cleanly sheds blocks out of the hook/bay.
        lx_l, _, disp_l, gt_l, _ = run_maneuver(vx_mps=-0.11, omega_rad_s=+0.45, with_cyan=True)
        self.assertLess(disp_l, 30.0)
        self.assertGreater(lx_l, 225.0)
        self.assertEqual(gt_l["green"], 0)
        self.assertEqual(gt_l["cyan"], 0)

    def test_closed_frame_corner_sweep_separates_cluster_edge(self) -> None:
        sc = ScenarioConfig(team=TEAM_RED, start_zone=1, layout="official_cluster", profile_name="clean", seed=1)
        arena = Arena2D(sc, random.Random(1))
        # Position closed frame strictly outside the north-west corner of the 20-block cluster.
        arena.robot = RobotPose(x=1235.0, y=1675.0, theta=0.25)
        self.assertEqual(sum(arena.corral_ground_truth_counts().values()), 0)
        init_pos = [(b.x, b.y) for b in arena.blocks]
        dt_ms = 20
        for step in range(55):  # 1.1 s closed-frame CW sweep (~60 deg)
            arena.step_physics((step + 1) * dt_ms, dt_ms, 0.0, 0.0, -0.95 * 0.02, 0.0, -0.95, gate_us=1513)

        disps = [math.hypot(b.x - x0, b.y - y0) for b, (x0, y0) in zip(arena.blocks, init_pos)]
        self.assertGreater(max(disps), 80.0)
        # Closed frame keeps zero blocks inside the corral during the sweep.
        self.assertEqual(sum(arena.corral_ground_truth_counts().values()), 0)

    def test_wedge_opponent_splits_20_block_cluster_laterally(self) -> None:
        sc = ScenarioConfig(
            team=TEAM_RED,
            start_zone=1,
            layout="official_cluster",
            profile_name="opp_wedge_blind",
            seed=7,
        )
        arena = Arena2D(sc, random.Random(7))
        init_pos = [(b.x, b.y) for b in arena.blocks]
        # Let fast 0.38 m/s sharp-nose wedge do its single opening blitz through center (~7 s).
        for step in range(360):
            arena.step_physics((step + 1) * 20, 20, 0.0, 0.0, 0.0, 0.0, 0.0, gate_us=2100)
        disps = [math.hypot(b.x - x0, b.y - y0) for b, (x0, y0) in zip(arena.blocks, init_pos)]
        scattered_cnt = sum(1 for d in disps if d >= 80.0)
        self.assertGreaterEqual(scattered_cnt, 6)
        self.assertGreater(max(disps), 150.0)
        # After its single opening blitz, realistic 1v1 wedge switches to scoring blocks!
        self.assertTrue(arena.opponent.blitz_done)
        for step in range(360, 420):
            arena.step_physics((step + 1) * 20, 20, 0.0, 0.0, 0.0, 0.0, 0.0, gate_us=2100)
        self.assertGreaterEqual(arena.opponent.target_block_id, 0)

    def test_stuck_mid_opponent_stalls_in_midfield_as_yolo_blind_obstacle(self) -> None:
        sc = ScenarioConfig(
            team=TEAM_RED,
            start_zone=1,
            layout="official_cluster",
            profile_name="opp_stuck_mid_blind",
            seed=800,
        )
        arena = Arena2D(sc, random.Random(800))
        # Step 12 s so poorly-coded opponent enters midfield and enters malfunctioning stall/twitch phase.
        for step in range(600):
            arena.step_physics((step + 1) * 20, 20, 0.0, 0.0, 0.0, 0.0, 0.0, gate_us=2100)
        self.assertEqual(arena.opponent.ai_phase, 1)
        ax, ay = arena.opponent.anchor_xy
        # Over another 15 s, opponent stays trapped in midfield around its stall anchor (< 180 mm).
        for step in range(600, 1350):
            arena.step_physics((step + 1) * 20, 20, 0.0, 0.0, 0.0, 0.0, 0.0, gate_us=2100)
            self.assertLessEqual(math.hypot(arena.opponent.x - ax, arena.opponent.y - ay), 180.0)

    def test_yolo_blind_opponent_occludes_without_emitting_opponent_blob(self) -> None:
        from tools.sim.camera_25d import Camera25D

        sc = ScenarioConfig(
            team=TEAM_RED,
            start_zone=1,
            layout="phase1_greens",
            profile_name="opp_wedge_blind",
            seed=9,
        )
        arena = Arena2D(sc, random.Random(9))
        arena.robot = RobotPose(x=1000.0, y=1500.0, theta=0.0)
        # Place opponent directly between robot and green block at x=1650!
        arena.opponent.x = 1350.0
        arena.opponent.y = 1500.0
        arena.opponent.theta = math.pi
        arena.blocks = [Block(0, "green", 1680.0, 1500.0)]

        cam = Camera25D(sc.geometry, sc.resolved_profile(), random.Random(9))
        view = cam.capture(arena, pitch_us=sc.geometry.pitch_far_us, now_ms=100, dt_ms=50)
        labels = [b.label for b in view.blobs]
        # YOLO cannot recognize the opponent (0% detect prob), YET the opponent still occludes the green behind it!
        self.assertNotIn("opponent", labels)
        self.assertNotIn("green", labels)

    def test_calibrated_57deg_camera_matches_real_far_and_near_photos(self) -> None:
        from tools.sim.camera_25d import Camera25D

        sc = ScenarioConfig(team=TEAM_RED, start_zone=1, layout="phase1_greens", profile_name="clean", seed=1)
        arena = Arena2D(sc, random.Random(1))
        arena.robot = RobotPose(x=1500.0, y=1500.0, theta=0.0)
        g = sc.geometry
        cam = Camera25D(g, sc.resolved_profile(), random.Random(1))

        # 1) FAR view (1310 us -> 20.1 deg down): true horizon matches real FAR snaps (~4 px).
        far_view = cam.capture(arena, pitch_us=g.pitch_far_us, now_ms=100, dt_ms=50)
        self.assertAlmostEqual(far_view.horizon_y, 4.0, delta=3.0)

        # 2) NEAR view (1000 us -> 50.2 deg down): front white corral bar top (lx=215, y=+92/-68, z=28)
        #    projects to u=[39, 250], v=78 matching real snap_20261216_225600_732!
        cp = math.cos(math.radians(g.pitch_near_down_deg))
        sp = math.sin(math.radians(g.pitch_near_down_deg))
        pl = cam._project_pt(cam._world_to_cam(1500.0 + 215.0, 1500.0 + g.left_wall_y_inner, 28.0, 1500.0 + g.camera_x_mm, 1500.0, 1.0, 0.0, cp, sp))
        pr = cam._project_pt(cam._world_to_cam(1500.0 + 215.0, 1500.0 + g.right_wall_y_inner, 28.0, 1500.0 + g.camera_x_mm, 1500.0, 1.0, 0.0, cp, sp))
        self.assertAlmostEqual(pl[0], 39.0, delta=5.0)
        self.assertAlmostEqual(pr[0], 250.0, delta=5.0)
        self.assertAlmostEqual(pl[1], 78.0, delta=5.0)

    def test_pre_drop_near_check_catches_front_cyan_and_left_hook_block(self) -> None:
        from maixcam.config import RescueVisionConfig
        from tools.sim.camera_25d import Camera25D
        from tools.sim.tactics import STRATEGIES, TacticalVisionProcessor

        sc = ScenarioConfig(team=TEAM_RED, start_zone=1, layout="phase1_greens", profile_name="clean", seed=2)
        arena = Arena2D(sc, random.Random(2))
        arena.robot = RobotPose(x=1500.0, y=1500.0, theta=0.0)
        g = sc.geometry
        # Place 1 green tucked inside 20 mm left hook + 1 cyan sitting directly in front of closed front bar!
        arena.blocks = [
            Block(0, "green", 1500.0 + 175.0, 1500.0 + g.left_wall_y_inner - 26.0),
            Block(1, "cyan", 1500.0 + 255.0, 1500.0 + g.corral_y_offset_mm),
        ]
        cam = Camera25D(g, sc.resolved_profile(), random.Random(2))
        view = cam.capture(arena, pitch_us=g.pitch_near_us, now_ms=100, dt_ms=50)
        cfg = RescueVisionConfig()
        cfg.camera_hfov_deg = g.camera_hfov_deg
        proc = TacticalVisionProcessor(cfg, STRATEGIES["H"])
        counts, front_cyan, front_conflict, _ = proc.inspect_near_pre_drop_frame(
            view.blobs, first_green_unlocked=False, carrying_casualty=False
        )
        self.assertEqual(counts["green"], 1)
        self.assertEqual(counts["cyan"], 0)
        self.assertTrue(front_cyan)
        self.assertFalse(front_conflict)


@unittest.skipUnless(HAS_GPP, "g++ compiler required to build SIL firmware shared library")
class SilClosedLoopTest(unittest.TestCase):
    def test_sil_library_builds_and_initializes(self) -> None:
        sess = SilFirmwareSession()
        try:
            self.assertTrue(sess.set_config(TEAM_RED, 1, 0, 1))
            res = sess.step(20)
            self.assertEqual(MISSION_STATE_NAMES[res.mission_state], "PRE_MATCH")
            self.assertEqual(res.gate_us, 2100)
            self.assertEqual(res.pitch_us, 1310)
        finally:
            sess.close()

    def test_v0x02_pitch_track_1000us_drops_open_gate_to_1928us(self) -> None:
        from tools.sim.simulator import STATE_APPROACH_TARGET

        sc = ScenarioConfig(
            team=TEAM_RED,
            start_zone=1,
            layout="phase1_greens",
            profile_name="clean",
            seed=42,
            duration_s=35.0,
        )
        sim = SilSimulator(sc)
        seen = {"min_pitch": 9999, "saw_low_gate": False, "collision_violated": False, "saw_bottom_y": False}

        def _cb(s, sn):
            if sn.vis is not None and sn.vis.target_bottom_y > 0:
                seen["saw_bottom_y"] = True
            if sn.fw.mission_state == STATE_APPROACH_TARGET and sn.fw.pitch_track_active:
                seen["min_pitch"] = min(seen["min_pitch"], sn.fw.pitch_us)
                if not sn.fw.gate_closed_cmd and sn.fw.gate_us <= 1935:
                    seen["saw_low_gate"] = True
            # Hardware anti-collision invariant: camera must never dip below 1150 us while gate is > 1928 us.
            if sn.fw.gate_us > 1928 and sn.fw.pitch_us < 1150:
                seen["collision_violated"] = True
            return not (seen["saw_low_gate"] and seen["min_pitch"] <= 1015)

        sim.run(on_frame=_cb)
        self.assertTrue(seen["saw_bottom_y"])
        self.assertFalse(seen["collision_violated"])
        self.assertTrue(seen["saw_low_gate"])
        self.assertLessEqual(seen["min_pitch"], 1015)

    def test_phase1_clean_scores_green_without_violations(self) -> None:
        sc = ScenarioConfig(
            team=TEAM_RED,
            start_zone=1,
            layout="phase1_greens",
            profile_name="clean",
            seed=42,
            duration_s=60.0,
        )
        rep = SilSimulator(sc).run()
        self.assertTrue(rep.launched)
        self.assertFalse(rep.fault_stop_hit)
        self.assertTrue(rep.first_green_legal)
        self.assertGreaterEqual(rep.scored_green, 1)
        self.assertGreaterEqual(rep.true_score, 5)
        self.assertEqual(rep.hard_violations, [])

    def test_blue_team_symmetry(self) -> None:
        sc = ScenarioConfig(
            team=TEAM_BLUE,
            start_zone=3,
            layout="phase1_greens",
            profile_name="clean",
            seed=42,
            duration_s=60.0,
        )
        rep = SilSimulator(sc).run()
        self.assertTrue(rep.launched)
        self.assertFalse(rep.fault_stop_hit)
        self.assertTrue(rep.first_green_legal)
        self.assertGreaterEqual(rep.scored_green, 1)
        self.assertEqual(rep.hard_violations, [])

    def test_deterministic_dirty_stress_reproducibility(self) -> None:
        sc = ScenarioConfig(
            team=TEAM_RED,
            start_zone=2,
            layout="phase1_greens",
            profile_name="dirty_stress",
            seed=77,
            duration_s=45.0,
        )
        r1 = SilSimulator(sc).run()
        r2 = SilSimulator(sc).run()
        self.assertEqual(r1.true_score, r2.true_score)
        self.assertEqual(r1.state_time_s, r2.state_time_s)
        self.assertEqual(r1.events, r2.events)
        self.assertEqual(r1.vision_frames_sent, r2.vision_frames_sent)
        self.assertEqual(r1.vision_frames_dropped, r2.vision_frames_dropped)

    def test_a2_runway_alignment_straightens_45deg_approach_under_57deg_fov(self) -> None:
        from maixcam.protocol import CAMERA_VIEW_FAR, VIS_FLAG_HOME_VALID
        from tools.sim.simulator import STATE_APPROACH_HOME, STATE_DROP_OPEN_AND_PUSH
        from tools.sim.tactics import TacticalSilSimulator

        def _run_flank(enable_native_align: bool):
            sc = ScenarioConfig(
                team=TEAM_RED,
                start_zone=2,
                layout="phase1_clean",
                profile_name="clean",
                seed=42,
                duration_s=50.0,
            )
            sim = TacticalSilSimulator(sc, strategy_code="A2")
            if not enable_native_align:
                # Start_Zone=0 disables firmware's BMI088 runway-alignment prior (pure-visual fallback)
                # while keeping the identical Z2 launch pose in Arena2D.
                self.assertTrue(sim.fw.set_config(TEAM_RED, 0, 0, 1))
            sim.arena.blocks = [b for b in sim.arena.blocks if b.label == "green"][:1]
            sim.arena.blocks[0].x = 2060.0
            sim.arena.blocks[0].y = 1780.0
            st = {"drop_theta": None, "home_frames": 0, "home_lost": 0}

            def _cb(s, sn):
                if (
                    sn.fw.mission_state == STATE_APPROACH_HOME
                    and sn.vis is not None
                    and sn.vis.camera_view == CAMERA_VIEW_FAR
                ):
                    st["home_frames"] += 1
                    if not (sn.vis.flags & VIS_FLAG_HOME_VALID):
                        st["home_lost"] += 1
                if sn.fw.mission_state == STATE_DROP_OPEN_AND_PUSH and st["drop_theta"] is None:
                    st["drop_theta"] = math.degrees(s.arena.robot.theta)
                return sn.match_elapsed_ms < 50000

            rep = sim.run(on_frame=_cb)
            err = abs(((st["drop_theta"] - 90.0 + 180.0) % 360.0) - 180.0) if st["drop_theta"] is not None else 999.0
            return rep, err, st["home_lost"], st["home_frames"]

        _, err_vis, _, _ = _run_flank(False)
        rep_a2, err_a2, lost_a2, frames_a2 = _run_flank(True)
        self.assertGreater(frames_a2, 20)
        self.assertEqual(lost_a2, 0)
        self.assertLess(err_a2, err_vis - 5.0)
        self.assertTrue(rep_a2.first_green_legal)
        self.assertGreaterEqual(rep_a2.true_score, 5)
        self.assertEqual(rep_a2.wrong_half_blocks, 0)
        self.assertEqual(rep_a2.fw_delivered_green, 1)

    def test_closed_gate_drop_push_heading_held_scores_cleanly_without_drag(self) -> None:
        from tools.sim.tactics import TacticalSilSimulator

        sc = ScenarioConfig(
            team=TEAM_RED,
            start_zone=1,
            layout="phase1_clean",
            profile_name="clean",
            seed=42,
            duration_s=50.0,
        )
        sim = TacticalSilSimulator(sc, strategy_code="I")
        sim.arena.blocks = [b for b in sim.arena.blocks if b.label == "green"][:1]
        sim.arena.blocks[0].x = 760.0
        sim.arena.blocks[0].y = 1780.0
        max_blk_y = [0.0]

        def _cb(s, sn):
            max_blk_y[0] = max(max_blk_y[0], s.arena.blocks[0].y)
            return sn.match_elapsed_ms < 50000

        rep = sim.run(on_frame=_cb)
        drag_back_mm = max_blk_y[0] - sim.arena.blocks[0].y
        self.assertTrue(rep.first_green_legal)
        self.assertGreaterEqual(rep.true_score, 5)
        self.assertEqual(rep.fw_delivered_green, 1)
        self.assertEqual(rep.wrong_half_blocks, 0)
        self.assertLess(drag_back_mm, 15.0)

    @unittest.skipUnless(HAS_CV2_NUMPY, "cv2 and numpy required for visualizer rendering")
    def test_visualizer_renders_composite_frame(self) -> None:
        from tools.sim.visualizer import render_composite_frame

        sc = ScenarioConfig(
            team=TEAM_RED,
            start_zone=1,
            layout="official_cluster",
            profile_name="clean",
            seed=1,
            duration_s=2.0,
        )
        sim = SilSimulator(sc)
        captured = []

        def _cb(s, snap):
            if not captured:
                captured.append(render_composite_frame(s, snap))
            return False

        sim.run(on_frame=_cb)
        self.assertEqual(len(captured), 1)
        self.assertEqual(captured[0].shape, (600, 1040, 3))


if __name__ == "__main__":
    unittest.main()
