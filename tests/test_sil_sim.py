"""Tests for the read-only 2D/2.5D SIL simulator (real C++ firmware + real RescueVisionProcessor)."""
from __future__ import annotations

import importlib.util
import shutil
import unittest

from maixcam.protocol import TEAM_BLUE, TEAM_RED

from tools.sim.arena import Block, MatchReferee, RobotPose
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


@unittest.skipUnless(HAS_GPP, "g++ compiler required to build SIL firmware shared library")
class SilClosedLoopTest(unittest.TestCase):
    def test_sil_library_builds_and_initializes(self) -> None:
        sess = SilFirmwareSession()
        try:
            self.assertTrue(sess.set_config(TEAM_RED, 1, 0, 1))
            res = sess.step(20)
            self.assertEqual(MISSION_STATE_NAMES[res.mission_state], "PRE_MATCH")
            self.assertEqual(res.gate_us, 2100)
            self.assertEqual(res.pitch_us, 1300)
        finally:
            sess.close()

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
