"""Tests for PC-side Match Auto Video Recorder and PyQt6 GUI recording lifecycle."""
from __future__ import annotations

import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from tools import match_recorder
from tools.match_recorder import (
    ACTIVE_MATCH_STATES,
    MatchVideoRecorder,
    is_match_active,
    prune_old_videos,
)

# Minimal valid 1x1 JPEG payload for GUI snapshot decoding tests.
_FAKE_JPEG = (
    b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x00\x00\x01\x00\x01\x00\x00"
    b"\xff\xdb\x00C\x00\x08\x06\x06\x07\x06\x05\x08\x07\x07\x07\t\t\x08\n\x0c"
    b"\x14\r\x0c\x0b\x0b\x0c\x19\x12\x13\x0f\x14\x1d\x1a\x1f\x1e\x1d\x1a\x1c"
    b"\x1c $.' \",#\x1c\x1c(7),01444\x1f'9=82<.342\xff\xc0\x00\x0b\x08\x00\x01"
    b"\x00\x01\x01\x01\x11\x00\xff\xc4\x00\x14\x00\x01\x00\x00\x00\x00\x00\x00"
    b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\t\xff\xc4\x00\x14\x10\x01\x00\x00"
    b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\xff\xda\x00\x08"
    b"\x01\x01\x00\x00?\x00T\xdf\xff\xd9"
)


class MatchRecorderUnitTest(unittest.TestCase):
    def test_is_match_active_state_matrix(self) -> None:
        self.assertEqual(ACTIVE_MATCH_STATES, frozenset(range(2, 13)))
        self.assertFalse(is_match_active(None))
        self.assertFalse(is_match_active({}))

        # Unlocked telemetry is NEVER active regardless of mission_state.
        for state in range(0, 15):
            self.assertFalse(is_match_active({"config_locked": False, "mission_state": state}))

        # Locked inactive states: PRE_MATCH(0), BENCH_STRAIGHT(1), MATCH_FINISHED(13), FAULT_STOP(14)
        for inactive in (0, 1, 13, 14):
            self.assertFalse(
                is_match_active({"config_locked": True, "mission_state": inactive}),
                msg=f"state={inactive} should be inactive",
            )

        # Locked active states: 2..12
        for active in range(2, 13):
            self.assertTrue(
                is_match_active({"config_locked": True, "mission_state": active}),
                msg=f"state={active} should be active",
            )

        # Fallback when integer mission_state is absent
        for inactive_name in ("", "--", "PRE_MATCH", "BENCH_1M", "FINISHED", "FAULT"):
            self.assertFalse(is_match_active({"config_locked": True, "mission_state_name": inactive_name}))
        for active_name in ("CROSS_BUMPS", "SEARCH", "APPROACH", "DROP_PUSH", "ESCAPE"):
            self.assertTrue(is_match_active({"config_locked": True, "mission_state_name": active_name}))
            self.assertFalse(is_match_active({"config_locked": False, "mission_state_name": active_name}))

    def test_prune_old_videos_keeps_strictly_10_newest(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            vdir = Path(tmp)
            keep_unrelated = vdir / "notes.mp4"
            keep_unrelated.write_bytes(b"keep")

            base_ts = 1_700_000_000.0
            created: list[Path] = []
            for idx in range(1, 14):
                p = vdir / f"match_20261219_1200{idx:02d}_RED_Z1.mp4"
                p.write_bytes(f"video-{idx}".encode("ascii"))
                ts = base_ts + idx * 10.0
                os.utime(p, (ts, ts))
                created.append(p)

            deleted = prune_old_videos(vdir, max_videos=10)
            self.assertEqual(len(deleted), 3)
            self.assertEqual({p.name for p in deleted}, {created[0].name, created[1].name, created[2].name})

            remaining = sorted(p.name for p in vdir.glob("match_*.mp4"))
            self.assertEqual(len(remaining), 10)
            self.assertEqual(remaining, [p.name for p in created[3:]])
            self.assertTrue(keep_unrelated.exists())

    def test_recorder_zero_frame_and_unavailable_opencv(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            vdir = Path(tmp)
            rec = MatchVideoRecorder(vdir, max_videos=10, fps=5.0)
            with patch.object(match_recorder, "cv2", None):
                with self.assertRaises(RuntimeError):
                    rec.start({"telemetry": {"team": 1, "team_name": "RED", "start_zone": 1}})

            if importlib.util.find_spec("cv2") is None:
                self.skipTest("cv2 not installed")

            # Starting and stopping with 0 written frames must remove the empty file.
            out_path = rec.start({"telemetry": {"team": 1, "team_name": "RED", "start_zone": 1}}, now_monotonic=10.0)
            self.assertTrue(rec.is_recording)
            summary = rec.stop(now_monotonic=11.0)
            self.assertIsNotNone(summary)
            assert summary is not None
            self.assertIsNone(summary["path"])
            self.assertEqual(summary["written_frames"], 0)
            self.assertFalse(out_path.exists())

    def test_recorder_end_to_end_qimage_hud_and_mp4_decode(self) -> None:
        if importlib.util.find_spec("cv2") is None or importlib.util.find_spec("PyQt6") is None:
            self.skipTest("cv2 or PyQt6 not installed")

        with tempfile.TemporaryDirectory() as tmp:
            probe = f"""
import sys
from pathlib import Path
sys.path.insert(0, {str(REPO_ROOT)!r})

import cv2
import numpy as np
from PyQt6.QtGui import QColor, QImage, QPainter
from PyQt6.QtWidgets import QApplication

from tools.match_recorder import MatchVideoRecorder, compose_video_frame_bgr

app = QApplication([])
rec = MatchVideoRecorder(Path({tmp!r}), max_videos=10, fps=5.0, frame_size=(640, 512))

meta = {{
    "telemetry": {{
        "team": 1,
        "team_name": "RED",
        "start_zone": 1,
        "config_locked": True,
        "mission_state": 10,
        "mission_state_name": "DROP_PUSH",
        "mission_sub_phase": 0,
        "mission_step_name": "DROP_PRECHECK_VERIFY",
        "mission_step_func": "Step_Drop_Open_And_Push",
        "mission_step_desc": "冲坡复核：核验围框与框前",
        "step_progress": 2,
        "drive_action_name": "SOFT_STOP",
        "vx_mm_s": 120,
        "omega_mrad_s": -45,
        "yaw_deg": -12.3,
        "delivered_green": 1,
        "delivered_black": 0,
        "delivered_orange": 0,
        "battery_v": 24.1,
        "pitch_target_us": 1000,
        "fault_flags": 0,
        "match_elapsed_ms": 83400,
    }},
}}

canvas_img = QImage(640, 448, QImage.Format.Format_ARGB32)
canvas_img.fill(QColor(24, 48, 84))
p = QPainter(canvas_img)
p.fillRect(100, 80, 180, 140, QColor(46, 204, 113))
p.end()

out_path = rec.start(meta, now_monotonic=100.0)
assert out_path.name.startswith("match_") and "_RED_Z1" in out_path.name

bgr1 = compose_video_frame_bgr(canvas_img, meta, size=(640, 512))
assert bgr1.shape == (512, 640, 3) and bgr1.dtype == np.uint8
# Both top camera area and bottom HUD strip must have non-black rendered pixels.
assert int(bgr1[:448].max()) > 100
assert int(bgr1[448:].max()) > 100

n1 = rec.write_bgr_frame(bgr1, now_monotonic=100.0)
assert n1 == 1
# 0.6s at 5fps -> 3 frame slots
n2 = rec.write_bgr_frame(bgr1, now_monotonic=100.6)
assert n2 == 3
# 10s pause must clamp to <= 5 slots so playback never hangs
n3 = rec.write_bgr_frame(bgr1, now_monotonic=110.6)
assert n3 == 5

summary = rec.stop(now_monotonic=111.0)
assert summary is not None
assert summary["path"] == out_path
assert summary["unique_frames"] == 3
assert summary["written_frames"] == 9
assert out_path.exists() and out_path.stat().st_size > 0

cap = cv2.VideoCapture(str(out_path))
assert cap.isOpened()
decoded = []
while True:
    ok, frame = cap.read()
    if not ok:
        break
    decoded.append(frame)
cap.release()

assert len(decoded) >= 9
assert decoded[0].shape == (512, 640, 3)
assert int(decoded[0][:448].max()) > 80
assert int(decoded[0][448:].max()) > 80
print("RECORDER_E2E_OK")
"""
            env = dict(os.environ, QT_QPA_PLATFORM="offscreen")
            res = subprocess.run(
                [sys.executable, "-c", probe],
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, msg=f"stdout={res.stdout}\nstderr={res.stderr}")
            self.assertIn("RECORDER_E2E_OK", res.stdout)

    def test_pyqt6_gui_match_auto_recording_and_10_video_retention(self) -> None:
        if importlib.util.find_spec("cv2") is None or importlib.util.find_spec("PyQt6") is None:
            self.skipTest("cv2 or PyQt6 not installed")

        with tempfile.TemporaryDirectory() as tmp:
            probe = f"""
import os, sys
from pathlib import Path
sys.path.insert(0, {str(REPO_ROOT)!r})

import cv2
from PyQt6.QtWidgets import QApplication
from tools.maixcam_gui import MaixCamGuiWindow

app = QApplication([])
tmp_dir = Path({tmp!r})
video_dir = tmp_dir / "videos"
win = MaixCamGuiWindow(save_dir=tmp_dir / "snaps", video_dir=video_dir, auto_discover=False)

assert win.chk_auto_record.isChecked()
assert "待机" in win.lbl_rec_status.text()
assert not win._recorder.is_recording
assert not win._rec_timer.isActive()

def make_snap(state: int, state_name: str, locked: bool, elapsed_ms: int, team: int = 1, zone: int = 1):
    return {{
        "image_bytes": {_FAKE_JPEG!r},
        "meta": {{
            "fps": 20.0,
            "backend": "YOLO",
            "link": {{"tag": "USB", "device": "/dev/ttyACM0"}},
            "light": {{"mode": "auto", "is_on": False, "available": True}},
            "camera": {{
                "width": 320, "height": 224, "hfov_deg": 57.0,
                "near_corral_roi": [30, 108, 236, 116],
                "near_drop_roi": [24, 0, 256, 66],
            }},
            "telemetry": {{
                "uptime_ms": 10000 + elapsed_ms,
                "match_elapsed_ms": elapsed_ms,
                "mission_state": state,
                "mission_state_name": state_name,
                "mission_sub_phase": 0,
                "mission_step_code": 9 if state == 2 else 49,
                "mission_step_name": "LAUNCH_CROSSING" if state == 2 else "MATCH_FINISHED",
                "mission_step_func": "Step_Launch_Cross_Bumps" if state == 2 else "Step_Terminal_State",
                "mission_step_desc": "发车越减速带直行中" if state == 2 else "比赛结束",
                "drive_action_name": "DISTANCE" if state == 2 else "IDLE",
                "step_progress": 0,
                "vx_mm_s": 200 if state == 2 else 0,
                "omega_mrad_s": 0,
                "yaw_deg": 1.5,
                "delivered_green": 1,
                "delivered_black": 0,
                "delivered_orange": 0,
                "pitch_target_us": 1310,
                "team": team,
                "team_name": "RED" if team == 1 else "BLUE",
                "start_zone": zone,
                "run_mode_name": "MATCH",
                "config_locked": locked,
                "camera_near": False,
                "camera_settled": True,
                "gate_closed": False,
                "gate_settled": True,
                "battery_v": 24.3,
                "battery_mv": 24300,
                "status_flags": 0x001F,
                "fault_flags": 0,
                "status_flag_names": ["VISION_FRESH"],
                "fault_flag_names": [],
            }},
            "vision_state": {{
                "frame_seq": 1, "camera_view_name": "FAR", "target_type_name": "GREEN",
                "target_err_x_mrad": 10, "target_bottom_y": 140,
            }},
            "ui": {{"team_name": "RED" if team == 1 else "BLUE", "start_zone": zone, "run_mode_name": "MATCH"}},
            "blobs": [
                {{"index": 0, "label": "green", "x": 140, "y": 110, "w": 32, "h": 30, "cx": 156.0, "y2": 140, "from_yolo": True, "score": 0.92}},
            ],
            "ground_plan": {{
                "mode": "direct",
                "raw_home_err_mrad": -120,
                "planned_home_err_mrad": 45,
                "hard_clear": True,
                "home_px": [228.5, 85.2],
                "standoff_px": [132.0, 118.4],
                "lookahead_px": [146.0, 170.0],
                "path_px": [[154.5, 223.0], [132.0, 118.4], [228.5, 85.2]],
                "obstacles": [],
                "zone_fit_ok": True,
                "zone_fit_used_bb": True,
                "zone_quad_px": [[185.0, 68.0], [320.0, 65.0], [320.0, 140.0], [190.0, 118.0]],
                "zone_front_edge_px": [[190.0, 118.0], [320.0, 140.0]],
                "zone_divider_px": [[260.0, 66.0], [275.0, 132.0]],
            }},
        }},
    }}

# 1. PRE_MATCH stays idle (no recording)
win.apply_snapshot(make_snap(0, "PRE_MATCH", False, 0))
assert not win._recorder.is_recording
assert not win._rec_timer.isActive()
assert "待机" in win.lbl_rec_status.text()

# 2. Offline snapshot of an active match must NOT trigger recording
win.apply_snapshot(make_snap(2, "CROSS_BUMPS", True, 500), allow_auto_record=False)
assert not win._recorder.is_recording
assert not win._rec_timer.isActive()

# 3. Simulate 12 full matches (PA15 start -> frames -> PA15 stop / 3-min FINISHED or FAULT)
for match_idx in range(12):
    # PA15 pressed: enter LAUNCH_CROSS_BUMPS (2), locked=True
    win.apply_snapshot(make_snap(2, "CROSS_BUMPS", True, 200))
    assert win._recorder.is_recording, f"match {{match_idx}} did not start recording"
    assert win._rec_timer.isActive()
    assert "录屏中" in win.lbl_rec_status.text()

    # Silent _on_rec_tick with empty host must not spam errors
    log_before = win.txt_log.toPlainText()
    win._on_rec_tick()
    assert win.txt_log.toPlainText() == log_before

    # When _live_timer is active, _on_rec_tick must NOT send duplicate snapshot requests
    if match_idx == 0:
        calls = []
        orig_req = win.request_snapshot
        win.request_snapshot = lambda **kw: calls.append(kw)
        win.edt_host.setText("127.0.0.1")
        win._live_timer.start(500)
        win._on_rec_tick()
        assert calls == [], f"expected no duplicate request when live_timer active, got {{calls}}"
        win._live_timer.stop()
        win._on_rec_tick()
        assert len(calls) == 1 and calls[0].get("quality") == 75
        win.edt_host.setText("")
        win.request_snapshot = orig_req

    # Second active frame during SEARCH (3)
    win.apply_snapshot(make_snap(3, "SEARCH", True, 1200))
    assert win._recorder.unique_frames == 2

    # End match via FINISHED (13) or FAULT (14) on last match
    end_state, end_name = (14, "FAULT") if match_idx == 11 else (13, "FINISHED")
    win.apply_snapshot(make_snap(end_state, end_name, True, 180000))
    assert not win._recorder.is_recording
    assert not win._rec_timer.isActive()
    assert "待机" in win.lbl_rec_status.text()

videos = sorted(video_dir.glob("match_*.mp4"))
assert len(videos) == 10, f"expected 10 retained videos, got {{len(videos)}}: {{videos}}"

# Verify the latest video opens cleanly and has expected 640x512 dimensions & frames
newest = max(videos, key=lambda p: (p.stat().st_mtime_ns, p.name))
cap = cv2.VideoCapture(str(newest))
assert cap.isOpened()
ok, frame = cap.read()
cap.release()
assert ok and frame is not None
assert frame.shape == (512, 640, 3)

# 4. Unchecking chk_auto_record mid-match immediately stops & saves
win.apply_snapshot(make_snap(4, "APPROACH", True, 5000))
assert win._recorder.is_recording
win.chk_auto_record.setChecked(False)
assert not win._recorder.is_recording
assert not win._rec_timer.isActive()
assert len(list(video_dir.glob("match_*.mp4"))) == 10

# 5. Status-poll start from PRE_MATCH triggers immediate silent snapshot + throttles snapshot_poll errors
win.apply_snapshot(make_snap(0, "PRE_MATCH", False, 0))
win.chk_auto_record.setChecked(True)
assert not win._recorder.is_recording
status_calls = []
orig_req = win.request_snapshot
win.request_snapshot = lambda **kw: status_calls.append(kw)
win.edt_host.setText("127.0.0.1")
win._handle_async_result("status_poll", True, {{"meta": make_snap(2, "CROSS_BUMPS", True, 100)["meta"]}})
assert win._recorder.is_recording
assert len(status_calls) == 1 and status_calls[0].get("silent") is True and status_calls[0].get("quality") == 75
win.request_snapshot = orig_req
win.edt_host.setText("")

# Repeated snapshot_poll errors log only once until recovery
log_before_err = win.txt_log.toPlainText()
win._handle_async_result("snapshot_poll", False, RuntimeError("wifi drop 1"))
log_after_first = win.txt_log.toPlainText()
assert log_after_first != log_before_err
win._handle_async_result("snapshot_poll", False, RuntimeError("wifi drop 2"))
assert win.txt_log.toPlainText() == log_after_first
win._handle_async_result("snapshot_poll", True, make_snap(3, "SEARCH", True, 300))
assert "已恢复" in win.txt_log.toPlainText()
win._handle_async_result("status_poll", True, {{"meta": make_snap(13, "FINISHED", True, 180000)["meta"]}})
assert not win._recorder.is_recording
assert len(list(video_dir.glob("match_*.mp4"))) == 10

win.close()
print("GUI_REC_LIFECYCLE_OK")
"""
            env = dict(os.environ, QT_QPA_PLATFORM="offscreen")
            res = subprocess.run(
                [sys.executable, "-c", probe],
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, msg=f"stdout={res.stdout}\nstderr={res.stderr}")
            self.assertIn("GUI_REC_LIFECYCLE_OK", res.stdout)

    def test_blackbox_companions_jsonl_20hz_timeline_events_and_cascade_prune(self) -> None:
        if importlib.util.find_spec("cv2") is None:
            self.skipTest("cv2 not installed")
        import csv
        import json
        import numpy as np

        with tempfile.TemporaryDirectory() as tmp:
            vdir = Path(tmp)
            rec = MatchVideoRecorder(vdir, max_videos=2, fps=5.0, frame_size=(160, 128))
            frame_bgr = np.zeros((128, 160, 3), dtype=np.uint8)
            frame_bgr[:, :] = (40, 120, 80)

            meta1 = {
                "telemetry": {
                    "team": 2,
                    "team_name": "BLUE",
                    "start_zone": 4,
                    "config_locked": True,
                    "mission_state": 9,
                    "mission_step_code": 29,
                    "match_elapsed_ms": 12000,
                    "cmd_vx_mm_s": 150,
                    "max_motor_torque_mNm": 910,
                },
                "vision_state": {"frame_seq": 55, "corral_cyan_cnt": 0},
                "timing": {"infer_ms": 21.4, "loop_ms": 48.2, "tel_age_ms": 14},
            }

            created_mp4s: list[Path] = []
            for run_idx in range(3):
                mp4 = rec.start(
                    meta1,
                    config_snapshot={"ground_block_inflate_cm": 13.5, "run_idx": run_idx},
                    now_monotonic=100.0 + run_idx * 10.0,
                )
                created_mp4s.append(mp4)
                rec.write_bgr_frame(frame_bgr, meta=meta1, now_monotonic=100.0 + run_idx * 10.0)
                rec.write_telemetry_samples(
                    [
                        {
                            "seq": run_idx * 10 + 1,
                            "timestamp_s": 1.0,
                            "uptime_ms": 5000,
                            "match_elapsed_ms": 12000,
                            "mission_state": 9,
                            "mission_step_code": 29,
                            "vx_mm_s": 140,
                            "omega_mrad_s": -30,
                            "cmd_vx_mm_s": 150,
                            "cmd_omega_mrad_s": -40,
                            "imu_yaw_rate_mrad_s": -36,
                            "max_motor_torque_mNm": 910,
                            "stall_counter_ms": 0,
                            "yaw_deg": -89.5,
                            "pitch_target_us": 1310,
                            "plan_mode": "direct",
                        },
                        # Duplicate seq must be ignored
                        {"seq": run_idx * 10 + 1, "vx_mm_s": 999},
                    ]
                )
                ev1 = rec.save_event_image(
                    reason="corral_cyan",
                    image_bytes=_FAKE_JPEG,
                    meta_summary={"corral_c": 1},
                    match_elapsed_ms=12500,
                    source="device",
                    event_seq=1,
                )
                self.assertIsNotNone(ev1)
                # Duplicate within 1 s is deduplicated
                ev_dup = rec.save_event_image(
                    reason="corral_cyan",
                    image_bytes=_FAKE_JPEG,
                    meta_summary={"corral_c": 1},
                    match_elapsed_ms=12800,
                    source="pc_snapshot",
                )
                self.assertIsNone(ev_dup)

                summary = rec.stop(
                    timeline_rows=[
                        {
                            "seq": 1,
                            "uptime_ms": 5000,
                            "match_elapsed_ms": 12000,
                            "mission_state_name": "GO_HOME",
                            "yaw_deg": -89.5,
                            "pitch_target_us": 1310,
                            "cmd_vx_mm_s": 150,
                            "max_motor_torque_mNm": 910,
                            "vis_seq": 55,
                            "raw_home_err_mrad": -120,
                            "plan_mode": "direct",
                        }
                    ],
                    now_monotonic=102.0 + run_idx * 10.0,
                )
                self.assertIsNotNone(summary)
                assert summary is not None
                self.assertEqual(summary["jsonl_frames"], 1)
                self.assertEqual(summary["tel20hz_rows"], 1)
                self.assertEqual(summary["timeline_rows"], 1)
                self.assertEqual(summary["events_saved"], 1)

            # Oldest (run 0) MP4 and ALL its companion files must be cascade-pruned when max_videos=2!
            oldest = created_mp4s[0]
            self.assertFalse(oldest.exists())
            self.assertFalse((vdir / f"{oldest.stem}.jsonl").exists())
            self.assertFalse((vdir / f"{oldest.stem}_timeline.csv").exists())
            self.assertFalse((vdir / f"{oldest.stem}_telemetry20hz.csv").exists())
            self.assertFalse((vdir / f"{oldest.stem}_events").exists())

            # Latest (run 2) companion files exist and parse cleanly with all new fields.
            newest = created_mp4s[2]
            jsonl_lines = (vdir / f"{newest.stem}.jsonl").read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(jsonl_lines), 2)
            cfg_rec = json.loads(jsonl_lines[0])
            frm_rec = json.loads(jsonl_lines[1])
            self.assertEqual(cfg_rec["record_type"], "config")
            self.assertAlmostEqual(cfg_rec["config"]["ground_block_inflate_cm"], 13.5)
            self.assertEqual(frm_rec["record_type"], "frame")
            self.assertEqual(frm_rec["meta"]["timing"]["infer_ms"], 21.4)

            with open(vdir / f"{newest.stem}_timeline.csv", encoding="utf-8-sig") as fp:
                t_rows = list(csv.DictReader(fp))
            self.assertEqual(len(t_rows), 1)
            self.assertEqual(t_rows[0]["yaw_deg"], "-89.5")
            self.assertEqual(t_rows[0]["pitch_target_us"], "1310")
            self.assertEqual(t_rows[0]["raw_home_err_mrad"], "-120")
            self.assertEqual(t_rows[0]["max_motor_torque_mNm"], "910")

            with open(vdir / f"{newest.stem}_telemetry20hz.csv", encoding="utf-8-sig") as fp:
                tel_rows = list(csv.DictReader(fp))
            self.assertEqual(len(tel_rows), 1)
            self.assertEqual(tel_rows[0]["imu_yaw_rate_mrad_s"], "-36")
            self.assertEqual(tel_rows[0]["cmd_vx_mm_s"], "150")

            evt_dir = vdir / f"{newest.stem}_events"
            self.assertTrue(evt_dir.is_dir())
            jpgs = list(evt_dir.glob("evt_*.jpg"))
            self.assertEqual(len(jpgs), 1)
            self.assertEqual(jpgs[0].read_bytes(), _FAKE_JPEG)

    def test_stale_old_match_filter_extra_20hz_fields_and_per_source_event_dedup(self) -> None:
        if importlib.util.find_spec("cv2") is None or importlib.util.find_spec("numpy") is None:
            self.skipTest("cv2 or numpy not installed")
        import csv
        import numpy as np

        with tempfile.TemporaryDirectory() as tmp:
            vdir = Path(tmp)
            rec = MatchVideoRecorder(vdir, max_videos=10, fps=5.0, frame_size=(320, 240))
            start_meta = {
                "telemetry": {
                    "team": 2,
                    "team_name": "BLUE",
                    "start_zone": 4,
                    "uptime_ms": 912400,
                    "match_elapsed_ms": 200,
                    "mission_state": 2,
                }
            }
            mp4_path = rec.start(start_meta, now_monotonic=10.0)
            rec.write_bgr_frame(np.zeros((240, 320, 3), dtype=np.uint8), meta=start_meta, now_monotonic=10.0)

            # Stale rows from 5-min-earlier match (uptime_ms < 912200 - 250) must be dropped;
            # current match row with new battery_mv / target_type / corral_b/o/u fields must be kept.
            written = rec.write_telemetry_samples(
                [
                    {"seq": 100, "uptime_ms": 892799, "match_elapsed_ms": 25946, "mission_state": 13},
                    {
                        "seq": 101,
                        "uptime_ms": 912200,
                        "match_elapsed_ms": 14,
                        "mission_state": 2,
                        "battery_mv": 22030,
                        "target_type": 3,
                        "corral_g": 0,
                        "corral_b": 1,
                        "corral_o": 1,
                        "corral_c": 0,
                        "corral_u": 2,
                    },
                ]
            )
            self.assertEqual(written, 1)

            # Earlier pc_snapshot MUST NOT block a subsequent device capture for the same reason!
            pc_ev = rec.save_event_image(
                reason="enter_separate",
                image_bytes=_FAKE_JPEG,
                match_elapsed_ms=19764,
                source="pc_snapshot",
            )
            self.assertIsNotNone(pc_ev)
            dev_ev = rec.save_event_image(
                reason="enter_separate",
                image_bytes=_FAKE_JPEG,
                match_elapsed_ms=19714,
                source="device",
                event_seq=2,
            )
            self.assertIsNotNone(dev_ev)
            # Once device capture exists within 1 s, redundant pc_snapshot is suppressed.
            pc_dup = rec.save_event_image(
                reason="enter_separate",
                image_bytes=_FAKE_JPEG,
                match_elapsed_ms=19900,
                source="pc_snapshot",
            )
            self.assertIsNone(pc_dup)

            summary = rec.stop(
                timeline_rows=[
                    {"seq": 10, "uptime_ms": 596699, "match_elapsed_ms": 4233, "mission_state_name": "SEARCH"},
                    {"seq": 14, "uptime_ms": 912199, "match_elapsed_ms": 14, "mission_state_name": "CROSS_BUMPS"},
                ],
                now_monotonic=11.0,
            )
            assert summary is not None
            self.assertEqual(summary["tel20hz_rows"], 1)
            self.assertEqual(summary["timeline_rows"], 1)
            self.assertEqual(summary["events_saved"], 2)

            with open(vdir / f"{mp4_path.stem}_telemetry20hz.csv", encoding="utf-8-sig") as fp:
                tel_rows = list(csv.DictReader(fp))
            self.assertEqual(len(tel_rows), 1)
            self.assertEqual(tel_rows[0]["battery_mv"], "22030")
            self.assertEqual(tel_rows[0]["target_type"], "3")
            self.assertEqual(tel_rows[0]["corral_b"], "1")
            self.assertEqual(tel_rows[0]["corral_o"], "1")
            self.assertEqual(tel_rows[0]["corral_u"], "2")

            with open(vdir / f"{mp4_path.stem}_timeline.csv", encoding="utf-8-sig") as fp:
                tl_rows = list(csv.DictReader(fp))
            self.assertEqual(len(tl_rows), 1)
            self.assertEqual(tl_rows[0]["seq"], "14")


if __name__ == "__main__":
    unittest.main()
