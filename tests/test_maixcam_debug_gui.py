"""End-to-end tests for MaixCAM HTTP debug server, PC client, snapshot I/O, and PyQt6 GUI."""
from __future__ import annotations

import importlib.util
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from maixcam import debug_server as maix_debug_server
from maixcam import main as maix_main
from maixcam.config import RescueVisionConfig
from maixcam.debug_server import (
    MaixDebugServer,
    PendingCommand,
    apply_config_updates,
    detect_local_ipv4s,
    encode_image_jpeg,
    serialize_frame_meta,
)
from maixcam.protocol import (
    MSG_BENCH_ACTUATOR,
    MSG_SET_CONFIG,
    RescueProtocolParser,
    TEAM_BLUE,
    TEL_FLAG_CAMERA_NEAR,
    TEL_FLAG_CAMERA_SETTLED,
    TEL_FLAG_CONFIG_LOCKED,
    TEL_FLAG_GATE_SETTLED,
    Telemetry,
    VIS_FLAG_HOME_PLANNED,
    VIS_FLAG_HOME_VALID,
    VisionState,
    encode_telemetry,
)
from maixcam.ui import TouchUIController
from maixcam.vision import Blob
from maixcam.yolo import HybridVisionExtractor, MaixYoloAdapter
from tools.maixcam_client import (
    MaixClientError,
    MaixDebugClient,
    SshTunnelManager,
    discover_maixcam_devices,
    load_snapshot_bundle,
    pixel_bearing_mrad,
    save_snapshot_bundle,
)

# Minimal valid 1x1 JPEG payload for testing JPEG transport and Qt decoding.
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


def _find_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


class _FakeEncodedJpeg:
    def __init__(self, data: bytes) -> None:
        self._data = data

    def to_bytes(self, copy: bool = True) -> bytes:
        _ = copy
        return self._data


class _FakeCamImage:
    def __init__(self, jpeg_data: bytes = _FAKE_JPEG) -> None:
        self._jpeg = jpeg_data
        self.to_jpeg_calls = 0

    def resize(self, *_args, **_kwargs):
        return self

    def to_jpeg(self, quality: int = 85):
        _ = quality
        self.to_jpeg_calls += 1
        return _FakeEncodedJpeg(self._jpeg)


class MaixcamDebugServerAndGuiTest(unittest.TestCase):
    def test_encode_image_jpeg_supports_maixpy_to_jpeg_and_save_fallback(self) -> None:
        img = _FakeCamImage()
        self.assertEqual(encode_image_jpeg(img, quality=80), _FAKE_JPEG)
        self.assertEqual(img.to_jpeg_calls, 1)

        class _SaveOnlyImg:
            def save(self, path: str, quality: int = 80) -> None:
                _ = quality
                Path(path).write_bytes(_FAKE_JPEG)

        self.assertEqual(encode_image_jpeg(_SaveOnlyImg(), quality=75), _FAKE_JPEG)

    def test_end_to_end_debug_server_snapshot_control_config_and_lock(self) -> None:
        port = _find_free_port()
        stop_evt = threading.Event()
        tx_chunks: list[bytes] = []
        tx_lock = threading.Lock()
        tel_lock = threading.Lock()
        current_tel = [
            Telemetry(
                team=0,
                start_zone=1,
                battery_mv=24120,
                status_flags=TEL_FLAG_CAMERA_SETTLED | TEL_FLAG_GATE_SETTLED,
            )
        ]

        gpio_writes: list[int] = []

        class _FakeGpioPin:
            def __init__(self, name: str, mode: int) -> None:
                self.name = name
                self.mode = mode

            def value(self, v: int) -> None:
                gpio_writes.append(int(v))

        fake_gpio = SimpleNamespace(Mode=SimpleNamespace(OUT=1), GPIO=_FakeGpioPin)
        fake_err = SimpleNamespace(Err=SimpleNamespace(ERR_NONE=0), check_raise=lambda ret, msg="": None)

        frame_img = _FakeCamImage(_FAKE_JPEG)
        seq_counter = [0]

        def _uart_read() -> bytes:
            with tel_lock:
                tel = current_tel[0]
            seq_counter[0] = (seq_counter[0] + 1) & 0xFF
            return encode_telemetry(seq_counter[0], tel)

        def _uart_write(data: bytes) -> None:
            with tx_lock:
                tx_chunks.append(data)

        def _cam_read():
            time.sleep(0.01)
            return frame_img

        fake_maix = SimpleNamespace(
            app=SimpleNamespace(need_exit=stop_evt.is_set),
            camera=SimpleNamespace(Camera=lambda *_a, **_k: SimpleNamespace(read=_cam_read, buff_num=3)),
            display=SimpleNamespace(Display=lambda: SimpleNamespace(width=lambda: 480, height=lambda: 640, show=lambda _: None)),
            pinmap=SimpleNamespace(set_pin_function=lambda *_a: 0),
            gpio=fake_gpio,
            err=fake_err,
            touchscreen=SimpleNamespace(TouchScreen=lambda: SimpleNamespace(read=lambda: (0, 0, False))),
            uart=SimpleNamespace(UART=lambda *_a: SimpleNamespace(read=_uart_read, write=_uart_write)),
        )

        class _StubDebugDet:
            labels = ["green", "red_zone", "blackbar"]

            def input_format(self):
                return "FMT_RGB888"

            def detect(self, _frame, conf_th=0.25, iou_th=0.45):
                _ = (conf_th, iou_th)
                return [
                    SimpleNamespace(x=145, y=130, w=26, h=24, class_id=0, score=0.91),
                    SimpleNamespace(x=50, y=30, w=180, h=70, class_id=1, score=0.95),
                    SimpleNamespace(x=135, y=35, w=10, h=60, class_id=2, score=0.88),
                ]

        with tempfile.TemporaryDirectory() as tmp:
            cfg_path = Path(tmp) / "config.json"
            cfg = RescueVisionConfig(
                frame_width=320,
                frame_height=224,
                fill_light_on_near=True,
                debug_server_enabled=True,
                debug_server_host="127.0.0.1",
                debug_server_port=port,
            )
            cfg.save(cfg_path)

            run_err: list[Exception] = []

            def _runner() -> None:
                try:
                    maix_main.run_maixcam(config_path=cfg_path)
                except Exception as exc:
                    run_err.append(exc)

            with (
                patch.dict(sys.modules, {"maix": fake_maix}),
                patch.object(
                    maix_main,
                    "build_hybrid_extractor",
                    side_effect=lambda c: HybridVisionExtractor(
                        c, detector=MaixYoloAdapter("stub.mud", dual_buff=False, detector=_StubDebugDet())
                    ),
                ),
                patch.object(maix_main, "render_touch_overlay"),
            ):
                th = threading.Thread(target=_runner, daemon=True)
                th.start()
                client = MaixDebugClient(f"http://127.0.0.1:{port}", timeout_s=2.5)
                try:
                    # Wait for server & first frame metadata
                    status = None
                    deadline = time.monotonic() + 4.0
                    while time.monotonic() < deadline:
                        try:
                            st = client.get_status()
                            if st.get("ready"):
                                status = st
                                break
                        except MaixClientError:
                            pass
                        time.sleep(0.03)
                    self.assertIsNotNone(status, f"server not ready; run_err={run_err}")
                    # Status polling must NOT trigger JPEG encoding!
                    self.assertEqual(frame_img.to_jpeg_calls, 0)
                    self.assertIn("step_history", status)
                    self.assertGreaterEqual(status["step_history_seq"], 1)
                    # Incremental since_seq poll returns empty delta when step hasn't changed.
                    status_delta = client.get_status(since_seq=status["step_history_seq"])
                    self.assertEqual(status_delta["step_history"], [])
                    self.assertEqual(frame_img.to_jpeg_calls, 0)

                    # 1. Request aligned snapshot (JPEG + blobs + telemetry + vision_state)
                    snap = client.get_snapshot(quality=80)
                    self.assertTrue(snap["ok"])
                    self.assertEqual(snap["image_bytes"], _FAKE_JPEG)
                    self.assertEqual(frame_img.to_jpeg_calls, 1)
                    meta = snap["meta"]
                    self.assertEqual(meta["backend"], "YOLO")
                    by_lbl = {b["label"]: b for b in meta["blobs"]}
                    self.assertIn("green", by_lbl)
                    self.assertAlmostEqual(by_lbl["green"]["score"], 0.91, places=2)
                    self.assertAlmostEqual(by_lbl["red_zone"]["divider_x"], 140.0, places=1)
                    self.assertEqual(meta["telemetry"]["battery_mv"], 24120)

                    # 2. Save & reload offline snapshot bundle
                    bundle_dir = save_snapshot_bundle(Path(tmp) / "snaps", snap, overlay_png_bytes=b"\x89PNGtest")
                    self.assertTrue((bundle_dir / "raw.jpg").exists())
                    self.assertTrue((bundle_dir / "meta.json").exists())
                    self.assertTrue((bundle_dir / "overlay.png").exists())
                    reloaded = load_snapshot_bundle(bundle_dir)
                    self.assertEqual(reloaded["image_bytes"], _FAKE_JPEG)
                    self.assertIn("green", [b["label"] for b in reloaded["meta"]["blobs"]])

                    # 3. Remote pre-match & bench controls
                    self.assertTrue(client.send_control({"action": "set_team", "team": "blue"})["ok"])
                    self.assertTrue(client.send_control({"action": "set_zone", "zone": 3})["ok"])
                    self.assertTrue(client.send_control({"action": "set_max_mat", "count": 2})["ok"])
                    self.assertTrue(client.send_control({"action": "set_vision_mode", "backend": "yolo"})["ok"])
                    with self.assertRaises(MaixClientError) as ctx_lab:
                        client.send_control({"action": "set_vision_mode", "backend": "lab"})
                    self.assertEqual(ctx_lab.exception.status_code, 400)

                    # Bench actuator rejected in MATCH mode
                    with self.assertRaises(MaixClientError) as ctx_bench:
                        client.send_control({"action": "bench_gate", "state": "closed"})
                    self.assertEqual(ctx_bench.exception.status_code, 409)

                    # Switch to BENCH 1M -> bench gate & pitch succeed
                    self.assertTrue(client.send_control({"action": "set_mode", "mode": "bench"})["ok"])
                    self.assertTrue(client.send_control({"action": "bench_gate", "state": "closed"})["ok"])
                    self.assertTrue(client.send_control({"action": "bench_pitch", "state": "near"})["ok"])

                    # Manual fill light control (ON -> OFF -> ON)
                    r_on = client.send_control({"action": "set_light", "mode": "on"})
                    self.assertTrue(r_on["light_on"])
                    self.assertEqual(gpio_writes[-1], 1)
                    r_off = client.send_control({"action": "set_light", "mode": "off"})
                    self.assertFalse(r_off["light_on"])
                    self.assertEqual(gpio_writes[-1], 0)
                    r_on2 = client.send_control({"action": "set_light", "mode": "on"})
                    self.assertTrue(r_on2["light_on"])

                    # 4. Config read & live update (+ save to disk)
                    cfg_resp = client.get_config()
                    self.assertEqual(cfg_resp["config"]["opponent_near_y"], 145)
                    self.assertAlmostEqual(cfg_resp["config"]["zone_inside_sat_th"], 0.25)
                    self.assertNotIn("far_horizon_y", cfg_resp["config"])
                    self.assertNotIn("lab_thresholds", cfg_resp["config"])
                    upd = client.update_config(
                        {"opponent_near_y": 155, "yolo_conf_th": 0.52, "zone_inside_sat_th": 0.30},
                        save=True,
                    )
                    self.assertTrue(upd["saved"])
                    saved_disk = json.loads(cfg_path.read_text(encoding="utf-8"))
                    self.assertEqual(saved_disk["opponent_near_y"], 155)
                    self.assertAlmostEqual(saved_disk["yolo_conf_th"], 0.52, places=2)
                    self.assertAlmostEqual(saved_disk["zone_inside_sat_th"], 0.30, places=2)

                    # Invalid or removed config keys rejected atomically
                    with self.assertRaises(MaixClientError) as ctx_bad:
                        client.update_config({"yolo_conf_th": 1.5}, save=False)
                    self.assertEqual(ctx_bad.exception.status_code, 400)
                    with self.assertRaises(MaixClientError) as ctx_legacy:
                        client.update_config({"far_dist_k": 34000.0}, save=False)
                    self.assertEqual(ctx_legacy.exception.status_code, 400)
                    with self.assertRaises(MaixClientError) as ctx_unk:
                        client.update_config({"uart_device": "/dev/null"}, save=False)
                    self.assertEqual(ctx_unk.exception.status_code, 400)

                    # 5. Match lock -> resets manual light back to AUTO (turns OFF in FAR) & rejects mutations (HTTP 409)
                    with tel_lock:
                        current_tel[0] = Telemetry(
                            uptime_ms=5000,
                            match_elapsed_ms=2500,
                            mission_state=10,
                            team=TEAM_BLUE,
                            start_zone=3,
                            battery_mv=24000,
                            status_flags=TEL_FLAG_CONFIG_LOCKED | TEL_FLAG_CAMERA_SETTLED | TEL_FLAG_GATE_SETTLED,
                            mission_sub_phase=0,
                            mission_step_code=33,
                            drive_action=5,
                            step_progress=2,
                            drop_repush_count=1,
                            drop_recovery_mode=1,
                            pitch_target_us=1000,
                        )
                    # Wait for main loop to observe locked telemetry
                    locked_snap = None
                    for _ in range(40):
                        s_now = client.get_snapshot()
                        if s_now["meta"]["telemetry"]["config_locked"]:
                            locked_snap = s_now
                            break
                        time.sleep(0.02)
                    self.assertIsNotNone(locked_snap)
                    self.assertEqual(locked_snap["meta"]["telemetry"]["mission_step_code"], 33)
                    self.assertEqual(locked_snap["meta"]["telemetry"]["mission_step_name"], "DROP_PRECHECK_BLOCKED")
                    self.assertEqual(locked_snap["meta"]["telemetry"]["drive_action_name"], "SOFT_STOP")
                    self.assertEqual(locked_snap["meta"]["telemetry"]["pitch_target_us"], 1000)
                    st_after = client.get_status(since_seq=status["step_history_seq"])
                    self.assertGreaterEqual(len(st_after["step_history"]), 1)
                    self.assertEqual(st_after["step_history"][-1]["mission_step_name"], "DROP_PRECHECK_BLOCKED")
                    self.assertEqual(st_after["step_history"][-1]["step_progress"], 2)
                    self.assertEqual(locked_snap["meta"]["light"]["mode"], "auto")
                    self.assertFalse(locked_snap["meta"]["light"]["is_on"])
                    self.assertEqual(gpio_writes[-1], 0)

                    with self.assertRaises(MaixClientError) as ctx_lock_ctrl:
                        client.send_control({"action": "set_light", "mode": "on"})
                    self.assertEqual(ctx_lock_ctrl.exception.status_code, 409)
                    with self.assertRaises(MaixClientError) as ctx_lock_cfg:
                        client.update_config({"opponent_near_y": 150}, save=False)
                    self.assertEqual(ctx_lock_cfg.exception.status_code, 409)
                finally:
                    stop_evt.set()
                    th.join(timeout=3.0)

            self.assertEqual(run_err, [])
            # Verify protocol frames actually reached UART TX
            parser = RescueProtocolParser()
            with tx_lock:
                frames = [fr for chunk in tx_chunks for fr in parser.feed(chunk)]
            msg_types = {fr.msg_type for fr in frames}
            self.assertIn(MSG_SET_CONFIG, msg_types)
            self.assertIn(MSG_BENCH_ACTUATOR, msg_types)

    def test_pixel_geometry_and_ssh_tunnel_args(self) -> None:
        cam = {"width": 320, "height": 224, "hfov_deg": 68.0}
        self.assertEqual(pixel_bearing_mrad(160.0, cam), 0)
        self.assertGreater(pixel_bearing_mrad(80.0, cam), 0)

        mgr = SshTunnelManager()
        args = mgr.build_ssh_args("192.168.137.2", user="root", local_port=8765, remote_port=8765, batch_mode=True)
        self.assertIn("-L", args)
        self.assertIn("127.0.0.1:8765:127.0.0.1:8765", args)
        self.assertIn("BatchMode=yes", args)
        self.assertEqual(args[-1], "root@192.168.137.2")

    def test_udp_discovery_and_local_ip_detection(self) -> None:
        ips = detect_local_ipv4s()
        for ip in ips:
            self.assertFalse(ip.startswith("127."))

        srv = MaixDebugServer(
            host="127.0.0.1",
            port=_find_free_port(),
            discovery_enabled=True,
            discovery_port=0,
        )
        self.assertTrue(srv.start())
        try:
            self.assertGreater(srv.bound_discovery_port, 0)
            self.assertIn(f":{srv.bound_port}", srv.display_address(refresh_interval_s=0.0))
            found = discover_maixcam_devices(
                timeout_s=0.6,
                discovery_port=srv.bound_discovery_port,
                target_hosts=["127.0.0.1"],
            )
            self.assertEqual(len(found), 1)
            self.assertEqual(found[0]["ip"], "127.0.0.1")
            self.assertEqual(found[0]["port"], srv.bound_port)
        finally:
            srv.stop()

    def test_calibrated_two_zone_near_rois_and_front_cyan_meta(self) -> None:
        cfg = RescueVisionConfig.load(REPO_ROOT / "maixcam" / "config.json")
        cfg.validate()
        drop_x, drop_y, drop_w, drop_h = cfg.near_drop_roi
        cor_x, cor_y, cor_w, cor_h = cfg.near_corral_roi
        # Front pre-push zone sits strictly above the white front bar; corral sits strictly below it.
        self.assertEqual(cfg.near_drop_roi, [24, 0, 256, 66])
        self.assertEqual(cfg.near_corral_roi, [30, 108, 236, 116])
        self.assertLess(drop_y + drop_h, cor_y)
        self.assertGreater(drop_w, 200)
        self.assertGreater(cor_w, 200)

        ui = TouchUIController(width=480, height=640)
        tel = Telemetry(status_flags=TEL_FLAG_CAMERA_NEAR | TEL_FLAG_CAMERA_SETTLED)
        blobs = [
            Blob("cyan", 120, 20, 40, 35, 1400, 1.0, from_yolo=True, score=0.88, in_corral=False),
            Blob("green", 110, 150, 64, 60, 3840, 1.0, from_yolo=True, score=0.86, in_corral=True),
        ]
        meta = serialize_frame_meta(
            uptime_ms=1000,
            fps=15.0,
            backend_tag="HYB",
            link_tag="USB",
            serial_device="/dev/ttyACM0",
            cfg=cfg,
            telemetry=tel,
            vision_state=VisionState(corral_green_cnt=1),
            blobs=blobs,
            ui=ui,
            light_mode="auto",
            light_on=True,
            light_available=True,
        )
        self.assertTrue(meta["blobs"][0]["in_drop"])
        self.assertFalse(meta["blobs"][1]["in_drop"])
        self.assertNotIn("est_dist_mm", meta["blobs"][0])
        self.assertNotIn("far_horizon_y", meta["camera"])
        self.assertNotIn("far_dist_k", meta["camera"])
        self.assertIn("target_bottom_y", meta["vision_state"])
        self.assertIn("home_bottom_y", meta["vision_state"])
        self.assertEqual(meta["vision_state"]["front_cyan_cnt"], 1)
        self.assertFalse(meta["vision_state"]["front_path_cyan_clear"])

    def test_pyqt6_gui_offscreen_smoke(self) -> None:
        if importlib.util.find_spec("PyQt6") is None:
            self.skipTest("PyQt6 not installed")
        with tempfile.TemporaryDirectory() as tmp:
            probe = f"""
import os, sys
from pathlib import Path
sys.path.insert(0, {str(REPO_ROOT)!r})
from PyQt6.QtWidgets import QApplication
from tools.maixcam_gui import MaixCamGuiWindow
from tools.maixcam_client import load_snapshot_bundle

app = QApplication([])
win = MaixCamGuiWindow(save_dir=Path({tmp!r}), auto_discover=False)
assert win.spn_remote_port.value() == 8765
assert win.spn_ssh_port.value() == 22
assert win._base_url() is None
win.edt_host.setText("192.168.43.88")
assert win._base_url() == "http://192.168.43.88:8765"
win.edt_host.setText("192.168.43.88:9000")
assert win._base_url() == "http://192.168.43.88:9000"
snap = {{
    "image_bytes": {_FAKE_JPEG!r},
    "meta": {{
        "fps": 22.5,
        "backend": "HYB",
        "link": {{"tag": "USB", "device": "/dev/ttyACM0"}},
        "light": {{"mode": "auto", "is_on": True, "available": True, "pin": "B3", "gpio": "GPIOB3"}},
        "camera": {{
            "width": 320, "height": 224, "hfov_deg": 68.0,
            "near_corral_roi": [30, 108, 236, 116], "near_sweep_roi": [232, 118, 64, 106],
            "near_drop_roi": [24, 0, 256, 66], "material_half_on_left_red": True, "material_half_on_left_blue": True,
        }},
        "telemetry": {{
            "uptime_ms": 12000, "match_elapsed_ms": 3400,
            "mission_state": 5, "mission_state_name": "INSPECT", "mission_sub_phase": 1,
            "mission_step_code": 19, "mission_step_name": "INSPECT_CONFIRM",
            "mission_step_func": "Step_Inspect_Corral [Sub 1]", "mission_step_desc": "吞块核验：连续 3 帧核验围框",
            "drive_action": 5, "drive_action_name": "SOFT_STOP", "step_progress": 2,
            "drop_repush_count": 0, "drop_recovery_mode": 0, "drop_recovery_mode_name": "NORMAL",
            "pitch_target_us": 1000,
            "team": 1, "team_name": "RED", "start_zone": 1,
            "run_mode_name": "BENCH", "config_locked": False, "camera_near": True,
            "camera_settled": True, "gate_closed": True, "gate_settled": True,
            "battery_v": 24.2, "battery_mv": 24200, "status_flags": 0x0100, "fault_flags": 0,
            "status_flag_names": ["CAMERA_NEAR", "VISION_FRESH"], "fault_flag_names": [],
        }},
        "vision_state": {{
            "frame_seq": 7, "camera_view_name": "NEAR", "target_type_name": "GREEN",
            "target_err_x_mrad": -45, "target_bottom_y": 168, "home_err_x_mrad": 0, "home_bottom_y": 0,
            "corral_green_cnt": 1, "corral_black_cnt": 0, "corral_orange_cnt": 0,
            "corral_cyan_cnt": 0, "corral_unknown_cnt": 0, "confidence": 92,
            "flags": 0x0010, "flag_names": ["CORRAL_SAFE"],
        }},
        "ui": {{"team_name": "RED", "start_zone": 1, "run_mode_name": "BENCH", "vision_mode": "hybrid"}},
        "blobs": [
            {{"index": 0, "label": "green", "x": 120, "y": 140, "w": 30, "h": 28, "cx": 135.0, "y2": 168, "from_yolo": True, "score": 0.92, "bearing_mrad": 92, "in_corral": True, "in_sweep": False}},
            {{"index": 1, "label": "red_zone", "x": 40, "y": 20, "w": 220, "h": 70, "cx": 150.0, "y2": 90, "from_yolo": True, "score": 0.96, "divider_x": 152.0, "bearing_mrad": 37}},
            {{"index": 2, "label": "blackbar", "x": 146, "y": 24, "w": 12, "h": 62, "cx": 152.0, "y2": 86, "from_yolo": True, "score": 0.82, "bearing_mrad": 30}},
        ],
    }},
}}
assert not hasattr(win, "spn_horizon")
assert not hasattr(win, "spn_dist_k")
assert not hasattr(win, "chk_cfg_motion")
assert not hasattr(win, "btn_vis_lab")
assert abs(win.spn_zone_sat_th.value() - 0.25) < 1e-6
assert win.tbl_blobs.columnCount() == 8
assert win.tbl_timeline.columnCount() == 8
win.apply_snapshot(snap)
assert win.tbl_blobs.rowCount() == 3
assert win.tbl_timeline.rowCount() == 1
assert "Step_Inspect_Corral" in win.lbl_step_main.text()
assert "1000" in win.lbl_step_detail.text()
win.clear_step_timeline()
assert win.tbl_timeline.rowCount() == 0
win.ingest_step_history([
    {{"seq": 1, "uptime_ms": 1000, "match_elapsed_ms": 500, "mission_state_name": "SEARCH", "mission_sub_phase": 0, "mission_step_code": 11, "mission_step_name": "SEARCH_SCAN", "mission_step_func": "Step_Search_Target", "mission_step_desc": "寻物：原地旋转扫描目标", "drive_action_name": "VELOCITY", "step_progress": 0, "drop_repush_count": 0, "drop_recovery_mode_name": "NORMAL", "fault_flags": 0, "vx_mm_s": 0, "omega_mrad_s": 950, "duration_ms": None}},
    {{"seq": 2, "uptime_ms": 2350, "match_elapsed_ms": 1850, "mission_state_name": "DROP_PUSH", "mission_sub_phase": 0, "mission_step_code": 33, "mission_step_name": "DROP_PRECHECK_BLOCKED", "mission_step_func": "Step_Drop_Open_And_Push [Sub 0]", "mission_step_desc": "冲坡复核：框前受阻计数（拟绕角）", "drive_action_name": "SOFT_STOP", "step_progress": 2, "drop_repush_count": 0, "drop_recovery_mode_name": "NORMAL", "fault_flags": 0, "vx_mm_s": 0, "omega_mrad_s": 0, "duration_ms": None}},
], latest_seq=2)
assert win.tbl_timeline.rowCount() == 2
assert "1350ms" in win.tbl_timeline.item(0, 7).text()
# Live snapshot while server step_history is active must not append a duplicate synthetic row.
win._handle_async_result("snapshot", True, snap)
assert win.tbl_timeline.rowCount() == 2
assert win.grp_prematch.isEnabled()
assert win.grp_bench.isEnabled()
saved = win.save_current_snapshot(silent=True)
assert saved is not None
assert (saved / "raw.jpg").exists() and (saved / "overlay.png").exists() and (saved / "meta.json").exists()
assert (saved / "overlay.png").read_bytes().startswith(b"\\x89PNG")
loaded = load_snapshot_bundle(saved)
assert len(loaded["meta"]["blobs"]) == 3

snap_far = dict(snap)
snap_far["meta"] = dict(
    snap["meta"],
    telemetry=dict(snap["meta"]["telemetry"], camera_near=False),
    ground_plan={{
        "mode": "detour_left",
        "raw_home_err_mrad": 30,
        "planned_home_err_mrad": 142,
        "entry_normal_deg": -15.0,
        "hard_clear": True,
        "soft_clear": True,
        "home_px": [150.0, 90.0],
        "standoff_px": [132.0, 130.0],
        "lookahead_px": [125.0, 152.0],
        "path_px": [[154.0, 220.0], [125.0, 152.0], [132.0, 130.0], [150.0, 90.0]],
        "obstacles": [
            {{
                "dx": 52.0, "dy": 0.0, "r_cm": 22.0, "kind": "cyan", "hard": True,
                "px": [151.0, 120.0],
                "edge_px": [[120.0, 118.0], [151.0, 102.0], [182.0, 118.0], [151.0, 145.0]],
            }},
            {{
                "dx": 65.0, "dy": -18.0, "r_cm": 18.0, "kind": "green", "hard": False,
                "px": [196.0, 100.0],
                "edge_px": [[175.0, 98.0], [196.0, 88.0], [218.0, 98.0], [196.0, 112.0]],
            }},
        ],
    }},
)
assert win.chk_ground_plan.isChecked()
win.apply_snapshot(snap_far)
qimg = win.canvas.render_overlay_qimage(scale=2)
assert not qimg.isNull() and qimg.width() == 640 and qimg.height() == 448
assert win.canvas.render_overlay_png_bytes().startswith(b"\\x89PNG")
assert win.chk_auto_record.isChecked()
assert win._video_dir.is_relative_to(Path({tmp!r}))
assert not win._recorder.is_recording
win.chk_ground_plan.setChecked(False)
assert win.canvas.render_overlay_png_bytes().startswith(b"\\x89PNG")
win.chk_ground_plan.setChecked(True)

snap["meta"]["telemetry"]["config_locked"] = True
win.apply_snapshot(snap)
assert not win.grp_prematch.isEnabled()
assert not win.grp_bench.isEnabled()
assert not win.grp_light.isEnabled()
assert not win.grp_cfg.isEnabled()
assert win._recorder.is_recording
win.close()
assert not win._recorder.is_recording
assert not win._rec_timer.isActive()
print("GUI_SMOKE_OK")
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
            self.assertIn("GUI_SMOKE_OK", res.stdout)

    def test_ip_detection_is_non_blocking_and_skips_dns_on_linux_and_when_locked(self) -> None:
        # 1. On Linux (fcntl present), getaddrinfo is never called even when no interface IP is found.
        class _FailSocket:
            def __enter__(self) -> "_FailSocket":
                return self

            def __exit__(self, *_args: object) -> None:
                return None

            def fileno(self) -> int:
                return 3

            def connect(self, _addr: object) -> None:
                raise OSError("network unreachable")

        with (
            patch.object(maix_debug_server, "fcntl", SimpleNamespace(ioctl=lambda *_a: (_ for _ in ()).throw(OSError()))),
            patch.object(maix_debug_server.socket, "socket", return_value=_FailSocket()),
            patch.object(
                maix_debug_server.socket,
                "getaddrinfo",
                side_effect=AssertionError("getaddrinfo must not be called on Linux"),
            ),
        ):
            self.assertEqual(detect_local_ipv4s(), [])

        # 2. On non-Linux, getaddrinfo is skipped once UDP route lookup already returned an IP.
        class _OkRouteSocket:
            def __enter__(self) -> "_OkRouteSocket":
                return self

            def __exit__(self, *_args: object) -> None:
                return None

            def connect(self, _addr: object) -> None:
                return None

            def getsockname(self) -> tuple[str, int]:
                return ("10.0.0.5", 12345)

        with (
            patch.object(maix_debug_server, "fcntl", None),
            patch.object(maix_debug_server.socket, "socket", return_value=_OkRouteSocket()),
            patch.object(
                maix_debug_server.socket,
                "getaddrinfo",
                side_effect=AssertionError("getaddrinfo must be skipped when route lookup found an IP"),
            ),
        ):
            self.assertEqual(detect_local_ipv4s(), ["10.0.0.5"])

        # 3. display_address() / local_ips() never block while background IP scan is stalled.
        gate = threading.Event()
        entered = threading.Event()
        calls = [0]

        def _slow_detect() -> list[str]:
            calls[0] += 1
            entered.set()
            gate.wait(timeout=2.0)
            return ["192.168.50.9"]

        srv = MaixDebugServer(host="127.0.0.1", port=0, discovery_enabled=False)
        with patch.object(maix_debug_server, "detect_local_ipv4s", side_effect=_slow_detect):
            t0 = time.monotonic()
            self.assertTrue(srv.start())
            try:
                self.assertTrue(entered.wait(timeout=1.0))
                addr_before = srv.display_address(refresh_interval_s=0.0)
                ips_before = srv.local_ips(refresh_interval_s=0.0)
                elapsed = time.monotonic() - t0
                self.assertLess(elapsed, 0.5)
                self.assertEqual(addr_before, f":{srv.bound_port}")
                self.assertEqual(ips_before, [])
                self.assertEqual(calls[0], 1)

                gate.set()
                deadline = time.monotonic() + 1.0
                while time.monotonic() < deadline and not srv.local_ips():
                    time.sleep(0.01)
                self.assertEqual(srv.local_ips(), ["192.168.50.9"])
                self.assertEqual(srv.display_address(), f"192.168.50.9:{srv.bound_port}")
            finally:
                gate.set()
                srv.stop()

        # 4. Locked server skips IP refresh on startup.
        locked_calls = [0]
        srv_locked = MaixDebugServer(host="127.0.0.1", port=0, discovery_enabled=False)
        srv_locked.set_config_locked(True)
        with patch.object(
            maix_debug_server,
            "detect_local_ipv4s",
            side_effect=lambda: locked_calls.__setitem__(0, locked_calls[0] + 1) or ["10.0.0.2"],
        ):
            self.assertTrue(srv_locked.start())
            try:
                time.sleep(0.08)
                self.assertEqual(locked_calls[0], 0)
            finally:
                srv_locked.stop()

    def test_config_updates_reject_bad_types_and_save_atomically(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            cfg_path = Path(tmpdir) / "config.json"
            cfg = RescueVisionConfig.load(REPO_ROOT / "maixcam" / "config.json")
            cfg.save(cfg_path)
            orig_bytes = cfg_path.read_bytes()
            orig_opp = cfg.opponent_near_y
            orig_side = cfg.material_half_on_left_red

            bad_payloads = [
                {"lab_thresholds": {"cyan": [44, 88, -46, -14, -40, -8]}},
                {"arena_floor_lab": [68, 100, -14, 14, -14, 14]},
                {"near_ramp_band_y": [95, 145]},
                {"enable_motion_stall_estimator": False},
                {"hybrid_lab_cyan_backup": True},
                {"zone_inside_sat_th": -0.05},
                {"zone_inside_sat_th": 1.05},
                {"zone_inside_sat_th": True},
                {"zone_inside_sat_th": "0.25"},
                {"zone_inside_sat_th": float("nan")},
                {"opponent_near_y": "abc"},
                {"opponent_near_y": True},
                {"opponent_near_y": 120.5},
                {"opponent_near_y": 999},
                {"half_match_margin_px": -1},
                {"material_half_on_left_red": "false"},
                {"material_half_on_left_blue": 0},
                {"fill_light_on_near": 1},
                {"near_drop_roi": [24.5, 0, 256, 66]},
                {"near_drop_roi": [True, 0, 10, 10]},
                {"near_drop_roi": ["24", "0", "10", "10"]},
                {"near_drop_roi": [0, 0, 10]},
                {"yolo_conf_th": True},
                {"yolo_conf_th": "0.5"},
                {"yolo_conf_th": float("nan")},
                {"yolo_blackbar_conf_th": 0.0},
                {"yolo_blackbar_conf_th": 1.1},
                {"yolo_blackbar_conf_th": True},
            ]
            for bad in bad_payloads:
                with self.subTest(bad=bad):
                    with self.assertRaises(ValueError):
                        apply_config_updates(cfg, bad, save_path=cfg_path)
            self.assertEqual(cfg_path.read_bytes(), orig_bytes)
            self.assertEqual(cfg.opponent_near_y, orig_opp)
            self.assertEqual(cfg.material_half_on_left_red, orig_side)

            applied_sat = apply_config_updates(cfg, {"zone_inside_sat_th": 0.0}, save_path=cfg_path)
            self.assertAlmostEqual(applied_sat["zone_inside_sat_th"], 0.0)
            self.assertAlmostEqual(RescueVisionConfig.load(cfg_path).zone_inside_sat_th, 0.0)

            applied_bb = apply_config_updates(cfg, {"yolo_blackbar_conf_th": 0.32, "zone_inside_sat_th": 0.28}, save_path=cfg_path)
            self.assertAlmostEqual(applied_bb["yolo_blackbar_conf_th"], 0.32)
            self.assertAlmostEqual(applied_bb["zone_inside_sat_th"], 0.28)
            reloaded = RescueVisionConfig.load(cfg_path)
            reloaded.validate()
            self.assertAlmostEqual(reloaded.yolo_blackbar_conf_th, 0.32)
            self.assertAlmostEqual(reloaded.zone_inside_sat_th, 0.28)

            # Failed atomic save leaves live config, existing file, and directory clean (no temp file).
            before_fail_bytes = cfg_path.read_bytes()
            before_fail_opp = cfg.opponent_near_y
            with patch("maixcam.config.os.replace", side_effect=OSError("disk full")):
                with self.assertRaises(OSError):
                    apply_config_updates(cfg, {"opponent_near_y": 160}, save_path=cfg_path)
            self.assertEqual(cfg.opponent_near_y, before_fail_opp)
            self.assertEqual(cfg_path.read_bytes(), before_fail_bytes)
            self.assertEqual(sorted(p.name for p in Path(tmpdir).iterdir()), ["config.json"])

            # Non-object JSON fails cleanly.
            non_obj_path = Path(tmpdir) / "non_obj.json"
            non_obj_path.write_text("[]", encoding="utf-8")
            with self.assertRaises(ValueError):
                RescueVisionConfig.load(non_obj_path)

            # Non-boolean save flag is rejected with HTTP 400; disk save OSError returns HTTP 500 without mutating cfg.
            cmd = PendingCommand(kind="config", payload={"updates": {"opponent_near_y": 150}, "save": "false"})
            ui = TouchUIController(width=480, height=640)
            dummy_light = SimpleNamespace(available=False, is_on=False, set_enabled=lambda _v: False)
            maix_main._apply_debug_command(
                cmd,
                ui=ui,
                telemetry=Telemetry(),
                cfg=cfg,
                cfg_file=cfg_path,
                light_mode="auto",
                fill_light=dummy_light,
                auto_light_desired=False,
            )
            self.assertEqual(cmd.status_code, 400)
            self.assertEqual(cfg.opponent_near_y, before_fail_opp)

            cmd_err = PendingCommand(kind="config", payload={"updates": {"opponent_near_y": 162}, "save": True})
            with patch("maixcam.config.os.replace", side_effect=OSError("disk full")):
                maix_main._apply_debug_command(
                    cmd_err,
                    ui=ui,
                    telemetry=Telemetry(),
                    cfg=cfg,
                    cfg_file=cfg_path,
                    light_mode="auto",
                    fill_light=dummy_light,
                    auto_light_desired=False,
                )
            cmd_z0 = PendingCommand(kind="control", payload={"action": "set_zone", "zone": 0})
            maix_main._apply_debug_command(
                cmd_z0,
                ui=ui,
                telemetry=Telemetry(),
                cfg=cfg,
                cfg_file=cfg_path,
                light_mode="auto",
                fill_light=dummy_light,
                auto_light_desired=False,
            )
            self.assertEqual(cmd_z0.status_code, 200)
            self.assertEqual(ui.config.start_zone, 0)
            for bad_z in (True, 1.5, 5, -1, None):
                cmd_zb = PendingCommand(kind="control", payload={"action": "set_zone", "zone": bad_z})
                maix_main._apply_debug_command(
                    cmd_zb,
                    ui=ui,
                    telemetry=Telemetry(),
                    cfg=cfg,
                    cfg_file=cfg_path,
                    light_mode="auto",
                    fill_light=dummy_light,
                    auto_light_desired=False,
                )
                self.assertEqual(cmd_zb.status_code, 400)

            self.assertEqual(cmd_err.status_code, 500)
            self.assertEqual(cfg.opponent_near_y, before_fail_opp)

    def test_blackbox_20hz_ring_vision_trigger_and_event_snapshots(self) -> None:
        srv = MaixDebugServer(host="127.0.0.1", port=_find_free_port(), discovery_enabled=False)
        self.assertTrue(srv.start())
        try:
            client = MaixDebugClient(f"http://127.0.0.1:{srv.bound_port}", timeout_s=2.0)

            class _FakeProc:
                last_ground_plan = {"mode": "detour_left", "raw_home_err_mrad": -125}

            vis_far = VisionState(
                frame_seq=41,
                camera_view=1,
                flags=VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED,
                home_err_x_mrad=110,
                home_bottom_y=152,
                target_err_x_mrad=-20,
                target_bottom_y=118,
                corral_green_cnt=1,
                corral_cyan_cnt=0,
            )
            srv.observe_vision_summary(vis_far, processor=_FakeProc())

            tel1 = Telemetry(
                uptime_ms=1000,
                match_elapsed_ms=500,
                mission_state=9,
                status_flags=TEL_FLAG_CONFIG_LOCKED,
                yaw_cdeg=-1234,
                vx_mm_s=130,
                omega_mrad_s=-42,
                mission_step_code=29,
                pitch_target_us=1310,
                cmd_vx_mm_s=150,
                cmd_omega_mrad_s=-55,
                imu_yaw_rate_mrad_s=-48,
                max_motor_torque_mNm=840,
                stall_counter_ms=120,
            )
            tel2 = Telemetry(
                uptime_ms=1050,
                match_elapsed_ms=550,
                mission_state=6,
                status_flags=TEL_FLAG_CONFIG_LOCKED,
                yaw_cdeg=-1250,
                vx_mm_s=-20,
                omega_mrad_s=10,
                mission_step_code=20,
                pitch_target_us=1000,
                cmd_vx_mm_s=-260,
                cmd_omega_mrad_s=0,
                imu_yaw_rate_mrad_s=8,
                max_motor_torque_mNm=1120,
                stall_counter_ms=450,
            )
            srv.observe_telemetry(tel1)
            srv.observe_telemetry(tel2)

            # Default get_status omits 20Hz samples to stay light; explicit since_tel_seq returns full batch.
            st_light = client.get_status(since_seq=0)
            self.assertEqual(st_light["telemetry_samples"], [])
            self.assertEqual(st_light["telemetry_seq"], 2)
            self.assertEqual(len(st_light["step_history"]), 2)
            last_step = st_light["step_history"][-1]
            self.assertEqual(last_step["cmd_vx_mm_s"], -260)
            self.assertEqual(last_step["max_motor_torque_mNm"], 1120)
            self.assertEqual(last_step["stall_counter_ms"], 450)
            self.assertEqual(last_step["vis_seq"], 41)
            self.assertEqual(last_step["raw_home_err_mrad"], -125)
            self.assertEqual(last_step["home_err_mrad"], 110)
            self.assertEqual(last_step["plan_mode"], "detour_left")
            self.assertEqual(last_step["corral_g"], 1)

            st_batch = client.get_status(since_seq=2, since_tel_seq=0)
            self.assertEqual(len(st_batch["telemetry_samples"]), 2)
            self.assertEqual(st_batch["telemetry_samples"][0]["imu_yaw_rate_mrad_s"], -48)
            self.assertEqual(st_batch["telemetry_samples"][1]["stall_counter_ms"], 450)
            st_delta = client.get_status(since_seq=2, since_tel_seq=2)
            self.assertEqual(st_delta["telemetry_samples"], [])

            # Event raw-JPEG ring captures anomaly with per-reason 1.5s cooldown & zero disk I/O.
            class _FakeEvtImg:
                def __init__(self) -> None:
                    self.to_jpeg_calls = 0

                def to_jpeg(self, quality: int = 80) -> bytes:
                    _ = quality
                    self.to_jpeg_calls += 1
                    return _FAKE_JPEG

            fake_img = _FakeEvtImg()
            vis_cyan = VisionState(frame_seq=42, camera_view=2, corral_cyan_cnt=1, corral_green_cnt=1)
            s1 = srv.capture_event_snapshot_if_needed(
                fake_img, telemetry=tel2, vision_state=vis_cyan, processor=_FakeProc(), now_monotonic=10.0
            )
            self.assertEqual(s1, 1)
            self.assertEqual(fake_img.to_jpeg_calls, 1)
            # Immediate repeat within 1.5 s cooldown is suppressed!
            s2 = srv.capture_event_snapshot_if_needed(
                fake_img, telemetry=tel2, vision_state=vis_cyan, processor=_FakeProc(), now_monotonic=10.4
            )
            self.assertIsNone(s2)
            self.assertEqual(fake_img.to_jpeg_calls, 1)
            # After cooldown elapses, captures again.
            s3 = srv.capture_event_snapshot_if_needed(
                fake_img, telemetry=tel2, vision_state=vis_cyan, processor=_FakeProc(), now_monotonic=12.0
            )
            self.assertEqual(s3, 2)
            self.assertEqual(fake_img.to_jpeg_calls, 2)

            ev_resp = client.get_event_snapshots(since_event_seq=0, limit=4)
            self.assertTrue(ev_resp["ok"])
            self.assertEqual(ev_resp["event_snap_seq"], 2)
            self.assertEqual(len(ev_resp["events"]), 2)
            self.assertEqual(ev_resp["events"][0]["reason"], "corral_cyan")
            self.assertEqual(ev_resp["events"][0]["image_bytes"], _FAKE_JPEG)
            self.assertEqual(ev_resp["events"][0]["vision"]["corral_c"], 1)
            ev_delta = client.get_event_snapshots(since_event_seq=2, limit=4)
            self.assertEqual(ev_delta["events"], [])
        finally:
            srv.stop()


if __name__ == "__main__":
    unittest.main()
