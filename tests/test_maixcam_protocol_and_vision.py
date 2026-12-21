"""Unit tests for MaixCAM protocol (including C++ interop), vision rules, motion estimator, and touch UI."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from maixcam import main as maix_main
from maixcam.config import RescueVisionConfig
from maixcam.protocol import (
    CAMERA_VIEW_FAR,
    CAMERA_VIEW_NEAR,
    CAMERA_VIEW_TRANSITION,
    MISSION_DROP_BACKOUT_VERIFY,
    MISSION_DROP_OPEN_AND_PUSH,
    MISSION_INSPECT_CORRAL,
    MISSION_SEARCH_TARGET,
    MODE_BENCH_STRAIGHT,
    MODE_COMPETITION,
    PROTO_VERSION,
    RescueProtocolParser,
    TARGET_GREEN_MATERIAL,
    TARGET_ORANGE_CASUALTY,
    TEAM_BLUE,
    TEAM_RED,
    TEL_FLAG_CAMERA_NEAR,
    TEL_FLAG_CAMERA_SETTLED,
    TEL_FLAG_CONFIG_LOCKED,
    TEL_FLAG_DROP_PUSHING,
    TEL_FLAG_GATE_CLOSED,
    TEL_FLAG_GATE_SETTLED,
    TEL_FLAG_PRE_MATCH_GEN_SHIFT,
    TEL_FLAG_SETTLE_GEN_SHIFT,
    Telemetry,
    VIS_FLAG_CORRAL_SAFE,
    VIS_FLAG_DROP_BASELINE_READY,
    VIS_FLAG_DROP_CONFIRMED,
    VIS_FLAG_DROP_PATH_CLEAR,
    VIS_FLAG_GATE_OPEN_SETTLED_ACK,
    VIS_FLAG_HOME_HALF_MATCH,
    VIS_FLAG_HOME_VALID,
    VIS_FLAG_MOTION_STALLED,
    VIS_FLAG_OPPONENT_NEAR,
    VIS_FLAG_OPPONENT_ZONE_NEAR,
    VIS_FLAG_PRE_MATCH_GEN_MASK,
    VIS_FLAG_PRE_MATCH_GEN_SHIFT,
    VIS_FLAG_REAR_CLEAR,
    VIS_FLAG_SETTLE_GEN_MASK,
    VIS_FLAG_SETTLE_GEN_SHIFT,
    VIS_FLAG_SWEEP_CLEAR,
    VIS_FLAG_TARGET_VALID,
    VisionState,
    crc16_ccitt,
    decode_telemetry,
    decode_vision_state,
    encode_telemetry,
    encode_vision_state,
)
from maixcam.ui import TouchUIController
from maixcam.vision import Blob, RescueVisionProcessor
from maixcam.yolo import HybridVisionExtractor, MaixYoloAdapter


class _FakeRgbCrop:
    def __init__(self, data: bytes) -> None:
        self._data = data

    def to_bytes(self) -> bytes:
        return self._data


class _FakeRgbImage:
    """Minimal RGB888 image mock implementing crop().to_bytes() and resize() for desktop tests."""

    def __init__(self, width: int, height: int, fill_rgb: tuple[int, int, int] = (200, 200, 200), tag: str = "") -> None:
        self.width = width
        self.height = height
        self.tag = tag
        r, g, b = fill_rgb
        self._buf = bytearray(bytes((r, g, b)) * (width * height))

    def fill_rect(self, x: int, y: int, w: int, h: int, rgb: tuple[int, int, int]) -> None:
        x1 = max(0, x)
        y1 = max(0, y)
        x2 = min(self.width, x + w)
        y2 = min(self.height, y + h)
        if x2 <= x1 or y2 <= y1:
            return
        row_bytes = bytes(rgb) * (x2 - x1)
        row_len = len(row_bytes)
        stride = self.width * 3
        for yy in range(y1, y2):
            off = yy * stride + x1 * 3
            self._buf[off : off + row_len] = row_bytes

    def crop(self, x: int, y: int, w: int, h: int) -> _FakeRgbCrop:
        if x < 0 or y < 0 or w <= 0 or h <= 0 or x + w > self.width or y + h > self.height:
            raise ValueError(f"crop out of bounds: {(x, y, w, h)} vs {(self.width, self.height)}")
        out = bytearray(w * h * 3)
        src_stride = self.width * 3
        dst_stride = w * 3
        for dy in range(h):
            s_off = (y + dy) * src_stride + x * 3
            d_off = dy * dst_stride
            out[d_off : d_off + dst_stride] = self._buf[s_off : s_off + dst_stride]
        return _FakeRgbCrop(bytes(out))

    def resize(self, *_args, **_kwargs) -> "_FakeRgbImage":
        return self


class MaixcamProtocolTest(unittest.TestCase):
    def test_stream_corruption_and_split_resync(self) -> None:
        parser = RescueProtocolParser()
        tel = Telemetry(
            uptime_ms=123456,
            match_elapsed_ms=45678,
            mission_state=5,
            team=TEAM_BLUE,
            start_zone=3,
            run_mode=MODE_COMPETITION,
            status_flags=TEL_FLAG_CONFIG_LOCKED,
            fault_flags=0,
            battery_mv=24150,
            yaw_cdeg=-1234,
            vx_mm_s=-85,
            omega_mrad_s=420,
            delivered_green=2,
            delivered_black=1,
            delivered_orange=1,
            max_materials_per_trip=2,
            mission_sub_phase=1,
            mission_step_code=19,
            drive_action=5,
            step_progress=2,
            drop_repush_count=1,
            drop_recovery_mode=1,
            pitch_target_us=1000,
            cmd_vx_mm_s=-95,
            cmd_omega_mrad_s=500,
            imu_yaw_rate_mrad_s=465,
            max_motor_torque_mNm=980,
            stall_counter_ms=245,
        )
        valid = encode_telemetry(77, tel)
        bad = bytearray(valid)
        bad[-1] ^= 0x55
        stream = bytes((0x00, 0xAA, 0xAA, 0x55, PROTO_VERSION, 0x81, 0x00, 0x04, 0x12, 0x34)) + bytes(bad) + valid

        frames = []
        for idx in range(0, len(stream), 3):
            frames.extend(parser.feed(stream[idx : idx + 3]))

        self.assertEqual(len(frames), 1)
        self.assertGreaterEqual(parser.bad_crc_frames, 1)
        decoded = decode_telemetry(frames[0])
        self.assertEqual(decoded, tel)

        # 36-byte step-only payload prefix decodes cleanly with zeroed chassis diag fields.
        step_frame = type(frames[0])(msg_type=frames[0].msg_type, seq=frames[0].seq, payload=frames[0].payload[:36])
        decoded_step = decode_telemetry(step_frame)
        self.assertIsNotNone(decoded_step)
        assert decoded_step is not None
        self.assertEqual(decoded_step.mission_step_code, 19)
        self.assertEqual(decoded_step.pitch_target_us, 1000)
        self.assertEqual(decoded_step.cmd_vx_mm_s, 0)
        self.assertEqual(decoded_step.max_motor_torque_mNm, 0)
        self.assertEqual(decoded_step.stall_counter_ms, 0)

        # Legacy 28-byte telemetry payload prefix still decodes cleanly with zero defaults.
        legacy_frame = type(frames[0])(msg_type=frames[0].msg_type, seq=frames[0].seq, payload=frames[0].payload[:28])
        decoded_legacy = decode_telemetry(legacy_frame)
        self.assertIsNotNone(decoded_legacy)
        assert decoded_legacy is not None
        self.assertEqual(decoded_legacy.uptime_ms, 123456)
        self.assertEqual(decoded_legacy.mission_step_code, 0)
        self.assertEqual(decoded_legacy.pitch_target_us, 0)
        self.assertEqual(decoded_legacy.stall_counter_ms, 0)

    def test_cross_language_cpp_python_frame_compatibility(self) -> None:
        if shutil.which("g++") is None:
            self.skipTest("g++ not available for C++ protocol interop probe")
        out_dir = REPO_ROOT / "build/native-tests"
        out_dir.mkdir(parents=True, exist_ok=True)
        probe_cpp = out_dir / "proto_interop_probe.cpp"
        probe_exe = out_dir / ("proto_interop_probe.exe" if os.name == "nt" else "proto_interop_probe")
        probe_cpp.write_text(
            r'''
#include "1_Middleware/Protocol/rescue_protocol.h"
#include <cstdio>
#include <cstdint>

static void PrintHex(const uint8_t *buf, size_t n) {
    for (size_t i = 0; i < n; ++i) std::printf("%02x", buf[i]);
    std::printf("\n");
}

int main() {
    uint8_t buf[RESCUE_PROTO_MAX_FRAME];
    Struct_Vision_State vis{};
    vis.frame_seq = 513;
    vis.camera_view = CAMERA_VIEW_NEAR;
    vis.target_type = TARGET_ORANGE_CASUALTY;
    vis.flags = VIS_FLAG_TARGET_VALID | VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR;
    vis.target_err_x_mrad = -245;
    vis.target_bottom_y = 212;
    vis.home_err_x_mrad = 180;
    vis.home_bottom_y = 198;
    vis.corral_green_cnt = 1;
    vis.corral_black_cnt = 2;
    vis.corral_orange_cnt = 0;
    vis.corral_cyan_cnt = 0;
    vis.corral_unknown_cnt = 0;
    vis.confidence = 94;
    PrintHex(buf, Rescue_Encode_Vision_State(19, vis, buf, sizeof(buf)));

    Struct_Rescue_Telemetry tel{};
    tel.uptime_ms = 987654;
    tel.match_elapsed_ms = 12345;
    tel.mission_state = 9;
    tel.team = RESCUE_TEAM_RED;
    tel.start_zone = 4;
    tel.run_mode = RESCUE_MODE_COMPETITION;
    tel.status_flags = TEL_FLAG_CONFIG_LOCKED | TEL_FLAG_FIRST_GREEN_UNLOCKED | TEL_FLAG_CARRYING_CASUALTY;
    tel.fault_flags = 0;
    tel.battery_mv = 23980;
    tel.yaw_cdeg = -9050;
    tel.vx_mm_s = 115;
    tel.omega_mrad_s = -330;
    tel.delivered_green = 3;
    tel.delivered_black = 1;
    tel.delivered_orange = 2;
    tel.max_materials_per_trip = 3;
    tel.mission_sub_phase = 4;
    tel.mission_step_code = MISSION_STEP_ESCAPE_DETOUR_ARC;
    tel.drive_action = 2;
    tel.step_progress = 1;
    tel.drop_repush_count = 2;
    tel.drop_recovery_mode = 2;
    tel.pitch_target_us = 1310;
    tel.cmd_vx_mm_s = 140;
    tel.cmd_omega_mrad_s = -500;
    tel.imu_yaw_rate_mrad_s = -472;
    tel.max_motor_torque_mNm = 1120;
    tel.stall_counter_ms = 615;
    PrintHex(buf, Rescue_Encode_Telemetry(88, tel, buf, sizeof(buf)));
    return 0;
}
''',
            encoding="utf-8",
        )
        cmd = [
            "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
            "-I", str(REPO_ROOT / "User_File"),
            str(probe_cpp),
            str(REPO_ROOT / "User_File/1_Middleware/Protocol/rescue_protocol.cpp"),
            "-o", str(probe_exe),
        ]
        if os.name == "nt":
            cmd.append("-static")
        subprocess.run(cmd, check=True)
        lines = subprocess.check_output([str(probe_exe)], text=True).strip().splitlines()
        self.assertEqual(len(lines), 2)

        cpp_vis_bytes = bytes.fromhex(lines[0])
        cpp_tel_bytes = bytes.fromhex(lines[1])

        py_vis_bytes = encode_vision_state(
            19,
            VisionState(
                frame_seq=513,
                camera_view=CAMERA_VIEW_NEAR,
                target_type=TARGET_ORANGE_CASUALTY,
                flags=VIS_FLAG_TARGET_VALID | VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR,
                target_err_x_mrad=-245,
                target_bottom_y=212,
                home_err_x_mrad=180,
                home_bottom_y=198,
                corral_green_cnt=1,
                corral_black_cnt=2,
                corral_orange_cnt=0,
                corral_cyan_cnt=0,
                corral_unknown_cnt=0,
                confidence=94,
            ),
        )
        py_tel_bytes = encode_telemetry(
            88,
            Telemetry(
                uptime_ms=987654,
                match_elapsed_ms=12345,
                mission_state=9,
                team=TEAM_RED,
                start_zone=4,
                run_mode=MODE_COMPETITION,
                status_flags=TEL_FLAG_CONFIG_LOCKED | (1 << 5) | (1 << 12),
                fault_flags=0,
                battery_mv=23980,
                yaw_cdeg=-9050,
                vx_mm_s=115,
                omega_mrad_s=-330,
                delivered_green=3,
                delivered_black=1,
                delivered_orange=2,
                max_materials_per_trip=3,
                mission_sub_phase=4,
                mission_step_code=47,
                drive_action=2,
                step_progress=1,
                drop_repush_count=2,
                drop_recovery_mode=2,
                pitch_target_us=1310,
                cmd_vx_mm_s=140,
                cmd_omega_mrad_s=-500,
                imu_yaw_rate_mrad_s=-472,
                max_motor_torque_mNm=1120,
                stall_counter_ms=615,
            ),
        )
        self.assertEqual(cpp_vis_bytes, py_vis_bytes)
        self.assertEqual(cpp_tel_bytes, py_tel_bytes)

        parser = RescueProtocolParser()
        decoded_frames = parser.feed(cpp_vis_bytes + cpp_tel_bytes)
        self.assertEqual(len(decoded_frames), 2)
        self.assertEqual(decode_vision_state(decoded_frames[0]).target_err_x_mrad, -245)
        self.assertEqual(decode_vision_state(decoded_frames[0]).target_bottom_y, 212)
        self.assertEqual(decode_vision_state(decoded_frames[0]).home_bottom_y, 198)
        dec_tel = decode_telemetry(decoded_frames[1])
        self.assertEqual(dec_tel.yaw_cdeg, -9050)
        self.assertEqual(dec_tel.cmd_vx_mm_s, 140)
        self.assertEqual(dec_tel.cmd_omega_mrad_s, -500)
        self.assertEqual(dec_tel.imu_yaw_rate_mrad_s, -472)
        self.assertEqual(dec_tel.max_motor_torque_mNm, 1120)
        self.assertEqual(dec_tel.stall_counter_ms, 615)

        # Legacy v1 (0x01) frame carrying valid CRC16 must be rejected so mm/pixel frames never mix.
        legacy = bytearray(py_vis_bytes)
        legacy[2] = 0x01
        legacy_crc = crc16_ccitt(bytes(legacy[2:-2]))
        legacy[-2] = legacy_crc & 0xFF
        legacy[-1] = (legacy_crc >> 8) & 0xFF
        self.assertEqual(parser.feed(bytes(legacy)), [])


class MaixcamVisionAndUITest(unittest.TestCase):
    def setUp(self) -> None:
        self.cfg = RescueVisionConfig()
        self.proc = RescueVisionProcessor(self.cfg)

    def test_geometry_validation_checks_bottom_y_bounds_and_ignores_legacy_keys(self) -> None:
        import json as _json
        import tempfile as _tempfile

        self.cfg.validate()
        with _tempfile.TemporaryDirectory() as tmp:
            legacy_path = Path(tmp) / "legacy_config.json"
            legacy_path.write_text(
                _json.dumps(
                    {
                        "far_horizon_y": 40,
                        "far_dist_k": 34000.0,
                        "far_lane_roi": [88, 145, 144, 79],
                        "far_lane_min_pixels": 600,
                        "lab_thresholds": {"green": [30, 82, -60, -18, 12, 55]},
                        "arena_floor_lab": [68, 100, -14, 14, -14, 14],
                        "vision_backend": "hybrid",
                        "near_ramp_band_y": [95, 145],
                        "enable_motion_stall_estimator": False,
                        "yolo_use_lab_surfaces": False,
                        "hybrid_lab_cyan_backup": True,
                        "hybrid_lab_unknown_backup": False,
                        "min_block_pixels": 90,
                        "frame_height": 224,
                    }
                ),
                encoding="utf-8",
            )
            loaded = RescueVisionConfig.load(legacy_path)
            loaded.validate()
            for removed_key in (
                "far_horizon_y",
                "far_dist_k",
                "far_lane_roi",
                "far_lane_min_pixels",
                "lab_thresholds",
                "arena_floor_lab",
                "vision_backend",
                "near_ramp_band_y",
                "enable_motion_stall_estimator",
                "yolo_use_lab_surfaces",
                "hybrid_lab_cyan_backup",
                "hybrid_lab_unknown_backup",
                "min_block_pixels",
            ):
                self.assertFalse(hasattr(loaded, removed_key), msg=removed_key)

        for ok_sat in (0.0, 0.25, 1.0):
            RescueVisionConfig(zone_inside_sat_th=ok_sat).validate()
        for bad_sat in (-0.01, 1.01, True, float("nan")):
            with self.assertRaises(ValueError):
                RescueVisionConfig(zone_inside_sat_th=bad_sat).validate()  # type: ignore[arg-type]

        short_cfg = RescueVisionConfig(
            frame_width=320,
            frame_height=200,
            near_corral_roi=[30, 100, 100, 80],
            near_sweep_roi=[200, 100, 50, 80],
            near_drop_roi=[24, 0, 100, 60],
        )
        with self.assertRaises(ValueError):
            short_cfg.validate()
        with self.assertRaises(ValueError):
            self.cfg.validate(target_capture_bottom_y=0)

        st_edge = self.proc.process(
            [Blob("green", 150, 200, 20, 60, 1200)],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_RED,
            first_green_unlocked=False,
        )
        self.assertEqual(st_edge.target_bottom_y, self.cfg.frame_height)

    def test_far_view_first_green_priority_and_rear_clear_defaults_false(self) -> None:
        blobs = [
            Blob("cyan", 145, 130, 20, 20, 350),
            Blob("orange", 130, 120, 30, 20, 500),
            Blob("black", 180, 125, 22, 22, 320, density=0.65),
            Blob("green", 80, 110, 22, 22, 420),
        ]
        st1 = self.proc.process(blobs, camera_near_cmd=False, camera_settled=True, team=TEAM_RED, first_green_unlocked=False)
        self.assertEqual(st1.camera_view, CAMERA_VIEW_FAR)
        self.assertTrue(st1.flags & VIS_FLAG_TARGET_VALID)
        self.assertEqual(st1.target_type, TARGET_GREEN_MATERIAL)
        self.assertEqual(st1.target_bottom_y, 132)
        self.assertGreater(st1.target_err_x_mrad, 0)
        self.assertFalse(st1.flags & VIS_FLAG_REAR_CLEAR)

        st2 = self.proc.process(blobs, camera_near_cmd=False, camera_settled=True, team=TEAM_RED, first_green_unlocked=True)
        self.assertEqual(st2.target_type, TARGET_ORANGE_CASUALTY)

        st_tr = self.proc.process(blobs, camera_near_cmd=True, camera_settled=False, team=TEAM_RED, first_green_unlocked=True)
        self.assertEqual(st_tr.camera_view, CAMERA_VIEW_TRANSITION)

    def test_far_view_ignores_blocks_inside_safe_zones_and_ramps(self) -> None:
        own_zone = Blob("red_zone", 40, 40, 120, 60, 6000, from_yolo=True, score=0.95)
        opp_zone = Blob("blue_zone", 190, 40, 110, 60, 5500, from_yolo=True, score=0.93)
        ramp = Blob("purple_ramp", 40, 100, 120, 18, 1800)

        # Blocks sitting inside own zone, opponent zone, or purple ramp must all be skipped.
        only_delivered = [
            own_zone,
            opp_zone,
            ramp,
            Blob("orange", 85, 55, 24, 24, 500),   # bottom-center (97, 79) inside own_zone
            Blob("green", 230, 55, 24, 24, 500),   # bottom-center (242, 79) inside opp_zone
            Blob("black", 85, 90, 22, 22, 420),    # bottom-center (96, 112) on ramp
        ]
        st_none = self.proc.process(
            only_delivered, camera_near_cmd=False, camera_settled=True, team=TEAM_RED, first_green_unlocked=True
        )
        self.assertFalse(st_none.flags & VIS_FLAG_TARGET_VALID)

        # With a floor green block present, skip higher-priority orange inside own zone and pick floor green.
        floor_green = Blob("green", 145, 140, 24, 24, 500)
        st_floor = self.proc.process(
            only_delivered + [floor_green],
            camera_near_cmd=False, camera_settled=True, team=TEAM_RED, first_green_unlocked=True,
        )
        self.assertTrue(st_floor.flags & VIS_FLAG_TARGET_VALID)
        self.assertEqual(st_floor.target_type, TARGET_GREEN_MATERIAL)

        # A block standing on the floor right in front of the ramp whose top overlaps the ramp
        # (y=110 < ramp.y2=118) but whose ground-contact bottom y2=134 is below the ramp MUST stay selectable.
        front_floor_green = Blob("green", 85, 110, 24, 24, 500)
        st_front = self.proc.process(
            [own_zone, ramp, front_floor_green],
            camera_near_cmd=False, camera_settled=True, team=TEAM_RED, first_green_unlocked=False,
        )
        self.assertTrue(st_front.flags & VIS_FLAG_TARGET_VALID)
        self.assertEqual(st_front.target_type, TARGET_GREEN_MATERIAL)

        # Tiny red noise below zone pixel threshold must NOT mask a valid floor block.
        tiny_noise = Blob("red_zone", 140, 135, 10, 10, 80, from_yolo=True)
        st_noise = self.proc.process(
            [tiny_noise, floor_green],
            camera_near_cmd=False, camera_settled=True, team=TEAM_RED, first_green_unlocked=False,
        )
        self.assertTrue(st_noise.flags & VIS_FLAG_TARGET_VALID)
        self.assertEqual(st_noise.target_type, TARGET_GREEN_MATERIAL)

    def test_fail_closed_oversized_cyan_and_unknown_in_near_corral(self) -> None:
        big_cyan = [Blob("cyan", 120, 130, 110, 100, 10000)]
        st_cyan = self.proc.process(big_cyan, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False)
        self.assertEqual(st_cyan.corral_cyan_cnt, 1)
        self.assertFalse(st_cyan.flags & VIS_FLAG_CORRAL_SAFE)

        oversized_green = [Blob("green", 80, 100, 160, 160, 25600)]  # > yolo_max_box_pixels=24000
        st_unk = self.proc.process(oversized_green, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False)
        self.assertEqual(st_unk.corral_unknown_cnt, 1)
        self.assertFalse(st_unk.flags & VIS_FLAG_CORRAL_SAFE)

        sweep_hazard = [Blob("green", 140, 150, 24, 24, 500), Blob("cyan", 240, 140, 24, 24, 500)]
        st_sw = self.proc.process(sweep_hazard, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False)
        self.assertTrue(st_sw.flags & VIS_FLAG_CORRAL_SAFE)
        self.assertFalse(st_sw.flags & VIS_FLAG_SWEEP_CLEAR)

    def test_near_drop_path_clear_and_blocker_bearing_without_legacy_baseline(self) -> None:
        proc = RescueVisionProcessor(self.cfg)
        drop_kw = dict(
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED,
            first_green_unlocked=True, max_materials_per_trip=2,
            mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_settled=True,
        )
        home = Blob("red_zone", 100, 20, 220, 60, 13200)
        ramp = Blob("purple_ramp", 100, 80, 220, 22, 4840)
        green = Blob("green", 140, 135, 24, 24, 500)
        black = Blob("black", 170, 150, 24, 24, 480, density=0.83)
        pre = [home, ramp, green, black]

        st_closed = proc.process(pre, gate_closed=True, **drop_kw)
        self.assertTrue(st_closed.flags & VIS_FLAG_DROP_PATH_CLEAR)
        self.assertEqual(st_closed.target_err_x_mrad, 0)
        self.assertFalse(
            st_closed.flags
            & (VIS_FLAG_DROP_BASELINE_READY | VIS_FLAG_GATE_OPEN_SETTLED_ACK | VIS_FLAG_DROP_CONFIRMED)
        )

        st_open = proc.process(pre, gate_closed=False, **drop_kw)
        self.assertTrue(st_open.flags & VIS_FLAG_DROP_PATH_CLEAR)
        self.assertFalse(
            st_open.flags
            & (VIS_FLAG_DROP_BASELINE_READY | VIS_FLAG_GATE_OPEN_SETTLED_ACK | VIS_FLAG_DROP_CONFIRMED)
        )

        st_haz_left = proc.process(
            pre + [Blob("cyan", 90, 82, 20, 20, 400)], gate_closed=True, **drop_kw
        )
        self.assertFalse(st_haz_left.flags & VIS_FLAG_DROP_PATH_CLEAR)
        self.assertGreater(st_haz_left.target_err_x_mrad, 0)

        st_haz_right = proc.process(
            pre + [Blob("cyan", 210, 82, 20, 20, 400)], gate_closed=False, drop_pushing=True, **drop_kw
        )
        self.assertFalse(st_haz_right.flags & VIS_FLAG_DROP_PATH_CLEAR)
        self.assertLess(st_haz_right.target_err_x_mrad, 0)

        # NEAR-view DROP_BACKOUT_VERIFY never emits legacy NEAR VIS_FLAG_DROP_CONFIRMED (only FAR does).
        st_near_backout = proc.process(
            [home, ramp, Blob("green", 120, 40, 24, 24, 500)],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY, gate_closed=False, gate_settled=True,
        )
        self.assertFalse(st_near_backout.flags & VIS_FLAG_DROP_CONFIRMED)

    def test_near_drop_path_clear_without_home_or_ramp_blocks_front_cyan(self) -> None:
        cfg = RescueVisionConfig(
            frame_width=320,
            frame_height=224,
            near_corral_roi=[30, 80, 236, 144],
            near_drop_roi=[24, 0, 256, 72],
        )
        proc = RescueVisionProcessor(cfg)
        green_in_corral = Blob("green", 110, 140, 60, 60, 3600, from_yolo=True, score=0.9)

        # Even when home zone and purple ramp are clipped off the top edge in NEAR view,
        # clean front-of-gate area keeps VIS_FLAG_DROP_PATH_CLEAR=True.
        st_clear = proc.process(
            [green_in_corral], True, True, TEAM_BLUE, False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_closed=True, gate_settled=True,
        )
        self.assertTrue(st_clear.flags & VIS_FLAG_DROP_PATH_CLEAR)
        self.assertEqual(st_clear.corral_green_cnt, 1)

        # Unknown speck in front does NOT false-block DROP_PATH_CLEAR (only cyan & conflicting blocks do).
        unk_front = Blob("unknown", 130, 20, 18, 18, 324)
        st_unk = proc.process(
            [green_in_corral, unk_front], True, True, TEAM_BLUE, False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_closed=True, gate_settled=True,
        )
        self.assertTrue(st_unk.flags & VIS_FLAG_DROP_PATH_CLEAR)

        # Cyan hazard in near_drop_roi (front of gate) strictly blocks VIS_FLAG_DROP_PATH_CLEAR even without home/ramp.
        cyan_front = Blob("cyan", 130, 18, 40, 40, 1600, from_yolo=True, score=0.85)
        st_cyan = proc.process(
            [green_in_corral, cyan_front], True, True, TEAM_BLUE, False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_closed=True, gate_settled=True,
        )
        self.assertFalse(st_cyan.flags & VIS_FLAG_DROP_PATH_CLEAR)
        self.assertEqual(st_cyan.corral_cyan_cnt, 0)

        # Cyan hazard sitting in the 8 px front-bar seam (y=72..80) is also caught via corridor_roi.
        cyan_seam = Blob("cyan", 130, 68, 24, 16, 384, from_yolo=True, score=0.85)
        st_seam = proc.process(
            [green_in_corral, cyan_seam], True, True, TEAM_BLUE, False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_closed=True, gate_settled=True,
        )
        self.assertFalse(st_seam.flags & VIS_FLAG_DROP_PATH_CLEAR)

    def test_pre_drop_closed_gate_blocks_front_conflicting_blocks_only(self) -> None:
        cfg = RescueVisionConfig(
            frame_width=320,
            frame_height=224,
            near_corral_roi=[30, 108, 236, 116],
            near_drop_roi=[24, 0, 256, 66],
        )
        proc = RescueVisionProcessor(cfg)
        green_corral = Blob("green", 120, 140, 40, 40, 1600, from_yolo=True, score=0.9)
        orange_corral = Blob("orange", 120, 140, 40, 40, 1600, from_yolo=True, score=0.9)
        front_box = lambda lbl, y=20, h=36, x=130, w=28: Blob(lbl, x, y, w, h, w * h, from_yolo=True, score=0.88)

        def _is_clear(
            extra: list[Blob],
            *,
            unlocked: bool = False,
            casualty: bool = False,
            gate_closed: bool = True,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            drop_pushing: bool = False,
        ) -> bool:
            cargo = orange_corral if casualty else green_corral
            st = proc.process(
                [cargo, *extra], True, True, TEAM_BLUE, unlocked,
                carrying_casualty=casualty,
                mission_state=mission_state,
                gate_closed=gate_closed,
                gate_settled=True,
                drop_pushing=drop_pushing,
            )
            return bool(st.flags & VIS_FLAG_DROP_PATH_CLEAR)

        # 1. Before first green is unlocked: green/black/orange in front all block.
        for lbl in ("green", "black", "orange"):
            self.assertFalse(_is_clear([front_box(lbl)], unlocked=False), msg=lbl)

        # 2. Unlocked, carrying material: only orange blocks; green/black allowed.
        self.assertFalse(_is_clear([front_box("orange")], unlocked=True, casualty=False))
        self.assertTrue(_is_clear([front_box("green")], unlocked=True, casualty=False))
        self.assertTrue(_is_clear([front_box("black")], unlocked=True, casualty=False))

        # 3. Unlocked, carrying casualty: green/black block; orange allowed.
        self.assertFalse(_is_clear([front_box("green")], unlocked=True, casualty=True))
        self.assertFalse(_is_clear([front_box("black")], unlocked=True, casualty=True))
        self.assertTrue(_is_clear([front_box("orange")], unlocked=True, casualty=True))

        # 4. Block inside safe zone or on ramp is ignored; block on floor in front of ramp (even if top overlaps) blocks.
        zone = Blob("blue_zone", 40, 0, 220, 32, 7040, from_yolo=True, score=0.95)
        ramp = Blob("purple_ramp", 40, 28, 220, 12, 2640, from_yolo=True)
        inside_zone = front_box("orange", y=2, h=18)    # y2=20 -> rel_bot=0.375 >= 0.35
        on_ramp = front_box("orange", y=22, h=16)       # y2=38 <= 40
        in_front_floor = front_box("orange", y=34, h=24)  # y2=58 > 40 (top overlaps ramp)
        self.assertTrue(_is_clear([zone, ramp, inside_zone], unlocked=False))
        self.assertTrue(_is_clear([zone, ramp, on_ramp], unlocked=False))
        self.assertFalse(_is_clear([zone, ramp, in_front_floor], unlocked=False))

        # 5. Outside near_drop_roi (gap y=76..100 or left edge x=0..18) does NOT block.
        self.assertTrue(_is_clear([front_box("orange", y=76, h=20)], unlocked=False))
        self.assertTrue(_is_clear([front_box("orange", x=0, w=18)], unlocked=False))

        # 6. Inactive outside closed-gate pre-push review (INSPECT_CORRAL, open gate, drop_pushing, BACKOUT_VERIFY, None).
        self.assertTrue(_is_clear([front_box("orange")], mission_state=MISSION_INSPECT_CORRAL))
        self.assertTrue(_is_clear([front_box("orange")], gate_closed=False))
        self.assertTrue(_is_clear([front_box("orange")], drop_pushing=True))
        self.assertTrue(_is_clear([front_box("orange")], mission_state=MISSION_DROP_BACKOUT_VERIFY))
        self.assertTrue(_is_clear([front_box("orange")], mission_state=None))

    def test_home_half_match_checks_full_corral_width_and_opponent_zone(self) -> None:
        blobs = [
            Blob("red_zone", 100, 70, 220, 100, 12000),
            Blob("blue_zone", 10, 120, 60, 50, 2000),
        ]
        st_mat = self.proc.process(
            blobs, camera_near_cmd=False, camera_settled=True, team=TEAM_RED,
            first_green_unlocked=True, carrying_casualty=False, motion_stalled=True,
        )
        self.assertTrue(st_mat.flags & VIS_FLAG_HOME_VALID)
        self.assertTrue(st_mat.flags & VIS_FLAG_HOME_HALF_MATCH)
        self.assertTrue(st_mat.flags & VIS_FLAG_OPPONENT_ZONE_NEAR)
        self.assertTrue(st_mat.flags & VIS_FLAG_MOTION_STALLED)

        st_cas = self.proc.process(
            blobs, camera_near_cmd=False, camera_settled=True, team=TEAM_RED,
            first_green_unlocked=True, carrying_casualty=True,
        )
        self.assertFalse(st_cas.flags & VIS_FLAG_HOME_HALF_MATCH)

    def test_touch_ui_setup_and_lock(self) -> None:
        ui = TouchUIController(552, 368)
        tel_setup = Telemetry(status_flags=0)

        btn_blue = next(b for b in ui.buttons if b.button_id == "team_blue")
        btn_z3 = next(b for b in ui.buttons if b.button_id == "zone_3")
        btn_mode = next(b for b in ui.buttons if b.button_id == "mode_toggle")
        btn_gate = next(b for b in ui.buttons if b.button_id == "bench_gate")

        self.assertEqual(ui.handle_touch(btn_blue.x + 5, btn_blue.y + 5, True, tel_setup), "team_blue")
        ui.handle_touch(0, 0, False, tel_setup)
        self.assertEqual(ui.config.team, TEAM_BLUE)

        self.assertEqual(ui.handle_touch(btn_z3.x + 5, btn_z3.y + 5, True, tel_setup), "zone_3")
        ui.handle_touch(0, 0, False, tel_setup)
        self.assertEqual(ui.config.start_zone, 3)

        # Tapping the active zone button again toggles start_zone back to 0 (pure-vision fallback).
        self.assertEqual(ui.handle_touch(btn_z3.x + 5, btn_z3.y + 5, True, tel_setup), "zone_3")
        ui.handle_touch(0, 0, False, tel_setup)
        self.assertEqual(ui.config.start_zone, 0)
        self.assertEqual(ui.handle_touch(btn_z3.x + 5, btn_z3.y + 5, True, tel_setup), "zone_3")
        ui.handle_touch(0, 0, False, tel_setup)
        self.assertEqual(ui.config.start_zone, 3)

        self.assertIsNone(ui.handle_touch(btn_gate.x + 5, btn_gate.y + 5, True, tel_setup))
        ui.handle_touch(0, 0, False, tel_setup)
        self.assertEqual(ui.handle_touch(btn_mode.x + 5, btn_mode.y + 5, True, tel_setup), "mode_toggle")
        ui.handle_touch(0, 0, False, tel_setup)
        self.assertEqual(ui.config.run_mode, MODE_BENCH_STRAIGHT)
        self.assertEqual(ui.handle_touch(btn_gate.x + 5, btn_gate.y + 5, True, tel_setup), "bench_gate")
        ui.handle_touch(0, 0, False, tel_setup)
        self.assertIsNotNone(ui.pop_bench_cmd())

        tel_locked = Telemetry(status_flags=TEL_FLAG_CONFIG_LOCKED)
        self.assertEqual(ui.handle_touch(btn_mode.x + 5, btn_mode.y + 5, True, tel_locked), "locked")
        self.assertEqual(ui.config.run_mode, MODE_BENCH_STRAIGHT)

    def test_pre_match_and_gate_settle_drain_handshake(self) -> None:
        # 1. Pre-match settle drain discards buff_num + 1 queued frames before echoing gen=1.
        payload_gen1 = encode_telemetry(
            1,
            Telemetry(
                status_flags=TEL_FLAG_CAMERA_SETTLED
                | TEL_FLAG_GATE_SETTLED
                | (1 << TEL_FLAG_PRE_MATCH_GEN_SHIFT),
            ),
        )
        stale_frames = [_FakeRgbImage(320, 224, tag=f"stale_{i}") for i in range(4)]
        fresh = _FakeRgbImage(320, 224, tag="fresh")
        queue = list(stale_frames)
        written: list[bytes] = []

        cam_obj = SimpleNamespace(read=lambda: queue.pop(0) if queue else fresh, buff_num=3)
        fake_maix = SimpleNamespace(
            app=SimpleNamespace(need_exit=iter([False] * 5 + [True]).__next__),
            camera=SimpleNamespace(Camera=lambda *_a, **_k: cam_obj),
            display=SimpleNamespace(Display=lambda: SimpleNamespace(width=lambda: 552, height=lambda: 368, show=lambda _: None)),
            pinmap=SimpleNamespace(set_pin_function=lambda *_: None),
            touchscreen=SimpleNamespace(TouchScreen=lambda: SimpleNamespace(read=lambda: (0, 0, False))),
            uart=SimpleNamespace(UART=lambda *_: SimpleNamespace(read=lambda: payload_gen1, write=written.append)),
        )

        class _StubDet1:
            labels = ["green", "cyan"]

            def input_format(self):
                return "FMT_RGB888"

            def detect(self, frame, conf_th=0.25, iou_th=0.45):
                _ = (conf_th, iou_th)
                if getattr(frame, "tag", "") != "fresh":
                    return [SimpleNamespace(x=145, y=150, w=30, h=25, class_id=0, score=0.90)]
                return []

        def _make_ext1(cfg):
            return HybridVisionExtractor(cfg, detector=MaixYoloAdapter("stub.mud", dual_buff=False, detector=_StubDet1()))

        with (
            patch.dict(sys.modules, {"maix": fake_maix}),
            patch.object(maix_main, "time", SimpleNamespace(monotonic=iter([0.0] + [1.0 + 0.06 * i for i in range(5)]).__next__)),
            patch.object(maix_main, "build_hybrid_extractor", side_effect=_make_ext1),
            patch.object(maix_main, "render_touch_overlay"),
        ):
            maix_main.run_maixcam()

        p_check = RescueProtocolParser()
        states = [
            vs
            for raw_tx in written
            for fr in p_check.feed(raw_tx)
            if (vs := decode_vision_state(fr)) is not None
        ]
        self.assertEqual(len(states), 5)
        for idx in range(4):
            self.assertEqual((states[idx].flags & VIS_FLAG_PRE_MATCH_GEN_MASK) >> VIS_FLAG_PRE_MATCH_GEN_SHIFT, 0)
            self.assertEqual(states[idx].camera_view, CAMERA_VIEW_TRANSITION)
        self.assertEqual((states[-1].flags & VIS_FLAG_PRE_MATCH_GEN_MASK) >> VIS_FLAG_PRE_MATCH_GEN_SHIFT, 1)
        self.assertEqual(states[-1].camera_view, CAMERA_VIEW_FAR)

        # 2. Gate close settle drain withholds settle_gen while keeping live hazard detection active.
        tel_near_open = encode_telemetry(
            1, Telemetry(status_flags=TEL_FLAG_CAMERA_NEAR | TEL_FLAG_CAMERA_SETTLED | TEL_FLAG_GATE_SETTLED)
        )
        tel_near_closed_gen1 = encode_telemetry(
            2,
            Telemetry(
                status_flags=TEL_FLAG_CAMERA_NEAR
                | TEL_FLAG_CAMERA_SETTLED
                | TEL_FLAG_GATE_CLOSED
                | TEL_FLAG_GATE_SETTLED
                | (1 << TEL_FLAG_SETTLE_GEN_SHIFT)
            ),
        )
        tags = [f"open_drain_{i}" for i in range(4)] + ["open_live", "pre0", "pre_cyan", "pre2", "pre3", "post_fresh"]
        rx_seq = [tel_near_open, b"", b"", b"", b"", tel_near_closed_gen1, b"", b"", b"", b""]
        frames = [_FakeRgbImage(320, 224, tag=t) for t in tags]
        written2: list[bytes] = []
        fake_maix2 = SimpleNamespace(
            app=SimpleNamespace(need_exit=iter([False] * len(tags) + [True]).__next__),
            camera=SimpleNamespace(Camera=lambda *_a, **_k: SimpleNamespace(read=iter(frames).__next__)),
            display=SimpleNamespace(Display=lambda: SimpleNamespace(width=lambda: 552, height=lambda: 368, show=lambda _: None)),
            pinmap=SimpleNamespace(set_pin_function=lambda *_: None),
            touchscreen=SimpleNamespace(TouchScreen=lambda: SimpleNamespace(read=lambda: (0, 0, False))),
            uart=SimpleNamespace(UART=lambda *_: SimpleNamespace(read=iter(rx_seq).__next__, write=written2.append)),
        )

        class _StubDet2:
            labels = ["green", "cyan"]

            def input_format(self):
                return "FMT_RGB888"

            def detect(self, frame, conf_th=0.25, iou_th=0.45):
                _ = (conf_th, iou_th)
                out = [SimpleNamespace(x=140, y=150, w=16, h=16, class_id=0, score=0.90)]
                if getattr(frame, "tag", "") == "pre_cyan":
                    out.append(SimpleNamespace(x=120, y=150, w=10, h=10, class_id=1, score=0.85))
                return out

        def _make_ext2(cfg):
            return HybridVisionExtractor(cfg, detector=MaixYoloAdapter("stub.mud", dual_buff=False, detector=_StubDet2()))

        with (
            patch.dict(sys.modules, {"maix": fake_maix2}),
            patch.object(maix_main, "time", SimpleNamespace(monotonic=iter([0.0] + [1.0 + 0.06 * i for i in range(len(tags))]).__next__)),
            patch.object(maix_main, "build_hybrid_extractor", side_effect=_make_ext2),
            patch.object(maix_main, "render_touch_overlay"),
        ):
            maix_main.run_maixcam()

        p_close = RescueProtocolParser()
        close_states = [
            vs
            for raw_tx in written2
            for fr in p_close.feed(raw_tx)
            if (vs := decode_vision_state(fr)) is not None
        ]
        self.assertEqual(len(close_states), len(tags))
        for idx in range(5, 9):
            self.assertEqual((close_states[idx].flags & VIS_FLAG_SETTLE_GEN_MASK) >> VIS_FLAG_SETTLE_GEN_SHIFT, 0)
        self.assertEqual(close_states[6].corral_cyan_cnt, 1)
        self.assertFalse(bool(close_states[6].flags & VIS_FLAG_CORRAL_SAFE))
        self.assertEqual((close_states[9].flags & VIS_FLAG_SETTLE_GEN_MASK) >> VIS_FLAG_SETTLE_GEN_SHIFT, 1)

    def test_pro_fill_light_follows_near_pitch_state_and_turns_off_on_stale_or_exit(self) -> None:
        # 1. Config validation rejects empty pin/gpio when fill_light_on_near=True.
        with self.assertRaises(ValueError):
            RescueVisionConfig(fill_light_on_near=True, fill_light_pin="").validate()
        RescueVisionConfig(fill_light_on_near=False, fill_light_pin="", fill_light_gpio="").validate()

        # 2. FillLightController handles disabled mode and pinmap error gracefully.
        pinmap_calls: list[tuple[str, str]] = []
        gpio_writes: list[int] = []

        class _FakeGpioPin:
            def __init__(self, name: str, mode: int) -> None:
                self.name = name
                self.mode = mode

            def value(self, v: int) -> None:
                gpio_writes.append(int(v))

        fake_gpio_mod = SimpleNamespace(Mode=SimpleNamespace(OUT=1), GPIO=_FakeGpioPin)

        def _fake_check_raise(ret, msg: str = "") -> None:
            if ret != 0:
                raise RuntimeError(f"{msg}: {ret}")

        fake_err_mod = SimpleNamespace(Err=SimpleNamespace(ERR_NONE=0), check_raise=_fake_check_raise)

        disabled_ctrl = maix_main.FillLightController(
            "B3",
            "GPIOB3",
            enabled=False,
            gpio_mod=fake_gpio_mod,
            pinmap_mod=SimpleNamespace(set_pin_function=lambda p, g: pinmap_calls.append((p, g)) or 0),
            err_mod=fake_err_mod,
        )
        self.assertFalse(disabled_ctrl.available)
        self.assertEqual(pinmap_calls, [])
        self.assertFalse(disabled_ctrl.set_enabled(True))
        self.assertEqual(gpio_writes, [])

        err_ctrl = maix_main.FillLightController(
            "B3",
            "GPIOB3",
            enabled=True,
            gpio_mod=fake_gpio_mod,
            pinmap_mod=SimpleNamespace(set_pin_function=lambda p, g: -1),
            err_mod=fake_err_mod,
        )
        self.assertFalse(err_ctrl.available)
        self.assertIsNotNone(err_ctrl.init_error)
        self.assertFalse(err_ctrl.set_enabled(True))

        # 3. End-to-end run_maixcam(): FAR -> NEAR (unsettled) -> NEAR (settled) -> FAR -> NEAR -> stale -> NEAR exit.
        tel_far = encode_telemetry(1, Telemetry(status_flags=TEL_FLAG_CAMERA_SETTLED))
        tel_near_moving = encode_telemetry(2, Telemetry(status_flags=TEL_FLAG_CAMERA_NEAR))
        tel_near_settled = encode_telemetry(3, Telemetry(status_flags=TEL_FLAG_CAMERA_NEAR | TEL_FLAG_CAMERA_SETTLED))
        rx_seq = [
            tel_far,          # t=1.00: FAR -> stays OFF
            tel_near_moving,  # t=1.06: entering NEAR (before settled) -> turns ON immediately
            tel_near_settled, # t=1.12: NEAR settled -> stays ON (no duplicate write)
            tel_far,          # t=1.18: back to FAR -> turns OFF immediately
            tel_near_settled, # t=1.24: NEAR again -> turns ON
            b"",              # t=3.00: telemetry stale (> 1.5s) -> turns OFF safely
            tel_near_settled, # t=3.06: telemetry resumes in NEAR -> turns ON, then exits -> finally turns OFF
        ]
        mono_seq = [0.0, 1.00, 1.06, 1.12, 1.18, 1.24, 3.00, 3.06]
        frames = [SimpleNamespace(resize=lambda *_: None) for _ in rx_seq]
        pinmap_calls.clear()
        gpio_writes.clear()

        def _fake_set_pin(pin: str, func: str) -> int:
            pinmap_calls.append((pin, func))
            return 0

        fake_maix = SimpleNamespace(
            app=SimpleNamespace(need_exit=iter([False] * len(rx_seq) + [True]).__next__),
            camera=SimpleNamespace(Camera=lambda *_a, **_k: SimpleNamespace(read=iter(frames).__next__, buff_num=3)),
            display=SimpleNamespace(Display=lambda: SimpleNamespace(width=lambda: 480, height=lambda: 640, show=lambda _: None)),
            pinmap=SimpleNamespace(set_pin_function=_fake_set_pin),
            gpio=fake_gpio_mod,
            err=fake_err_mod,
            touchscreen=SimpleNamespace(TouchScreen=lambda: SimpleNamespace(read=lambda: (0, 0, False))),
            uart=SimpleNamespace(UART=lambda *_: SimpleNamespace(read=iter(rx_seq).__next__, write=lambda _: None)),
        )

        class _EmptyDet:
            labels = ["green"]

            def input_format(self):
                return "FMT_RGB888"

            def detect(self, _frame, conf_th=0.25, iou_th=0.45):
                _ = (conf_th, iou_th)
                return []

        with (
            patch.dict(sys.modules, {"maix": fake_maix}),
            patch.object(maix_main, "time", SimpleNamespace(monotonic=iter(mono_seq).__next__)),
            patch.object(
                maix_main,
                "build_hybrid_extractor",
                side_effect=lambda cfg: HybridVisionExtractor(
                    cfg, detector=MaixYoloAdapter("stub.mud", dual_buff=False, detector=_EmptyDet())
                ),
            ),
            patch.object(maix_main, "render_touch_overlay"),
        ):
            maix_main.run_maixcam()

        self.assertIn(("B3", "GPIOB3"), pinmap_calls)
        # Startup OFF -> NEAR ON -> FAR OFF -> NEAR ON -> stale OFF -> NEAR ON -> exit cleanup OFF.
        self.assertEqual(gpio_writes, [0, 1, 0, 1, 0, 1, 0])

    def test_near_blue_mat_cyan_fp_suppressed_while_real_cyan_stays_fail_closed(self) -> None:
        """Reproduce arena Run 2 02:29.4: huge blue_zone mat slab misclassified as cyan in NEAR must not abort drop."""
        cfg = RescueVisionConfig.load(REPO_ROOT / "maixcam" / "config.json")
        proc = RescueVisionProcessor(cfg)
        blue_zone = Blob("blue_zone", 18, 0, 293, 118, 293 * 118, from_yolo=True, score=0.78)
        mat_cyan_fp = Blob("cyan", 32, 0, 169, 114, 169 * 114, from_yolo=True, score=0.60, in_corral=True)
        valid_green = Blob("green", 120, 175, 50, 42, 50 * 42, from_yolo=True, score=0.77, in_corral=True)

        # Case 1: blue_zone detected alongside huge overlapping cyan slab -> suppressed cleanly.
        st_fp = proc.process(
            [blue_zone, mat_cyan_fp, valid_green],
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
        )
        self.assertEqual(st_fp.corral_green_cnt, 1)
        self.assertEqual(st_fp.corral_cyan_cnt, 0)
        self.assertTrue(st_fp.flags & VIS_FLAG_CORRAL_SAFE)
        self.assertTrue(st_fp.flags & VIS_FLAG_DROP_PATH_CLEAR)

        # Case 2: even if blue_zone drops out for 1 frame, top-pinned huge slab above corral is still suppressed.
        st_fp2 = proc.process(
            [mat_cyan_fp, valid_green],
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
        )
        self.assertEqual(st_fp2.corral_cyan_cnt, 0)
        self.assertTrue(st_fp2.flags & VIS_FLAG_DROP_PATH_CLEAR)

        # Case 3: real 40x40 cyan cube inside corral MUST still fail closed!
        real_corral_cyan = Blob("cyan", 150, 140, 40, 40, 1600, from_yolo=True, score=0.55, in_corral=True)
        st_real = proc.process(
            [blue_zone, real_corral_cyan, valid_green],
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
        )
        self.assertEqual(st_real.corral_cyan_cnt, 1)
        self.assertFalse(st_real.flags & VIS_FLAG_CORRAL_SAFE)

        # Case 4: real 40x40 cyan cube in front of gate on white floor (y=60..100, below blue_zone or small) blocks path!
        real_front_cyan = Blob("cyan", 140, 62, 36, 36, 1296, from_yolo=True, score=0.50, in_corral=False)
        st_front = proc.process(
            [Blob("blue_zone", 20, 0, 280, 58, 280 * 58, from_yolo=True, score=0.80), real_front_cyan, valid_green],
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
        )
        self.assertEqual(st_front.corral_cyan_cnt, 0)
        self.assertFalse(st_front.flags & VIS_FLAG_DROP_PATH_CLEAR)

        # Case 5: real 36x36 cyan cube near top border (y=10) overlapping blue_zone MUST NOT be suppressed!
        real_top_cyan = Blob("cyan", 140, 10, 36, 36, 1296, from_yolo=True, score=0.70, in_corral=False)
        st_top = proc.process(
            [Blob("blue_zone", 20, 0, 280, 62, 280 * 62, from_yolo=True, score=0.82), real_top_cyan, valid_green],
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
        )
        self.assertEqual(st_top.corral_cyan_cnt, 0)
        self.assertFalse(st_top.flags & VIS_FLAG_DROP_PATH_CLEAR)

    def test_single_block_mode_prefers_isolated_target_over_crowded_pair(self) -> None:
        cfg = RescueVisionConfig.load(REPO_ROOT / "maixcam" / "config.json")
        proc = RescueVisionProcessor(cfg)
        # Close touching pair of green blocks near bottom-center (y2=210) vs farther isolated green on left (y2=155).
        pair_a = Blob("green", 140, 178, 30, 32, 960, from_yolo=True, score=0.90)
        pair_b = Blob("green", 168, 180, 30, 32, 960, from_yolo=True, score=0.88)
        isolated = Blob("green", 60, 130, 24, 25, 600, from_yolo=True, score=0.86)

        st_single = proc.process(
            [pair_a, pair_b, isolated],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            max_materials_per_trip=1,
        )
        self.assertTrue(st_single.flags & VIS_FLAG_TARGET_VALID)
        # Isolated green is at cx=72 (positive bearing > +220 mrad), whereas crowded pair is near center (~0 mrad).
        self.assertGreater(st_single.target_err_x_mrad, 200)

        # When ONLY the crowded pair exists, still selects one cleanly.
        st_only_pair = proc.process(
            [pair_a, pair_b],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            max_materials_per_trip=1,
        )
        self.assertTrue(st_only_pair.flags & VIS_FLAG_TARGET_VALID)
        self.assertLess(abs(st_only_pair.target_err_x_mrad), 120)

        # After unlock with max_materials_per_trip=2, close touching green pair is allowed (no crowd penalty).
        st_multi = proc.process(
            [pair_a, pair_b, isolated],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
            max_materials_per_trip=2,
        )
        self.assertTrue(st_multi.flags & VIS_FLAG_TARGET_VALID)
        self.assertLess(abs(st_multi.target_err_x_mrad), 120)

        # Orange casualty must ALWAYS be carried alone, so even with max_materials_per_trip=2 prefer isolated orange.
        crowded_orange = Blob("orange", 145, 178, 30, 32, 960, from_yolo=True, score=0.92)
        neighbor_green = Blob("green", 172, 180, 28, 30, 840, from_yolo=True, score=0.88)
        isolated_orange = Blob("orange", 58, 130, 24, 25, 600, from_yolo=True, score=0.86)
        st_orange = proc.process(
            [crowded_orange, neighbor_green, isolated_orange],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=True,
            max_materials_per_trip=2,
        )
        self.assertTrue(st_orange.flags & VIS_FLAG_TARGET_VALID)
        self.assertGreater(st_orange.target_err_x_mrad, 200)

    def test_evt007_deep_blue_mat_cyan_fp_suppressed_and_target_hazard_cm_hysteresis(self) -> None:
        """Reproduce evt_007 (top-pinned deep blue mat slab with cy >= corral_top) and near-range cyan avoidance."""
        cfg = RescueVisionConfig.load(REPO_ROOT / "maixcam" / "config.json")
        proc = RescueVisionProcessor(cfg)

        # Case 1 (evt_007): blue_zone dropped out in NEAR view, blue mat extends y=0..215 (h=215, cy=107.5 >= 108)
        deep_blue_mat_fp = Blob("cyan", 160, 0, 160, 218, 160 * 218, from_yolo=True, score=0.58, in_corral=True)
        valid_green = Blob("green", 120, 175, 50, 42, 50 * 42, from_yolo=True, score=0.88, in_corral=True)
        st_fp = proc.process(
            [deep_blue_mat_fp, valid_green],
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
        )
        self.assertEqual(st_fp.corral_green_cnt, 1)
        self.assertEqual(st_fp.corral_cyan_cnt, 0)
        self.assertTrue(st_fp.flags & VIS_FLAG_CORRAL_SAFE)

        # Real large close-up cyan cube inside corral (y=34..120, 92x86, NOT pinned to top with h>=140) MUST fail closed.
        real_close_cyan = Blob("cyan", 20, 34, 92, 86, 92 * 86, from_yolo=True, score=0.88, in_corral=True)
        st_real = proc.process(
            [real_close_cyan, valid_green],
            camera_near_cmd=True,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH,
            gate_closed=True,
            gate_settled=True,
        )
        self.assertEqual(st_real.corral_cyan_cnt, 1)
        self.assertFalse(st_real.flags & VIS_FLAG_CORRAL_SAFE)

        # Case 2 (APPROACH #2): near-range green next to cyan 43x40 px apart (~13 cm on ground) must be penalized
        # so the robot chooses a clean green instead of scooping the cyan hazard.
        proc_t = RescueVisionProcessor(cfg)
        risky_green = Blob("green", 116, 140, 48, 63, 48 * 63, from_yolo=True, score=0.90)  # cx=140, y2=203
        nearby_cyan = Blob("cyan", 65, 94, 47, 48, 47 * 48, from_yolo=True, score=0.92)     # cx=88.5, y2=142 (~15cm)
        clean_green = Blob("green", 215, 110, 36, 40, 36 * 40, from_yolo=True, score=0.88)  # cx=233, y2=150
        st_pick = proc_t.process(
            [risky_green, nearby_cyan, clean_green],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
        )
        self.assertTrue(st_pick.flags & VIS_FLAG_TARGET_VALID)
        # Clean green sits on right side (cx=233 -> negative bearing < -180 mrad).
        self.assertLess(st_pick.target_err_x_mrad, -180)

        # Case 3 (target lock hysteresis): two nearly tied clean greens should not ping-pong across frames.
        proc_h = RescueVisionProcessor(cfg)
        g_left = Blob("green", 70, 120, 26, 28, 26 * 28, from_yolo=True, score=0.90)   # cx=83, y2=148
        g_right = Blob("green", 224, 120, 26, 28, 26 * 28, from_yolo=True, score=0.90) # cx=237, y2=148
        st1 = proc_h.process([g_left, g_right], camera_near_cmd=False, camera_settled=True, team=TEAM_BLUE, first_green_unlocked=False)
        first_sign = 1 if st1.target_err_x_mrad > 0 else -1
        # Slightly nudge the OTHER green 8 px closer: hysteresis (-35 px bonus) keeps the locked target.
        if first_sign > 0:
            g_right_nudged = Blob("green", 224, 128, 26, 28, 26 * 28, from_yolo=True, score=0.90)
            st2 = proc_h.process([g_left, g_right_nudged], camera_near_cmd=False, camera_settled=True, team=TEAM_BLUE, first_green_unlocked=False)
        else:
            g_left_nudged = Blob("green", 70, 128, 26, 28, 26 * 28, from_yolo=True, score=0.90)
            st2 = proc_h.process([g_left_nudged, g_right], camera_near_cmd=False, camera_settled=True, team=TEAM_BLUE, first_green_unlocked=False)
        self.assertEqual(1 if st2.target_err_x_mrad > 0 else -1, first_sign)

        # Case 4 (152520 APPROACH ping-pong): low-confidence (<0.45) flickering edge cyan noise
        # must NOT break target selection on a clean close green, while high-confidence (>=0.45) cyan still avoids it.
        proc_n = RescueVisionProcessor(cfg)
        close_green = Blob("green", 110, 100, 32, 34, 32 * 34, from_yolo=True, score=0.88)
        far_green = Blob("green", 240, 50, 20, 22, 20 * 22, from_yolo=True, score=0.84)
        noisy_cyan = Blob("cyan", 72, 92, 24, 26, 24 * 26, from_yolo=True, score=0.35)
        st_noisy = proc_n.process(
            [close_green, far_green, noisy_cyan],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
        )
        self.assertGreater(st_noisy.target_err_x_mrad, 0)  # stays on close_green (cx=126 > left of center)
        real_cyan = Blob("cyan", 72, 92, 24, 26, 24 * 26, from_yolo=True, score=0.85)
        st_real_hz = proc_n.process(
            [close_green, far_green, real_cyan],
            camera_near_cmd=False,
            camera_settled=True,
            team=TEAM_BLUE,
            first_green_unlocked=False,
        )
        self.assertLess(st_real_hz.target_err_x_mrad, -200)  # avoids real cyan -> switches to far_green


if __name__ == "__main__":
    unittest.main()
