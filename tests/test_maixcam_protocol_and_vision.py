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
from maixcam.vision import (
    Blob,
    RescueVisionProcessor,
    SpatialMotionEstimator,
    _lab_ranges_overlap,
    classify_unknown_foreground,
    extract_blobs_from_maix_image,
)


class _FakeMaixBlob:
    def __init__(self, x: int, y: int, w: int, h: int, pixels: int) -> None:
        self._x, self._y, self._w, self._h, self._px = x, y, w, h, pixels

    def x(self) -> int:
        return self._x

    def y(self) -> int:
        return self._y

    def w(self) -> int:
        return self._w

    def h(self) -> int:
        return self._h

    def pixels(self) -> int:
        return self._px


class _FakeMaixImage:
    """Minimal LAB pixel-grid image implementing find_blobs() for desktop tests."""

    def __init__(self, width: int, height: int, fill_lab: tuple[int, int, int]) -> None:
        self.width = width
        self.height = height
        self._grid = [[fill_lab for _ in range(width)] for _ in range(height)]

    def fill_rect(self, x: int, y: int, w: int, h: int, lab: tuple[int, int, int]) -> None:
        for yy in range(max(0, y), min(self.height, y + h)):
            row = self._grid[yy]
            for xx in range(max(0, x), min(self.width, x + w)):
                row[xx] = lab

    def find_blobs(
        self,
        thresholds: list[tuple[int, int, int, int, int, int]],
        roi: tuple[int, int, int, int] | None = None,
        x_stride: int = 1,
        y_stride: int = 1,
        pixels_threshold: int = 1,
        area_threshold: int = 1,
        invert: bool = False,
        merge: bool = False,
    ) -> list[_FakeMaixBlob]:
        _ = (x_stride, y_stride)
        rx, ry, rw, rh = roi if roi is not None else (0, 0, self.width, self.height)
        x1, y1 = max(0, rx), max(0, ry)
        x2, y2 = min(self.width, rx + rw), min(self.height, ry + rh)
        t = thresholds[0]

        def matches(px: tuple[int, int, int]) -> bool:
            inside = (t[0] <= px[0] <= t[1]) and (t[2] <= px[1] <= t[3]) and (t[4] <= px[2] <= t[5])
            return (not inside) if invert else inside

        visited = [[False] * (x2 - x1) for _ in range(y2 - y1)]
        comps: list[tuple[int, int, int, int, int]] = []
        for yy in range(y1, y2):
            for xx in range(x1, x2):
                if visited[yy - y1][xx - x1] or not matches(self._grid[yy][xx]):
                    continue
                stack = [(xx, yy)]
                visited[yy - y1][xx - x1] = True
                min_x = max_x = xx
                min_y = max_y = yy
                cnt = 0
                while stack:
                    cx, cy = stack.pop()
                    cnt += 1
                    if cx < min_x:
                        min_x = cx
                    if cx > max_x:
                        max_x = cx
                    if cy < min_y:
                        min_y = cy
                    if cy > max_y:
                        max_y = cy
                    for nx, ny in ((cx - 1, cy), (cx + 1, cy), (cx, cy - 1), (cx, cy + 1)):
                        if x1 <= nx < x2 and y1 <= ny < y2 and not visited[ny - y1][nx - x1]:
                            if matches(self._grid[ny][nx]):
                                visited[ny - y1][nx - x1] = True
                                stack.append((nx, ny))
                bw = max_x - min_x + 1
                bh = max_y - min_y + 1
                comps.append((min_x, min_y, bw, bh, cnt))

        if merge and comps:
            mx1 = min(c[0] for c in comps)
            my1 = min(c[1] for c in comps)
            mx2 = max(c[0] + c[2] for c in comps)
            my2 = max(c[1] + c[3] for c in comps)
            total_px = sum(c[4] for c in comps)
            comps = [(mx1, my1, mx2 - mx1, my2 - my1, total_px)]

        out: list[_FakeMaixBlob] = []
        for bx, by, bw, bh, cnt in comps:
            if cnt >= pixels_threshold and (bw * bh) >= area_threshold:
                out.append(_FakeMaixBlob(bx, by, bw, bh, cnt))
        return out


class _FakeMaixBinaryImage:
    """Real-MaixPy-faithful Image mock exposing find_blobs(), crop(), and binary()."""

    def __init__(self, width: int, height: int, fill_lab: tuple[int, int, int]) -> None:
        self.width = width
        self.height = height
        self._lab_rows = [[fill_lab for _ in range(width)] for _ in range(height)]

    def fill_rect(self, x: int, y: int, w: int, h: int, lab: tuple[int, int, int]) -> None:
        for yy in range(max(0, y), min(self.height, y + h)):
            row = self._lab_rows[yy]
            for xx in range(max(0, x), min(self.width, x + w)):
                row[xx] = lab

    def crop(self, x: int, y: int, w: int, h: int) -> "_FakeMaixBinaryImage":
        x1, y1 = max(0, x), max(0, y)
        x2, y2 = min(self.width, x + w), min(self.height, y + h)
        sub = _FakeMaixBinaryImage(max(1, x2 - x1), max(1, y2 - y1), (0, 0, 0))
        sub._lab_rows = [row[x1:x2] for row in self._lab_rows[y1:y2]]
        return sub

    def binary(
        self,
        thresholds: list[list[int] | tuple[int, int, int, int, int, int]],
        invert: bool = False,
        copy: bool = True,
    ) -> "_FakeMaixBinaryImage":
        white = (100, 0, 0)
        black = (0, 0, 0)
        out = _FakeMaixBinaryImage(self.width, self.height, black) if copy else self
        new_rows: list[list[tuple[int, int, int]]] = []
        for row in self._lab_rows:
            out_row: list[tuple[int, int, int]] = []
            for px in row:
                matched = any(
                    (t[0] <= px[0] <= t[1]) and (t[2] <= px[1] <= t[3]) and (t[4] <= px[2] <= t[5])
                    for t in thresholds
                )
                if invert:
                    matched = not matched
                out_row.append(white if matched else black)
            new_rows.append(out_row)
        out._lab_rows = new_rows
        return out

    def find_blobs(
        self,
        thresholds: list[tuple[int, int, int, int, int, int]],
        roi: tuple[int, int, int, int] | None = None,
        x_stride: int = 1,
        y_stride: int = 1,
        pixels_threshold: int = 1,
        area_threshold: int = 1,
        invert: bool = False,
        merge: bool = False,
    ) -> list[_FakeMaixBlob]:
        _ = (x_stride, y_stride)
        rx, ry, rw, rh = roi if roi is not None else (0, 0, self.width, self.height)
        x1, y1 = max(0, rx), max(0, ry)
        x2, y2 = min(self.width, rx + rw), min(self.height, ry + rh)
        t = thresholds[0]

        def matches(px: tuple[int, int, int]) -> bool:
            inside = (t[0] <= px[0] <= t[1]) and (t[2] <= px[1] <= t[3]) and (t[4] <= px[2] <= t[5])
            return (not inside) if invert else inside

        visited = [[False] * (x2 - x1) for _ in range(y2 - y1)]
        comps: list[tuple[int, int, int, int, int]] = []
        for yy in range(y1, y2):
            for xx in range(x1, x2):
                if visited[yy - y1][xx - x1] or not matches(self._lab_rows[yy][xx]):
                    continue
                stack = [(xx, yy)]
                visited[yy - y1][xx - x1] = True
                min_x = max_x = xx
                min_y = max_y = yy
                cnt = 0
                while stack:
                    cx, cy = stack.pop()
                    cnt += 1
                    if cx < min_x:
                        min_x = cx
                    if cx > max_x:
                        max_x = cx
                    if cy < min_y:
                        min_y = cy
                    if cy > max_y:
                        max_y = cy
                    for nx, ny in ((cx - 1, cy), (cx + 1, cy), (cx, cy - 1), (cx, cy + 1)):
                        if x1 <= nx < x2 and y1 <= ny < y2 and not visited[ny - y1][nx - x1]:
                            if matches(self._lab_rows[ny][nx]):
                                visited[ny - y1][nx - x1] = True
                                stack.append((nx, ny))
                bw = max_x - min_x + 1
                bh = max_y - min_y + 1
                if cnt >= pixels_threshold and (bw * bh) >= area_threshold:
                    comps.append((min_x, min_y, bw, bh, cnt))

        if merge and len(comps) > 1:
            merged = list(comps)
            changed = True
            while changed:
                changed = False
                next_list: list[tuple[int, int, int, int, int]] = []
                while merged:
                    ax, ay, aw, ah, apx = merged.pop(0)
                    i = 0
                    while i < len(merged):
                        bx, by, bw, bh, bpx = merged[i]
                        if ax < bx + bw and ax + aw > bx and ay < by + bh and ay + ah > by:
                            nx1 = min(ax, bx)
                            ny1 = min(ay, by)
                            nx2 = max(ax + aw, bx + bw)
                            ny2 = max(ay + ah, by + bh)
                            ax, ay, aw, ah, apx = nx1, ny1, nx2 - nx1, ny2 - ny1, apx + bpx
                            merged.pop(i)
                            changed = True
                        else:
                            i += 1
                    next_list.append((ax, ay, aw, ah, apx))
                merged = next_list
            comps = merged

        return [_FakeMaixBlob(bx, by, bw, bh, cnt) for bx, by, bw, bh, cnt in comps]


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
        self.assertEqual(decode_telemetry(decoded_frames[1]).yaw_cdeg, -9050)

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

    def test_stock_lab_bands_are_pairwise_disjoint(self) -> None:
        all_bands = dict(self.cfg.lab_thresholds)
        all_bands["arena_floor_lab"] = self.cfg.arena_floor_lab
        names = sorted(all_bands.keys())
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                self.assertFalse(
                    _lab_ranges_overlap(all_bands[names[i]], all_bands[names[j]]),
                    f"Stock LAB bands overlap: {names[i]} vs {names[j]}",
                )

    def test_geometry_validation_checks_bottom_y_bounds_and_ignores_legacy_keys(self) -> None:
        import json as _json
        import tempfile as _tempfile

        self.cfg.validate()
        with _tempfile.TemporaryDirectory() as tmp:
            legacy_path = Path(tmp) / "legacy_config.json"
            legacy_path.write_text(
                _json.dumps({"far_horizon_y": 40, "far_dist_k": 34000.0, "frame_height": 224}),
                encoding="utf-8",
            )
            loaded = RescueVisionConfig.load(legacy_path)
            loaded.validate()
            self.assertFalse(hasattr(loaded, "far_horizon_y"))
            self.assertFalse(hasattr(loaded, "far_dist_k"))

        short_cfg = RescueVisionConfig(
            frame_width=320,
            frame_height=200,
            far_lane_roi=[80, 100, 100, 80],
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

        # Split LAB safe-zone halves merge across the black divider, excluding a block straddling the divider.
        left_half = Blob("red_zone", 40, 40, 55, 60, 2600, from_yolo=False)
        right_half = Blob("red_zone", 107, 40, 55, 60, 2600, from_yolo=False)
        divider_block = Blob("green", 90, 55, 22, 22, 440)  # bottom-center (101, 77) in divider gap [95, 107]
        st_div = self.proc.process(
            [left_half, right_half, divider_block],
            camera_near_cmd=False, camera_settled=True, team=TEAM_RED, first_green_unlocked=False,
        )
        self.assertFalse(st_div.flags & VIS_FLAG_TARGET_VALID)

        # Tiny red noise below zone pixel threshold must NOT mask a valid floor block.
        tiny_noise = Blob("red_zone", 140, 135, 10, 10, 80, from_yolo=False)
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

        big_green = [Blob("green", 120, 130, 110, 100, 10500)]
        st_unk = self.proc.process(big_green, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False)
        self.assertEqual(st_unk.corral_unknown_cnt, 1)
        self.assertFalse(st_unk.flags & VIS_FLAG_CORRAL_SAFE)

        sweep_hazard = [Blob("green", 140, 150, 24, 24, 500), Blob("cyan", 240, 140, 24, 24, 500)]
        st_sw = self.proc.process(sweep_hazard, camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False)
        self.assertTrue(st_sw.flags & VIS_FLAG_CORRAL_SAFE)
        self.assertFalse(st_sw.flags & VIS_FLAG_SWEEP_CLEAR)

    def test_strict_drop_verification_requires_baseline_zone_ramp_and_trip_delta(self) -> None:
        home = Blob("red_zone", 40, 20, 240, 100, 15000)
        ramp = Blob("purple_ramp", 40, 100, 240, 26, 3000)
        corral_green = Blob("green", 140, 150, 24, 24, 500)
        corral_black = Blob("black", 170, 150, 24, 24, 480, density=0.83)
        corral_orange = Blob("orange", 140, 150, 36, 24, 700)

        st_no_base = self.proc.process(
            [home, ramp, Blob("green", 80, 50, 24, 24, 500)],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False,
        )
        self.assertFalse(st_no_base.flags & VIS_FLAG_DROP_CONFIRMED)

        self.proc.process(
            [home, ramp, corral_green],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_closed=True,
        )

        # No zone/ramp -> rejected.
        st0 = self.proc.process(
            [Blob("green", 80, 50, 24, 24, 500)],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
        )
        self.assertFalse(st0.flags & VIS_FLAG_DROP_CONFIRMED)

        # Straddling divider or ramp -> rejected.
        st_div = self.proc.process(
            [home, ramp, Blob("green", 135, 50, 30, 24, 600)],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
        )
        self.assertFalse(st_div.flags & VIS_FLAG_DROP_CONFIRMED)

        st_str = self.proc.process(
            [home, ramp, Blob("green", 80, 82, 24, 26, 520)],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
        )
        self.assertFalse(st_str.flags & VIS_FLAG_DROP_CONFIRMED)

        # Clean +1 green inside own material half -> confirmed.
        st_ok = self.proc.process(
            [home, ramp, Blob("green", 80, 50, 24, 24, 500)],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=False,
            mission_state=MISSION_DROP_BACKOUT_VERIFY,
        )
        self.assertTrue(st_ok.flags & VIS_FLAG_DROP_CONFIRMED)

        # Returning to FAR clears baseline.
        self.proc.process(
            [], camera_near_cmd=False, camera_settled=True, team=TEAM_RED,
            first_green_unlocked=True, mission_state=MISSION_SEARCH_TARGET,
        )

        # Prior green in left half + casualty dropped into right half -> confirmed; wrong half -> rejected.
        prior_green = Blob("green", 60, 45, 24, 24, 500)
        self.proc.process(
            [home, ramp, prior_green, corral_orange],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=True,
            carrying_casualty=True, mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_closed=True,
        )
        st_cw = self.proc.process(
            [home, ramp, prior_green, Blob("orange", 95, 50, 36, 24, 700)],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=True,
            carrying_casualty=True, mission_state=MISSION_DROP_BACKOUT_VERIFY,
        )
        self.assertFalse(st_cw.flags & VIS_FLAG_DROP_CONFIRMED)
        st_cr = self.proc.process(
            [home, ramp, prior_green, Blob("orange", 200, 50, 36, 24, 700)],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=True,
            carrying_casualty=True, mission_state=MISSION_DROP_BACKOUT_VERIFY,
        )
        self.assertTrue(st_cr.flags & VIS_FLAG_DROP_CONFIRMED)

        # Multi-block trip (1 green + 1 black): partial drop rejected, full drop confirmed.
        self.proc.reset_drop_baseline()
        self.proc.process(
            [home, ramp, prior_green, corral_green, corral_black],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=True,
            carrying_casualty=False, max_materials_per_trip=2,
            mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_closed=True,
        )
        st_partial = self.proc.process(
            [home, ramp, prior_green, Blob("green", 100, 50, 24, 24, 500)],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=True,
            carrying_casualty=False, max_materials_per_trip=2, mission_state=MISSION_DROP_BACKOUT_VERIFY,
        )
        self.assertFalse(st_partial.flags & VIS_FLAG_DROP_CONFIRMED)
        st_both = self.proc.process(
            [home, ramp, prior_green, Blob("green", 100, 50, 24, 24, 500), Blob("black", 60, 72, 22, 22, 420, density=0.86)],
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED, first_green_unlocked=True,
            carrying_casualty=False, max_materials_per_trip=2, mission_state=MISSION_DROP_BACKOUT_VERIFY,
        )
        self.assertTrue(st_both.flags & VIS_FLAG_DROP_CONFIRMED)

    def test_fast_lab_extraction_unknown_and_opponent_detection(self) -> None:
        # Box-level deduplication for unknown foreground classification.
        known = [Blob("green", 100, 140, 24, 24, 500), Blob("red_zone", 80, 120, 160, 100, 12000)]
        fg = [Blob("unknown", 100, 140, 24, 24, 500), Blob("unknown", 121, 140, 24, 24, 500)]
        unknowns = classify_unknown_foreground(fg, known, min_pixels=60)
        self.assertEqual(len(unknowns), 1)
        self.assertEqual(unknowns[0].x, 121)

        floor_lab = (85, 0, 0)
        ramp_lab = (45, 40, -35)
        green_lab = (55, -35, 30)
        red_lab = (50, 45, 30)
        unknown_lab = (55, 0, 45)

        # Clean calibrated ramp in corral -> 0 unknown, CORRAL_SAFE=True.
        img_ramp = _FakeMaixBinaryImage(320, 240, floor_lab)
        img_ramp.fill_rect(40, 105, 240, 35, ramp_lab)
        blobs_ramp = extract_blobs_from_maix_image(img_ramp, self.cfg, scan_unknown_near=True)
        self.assertTrue(any(b.label == "purple_ramp" for b in blobs_ramp))
        self.assertEqual([b for b in blobs_ramp if b.label == "unknown"], [])
        st_ramp = self.proc.process(blobs_ramp, True, True, TEAM_RED, False)
        self.assertTrue(st_ramp.flags & VIS_FLAG_CORRAL_SAFE)

        # Unknown foreign object on top of ramp in corral -> caught and CORRAL_SAFE=False.
        img_ramp.fill_rect(140, 128, 18, 12, unknown_lab)
        blobs_unk = extract_blobs_from_maix_image(img_ramp, self.cfg, scan_unknown_near=True)
        st_unk = self.proc.process(blobs_unk, True, True, TEAM_RED, False)
        self.assertGreaterEqual(st_unk.corral_unknown_cnt, 1)
        self.assertFalse(st_unk.flags & VIS_FLAG_CORRAL_SAFE)

        # Small unverified purple debris (< min_ramp_pixels) without a full ramp -> flagged unknown.
        img_sp = _FakeMaixBinaryImage(320, 240, floor_lab)
        img_sp.fill_rect(140, 150, 14, 14, ramp_lab)
        blobs_sp = extract_blobs_from_maix_image(img_sp, self.cfg, scan_unknown_near=True)
        self.assertTrue(any(b.label == "unknown" for b in blobs_sp))

        # Unknown inside near_drop_roi blocks DROP_PATH_CLEAR.
        img_drop = _FakeMaixBinaryImage(320, 240, floor_lab)
        img_drop.fill_rect(100, 20, 220, 76, red_lab)
        img_drop.fill_rect(100, 96, 220, 24, ramp_lab)
        img_drop.fill_rect(148, 156, 24, 24, green_lab)
        img_drop.fill_rect(145, 40, 16, 14, unknown_lab)
        blobs_drop = extract_blobs_from_maix_image(img_drop, self.cfg, scan_unknown_near=True)
        st_drop = self.proc.process(
            blobs_drop, True, True, TEAM_RED, False,
            mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_closed=True,
        )
        self.assertEqual(st_drop.corral_unknown_cnt, 0)
        self.assertFalse(st_drop.flags & VIS_FLAG_DROP_PATH_CLEAR)

        # Plain floor -> 0 opponent; dark-grey opponent near bottom -> VIS_FLAG_OPPONENT_NEAR.
        img_opp = _FakeMaixBinaryImage(320, 240, floor_lab)
        self.assertEqual([b for b in extract_blobs_from_maix_image(img_opp, self.cfg) if b.label == "opponent"], [])
        img_opp.fill_rect(100, 100, 60, 60, (50, 0, 0))
        blobs_opp = extract_blobs_from_maix_image(img_opp, self.cfg)
        st_opp = self.proc.process(blobs_opp, False, True, TEAM_RED, False)
        self.assertTrue(st_opp.flags & VIS_FLAG_OPPONENT_NEAR)

    def test_drop_baseline_freezes_on_gate_open_and_keeps_push_path_clear(self) -> None:
        proc = RescueVisionProcessor(self.cfg)
        drop_kw = dict(
            camera_near_cmd=True, camera_settled=True, team=TEAM_RED,
            first_green_unlocked=True, max_materials_per_trip=2,
            mission_state=MISSION_DROP_OPEN_AND_PUSH, gate_settled=True,
        )
        home = Blob("red_zone", 100, 20, 220, 60, 13200)
        ramp = Blob("purple_ramp", 100, 80, 220, 22, 4840)
        green = Blob("green", 140, 105, 24, 24, 500)
        black = Blob("black", 170, 150, 24, 24, 480, density=0.83)
        pre = [home, ramp, green, black]

        st_closed = proc.process(pre, gate_closed=True, **drop_kw)
        self.assertTrue(st_closed.flags & VIS_FLAG_DROP_PATH_CLEAR)
        self.assertTrue(st_closed.flags & VIS_FLAG_DROP_BASELINE_READY)
        st_open = proc.process(pre, gate_closed=False, **drop_kw)
        self.assertTrue(st_open.flags & VIS_FLAG_GATE_OPEN_SETTLED_ACK)

        post_1px = [home, ramp, Blob("green", 140, 104, 24, 24, 500), black]
        st_push = proc.process(post_1px, gate_closed=False, drop_pushing=True, **drop_kw)
        self.assertTrue(st_push.flags & VIS_FLAG_DROP_PATH_CLEAR)
        self.assertFalse(st_push.flags & VIS_FLAG_DROP_BASELINE_READY)

        st_haz = proc.process(
            post_1px + [Blob("cyan", 140, 82, 20, 20, 400)], gate_closed=False, drop_pushing=True, **drop_kw
        )
        self.assertFalse(st_haz.flags & VIS_FLAG_DROP_PATH_CLEAR)

    def test_near_drop_path_clear_without_home_or_ramp_blocks_front_cyan(self) -> None:
        cfg = RescueVisionConfig(
            frame_width=320,
            frame_height=224,
            near_corral_roi=[30, 80, 236, 144],
            near_drop_roi=[24, 0, 256, 72],
            vision_backend="hybrid",
            hybrid_lab_unknown_backup=False,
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

        # Unknown speck in front does NOT false-block when hybrid_lab_unknown_backup=False.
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
            vision_backend="hybrid",
            hybrid_lab_unknown_backup=False,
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
        ramp = Blob("purple_ramp", 40, 28, 220, 12, 2640, from_yolo=False)
        inside_zone = front_box("orange", y=4, h=20)    # y2=24 <= 32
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

    def test_spatial_motion_estimator_rejects_exposure_and_short_circuits_when_still(self) -> None:
        est = SpatialMotionEstimator(width=16, height=12)

        def make_stripe_grid(shift_x: int, brightness_offset: float = 0.0) -> list[float]:
            grid = []
            for y in range(12):
                for x in range(16):
                    val = 160.0 if ((x + shift_x) % 4) < 2 else 60.0
                    if (y % 4) < 2:
                        val += 20.0
                    grid.append(val + brightness_offset)
            return grid

        g0 = make_stripe_grid(0)
        g1 = make_stripe_grid(1)
        est.update(g0, 1.0, wheels_moving=True)
        stalled_moving, speed = est.update(g1, 1.1, wheels_moving=True)
        self.assertFalse(stalled_moving)
        self.assertGreaterEqual(speed, 9.0)

        # Stationary wheels short-circuit immediately without reporting stall.
        stalled_idle, speed_idle = est.update(g1, 1.2, wheels_moving=False)
        self.assertFalse(stalled_idle)
        self.assertEqual(speed_idle, 0.0)

        # Exposure shift while stationary with spinning wheels -> stalled.
        est.reset()
        est.update(make_stripe_grid(0, 0.0), 2.0, wheels_moving=True)
        stalled_exp, _ = est.update(make_stripe_grid(0, 35.0), 2.1, wheels_moving=True)
        self.assertTrue(stalled_exp)

        # Checkerboard alias rejection.
        est.reset()
        checker = [180.0 if ((x + y) % 2 == 0) else 40.0 for y in range(12) for x in range(16)]
        est.update(checker, 2.5, wheels_moving=True)
        stalled_chk, speed_chk = est.update(checker, 2.6, wheels_moving=True)
        self.assertTrue(stalled_chk)
        self.assertEqual(speed_chk, 0.0)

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
        stale_frames = [SimpleNamespace(resize=lambda *_: None, tag=f"stale_{i}") for i in range(4)]
        fresh = SimpleNamespace(resize=lambda *_: None, tag="fresh", find_blobs=lambda *a, **kw: [])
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

        def _fake_blobs(frame, *_a, **_k):
            return [Blob("green", 145, 150, 30, 25, 750, 1.0)] if getattr(frame, "tag", "") != "fresh" else []

        with (
            patch.dict(sys.modules, {"maix": fake_maix}),
            patch.object(maix_main, "time", SimpleNamespace(monotonic=iter([0.0] + [1.0 + 0.06 * i for i in range(5)]).__next__)),
            patch.object(maix_main, "extract_blobs_from_maix_image", side_effect=_fake_blobs),
            patch.object(maix_main, "_extract_motion_grid", return_value=[0] * (16 * 12)),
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
        frames = [SimpleNamespace(resize=lambda *_: None, tag=t) for t in tags]
        written2: list[bytes] = []
        fake_maix2 = SimpleNamespace(
            app=SimpleNamespace(need_exit=iter([False] * len(tags) + [True]).__next__),
            camera=SimpleNamespace(Camera=lambda *_a, **_k: SimpleNamespace(read=iter(frames).__next__)),
            display=SimpleNamespace(Display=lambda: SimpleNamespace(width=lambda: 552, height=lambda: 368, show=lambda _: None)),
            pinmap=SimpleNamespace(set_pin_function=lambda *_: None),
            touchscreen=SimpleNamespace(TouchScreen=lambda: SimpleNamespace(read=lambda: (0, 0, False))),
            uart=SimpleNamespace(UART=lambda *_: SimpleNamespace(read=iter(rx_seq).__next__, write=written2.append)),
        )

        def _blobs_by_tag(frame, *_a, **_k):
            if frame.tag == "pre_cyan":
                return [Blob("green", 140, 150, 16, 16, 256, 1.0), Blob("cyan", 120, 150, 10, 10, 100, 1.0)]
            return [Blob("green", 140, 150, 16, 16, 256, 1.0)]

        with (
            patch.dict(sys.modules, {"maix": fake_maix2}),
            patch.object(maix_main, "time", SimpleNamespace(monotonic=iter([0.0] + [1.0 + 0.06 * i for i in range(len(tags))]).__next__)),
            patch.object(maix_main, "extract_blobs_from_maix_image", side_effect=_blobs_by_tag),
            patch.object(maix_main, "_extract_motion_grid", return_value=[0] * (16 * 12)),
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

        with (
            patch.dict(sys.modules, {"maix": fake_maix}),
            patch.object(maix_main, "time", SimpleNamespace(monotonic=iter(mono_seq).__next__)),
            patch.object(maix_main, "extract_blobs_from_maix_image", return_value=[]),
            patch.object(maix_main, "_extract_motion_grid", return_value=[0] * (16 * 12)),
            patch.object(maix_main, "render_touch_overlay"),
        ):
            maix_main.run_maixcam()

        self.assertIn(("B3", "GPIOB3"), pinmap_calls)
        # Startup OFF -> NEAR ON -> FAR OFF -> NEAR ON -> stale OFF -> NEAR ON -> exit cleanup OFF.
        self.assertEqual(gpio_writes, [0, 1, 0, 1, 0, 1, 0])


if __name__ == "__main__":
    unittest.main()
