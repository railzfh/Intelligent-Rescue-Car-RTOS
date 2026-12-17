"""MaixCAM touchscreen main runtime loop for Intelligent Rescue Car.

Wiring:
  MaixCAM UART1 A19 (TX) -> DM-MC02 PA10 (USART1_RX)
  MaixCAM UART1 A18 (RX) <- DM-MC02 PA9  (USART1_TX)
  MaixCAM GND            -- DM-MC02 GND  (signals + GND only; power from dedicated 5V BEC)
"""
from __future__ import annotations

from dataclasses import asdict
from importlib.machinery import ModuleSpec
from pathlib import Path
import sys
import time
import types

if not __package__:
    _pkg_dir = str(Path(__file__).resolve().parent)
    _pkg_name = "_maixcam_app"
    _pkg = sys.modules.get(_pkg_name)
    if _pkg is None or list(getattr(_pkg, "__path__", ())) != [_pkg_dir]:
        for _mod_name in [k for k in sys.modules if k == _pkg_name or k.startswith(f"{_pkg_name}.")]:
            del sys.modules[_mod_name]
        _pkg = types.ModuleType(_pkg_name)
        _pkg.__package__ = _pkg_name
        _pkg.__path__ = [_pkg_dir]
        _pkg.__spec__ = ModuleSpec(_pkg_name, loader=None, is_package=True)
        _pkg.__spec__.submodule_search_locations = [_pkg_dir]
        sys.modules[_pkg_name] = _pkg
    __package__ = _pkg_name

from .config import RescueVisionConfig
try:
    from .debug_server import (
        MaixDebugServer,
        apply_config_updates,
        serialize_frame_meta,
    )
except ImportError:
    MaixDebugServer = None  # type: ignore[assignment,misc]
    apply_config_updates = None  # type: ignore[assignment]
    serialize_frame_meta = None  # type: ignore[assignment]
from .protocol import (
    BENCH_SERVO_KEEP,
    BENCH_SERVO_POS_A,
    BENCH_SERVO_POS_B,
    BenchActuatorCmd,
    Heartbeat,
    MODE_BENCH_STRAIGHT,
    MODE_COMPETITION,
    RescueProtocolParser,
    TEAM_BLUE,
    TEAM_RED,
    TEL_FLAG_CAMERA_NEAR,
    TEL_FLAG_CAMERA_SETTLED,
    TEL_FLAG_CARRYING_CASUALTY,
    TEL_FLAG_CONFIG_LOCKED,
    TEL_FLAG_DROP_PUSHING,
    TEL_FLAG_FIRST_GREEN_UNLOCKED,
    TEL_FLAG_GATE_CLOSED,
    TEL_FLAG_GATE_SETTLED,
    TEL_FLAG_PRE_MATCH_GEN_MASK,
    TEL_FLAG_PRE_MATCH_GEN_SHIFT,
    TEL_FLAG_SETTLE_GEN_MASK,
    TEL_FLAG_SETTLE_GEN_SHIFT,
    Telemetry,
    decode_telemetry,
    encode_bench_actuator,
    encode_heartbeat,
    encode_set_config,
    encode_vision_state,
)
from .serial_link import DualSerialTransport, open_serial_link
from .ui import TouchUIController, render_touch_overlay
from .vision import RescueVisionProcessor, SpatialMotionEstimator, extract_blobs_from_maix_image
from .yolo import HybridVisionExtractor, build_hybrid_extractor


def _extract_motion_grid(img, width: int, height: int) -> list[int]:
    from maix import image

    small = img.resize(width, height).to_format(image.Format.FMT_GRAYSCALE)
    return list(small.to_bytes())


_CAMERA_BUFF_NUM = 3  # MaixCDK MMF default camera buffer queue depth
_TELEMETRY_LIGHT_TIMEOUT_S = 1.5  # Turn off fill light if DM-MC02 telemetry stops arriving
_VIEW_NAMES = {0: "TR", 1: "FAR", 2: "NEAR"}
_TARGET_NAMES = {0: "NONE", 1: "GREEN", 2: "BLACK", 3: "ORANGE", 4: "CYAN"}


def _format_blobs_brief(blobs, limit: int = 5) -> str:
    if not blobs:
        return "[]"
    parts = []
    for b in blobs[:limit]:
        if getattr(b, "score", None) is not None:
            parts.append(f"{b.label}({b.x},{b.y},{b.w}x{b.h},{b.score:.2f})")
        else:
            parts.append(f"{b.label}({b.x},{b.y},{b.w}x{b.h},px={b.pixels})")
    if len(blobs) > limit:
        parts.append(f"+{len(blobs) - limit}")
    return "[" + ", ".join(parts) + "]"


def _camera_drain_frames(cam, configured_buff_num: int = _CAMERA_BUFF_NUM) -> int:
    """Return number of reads to discard (queued buffers + 1 in-flight exposure).

    Sipeed's MaixCAM MMF Camera.clear_buff() is a logged no-op, so settle transitions
    must drain queued and in-flight frames via real cam.read() calls and withhold settle
    acknowledgments until a demonstrably fresh capture is obtained.
    """
    raw_depth = getattr(cam, "buff_num", None)
    if callable(raw_depth):
        try:
            raw_depth = raw_depth()
        except Exception:
            raw_depth = None
    depth = configured_buff_num
    if isinstance(raw_depth, int) and not isinstance(raw_depth, bool) and raw_depth > 0:
        depth = max(depth, raw_depth)
    return depth + 1


def _effective_drain_frames(
    cam,
    extractor: HybridVisionExtractor,
    configured_buff_num: int = _CAMERA_BUFF_NUM,
) -> int:
    """Include the extra NPU dual_buff pipeline stage when active."""
    return _camera_drain_frames(cam, configured_buff_num) + extractor.pipeline_delay_frames


def _open_camera(camera_mod, cfg: RescueVisionConfig, extractor: HybridVisionExtractor):
    fmt = extractor.detector.input_format() if extractor.detector is not None else None
    if fmt is not None:
        try:
            return camera_mod.Camera(cfg.frame_width, cfg.frame_height, fmt, buff_num=_CAMERA_BUFF_NUM)
        except TypeError:
            try:
                return camera_mod.Camera(cfg.frame_width, cfg.frame_height, fmt)
            except TypeError:
                pass
    try:
        return camera_mod.Camera(cfg.frame_width, cfg.frame_height, buff_num=_CAMERA_BUFF_NUM)
    except TypeError:
        return camera_mod.Camera(cfg.frame_width, cfg.frame_height)


class FillLightController:
    """Controls MaixCAM-Pro onboard fill light (active-high GPIO, default B3/GPIOB3)."""

    def __init__(
        self,
        pin_name: str = "B3",
        gpio_name: str = "GPIOB3",
        *,
        enabled: bool = True,
        gpio_mod=None,
        pinmap_mod=None,
        err_mod=None,
    ) -> None:
        self.pin_name = pin_name
        self.gpio_name = gpio_name
        self._gpio = None
        self._state = False
        self.available = False
        self.init_error: str | None = None

        if not enabled:
            return
        if gpio_mod is None or pinmap_mod is None:
            self.init_error = "maix.gpio/pinmap unavailable"
            return
        try:
            ret = pinmap_mod.set_pin_function(pin_name, gpio_name)
            if err_mod is not None and ret is not None:
                check_raise = getattr(err_mod, "check_raise", None)
                if callable(check_raise):
                    check_raise(ret, f"set fill light pin {pin_name}->{gpio_name} failed")
                else:
                    err_none = getattr(getattr(err_mod, "Err", None), "ERR_NONE", 0)
                    if ret != err_none:
                        raise RuntimeError(f"set fill light pin {pin_name}->{gpio_name} failed: {ret}")
            elif isinstance(ret, int) and not isinstance(ret, bool) and ret != 0:
                raise RuntimeError(f"set fill light pin {pin_name}->{gpio_name} failed: {ret}")
            mode_out = getattr(getattr(gpio_mod, "Mode", None), "OUT", None)
            self._gpio = gpio_mod.GPIO(gpio_name, mode_out) if mode_out is not None else gpio_mod.GPIO(gpio_name)
            self._gpio.value(0)
            self.available = True
            self._state = False
        except Exception as exc:
            self._gpio = None
            self.available = False
            self._state = False
            self.init_error = str(exc)

    @property
    def is_on(self) -> bool:
        return self._state

    def set_enabled(self, on: bool) -> bool:
        desired = bool(on) and self.available and (self._gpio is not None)
        if desired == self._state:
            return self._state
        try:
            self._gpio.value(1 if desired else 0)
            self._state = desired
        except Exception as exc:
            self.init_error = str(exc)
            self.available = False
            self._state = False
        return self._state

    def close(self) -> None:
        if self._gpio is not None:
            try:
                self._gpio.value(0)
            except Exception:
                pass
        self._state = False


def _apply_debug_command(
    cmd,
    *,
    ui: TouchUIController,
    telemetry: Telemetry,
    cfg: RescueVisionConfig,
    cfg_file: Path,
    light_mode: str,
    fill_light: FillLightController,
    auto_light_desired: bool,
) -> str:
    """Execute one queued HTTP control/config command synchronously on the main loop."""
    if telemetry.status_flags & TEL_FLAG_CONFIG_LOCKED:
        cmd.resolve(409, {"ok": False, "error": "config locked during match"})
        return light_mode

    if cmd.kind == "config":
        if apply_config_updates is None:
            cmd.resolve(501, {"ok": False, "error": "config update handler unavailable"})
            return light_mode
        raw_payload = cmd.payload
        raw_save = raw_payload.get("save", False)
        if not isinstance(raw_save, bool):
            cmd.resolve(400, {"ok": False, "error": "save must be a boolean"})
            return light_mode
        save = raw_save
        updates = raw_payload.get("updates")
        if updates is None:
            updates = {k: v for k, v in raw_payload.items() if k != "save"}
        try:
            applied = apply_config_updates(cfg, updates, save_path=cfg_file if save else None)
            cmd.resolve(200, {"ok": True, "applied": applied, "saved": save})
        except OSError as exc:
            cmd.resolve(500, {"ok": False, "error": f"failed to save config: {exc}"})
        except Exception as exc:
            cmd.resolve(400, {"ok": False, "error": str(exc)})
        return light_mode

    action = str(cmd.payload.get("action", "")).strip().lower()
    if action == "set_team":
        team_val = str(cmd.payload.get("team", "")).strip().lower()
        if team_val == "red":
            ui.config.team = TEAM_RED
        elif team_val == "blue":
            ui.config.team = TEAM_BLUE
        else:
            cmd.resolve(400, {"ok": False, "error": f"invalid team: {team_val!r}"})
            return light_mode
        ui.config.run_mode = MODE_COMPETITION
        ui.config_dirty = True
        cmd.resolve(200, {"ok": True, "team": team_val})
        return light_mode

    if action == "set_zone":
        raw_zone = cmd.payload.get("zone", None)
        if isinstance(raw_zone, (bool, float)) or raw_zone is None:
            zone = -1
        else:
            try:
                zone = int(raw_zone)
            except (TypeError, ValueError):
                zone = -1
        if zone not in (0, 1, 2, 3, 4):
            cmd.resolve(400, {"ok": False, "error": f"zone must be 0..4, got {raw_zone!r}"})
            return light_mode
        ui.config.start_zone = zone
        ui.config_dirty = True
        cmd.resolve(200, {"ok": True, "zone": zone})
        return light_mode

    if action == "set_mode":
        mode_val = str(cmd.payload.get("mode", "")).strip().lower()
        if mode_val in ("match", "competition"):
            ui.config.run_mode = MODE_COMPETITION
        elif mode_val in ("bench", "bench_1m", "bench_straight"):
            ui.config.run_mode = MODE_BENCH_STRAIGHT
        else:
            cmd.resolve(400, {"ok": False, "error": f"invalid mode: {mode_val!r}"})
            return light_mode
        ui.config_dirty = True
        cmd.resolve(200, {"ok": True, "run_mode": ui.config.run_mode})
        return light_mode

    if action == "set_max_mat":
        try:
            count = int(cmd.payload.get("count", 0))
        except (TypeError, ValueError):
            count = 0
        if count not in (1, 2, 3):
            cmd.resolve(400, {"ok": False, "error": f"count must be 1..3, got {count}"})
            return light_mode
        ui.config.max_materials_per_trip = count
        ui.config_dirty = True
        cmd.resolve(200, {"ok": True, "max_materials_per_trip": count})
        return light_mode

    if action == "set_vision_mode":
        backend = str(cmd.payload.get("backend", "")).strip().lower()
        if backend not in ("hybrid", "yolo", "lab"):
            cmd.resolve(400, {"ok": False, "error": f"invalid backend: {backend!r}"})
            return light_mode
        ui.vision_mode = backend
        ui.vision_mode_dirty = True
        cmd.resolve(200, {"ok": True, "vision_mode": backend})
        return light_mode

    if action == "bench_gate":
        if ui.config.run_mode != MODE_BENCH_STRAIGHT:
            cmd.resolve(409, {"ok": False, "error": "bench_gate requires BENCH 1M mode"})
            return light_mode
        state = str(cmd.payload.get("state", "toggle")).strip().lower()
        if state == "open":
            ui.bench_gate_closed = False
        elif state == "closed":
            ui.bench_gate_closed = True
        elif state == "toggle":
            ui.bench_gate_closed = not ui.bench_gate_closed
        else:
            cmd.resolve(400, {"ok": False, "error": f"invalid gate state: {state!r}"})
            return light_mode
        ui.pending_bench_cmd = BenchActuatorCmd(
            gate_cmd=BENCH_SERVO_POS_B if ui.bench_gate_closed else BENCH_SERVO_POS_A,
            pitch_cmd=BENCH_SERVO_KEEP,
        )
        cmd.resolve(200, {"ok": True, "gate_closed": ui.bench_gate_closed})
        return light_mode

    if action == "bench_pitch":
        if ui.config.run_mode != MODE_BENCH_STRAIGHT:
            cmd.resolve(409, {"ok": False, "error": "bench_pitch requires BENCH 1M mode"})
            return light_mode
        state = str(cmd.payload.get("state", "toggle")).strip().lower()
        if state == "far":
            ui.bench_camera_near = False
        elif state == "near":
            ui.bench_camera_near = True
        elif state == "toggle":
            ui.bench_camera_near = not ui.bench_camera_near
        else:
            cmd.resolve(400, {"ok": False, "error": f"invalid pitch state: {state!r}"})
            return light_mode
        ui.pending_bench_cmd = BenchActuatorCmd(
            gate_cmd=BENCH_SERVO_KEEP,
            pitch_cmd=BENCH_SERVO_POS_B if ui.bench_camera_near else BENCH_SERVO_POS_A,
        )
        cmd.resolve(200, {"ok": True, "camera_near": ui.bench_camera_near})
        return light_mode

    if action == "set_light":
        mode_val = str(cmd.payload.get("mode", "")).strip().lower()
        if mode_val not in ("auto", "on", "off"):
            cmd.resolve(400, {"ok": False, "error": f"invalid light mode: {mode_val!r}"})
            return light_mode
        light_mode = mode_val
        if light_mode == "on":
            fill_light.set_enabled(True)
        elif light_mode == "off":
            fill_light.set_enabled(False)
        else:
            fill_light.set_enabled(auto_light_desired)
        cmd.resolve(
            200,
            {
                "ok": True,
                "light_mode": light_mode,
                "light_on": fill_light.is_on,
                "light_available": fill_light.available,
            },
        )
        return light_mode

    cmd.resolve(400, {"ok": False, "error": f"unknown control action: {action!r}"})
    return light_mode


def run_maixcam(config_path: Path | None = None) -> None:
    from maix import app, camera, display, pinmap, touchscreen, uart

    try:
        from maix import gpio as maix_gpio
    except ImportError:
        maix_gpio = None
    try:
        from maix import err as maix_err
    except ImportError:
        maix_err = None

    cfg_file = config_path or (Path(__file__).resolve().parent / "config.json")
    cfg = RescueVisionConfig.load(cfg_file)
    cfg.validate()

    extractor = build_hybrid_extractor(cfg, lab_extractor=extract_blobs_from_maix_image)
    if extractor.fallback_active:
        print(
            f"[maixcam] YOLO unavailable ({extractor.load_error}); falling back to LAB mode.",
            flush=True,
        )
    else:
        print(
            f"[maixcam] vision backend={extractor.active_backend} "
            f"dual_buff={extractor.uses_dual_buff} model={cfg.yolo_model_path}",
            flush=True,
        )

    fill_light = FillLightController(
        cfg.fill_light_pin,
        cfg.fill_light_gpio,
        enabled=cfg.fill_light_on_near,
        gpio_mod=maix_gpio,
        pinmap_mod=pinmap,
        err_mod=maix_err,
    )
    if not cfg.fill_light_on_near:
        print("[maixcam] fill_light=DISABLED", flush=True)
    elif fill_light.available:
        print(
            f"[maixcam] fill_light=ON_NEAR pin={cfg.fill_light_pin}/{cfg.fill_light_gpio}",
            flush=True,
        )
    else:
        print(
            f"[maixcam] fill_light=UNAVAILABLE ({fill_light.init_error})",
            flush=True,
        )

    serial = open_serial_link(cfg, uart, pinmap)
    serial_gen = serial.generation
    print(
        f"[maixcam] serial mode={cfg.serial_mode} active={serial.link_tag} dev={serial.active_device or 'none'}",
        flush=True,
    )

    debug_server = None
    if cfg.debug_server_enabled and MaixDebugServer is not None:
        debug_server = MaixDebugServer(
            host=cfg.debug_server_host,
            port=cfg.debug_server_port,
            config_provider=lambda: asdict(cfg),
        )
        if debug_server.start():
            detected_addr = debug_server.display_address(refresh_interval_s=0.0)
            print(
                f"[maixcam] debug_server=http://{detected_addr} "
                f"(bind={cfg.debug_server_host}:{debug_server.bound_port}, "
                f"udp_discover={debug_server.bound_discovery_port})",
                flush=True,
            )
        else:
            print(
                f"[maixcam] debug_server=UNAVAILABLE ({debug_server.start_error})",
                flush=True,
            )
            debug_server = None

    try:
        cam = _open_camera(camera, cfg, extractor)
        drain_depth = _effective_drain_frames(cam, extractor)
        disp = display.Display()
        ts = touchscreen.TouchScreen()

        ui = TouchUIController(width=disp.width(), height=disp.height(), vision_mode=extractor.active_backend)
        processor = RescueVisionProcessor(cfg)
        motion_estimator = SpatialMotionEstimator(
            width=cfg.motion_grid_w,
            height=cfg.motion_grid_h,
            min_texture_std=cfg.motion_min_texture_std,
            static_sad_max=cfg.motion_static_sad_max,
            min_cells_per_s=cfg.motion_min_cells_per_s,
        )
        parser = RescueProtocolParser()
        telemetry = Telemetry()

        tx_seq = 0
        start_s = time.monotonic()
        last_loop_s = start_s
        fps_ema = 0.0
        last_hb_s = 0.0
        last_cfg_s = 0.0
        last_vis_s = 0.0
        last_tel_s = -1e9
        last_motion_s = -1e9
        last_disp_s = -1e9
        last_log_s = -1e9
        last_debug_meta_s = -1e9
        light_mode = "auto"
        motion_stalled = False
        prev_camera_near = False
        prev_camera_settled = False
        prev_gate_open_settled = False
        prev_gate_closed_settled = False
        fenced_pre_match_gen = 0
        fenced_gate_close_gen = 0
        fenced_gate_open_gen = 0
        pre_match_drain_remaining = 0
        gate_close_drain_remaining = 0
        gate_open_drain_remaining = 0
        cam_settle_drain_remaining = drain_depth
        gate_settle_drain_remaining = 0

        def _observe_telemetry(tel: Telemetry) -> None:
            nonlocal prev_camera_near, prev_camera_settled
            nonlocal prev_gate_open_settled, prev_gate_closed_settled
            nonlocal fenced_pre_match_gen, fenced_gate_close_gen, fenced_gate_open_gen
            nonlocal pre_match_drain_remaining, gate_close_drain_remaining, gate_open_drain_remaining
            nonlocal cam_settle_drain_remaining, gate_settle_drain_remaining

            cam_near = bool(tel.status_flags & TEL_FLAG_CAMERA_NEAR)
            cam_settled = bool(tel.status_flags & TEL_FLAG_CAMERA_SETTLED)
            g_closed = bool(tel.status_flags & TEL_FLAG_GATE_CLOSED)
            g_settled = bool(tel.status_flags & TEL_FLAG_GATE_SETTLED)
            g_open_settled = (not g_closed) and g_settled
            g_closed_settled = g_closed and g_settled
            tel_gen = (tel.status_flags & TEL_FLAG_SETTLE_GEN_MASK) >> TEL_FLAG_SETTLE_GEN_SHIFT

            if cam_near != prev_camera_near or not cam_settled:
                motion_estimator.reset()
                cam_settle_drain_remaining = drain_depth
                prev_camera_near = cam_near
            elif cam_settled and not prev_camera_settled:
                cam_settle_drain_remaining = drain_depth
            prev_camera_settled = cam_settled

            if not g_settled:
                gate_settle_drain_remaining = 0
            elif (g_open_settled and not prev_gate_open_settled) or (g_closed_settled and not prev_gate_closed_settled):
                gate_settle_drain_remaining = drain_depth
            prev_gate_open_settled = g_open_settled
            prev_gate_closed_settled = g_closed_settled

            pm_ready = (not cam_near) and cam_settled and g_open_settled and (1 <= tel_gen <= 3)
            if not pm_ready:
                fenced_pre_match_gen = 0
                pre_match_drain_remaining = 0
            elif tel_gen != fenced_pre_match_gen:
                fenced_pre_match_gen = tel_gen
                pre_match_drain_remaining = drain_depth

            gc_ready = cam_near and cam_settled and g_closed_settled and (1 <= tel_gen <= 3)
            if not gc_ready:
                fenced_gate_close_gen = 0
                gate_close_drain_remaining = 0
            elif tel_gen != fenced_gate_close_gen:
                fenced_gate_close_gen = tel_gen
                gate_close_drain_remaining = drain_depth

            go_ready = cam_near and cam_settled and g_open_settled and (1 <= tel_gen <= 3)
            if not go_ready:
                fenced_gate_open_gen = 0
                gate_open_drain_remaining = 0
            elif tel_gen != fenced_gate_open_gen:
                fenced_gate_open_gen = tel_gen
                gate_open_drain_remaining = drain_depth

        while not app.need_exit():
            now_s = time.monotonic()
            uptime_ms = int((now_s - start_s) * 1000.0)

            # 1. Service USB/UART link and read incoming telemetry frames from DM-MC02 in burst order
            #    so a transient settle/pitch/gate transition within one serial.read() always re-arms drain.
            serial.service(now_s)
            raw = serial.read(now_s)
            if serial.generation != serial_gen:
                serial_gen = serial.generation
                parser.reset()
                print(
                    f"[maixcam] serial switched active={serial.link_tag} dev={serial.active_device or 'none'}",
                    flush=True,
                )
            if raw:
                for frame in parser.feed(raw):
                    tel = decode_telemetry(frame)
                    if tel is not None:
                        serial.mark_rx_valid(now_s)
                        last_tel_s = now_s
                        telemetry = tel
                        _observe_telemetry(tel)

            camera_near = bool(telemetry.status_flags & TEL_FLAG_CAMERA_NEAR)
            camera_settled = bool(telemetry.status_flags & TEL_FLAG_CAMERA_SETTLED)
            config_locked = bool(telemetry.status_flags & TEL_FLAG_CONFIG_LOCKED)
            telemetry_fresh = (now_s - last_tel_s) <= _TELEMETRY_LIGHT_TIMEOUT_S
            prev_light_on = fill_light.is_on
            if config_locked and light_mode != "auto":
                light_mode = "auto"
            if debug_server is not None:
                debug_server.set_config_locked(config_locked)
                for pending_cmd in debug_server.pop_commands():
                    light_mode = _apply_debug_command(
                        pending_cmd,
                        ui=ui,
                        telemetry=telemetry,
                        cfg=cfg,
                        cfg_file=cfg_file,
                        light_mode=light_mode,
                        fill_light=fill_light,
                        auto_light_desired=(cfg.fill_light_on_near and camera_near and telemetry_fresh),
                    )

            if light_mode == "on":
                desired_light = True
            elif light_mode == "off":
                desired_light = False
            else:
                desired_light = cfg.fill_light_on_near and camera_near and telemetry_fresh
            fill_light.set_enabled(desired_light)
            if fill_light.is_on != prev_light_on:
                print(
                    f"[maixcam] fill_light={'ON' if fill_light.is_on else 'OFF'} mode={light_mode}",
                    flush=True,
                )

            first_green_unlocked = bool(telemetry.status_flags & TEL_FLAG_FIRST_GREEN_UNLOCKED)
            carrying_casualty = bool(telemetry.status_flags & TEL_FLAG_CARRYING_CASUALTY)
            gate_closed = bool(telemetry.status_flags & TEL_FLAG_GATE_CLOSED)
            gate_settled = bool(telemetry.status_flags & TEL_FLAG_GATE_SETTLED)
            gate_open_settled = (not gate_closed) and gate_settled
            gate_closed_settled = gate_closed and gate_settled
            drop_pushing = bool(telemetry.status_flags & TEL_FLAG_DROP_PUSHING)
            tel_settle_gen = (telemetry.status_flags & TEL_FLAG_SETTLE_GEN_MASK) >> TEL_FLAG_SETTLE_GEN_SHIFT
            wheels_moving = abs(telemetry.vx_mm_s) > 35 or abs(telemetry.omega_mrad_s) > 250
            pre_match_ready_state = (
                (not camera_near)
                and camera_settled
                and gate_open_settled
                and (1 <= tel_settle_gen <= 3)
            )
            gate_close_ready_state = (
                camera_near
                and camera_settled
                and gate_closed_settled
                and (1 <= tel_settle_gen <= 3)
            )
            gate_open_ready_state = (
                camera_near
                and camera_settled
                and gate_open_settled
                and (1 <= tel_settle_gen <= 3)
            )

            # 2. Capture frame; while draining buffered/in-flight pre-settle frames, withhold settled
            #    camera/gate/cycle-gen acknowledgments so a pre-settle frame can NEVER authorize launch, close, or push.
            img = cam.read()
            if img is None:
                continue

            draining_cam = cam_settle_drain_remaining > 0
            if draining_cam:
                cam_settle_drain_remaining -= 1

            draining_gate = gate_settle_drain_remaining > 0
            if draining_gate:
                gate_settle_drain_remaining -= 1

            draining_pre_match = pre_match_drain_remaining > 0
            if draining_pre_match:
                pre_match_drain_remaining -= 1

            draining_gate_close = gate_close_drain_remaining > 0
            if draining_gate_close:
                gate_close_drain_remaining -= 1

            draining_gate_open = gate_open_drain_remaining > 0
            if draining_gate_open:
                gate_open_drain_remaining -= 1

            effective_camera_settled = camera_settled and (not draining_cam) and (not draining_pre_match)
            effective_gate_settled = (
                gate_settled
                and (not draining_gate)
                and (not draining_pre_match)
                and (not draining_gate_close)
                and (not draining_gate_open)
            )
            if (
                pre_match_ready_state
                and effective_camera_settled
                and effective_gate_settled
                and fenced_pre_match_gen == tel_settle_gen
            ):
                effective_pre_match_gen = tel_settle_gen
            else:
                effective_pre_match_gen = 0

            if (
                gate_close_ready_state
                and effective_camera_settled
                and effective_gate_settled
                and fenced_gate_close_gen == tel_settle_gen
            ):
                effective_gate_settle_gen = tel_settle_gen
            elif (
                gate_open_ready_state
                and effective_camera_settled
                and effective_gate_settled
                and fenced_gate_open_gen == tel_settle_gen
            ):
                effective_gate_settle_gen = tel_settle_gen
            else:
                effective_gate_settle_gen = 0

            blobs, aligned_img, frame_ready = extractor.extract(
                img,
                scan_unknown_near=(camera_near and effective_camera_settled),
            )
            if not frame_ready:
                # Cold-start priming frame under YOLO dual_buff=True; wait for aligned frame.
                continue

            loop_dt = max(1e-3, now_s - last_loop_s)
            last_loop_s = now_s
            inst_fps = 1.0 / loop_dt
            fps_ema = inst_fps if fps_ema <= 0.0 else (0.85 * fps_ema + 0.15 * inst_fps)

            if cfg.enable_motion_stall_estimator and effective_camera_settled and wheels_moving:
                if now_s - last_motion_s >= 0.10:
                    last_motion_s = now_s
                    grid = _extract_motion_grid(aligned_img, cfg.motion_grid_w, cfg.motion_grid_h)
                    motion_stalled, _ = motion_estimator.update(grid, now_s, wheels_moving=True)
            else:
                motion_estimator.reset()
                motion_stalled = False

            vision_state = processor.process(
                blobs=blobs,
                aligned_img=aligned_img,
                camera_near_cmd=camera_near,
                camera_settled=effective_camera_settled,
                team=telemetry.team if telemetry.team else ui.config.team,
                first_green_unlocked=first_green_unlocked,
                carrying_casualty=carrying_casualty,
                max_materials_per_trip=telemetry.max_materials_per_trip or ui.config.max_materials_per_trip,
                motion_stalled=motion_stalled,
                rear_clear=False,
                mission_state=telemetry.mission_state,
                gate_closed=gate_closed,
                gate_settled=effective_gate_settled,
                drop_pushing=drop_pushing,
                pre_match_settle_gen=effective_pre_match_gen,
                gate_settle_gen=effective_gate_settle_gen,
            )

            # 3. Poll touchscreen (locked automatically once MC02 confirms launch).
            tx, ty, pressed = ts.read()
            touch_evt = ui.handle_touch(tx, ty, bool(pressed), telemetry)
            if ui.vision_mode_dirty and not (telemetry.status_flags & TEL_FLAG_CONFIG_LOCKED):
                ui.vision_mode_dirty = False
                try:
                    extractor.set_backend(ui.vision_mode)
                except RuntimeError:
                    ui.vision_mode = extractor.active_backend
                drain_depth = _effective_drain_frames(cam, extractor)
                motion_estimator.reset()
                cam_settle_drain_remaining = drain_depth

            if debug_server is not None and serialize_frame_meta is not None:
                if debug_server.has_snapshot_waiters or (now_s - last_debug_meta_s) >= 0.20:
                    last_debug_meta_s = now_s
                    debug_meta = serialize_frame_meta(
                        uptime_ms=uptime_ms,
                        fps=fps_ema,
                        backend_tag=extractor.status_tag,
                        link_tag=serial.link_tag,
                        serial_device=serial.active_device,
                        cfg=cfg,
                        telemetry=telemetry,
                        vision_state=vision_state,
                        blobs=blobs,
                        ui=ui,
                        light_mode=light_mode,
                        light_on=fill_light.is_on,
                        light_available=fill_light.available,
                        processor=processor,
                    )
                    debug_server.publish_frame(aligned_img, debug_meta)

            # 4. Transmit protocol frames at controlled rates (20 Hz vision, 5 Hz heartbeat/config).
            if now_s - last_hb_s >= 0.20:
                last_hb_s = now_s
                ui_state = 1 if (telemetry.status_flags & TEL_FLAG_CONFIG_LOCKED) else 0
                serial.write(encode_heartbeat(tx_seq, Heartbeat(uptime_ms, 1, ui_state, 0)), now_s)
                tx_seq = (tx_seq + 1) & 0xFF

            if not (telemetry.status_flags & TEL_FLAG_CONFIG_LOCKED):
                if ui.config_dirty or (now_s - last_cfg_s >= 0.25):
                    last_cfg_s = now_s
                    ui.config_dirty = False
                    serial.write(encode_set_config(tx_seq, ui.config), now_s)
                    tx_seq = (tx_seq + 1) & 0xFF
                bench_cmd = ui.pop_bench_cmd()
                if bench_cmd is not None:
                    serial.write(encode_bench_actuator(tx_seq, bench_cmd), now_s)
                    tx_seq = (tx_seq + 1) & 0xFF

            if now_s - last_vis_s >= 0.05:
                last_vis_s = now_s
                vis_pkt = encode_vision_state(tx_seq, vision_state)
                serial.write(vis_pkt, now_s)
                tx_seq = (tx_seq + 1) & 0xFF
                if now_s - last_log_s >= 0.50:
                    last_log_s = now_s
                    vname = _VIEW_NAMES.get(vision_state.camera_view, str(vision_state.camera_view))
                    tname = _TARGET_NAMES.get(vision_state.target_type, str(vision_state.target_type))
                    print(
                        f"[vis] {extractor.status_tag} {fps_ema:.1f}fps {serial.link_tag} | "
                        f"view={vname} light={'ON' if fill_light.is_on else 'OFF'} "
                        f"tgt={tname} err={vision_state.target_err_x_mrad}mrad "
                        f"y2={vision_state.target_bottom_y} conf={vision_state.confidence} | "
                        f"home={vision_state.home_err_x_mrad}mrad/y2={vision_state.home_bottom_y} | "
                        f"corral G{vision_state.corral_green_cnt} B{vision_state.corral_black_cnt} "
                        f"O{vision_state.corral_orange_cnt} C{vision_state.corral_cyan_cnt} "
                        f"U{vision_state.corral_unknown_cnt} | flags=0x{vision_state.flags:04x} | "
                        f"blobs={_format_blobs_brief(blobs)}",
                        flush=True,
                    )
                    print(f"[tx] {vis_pkt.hex(' ')}", flush=True)

            # 5. Render camera feed + detections + calibrated ROIs + touchscreen UI.
            #    Throttle software resize/overlay redraws (10 Hz while match-locked, 20 Hz in setup)
            #    so CPU time goes to capture, inference, and 20 Hz protocol TX.
            config_locked_disp = bool(telemetry.status_flags & TEL_FLAG_CONFIG_LOCKED)
            disp_interval = 0.10 if config_locked_disp else 0.05
            if touch_evt is not None or (now_s - last_disp_s) >= disp_interval:
                last_disp_s = now_s
                disp_img = aligned_img.resize(disp.width(), disp.height())
                backend_tag = f"{extractor.status_tag} {fps_ema:.0f}fps {serial.link_tag}"
                debug_addr = (
                    debug_server.display_address()
                    if (debug_server is not None and not config_locked_disp)
                    else ""
                )
                render_touch_overlay(
                    disp_img,
                    ui,
                    telemetry,
                    blobs=blobs,
                    cfg=cfg,
                    backend_tag=backend_tag,
                    debug_addr=debug_addr,
                )
                disp.show(disp_img)
    finally:
        if debug_server is not None:
            debug_server.stop()
        fill_light.close()
        serial.close()


if __name__ == "__main__":
    run_maixcam()
