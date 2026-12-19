"""Closed-loop SIL simulation engine wiring real C++ firmware + real RescueVisionProcessor."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
import random
from typing import Callable, Dict, List, Optional, Tuple

from maixcam.config import RescueVisionConfig
from maixcam.protocol import (
    TEL_FLAG_CAMERA_NEAR,
    TEL_FLAG_CARRYING_CASUALTY,
    TEL_FLAG_CONFIG_LOCKED,
    TEL_FLAG_DROP_PUSHING,
    TEL_FLAG_FIRST_GREEN_UNLOCKED,
    TEL_FLAG_GATE_CLOSED,
    VisionState,
)
from maixcam.vision import RescueVisionProcessor

from .arena import Arena2D, RefereeSnapshot, RuleViolation, StepContactFeedback
from .camera_25d import Camera25D, MaixcamDrainModel, ProjectedView
from .config import ScenarioConfig
from .firmware_bridge import FirmwareStepResult, MISSION_STATE_NAMES, REPO_ROOT, SilFirmwareSession

STATE_PRE_MATCH = 0
STATE_SEARCH_TARGET = 3
STATE_APPROACH_TARGET = 4
STATE_INSPECT_CORRAL = 5
STATE_BACK_OUT_SEPARATE = 6
STATE_FIND_HOME = 8
STATE_APPROACH_HOME = 9
STATE_DROP_OPEN_AND_PUSH = 10
STATE_DROP_BACKOUT_VERIFY = 11
STATE_ESCAPE_RECOVERY = 12
STATE_MATCH_FINISHED = 13
STATE_FAULT_STOP = 14


@dataclass
class SimFrameSnapshot:
    now_ms: int
    match_elapsed_ms: int
    fw: FirmwareStepResult
    vis: Optional[VisionState]
    proj: Optional[ProjectedView]
    contact: StepContactFeedback
    referee: RefereeSnapshot
    corral_gt: Dict[str, int]


@dataclass
class SimRunReport:
    scenario: ScenarioConfig
    launched: bool
    match_elapsed_s: float
    final_state: str
    fault_stop_hit: bool
    fault_stop_from: Optional[str]
    fault_stop_time_s: Optional[float]

    true_score: int
    first_green_legal: bool
    first_green_time_s: Optional[float]
    scored_green: int
    scored_black: int
    scored_orange: int
    fw_delivered_green: int
    fw_delivered_black: int
    fw_delivered_orange: int
    wrong_half_blocks: int
    stranded_on_ramp: int
    cyan_in_zone: int
    blocks_in_opp_zone: int
    phantom_deliveries: int

    trips_to_drop: int
    inspect_attempts: int
    backout_count: int
    escape_count: int
    search_approach_bounces: int
    find_home_approach_bounces: int
    vision_frames_sent: int
    vision_frames_dropped: int
    longest_state_name: str
    longest_state_s: float
    state_time_s: Dict[str, float] = field(default_factory=dict)
    transition_counts: Dict[str, int] = field(default_factory=dict)
    violations: List[RuleViolation] = field(default_factory=list)
    events: List[Tuple[int, str]] = field(default_factory=list)

    @property
    def hard_violations(self) -> List[RuleViolation]:
        return [v for v in self.violations if v.severity == "hard"]

    @property
    def warnings(self) -> List[RuleViolation]:
        return [v for v in self.violations if v.severity != "hard"]


class SilSimulator:
    """Single-match SIL runner using unmodified firmware DLL and maixcam/vision.py."""

    def __init__(
        self,
        scenario: ScenarioConfig,
        vision_config_path: Optional[Path] = None,
    ) -> None:
        self.scenario = scenario
        self.profile = scenario.resolved_profile()
        self.rng = random.Random(scenario.seed)

        cfg_path = vision_config_path or (REPO_ROOT / "maixcam" / "config.json")
        self.vision_cfg = RescueVisionConfig.load(cfg_path)
        self.vision_cfg.validate()

        self.arena = Arena2D(scenario, self.rng)
        self.camera = Camera25D(scenario.geometry, self.profile, self.rng)
        self.drain = MaixcamDrainModel(drain_depth=5)
        self.processor = RescueVisionProcessor(self.vision_cfg)
        self.fw = SilFirmwareSession()

        self.fw.set_config(
            team=scenario.team,
            start_zone=scenario.start_zone,
            run_mode=0,
            max_materials=scenario.max_materials_per_trip,
        )

    def close(self) -> None:
        self.fw.close()

    def run(
        self,
        on_frame: Optional[Callable[[SilSimulator, SimFrameSnapshot], bool]] = None,
    ) -> SimRunReport:
        """Execute full competition match. on_frame(sim, snap) returning False aborts early."""
        dt_ms = self.scenario.physics_dt_ms
        vis_period_ms = self.scenario.vision_period_ms
        hb_period_ms = 200
        tel_period_ms = 50
        max_match_ms = int(round(self.scenario.duration_s * 1000.0))

        contact = StepContactFeedback()
        latest_tel_flags = 0
        latest_mission_state = STATE_PRE_MATCH
        latest_vis: Optional[VisionState] = None
        latest_proj: Optional[ProjectedView] = None
        last_fw: Optional[FirmwareStepResult] = None

        next_hb_ms = 0
        next_tel_ms = 0
        next_vis_ms = 0
        next_launch_try_ms = 450

        launched = False
        match_start_wall_ms: Optional[int] = None
        state_time_ms: Dict[int, int] = {}
        transition_counts: Dict[str, int] = {}
        events: List[Tuple[int, str]] = []

        cur_state_streak_state = STATE_PRE_MATCH
        cur_state_streak_ms = 0
        longest_state_name = "PRE_MATCH"
        longest_state_ms = 0

        trips_to_drop = 0
        inspect_attempts = 0
        backout_count = 0
        escape_count = 0
        search_approach_bounces = 0
        find_home_approach_bounces = 0
        vision_sent = 0
        vision_dropped = 0
        fault_stop_from: Optional[str] = None
        fault_stop_time_ms: Optional[int] = None

        now_ms = 0
        # Allow up to 4 s pre-match settle warmup + match duration + 1 s buffer.
        hard_limit_ms = max_match_ms + 5000

        try:
            while now_ms < hard_limit_ms:
                # 1. Press PA15 once pre-match FAR vision has settled.
                press_btn = False
                if (not launched) and now_ms >= next_launch_try_ms and latest_vis is not None:
                    press_btn = True
                    next_launch_try_ms = now_ms + 200

                gyro_noise = (
                    self.rng.gauss(0.0, self.profile.gyro_noise_rad_s)
                    if self.profile.gyro_noise_rad_s > 0.0
                    else 0.0
                )

                fw_res = self.fw.step(
                    dt_ms,
                    button_pressed=press_btn,
                    blocked_forward=contact.blocked_forward,
                    blocked_reverse=contact.blocked_reverse,
                    blocked_turn=contact.blocked_turn,
                    linear_slip=self.profile.linear_slip,
                    angular_slip=self.profile.angular_slip,
                    yaw_drift_rad_s=contact.yaw_drift_rad_s,
                    ext_load_right_nm=contact.ext_load_right_nm,
                    ext_load_left_nm=contact.ext_load_left_nm,
                    gyro_bias_rad_s=self.profile.gyro_bias_rad_s,
                    gyro_noise_rad_s=gyro_noise,
                )
                last_fw = fw_res
                now_ms = fw_res.now_ms

                # Track exact 1 ms state transitions recorded inside C++.
                for st_from, st_to, st_ms in fw_res.transitions:
                    fn = MISSION_STATE_NAMES.get(st_from, str(st_from))
                    tn = MISSION_STATE_NAMES.get(st_to, str(st_to))
                    key = f"{fn}->{tn}"
                    transition_counts[key] = transition_counts.get(key, 0) + 1
                    events.append((st_ms, key))
                    if st_from == STATE_PRE_MATCH and st_to != STATE_PRE_MATCH:
                        launched = True
                        match_start_wall_ms = st_ms
                    if st_to == STATE_DROP_OPEN_AND_PUSH:
                        trips_to_drop += 1
                    elif st_to == STATE_INSPECT_CORRAL:
                        inspect_attempts += 1
                    elif st_to == STATE_BACK_OUT_SEPARATE:
                        backout_count += 1
                    elif st_to == STATE_ESCAPE_RECOVERY:
                        escape_count += 1
                    elif st_from == STATE_APPROACH_TARGET and st_to == STATE_SEARCH_TARGET:
                        search_approach_bounces += 1
                    elif st_from == STATE_APPROACH_HOME and st_to == STATE_FIND_HOME:
                        find_home_approach_bounces += 1
                    elif st_to == STATE_FAULT_STOP and fault_stop_time_ms is None:
                        fault_stop_from = fn
                        fault_stop_time_ms = st_ms

                # State duration accounting (after launch).
                st = fw_res.mission_state
                if launched and st not in (STATE_MATCH_FINISHED, STATE_FAULT_STOP):
                    state_time_ms[st] = state_time_ms.get(st, 0) + dt_ms
                    if st == cur_state_streak_state:
                        cur_state_streak_ms += dt_ms
                    else:
                        cur_state_streak_state = st
                        cur_state_streak_ms = dt_ms
                    if cur_state_streak_ms > longest_state_ms:
                        longest_state_ms = cur_state_streak_ms
                        longest_state_name = MISSION_STATE_NAMES.get(st, str(st))

                # 2. Step 2D arena physics & competition referee.
                contact = self.arena.step_physics(
                    now_ms=now_ms,
                    dt_ms=dt_ms,
                    dx_local_m=fw_res.dx_local_m,
                    dy_local_m=fw_res.dy_local_m,
                    dtheta_rad=fw_res.dtheta_rad,
                    vx_mps=fw_res.vx_mps,
                    omega_rad_s=fw_res.omega_rad_s,
                    gate_us=fw_res.gate_us,
                )

                # 3. 20 Hz telemetry feedback from DM-MC02 -> MaixCAM drain model.
                if now_ms >= next_tel_ms:
                    next_tel_ms = now_ms + tel_period_ms
                    latest_tel_flags = fw_res.telemetry_status_flags
                    latest_mission_state = fw_res.mission_state
                    self.drain.observe_telemetry(latest_tel_flags)

                # 4. 5 Hz heartbeat MaixCAM -> DM-MC02.
                if now_ms >= next_hb_ms:
                    next_hb_ms = now_ms + hb_period_ms
                    ui_locked = 1 if (latest_tel_flags & TEL_FLAG_CONFIG_LOCKED) else 0
                    self.fw.send_heartbeat(now_ms, 1, ui_locked)

                # 5. 20 Hz virtual camera projection + REAL RescueVisionProcessor.
                if now_ms >= next_vis_ms:
                    next_vis_ms = now_ms + vis_period_ms
                    proj = self.camera.capture(self.arena, fw_res.pitch_us, now_ms, vis_period_ms)
                    latest_proj = proj
                    if not proj.outage_active:
                        eff_cam, eff_gate, eff_pm_gen, eff_gate_gen = self.drain.step_frame(latest_tel_flags)
                        vis_state = self.processor.process(
                            blobs=proj.blobs,
                            camera_near_cmd=bool(latest_tel_flags & TEL_FLAG_CAMERA_NEAR),
                            camera_settled=eff_cam,
                            team=self.scenario.team,
                            first_green_unlocked=bool(latest_tel_flags & TEL_FLAG_FIRST_GREEN_UNLOCKED),
                            carrying_casualty=bool(latest_tel_flags & TEL_FLAG_CARRYING_CASUALTY),
                            max_materials_per_trip=self.scenario.max_materials_per_trip,
                            motion_stalled=False,
                            rear_clear=False,
                            mission_state=latest_mission_state,
                            gate_closed=bool(latest_tel_flags & TEL_FLAG_GATE_CLOSED),
                            gate_settled=eff_gate,
                            drop_pushing=bool(latest_tel_flags & TEL_FLAG_DROP_PUSHING),
                            pre_match_settle_gen=eff_pm_gen,
                            gate_settle_gen=eff_gate_gen,
                        )
                        latest_vis = vis_state
                        if proj.frame_dropped:
                            vision_dropped += 1
                        else:
                            self.fw.send_vision_state(vis_state)
                            vision_sent += 1
                    else:
                        vision_dropped += 1

                if on_frame is not None:
                    snap = SimFrameSnapshot(
                        now_ms=now_ms,
                        match_elapsed_ms=fw_res.match_elapsed_ms,
                        fw=fw_res,
                        vis=latest_vis,
                        proj=latest_proj,
                        contact=contact,
                        referee=self.arena.referee.snapshot(self.arena.blocks),
                        corral_gt=self.arena.corral_ground_truth_counts(),
                    )
                    if not on_frame(self, snap):
                        break

                if launched:
                    if st in (STATE_MATCH_FINISHED, STATE_FAULT_STOP):
                        break
                    if fw_res.match_elapsed_ms >= max_match_ms:
                        break
                elif now_ms >= 5000:
                    # Failed to launch within 5 s of pre-match warmup.
                    break
        finally:
            self.close()

        ref = self.arena.referee.snapshot(self.arena.blocks)
        fw_g = last_fw.delivered_green if last_fw else 0
        fw_b = last_fw.delivered_black if last_fw else 0
        fw_o = last_fw.delivered_orange if last_fw else 0
        fw_total = fw_g + fw_b + fw_o
        ref_scored_total = ref.scored_green + ref.scored_black + ref.scored_orange
        phantom = max(0, fw_total - ref_scored_total)

        first_green_s: Optional[float] = None
        if ref.first_green_time_ms is not None and match_start_wall_ms is not None:
            first_green_s = max(0.0, (ref.first_green_time_ms - match_start_wall_ms) / 1000.0)
        elif ref.first_green_time_ms is not None:
            first_green_s = ref.first_green_time_ms / 1000.0

        fault_time_s: Optional[float] = None
        if fault_stop_time_ms is not None:
            base = match_start_wall_ms if match_start_wall_ms is not None else 0
            fault_time_s = max(0.0, (fault_stop_time_ms - base) / 1000.0)

        final_st = MISSION_STATE_NAMES.get(last_fw.mission_state, str(last_fw.mission_state)) if last_fw else "UNKNOWN"
        elapsed_s = (last_fw.match_elapsed_ms / 1000.0) if last_fw else 0.0

        return SimRunReport(
            scenario=self.scenario,
            launched=launched,
            match_elapsed_s=elapsed_s,
            final_state=final_st,
            fault_stop_hit=(final_st == "FAULT_STOP"),
            fault_stop_from=fault_stop_from,
            fault_stop_time_s=fault_time_s,
            true_score=ref.true_score,
            first_green_legal=ref.first_green_legal,
            first_green_time_s=first_green_s,
            scored_green=ref.scored_green,
            scored_black=ref.scored_black,
            scored_orange=ref.scored_orange,
            fw_delivered_green=fw_g,
            fw_delivered_black=fw_b,
            fw_delivered_orange=fw_o,
            wrong_half_blocks=ref.wrong_half_blocks,
            stranded_on_ramp=ref.stranded_on_ramp,
            cyan_in_zone=ref.cyan_in_zone,
            blocks_in_opp_zone=ref.blocks_in_opp_zone,
            phantom_deliveries=phantom,
            trips_to_drop=trips_to_drop,
            inspect_attempts=inspect_attempts,
            backout_count=backout_count,
            escape_count=escape_count,
            search_approach_bounces=search_approach_bounces,
            find_home_approach_bounces=find_home_approach_bounces,
            vision_frames_sent=vision_sent,
            vision_frames_dropped=vision_dropped,
            longest_state_name=longest_state_name,
            longest_state_s=longest_state_ms / 1000.0,
            state_time_s={
                MISSION_STATE_NAMES.get(k, str(k)): round(v / 1000.0, 2)
                for k, v in sorted(state_time_ms.items(), key=lambda kv: -kv[1])
            },
            transition_counts=transition_counts,
            violations=ref.violations,
            events=events,
        )
