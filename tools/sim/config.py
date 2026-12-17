"""Configuration dataclasses and dirty-environment disturbance profiles for SIL simulation."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Tuple


@dataclass(frozen=True)
class RobotGeometry:
    """Physical robot, corral, block, and single-axis camera geometry (all in mm / deg)."""

    chassis_rear_mm: float = -115.0
    chassis_front_mm: float = 115.0
    chassis_half_w_mm: float = 110.0

    # Real-car asymmetric corral geometry (measured from top-down hardware photo + CAD):
    # - Fixed left bar (always at ground height): 85 mm inner length + 20 mm rightward front hook.
    # - Movable L-shaped right+front bar (single pitch servo): 100 mm right inner length x 150 mm front bar,
    #   lifting together above block height when gate is open (gate_us > gate_closed_threshold_us).
    # - Simplifications: centered laterally (corral_y_offset_mm=0), flat front chassis push face (100 mm depth),
    #   binary open/close lift threshold, and uniform 6 mm bar thickness.
    corral_front_mm: float = 215.0  # chassis_front_mm (115) + 100 mm inner depth
    corral_inner_half_w_mm: float = 80.0  # 160 mm inner width (150 mm front bar + ~10 mm left-corner overlap)
    corral_bar_thick_mm: float = 6.0
    corral_y_offset_mm: float = 12.0  # calibrated from real MaixCAM NEAR snaps (corral sits ~12 mm left of optical axis)
    left_bar_inner_len_mm: float = 85.0  # 8.5 cm from rear shoulder to hook inner face
    left_hook_inward_mm: float = 20.0  # ~2 cm rightward inward hook at front tip of fixed left bar
    left_hook_thick_mm: float = 8.0
    front_bar_clear_len_mm: float = 150.0  # 15 cm movable front cross-bar from right inner wall
    gate_closed_threshold_us: int = 1750

    @property
    def left_wall_y_inner(self) -> float:
        return self.corral_y_offset_mm + self.corral_inner_half_w_mm

    @property
    def right_wall_y_inner(self) -> float:
        return self.corral_y_offset_mm - self.corral_inner_half_w_mm

    @property
    def left_hook_x_inner(self) -> float:
        return self.chassis_front_mm + self.left_bar_inner_len_mm

    @property
    def left_hook_x_outer(self) -> float:
        return self.left_hook_x_inner + self.left_hook_thick_mm

    @property
    def front_bar_x_outer(self) -> float:
        return self.corral_front_mm + self.corral_bar_thick_mm

    block_size_mm: float = 50.0
    block_height_mm: float = 50.0

    # Single-axis MaixCAM mount calibrated jointly across real FAR (1310 us) & NEAR (1000 us)
    # snapshots (build/maixcam_snaps):
    # - Real 320x224 (10:7 crop of 16:9 GC4653 sensor) effective HFOV = 57.0 deg (VFOV = 41.6 deg, fx = 294.6 px).
    # - FAR view true horizon y = +4 px (pitch_far_down_deg = 20.1 deg), purple ramp at lx~248 mm hits y=223.
    # - NEAR view pitch_near_down_deg = 50.2 deg (delta = 30.1 deg), white corral front bar at u=[39,250], y=78.
    # - Firmware endpoints in this branch remain 1300/900 us, mapped directly to the real 20.1/50.2 deg poses.
    camera_x_mm: float = 52.0
    camera_height_mm: float = 183.0
    camera_hfov_deg: float = 57.0
    frame_width: int = 320
    frame_height: int = 224
    pitch_far_us: int = 1300
    pitch_far_down_deg: float = 20.1
    pitch_near_us: int = 900
    pitch_near_down_deg: float = 50.2

    def pitch_down_deg_from_us(self, pitch_us: int) -> float:
        slope = (self.pitch_near_down_deg - self.pitch_far_down_deg) / float(
            self.pitch_far_us - self.pitch_near_us
        )
        return self.pitch_far_down_deg + (self.pitch_far_us - pitch_us) * slope


@dataclass(frozen=True)
class DisturbanceProfile:
    """Dirty-environment stress parameters designed to punish brittle/over-conservative logic."""

    name: str
    description: str

    # Chassis & arena floor disturbances
    linear_slip: float = 0.0
    angular_slip: float = 0.15
    heading_drift_rad_s: float = 0.0
    bump_yaw_kick_rad_s: float = 0.0
    ramp_drag_nm: float = 0.08
    ramp_slope_repel_mps: float = 0.04
    random_snag_prob_per_s: float = 0.0
    random_snag_dur_ms: Tuple[int, int] = (350, 850)
    gyro_bias_rad_s: float = 0.0
    gyro_noise_rad_s: float = 0.0

    # Vision & link disturbances
    frame_drop_prob: float = 0.0
    outage_prob_per_s: float = 0.0
    outage_dur_ms: Tuple[int, int] = (200, 500)
    extra_delay_frames: int = 0
    bbox_jitter_px: float = 0.0
    target_miss_prob: float = 0.0
    wrong_class_prob: float = 0.0
    cyan_miss_prob: float = 0.0
    zone_miss_prob: float = 0.0
    zone_divider_noise_px: float = 0.0
    ramp_occlude_prob: float = 0.0

    # Initial & adversarial perturbations
    start_yaw_noise_deg: float = 0.0
    block_pos_jitter_mm: float = 0.0
    opponent_mode: str = "none"  # none, patrol, aggressive, zone_blocker, wedge_rammer, wide_plow, collector, zone_harasser
    opponent_shape: str = "box"  # box, wedge, wide_plow
    opponent_detect_prob: float = 1.0  # 0.0 = YOLO completely unable to recognize opponent robot
    opponent_false_class_prob: float = 0.0  # prob an unrecognized opponent triggers a false block class (black/orange)


DISTURBANCE_PROFILES: Dict[str, DisturbanceProfile] = {
    "clean": DisturbanceProfile(
        name="clean",
        description="Nominal baseline: light realistic skid-steer slip, clean detections, no opponent.",
        linear_slip=0.04,
        angular_slip=0.18,
        ramp_drag_nm=0.10,
        ramp_slope_repel_mps=0.03,
        extra_delay_frames=0,
    ),
    "mild_real": DisturbanceProfile(
        name="mild_real",
        description="Typical real lab floor: moderate slip, speed-bump kick, 6% jitter/drops, 1-frame lag.",
        linear_slip=0.08,
        angular_slip=0.28,
        heading_drift_rad_s=0.04,
        bump_yaw_kick_rad_s=0.35,
        ramp_drag_nm=0.16,
        ramp_slope_repel_mps=0.05,
        gyro_bias_rad_s=0.0012,
        gyro_noise_rad_s=0.02,
        frame_drop_prob=0.06,
        outage_prob_per_s=0.012,
        outage_dur_ms=(200, 550),
        extra_delay_frames=1,
        bbox_jitter_px=3.0,
        target_miss_prob=0.06,
        wrong_class_prob=0.01,
        cyan_miss_prob=0.02,
        zone_miss_prob=0.04,
        zone_divider_noise_px=4.0,
        ramp_occlude_prob=0.10,
        start_yaw_noise_deg=6.0,
        block_pos_jitter_mm=6.0,
    ),
    "dirty_stress": DisturbanceProfile(
        name="dirty_stress",
        description="Harsh competition conditions: heavy skid-steer slip, random snags, >800ms vision glitches, glare/misclass.",
        linear_slip=0.15,
        angular_slip=0.45,
        heading_drift_rad_s=0.09,
        bump_yaw_kick_rad_s=0.70,
        ramp_drag_nm=0.28,
        ramp_slope_repel_mps=0.08,
        random_snag_prob_per_s=0.025,
        random_snag_dur_ms=(450, 950),
        gyro_bias_rad_s=0.0030,
        gyro_noise_rad_s=0.04,
        frame_drop_prob=0.16,
        outage_prob_per_s=0.030,
        outage_dur_ms=(350, 950),
        extra_delay_frames=2,
        bbox_jitter_px=6.0,
        target_miss_prob=0.16,
        wrong_class_prob=0.035,
        cyan_miss_prob=0.06,
        zone_miss_prob=0.10,
        zone_divider_noise_px=9.0,
        ramp_occlude_prob=0.30,
        start_yaw_noise_deg=12.0,
        block_pos_jitter_mm=12.0,
    ),
    "adversarial_opp": DisturbanceProfile(
        name="adversarial_opp",
        description="Dirty stress + active opponent robot contesting the central cluster and lanes.",
        linear_slip=0.14,
        angular_slip=0.42,
        heading_drift_rad_s=0.08,
        bump_yaw_kick_rad_s=0.60,
        ramp_drag_nm=0.25,
        ramp_slope_repel_mps=0.07,
        random_snag_prob_per_s=0.02,
        random_snag_dur_ms=(400, 850),
        gyro_bias_rad_s=0.0022,
        gyro_noise_rad_s=0.035,
        frame_drop_prob=0.12,
        outage_prob_per_s=0.025,
        outage_dur_ms=(300, 900),
        extra_delay_frames=2,
        bbox_jitter_px=5.5,
        target_miss_prob=0.14,
        wrong_class_prob=0.03,
        cyan_miss_prob=0.05,
        zone_miss_prob=0.08,
        zone_divider_noise_px=8.0,
        ramp_occlude_prob=0.25,
        start_yaw_noise_deg=10.0,
        block_pos_jitter_mm=10.0,
        opponent_mode="patrol",
    ),
    "opp_wedge_blind": DisturbanceProfile(
        name="opp_wedge_blind",
        description="1v1 sharp-wedge opponent: 1 opening blitz to split center pile, then normal scoring; YOLO 0% detect.",
        linear_slip=0.10,
        angular_slip=0.32,
        heading_drift_rad_s=0.05,
        bump_yaw_kick_rad_s=0.45,
        ramp_drag_nm=0.18,
        ramp_slope_repel_mps=0.06,
        gyro_bias_rad_s=0.0015,
        gyro_noise_rad_s=0.025,
        frame_drop_prob=0.08,
        outage_prob_per_s=0.015,
        outage_dur_ms=(220, 600),
        extra_delay_frames=1,
        bbox_jitter_px=4.0,
        target_miss_prob=0.08,
        wrong_class_prob=0.015,
        cyan_miss_prob=0.03,
        zone_miss_prob=0.05,
        zone_divider_noise_px=5.0,
        ramp_occlude_prob=0.15,
        start_yaw_noise_deg=8.0,
        block_pos_jitter_mm=8.0,
        opponent_mode="wedge_rammer",
        opponent_shape="wedge",
        opponent_detect_prob=0.0,
        opponent_false_class_prob=0.08,
    ),
    "opp_plow_blind": DisturbanceProfile(
        name="opp_plow_blind",
        description="1v1 290 mm wide-plow opponent bulldozing clusters into its own zone; YOLO 0% detect.",
        linear_slip=0.10,
        angular_slip=0.32,
        heading_drift_rad_s=0.05,
        bump_yaw_kick_rad_s=0.45,
        ramp_drag_nm=0.18,
        ramp_slope_repel_mps=0.06,
        gyro_bias_rad_s=0.0015,
        gyro_noise_rad_s=0.025,
        frame_drop_prob=0.08,
        outage_prob_per_s=0.015,
        outage_dur_ms=(220, 600),
        extra_delay_frames=1,
        bbox_jitter_px=4.0,
        target_miss_prob=0.08,
        wrong_class_prob=0.015,
        cyan_miss_prob=0.03,
        zone_miss_prob=0.05,
        zone_divider_noise_px=5.0,
        ramp_occlude_prob=0.15,
        start_yaw_noise_deg=8.0,
        block_pos_jitter_mm=8.0,
        opponent_mode="wide_plow",
        opponent_shape="wide_plow",
        opponent_detect_prob=0.0,
        opponent_false_class_prob=0.08,
    ),
    "opp_collector_blind": DisturbanceProfile(
        name="opp_collector_blind",
        description="1v1 competing collector robot scoring green then orange/black blocks; YOLO 0% detect.",
        linear_slip=0.10,
        angular_slip=0.32,
        heading_drift_rad_s=0.05,
        bump_yaw_kick_rad_s=0.45,
        ramp_drag_nm=0.18,
        ramp_slope_repel_mps=0.06,
        gyro_bias_rad_s=0.0015,
        gyro_noise_rad_s=0.025,
        frame_drop_prob=0.08,
        outage_prob_per_s=0.015,
        outage_dur_ms=(220, 600),
        extra_delay_frames=1,
        bbox_jitter_px=4.0,
        target_miss_prob=0.08,
        wrong_class_prob=0.015,
        cyan_miss_prob=0.03,
        zone_miss_prob=0.05,
        zone_divider_noise_px=5.0,
        ramp_occlude_prob=0.15,
        start_yaw_noise_deg=8.0,
        block_pos_jitter_mm=8.0,
        opponent_mode="collector",
        opponent_shape="box",
        opponent_detect_prob=0.0,
        opponent_false_class_prob=0.05,
    ),
    "opp_stuck_mid_blind": DisturbanceProfile(
        name="opp_stuck_mid_blind",
        description="1v1 poorly-coded opponent driving into midfield then getting stuck twitching/spinning; YOLO 0% detect.",
        linear_slip=0.10,
        angular_slip=0.32,
        heading_drift_rad_s=0.05,
        bump_yaw_kick_rad_s=0.45,
        ramp_drag_nm=0.18,
        ramp_slope_repel_mps=0.06,
        gyro_bias_rad_s=0.0015,
        gyro_noise_rad_s=0.025,
        frame_drop_prob=0.08,
        outage_prob_per_s=0.015,
        outage_dur_ms=(220, 600),
        extra_delay_frames=1,
        bbox_jitter_px=4.0,
        target_miss_prob=0.08,
        wrong_class_prob=0.015,
        cyan_miss_prob=0.03,
        zone_miss_prob=0.05,
        zone_divider_noise_px=5.0,
        ramp_occlude_prob=0.15,
        start_yaw_noise_deg=8.0,
        block_pos_jitter_mm=8.0,
        opponent_mode="stuck_mid",
        opponent_shape="box",
        opponent_detect_prob=0.0,
        opponent_false_class_prob=0.06,
    ),
    "opp_harasser_blind": DisturbanceProfile(
        name="opp_harasser_blind",
        description="1v1 lane-blocking harasser patrolling in front of our safe zone under dirty stress; YOLO 0% detect.",
        linear_slip=0.13,
        angular_slip=0.38,
        heading_drift_rad_s=0.07,
        bump_yaw_kick_rad_s=0.55,
        ramp_drag_nm=0.22,
        ramp_slope_repel_mps=0.07,
        random_snag_prob_per_s=0.015,
        random_snag_dur_ms=(350, 750),
        gyro_bias_rad_s=0.0022,
        gyro_noise_rad_s=0.030,
        frame_drop_prob=0.10,
        outage_prob_per_s=0.020,
        outage_dur_ms=(250, 750),
        extra_delay_frames=1,
        bbox_jitter_px=5.0,
        target_miss_prob=0.11,
        wrong_class_prob=0.025,
        cyan_miss_prob=0.04,
        zone_miss_prob=0.07,
        zone_divider_noise_px=7.0,
        ramp_occlude_prob=0.20,
        start_yaw_noise_deg=10.0,
        block_pos_jitter_mm=10.0,
        opponent_mode="zone_harasser",
        opponent_shape="box",
        opponent_detect_prob=0.0,
        opponent_false_class_prob=0.06,
    ),
}


@dataclass(frozen=True)
class ScenarioConfig:
    """Full simulation run specification."""

    team: int = 1  # 1 = RED (North safe zone), 2 = BLUE (South safe zone)
    start_zone: int = 1  # 1=Z1(NW), 2=Z2(NE), 3=Z3(SW), 4=Z4(SE)
    max_materials_per_trip: int = 1  # 1..3 (LOAD:1..3)
    layout: str = "official_cluster"  # official_cluster, phase1_greens, scattered_midgame, cyan_trap
    profile_name: str = "clean"
    seed: int = 42
    duration_s: float = 180.0
    physics_dt_ms: int = 20
    vision_period_ms: int = 50
    start_heading_mode: str = "depth"  # depth (Z1/Z2->S, Z3/Z4->N), center (aim at center), side (along N/S wall)
    geometry: RobotGeometry = field(default_factory=RobotGeometry)
    custom_profile: DisturbanceProfile | None = None

    def resolved_profile(self) -> DisturbanceProfile:
        if self.custom_profile is not None:
            return self.custom_profile
        if self.profile_name not in DISTURBANCE_PROFILES:
            raise ValueError(
                f"Unknown disturbance profile {self.profile_name!r}; "
                f"available: {sorted(DISTURBANCE_PROFILES)}"
            )
        return DISTURBANCE_PROFILES[self.profile_name]
