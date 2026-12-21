#ifndef RESCUE_MISSION_H
#define RESCUE_MISSION_H

#include "1_Middleware/Protocol/rescue_protocol.h"

#include <stdint.h>

enum Enum_Mission_State : uint8_t
{
    MISSION_PRE_MATCH = 0U,
    MISSION_BENCH_STRAIGHT = 1U,
    MISSION_LAUNCH_CROSS_BUMPS = 2U,
    MISSION_SEARCH_TARGET = 3U,
    MISSION_APPROACH_TARGET = 4U,
    MISSION_INSPECT_CORRAL = 5U,
    MISSION_BACK_OUT_SEPARATE = 6U,
    MISSION_CLOSE_GATE_VERIFY = 7U,
    MISSION_FIND_HOME = 8U,
    MISSION_APPROACH_HOME = 9U,
    MISSION_DROP_OPEN_AND_PUSH = 10U,
    MISSION_DROP_BACKOUT_VERIFY = 11U,
    MISSION_ESCAPE_RECOVERY = 12U,
    MISSION_MATCH_FINISHED = 13U,
    MISSION_FAULT_STOP = 14U,
};

enum Enum_Mission_Drive_Action : uint8_t
{
    DRIVE_ACTION_IDLE = 0U,
    DRIVE_ACTION_KEEP = 1U,
    DRIVE_ACTION_VELOCITY = 2U,
    DRIVE_ACTION_START_DISTANCE = 3U,
    DRIVE_ACTION_START_TURN = 4U,
    DRIVE_ACTION_SOFT_STOP = 5U,
    DRIVE_ACTION_EMERGENCY_STOP = 6U,
    DRIVE_ACTION_BENCH_STRAIGHT = 7U,
};

enum Enum_Corral_Verdict : uint8_t
{
    CORRAL_EMPTY = 0U,
    CORRAL_VALID_MATERIALS = 1U,
    CORRAL_VALID_CASUALTY = 2U,
    CORRAL_ILLEGAL_HAZARD_OR_EXCESS = 3U,
};

struct Struct_Mission_Config
{
    uint32_t match_duration_ms = 180000U;      // 3-minute competition round
    uint32_t vision_timeout_ms = 800U;         // Vision freshness window
    uint32_t vision_abort_ms = 10000U;         // Sustained vision outage -> fault stop
    uint32_t camera_restart_resync_ms = 1000U; // Outage before considering a delayed startup sequence
    uint32_t heartbeat_timeout_ms = 1500U;     // Link liveness window (never refreshes vision)
    uint32_t inspect_timeout_ms = 2500U;
    uint32_t drop_verify_timeout_ms = 2500U;
    uint8_t confirm_frames_required = 3U;

    float bump_cross_distance_m = 0.75f;       // Cross 3x 10 mm speed bumps out of start zone (with track slip margin)
    float bump_cross_speed_mps = 0.28f;
    uint8_t launch_bump_max_retries = 2U;      // Bounded resume retries if bump crossing is interrupted early
    float approach_max_speed_mps = 0.22f;
    float approach_min_speed_mps = 0.075f;
    float search_omega_rad_s = 1.25f;          // Faster in-place search (~72 deg/s, ~4.8 deg/frame at 15 FPS) with IMU yaw-rate PI control
    float align_kp_omega = 1.95f;
    float align_min_omega_rad_s = 0.20f;       // Minimum in-place turn floor to break static friction
    float align_move_min_omega_rad_s = 0.08f;  // Gentler turn floor while rolling forward in APPROACH_HOME
    float align_max_omega_rad_s = 1.35f;
    float align_deadband_rad = 0.07f;          // ~4 deg center deadband to absorb camera/YOLO latency
    float approach_forward_err_rad = 0.18f;    // ~10 deg cone: center target first, then advance while tracking
    float planned_home_forward_err_rad = 0.32f;// ~18.3 deg rolling detour cone when VIS_FLAG_HOME_PLANNED is active
    uint32_t target_lost_hold_ms = 500U;       // Hold lock across brief YOLO/LAB dropouts before re-searching
    float target_yaw_sign = 1.0f;              // +1: left-positive bearing -> +omega CCW; flip to -1 if mirrored
    uint16_t pitch_track_init_us = 1310U;      // Starting pitch when entering dynamic vertical tracking
    uint16_t pitch_track_min_us = 1000U;       // Matches Pitch_Near_Us; <1150 us triggers task-layer gate drop to 1928 us
    uint16_t pitch_track_max_us = 1310U;       // Capped at calibrated FAR (1310 us) to preserve homography & avoid travel debt
    float pitch_target_bottom_y = 130.0f;      // Desired block bottom_y in 224-px frame (keeps block centered)
    float pitch_deadband_px = 18.0f;           // Vertical center deadband (+/-18 px) to prevent nodding
    float pitch_kp_us_per_px = 1.0f;           // Responsive per-frame pitch step gain
    float pitch_max_step_us = 52.0f;           // Baseline per-frame step at 20 Hz (~1050 us/s)
    float pitch_max_rate_us_per_s = 1050.0f;   // Time-based slew cap matched to 0.22 m/s approach (well within 1800 us/s servo limit)
    float pitch_track_sign = 1.0f;             // +1: target above center -> increase pulse (tilt up)
    uint16_t target_capture_bottom_y = 211U;   // Trigger capture creep once target bottom_y >= 211 px (in 224-px frame)
    float capture_creep_distance_m = 0.08f;    // Extra forward creep (8 cm) after target hits bottom edge before closing gate
    float capture_creep_speed_mps = 0.14f;
    uint16_t hook_capture_bottom_y = 125U;     // Trigger D_HOOK creep at 1000 us once target enters left-hook mouth (snap_002633 y2=115)
    float hook_creep_distance_m = 0.08f;       // Advance 8 cm from left-hook mouth past 20 mm inner hook into pocket
    float hook_seat_turn_rad = -0.21f;         // ~-12 deg CW pivot seats block snugly behind left wall + 20 mm hook
    float hook_pull_speed_mps = -0.14f;        // Gentle reverse speed while dragging single block out of cluster
    float hook_pull_omega_rad_s = -0.55f;      // CW (-omega) pull keeps block seated in left hook while clearing right arm
    uint32_t hook_pull_min_ms = 400U;          // Minimum pull duration (~5.6 cm) before checking right-arm clearance
    uint32_t hook_pull_max_ms = 1500U;         // Max pull duration (~21 cm) before rejecting attempt
    uint8_t hook_clear_frames_required = 2U;   // Consecutive fresh NEAR frames (legal corral + SWEEP_CLEAR) to stop & close gate
    uint16_t home_drop_bottom_y = 198U;        // Trigger drop push once home bottom_y >= 198 px (in 224-px frame)
    float home_drop_max_yaw_rate_rad_s = 0.35f;// Hold soft-stop before drop push if spinning > ~20 deg/s
    float home_drop_max_oblique_rad = 0.56f;   // ~32 deg oblique threshold (active only when realign attempts > 0)
    float home_drop_realign_backout_m = 0.26f; // Straight closed-gate retreat when oblique realign is enabled
    uint8_t home_drop_max_realign_attempts = 0U;// Disabled by default: rely on ground planner + 0.62 inward aim and push directly
    bool drop_precheck_enabled = false;        // Disabled by default: skip NEAR precheck at ramp foot (avoids delivered blocks/blue-mat false blocks)
    float home_align_gain = 0.50f;             // Runway-approach alignment gain from off-normal approach angle
    float home_align_max_bias_rad = 0.30f;     // ~17.2 deg max aim offset (leaves margin inside +/-28.5 deg real 57 deg half-HFOV)
    uint16_t home_align_near_bottom_y = 176U;  // Bias tapers to zero at or below this bottom_y (closer) for visual centering
    uint16_t home_align_far_bottom_y = 119U;   // Full runway-approach bias applied at or above this bottom_y (farther)

    float min_proven_reverse_m = 0.06f;        // Minimum proven swept corridor before reverse is authorized
    float max_proven_reverse_m = 0.26f;        // Maximum tracked forward swept corridor
    float separate_backout_m = -0.26f;         // Clear the ~26.6 cm FAR blind zone so rejected blocks are never re-scooped
    float separate_unhook_distance_m = 0.15f;  // Initial right-rear CCW unhook arc to shed blocks off the 20 mm left hook
    float separate_unhook_omega_rad_s = 0.40f; // +omega (CCW): nose swings left (~15 deg), tail backs right-rear off left hook
    float separate_turn_rad = 1.50f;           // ~86 deg turn swings rejected pairs completely outside 57 deg camera FOV
    uint8_t sweep_reject_threshold = 2U;       // Escalate to open-gate right-offset nose-left C_SWEEP after N consecutive rejects
    uint32_t sweep_cooldown_ms = 7000U;        // Minimum cooldown between consecutive C_SWEEP escalations
    float sweep_prep_backout_m = 0.16f;        // Open-gate backout distance before angling right of cluster (from Sub 1)
    float sweep_prep_turn_rad = -0.58f;        // ~-33 deg CW turn aims chassis past the right edge of cluster
    float sweep_prep_advance_m = 0.18f;        // Advance alongside right edge of cluster so left fixed arm outer face engages
    float sweep_prep_speed_mps = 0.16f;        // Forward staging speed alongside right side of cluster
    float sweep_skip_backout_min_m = 0.10f;    // Skip redundant backout/CW turn if D_HOOK pull already backed >= 10 cm CW
    float sweep_linear_mps = 0.05f;            // Gentle forward bias keeps left fixed arm outer face engaged through sweep
    float sweep_omega_rad_s = 1.15f;           // Always +omega (CCW, nose turns LEFT so left fixed arm outer face flicks blocks left)
    float sweep_turn_rad = 1.40f;              // ~80 deg open-gate left sweep to flick 1-2 outer blocks apart
    uint32_t sweep_turn_timeout_ms = 1800U;    // Bounded sweep duration (also exits early on stall)
    float sweep_retreat_distance_m = 0.18f;    // Open-gate retreat distance after sweep to face scattered edge blocks
    float sweep_retreat_speed_mps = -0.16f;    // Reverse speed backing away from scattered cluster
    float sweep_retreat_omega_rad_s = -0.35f;  // Slight CW nose-right turn back toward freshly flicked blocks
    uint32_t sweep_retreat_timeout_ms = 1400U; // Bounded retreat duration after sweep
    float drop_push_distance_m = 0.40f;
    float drop_push_speed_mps = 0.23f;
    float drop_backout_distance_m = -0.35f;
    float drop_backout_speed_mps = 0.20f;
    float drop_backout_unhook_distance_m = 0.15f;  // Initial right-rear curved backout segment to pull left fixed hook clear of block
    float drop_backout_unhook_omega_rad_s = 0.40f; // +omega (CCW): nose swings left (~15 deg), tail backs right-rear to unhook left fork
    float drop_turn_away_rad = 2.617994f;      // ~150 deg in-place turn away from safe zone after backout
    float escape_backout_m = -0.18f;
    float escape_wiggle_omega_rad_s = 0.45f;   // Gentle left/right wiggle overlaid on dominant reverse during escape
    uint32_t escape_wiggle_half_period_ms = 350U;
    uint32_t escape_reverse_timeout_ms = 2500U;
    float escape_turn_rad = 0.785398f;         // 45 deg alternating escape turn
    float drop_detour_backout_m = -0.30f;          // Straight closed-gate backout before curved detour arc
    float drop_detour_turn_rad = 1.134464f;        // ~65 deg initial tangent turn toward clear side
    float drop_detour_arc_speed_mps = 0.20f;       // Smooth forward arc speed (both tracks rolling forward)
    float drop_detour_arc_omega_rad_s = 0.71f;     // Curvature back toward safe zone (R ~ 0.28 m preserved)
    float drop_detour_arc_min_m = 0.22f;           // Min arc travel before seamless visual handoff to APPROACH_HOME
    float drop_detour_arc_distance_m = 0.36f;      // Full curved arc travel (~17-20 cm lateral shift)
    float drop_detour_arc_handoff_err_rad = 0.26f; // ~15 deg home bearing window for seamless arc handoff
    uint32_t drop_detour_arc_timeout_ms = 3500U;

    uint8_t drop_repush_max_straight = 2U;           // Max Way-B straight re-pushes before angled reposition
    float drop_reposition_backout_m = -0.15f;        // 3rd retry: pull block 15 cm off ramp foot with gate closed
    float drop_reposition_turn_rad = 0.959931f;      // ~55 deg turn toward safe-zone center side
    float drop_reposition_forward_m = 0.13f;         // 13 cm lateral shift (~10.6 cm sideways, ~7.5 cm ramp margin)
    float drop_relocate_backout_m = -0.30f;          // Abandon: pull block 30 cm away from purple ramp with gate closed
    float drop_relocate_turn_rad = 1.570796f;        // 90 deg turn away from safe zone before dropping on open floor
    float drop_relocate_leave_turn_rad = 1.047198f;  // 60 deg extra turn after open-gate backout (total 150 deg away)
    uint32_t drop_repush_approach_timeout_ms = 6000U; // Bounded re-approach timeout during drop recovery
};

struct Struct_Mission_Inputs
{
    uint32_t now_ms = 0U;
    bool hardware_ready = false;
    bool can_launch = false;
    bool uart_rx_healthy = true;
    bool button_pressed = false;
    bool chassis_active = false;
    bool wheels_still = false;
    bool chassis_motion_done = false;
    bool chassis_motion_aborted = false;
    bool chassis_stalled = false;
    bool gate_settled = false;
    bool camera_settled = false;
    float forward_delta_m = 0.0f;
    float yaw_delta_rad = 0.0f;
    float yaw_rate_rad_s = 0.0f;
    float heading_rad = 0.0f;
    bool heading_valid = false;
    uint32_t motor_feedback_seq[2] = {};
    uint32_t motor_feedback_ms[2] = {};
    bool use_motor_feedback_seq = false;
};

struct Struct_Mission_Output
{
    Enum_Mission_Drive_Action drive_action = DRIVE_ACTION_IDLE;
    float linear_mps = 0.0f;
    float angular_rad_s = 0.0f;
    float distance_m = 0.0f;
    float speed_mps = 0.0f;
    float delta_yaw_rad = 0.0f;
    uint32_t motion_timeout_ms = 0U;
    bool gate_closed = false;
    bool camera_near = false;
    bool pitch_track_active = false;
    uint16_t pitch_track_us = 1310U;
    bool launch_rejected_cue = false;
};

class Class_Rescue_Mission
{
public:
    explicit Class_Rescue_Mission(const Struct_Mission_Config &config = Struct_Mission_Config())
        : Config(config) {}

    void On_Heartbeat(const Struct_Vision_Heartbeat &hb, uint32_t now_ms);
    bool On_Set_Config(const Struct_Match_Config_Cmd &cfg);
    bool On_Vision_State(const Struct_Vision_State &vis, uint32_t now_ms);
    bool On_Bench_Actuator(const Struct_Bench_Actuator_Cmd &cmd);
    void On_Uart_Rx_Fault();
    void Latch_Standstill_Boundary(const uint32_t motor_seq[2], const uint32_t motor_ms[2]);
    void Fault_Stop(uint32_t now_ms);
    void Abort_Failed_Launch(uint32_t now_ms, bool enter_fault_stop);

    Struct_Mission_Output Update(const Struct_Mission_Inputs &in);

    Enum_Corral_Verdict Validate_Corral(const Struct_Vision_State &vis) const;
    bool Is_Target_Eligible(uint8_t target_type) const;
    bool Is_Vision_Fresh(uint32_t now_ms) const;
    bool Is_Link_Alive(uint32_t now_ms) const;

    Enum_Mission_State Get_State() const { return State; }
    uint8_t Get_Sub_Phase() const { return Sub_Phase; }
    uint8_t Get_Step_Code() const { return Active_Step_Code; }
    uint8_t Get_Step_Progress() const { return Active_Step_Progress; }
    uint8_t Get_Drop_Recovery_Mode() const { return static_cast<uint8_t>(Drop_Recovery_Mode); }
    uint8_t Get_Team() const { return Team; }
    uint8_t Get_Start_Zone() const { return Start_Zone; }
    uint8_t Get_Run_Mode() const { return Run_Mode; }
    uint8_t Get_Max_Materials_Per_Trip() const { return Max_Materials_Per_Trip; }
    bool Is_Config_Locked() const { return Config_Locked; }
    bool Is_First_Green_Unlocked() const { return First_Green_Unlocked; }
    bool Is_Carrying_Casualty() const { return Cargo_Is_Casualty; }
    bool Is_Gate_Closed_Cmd() const { return Gate_Closed_Cmd; }
    bool Is_Camera_Near_Cmd() const { return Camera_Near_Cmd; }
    bool Is_Pitch_Track_Active() const { return Pitch_Track_Active; }
    uint16_t Get_Pitch_Track_Us() const { return Pitch_Track_Target_Us; }
    bool Is_Drop_Pushing() const { return State == MISSION_DROP_OPEN_AND_PUSH && Sub_Phase == 2U; }
    bool Is_Standstill_Gate_Pending_Boundary() const { return Require_Standstill_Gate && Standstill_Boundary_Pending; }
    uint8_t Get_Pre_Match_Settle_Gen() const { return Pre_Match_Settle_Gen; }
    bool Consume_Pre_Match_Rx_Fence();
    uint32_t Get_Match_Elapsed_Ms(uint32_t now_ms) const;
    uint8_t Get_Delivered_Green() const { return Delivered_Green; }
    uint8_t Get_Delivered_Black() const { return Delivered_Black; }
    uint8_t Get_Delivered_Orange() const { return Delivered_Orange; }
    uint8_t Get_Consecutive_Escapes() const { return Consecutive_Escapes; }
    uint8_t Get_Drop_Repush_Count() const { return Drop_Repush_Count; }
    float Get_Proven_Rear_Clear_M() const { return Proven_Rear_Clear_M; }
    bool Is_Home_Heading_Valid() const { return Home_Heading_Valid; }
    float Get_Home_Entry_Heading_Rad() const { return Home_Entry_Heading_Rad; }

private:
    enum Enum_Drop_Recovery_Mode : uint8_t
    {
        DROP_RECOVERY_NONE = 0U,
        DROP_RECOVERY_REPUSH = 1U,
        DROP_RECOVERY_REPOSITION = 2U,
        DROP_RECOVERY_RELOCATE = 3U,
    };

    struct Struct_Update_Context
    {
        bool vision_fresh = false;
        bool non_near_view_event = false;
        bool near_hazard_event = false;
        bool near_cyan_event = false;
        bool near_non_valid_corral_event = false;
        bool opponent_alert = false;
        bool rear_sensor_clear = false;
        bool drop_path_blocked_event = false;
        bool near_cargo_mismatch_event = false;
        bool drop_unconfirmed_event = false;
        float fwd_d = 0.0f;
        float yaw_d = 0.0f;
    };

    static constexpr float Millirad_To_Rad = 0.001f;
    static constexpr float Pi_Rad = 3.14159265359f;
    static constexpr float Two_Pi_Rad = 6.28318530718f;

    static float Wrap_Angle_Rad(float angle_rad);
    float Bearing_Err_To_Rad(int16_t err_mrad) const;
    void Clear_Pending_Vision_Events();

    void Enter_State(Enum_Mission_State next, uint32_t now_ms);
    void Update_Step_Telemetry(const Struct_Mission_Inputs &in, const Struct_Mission_Output &out,
                               bool vision_fresh, bool hold_standstill, bool hold_vision_stale);
    void Reset_Confirm_Streak();
    void Reset_Drop_Recovery();
    bool Accept_Vision_Sequence(uint16_t seq, uint32_t now_ms);
    void Invalidate_Vision_Session();
    void Clear_Cargo();
    void Record_Progress(uint32_t now_ms, bool reset_escapes);
    float Available_Reverse_M(bool vision_fresh, bool rear_sensor_clear,
                              bool opponent_alert, float requested_abs_m) const;
    bool Is_Reverse_Clearance_Lost(bool rear_sensor_clear) const;
    bool Is_Active_Reverse_State() const;
    bool Is_Fresh_Standstill(const Struct_Mission_Inputs &in) const;
    void Engage_Standstill_Gate(uint32_t now_ms, const Struct_Mission_Inputs &in);
    bool Wait_Chassis_Still_Or_Fault(const Struct_Mission_Inputs &in, bool hard_stop, Struct_Mission_Output &out);
    void Enter_Reverse_Standstill(uint8_t next_sub_phase, bool abrupt_stop, const Struct_Mission_Inputs &in,
                                  Struct_Mission_Output &out);
    void Command_Distance_Move(float distance_m, float speed_mps, uint32_t timeout_ms,
                               Struct_Mission_Output &out) const;
    void Command_Turn_Move(float delta_yaw_rad, uint32_t timeout_ms, Struct_Mission_Output &out) const;
    float Compute_Align_Omega(float err_rad, float min_omega_rad_s) const;
    float Compute_Approach_Linear_Mps(float abs_err_rad, float max_forward_err_rad = -1.0f) const;
    void Abort_Inspect_To_Separate(uint32_t now_ms);
    void Handle_Inspect_Reject(const Struct_Mission_Inputs &in, bool has_cyan, Struct_Mission_Output &out);
    void Start_Cluster_Sweep(const Struct_Mission_Inputs &in, bool skip_backout, Struct_Mission_Output &out);
    void Start_Separate_Turn(uint32_t now_ms, Struct_Mission_Output &out);
    void Abort_Drop_Precheck_To_Separate(uint32_t now_ms);
    void Output_Escape_Wiggle_Reverse(uint32_t elapsed_ms, Struct_Mission_Output &out) const;
    void Start_Escape(const Struct_Mission_Inputs &in, float reverse_abs_m, Struct_Mission_Output &out,
                      bool straight_reverse = false, float turn_sign = 0.0f, float turn_rad = 0.0f,
                      float arc_m = 0.0f, float arc_omega = 0.0f);
    void Start_Drop_Detour(const Struct_Mission_Inputs &in, float reverse_abs_m, Struct_Mission_Output &out);
    void Start_Drop_Turn_Away(const Struct_Mission_Inputs &in, Struct_Mission_Output &out);
    void Handle_Drop_Residual_Detected(const Struct_Mission_Inputs &in, Struct_Mission_Output &out);
    void Start_Drop_Reposition(const Struct_Mission_Inputs &in, Struct_Mission_Output &out);
    void Start_Drop_Relocate(const Struct_Mission_Inputs &in, Struct_Mission_Output &out);
    void Reset_Home_Align_Filter();
    float Update_Home_Align_Bias_Rad(const Struct_Mission_Inputs &in, float vis_err_rad);

    void Step_Pre_Match(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx, Struct_Mission_Output &out);
    void Step_Launch_Cross_Bumps(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                 Struct_Mission_Output &out);
    void Step_Search_Target(const Struct_Mission_Inputs &in, Struct_Mission_Output &out);
    void Step_Approach_Target(const Struct_Mission_Inputs &in, Struct_Mission_Output &out);
    void Step_Inspect_Corral(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                             Struct_Mission_Output &out);
    void Step_Back_Out_Separate(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                Struct_Mission_Output &out);
    void Step_Find_Home(const Struct_Mission_Inputs &in, Struct_Mission_Output &out);
    void Step_Approach_Home(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                            Struct_Mission_Output &out);
    void Step_Drop_Open_And_Push(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                 Struct_Mission_Output &out);
    void Step_Drop_Backout_Verify(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                  Struct_Mission_Output &out);
    void Step_Escape_Recovery(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                              Struct_Mission_Output &out);
    void Step_Terminal_State(const Struct_Mission_Inputs &in, Struct_Mission_Output &out);

    const Struct_Mission_Config Config;

    Enum_Mission_State State = MISSION_PRE_MATCH;
    uint32_t State_Enter_Ms = 0U;
    uint8_t Sub_Phase = 0U;
    uint8_t Active_Step_Code = MISSION_STEP_NONE;
    uint8_t Active_Step_Progress = 0U;

    uint8_t Team = RESCUE_TEAM_UNSET;
    uint8_t Start_Zone = 0U;
    uint8_t Run_Mode = RESCUE_MODE_COMPETITION;
    uint8_t Max_Materials_Per_Trip = 1U;
    bool Config_Locked = false;
    bool First_Green_Unlocked = false;

    bool Gate_Closed_Cmd = false;
    bool Camera_Near_Cmd = false;

    uint32_t Match_Start_Ms = 0U;
    uint32_t Match_Final_Elapsed_Ms = 0U;

    bool Heartbeat_Received = false;
    uint32_t Last_Heartbeat_Ms = 0U;
    uint32_t Last_Heartbeat_Vision_Uptime_Ms = 0U;

    bool Vision_Received = false;
    uint16_t Last_Vision_Frame_Seq = 0U;
    uint32_t Last_Vision_Ms = 0U;
    uint32_t Vision_Accept_Counter = 0U;
    bool Awaiting_Vision_Sequence_Base = false;
    uint16_t Restart_Candidate_Seq = 0U;
    uint8_t Restart_Candidate_Count = 0U;
    uint32_t Restart_Candidate_Ms = 0U;
    Struct_Vision_State Latest_Vision = {};

    bool Vision_Outage_Active = false;
    uint32_t Vision_Outage_Start_Ms = 0U;
    bool Interrupted_By_Stale_Vision = false;
    bool Vision_Invalidated_By_Rx_Fault = false;
    bool Pending_Non_Near_View_Event = false;
    bool Pending_Non_Far_View_Event = false;
    bool Pending_Near_Hazard_Event = false;
    bool Pending_Near_Cyan_Event = false;
    bool Pending_Near_Non_Valid_Corral_Event = false;
    bool Pending_Opponent_Alert_Event = false;
    bool Pending_Rear_Clear_Lost_Event = false;
    bool Pending_Drop_Path_Blocked_Event = false;
    bool Pending_Near_Cargo_Mismatch_Event = false;
    bool Pending_Drop_Unconfirmed_Event = false;

    bool Pre_Match_Wait_Servo_Apply = false;
    bool Pre_Match_Settled_Latched = false;
    bool Pre_Match_Need_Post_Settle_Far = false;
    bool Pre_Match_Rx_Fence_Pending = false;
    uint8_t Pre_Match_Settle_Gen = 0U;
    uint8_t Pre_Match_Last_Gen = 0U;
    uint32_t Pre_Match_Settle_Accept_Id = 0U;

    uint32_t Confirm_Boundary_Accept_Id = 0U;
    uint8_t Confirm_Count = 0U;
    uint8_t Drop_Blocked_Count = 0U;
    uint8_t Drop_Empty_Count = 0U;
    uint8_t Drop_Excess_Count = 0U;
    uint8_t Inspect_Excess_Count = 0U;
    uint8_t Drop_Residual_Count = 0U;
    bool Drop_Verify_Saw_Residual = false;
    uint8_t Drop_Repush_Count = 0U;
    Enum_Drop_Recovery_Mode Drop_Recovery_Mode = DROP_RECOVERY_NONE;
    float Drop_Reposition_Sign = 1.0f;
    uint8_t Drop_Recovery_Target_Type = TARGET_NONE;
    bool Drop_Precheck_Blocked_With_Valid_Cargo = false;
    float Drop_Precheck_Blocker_Err_Rad = 0.0f;
    uint8_t Drop_Detour_Attempts = 0U;
    uint8_t Drop_Oblique_Realign_Attempts = 0U;
    float Last_Drop_Detour_Sign = 1.0f;
    float Escape_Sign = 1.0f;
    uint32_t Last_Target_Seen_Ms = 0U;
    float Last_Target_Err_Rad = 0.0f;
    bool Has_Last_Target_Err = false;
    int8_t Search_Scan_Dir = 0; // +1 CCW, -1 CW scan continuation after SEPARATE/ESCAPE/SWEEP; 0 uses Start_Zone default
    int8_t Last_Home_Raw_Dir = 0; // +1 raw home on LEFT, -1 raw home on RIGHT, 0 unknown
    bool Pitch_Track_Active = false;
    bool Pitch_Track_Low_Zone = false;         // Hysteresis latch once tracking drops below 1150 us (prevents gate chatter)
    float Pitch_Track_Us = 1310.0f;
    uint16_t Pitch_Track_Target_Us = 1310U;
    uint32_t Last_Pitch_Track_Accept_Id = 0U;
    uint32_t Last_Pitch_Track_Ms = 0U;
    bool Approach_Saw_Low_Close_Target = false;
    uint8_t Approach_Low_Far_Jump_Frames = 0U;
    bool Approach_Hook_Latched = false;
    bool Inspect_Hook_Active = false;
    uint8_t Hook_Clear_Streak = 0U;
    float Hook_Pull_Travelled_M = 0.0f;
    uint8_t Cluster_Reject_Count = 0U;
    bool Has_Run_Sweep = false;
    uint32_t Last_Sweep_Ms = 0U;

    // Recovery budget & cumulative progress watchdog (< 15 s DQ limit).
    uint8_t Consecutive_Escapes = 0U;
    uint32_t Last_Progress_Ms = 0U;
    float Progress_Dist_Accum_M = 0.0f;
    float Progress_Yaw_Accum_Rad = 0.0f;

    // Swept forward corridor proven clear behind the robot (never fabricated).
    float Proven_Rear_Clear_M = 0.0f;
    float Proven_Rear_Yaw_Accum_Rad = 0.0f;
    uint32_t Last_Forward_Clear_Ms = 0U;
    float Pending_Escape_Reverse_M = 0.0f;
    float Escape_Reversed_M = 0.0f;
    bool Escape_Straight_Reverse = false;
    float Pending_Escape_Turn_Sign = 1.0f;
    float Pending_Escape_Turn_Rad = 0.0f;
    float Pending_Escape_Arc_M = 0.0f;
    float Pending_Escape_Arc_Omega_Rad_S = 0.0f;
    float Pending_Escape_Forward_M = 0.0f;
    bool Escape_Relocate_On_Done = false;
    float Pending_Separate_Turn_Rad = 0.0f;
    float Pending_Separate_Turn_Sign = 0.0f;
    float Active_Separate_Turn_Sign = 1.0f;
    float Separate_Backout_Target_M = 0.0f;
    float Separate_Backout_Travelled_M = 0.0f;
    bool Separate_Backout_Straight_Started = false;
    bool Separate_Sweep_Active = false;
    uint8_t Separate_Sweep_Prep_Stage = 0U;
    bool Separate_Sweep_Skip_Backout = false;
    float Separate_Sweep_Turned_Rad = 0.0f;
    bool Separate_Sweep_Retreat_Started = false;
    float Separate_Sweep_Retreat_M = 0.0f;
    float Drop_Backout_Target_M = 0.0f;
    float Drop_Backout_Travelled_M = 0.0f;
    bool Drop_Backout_Straight_Started = false;
    float Escape_Arc_Travelled_M = 0.0f;
    float Escape_Arc_Turned_Rad = 0.0f;
    float Launch_Travelled_M = 0.0f;
    uint8_t Launch_Retry_Count = 0U;
    bool Home_Heading_Valid = false;
    float Home_Entry_Heading_Rad = 0.0f;
    bool Home_Align_Alpha_Valid = false;
    bool Home_Align_Gate_Blocked = false;      // Hysteresis latch around ~103 deg anti-flip sanity guard
    float Home_Align_Alpha_Rad = 0.0f;
    uint32_t Last_Home_Align_Accept_Id = 0U;
    bool Standstill_Abrupt_Stop = false;

    // Global standstill interlock tracking reverse through braking.
    bool Reverse_Motion_In_Flight = false;
    bool Require_Standstill_Gate = false;
    bool Standstill_Boundary_Pending = false;
    uint32_t Standstill_Gate_Start_Ms = 0U;
    uint32_t Standstill_Gate_Motor_Seq[2] = {};
    uint32_t Standstill_Gate_Motor_Ms[2] = {};

    // Cargo locked upon gate closure for safe-zone half matching and score counting.
    bool Cargo_Already_Confirmed = false;
    bool Cargo_Is_Casualty = false;
    uint8_t Cargo_Green = 0U;
    uint8_t Cargo_Black = 0U;
    uint8_t Cargo_Orange = 0U;

    uint8_t Delivered_Green = 0U;
    uint8_t Delivered_Black = 0U;
    uint8_t Delivered_Orange = 0U;
};

#endif
