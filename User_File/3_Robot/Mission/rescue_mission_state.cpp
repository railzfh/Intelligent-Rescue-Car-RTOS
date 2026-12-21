#include "rescue_mission.h"

#include <algorithm>
#include <cmath>

static constexpr uint32_t Restart_Quiet_Ms = 150U;          // Three nominal 20 Hz vision periods
static constexpr uint32_t Restart_Min_Receive_Gap_Ms = 20U; // Reject near-contiguous UART drains as evidence
static constexpr uint16_t Restart_Startup_Seq_Max = 5U;
static constexpr uint16_t Restart_Delayed_Seq_Max = 32U;
static constexpr uint16_t Restart_Max_Seq_Step = 4U;        // Captures can be skipped between UART sends
static constexpr uint8_t Restart_Confirm_Frames = 3U;

float Class_Rescue_Mission::Wrap_Angle_Rad(float angle_rad)
{
    if (!std::isfinite(angle_rad))
    {
        return 0.0f;
    }
    float wrapped = std::fmod(angle_rad + Pi_Rad, Two_Pi_Rad);
    if (wrapped < 0.0f)
    {
        wrapped += Two_Pi_Rad;
    }
    return wrapped - Pi_Rad;
}

float Class_Rescue_Mission::Bearing_Err_To_Rad(int16_t err_mrad) const
{
    return Config.target_yaw_sign * static_cast<float>(err_mrad) * Millirad_To_Rad;
}

void Class_Rescue_Mission::Clear_Pending_Vision_Events()
{
    Pending_Non_Near_View_Event = false;
    Pending_Non_Far_View_Event = false;
    Pending_Near_Hazard_Event = false;
    Pending_Near_Cyan_Event = false;
    Pending_Near_Non_Valid_Corral_Event = false;
    Pending_Opponent_Alert_Event = false;
    Pending_Rear_Clear_Lost_Event = false;
    Pending_Drop_Path_Blocked_Event = false;
    Pending_Near_Cargo_Mismatch_Event = false;
    Pending_Drop_Unconfirmed_Event = false;
}

void Class_Rescue_Mission::On_Heartbeat(const Struct_Vision_Heartbeat &hb, uint32_t now_ms)
{
    // A backwards uptime (other than a normal uint32 wrap) fences the old session.
    // The heartbeat itself never refreshes vision.
    const uint32_t uptime_step = hb.vision_uptime_ms - Last_Heartbeat_Vision_Uptime_Ms;
    if (Heartbeat_Received && hb.vision_uptime_ms < Last_Heartbeat_Vision_Uptime_Ms &&
        uptime_step > Config.heartbeat_timeout_ms)
    {
        Awaiting_Vision_Sequence_Base = true;
        Invalidate_Vision_Session();
    }
    Heartbeat_Received = true;
    Last_Heartbeat_Ms = now_ms;
    Last_Heartbeat_Vision_Uptime_Ms = hb.vision_uptime_ms;
}

bool Class_Rescue_Mission::On_Set_Config(const Struct_Match_Config_Cmd &cfg)
{
    // Configuration is frozen once the one-button competition launch occurs.
    if (Config_Locked || State != MISSION_PRE_MATCH)
    {
        return false;
    }
    if (cfg.team > RESCUE_TEAM_BLUE || cfg.start_zone > 4U || cfg.run_mode > RESCUE_MODE_BENCH_STRAIGHT)
    {
        return false;
    }
    const uint8_t prev_mode = Run_Mode;
    Team = cfg.team;
    Start_Zone = cfg.start_zone;
    Run_Mode = cfg.run_mode;
    Max_Materials_Per_Trip = std::clamp<uint8_t>(cfg.max_materials_per_trip, 1U, 3U);
    if (Run_Mode != RESCUE_MODE_BENCH_STRAIGHT &&
        (prev_mode == RESCUE_MODE_BENCH_STRAIGHT || Gate_Closed_Cmd || Camera_Near_Cmd))
    {
        // Clear any bench actuator overrides when entering/leaving into competition mode:
        // first apply open/FAR targets on a control tick, wait for those targets to settle,
        // and then require a strictly newer post-settle FAR frame before competition launch.
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        Pre_Match_Wait_Servo_Apply = true;
        Pre_Match_Settled_Latched = false;
        Pre_Match_Need_Post_Settle_Far = true;
        Pre_Match_Settle_Gen = 0U;
        Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
    }
    return true;
}

bool Class_Rescue_Mission::Accept_Vision_Sequence(uint16_t seq, uint32_t now_ms)
{
    if (!Vision_Received || Awaiting_Vision_Sequence_Base)
    {
        return true;
    }

    const uint16_t delta = static_cast<uint16_t>(seq - Last_Vision_Frame_Seq);
    if (delta == 0U)
    {
        return false;
    }

    // Without uptime evidence, a lone rollback is ambiguous. Require an advancing startup run
    // across separate receive ticks; a buffered burst never supplies all the evidence.
    const uint32_t candidate_gap_ms = now_ms - Restart_Candidate_Ms;
    if (Restart_Candidate_Count != 0U && candidate_gap_ms < Config.vision_timeout_ms)
    {
        const uint16_t step = static_cast<uint16_t>(seq - Restart_Candidate_Seq);
        if (step == 0U)
        {
            return false;
        }
        if (step <= Restart_Max_Seq_Step)
        {
            Restart_Candidate_Seq = seq;
            if (candidate_gap_ms < Restart_Min_Receive_Gap_Ms)
            {
                return false;
            }
            Restart_Candidate_Ms = now_ms;
            if (++Restart_Candidate_Count < Restart_Confirm_Frames)
            {
                return false;
            }
            Invalidate_Vision_Session();
            return true;
        }
    }
    Restart_Candidate_Count = 0U;

    const uint32_t quiet_ms = now_ms - Last_Vision_Ms;
    // A rollback to startup can look forward modulo uint16. Only a short-gap, small wrap
    // bypasses startup confirmation; a long outage fences even an otherwise plausible wrap.
    const bool startup_rollback = quiet_ms >= Restart_Quiet_Ms && seq <= Restart_Startup_Seq_Max &&
                                  delta > Restart_Max_Seq_Step;
    const bool delayed_rollback = quiet_ms >= Config.camera_restart_resync_ms && seq <= Restart_Delayed_Seq_Max;
    if (seq < Last_Vision_Frame_Seq && (startup_rollback || delayed_rollback))
    {
        Restart_Candidate_Seq = seq;
        Restart_Candidate_Ms = now_ms;
        Restart_Candidate_Count = 1U;
        return false;
    }
    return delta < 0x8000U;
}

bool Class_Rescue_Mission::On_Vision_State(const Struct_Vision_State &vis, uint32_t now_ms)
{
    if (vis.camera_view > CAMERA_VIEW_NEAR || vis.target_type > TARGET_CYAN_HAZARD || vis.confidence > 100U ||
        !Accept_Vision_Sequence(vis.frame_seq, now_ms))
    {
        return false;
    }

    Latest_Vision = vis;
    Last_Vision_Frame_Seq = vis.frame_seq;
    Last_Vision_Ms = now_ms;
    ++Vision_Accept_Counter;
    Vision_Received = true;
    Vision_Invalidated_By_Rx_Fault = false;
    Awaiting_Vision_Sequence_Base = false;
    if ((vis.flags & (VIS_FLAG_OPPONENT_NEAR | VIS_FLAG_OPPONENT_ZONE_NEAR)) != 0U)
    {
        Pending_Opponent_Alert_Event = true;
    }
    if ((vis.flags & VIS_FLAG_REAR_CLEAR) == 0U)
    {
        Pending_Rear_Clear_Lost_Event = true;
    }
    if (vis.camera_view != CAMERA_VIEW_FAR)
    {
        Pending_Non_Far_View_Event = true;
    }
    if (vis.camera_view != CAMERA_VIEW_NEAR)
    {
        // Latch any accepted non-NEAR frame so a later NEAR frame in the same UART drain
        // cannot hide a wrong-view interruption during unsettled gate closure or NEAR confirmations.
        Pending_Non_Near_View_Event = true;
    }
    else
    {
        const Enum_Corral_Verdict v = Validate_Corral(vis);
        if (vis.corral_cyan_cnt > 0U)
        {
            Pending_Near_Cyan_Event = true;
        }
        if (v == CORRAL_ILLEGAL_HAZARD_OR_EXCESS)
        {
            // Latch any accepted NEAR hazard frame so a subsequent clean frame in the same drain
            // cannot hide an illegal corral/sweep hazard.
            Pending_Near_Hazard_Event = true;
        }
        if (v != CORRAL_VALID_MATERIALS && v != CORRAL_VALID_CASUALTY)
        {
            Pending_Near_Non_Valid_Corral_Event = true;
        }
        if ((vis.flags & VIS_FLAG_DROP_PATH_CLEAR) == 0U)
        {
            Pending_Drop_Path_Blocked_Event = true;
        }
        if (State == MISSION_DROP_OPEN_AND_PUSH && Sub_Phase <= 1U)
        {
            const bool cargo_ok = (Cargo_Is_Casualty && v == CORRAL_VALID_CASUALTY) ||
                                  (!Cargo_Is_Casualty && v == CORRAL_VALID_MATERIALS);
            const bool exact_ok = (Sub_Phase == 0U) ||
                                  (vis.corral_green_cnt == Cargo_Green &&
                                   vis.corral_black_cnt == Cargo_Black &&
                                   vis.corral_orange_cnt == Cargo_Orange);
            if (!cargo_ok || !exact_ok)
            {
                Pending_Near_Cargo_Mismatch_Event = true;
            }
        }
    }
    if ((vis.camera_view != CAMERA_VIEW_FAR && vis.camera_view != CAMERA_VIEW_NEAR) ||
        (vis.flags & VIS_FLAG_DROP_CONFIRMED) == 0U)
    {
        Pending_Drop_Unconfirmed_Event = true;
    }
    return true;
}

void Class_Rescue_Mission::On_Uart_Rx_Fault()
{
    Vision_Invalidated_By_Rx_Fault = true;
    Restart_Candidate_Count = 0U;
}

void Class_Rescue_Mission::Latch_Standstill_Boundary(const uint32_t motor_seq[2], const uint32_t motor_ms[2])
{
    if (!Require_Standstill_Gate || motor_seq == nullptr || motor_ms == nullptr)
    {
        return;
    }
    Standstill_Gate_Motor_Seq[0] = motor_seq[0];
    Standstill_Gate_Motor_Seq[1] = motor_seq[1];
    Standstill_Gate_Motor_Ms[0] = motor_ms[0];
    Standstill_Gate_Motor_Ms[1] = motor_ms[1];
    Standstill_Boundary_Pending = false;
}

bool Class_Rescue_Mission::On_Bench_Actuator(const Struct_Bench_Actuator_Cmd &cmd)
{
    // Actuator bench overrides are strictly limited to pre-match bench mode.
    if (Config_Locked || State != MISSION_PRE_MATCH || Run_Mode != RESCUE_MODE_BENCH_STRAIGHT)
    {
        return false;
    }
    if (cmd.gate_cmd == BENCH_SERVO_POS_A)
    {
        Gate_Closed_Cmd = false;
    }
    else if (cmd.gate_cmd == BENCH_SERVO_POS_B)
    {
        Gate_Closed_Cmd = true;
    }

    if (cmd.pitch_cmd == BENCH_SERVO_POS_A)
    {
        Camera_Near_Cmd = false;
    }
    else if (cmd.pitch_cmd == BENCH_SERVO_POS_B)
    {
        Camera_Near_Cmd = true;
    }
    return true;
}

void Class_Rescue_Mission::Fault_Stop(uint32_t now_ms)
{
    const bool is_competition_active =
        State >= MISSION_LAUNCH_CROSS_BUMPS && State <= MISSION_ESCAPE_RECOVERY;
    Clear_Cargo();
    Reset_Drop_Recovery();
    Cluster_Reject_Count = 0U;
    Has_Run_Sweep = false;
    Last_Sweep_Ms = 0U;
    Search_Scan_Dir = 0;
    Proven_Rear_Clear_M = 0.0f;
    Proven_Rear_Yaw_Accum_Rad = 0.0f;
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    Clear_Pending_Vision_Events();
    if (is_competition_active)
    {
        Match_Final_Elapsed_Ms = now_ms - Match_Start_Ms;
        Reverse_Motion_In_Flight = false;
        Require_Standstill_Gate = false;
        Standstill_Boundary_Pending = false;
        Enter_State(MISSION_FAULT_STOP, now_ms);
    }
    else if (State == MISSION_BENCH_STRAIGHT)
    {
        Reverse_Motion_In_Flight = false;
        Require_Standstill_Gate = false;
        Standstill_Boundary_Pending = false;
        Enter_State(MISSION_PRE_MATCH, now_ms);
    }
}

void Class_Rescue_Mission::Abort_Failed_Launch(uint32_t now_ms, bool enter_fault_stop)
{
    Config_Locked = false;
    Match_Start_Ms = 0U;
    Match_Final_Elapsed_Ms = 0U;
    Clear_Cargo();
    Reset_Drop_Recovery();
    Cluster_Reject_Count = 0U;
    Has_Run_Sweep = false;
    Last_Sweep_Ms = 0U;
    Search_Scan_Dir = 0;
    Proven_Rear_Clear_M = 0.0f;
    Proven_Rear_Yaw_Accum_Rad = 0.0f;
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    Reverse_Motion_In_Flight = false;
    Require_Standstill_Gate = false;
    Standstill_Boundary_Pending = false;
    Pre_Match_Settle_Gen = 0U;
    Pre_Match_Settled_Latched = false;
    Pre_Match_Need_Post_Settle_Far = true;
    Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
    Enter_State(enter_fault_stop ? MISSION_FAULT_STOP : MISSION_PRE_MATCH, now_ms);
}

bool Class_Rescue_Mission::Consume_Pre_Match_Rx_Fence()
{
    const bool pending = Pre_Match_Rx_Fence_Pending;
    Pre_Match_Rx_Fence_Pending = false;
    return pending;
}

bool Class_Rescue_Mission::Is_Vision_Fresh(uint32_t now_ms) const
{
    return Vision_Received && !Vision_Invalidated_By_Rx_Fault && !Awaiting_Vision_Sequence_Base &&
           (uint32_t)(now_ms - Last_Vision_Ms) < Config.vision_timeout_ms;
}

bool Class_Rescue_Mission::Is_Link_Alive(uint32_t now_ms) const
{
    const bool hb_fresh = Heartbeat_Received && (uint32_t)(now_ms - Last_Heartbeat_Ms) < Config.heartbeat_timeout_ms;
    return hb_fresh || Is_Vision_Fresh(now_ms);
}

uint32_t Class_Rescue_Mission::Get_Match_Elapsed_Ms(uint32_t now_ms) const
{
    if (!Config_Locked)
    {
        return 0U;
    }
    if (State == MISSION_MATCH_FINISHED || State == MISSION_FAULT_STOP)
    {
        return Match_Final_Elapsed_Ms;
    }
    return now_ms - Match_Start_Ms;
}

bool Class_Rescue_Mission::Is_Target_Eligible(uint8_t target_type) const
{
    if (target_type == TARGET_NONE || target_type == TARGET_CYAN_HAZARD)
    {
        return false;
    }
    if (!First_Green_Unlocked)
    {
        return target_type == TARGET_GREEN_MATERIAL;
    }
    return target_type == TARGET_GREEN_MATERIAL ||
           target_type == TARGET_BLACK_CORE ||
           target_type == TARGET_ORANGE_CASUALTY;
}

Enum_Corral_Verdict Class_Rescue_Mission::Validate_Corral(const Struct_Vision_State &vis) const
{
    if (vis.corral_cyan_cnt > 0U)
    {
        return CORRAL_ILLEGAL_HAZARD_OR_EXCESS;
    }

    const uint16_t total = static_cast<uint16_t>(vis.corral_green_cnt) +
                           static_cast<uint16_t>(vis.corral_black_cnt) +
                           static_cast<uint16_t>(vis.corral_orange_cnt);
    if (total == 0U)
    {
        return CORRAL_EMPTY;
    }

    // Rule redline: first valid delivery must be exactly 1 green ordinary material.
    if (!First_Green_Unlocked)
    {
        if (vis.corral_green_cnt == 1U && vis.corral_black_cnt == 0U && vis.corral_orange_cnt == 0U)
        {
            return CORRAL_VALID_MATERIALS;
        }
        return CORRAL_ILLEGAL_HAZARD_OR_EXCESS;
    }

    // Rule redline: orange casualty must always be transported alone (count == 1).
    if (vis.corral_orange_cnt > 0U)
    {
        if (vis.corral_orange_cnt == 1U && vis.corral_green_cnt == 0U && vis.corral_black_cnt == 0U)
        {
            return CORRAL_VALID_CASUALTY;
        }
        return CORRAL_ILLEGAL_HAZARD_OR_EXCESS;
    }

    // Materials (green/black) may be mixed up to configured trip limit (hard max 3).
    const uint8_t limit = std::min<uint8_t>(Max_Materials_Per_Trip, 3U);
    if (total <= limit)
    {
        return CORRAL_VALID_MATERIALS;
    }
    return CORRAL_ILLEGAL_HAZARD_OR_EXCESS;
}

void Class_Rescue_Mission::Reset_Confirm_Streak()
{
    Confirm_Count = 0U;
    Drop_Blocked_Count = 0U;
    Drop_Empty_Count = 0U;
    Drop_Excess_Count = 0U;
    Inspect_Excess_Count = 0U;
    Drop_Residual_Count = 0U;
    // Anchor confirmation boundary at the current accepted vision counter so any post-interruption
    // or post-settle confirmation MUST come from strictly newer accepted frames.
    Confirm_Boundary_Accept_Id = Vision_Accept_Counter;
}

void Class_Rescue_Mission::Reset_Drop_Recovery()
{
    Drop_Repush_Count = 0U;
    Drop_Recovery_Mode = DROP_RECOVERY_NONE;
    Drop_Reposition_Sign = 1.0f;
    Drop_Recovery_Target_Type = TARGET_NONE;
}

void Class_Rescue_Mission::Invalidate_Vision_Session()
{
    Restart_Candidate_Count = 0U;
    Reset_Confirm_Streak();
    Reset_Home_Align_Filter();

    // Even settled servos must re-advertise a new generation and wait for the camera to drain.
    Pre_Match_Settled_Latched = false;
    Pre_Match_Need_Post_Settle_Far = true;
    Pre_Match_Settle_Gen = 0U;
    Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
    // Preserve continuity breaks even when a new frame arrives in the same UART drain.
    Pending_Non_Near_View_Event = true;
    Pending_Non_Far_View_Event = true;
    Pending_Drop_Unconfirmed_Event = true;
}

void Class_Rescue_Mission::Enter_State(Enum_Mission_State next, uint32_t now_ms)
{
    State = next;
    State_Enter_Ms = now_ms;
    Sub_Phase = 0U;
    Reset_Confirm_Streak();
    Drop_Verify_Saw_Residual = false;
    Drop_Precheck_Blocked_With_Valid_Cargo = false;
    Drop_Precheck_Blocker_Err_Rad = 0.0f;
    Pending_Escape_Reverse_M = 0.0f;
    Escape_Reversed_M = 0.0f;
    Escape_Straight_Reverse = false;
    Pending_Escape_Turn_Sign = 1.0f;
    Pending_Escape_Turn_Rad = Config.escape_turn_rad;
    Pending_Escape_Arc_M = 0.0f;
    Pending_Escape_Arc_Omega_Rad_S = 0.0f;
    Pending_Escape_Forward_M = 0.0f;
    Escape_Relocate_On_Done = false;
    Pending_Separate_Turn_Rad = 0.0f;
    Pending_Separate_Turn_Sign = 0.0f;
    Active_Separate_Turn_Sign = 1.0f;
    Separate_Backout_Target_M = 0.0f;
    Separate_Backout_Travelled_M = 0.0f;
    Separate_Backout_Straight_Started = false;
    Separate_Sweep_Active = false;
    Separate_Sweep_Prep_Stage = 0U;
    Separate_Sweep_Skip_Backout = false;
    Separate_Sweep_Turned_Rad = 0.0f;
    Separate_Sweep_Retreat_Started = false;
    Separate_Sweep_Retreat_M = 0.0f;
    Inspect_Hook_Active = false;
    Hook_Clear_Streak = 0U;
    Hook_Pull_Travelled_M = 0.0f;
    Drop_Backout_Target_M = 0.0f;
    Drop_Backout_Travelled_M = 0.0f;
    Drop_Backout_Straight_Started = false;
    Escape_Arc_Travelled_M = 0.0f;
    Escape_Arc_Turned_Rad = 0.0f;
    Launch_Travelled_M = 0.0f;
    Launch_Retry_Count = 0U;
    Standstill_Abrupt_Stop = false;
    Pre_Match_Settled_Latched = false;
    if (next == MISSION_APPROACH_TARGET)
    {
        Pitch_Track_Active = true;
        Pitch_Track_Low_Zone = false;
        Pitch_Track_Us = static_cast<float>(Config.pitch_track_init_us);
        Pitch_Track_Target_Us = Config.pitch_track_init_us;
        Last_Pitch_Track_Accept_Id = 0U;
        Last_Pitch_Track_Ms = now_ms;
        Approach_Saw_Low_Close_Target = false;
        Approach_Low_Far_Jump_Frames = 0U;
        Approach_Hook_Latched = false;
    }
    else
    {
        Pitch_Track_Active = false;
        Pitch_Track_Low_Zone = false;
        Pitch_Track_Us = static_cast<float>(Config.pitch_track_init_us);
        Pitch_Track_Target_Us = Config.pitch_track_init_us;
        Last_Pitch_Track_Ms = 0U;
        Approach_Saw_Low_Close_Target = false;
        Approach_Low_Far_Jump_Frames = 0U;
        Approach_Hook_Latched = false;
    }
    if (next != MISSION_APPROACH_HOME)
    {
        Reset_Home_Align_Filter();
    }
    if (next == MISSION_PRE_MATCH || next == MISSION_SEARCH_TARGET || next == MISSION_INSPECT_CORRAL)
    {
        Drop_Detour_Attempts = 0U;
        Drop_Oblique_Realign_Attempts = 0U;
    }
    if (next == MISSION_PRE_MATCH || next == MISSION_MATCH_FINISHED || next == MISSION_FAULT_STOP ||
        next == MISSION_SEARCH_TARGET || next == MISSION_INSPECT_CORRAL || next == MISSION_DROP_OPEN_AND_PUSH)
    {
        Last_Home_Raw_Dir = 0;
    }
    if (next == MISSION_PRE_MATCH || next == MISSION_SEARCH_TARGET || next == MISSION_BACK_OUT_SEPARATE ||
        next == MISSION_MATCH_FINISHED || next == MISSION_FAULT_STOP)
    {
        Reset_Drop_Recovery();
    }
    if (next == MISSION_PRE_MATCH || next == MISSION_LAUNCH_CROSS_BUMPS ||
        next == MISSION_APPROACH_TARGET || next == MISSION_FIND_HOME ||
        next == MISSION_MATCH_FINISHED || next == MISSION_FAULT_STOP)
    {
        Search_Scan_Dir = 0;
    }
    if (next == MISSION_PRE_MATCH || next == MISSION_MATCH_FINISHED || next == MISSION_FAULT_STOP)
    {
        Has_Last_Target_Err = false;
        Last_Target_Err_Rad = 0.0f;
        Home_Heading_Valid = false;
        Home_Entry_Heading_Rad = 0.0f;
    }
    if (next != MISSION_PRE_MATCH)
    {
        Pre_Match_Settle_Gen = 0U;
        Pre_Match_Rx_Fence_Pending = false;
    }
    if (next == MISSION_FAULT_STOP)
    {
        Active_Step_Code = MISSION_STEP_FAULT_STOP;
        Active_Step_Progress = 0U;
    }
    else if (next == MISSION_MATCH_FINISHED)
    {
        Active_Step_Code = MISSION_STEP_MATCH_FINISHED;
        Active_Step_Progress = 0U;
    }
    Clear_Pending_Vision_Events();
}

void Class_Rescue_Mission::Update_Step_Telemetry(const Struct_Mission_Inputs &in, const Struct_Mission_Output &out,
                                                 bool vision_fresh, bool hold_standstill, bool hold_vision_stale)
{
    uint8_t code = MISSION_STEP_NONE;
    uint8_t progress = 0U;

    if (State == MISSION_FAULT_STOP)
    {
        code = MISSION_STEP_FAULT_STOP;
    }
    else if (State == MISSION_MATCH_FINISHED)
    {
        code = MISSION_STEP_MATCH_FINISHED;
    }
    else if (hold_standstill)
    {
        code = MISSION_STEP_HOLD_STANDSTILL_GATE;
    }
    else if (hold_vision_stale)
    {
        code = MISSION_STEP_HOLD_VISION_STALE;
    }
    else
    {
        switch (State)
        {
        case MISSION_PRE_MATCH:
            if (Run_Mode == RESCUE_MODE_BENCH_STRAIGHT)
            {
                code = MISSION_STEP_PRE_BENCH_IDLE;
            }
            else if (Pre_Match_Wait_Servo_Apply || !in.gate_settled || !in.camera_settled)
            {
                code = MISSION_STEP_PRE_WAIT_SERVO;
            }
            else if (!vision_fresh || Pre_Match_Need_Post_Settle_Far)
            {
                code = MISSION_STEP_PRE_WAIT_FAR_FRAME;
            }
            else if (Team != RESCUE_TEAM_RED && Team != RESCUE_TEAM_BLUE)
            {
                code = MISSION_STEP_PRE_WAIT_TEAM;
            }
            else
            {
                code = MISSION_STEP_PRE_READY;
            }
            break;
        case MISSION_BENCH_STRAIGHT:
            code = MISSION_STEP_BENCH_RUNNING;
            break;
        case MISSION_LAUNCH_CROSS_BUMPS:
            code = MISSION_STEP_LAUNCH_CROSSING;
            progress = Launch_Retry_Count;
            break;
        case MISSION_SEARCH_TARGET:
            code = (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
                       ? MISSION_STEP_SEARCH_WAIT_FAR
                       : MISSION_STEP_SEARCH_SCAN;
            break;
        case MISSION_APPROACH_TARGET:
        {
            const bool target_ok =
                ((Latest_Vision.flags & VIS_FLAG_TARGET_VALID) != 0U) && Is_Target_Eligible(Latest_Vision.target_type);
            if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
            {
                code = MISSION_STEP_APPROACH_WAIT_FAR;
            }
            else if (!target_ok)
            {
                code = MISSION_STEP_APPROACH_LOST_HOLD;
            }
            else if (out.linear_mps > 0.0f)
            {
                code = MISSION_STEP_APPROACH_ADVANCE;
            }
            else
            {
                code = MISSION_STEP_APPROACH_ALIGN;
            }
            progress = Drop_Repush_Count;
            break;
        }
        case MISSION_INSPECT_CORRAL:
            if (Sub_Phase == 0U)
            {
                code = MISSION_STEP_INSPECT_CREEP;
            }
            else if (Sub_Phase == 2U)
            {
                code = MISSION_STEP_INSPECT_HOOK_SEAT;
            }
            else if (Sub_Phase == 3U)
            {
                code = MISSION_STEP_INSPECT_HOOK_PULL;
                progress = Hook_Clear_Streak;
            }
            else if (Sub_Phase == 4U)
            {
                code = MISSION_STEP_INSPECT_HOOK_STOP;
            }
            else if (in.chassis_active || !in.wheels_still || !in.gate_settled || !in.camera_settled)
            {
                code = MISSION_STEP_INSPECT_WAIT_SETTLE;
            }
            else if (Latest_Vision.camera_view != CAMERA_VIEW_NEAR)
            {
                code = MISSION_STEP_INSPECT_WAIT_NEAR;
            }
            else
            {
                code = MISSION_STEP_INSPECT_CONFIRM;
                progress = Confirm_Count;
            }
            break;
        case MISSION_BACK_OUT_SEPARATE:
            if (Sub_Phase == 0U)
            {
                code = MISSION_STEP_SEPARATE_OPEN_WAIT;
            }
            else if (Sub_Phase == 1U)
            {
                code = MISSION_STEP_SEPARATE_BACKOUT;
            }
            else if (Sub_Phase == 2U)
            {
                code = MISSION_STEP_SEPARATE_STANDSTILL;
            }
            else if (Sub_Phase == 3U)
            {
                code = MISSION_STEP_SEPARATE_TURN;
            }
            else if (Sub_Phase == 4U)
            {
                code = MISSION_STEP_SEPARATE_SWEEP_CLOSE;
                progress = Separate_Sweep_Prep_Stage;
            }
            else if (Sub_Phase == 5U)
            {
                code = MISSION_STEP_SEPARATE_SWEEP_TURN;
            }
            else if (Sub_Phase == 6U)
            {
                code = MISSION_STEP_SEPARATE_SWEEP_RETREAT;
            }
            else
            {
                code = MISSION_STEP_SEPARATE_SWEEP_STANDSTILL;
            }
            break;
        case MISSION_FIND_HOME:
            code = (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
                       ? MISSION_STEP_FIND_HOME_WAIT_FAR
                       : MISSION_STEP_FIND_HOME_SCAN;
            break;
        case MISSION_APPROACH_HOME:
            if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
            {
                code = MISSION_STEP_APPROACH_HOME_WAIT_FAR;
            }
            else if ((Latest_Vision.flags & VIS_FLAG_HOME_VALID) == 0U)
            {
                code = MISSION_STEP_APPROACH_HOME_LOST_HOLD;
            }
            else if (out.linear_mps > 0.0f)
            {
                code = MISSION_STEP_APPROACH_HOME_ADVANCE;
            }
            else
            {
                code = MISSION_STEP_APPROACH_HOME_ALIGN;
            }
            break;
        case MISSION_DROP_OPEN_AND_PUSH:
            if (Sub_Phase == 2U)
            {
                code = MISSION_STEP_DROP_PUSHING;
                progress = Drop_Repush_Count;
            }
            else if (in.chassis_active || !in.wheels_still || !in.gate_settled || !in.camera_settled)
            {
                code = MISSION_STEP_DROP_PRECHECK_WAIT;
            }
            else if (Latest_Vision.camera_view != CAMERA_VIEW_NEAR)
            {
                code = MISSION_STEP_DROP_PRECHECK_WAIT_NEAR;
            }
            else if (Drop_Blocked_Count > 0U)
            {
                code = MISSION_STEP_DROP_PRECHECK_BLOCKED;
                progress = Drop_Blocked_Count;
            }
            else if (Drop_Excess_Count > 0U)
            {
                code = MISSION_STEP_DROP_PRECHECK_EXCESS;
                progress = Drop_Excess_Count;
            }
            else if (Drop_Empty_Count > 0U)
            {
                code = MISSION_STEP_DROP_PRECHECK_EMPTY;
                progress = Drop_Empty_Count;
            }
            else
            {
                code = MISSION_STEP_DROP_PRECHECK_VERIFY;
                progress = Confirm_Count;
            }
            break;
        case MISSION_DROP_BACKOUT_VERIFY:
            if (Sub_Phase == 0U)
            {
                code = MISSION_STEP_DROP_OPEN_WAIT;
            }
            else if (Sub_Phase == 1U)
            {
                code = MISSION_STEP_DROP_BACKOUT;
            }
            else if (Sub_Phase == 2U)
            {
                if (in.chassis_active || !in.wheels_still || !in.gate_settled ||
                    !in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
                {
                    code = MISSION_STEP_DROP_VERIFY_WAIT;
                }
                else if (Drop_Residual_Count > 0U)
                {
                    code = MISSION_STEP_DROP_VERIFY_RESIDUAL;
                    progress = Drop_Residual_Count;
                }
                else
                {
                    code = MISSION_STEP_DROP_VERIFY_CLEAR;
                    progress = Confirm_Count;
                }
            }
            else
            {
                code = MISSION_STEP_DROP_TURN_AWAY;
            }
            break;
        case MISSION_ESCAPE_RECOVERY:
            if (Sub_Phase == 3U)
            {
                code = MISSION_STEP_ESCAPE_STOP_WAIT;
                progress = Consecutive_Escapes;
            }
            else if (Sub_Phase == 0U)
            {
                code = MISSION_STEP_ESCAPE_REVERSE;
                progress = Consecutive_Escapes;
            }
            else if (Sub_Phase == 1U)
            {
                code = MISSION_STEP_ESCAPE_STANDSTILL;
                progress = Consecutive_Escapes;
            }
            else if (Sub_Phase == 2U)
            {
                code = MISSION_STEP_ESCAPE_TURN;
                progress = Consecutive_Escapes;
            }
            else if (Sub_Phase == 4U)
            {
                code = MISSION_STEP_ESCAPE_DETOUR_ARC;
                progress = Drop_Detour_Attempts;
            }
            else
            {
                code = MISSION_STEP_ESCAPE_REPOS_FWD;
                progress = Drop_Repush_Count;
            }
            break;
        default:
            break;
        }
    }

    Active_Step_Code = code;
    Active_Step_Progress = progress;
}

void Class_Rescue_Mission::Clear_Cargo()
{
    Cargo_Already_Confirmed = false;
    Cargo_Is_Casualty = false;
    Cargo_Green = 0U;
    Cargo_Black = 0U;
    Cargo_Orange = 0U;
    Drop_Detour_Attempts = 0U;
}

void Class_Rescue_Mission::Record_Progress(uint32_t now_ms, bool reset_escapes)
{
    Last_Progress_Ms = now_ms;
    Progress_Dist_Accum_M = 0.0f;
    Progress_Yaw_Accum_Rad = 0.0f;
    if (reset_escapes)
    {
        Consecutive_Escapes = 0U;
    }
}

float Class_Rescue_Mission::Available_Reverse_M(bool vision_fresh, bool rear_sensor_clear,
                                                bool opponent_alert, float requested_abs_m) const
{
    (void)vision_fresh;
    (void)rear_sensor_clear;
    (void)opponent_alert;
    return (requested_abs_m > 0.0f) ? requested_abs_m : 0.0f;
}

bool Class_Rescue_Mission::Is_Reverse_Clearance_Lost(bool rear_sensor_clear) const
{
    (void)rear_sensor_clear;
    return false;
}

bool Class_Rescue_Mission::Is_Active_Reverse_State() const
{
    return Reverse_Motion_In_Flight ||
           (State == MISSION_INSPECT_CORRAL && (Sub_Phase == 3U || Sub_Phase == 4U)) ||
           (State == MISSION_BACK_OUT_SEPARATE &&
            (Sub_Phase == 1U || Sub_Phase == 2U ||
             (Sub_Phase == 4U && (Separate_Sweep_Prep_Stage == 1U || Separate_Sweep_Prep_Stage == 2U)) ||
             (Sub_Phase == 6U && Separate_Sweep_Retreat_Started) || Sub_Phase == 7U)) ||
           (State == MISSION_DROP_BACKOUT_VERIFY && Sub_Phase == 1U) ||
           (State == MISSION_ESCAPE_RECOVERY && (Sub_Phase == 0U || Sub_Phase == 1U));
}

bool Class_Rescue_Mission::Is_Fresh_Standstill(const Struct_Mission_Inputs &in) const
{
    if (in.chassis_active || !in.wheels_still)
    {
        return false;
    }
    if (!in.use_motor_feedback_seq)
    {
        return true;
    }
    if (Standstill_Boundary_Pending)
    {
        return false;
    }
    const bool m0_fresh = ((uint32_t)(in.motor_feedback_seq[0] - Standstill_Gate_Motor_Seq[0]) != 0U) ||
                          ((uint32_t)(in.motor_feedback_ms[0] - Standstill_Gate_Motor_Ms[0]) != 0U);
    const bool m1_fresh = ((uint32_t)(in.motor_feedback_seq[1] - Standstill_Gate_Motor_Seq[1]) != 0U) ||
                          ((uint32_t)(in.motor_feedback_ms[1] - Standstill_Gate_Motor_Ms[1]) != 0U);
    return m0_fresh && m1_fresh;
}

void Class_Rescue_Mission::Engage_Standstill_Gate(uint32_t now_ms, const Struct_Mission_Inputs &in)
{
    if (!Require_Standstill_Gate)
    {
        Require_Standstill_Gate = true;
        Standstill_Gate_Start_Ms = now_ms;
        Standstill_Gate_Motor_Seq[0] = in.motor_feedback_seq[0];
        Standstill_Gate_Motor_Seq[1] = in.motor_feedback_seq[1];
        Standstill_Gate_Motor_Ms[0] = in.motor_feedback_ms[0];
        Standstill_Gate_Motor_Ms[1] = in.motor_feedback_ms[1];
        // When motor CAN feedback sequence tracking is active, require the control task to latch
        // the post-stop feedback boundary AFTER applying Emergency_Stop and transmitting zero torque.
        Standstill_Boundary_Pending = in.use_motor_feedback_seq;
    }
}

bool Class_Rescue_Mission::Wait_Chassis_Still_Or_Fault(const Struct_Mission_Inputs &in, bool hard_stop,
                                                       Struct_Mission_Output &out)
{
    if (!in.chassis_active && in.wheels_still)
    {
        return false;
    }
    if ((uint32_t)(in.now_ms - State_Enter_Ms) >= 1500U)
    {
        Fault_Stop(in.now_ms);
        out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
    }
    else
    {
        out.drive_action = hard_stop ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
    }
    return true;
}

void Class_Rescue_Mission::Enter_Reverse_Standstill(uint8_t next_sub_phase, bool abrupt_stop,
                                                    const Struct_Mission_Inputs &in,
                                                    Struct_Mission_Output &out)
{
    Sub_Phase = next_sub_phase;
    State_Enter_Ms = in.now_ms;
    Standstill_Abrupt_Stop = abrupt_stop;
    if (abrupt_stop || in.use_motor_feedback_seq)
    {
        Engage_Standstill_Gate(in.now_ms, in);
    }
    out.drive_action = (abrupt_stop || in.use_motor_feedback_seq)
                           ? DRIVE_ACTION_EMERGENCY_STOP
                           : DRIVE_ACTION_SOFT_STOP;
}

void Class_Rescue_Mission::Command_Distance_Move(float distance_m, float speed_mps, uint32_t timeout_ms,
                                                 Struct_Mission_Output &out) const
{
    out.drive_action = DRIVE_ACTION_START_DISTANCE;
    out.distance_m = distance_m;
    out.speed_mps = speed_mps;
    out.motion_timeout_ms = timeout_ms;
}

void Class_Rescue_Mission::Command_Turn_Move(float delta_yaw_rad, uint32_t timeout_ms,
                                             Struct_Mission_Output &out) const
{
    out.drive_action = DRIVE_ACTION_START_TURN;
    out.delta_yaw_rad = delta_yaw_rad;
    out.angular_rad_s = Config.align_max_omega_rad_s;
    out.motion_timeout_ms = timeout_ms;
}

float Class_Rescue_Mission::Compute_Align_Omega(float err_rad, float min_omega_rad_s) const
{
    const float abs_err = std::fabs(err_rad);
    if (!(abs_err > Config.align_deadband_rad))
    {
        return 0.0f;
    }
    const float raw_mag = min_omega_rad_s + Config.align_kp_omega * (abs_err - Config.align_deadband_rad);
    const float mag = std::min(raw_mag, Config.align_max_omega_rad_s);
    return (err_rad >= 0.0f) ? mag : -mag;
}

float Class_Rescue_Mission::Compute_Approach_Linear_Mps(float abs_err_rad, float max_forward_err_rad) const
{
    const float cone = (max_forward_err_rad > 0.0f) ? max_forward_err_rad : Config.approach_forward_err_rad;
    const float align_scale =
        std::clamp(1.0f - abs_err_rad / std::max(0.01f, cone), 0.0f, 1.0f);
    return Config.approach_min_speed_mps +
           align_scale * (Config.approach_max_speed_mps - Config.approach_min_speed_mps);
}
