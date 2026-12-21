#include "rescue_mission.h"

#include <algorithm>
#include <cmath>

static constexpr uint32_t Proven_Corridor_Expiry_Ms = 3000U;
static constexpr float Proven_Corridor_Max_Yaw_Rad = 0.10f; // ~5.7 deg cumulative turn invalidates straight corridor

void Class_Rescue_Mission::Step_Pre_Match(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                          Struct_Mission_Output &out)
{
    out.drive_action = DRIVE_ACTION_IDLE;
    if (Run_Mode != RESCUE_MODE_BENCH_STRAIGHT)
    {
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        const uint8_t vis_pre_match_gen = static_cast<uint8_t>(
            (Latest_Vision.flags & VIS_FLAG_PRE_MATCH_GEN_MASK) >> VIS_FLAG_PRE_MATCH_GEN_SHIFT);
        if (Pre_Match_Wait_Servo_Apply)
        {
            // This tick's settled bits still belong to the previous (bench) servo targets;
            // command open/FAR first and require settled observation + post-settle capture ack.
            Pre_Match_Wait_Servo_Apply = false;
            Pre_Match_Settled_Latched = false;
            Pre_Match_Need_Post_Settle_Far = true;
            Pre_Match_Settle_Gen = 0U;
            Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
        }
        else if (!in.gate_settled || !in.camera_settled)
        {
            Pre_Match_Settled_Latched = false;
            Pre_Match_Need_Post_Settle_Far = true;
            Pre_Match_Settle_Gen = 0U;
            Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
        }
        else if (!Pre_Match_Settled_Latched)
        {
            // First tick observing BOTH open and FAR targets settled: advance the 2-bit non-zero
            // settle generation (1..3), fence any buffered/partial UART RX bytes, and refuse launch
            // on this boundary tick when waiting for post-settle vision so only a genuinely new FAR
            // frame acknowledging this transition's generation can authorize launch.
            Pre_Match_Settled_Latched = true;
            Pre_Match_Last_Gen = static_cast<uint8_t>((Pre_Match_Last_Gen % 3U) + 1U);
            Pre_Match_Settle_Gen = Pre_Match_Last_Gen;
            if (Pre_Match_Need_Post_Settle_Far || !ctx.vision_fresh)
            {
                Pre_Match_Need_Post_Settle_Far = true;
                Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
                Pre_Match_Rx_Fence_Pending = true;
            }
        }
        else if (!ctx.vision_fresh)
        {
            Pre_Match_Need_Post_Settle_Far = true;
            Pre_Match_Settle_Accept_Id = Vision_Accept_Counter;
        }
        else if (Pre_Match_Need_Post_Settle_Far &&
                 Latest_Vision.camera_view == CAMERA_VIEW_FAR &&
                 Vision_Accept_Counter != Pre_Match_Settle_Accept_Id &&
                 Pre_Match_Settle_Gen != 0U &&
                 vis_pre_match_gen == Pre_Match_Settle_Gen)
        {
            Pre_Match_Need_Post_Settle_Far = false;
        }
    }
    else
    {
        Pre_Match_Settle_Gen = 0U;
        Pre_Match_Settled_Latched = false;
    }
    if (in.button_pressed && in.can_launch)
    {
        if (Run_Mode == RESCUE_MODE_BENCH_STRAIGHT)
        {
            Enter_State(MISSION_BENCH_STRAIGHT, in.now_ms);
            out.drive_action = DRIVE_ACTION_BENCH_STRAIGHT;
        }
        else if ((Team == RESCUE_TEAM_RED || Team == RESCUE_TEAM_BLUE) &&
                 ctx.vision_fresh &&
                 !Gate_Closed_Cmd && !Camera_Near_Cmd &&
                 in.gate_settled && in.camera_settled)
        {
            Config_Locked = true;
            Match_Start_Ms = in.now_ms;
            Cluster_Reject_Count = 0U;
            Has_Run_Sweep = false;
            Last_Sweep_Ms = 0U;
            Search_Scan_Dir = 0;
            Vision_Outage_Active = false;
            Interrupted_By_Stale_Vision = false;
            Proven_Rear_Clear_M = 0.0f;
            Proven_Rear_Yaw_Accum_Rad = 0.0f;
            Last_Forward_Clear_Ms = in.now_ms;
            Record_Progress(in.now_ms, true);
            Gate_Closed_Cmd = false;
            Camera_Near_Cmd = false;
            Enter_State(MISSION_LAUNCH_CROSS_BUMPS, in.now_ms);
            Home_Heading_Valid = false;
            Home_Entry_Heading_Rad = 0.0f;
            if (in.heading_valid && std::isfinite(in.heading_rad) &&
                Start_Zone >= 1U && Start_Zone <= 4U)
            {
                // 纵深出区默认摆法：Z1/Z2（图上方）车头朝图下（南），Z3/Z4（图下方）车头朝图上（北）。
                // 红方安全区在北边中点（垂直入坡朝北），蓝方安全区在南边中点（垂直入坡朝南）。
                const bool launch_faces_north = (Start_Zone == 3U || Start_Zone == 4U);
                const bool home_entry_north = (Team == RESCUE_TEAM_RED);
                const float offset_rad = (launch_faces_north == home_entry_north) ? 0.0f : Pi_Rad;
                Home_Entry_Heading_Rad = Wrap_Angle_Rad(in.heading_rad + offset_rad);
                Home_Heading_Valid = true;
            }
            out.gate_closed = Gate_Closed_Cmd;
            out.camera_near = Camera_Near_Cmd;
            Command_Distance_Move(Config.bump_cross_distance_m, Config.bump_cross_speed_mps, 10000U, out);
        }
        else
        {
            // Refuse blind competition launch if team not selected, MaixCAM offline, or servos/FAR view not settled.
            out.launch_rejected_cue = true;
        }
    }
}

void Class_Rescue_Mission::Step_Launch_Cross_Bumps(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                                   Struct_Mission_Output &out)
{
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    if (ctx.fwd_d > 0.0f)
    {
        Launch_Travelled_M += ctx.fwd_d;
    }
    if (in.chassis_motion_done)
    {
        Record_Progress(in.now_ms, true);
        Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
    }
    else if (in.chassis_motion_aborted || (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U))
    {
        const uint32_t elapsed_ms = static_cast<uint32_t>(in.now_ms - State_Enter_Ms);
        const float remaining_m = Config.bump_cross_distance_m - Launch_Travelled_M;
        if (remaining_m > 0.12f && Launch_Retry_Count < Config.launch_bump_max_retries && elapsed_ms < 9000U)
        {
            ++Launch_Retry_Count;
            Command_Distance_Move(remaining_m, Config.bump_cross_speed_mps, 10000U - elapsed_ms, out);
        }
        else
        {
            Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
    }
    else
    {
        out.drive_action = DRIVE_ACTION_KEEP;
    }
}

void Class_Rescue_Mission::Step_Terminal_State(const Struct_Mission_Inputs &in, Struct_Mission_Output &out)
{
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    out.drive_action = DRIVE_ACTION_IDLE;
    // 停稳且硬件正常时，再按一次 PA15 即可回到待机重新发车，无需每次按复位键。
    if (in.button_pressed && in.hardware_ready && in.wheels_still && !in.chassis_active)
    {
        Config_Locked = false;
        First_Green_Unlocked = false;
        Delivered_Green = 0U;
        Delivered_Black = 0U;
        Delivered_Orange = 0U;
        Consecutive_Escapes = 0U;
        Cluster_Reject_Count = 0U;
        Has_Run_Sweep = false;
        Last_Sweep_Ms = 0U;
        Search_Scan_Dir = 0;
        Match_Start_Ms = 0U;
        Match_Final_Elapsed_Ms = 0U;
        Vision_Outage_Active = false;
        Interrupted_By_Stale_Vision = false;
        Clear_Cargo();
        Reset_Drop_Recovery();
        Pre_Match_Wait_Servo_Apply = true;
        Enter_State(MISSION_PRE_MATCH, in.now_ms);
    }
}

Struct_Mission_Output Class_Rescue_Mission::Update(const Struct_Mission_Inputs &in)
{
    Struct_Mission_Output out{};
    out.gate_closed = Gate_Closed_Cmd;
    out.camera_near = Camera_Near_Cmd;
    out.pitch_track_active = Pitch_Track_Active;
    out.pitch_track_us = Pitch_Track_Target_Us;

    const bool is_competition_active =
        State >= MISSION_LAUNCH_CROSS_BUMPS && State <= MISSION_ESCAPE_RECOVERY;

    // Hard safety: hardware fault stops immediately and never auto-restarts.
    if (!in.hardware_ready)
    {
        Fault_Stop(in.now_ms);
        out.gate_closed = Gate_Closed_Cmd;
        out.camera_near = Camera_Near_Cmd;
        out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
        Update_Step_Telemetry(in, out, false, false, false);
        return out;
    }

    // Match 3-minute timer enforcement.
    if (is_competition_active && (uint32_t)(in.now_ms - Match_Start_Ms) >= Config.match_duration_ms)
    {
        const bool was_reversing = Is_Active_Reverse_State() || Require_Standstill_Gate;
        Match_Final_Elapsed_Ms = Config.match_duration_ms;
        Clear_Cargo();
        Reverse_Motion_In_Flight = false;
        Require_Standstill_Gate = false;
        Standstill_Boundary_Pending = false;
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        Enter_State(MISSION_MATCH_FINISHED, in.now_ms);
        out.gate_closed = Gate_Closed_Cmd;
        out.camera_near = Camera_Near_Cmd;
        out.drive_action = was_reversing ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
        Update_Step_Telemetry(in, out, false, false, false);
        return out;
    }

    // Manual button press while running cleanly aborts the run (immediate emergency stop if reversing).
    if (in.button_pressed && is_competition_active)
    {
        const bool was_reversing = Is_Active_Reverse_State() || Require_Standstill_Gate;
        Match_Final_Elapsed_Ms = in.now_ms - Match_Start_Ms;
        Clear_Cargo();
        Reverse_Motion_In_Flight = false;
        Require_Standstill_Gate = false;
        Standstill_Boundary_Pending = false;
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        Enter_State(MISSION_MATCH_FINISHED, in.now_ms);
        out.gate_closed = Gate_Closed_Cmd;
        out.camera_near = Camera_Near_Cmd;
        out.drive_action = was_reversing ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
        Update_Step_Telemetry(in, out, false, false, false);
        return out;
    }

    // Any UART RX fault/unhealthy observation invalidates cached pre-fault vision so rearming
    // the UART can never resume motion or VISION_FRESH until a newly accepted frame arrives.
    if (!in.uart_rx_healthy)
    {
        On_Uart_Rx_Fault();
    }

    if (Reverse_Motion_In_Flight && !Require_Standstill_Gate && !in.use_motor_feedback_seq &&
        !in.chassis_active && in.wheels_still)
    {
        Reverse_Motion_In_Flight = false;
    }

    const bool vision_fresh = Is_Vision_Fresh(in.now_ms) && in.uart_rx_healthy;
    const bool non_near_view_event = Pending_Non_Near_View_Event;
    const bool near_hazard_event = Pending_Near_Hazard_Event;
    const bool near_cyan_event = Pending_Near_Cyan_Event;
    const bool near_non_valid_corral_event = Pending_Near_Non_Valid_Corral_Event;
    const bool opponent_alert_event = Pending_Opponent_Alert_Event;
    const bool rear_clear_lost_event = Pending_Rear_Clear_Lost_Event;
    const bool drop_path_blocked_event = Pending_Drop_Path_Blocked_Event;
    const bool near_cargo_mismatch_event = Pending_Near_Cargo_Mismatch_Event;
    const bool drop_unconfirmed_event = Pending_Drop_Unconfirmed_Event;
    Clear_Pending_Vision_Events();

    // Global standstill interlock after any cancelled/interrupted/completed reverse or push-abort transition:
    // inhibit ALL motion across ALL states until fresh post-stop feedback from EACH motor confirms
    // standstill, or latch a fault. Always reset & anchor confirmation streak while blocked AND at release
    // so no frame accepted before standstill release can ever count toward confirmation.
    if (Require_Standstill_Gate && is_competition_active)
    {
        Reset_Confirm_Streak();
        if (Is_Fresh_Standstill(in))
        {
            Require_Standstill_Gate = false;
            Standstill_Boundary_Pending = false;
            Reverse_Motion_In_Flight = false;
        }
        else
        {
            const bool near_view_ok = vision_fresh && !non_near_view_event && !near_hazard_event &&
                                      in.camera_settled && (Latest_Vision.camera_view == CAMERA_VIEW_NEAR);
            if (!near_view_ok || !in.wheels_still || in.chassis_active)
            {
                if (Gate_Closed_Cmd && !in.gate_settled)
                {
                    Clear_Cargo();
                    Gate_Closed_Cmd = false;
                    Camera_Near_Cmd = false;
                }
            }
            if ((uint32_t)(in.now_ms - Standstill_Gate_Start_Ms) >= 1500U)
            {
                Fault_Stop(in.now_ms);
            }
            out.gate_closed = Gate_Closed_Cmd;
            out.camera_near = Camera_Near_Cmd;
            out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
            Update_Step_Telemetry(in, out, vision_fresh, true, false);
            return out;
        }
    }

    const bool rear_sensor_clear =
        vision_fresh && !rear_clear_lost_event && ((Latest_Vision.flags & VIS_FLAG_REAR_CLEAR) != 0U);
    const bool opponent_alert =
        vision_fresh && (opponent_alert_event ||
                         ((Latest_Vision.flags & (VIS_FLAG_OPPONENT_NEAR | VIS_FLAG_OPPONENT_ZONE_NEAR)) != 0U));

    const float fwd_d = std::isfinite(in.forward_delta_m) ? in.forward_delta_m : 0.0f;
    const float yaw_d = std::isfinite(in.yaw_delta_rad) ? in.yaw_delta_rad : 0.0f;

    // Update proven rear swept corridor and cumulative progress watchdog during active competition.
    if (is_competition_active)
    {
        if (!vision_fresh || opponent_alert || in.chassis_stalled)
        {
            Proven_Rear_Clear_M = 0.0f;
            Proven_Rear_Yaw_Accum_Rad = 0.0f;
        }
        else
        {
            if (Proven_Rear_Clear_M > 0.0f || fwd_d > 0.0f)
            {
                Proven_Rear_Yaw_Accum_Rad += std::fabs(yaw_d);
            }
            if (Proven_Rear_Yaw_Accum_Rad >= Proven_Corridor_Max_Yaw_Rad)
            {
                // Any cumulative heading change >= ~5.7 deg invalidates the previous straight corridor.
                Proven_Rear_Clear_M = 0.0f;
                Proven_Rear_Yaw_Accum_Rad = 0.0f;
            }
            else if (fwd_d > 0.0f)
            {
                if (Proven_Rear_Clear_M == 0.0f)
                {
                    Proven_Rear_Yaw_Accum_Rad = std::fabs(yaw_d);
                }
                Proven_Rear_Clear_M = std::min(Config.max_proven_reverse_m, Proven_Rear_Clear_M + fwd_d);
                Last_Forward_Clear_Ms = in.now_ms;
            }
            else if (fwd_d < 0.0f)
            {
                Proven_Rear_Clear_M = std::max(0.0f, Proven_Rear_Clear_M + fwd_d);
                if (Proven_Rear_Clear_M == 0.0f)
                {
                    Proven_Rear_Yaw_Accum_Rad = 0.0f;
                }
            }
            else if (Proven_Rear_Clear_M > 0.0f &&
                     (uint32_t)(in.now_ms - Last_Forward_Clear_Ms) >= Proven_Corridor_Expiry_Ms)
            {
                Proven_Rear_Clear_M = 0.0f;
                Proven_Rear_Yaw_Accum_Rad = 0.0f;
            }
        }

        if (vision_fresh && !in.chassis_stalled && State != MISSION_ESCAPE_RECOVERY)
        {
            Progress_Dist_Accum_M += std::fabs(fwd_d);
            Progress_Yaw_Accum_Rad += std::fabs(yaw_d);
            if (Progress_Dist_Accum_M >= 0.08f || Progress_Yaw_Accum_Rad >= 0.25f)
            {
                Record_Progress(in.now_ms, false);
            }
        }

        // Unified vision freshness interlock across ALL active competition states:
        // never continue blind open-loop chassis motion or blind gate closure on stale/faulted vision.
        if (!vision_fresh)
        {
            if (!Vision_Outage_Active)
            {
                Vision_Outage_Active = true;
                Vision_Outage_Start_Ms = in.now_ms;
            }
            Interrupted_By_Stale_Vision = true;
            Reset_Confirm_Streak();
            if ((uint32_t)(in.now_ms - Vision_Outage_Start_Ms) >= Config.vision_abort_ms)
            {
                Fault_Stop(in.now_ms);
                out.gate_closed = Gate_Closed_Cmd;
                out.camera_near = Camera_Near_Cmd;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                Update_Step_Telemetry(in, out, false, false, true);
                return out;
            }
            // Never keep sweeping the corral arm closed while vision is stale or UART is faulted!
            if (Gate_Closed_Cmd && !in.gate_settled)
            {
                Clear_Cargo();
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = false;
            }
            const bool in_active_reverse = Is_Active_Reverse_State();
            if (in_active_reverse)
            {
                Engage_Standstill_Gate(in.now_ms, in);
            }
            out.gate_closed = Gate_Closed_Cmd;
            out.camera_near = Camera_Near_Cmd;
            out.drive_action = in_active_reverse ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
            Update_Step_Telemetry(in, out, false, false, true);
            return out;
        }

        Vision_Outage_Active = false;
        if (Interrupted_By_Stale_Vision)
        {
            Interrupted_By_Stale_Vision = false;
            const bool need_standstill = Is_Active_Reverse_State() || in.chassis_active || !in.wheels_still;
            // After pausing an open-loop motion due to stale vision, re-evaluate safely instead of resuming blind,
            // and retain the global standstill interlock until fresh post-stop feedback confirms wheels have stopped.
            if (State == MISSION_INSPECT_CORRAL && Sub_Phase >= 2U)
            {
                if (need_standstill)
                {
                    Engage_Standstill_Gate(in.now_ms, in);
                }
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
                out.gate_closed = Gate_Closed_Cmd;
                out.camera_near = Camera_Near_Cmd;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                Update_Step_Telemetry(in, out, vision_fresh, Require_Standstill_Gate, false);
                return out;
            }
            if (State == MISSION_BACK_OUT_SEPARATE || State == MISSION_ESCAPE_RECOVERY)
            {
                if (need_standstill)
                {
                    Engage_Standstill_Gate(in.now_ms, in);
                }
                if (State == MISSION_BACK_OUT_SEPARATE)
                {
                    // BACK_OUT_SEPARATE（含闭框左扫 C_SWEEP）从不携带已确认货物，闪断恢复后一律抬杆回 SEARCH_TARGET。
                    Gate_Closed_Cmd = false;
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
                }
                else if (Escape_Relocate_On_Done)
                {
                    Clear_Cargo();
                    Reset_Drop_Recovery();
                    Gate_Closed_Cmd = false;
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
                }
                else if (Gate_Closed_Cmd && Cargo_Already_Confirmed)
                {
                    // 前杆已闭框带货，闪断恢复后直接保持平视回 FIND_HOME，不再回跳旧版 CLOSE_GATE_VERIFY。
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_FIND_HOME, in.now_ms);
                }
                else
                {
                    Gate_Closed_Cmd = false;
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
                }
                out.gate_closed = Gate_Closed_Cmd;
                out.camera_near = Camera_Near_Cmd;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                Update_Step_Telemetry(in, out, vision_fresh, Require_Standstill_Gate, false);
                return out;
            }
            if (State == MISSION_DROP_OPEN_AND_PUSH && Sub_Phase == 2U)
            {
                if (need_standstill)
                {
                    Engage_Standstill_Gate(in.now_ms, in);
                }
                // 闭杆推坡中途遇视觉断流：先请求抬杆（2100 us）并原地停稳，待抬杆到位后再转身脱离。
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_DROP_BACKOUT_VERIFY, in.now_ms);
                Sub_Phase = 2U;
                Standstill_Abrupt_Stop = true;
                out.gate_closed = Gate_Closed_Cmd;
                out.camera_near = Camera_Near_Cmd;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                Update_Step_Telemetry(in, out, vision_fresh, Require_Standstill_Gate, false);
                return out;
            }
            if (State == MISSION_DROP_BACKOUT_VERIFY && Sub_Phase == 3U)
            {
                if (need_standstill)
                {
                    Engage_Standstill_Gate(in.now_ms, in);
                }
                Camera_Near_Cmd = false;
                Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
                out.gate_closed = Gate_Closed_Cmd;
                out.camera_near = Camera_Near_Cmd;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                Update_Step_Telemetry(in, out, vision_fresh, Require_Standstill_Gate, false);
                return out;
            }
            if (State == MISSION_DROP_BACKOUT_VERIFY && (Sub_Phase == 0U || Sub_Phase == 1U || need_standstill))
            {
                if (need_standstill)
                {
                    Engage_Standstill_Gate(in.now_ms, in);
                }
                Sub_Phase = 2U;
                State_Enter_Ms = in.now_ms;
                Standstill_Abrupt_Stop = true;
                Reset_Confirm_Streak();
                Drop_Verify_Saw_Residual = false;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
                Update_Step_Telemetry(in, out, vision_fresh, Require_Standstill_Gate, false);
                return out;
            }
        }

        // 仅在场中寻物/寻区/逼近阶段触发堵转脱困；发车越减速带与推坡卸货由各自状态处理，
        // 避免压减速带被退回出发区或推坡顶边沿跳过卸货收尾与首单解锁。
        const bool forward_motion_state =
            State == MISSION_SEARCH_TARGET || State == MISSION_APPROACH_TARGET ||
            State == MISSION_FIND_HOME || State == MISSION_APPROACH_HOME;
        if (forward_motion_state && in.chassis_stalled)
        {
            const float rev_m = Available_Reverse_M(
                vision_fresh, rear_sensor_clear, opponent_alert, std::fabs(Config.escape_backout_m));
            Start_Escape(in, rev_m, out);
            out.gate_closed = Gate_Closed_Cmd;
            out.camera_near = Camera_Near_Cmd;
            Update_Step_Telemetry(in, out, vision_fresh, false, false);
            return out;
        }
    }

    const Struct_Update_Context ctx = {
        vision_fresh,
        non_near_view_event,
        near_hazard_event,
        near_cyan_event,
        near_non_valid_corral_event,
        opponent_alert,
        rear_sensor_clear,
        drop_path_blocked_event,
        near_cargo_mismatch_event,
        drop_unconfirmed_event,
        fwd_d,
        yaw_d,
    };

    switch (State)
    {
    case MISSION_PRE_MATCH:
        Step_Pre_Match(in, ctx, out);
        break;
    case MISSION_BENCH_STRAIGHT:
        out.drive_action = DRIVE_ACTION_BENCH_STRAIGHT;
        if (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U)
        {
            Enter_State(MISSION_PRE_MATCH, in.now_ms);
            out.drive_action = DRIVE_ACTION_IDLE;
        }
        break;
    case MISSION_LAUNCH_CROSS_BUMPS:
        Step_Launch_Cross_Bumps(in, ctx, out);
        break;
    case MISSION_SEARCH_TARGET:
        Step_Search_Target(in, out);
        break;
    case MISSION_APPROACH_TARGET:
        Step_Approach_Target(in, out);
        break;
    case MISSION_INSPECT_CORRAL:
        Step_Inspect_Corral(in, ctx, out);
        break;
    case MISSION_BACK_OUT_SEPARATE:
        Step_Back_Out_Separate(in, ctx, out);
        break;
    case MISSION_FIND_HOME:
        Step_Find_Home(in, out);
        break;
    case MISSION_APPROACH_HOME:
        Step_Approach_Home(in, ctx, out);
        break;
    case MISSION_DROP_OPEN_AND_PUSH:
        Step_Drop_Open_And_Push(in, ctx, out);
        break;
    case MISSION_DROP_BACKOUT_VERIFY:
        Step_Drop_Backout_Verify(in, ctx, out);
        break;
    case MISSION_ESCAPE_RECOVERY:
        Step_Escape_Recovery(in, ctx, out);
        break;
    case MISSION_MATCH_FINISHED:
    case MISSION_FAULT_STOP:
        Step_Terminal_State(in, out);
        break;
    default:
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        out.drive_action = DRIVE_ACTION_IDLE;
        break;
    }

    if ((out.drive_action == DRIVE_ACTION_START_DISTANCE && out.distance_m < 0.0f) ||
        (out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < 0.0f))
    {
        Reverse_Motion_In_Flight = true;
    }
    out.gate_closed = Gate_Closed_Cmd;
    out.camera_near = Camera_Near_Cmd;
    out.pitch_track_active = Pitch_Track_Active;
    out.pitch_track_us = Pitch_Track_Target_Us;
    Update_Step_Telemetry(in, out, vision_fresh, false, false);
    return out;
}
