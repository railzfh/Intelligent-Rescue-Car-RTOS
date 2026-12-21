#include "rescue_mission.h"

#include <algorithm>
#include <cmath>

static constexpr float Pitch_Track_Gate_Drop_Us = 1150.0f;    // Must match Pitch_Open_Gate_Min_Us in tsk_config_and_callback.cpp
static constexpr float Pitch_Track_Low_Zone_Max_Us = 1145.0f; // Stays below 1150 us once lowered so open gate does not chatter

void Class_Rescue_Mission::Abort_Inspect_To_Separate(uint32_t now_ms)
{
    const bool was_relocate = (Drop_Recovery_Mode == DROP_RECOVERY_RELOCATE);
    const float away_sign = (Drop_Reposition_Sign >= 0.0f) ? -1.0f : 1.0f;
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    Enter_State(MISSION_BACK_OUT_SEPARATE, now_ms);
    if (was_relocate)
    {
        Pending_Separate_Turn_Rad = Config.drop_turn_away_rad;
        Pending_Separate_Turn_Sign = away_sign;
    }
}

void Class_Rescue_Mission::Start_Cluster_Sweep(const Struct_Mission_Inputs &in, bool skip_backout,
                                               Struct_Mission_Output &out)
{
    // 密集堆连续拒收升级（开杆偏右左扫）：保持前杆抬起（不闭框，保护右活动杆并避免兜杂块），
    // 先在 Sub 4 退位/右偏 33°/前进 18 cm 走到物块右侧（若刚从 D_HOOK 拉离退够 >= 10 cm 则直接前靠），
    // 使物块落到左侧固定杆的光滑左外侧，再在 Sub 5 车头向左（+omega CCW）扫散外缘物块。
    const bool was_reversing = Is_Active_Reverse_State();
    Cluster_Reject_Count = 0U;
    Has_Run_Sweep = true;
    Last_Sweep_Ms = in.now_ms;
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
    Separate_Sweep_Active = true;
    Separate_Sweep_Prep_Stage = 0U;
    Separate_Sweep_Skip_Backout = skip_backout;
    Sub_Phase = 4U;
    if (was_reversing || in.chassis_active || !in.wheels_still)
    {
        if (was_reversing || in.use_motor_feedback_seq)
        {
            Engage_Standstill_Gate(in.now_ms, in);
        }
        out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
    }
    else
    {
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
    }
}

void Class_Rescue_Mission::Handle_Inspect_Reject(const Struct_Mission_Inputs &in, bool has_cyan,
                                                 Struct_Mission_Output &out)
{
    const bool was_reversing = Is_Active_Reverse_State();
    const bool skip_sweep_backout =
        (State == MISSION_INSPECT_CORRAL && Sub_Phase == 3U &&
         Hook_Pull_Travelled_M >= Config.sweep_skip_backout_min_m);
    if (Drop_Recovery_Mode == DROP_RECOVERY_NONE && Cluster_Reject_Count < 255U)
    {
        ++Cluster_Reject_Count;
    }
    const bool sweep_cooldown_ok =
        !Has_Run_Sweep || ((uint32_t)(in.now_ms - Last_Sweep_Ms) >= Config.sweep_cooldown_ms);
    const bool should_sweep =
        !has_cyan && (Drop_Recovery_Mode == DROP_RECOVERY_NONE) &&
        (Config.sweep_reject_threshold > 0U) &&
        (Cluster_Reject_Count >= Config.sweep_reject_threshold) && sweep_cooldown_ok;
    if (should_sweep)
    {
        Start_Cluster_Sweep(in, skip_sweep_backout, out);
        return;
    }
    Abort_Inspect_To_Separate(in.now_ms);
    if (was_reversing || in.chassis_active || !in.wheels_still)
    {
        if (was_reversing || in.use_motor_feedback_seq)
        {
            Engage_Standstill_Gate(in.now_ms, in);
        }
        out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
    }
    else
    {
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
    }
}

void Class_Rescue_Mission::Start_Separate_Turn(uint32_t now_ms, Struct_Mission_Output &out)
{
    const float sep_turn_rad =
        (Pending_Separate_Turn_Rad > 0.0f) ? Pending_Separate_Turn_Rad : Config.separate_turn_rad;
    const float sep_turn_sign =
        (Pending_Separate_Turn_Sign != 0.0f) ? Pending_Separate_Turn_Sign : Escape_Sign;
    Active_Separate_Turn_Sign = (sep_turn_sign >= 0.0f) ? 1.0f : -1.0f;
    Sub_Phase = 3U;
    State_Enter_Ms = now_ms;
    Command_Turn_Move(sep_turn_sign * sep_turn_rad, 4000U, out);
    // 连续分离保持同向旋转扫向场中其他孤立物块，避免左右交替摆回同一对双块。
}

void Class_Rescue_Mission::Step_Search_Target(const Struct_Mission_Inputs &in, Struct_Mission_Output &out)
{
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
    {
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
        return;
    }
    if ((Latest_Vision.flags & VIS_FLAG_TARGET_VALID) != 0U &&
        Is_Target_Eligible(Latest_Vision.target_type))
    {
        const float err_rad = Bearing_Err_To_Rad(Latest_Vision.target_err_x_mrad);
        Last_Target_Seen_Ms = in.now_ms;
        Last_Target_Err_Rad = err_rad;
        Has_Last_Target_Err = true;
        Enter_State(MISSION_APPROACH_TARGET, in.now_ms);
        // 发现目标立即按误差方向平滑施加居中角速度（从死区外连续线性起步，防过冲摇摆）。
        const float omega = Compute_Align_Omega(err_rad, Config.align_min_omega_rad_s);
        out.drive_action = DRIVE_ACTION_VELOCITY;
        out.linear_mps = 0.0f;
        out.angular_rad_s = omega;
    }
    else
    {
        // 若刚刚追丢目标，优先朝目标最后消失的一侧转回寻找；
        // 若刚结束分离转向/脱困转向/左扫，延续同向旋转远离旧死角，避免被出发区默认方向原路拉回；
        // 否则按出发区几何朝场地中央一侧旋转（Z1/Z4 朝左 +ω，Z2/Z3 朝右 -ω），Z0 时退回队色默认方向。
        float search_omega = (Team == RESCUE_TEAM_BLUE) ? -Config.search_omega_rad_s : Config.search_omega_rad_s;
        if (Start_Zone == 1U || Start_Zone == 4U)
        {
            search_omega = Config.search_omega_rad_s;
        }
        else if (Start_Zone == 2U || Start_Zone == 3U)
        {
            search_omega = -Config.search_omega_rad_s;
        }
        if (Search_Scan_Dir != 0)
        {
            search_omega = (Search_Scan_Dir > 0) ? Config.search_omega_rad_s : -Config.search_omega_rad_s;
        }
        if (Has_Last_Target_Err && std::fabs(Last_Target_Err_Rad) > Config.align_deadband_rad)
        {
            search_omega = (Last_Target_Err_Rad >= 0.0f) ? Config.search_omega_rad_s : -Config.search_omega_rad_s;
        }
        out.drive_action = DRIVE_ACTION_VELOCITY;
        out.linear_mps = 0.0f;
        out.angular_rad_s = search_omega;
    }
}

void Class_Rescue_Mission::Step_Approach_Target(const Struct_Mission_Inputs &in, Struct_Mission_Output &out)
{
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    if (Drop_Recovery_Mode != DROP_RECOVERY_NONE &&
        (uint32_t)(in.now_ms - State_Enter_Ms) >= Config.drop_repush_approach_timeout_ms)
    {
        if (Drop_Recovery_Mode == DROP_RECOVERY_RELOCATE)
        {
            Clear_Cargo();
            Reset_Drop_Recovery();
            Enter_State(MISSION_DROP_BACKOUT_VERIFY, in.now_ms);
            Start_Drop_Turn_Away(in, out);
        }
        else
        {
            Reset_Drop_Recovery();
            Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
        return;
    }
    if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
    {
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
        return;
    }
    {
        const bool target_ok =
            ((Latest_Vision.flags & VIS_FLAG_TARGET_VALID) != 0U) &&
            Is_Target_Eligible(Latest_Vision.target_type);
        const float cand_err_rad = target_ok ? Bearing_Err_To_Rad(Latest_Vision.target_err_x_mrad) : 0.0f;
        const bool relocate_target_mismatch =
            (Drop_Recovery_Mode == DROP_RECOVERY_RELOCATE) && target_ok &&
            ((Drop_Recovery_Target_Type != TARGET_NONE && Latest_Vision.target_type != Drop_Recovery_Target_Type) ||
             std::fabs(cand_err_rad) > 0.55f);
        if (!target_ok || relocate_target_mismatch)
        {
            // 允许短暂丢帧保持锁定（target_lost_hold_ms 内先稳停等待下一帧，不盲转超调）。
            if (Has_Last_Target_Err && (uint32_t)(in.now_ms - Last_Target_Seen_Ms) < Config.target_lost_hold_ms)
            {
                out.drive_action = DRIVE_ACTION_VELOCITY;
                out.linear_mps = 0.0f;
                out.angular_rad_s = 0.0f;
            }
            else if (Drop_Recovery_Mode == DROP_RECOVERY_RELOCATE)
            {
                Clear_Cargo();
                Reset_Drop_Recovery();
                Enter_State(MISSION_DROP_BACKOUT_VERIFY, in.now_ms);
                Start_Drop_Turn_Away(in, out);
            }
            else
            {
                Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            return;
        }
    }
    {
        const float err_rad = Bearing_Err_To_Rad(Latest_Vision.target_err_x_mrad);
        const float abs_err = std::fabs(err_rad);
        Last_Target_Seen_Ms = in.now_ms;
        Last_Target_Err_Rad = err_rad;
        Has_Last_Target_Err = true;
        if (Drop_Recovery_Mode == DROP_RECOVERY_NONE)
        {
            const bool vis_hook = ((Latest_Vision.flags & VIS_FLAG_TARGET_HOOK_NEEDED) != 0U);
            if (vis_hook)
            {
                Approach_Hook_Latched = true;
            }
            else if (!Pitch_Track_Low_Zone)
            {
                Approach_Hook_Latched = false;
            }
        }
        else
        {
            Approach_Hook_Latched = false;
        }

        // 每收到新的一帧视觉数据，直接按物块底边像素 target_bottom_y 与真实帧间隔 dt，
        // 平滑调节俯仰舵机在 [pitch_track_min_us, pitch_track_max_us] (1000..1310 us) 内追踪（不高于平视基准）。
        // 低于 1150 us 时由任务层防撞联锁自动先将开杆从 2100 us 降至 1928 us，再继续压低至 1000 us 看清整个围框。
        bool swallowed_jump_to_far = false;
        if (Latest_Vision.target_bottom_y > 0U && Vision_Accept_Counter != Last_Pitch_Track_Accept_Id)
        {
            const uint32_t dt_ms =
                (Last_Pitch_Track_Accept_Id != 0U) ? static_cast<uint32_t>(in.now_ms - Last_Pitch_Track_Ms) : 50U;
            const float dt_s = std::clamp(static_cast<float>(dt_ms) * 0.001f, 0.02f, 0.25f);
            Last_Pitch_Track_Accept_Id = Vision_Accept_Counter;
            Last_Pitch_Track_Ms = in.now_ms;

            const float bottom_y = static_cast<float>(Latest_Vision.target_bottom_y);
            const float err_y = Config.pitch_track_sign * (Config.pitch_target_bottom_y - bottom_y);
            const float abs_err_y = std::fabs(err_y);
            if (abs_err_y > Config.pitch_deadband_px)
            {
                const float max_step =
                    std::max(Config.pitch_max_step_us, Config.pitch_max_rate_us_per_s * dt_s);
                const float step_us = std::clamp(
                    Config.pitch_kp_us_per_px * (abs_err_y - Config.pitch_deadband_px),
                    1.0f, max_step);
                Pitch_Track_Us += (err_y >= 0.0f) ? step_us : -step_us;
                Pitch_Track_Us = std::clamp(
                    Pitch_Track_Us,
                    static_cast<float>(Config.pitch_track_min_us),
                    static_cast<float>(Config.pitch_track_max_us));
                if (Pitch_Track_Us < Pitch_Track_Gate_Drop_Us)
                {
                    Pitch_Track_Low_Zone = true;
                }
                if (Pitch_Track_Low_Zone &&
                    Config.pitch_track_min_us < static_cast<uint16_t>(Pitch_Track_Low_Zone_Max_Us))
                {
                    Pitch_Track_Us = std::min(Pitch_Track_Us, Pitch_Track_Low_Zone_Max_Us);
                    // Wait for the open gate to finish lowering from 2100 -> 1928 us before advancing
                    // virtual pitch tracking below 1145 us, keeping virtual target synced with real Pitch_Servo.
                    if (!in.gate_settled)
                    {
                        Pitch_Track_Us = Pitch_Track_Low_Zone_Max_Us;
                    }
                }
                Pitch_Track_Target_Us = static_cast<uint16_t>(std::lround(Pitch_Track_Us));
            }

            // 若低头联锁已触发且物块已居中贴近底边后，连续多帧突然跳成远处物块（y2 < 120），
            // 说明原物块大概率已滑进车头下方围框，立即停稳闭杆验框，避免顶着第 1 块直奔第 2 块。
            if (Pitch_Track_Low_Zone)
            {
                if (Latest_Vision.target_bottom_y >= 195U && abs_err <= Config.approach_forward_err_rad)
                {
                    Approach_Saw_Low_Close_Target = true;
                    Approach_Low_Far_Jump_Frames = 0U;
                }
                else if (Approach_Saw_Low_Close_Target && Latest_Vision.target_bottom_y < 120U)
                {
                    if (Approach_Low_Far_Jump_Frames < 255U)
                    {
                        ++Approach_Low_Far_Jump_Frames;
                    }
                    if (Approach_Low_Far_Jump_Frames >= 6U)
                    {
                        swallowed_jump_to_far = true;
                    }
                }
                else
                {
                    Approach_Low_Far_Jump_Frames = 0U;
                }
            }
        }

        if (swallowed_jump_to_far)
        {
            const bool hook_mode = Approach_Hook_Latched;
            Has_Last_Target_Err = false;
            Enter_State(MISSION_INSPECT_CORRAL, in.now_ms);
            Inspect_Hook_Active = hook_mode;
            if (Inspect_Hook_Active)
            {
                // 左钩模式下目标已滑入左钩口导致视线跳远：禁止直接闭框（Sub 1）盲夹整堆，
                // 保持开杆低头直接进 D_HOOK Sub 2 压实拉离（Sub 2 同步执行浅蓝单帧零容忍）。
                Sub_Phase = 2U;
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = true;
                Command_Turn_Move(Config.hook_seat_turn_rad, 1500U, out);
            }
            else
            {
                Sub_Phase = 1U;
                Gate_Closed_Cmd = true;
                Camera_Near_Cmd = true;
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            return;
        }

        // 只有俯仰已经追低到下限附近（<= 1015 us）且物块到达触发线并水平居中，才进入吞块/左钩提取：
        // - 普通孤立块（中心瞄准）：y2 >= 211 px 后补走 8 cm 直接落杆确认；
        // - 左钩模式（首单或密集/临青堆，MaixCAM 瞄准左钩口 cx=83 px）：y2 >= 125 px（图 2 进钩口位置）即进 D_HOOK。
        const bool pitch_at_low_limit =
            in.gate_settled &&
            Pitch_Track_Target_Us <= static_cast<uint16_t>(Config.pitch_track_min_us + 15U);
        const uint16_t capture_y =
            Approach_Hook_Latched ? Config.hook_capture_bottom_y : Config.target_capture_bottom_y;
        const float creep_m =
            Approach_Hook_Latched ? Config.hook_creep_distance_m : Config.capture_creep_distance_m;
        if (pitch_at_low_limit &&
            Latest_Vision.target_bottom_y > 0U && Latest_Vision.target_bottom_y >= capture_y &&
            abs_err <= Config.approach_forward_err_rad)
        {
            const bool hook_mode = Approach_Hook_Latched;
            Has_Last_Target_Err = false;
            Enter_State(MISSION_INSPECT_CORRAL, in.now_ms);
            Inspect_Hook_Active = hook_mode;
            if (creep_m > 0.01f)
            {
                Sub_Phase = 0U;
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = true;
                Command_Distance_Move(creep_m, Config.capture_creep_speed_mps, 2500U, out);
            }
            else if (Inspect_Hook_Active)
            {
                Sub_Phase = 2U;
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = true;
                Command_Turn_Move(Config.hook_seat_turn_rad, 1500U, out);
            }
            else
            {
                Sub_Phase = 1U;
                Gate_Closed_Cmd = true;
                Camera_Near_Cmd = true;
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            return;
        }

        // 动态居中视觉伺服（平滑连续增益，消除死区边界阶跃过冲）：
        // 1. ±4° 死区内不转向；超出死区后角速度从 align_min_omega_rad_s（当前 0.20 rad/s）平滑线性增大，靠近中心自动减速停稳；
        // 2. 进入中央 ±10° 后边平稳微调边前进。
        const float omega = Compute_Align_Omega(err_rad, Config.align_min_omega_rad_s);
        const float linear =
            (abs_err <= Config.approach_forward_err_rad) ? Compute_Approach_Linear_Mps(abs_err) : 0.0f;
        out.drive_action = DRIVE_ACTION_VELOCITY;
        out.linear_mps = linear;
        out.angular_rad_s = omega;
    }
}

void Class_Rescue_Mission::Step_Inspect_Corral(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                               Struct_Mission_Output &out)
{
    if (Sub_Phase == 0U)
    {
        // 保持低头近视（1000 us）与低头开杆位（1928 us）补走一小段进框/进左钩槽，避免舵机反复抬头。
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = true;
        if (in.chassis_motion_done || in.chassis_motion_aborted ||
            (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U) ||
            (uint32_t)(in.now_ms - State_Enter_Ms) >= 2500U)
        {
            if (Inspect_Hook_Active)
            {
                // D_HOOK Sub 2：保持开杆低头，顺时针轻偏 ~12° 将目标压实到左侧固定壁与 20 mm 内钩后方。
                Sub_Phase = 2U;
                State_Enter_Ms = in.now_ms;
                Reset_Confirm_Streak();
                Command_Turn_Move(Config.hook_seat_turn_rad, 1500U, out);
            }
            else
            {
                Sub_Phase = 1U;
                State_Enter_Ms = in.now_ms;
                Reset_Confirm_Streak();
                Gate_Closed_Cmd = true;
                Camera_Near_Cmd = true;
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
        }
        else
        {
            out.drive_action = DRIVE_ACTION_KEEP;
        }
        return;
    }
    if (Sub_Phase == 2U)
    {
        // D_HOOK Sub 2（左钩压紧）：完成顺时针轻偏压实后立即进入 Sub 3 带钩后退右转拉离。
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = true;
        if (ctx.near_cyan_event ||
            (Latest_Vision.camera_view == CAMERA_VIEW_NEAR && Latest_Vision.corral_cyan_cnt > 0U))
        {
            Handle_Inspect_Reject(in, true, out);
            return;
        }
        if (in.chassis_motion_done || in.chassis_motion_aborted || in.chassis_stalled ||
            (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U) ||
            (uint32_t)(in.now_ms - State_Enter_Ms) >= 1500U)
        {
            Sub_Phase = 3U;
            State_Enter_Ms = in.now_ms;
            Hook_Clear_Streak = 0U;
            Hook_Pull_Travelled_M = 0.0f;
            Confirm_Boundary_Accept_Id = Vision_Accept_Counter;
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = Config.hook_pull_speed_mps;
            out.angular_rad_s = Config.hook_pull_omega_rad_s;
        }
        else
        {
            out.drive_action = DRIVE_ACTION_KEEP;
        }
        return;
    }
    if (Sub_Phase == 3U)
    {
        // D_HOOK Sub 3（带钩拖离）：开杆（1928 us）+ 低头近视（1000 us）慢速后退右转，把目标拖离密集堆；
        // 实时监测近视围框合法且右杆扫区净空（VIS_FLAG_SWEEP_CLEAR）连续 2 帧后停稳转入 Sub 1 闭杆复核。
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = true;
        if (ctx.fwd_d < 0.0f)
        {
            Hook_Pull_Travelled_M += -ctx.fwd_d;
        }
        const uint32_t elapsed_ms = static_cast<uint32_t>(in.now_ms - State_Enter_Ms);
        if (ctx.near_cyan_event ||
            (Latest_Vision.camera_view == CAMERA_VIEW_NEAR && Latest_Vision.corral_cyan_cnt > 0U))
        {
            Handle_Inspect_Reject(in, true, out);
            return;
        }
        if (in.chassis_stalled || in.chassis_motion_aborted || elapsed_ms >= Config.hook_pull_max_ms)
        {
            Handle_Inspect_Reject(in, false, out);
            return;
        }
        if (in.camera_settled && Latest_Vision.camera_view == CAMERA_VIEW_NEAR &&
            Vision_Accept_Counter != Confirm_Boundary_Accept_Id)
        {
            Confirm_Boundary_Accept_Id = Vision_Accept_Counter;
            const Enum_Corral_Verdict verdict = Validate_Corral(Latest_Vision);
            const bool cargo_valid = (verdict == CORRAL_VALID_MATERIALS || verdict == CORRAL_VALID_CASUALTY);
            const bool sweep_clear = ((Latest_Vision.flags & VIS_FLAG_SWEEP_CLEAR) != 0U);
            if (elapsed_ms >= Config.hook_pull_min_ms && cargo_valid && sweep_clear &&
                !ctx.near_hazard_event && !ctx.near_non_valid_corral_event)
            {
                if (++Hook_Clear_Streak >= Config.hook_clear_frames_required)
                {
                    // 拉离成功：先经 Sub 4 刹稳停轮（通过倒车停稳联锁），再在 Sub 1 放平前杆复核。
                    Enter_Reverse_Standstill(4U, false, in, out);
                    return;
                }
            }
            else
            {
                Hook_Clear_Streak = 0U;
            }
        }
        out.drive_action = DRIVE_ACTION_VELOCITY;
        out.linear_mps = Config.hook_pull_speed_mps;
        out.angular_rad_s = Config.hook_pull_omega_rad_s;
        return;
    }
    if (Sub_Phase == 4U)
    {
        // D_HOOK Sub 4：等待拖离倒车彻底停稳，再进入 Sub 1 闭杆（1513 us）3 帧复核。
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = true;
        if (ctx.near_cyan_event ||
            (Latest_Vision.camera_view == CAMERA_VIEW_NEAR && Latest_Vision.corral_cyan_cnt > 0U))
        {
            Handle_Inspect_Reject(in, true, out);
            return;
        }
        if (Wait_Chassis_Still_Or_Fault(in, Standstill_Abrupt_Stop || in.chassis_stalled, out))
        {
            return;
        }
        Sub_Phase = 1U;
        State_Enter_Ms = in.now_ms;
        Reset_Confirm_Streak();
        Gate_Closed_Cmd = true;
        Camera_Near_Cmd = true;
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
        return;
    }
    Gate_Closed_Cmd = true;
    Camera_Near_Cmd = true;
    out.drive_action = DRIVE_ACTION_SOFT_STOP;
    if (in.chassis_active || !in.wheels_still || !in.gate_settled || !in.camera_settled)
    {
        Reset_Confirm_Streak();
        return;
    }
    if ((uint32_t)(in.now_ms - State_Enter_Ms) >= Config.inspect_timeout_ms)
    {
        Handle_Inspect_Reject(in, false, out);
        return;
    }
    if (ctx.near_cyan_event || Latest_Vision.corral_cyan_cnt > 0U)
    {
        // 围框内发现浅蓝危险块：单帧即刻开杆分离，零容忍（绝不闭框扫堆）。
        Handle_Inspect_Reject(in, true, out);
        return;
    }
    if (ctx.non_near_view_event || Latest_Vision.camera_view != CAMERA_VIEW_NEAR)
    {
        Reset_Confirm_Streak();
        return;
    }
    if (Vision_Accept_Counter == Confirm_Boundary_Accept_Id)
    {
        return;
    }
    Confirm_Boundary_Accept_Id = Vision_Accept_Counter;
    {
        const Enum_Corral_Verdict verdict = Validate_Corral(Latest_Vision);
        if (verdict == CORRAL_VALID_MATERIALS || verdict == CORRAL_VALID_CASUALTY)
        {
            Inspect_Excess_Count = 0U;
            if (ctx.near_non_valid_corral_event || ctx.near_hazard_event)
            {
                Confirm_Count = 0U;
            }
            if (++Confirm_Count >= Config.confirm_frames_required)
            {
                Cluster_Reject_Count = 0U;
                Cargo_Is_Casualty = (verdict == CORRAL_VALID_CASUALTY);
                Cargo_Green = Latest_Vision.corral_green_cnt;
                Cargo_Black = Latest_Vision.corral_black_cnt;
                Cargo_Orange = Latest_Vision.corral_orange_cnt;
                if (!Cargo_Already_Confirmed)
                {
                    Cargo_Already_Confirmed = true;
                    Record_Progress(in.now_ms, true);
                }
                if (Drop_Recovery_Mode == DROP_RECOVERY_REPOSITION)
                {
                    Start_Drop_Reposition(in, out);
                }
                else if (Drop_Recovery_Mode == DROP_RECOVERY_RELOCATE)
                {
                    Start_Drop_Relocate(in, out);
                }
                else
                {
                    if (Drop_Recovery_Mode == DROP_RECOVERY_REPUSH)
                    {
                        Drop_Recovery_Mode = DROP_RECOVERY_NONE;
                    }
                    // 前杆已放平锁货，直接抬头平视进入寻找安全区。
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_FIND_HOME, in.now_ms);
                }
            }
        }
        else if (verdict == CORRAL_ILLEGAL_HAZARD_OR_EXCESS)
        {
            // 非浅蓝超量/混装（如对手铲叉或遮挡造成单帧裂框）：立即清零 Confirm_Count 禁止误锁货，
            // 连续 3 帧确认仍超量再开杆分离，与 DROP_OPEN_AND_PUSH Sub 0 保持一致。
            Confirm_Count = 0U;
            if (++Inspect_Excess_Count >= Config.confirm_frames_required)
            {
                Handle_Inspect_Reject(in, false, out);
            }
        }
        else
        {
            Confirm_Count = 0U;
            Inspect_Excess_Count = 0U;
        }
    }
}

void Class_Rescue_Mission::Step_Back_Out_Separate(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                                  Struct_Mission_Output &out)
{
    if (Sub_Phase == 4U)
    {
        // C_SWEEP Sub 4（开杆偏右就位）：全程保持开杆（2100 us）+ 平视（1310 us），
        // 先走到物块右侧使物块落到左侧固定杆的左外侧，再进入 Sub 5 左转扫堆：
        // Stage 0: 等停稳且开杆到位；Stage 1/2: 退 16 cm + 停稳；Stage 3: 右偏 -33°；Stage 4: 前进 18 cm 贴至物块右侧。
        // 若刚从 D_HOOK Sub 3 已拉退 >= 10 cm 且右偏，Stage 0 停稳后直接跳 Stage 4 前靠。
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        const uint32_t stage_elapsed_ms = static_cast<uint32_t>(in.now_ms - State_Enter_Ms);
        if (Separate_Sweep_Prep_Stage == 0U)
        {
            if (Wait_Chassis_Still_Or_Fault(in, true, out))
            {
                return;
            }
            if (!in.gate_settled && stage_elapsed_ms < 1500U)
            {
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
                return;
            }
            if (Separate_Sweep_Skip_Backout)
            {
                Separate_Sweep_Prep_Stage = 4U;
                State_Enter_Ms = in.now_ms;
                Command_Distance_Move(Config.sweep_prep_advance_m, Config.sweep_prep_speed_mps, 2500U, out);
                return;
            }
            const float rev_m = Available_Reverse_M(
                ctx.vision_fresh, ctx.rear_sensor_clear, ctx.opponent_alert, std::fabs(Config.sweep_prep_backout_m));
            if (rev_m >= Config.min_proven_reverse_m)
            {
                Separate_Sweep_Prep_Stage = 1U;
                State_Enter_Ms = in.now_ms;
                Command_Distance_Move(-rev_m, Config.drop_backout_speed_mps, 2500U, out);
            }
            else
            {
                Separate_Sweep_Prep_Stage = 3U;
                State_Enter_Ms = in.now_ms;
                Command_Turn_Move(Config.sweep_prep_turn_rad, 2000U, out);
            }
            return;
        }
        if (Separate_Sweep_Prep_Stage == 1U)
        {
            const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(ctx.rear_sensor_clear);
            if (in.chassis_stalled || in.chassis_motion_aborted || ctx.opponent_alert || reverse_clearance_lost)
            {
                Engage_Standstill_Gate(in.now_ms, in);
                Standstill_Abrupt_Stop = true;
                Separate_Sweep_Prep_Stage = 2U;
                State_Enter_Ms = in.now_ms;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
            }
            else if (in.chassis_motion_done || (!in.chassis_active && stage_elapsed_ms > 20U) ||
                     stage_elapsed_ms >= 2500U)
            {
                if (!in.use_motor_feedback_seq && !in.chassis_active && in.wheels_still)
                {
                    Reverse_Motion_In_Flight = false;
                    Separate_Sweep_Prep_Stage = 3U;
                    State_Enter_Ms = in.now_ms;
                    Command_Turn_Move(Config.sweep_prep_turn_rad, 2000U, out);
                }
                else
                {
                    Engage_Standstill_Gate(in.now_ms, in);
                    Standstill_Abrupt_Stop = false;
                    Separate_Sweep_Prep_Stage = 2U;
                    State_Enter_Ms = in.now_ms;
                    out.drive_action = DRIVE_ACTION_SOFT_STOP;
                }
            }
            else
            {
                out.drive_action = DRIVE_ACTION_KEEP;
            }
            return;
        }
        if (Separate_Sweep_Prep_Stage == 2U)
        {
            const bool hard_stop = Standstill_Abrupt_Stop || ctx.opponent_alert || in.chassis_stalled;
            if (!Wait_Chassis_Still_Or_Fault(in, hard_stop, out))
            {
                Separate_Sweep_Prep_Stage = 3U;
                State_Enter_Ms = in.now_ms;
                Command_Turn_Move(Config.sweep_prep_turn_rad, 2000U, out);
            }
            return;
        }
        if (Separate_Sweep_Prep_Stage == 3U)
        {
            if (in.chassis_motion_done || in.chassis_motion_aborted || in.chassis_stalled ||
                (!in.chassis_active && stage_elapsed_ms > 20U) || stage_elapsed_ms >= 2000U)
            {
                Separate_Sweep_Prep_Stage = 4U;
                State_Enter_Ms = in.now_ms;
                Command_Distance_Move(Config.sweep_prep_advance_m, Config.sweep_prep_speed_mps, 2500U, out);
            }
            else
            {
                out.drive_action = DRIVE_ACTION_KEEP;
            }
            return;
        }
        if (in.chassis_motion_done || in.chassis_motion_aborted || in.chassis_stalled ||
            (!in.chassis_active && stage_elapsed_ms > 20U) || stage_elapsed_ms >= 2500U)
        {
            Sub_Phase = 5U;
            State_Enter_Ms = in.now_ms;
            Separate_Sweep_Turned_Rad = 0.0f;
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = Config.sweep_linear_mps;
            out.angular_rad_s = std::fabs(Config.sweep_omega_rad_s);
        }
        else
        {
            out.drive_action = DRIVE_ACTION_KEEP;
        }
        return;
    }
    if (Sub_Phase == 5U)
    {
        // C_SWEEP Sub 5（开杆左扫）：保持开杆（2100 us，右活动杆高抬免碰撞），车头向左旋转（+omega CCW），
        // 用结实光滑的左侧固定杆外侧面将位于左外侧的外缘物块向左拨散。
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        Separate_Sweep_Turned_Rad += std::fabs(ctx.yaw_d);
        const uint32_t elapsed_ms = static_cast<uint32_t>(in.now_ms - State_Enter_Ms);
        if (Separate_Sweep_Turned_Rad >= Config.sweep_turn_rad ||
            elapsed_ms >= Config.sweep_turn_timeout_ms ||
            in.chassis_stalled || in.chassis_motion_aborted)
        {
            Gate_Closed_Cmd = false;
            Camera_Near_Cmd = false;
            Sub_Phase = 6U;
            State_Enter_Ms = in.now_ms;
            Separate_Sweep_Retreat_Started = false;
            Separate_Sweep_Retreat_M = 0.0f;
            out.drive_action = in.chassis_stalled ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
        }
        else
        {
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = Config.sweep_linear_mps;
            out.angular_rad_s = std::fabs(Config.sweep_omega_rad_s);
        }
        return;
    }
    if (Sub_Phase == 6U)
    {
        // C_SWEEP Sub 6：先停稳确认，再倒退微右转回看刚被左杆外侧拨散的物块。
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        if (!Separate_Sweep_Retreat_Started)
        {
            if (Wait_Chassis_Still_Or_Fault(in, in.chassis_stalled, out))
            {
                return;
            }
            if (!in.gate_settled && (uint32_t)(in.now_ms - State_Enter_Ms) < 1500U)
            {
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
                return;
            }
            Separate_Sweep_Retreat_Started = true;
            State_Enter_Ms = in.now_ms;
            Separate_Sweep_Retreat_M = 0.0f;
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = Config.sweep_retreat_speed_mps;
            out.angular_rad_s = Config.sweep_retreat_omega_rad_s;
            return;
        }
        if (ctx.fwd_d < 0.0f)
        {
            Separate_Sweep_Retreat_M += -ctx.fwd_d;
        }
        const uint32_t elapsed_ms = static_cast<uint32_t>(in.now_ms - State_Enter_Ms);
        if (in.chassis_stalled || in.chassis_motion_aborted || ctx.opponent_alert)
        {
            Enter_Reverse_Standstill(7U, true, in, out);
        }
        else if (Separate_Sweep_Retreat_M >= Config.sweep_retreat_distance_m ||
                 elapsed_ms >= Config.sweep_retreat_timeout_ms)
        {
            Enter_Reverse_Standstill(7U, false, in, out);
        }
        else
        {
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = Config.sweep_retreat_speed_mps;
            out.angular_rad_s = Config.sweep_retreat_omega_rad_s;
        }
        return;
    }
    if (Sub_Phase == 7U)
    {
        // C_SWEEP Sub 7：退位刹停确认后回到 SEARCH_TARGET，沿左扫方向（+1）优先锁定刚拨出的单块。
        Gate_Closed_Cmd = false;
        Camera_Near_Cmd = false;
        const bool hard_stop = Standstill_Abrupt_Stop || ctx.opponent_alert || in.chassis_stalled;
        if (!Wait_Chassis_Still_Or_Fault(in, hard_stop, out))
        {
            Has_Last_Target_Err = false;
            Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
            Search_Scan_Dir = 1;
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
        return;
    }

    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    if (Sub_Phase == 0U)
    {
        if (Wait_Chassis_Still_Or_Fault(in, true, out))
        {
            return;
        }
        // Wait for gate to finish opening before reversing so a closed gate does not drag a hazard back.
        if (!in.gate_settled && (uint32_t)(in.now_ms - State_Enter_Ms) < 1500U)
        {
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
            return;
        }
        const float rev_m = Available_Reverse_M(
            ctx.vision_fresh, ctx.rear_sensor_clear, ctx.opponent_alert, std::fabs(Config.separate_backout_m));
        if (rev_m >= Config.min_proven_reverse_m)
        {
            Sub_Phase = 1U;
            State_Enter_Ms = in.now_ms;
            Separate_Backout_Target_M = rev_m;
            Separate_Backout_Travelled_M = 0.0f;
            const float unhook_m = std::min(rev_m, std::max(0.0f, Config.separate_unhook_distance_m));
            if (unhook_m > 0.01f && std::fabs(Config.separate_unhook_omega_rad_s) > 1e-3f)
            {
                // LEFT_BACKOUT 前段右后弯退（v < 0, +omega CCW）：车头左摆 ~15°，将物块干净甩离左侧 20 mm 内钩。
                Separate_Backout_Straight_Started = false;
                out.drive_action = DRIVE_ACTION_VELOCITY;
                out.linear_mps = -std::fabs(Config.drop_backout_speed_mps);
                out.angular_rad_s = Config.separate_unhook_omega_rad_s;
            }
            else
            {
                Separate_Backout_Straight_Started = true;
                Command_Distance_Move(-rev_m, Config.drop_backout_speed_mps, 4000U, out);
            }
        }
        else
        {
            Start_Separate_Turn(in.now_ms, out);
        }
    }
    else if (Sub_Phase == 1U)
    {
        const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(ctx.rear_sensor_clear);
        if (in.chassis_stalled || in.chassis_motion_aborted || reverse_clearance_lost)
        {
            // Cancel reverse immediately (zero torque) and engage global standstill gate before turning.
            Enter_Reverse_Standstill(2U, true, in, out);
        }
        else if (!Separate_Backout_Straight_Started)
        {
            if (ctx.fwd_d < 0.0f)
            {
                Separate_Backout_Travelled_M += -ctx.fwd_d;
            }
            const float unhook_target_m = std::min(Separate_Backout_Target_M, Config.separate_unhook_distance_m);
            const uint32_t elapsed_ms = static_cast<uint32_t>(in.now_ms - State_Enter_Ms);
            if (elapsed_ms >= 3500U)
            {
                Enter_Reverse_Standstill(2U, false, in, out);
            }
            else if (Separate_Backout_Travelled_M >= unhook_target_m)
            {
                const float rem_m = Separate_Backout_Target_M - Separate_Backout_Travelled_M;
                if (rem_m >= Config.min_proven_reverse_m)
                {
                    Separate_Backout_Straight_Started = true;
                    State_Enter_Ms = in.now_ms;
                    Command_Distance_Move(-rem_m, Config.drop_backout_speed_mps, 4000U, out);
                }
                else
                {
                    Enter_Reverse_Standstill(2U, false, in, out);
                }
            }
            else
            {
                out.drive_action = DRIVE_ACTION_VELOCITY;
                out.linear_mps = -std::fabs(Config.drop_backout_speed_mps);
                out.angular_rad_s = Config.separate_unhook_omega_rad_s;
            }
        }
        else if (in.chassis_motion_done)
        {
            if (!in.use_motor_feedback_seq && !in.chassis_active && in.wheels_still)
            {
                Reverse_Motion_In_Flight = false;
                Start_Separate_Turn(in.now_ms, out);
            }
            else
            {
                Enter_Reverse_Standstill(2U, false, in, out);
            }
        }
        else if (!in.chassis_active)
        {
            Start_Escape(in, 0.0f, out);
        }
        else
        {
            out.drive_action = DRIVE_ACTION_KEEP;
        }
    }
    else if (Sub_Phase == 2U)
    {
        const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(ctx.rear_sensor_clear);
        const bool hard_stop =
            Standstill_Abrupt_Stop || reverse_clearance_lost || ctx.opponent_alert || in.chassis_stalled;
        if (!Wait_Chassis_Still_Or_Fault(in, hard_stop, out))
        {
            Start_Separate_Turn(in.now_ms, out);
        }
    }
    else
    {
        if (in.chassis_motion_done)
        {
            const int8_t scan_dir = (Active_Separate_Turn_Sign >= 0.0f) ? 1 : -1;
            Has_Last_Target_Err = false;
            Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
            Search_Scan_Dir = scan_dir;
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
        else if (in.chassis_stalled || in.chassis_motion_aborted || !in.chassis_active)
        {
            Start_Escape(in, 0.0f, out);
        }
        else
        {
            out.drive_action = DRIVE_ACTION_KEEP;
        }
    }
}
