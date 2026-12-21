#include "rescue_mission.h"

#include <algorithm>
#include <cmath>

static constexpr float Home_Align_Max_Alpha_Rad = 1.80f;    // ~103 deg trip threshold (guards against 180 deg flipped zone)
static constexpr float Home_Align_Resume_Alpha_Rad = 1.60f; // ~92 deg resume threshold (hysteresis against boundary chatter)
static constexpr float Home_Align_Alpha_Lpf = 0.20f;        // Per-vision-frame LPF gain (~0.20 s tau at 20 Hz)
static constexpr float Home_Align_Max_Vis_Err_Rad = 0.37f;  // ~21.2 deg max raw visual bearing inside real 57 deg (+/-28.5 deg) HFOV

void Class_Rescue_Mission::Abort_Drop_Precheck_To_Separate(uint32_t now_ms)
{
    Clear_Cargo();
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    Enter_State(MISSION_BACK_OUT_SEPARATE, now_ms);
}

void Class_Rescue_Mission::Start_Drop_Turn_Away(const Struct_Mission_Inputs &in, Struct_Mission_Output &out)
{
    Camera_Near_Cmd = false;
    if (Config.drop_turn_away_rad > 0.0f)
    {
        Sub_Phase = 3U;
        State_Enter_Ms = in.now_ms;
        Command_Turn_Move(Escape_Sign * Config.drop_turn_away_rad, 8000U, out);
        Escape_Sign = -Escape_Sign;
    }
    else
    {
        Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
    }
}

void Class_Rescue_Mission::Handle_Drop_Residual_Detected(const Struct_Mission_Inputs &in,
                                                         Struct_Mission_Output &out)
{
    // 退回后正前方坡脚外仍有本趟同色残留：严禁计入送达或解锁首单，不掉头，按分级复推/清门处理。
    uint8_t expected_type = TARGET_NONE;
    if (Cargo_Is_Casualty)
    {
        expected_type = TARGET_ORANGE_CASUALTY;
    }
    else if (Cargo_Green > 0U && Cargo_Black == 0U)
    {
        expected_type = TARGET_GREEN_MATERIAL;
    }
    else if (Cargo_Black > 0U && Cargo_Green == 0U)
    {
        expected_type = TARGET_BLACK_CORE;
    }
    Drop_Recovery_Target_Type = expected_type;
    Clear_Cargo();
    if (Drop_Repush_Count < 255U)
    {
        ++Drop_Repush_Count;
    }
    if (Drop_Repush_Count <= Config.drop_repush_max_straight)
    {
        Drop_Recovery_Mode = DROP_RECOVERY_REPUSH;
    }
    else if (Drop_Repush_Count == static_cast<uint8_t>(Config.drop_repush_max_straight + 1U))
    {
        Drop_Recovery_Mode = DROP_RECOVERY_REPOSITION;
    }
    else
    {
        Drop_Recovery_Mode = DROP_RECOVERY_RELOCATE;
    }

    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    Last_Target_Seen_Ms = in.now_ms;
    if ((Latest_Vision.flags & VIS_FLAG_TARGET_VALID) != 0U && Is_Target_Eligible(Latest_Vision.target_type))
    {
        Last_Target_Err_Rad = Bearing_Err_To_Rad(Latest_Vision.target_err_x_mrad);
    }
    else
    {
        Last_Target_Err_Rad = 0.0f;
    }
    Has_Last_Target_Err = true;
    Enter_State(MISSION_APPROACH_TARGET, in.now_ms);
    out.drive_action = DRIVE_ACTION_SOFT_STOP;
}

void Class_Rescue_Mission::Start_Drop_Reposition(const Struct_Mission_Inputs &in, Struct_Mission_Output &out)
{
    // 第 3 次复推（2 次方式 B 仍未进）：闭杆带货直线倒退 15 cm → 朝安全区中心侧偏转 55° → 前进 13 cm
    // （横向平移 >10 cm 且留足坡前转向余量）→ 回转对正安全区再推一次。
    const float turn_sign = (Drop_Reposition_Sign >= 0.0f) ? 1.0f : -1.0f;
    Drop_Recovery_Mode = DROP_RECOVERY_NONE;
    Camera_Near_Cmd = false;
    Start_Escape(in, std::fabs(Config.drop_reposition_backout_m), out, true, turn_sign,
                 Config.drop_reposition_turn_rad, 0.0f, 0.0f);
    Pending_Escape_Forward_M = Config.drop_reposition_forward_m;
}

void Class_Rescue_Mission::Start_Drop_Relocate(const Struct_Mission_Inputs &in, Struct_Mission_Output &out)
{
    // 第 3 次换角推完仍残留：闭杆直线倒退 30 cm 拉离紫坡 → 朝背离安全区一侧转 90° →
    // 转交 MISSION_BACK_OUT_SEPARATE 原地抬杆放下 + 退 18 cm + 再转 60° 面向场中放弃该块。
    const float away_sign = (Drop_Reposition_Sign >= 0.0f) ? -1.0f : 1.0f;
    Camera_Near_Cmd = false;
    Start_Escape(in, std::fabs(Config.drop_relocate_backout_m), out, true, away_sign,
                 Config.drop_relocate_turn_rad, 0.0f, 0.0f);
    Escape_Relocate_On_Done = true;
}

void Class_Rescue_Mission::Reset_Home_Align_Filter()
{
    Home_Align_Alpha_Valid = false;
    Home_Align_Gate_Blocked = false;
    Home_Align_Alpha_Rad = 0.0f;
    Last_Home_Align_Accept_Id = 0U;
}

float Class_Rescue_Mission::Update_Home_Align_Bias_Rad(const Struct_Mission_Inputs &in, float vis_err_rad)
{
    // MaixCAM 地面单应局部路径规划已直接输出含跑道切入与避障的期望转向角，不再叠加下位机旧版跑道偏置。
    if ((Latest_Vision.flags & VIS_FLAG_HOME_PLANNED) != 0U)
    {
        Reset_Home_Align_Filter();
        return 0.0f;
    }
    // 冲坡前绕角后当趟暂停跑道拉回中线偏置，避免刚沿弧线绕开门口障碍又被拉回障碍正后方。
    if (Drop_Detour_Attempts > 0U)
    {
        return 0.0f;
    }
    if (!Home_Heading_Valid || !in.heading_valid || !std::isfinite(in.heading_rad))
    {
        Reset_Home_Align_Filter();
        return 0.0f;
    }
    if (Config.home_align_gain <= 0.0f || Config.home_align_max_bias_rad <= 0.0f ||
        Latest_Vision.home_bottom_y == 0U ||
        Latest_Vision.home_bottom_y >= Config.home_align_near_bottom_y)
    {
        return 0.0f;
    }

    // 仅在新视觉帧到来时更新并低通滤波 alpha = wrap(heading + vis_err - Home_Entry_Heading_Rad)，
    // 避免 1 kHz 实时 IMU 航向与 20 Hz + dual_buff 滞后视觉角之间产生短时正反馈画龙。
    if (!Home_Align_Alpha_Valid || Vision_Accept_Counter != Last_Home_Align_Accept_Id)
    {
        const float raw_alpha = Wrap_Angle_Rad((in.heading_rad + vis_err_rad) - Home_Entry_Heading_Rad);
        if (!Home_Align_Alpha_Valid)
        {
            Home_Align_Alpha_Rad = raw_alpha;
            Home_Align_Alpha_Valid = true;
        }
        else
        {
            Home_Align_Alpha_Rad = Wrap_Angle_Rad(
                Home_Align_Alpha_Rad + Home_Align_Alpha_Lpf * Wrap_Angle_Rad(raw_alpha - Home_Align_Alpha_Rad));
        }
        Last_Home_Align_Accept_Id = Vision_Accept_Counter;
    }

    const float abs_alpha = std::fabs(Home_Align_Alpha_Rad);
    if (abs_alpha > Home_Align_Max_Alpha_Rad)
    {
        Home_Align_Gate_Blocked = true;
    }
    else if (Home_Align_Gate_Blocked && abs_alpha < Home_Align_Resume_Alpha_Rad)
    {
        Home_Align_Gate_Blocked = false;
    }
    if (Home_Align_Gate_Blocked)
    {
        return 0.0f;
    }

    const float span_px = static_cast<float>(
        (Config.home_align_near_bottom_y > Config.home_align_far_bottom_y)
            ? (Config.home_align_near_bottom_y - Config.home_align_far_bottom_y)
            : 1U);
    const float y_weight = std::clamp(
        static_cast<float>(Config.home_align_near_bottom_y - Latest_Vision.home_bottom_y) / span_px,
        0.0f, 1.0f);
    const float raw_bias = std::clamp(
        Config.home_align_gain * Home_Align_Alpha_Rad,
        -Config.home_align_max_bias_rad, Config.home_align_max_bias_rad);
    return y_weight * raw_bias;
}

void Class_Rescue_Mission::Step_Find_Home(const Struct_Mission_Inputs &in, Struct_Mission_Output &out)
{
    Gate_Closed_Cmd = true;
    Camera_Near_Cmd = false;
    if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
    {
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
        return;
    }
    if ((Latest_Vision.flags & VIS_FLAG_HOME_VALID) != 0U)
    {
        const float err_rad = Bearing_Err_To_Rad(Latest_Vision.home_err_x_mrad);
        const bool home_planned = ((Latest_Vision.flags & VIS_FLAG_HOME_PLANNED) != 0U);
        const float steer_err_rad = err_rad + Update_Home_Align_Bias_Rad(in, err_rad);
        Last_Target_Seen_Ms = in.now_ms;
        Last_Target_Err_Rad = err_rad;
        Has_Last_Target_Err = true;
        if (home_planned)
        {
            Last_Home_Raw_Dir = ((Latest_Vision.flags & VIS_FLAG_HOME_RAW_RIGHT) != 0U) ? -1 : 1;
        }
        else if (std::fabs(err_rad) > Config.align_deadband_rad)
        {
            Last_Home_Raw_Dir = (err_rad >= 0.0f) ? 1 : -1;
        }
        else
        {
            Last_Home_Raw_Dir = 0;
        }
        Enter_State(MISSION_APPROACH_HOME, in.now_ms);
        const float omega = Compute_Align_Omega(steer_err_rad, Config.align_min_omega_rad_s);
        out.drive_action = DRIVE_ACTION_VELOCITY;
        out.linear_mps = 0.0f;
        out.angular_rad_s = omega;
    }
    else
    {
        // 丢安全区后优先按原始安全区出画方位回扫（严禁被规划绕障角或死区误导反向满圈盲转）；
        // 新进入寻区且已锁存 Z1~Z4 航向时按 Home_Entry_Heading_Rad 最短角扫向安全区。
        float search_omega = Config.search_omega_rad_s;
        if (Last_Home_Raw_Dir != 0)
        {
            search_omega = (Last_Home_Raw_Dir > 0) ? Config.search_omega_rad_s : -Config.search_omega_rad_s;
        }
        else if (Home_Heading_Valid && in.heading_valid && std::isfinite(in.heading_rad))
        {
            const float delta = Wrap_Angle_Rad(Home_Entry_Heading_Rad - in.heading_rad);
            if (std::fabs(delta) > Config.align_deadband_rad)
            {
                search_omega = (delta >= 0.0f) ? Config.search_omega_rad_s : -Config.search_omega_rad_s;
            }
        }
        else if (Has_Last_Target_Err && std::fabs(Last_Target_Err_Rad) > Config.align_deadband_rad)
        {
            search_omega = (Last_Target_Err_Rad >= 0.0f) ? Config.search_omega_rad_s : -Config.search_omega_rad_s;
        }
        out.drive_action = DRIVE_ACTION_VELOCITY;
        out.linear_mps = 0.0f;
        out.angular_rad_s = search_omega;
    }
}

void Class_Rescue_Mission::Step_Approach_Home(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                              Struct_Mission_Output &out)
{
    Gate_Closed_Cmd = true;
    Camera_Near_Cmd = false;
    if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
    {
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
        return;
    }
    if ((Latest_Vision.flags & VIS_FLAG_HOME_VALID) == 0U)
    {
        if (Has_Last_Target_Err && (uint32_t)(in.now_ms - Last_Target_Seen_Ms) < Config.target_lost_hold_ms)
        {
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = 0.0f;
            out.angular_rad_s = 0.0f;
        }
        else
        {
            Enter_State(MISSION_FIND_HOME, in.now_ms);
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
        return;
    }
    {
        const float err_rad = Bearing_Err_To_Rad(Latest_Vision.home_err_x_mrad);
        const float abs_err = std::fabs(err_rad);
        const bool home_planned = ((Latest_Vision.flags & VIS_FLAG_HOME_PLANNED) != 0U);
        Last_Target_Seen_Ms = in.now_ms;
        Last_Target_Err_Rad = err_rad;
        Has_Last_Target_Err = true;
        if (home_planned)
        {
            Last_Home_Raw_Dir = ((Latest_Vision.flags & VIS_FLAG_HOME_RAW_RIGHT) != 0U) ? -1 : 1;
        }
        else if (abs_err > Config.align_deadband_rad)
        {
            Last_Home_Raw_Dir = (err_rad >= 0.0f) ? 1 : -1;
        }

        // 只要对准己方安全区目标半区中心（±10°）且底边像素到达坡前线（>= home_drop_bottom_y），
        // 确认未高速甩头后立即闭杆（1513 us）并低头（1000 us）推坡入区（默认跳过坡前低头复核与斜角倒退重进）。
        if (Latest_Vision.home_bottom_y > 0U && Latest_Vision.home_bottom_y >= Config.home_drop_bottom_y &&
            abs_err <= Config.approach_forward_err_rad)
        {
            // 1. 禁止高速自转扫过瞬间惯性切入冲坡，先刹稳角速度再判定是否真正对准。
            if (std::isfinite(in.yaw_rate_rad_s) &&
                std::fabs(in.yaw_rate_rad_s) > Config.home_drop_max_yaw_rate_rad_s)
            {
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
                return;
            }
            // 2. 可选斜角重进门限（默认 home_drop_max_realign_attempts = 0 禁用）。
            if (Drop_Detour_Attempts == 0U &&
                Home_Heading_Valid && in.heading_valid && std::isfinite(in.heading_rad) &&
                Drop_Oblique_Realign_Attempts < Config.home_drop_max_realign_attempts)
            {
                const float oblique_err = Wrap_Angle_Rad(in.heading_rad - Home_Entry_Heading_Rad);
                const float abs_oblique = std::fabs(oblique_err);
                if (abs_oblique > Config.home_drop_max_oblique_rad && abs_oblique <= Home_Align_Max_Alpha_Rad)
                {
                    const float rev_m = Available_Reverse_M(
                        ctx.vision_fresh, ctx.rear_sensor_clear, ctx.opponent_alert,
                        std::fabs(Config.home_drop_realign_backout_m));
                    if (rev_m >= Config.min_proven_reverse_m)
                    {
                        ++Drop_Oblique_Realign_Attempts;
                        const float turn_sign = (oblique_err < 0.0f) ? 1.0f : -1.0f;
                        const float turn_rad = std::clamp(0.65f * abs_oblique, 0.25f, 0.70f);
                        Has_Last_Target_Err = false;
                        Camera_Near_Cmd = false;
                        Start_Escape(in, rev_m, out, true, turn_sign, turn_rad);
                        return;
                    }
                }
            }
            Has_Last_Target_Err = false;
            Gate_Closed_Cmd = true;
            Camera_Near_Cmd = true;
            Enter_State(MISSION_DROP_OPEN_AND_PUSH, in.now_ms);
            if (Config.drop_precheck_enabled)
            {
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            else
            {
                // 默认直接闭杆推坡 0.40 m，同时云台低头（1000 us）持续观测围框与过坡过程。
                Sub_Phase = 2U;
                Command_Distance_Move(Config.drop_push_distance_m, Config.drop_push_speed_mps, 5000U, out);
            }
            return;
        }
        const float steer_err_rad = err_rad + Update_Home_Align_Bias_Rad(in, err_rad);
        const float abs_steer_err = std::fabs(steer_err_rad);
        float linear = 0.0f;
        if (home_planned)
        {
            // 地面单应局部路径规划已做视野与避障约束，允许在更宽锥角（默认 0.32 rad / 18.3°）内边走边绕，
            // 避免 10° 处刹停原地猛转将安全区甩出视野引发极限环抽搐。
            const float forward_cone =
                std::max(Config.approach_forward_err_rad, Config.planned_home_forward_err_rad);
            if (abs_steer_err <= forward_cone)
            {
                linear = Compute_Approach_Linear_Mps(abs_steer_err, forward_cone);
            }
        }
        else if (abs_steer_err <= Config.approach_forward_err_rad && abs_err <= Home_Align_Max_Vis_Err_Rad)
        {
            linear = Compute_Approach_Linear_Mps(abs_steer_err);
        }
        // 前进时履带已在滚动，使用更低的最小角速度下限抑制死区边界阶跃画龙；原地转向仍用 align_min_omega_rad_s。
        const float min_omega =
            (linear > 0.0f) ? Config.align_move_min_omega_rad_s : Config.align_min_omega_rad_s;
        const float omega = Compute_Align_Omega(steer_err_rad, min_omega);
        out.drive_action = DRIVE_ACTION_VELOCITY;
        out.linear_mps = linear;
        out.angular_rad_s = omega;
    }
}

void Class_Rescue_Mission::Step_Drop_Open_And_Push(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                                   Struct_Mission_Output &out)
{
    // Sub_Phase 0: 冲坡前保持闭杆（1513 us）停稳并低头近视（1000 us），
    //   复核整个围框内货型合法无浅蓝（near_corral_roi），且框前推入区无浅蓝危险物块（VIS_FLAG_DROP_PATH_CLEAR）；
    // Sub_Phase 2: 连续确认安全后保持闭杆冲坡推入 0.40 m（同时抬头回平视 1310 us），到位或顶停后再抬杆倒车。
    Gate_Closed_Cmd = true;
    if (Sub_Phase == 0U)
    {
        Camera_Near_Cmd = true;
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
        if (in.chassis_active || !in.wheels_still || !in.gate_settled || !in.camera_settled)
        {
            Reset_Confirm_Streak();
            return;
        }
        if ((uint32_t)(in.now_ms - State_Enter_Ms) >= Config.drop_verify_timeout_ms)
        {
            if (Drop_Precheck_Blocked_With_Valid_Cargo && !ctx.near_cyan_event && !ctx.near_non_valid_corral_event &&
                Latest_Vision.corral_cyan_cnt == 0U)
            {
                // 复核期间已确认框内货物合法且因框前冲突/危险块受阻（例如闪烁未凑满连续 3 帧），
                // 超时仍保持闭杆带货走平滑弧线绕角，避免抬杆把原物块丢掉。
                const float rev_m = Available_Reverse_M(
                    ctx.vision_fresh, ctx.rear_sensor_clear, ctx.opponent_alert, std::fabs(Config.drop_detour_backout_m));
                Start_Drop_Detour(in, rev_m, out);
            }
            else
            {
                Abort_Drop_Precheck_To_Separate(in.now_ms);
            }
            return;
        }
        if (ctx.near_cyan_event)
        {
            Abort_Drop_Precheck_To_Separate(in.now_ms);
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
            if (Latest_Vision.corral_cyan_cnt > 0U)
            {
                Abort_Drop_Precheck_To_Separate(in.now_ms);
                return;
            }
            if (verdict == CORRAL_ILLEGAL_HAZARD_OR_EXCESS)
            {
                // 闭杆冲坡前复核中（INSPECT_CORRAL 已锁货）：无浅蓝的非合法超量/混装需连续 3 帧确认，
                // 防止杆外冲突块单帧擦边误入 CORRAL 立刻抬杆丢货；同时立即清零 Confirm_Count 禁止冲坡。
                Confirm_Count = 0U;
                Drop_Blocked_Count = 0U;
                Drop_Empty_Count = 0U;
                Drop_Precheck_Blocked_With_Valid_Cargo = false;
                if (++Drop_Excess_Count >= Config.confirm_frames_required)
                {
                    Abort_Drop_Precheck_To_Separate(in.now_ms);
                }
                return;
            }
            Drop_Excess_Count = 0U;
            const bool cargo_ok = (Cargo_Is_Casualty && verdict == CORRAL_VALID_CASUALTY) ||
                                  (!Cargo_Is_Casualty && verdict == CORRAL_VALID_MATERIALS);
            const bool path_clear =
                !ctx.drop_path_blocked_event && ((Latest_Vision.flags & VIS_FLAG_DROP_PATH_CLEAR) != 0U);
            if (verdict == CORRAL_EMPTY)
            {
                Confirm_Count = 0U;
                Drop_Blocked_Count = 0U;
                Drop_Precheck_Blocked_With_Valid_Cargo = false;
                if (++Drop_Empty_Count >= Config.confirm_frames_required)
                {
                    Abort_Drop_Precheck_To_Separate(in.now_ms);
                }
                return;
            }
            Drop_Empty_Count = 0U;
            if (!path_clear)
            {
                // 框前存在浅蓝危险块或冲突色块：严禁冲坡！
                Confirm_Count = 0U;
                if (cargo_ok)
                {
                    Drop_Precheck_Blocked_With_Valid_Cargo = true;
                    if (Latest_Vision.target_err_x_mrad != 0)
                    {
                        Drop_Precheck_Blocker_Err_Rad = Bearing_Err_To_Rad(Latest_Vision.target_err_x_mrad);
                    }
                }
                if (++Drop_Blocked_Count >= Config.confirm_frames_required)
                {
                    if (cargo_ok)
                    {
                        // 框内货物本身合法：保持闭杆带货、抬头走平滑弧线绕角重寻安全区，不原地丢货。
                        const float rev_m = Available_Reverse_M(
                            ctx.vision_fresh, ctx.rear_sensor_clear, ctx.opponent_alert,
                            std::fabs(Config.drop_detour_backout_m));
                        Start_Drop_Detour(in, rev_m, out);
                    }
                    else
                    {
                        Abort_Drop_Precheck_To_Separate(in.now_ms);
                    }
                }
                return;
            }
            Drop_Blocked_Count = 0U;
            if (cargo_ok)
            {
                if (ctx.near_non_valid_corral_event || ctx.near_cargo_mismatch_event)
                {
                    Confirm_Count = 0U;
                }
                if (++Confirm_Count >= Config.confirm_frames_required)
                {
                    Cargo_Green = Latest_Vision.corral_green_cnt;
                    Cargo_Black = Latest_Vision.corral_black_cnt;
                    Cargo_Orange = Latest_Vision.corral_orange_cnt;
                    Sub_Phase = 2U;
                    State_Enter_Ms = in.now_ms;
                    Gate_Closed_Cmd = true;
                    Camera_Near_Cmd = true;
                    Command_Distance_Move(Config.drop_push_distance_m, Config.drop_push_speed_mps, 5000U, out);
                }
            }
            else
            {
                Confirm_Count = 0U;
            }
        }
    }
    else
    {
        // 闭杆冲坡阶段保持低头（1000 us）持续观测围框过坡，到位或顶停后再抬杆并抬头进入退回核验。
        Camera_Near_Cmd = true;
        if (in.chassis_motion_done || in.chassis_motion_aborted || in.chassis_stalled ||
            (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U))
        {
            Gate_Closed_Cmd = false;
            Camera_Near_Cmd = false;
            Enter_State(MISSION_DROP_BACKOUT_VERIFY, in.now_ms);
            Sub_Phase = 0U;
            out.drive_action = in.chassis_stalled ? DRIVE_ACTION_EMERGENCY_STOP : DRIVE_ACTION_SOFT_STOP;
        }
        else
        {
            out.drive_action = DRIVE_ACTION_KEEP;
        }
    }
}

void Class_Rescue_Mission::Step_Drop_Backout_Verify(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                                    Struct_Mission_Output &out)
{
    Gate_Closed_Cmd = false;
    Camera_Near_Cmd = false;
    if (Sub_Phase == 0U)
    {
        if (Wait_Chassis_Still_Or_Fault(in, ctx.opponent_alert || in.chassis_stalled, out))
        {
            return;
        }
        if (!in.gate_settled && (uint32_t)(in.now_ms - State_Enter_Ms) < 1500U)
        {
            // 闭杆冲坡停稳后先抬杆开框（2100 us）并等到位（硬件联锁自动同步抬头），再倒车脱离。
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
            return;
        }
        const float rev_m = Available_Reverse_M(
            ctx.vision_fresh, ctx.rear_sensor_clear, ctx.opponent_alert, std::fabs(Config.drop_backout_distance_m));
        if (rev_m >= Config.min_proven_reverse_m)
        {
            Sub_Phase = 1U;
            State_Enter_Ms = in.now_ms;
            Drop_Backout_Target_M = rev_m;
            Drop_Backout_Travelled_M = 0.0f;
            const float unhook_m = std::min(rev_m, std::max(0.0f, Config.drop_backout_unhook_distance_m));
            if (unhook_m > 0.01f && std::fabs(Config.drop_backout_unhook_omega_rad_s) > 1e-3f)
            {
                // 前段右后弯倒车（v < 0, +omega：车尾向右后退、车头左摆约 15°），把左侧固定杆双叉钩向左拔离物块。
                Drop_Backout_Straight_Started = false;
                out.drive_action = DRIVE_ACTION_VELOCITY;
                out.linear_mps = -std::fabs(Config.drop_backout_speed_mps);
                out.angular_rad_s = Config.drop_backout_unhook_omega_rad_s;
            }
            else
            {
                Drop_Backout_Straight_Started = true;
                Command_Distance_Move(-rev_m, Config.drop_backout_speed_mps, 5000U, out);
            }
        }
        else
        {
            Sub_Phase = 2U;
            State_Enter_Ms = in.now_ms;
            Reset_Confirm_Streak();
            Drop_Verify_Saw_Residual = false;
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
    }
    else if (Sub_Phase == 1U)
    {
        const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(ctx.rear_sensor_clear);
        if (in.chassis_stalled || in.chassis_motion_aborted || reverse_clearance_lost)
        {
            // Immediate zero-torque stop on abrupt clearance loss + global standstill gate.
            Enter_Reverse_Standstill(2U, true, in, out);
            Reset_Confirm_Streak();
            Drop_Verify_Saw_Residual = false;
        }
        else if (!Drop_Backout_Straight_Started)
        {
            if (ctx.fwd_d < 0.0f)
            {
                Drop_Backout_Travelled_M += -ctx.fwd_d;
            }
            const float unhook_target_m = std::min(Drop_Backout_Target_M, Config.drop_backout_unhook_distance_m);
            const uint32_t elapsed_ms = static_cast<uint32_t>(in.now_ms - State_Enter_Ms);
            if (elapsed_ms >= 5000U)
            {
                Enter_Reverse_Standstill(2U, false, in, out);
                Reset_Confirm_Streak();
                Drop_Verify_Saw_Residual = false;
            }
            else if (Drop_Backout_Travelled_M >= unhook_target_m)
            {
                const float rem_m = Drop_Backout_Target_M - Drop_Backout_Travelled_M;
                if (rem_m >= Config.min_proven_reverse_m)
                {
                    Drop_Backout_Straight_Started = true;
                    State_Enter_Ms = in.now_ms;
                    Command_Distance_Move(-rem_m, Config.drop_backout_speed_mps, 5000U, out);
                }
                else
                {
                    Enter_Reverse_Standstill(2U, false, in, out);
                    Reset_Confirm_Streak();
                    Drop_Verify_Saw_Residual = false;
                }
            }
            else
            {
                out.drive_action = DRIVE_ACTION_VELOCITY;
                out.linear_mps = -std::fabs(Config.drop_backout_speed_mps);
                out.angular_rad_s = Config.drop_backout_unhook_omega_rad_s;
            }
        }
        else if (in.chassis_motion_done || (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U))
        {
            Enter_Reverse_Standstill(2U, false, in, out);
            Reset_Confirm_Streak();
            Drop_Verify_Saw_Residual = false;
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
        if (Wait_Chassis_Still_Or_Fault(in, hard_stop, out))
        {
            Reset_Confirm_Streak();
            return;
        }
        if (!in.gate_settled && (uint32_t)(in.now_ms - State_Enter_Ms) < 1500U)
        {
            Reset_Confirm_Streak();
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
            return;
        }

        // 退回停稳后在平视 FAR 视角连续 3 帧做正前方坡脚残留检测：
        // 仅当 VIS_FLAG_DROP_CONFIRMED 连续确认无残留时才计入送达并解锁首单；
        // 若坡脚外仍有本趟同色残留块，则严禁计分/解锁，直接进入分级复推或清门放弃。
        out.drive_action = DRIVE_ACTION_SOFT_STOP;
        if (!in.camera_settled || Latest_Vision.camera_view != CAMERA_VIEW_FAR)
        {
            Reset_Confirm_Streak();
            if ((uint32_t)(in.now_ms - State_Enter_Ms) >= Config.drop_verify_timeout_ms)
            {
                if (Drop_Verify_Saw_Residual)
                {
                    Handle_Drop_Residual_Detected(in, out);
                }
                else
                {
                    Clear_Cargo();
                    Reset_Drop_Recovery();
                    Has_Last_Target_Err = false;
                    Start_Drop_Turn_Away(in, out);
                }
            }
            return;
        }

        if (Vision_Accept_Counter != Confirm_Boundary_Accept_Id)
        {
            Confirm_Boundary_Accept_Id = Vision_Accept_Counter;
            const bool drop_confirmed =
                !ctx.drop_unconfirmed_event && ((Latest_Vision.flags & VIS_FLAG_DROP_CONFIRMED) != 0U);
            if (drop_confirmed)
            {
                Drop_Residual_Count = 0U;
                if (++Confirm_Count >= Config.confirm_frames_required)
                {
                    if (!First_Green_Unlocked && !Cargo_Is_Casualty &&
                        Cargo_Green == 1U && Cargo_Black == 0U && Cargo_Orange == 0U)
                    {
                        First_Green_Unlocked = true;
                    }
                    Delivered_Green = static_cast<uint8_t>(Delivered_Green + Cargo_Green);
                    Delivered_Black = static_cast<uint8_t>(Delivered_Black + Cargo_Black);
                    Delivered_Orange = static_cast<uint8_t>(Delivered_Orange + Cargo_Orange);
                    Clear_Cargo();
                    Reset_Drop_Recovery();
                    Drop_Oblique_Realign_Attempts = 0U;
                    Record_Progress(in.now_ms, true);
                    Has_Last_Target_Err = false;
                    Start_Drop_Turn_Away(in, out);
                    return;
                }
            }
            else
            {
                Confirm_Count = 0U;
                Drop_Verify_Saw_Residual = true;
                const bool home_valid = (Latest_Vision.flags & VIS_FLAG_HOME_VALID) != 0U;
                const bool target_valid = (Latest_Vision.flags & VIS_FLAG_TARGET_VALID) != 0U;
                if (home_valid && target_valid)
                {
                    const float home_err = Bearing_Err_To_Rad(Latest_Vision.home_err_x_mrad);
                    const float tgt_err = Bearing_Err_To_Rad(Latest_Vision.target_err_x_mrad);
                    const float delta = home_err - tgt_err;
                    if (std::fabs(delta) >= 0.03f)
                    {
                        Drop_Reposition_Sign = (delta >= 0.0f) ? 1.0f : -1.0f;
                    }
                    else if (std::fabs(home_err) >= 0.03f)
                    {
                        Drop_Reposition_Sign = (home_err >= 0.0f) ? 1.0f : -1.0f;
                    }
                }
                else if (home_valid)
                {
                    const float home_err = Bearing_Err_To_Rad(Latest_Vision.home_err_x_mrad);
                    if (std::fabs(home_err) >= 0.03f)
                    {
                        Drop_Reposition_Sign = (home_err >= 0.0f) ? 1.0f : -1.0f;
                    }
                }
                if (++Drop_Residual_Count >= Config.confirm_frames_required)
                {
                    Handle_Drop_Residual_Detected(in, out);
                    return;
                }
            }
        }

        if ((uint32_t)(in.now_ms - State_Enter_Ms) >= Config.drop_verify_timeout_ms)
        {
            if (Drop_Verify_Saw_Residual)
            {
                Handle_Drop_Residual_Detected(in, out);
            }
            else
            {
                Clear_Cargo();
                Reset_Drop_Recovery();
                Has_Last_Target_Err = false;
                Start_Drop_Turn_Away(in, out);
            }
        }
    }
    else
    {
        if (in.chassis_motion_done)
        {
            Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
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
