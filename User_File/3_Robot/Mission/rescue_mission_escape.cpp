#include "rescue_mission.h"

#include <algorithm>
#include <cmath>

void Class_Rescue_Mission::Output_Escape_Wiggle_Reverse(uint32_t elapsed_ms,
                                                        Struct_Mission_Output &out) const
{
    const uint32_t half_period = std::max<uint32_t>(100U, Config.escape_wiggle_half_period_ms);
    const bool flip = ((elapsed_ms / half_period) % 2U) != 0U;
    const float wiggle_sign = flip ? -Pending_Escape_Turn_Sign : Pending_Escape_Turn_Sign;
    out.drive_action = DRIVE_ACTION_VELOCITY;
    out.linear_mps = -std::fabs(Config.drop_backout_speed_mps);
    out.angular_rad_s = wiggle_sign * Config.escape_wiggle_omega_rad_s;
}

void Class_Rescue_Mission::Start_Escape(const Struct_Mission_Inputs &in, float reverse_abs_m,
                                        Struct_Mission_Output &out, bool straight_reverse, float turn_sign,
                                        float turn_rad, float arc_m, float arc_omega)
{
    if (Consecutive_Escapes < 255U)
    {
        ++Consecutive_Escapes;
    }

    const bool was_reversing = Is_Active_Reverse_State();
    Enter_State(MISSION_ESCAPE_RECOVERY, in.now_ms);
    Escape_Straight_Reverse = straight_reverse;
    if (turn_sign == 0.0f)
    {
        Pending_Escape_Turn_Sign = Escape_Sign;
        Escape_Sign = -Escape_Sign;
    }
    else
    {
        Pending_Escape_Turn_Sign = (turn_sign >= 0.0f) ? 1.0f : -1.0f;
    }
    Pending_Escape_Turn_Rad = (turn_rad > 0.0f) ? turn_rad : Config.escape_turn_rad;
    Pending_Escape_Arc_M = (arc_m > 0.01f) ? arc_m : 0.0f;
    Pending_Escape_Arc_Omega_Rad_S = (arc_omega > 0.0f) ? arc_omega : Config.drop_detour_arc_omega_rad_s;
    Pending_Escape_Reverse_M = (reverse_abs_m >= Config.min_proven_reverse_m) ? reverse_abs_m : 0.0f;
    if (was_reversing || in.chassis_active || !in.wheels_still ||
        (in.chassis_motion_aborted && in.use_motor_feedback_seq))
    {
        // Cancel active motion immediately and confirm fresh standstill before reversing or turning.
        if (was_reversing || in.use_motor_feedback_seq)
        {
            Engage_Standstill_Gate(in.now_ms, in);
        }
        Sub_Phase = (Pending_Escape_Reverse_M > 0.0f) ? 3U : 1U;
        Standstill_Abrupt_Stop = true;
        out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
        return;
    }
    if (Pending_Escape_Reverse_M >= Config.min_proven_reverse_m)
    {
        Sub_Phase = 0U;
        Escape_Reversed_M = 0.0f;
        if (Escape_Straight_Reverse)
        {
            Command_Distance_Move(-Pending_Escape_Reverse_M, Config.drop_backout_speed_mps, 4000U, out);
        }
        else
        {
            Output_Escape_Wiggle_Reverse(0U, out);
        }
    }
    else
    {
        Sub_Phase = 2U;
        Command_Turn_Move(Pending_Escape_Turn_Sign * Pending_Escape_Turn_Rad, 4000U, out);
    }
}

void Class_Rescue_Mission::Start_Drop_Detour(const Struct_Mission_Inputs &in, float reverse_abs_m,
                                             Struct_Mission_Output &out)
{
    // 冲坡前闭杆受阻绕角：首轮优先朝背离框前阻挡块的一侧画弧线绕开（障碍居正中则偏向目标半区外侧：
    // 物资往左 +1、伤员往右 -1）；若仍受阻，第 2 轮自动换向并加大弧线跨过原中线到另一侧。
    float detour_sign = 1.0f;
    float turn_rad = Config.drop_detour_turn_rad;
    float arc_m = Config.drop_detour_arc_distance_m;
    float arc_omega = Config.drop_detour_arc_omega_rad_s;
    if (Drop_Detour_Attempts == 0U)
    {
        if (std::fabs(Drop_Precheck_Blocker_Err_Rad) >= 0.05f)
        {
            // Blocker err < 0 means blocker on RIGHT -> detour LEFT (+1); err > 0 means blocker on LEFT -> RIGHT (-1).
            detour_sign = (Drop_Precheck_Blocker_Err_Rad < 0.0f) ? 1.0f : -1.0f;
        }
        else
        {
            detour_sign = Cargo_Is_Casualty ? -1.0f : 1.0f;
        }
    }
    else
    {
        detour_sign = -Last_Drop_Detour_Sign;
        if (Drop_Detour_Attempts == 1U)
        {
            turn_rad = std::min(1.30f, Config.drop_detour_turn_rad + 0.09f);
            arc_m = Config.drop_detour_arc_distance_m + 0.08f;
            arc_omega = std::max(0.35f, Config.drop_detour_arc_omega_rad_s - 0.06f);
        }
    }
    Last_Drop_Detour_Sign = detour_sign;
    if (Drop_Detour_Attempts < 255U)
    {
        ++Drop_Detour_Attempts;
    }
    Camera_Near_Cmd = false;
    Start_Escape(in, reverse_abs_m, out, true, detour_sign, turn_rad, arc_m, arc_omega);
}

void Class_Rescue_Mission::Step_Escape_Recovery(const Struct_Mission_Inputs &in, const Struct_Update_Context &ctx,
                                                Struct_Mission_Output &out)
{
    if (Sub_Phase == 3U)
    {
        if (Wait_Chassis_Still_Or_Fault(in, true, out))
        {
            return;
        }
        const float rev_m = Available_Reverse_M(
            ctx.vision_fresh, ctx.rear_sensor_clear, ctx.opponent_alert, Pending_Escape_Reverse_M);
        if (rev_m >= Config.min_proven_reverse_m)
        {
            Sub_Phase = 0U;
            State_Enter_Ms = in.now_ms;
            Escape_Reversed_M = 0.0f;
            if (Escape_Straight_Reverse)
            {
                Command_Distance_Move(-rev_m, Config.drop_backout_speed_mps, 4000U, out);
            }
            else
            {
                Output_Escape_Wiggle_Reverse(0U, out);
            }
        }
        else
        {
            Sub_Phase = 2U;
            State_Enter_Ms = in.now_ms;
            Command_Turn_Move(Pending_Escape_Turn_Sign * Pending_Escape_Turn_Rad, 4000U, out);
        }
    }
    else if (Sub_Phase == 0U)
    {
        const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(ctx.rear_sensor_clear);
        if (ctx.fwd_d < 0.0f)
        {
            Escape_Reversed_M += -ctx.fwd_d;
        }
        const uint32_t rev_elapsed_ms = static_cast<uint32_t>(in.now_ms - State_Enter_Ms);
        const bool reverse_done =
            Escape_Straight_Reverse
                ? (in.chassis_motion_done || (!in.chassis_active && rev_elapsed_ms > 20U))
                : ((Escape_Reversed_M >= Pending_Escape_Reverse_M) ||
                   (rev_elapsed_ms >= Config.escape_reverse_timeout_ms));
        if (ctx.opponent_alert || in.chassis_stalled || in.chassis_motion_aborted || reverse_clearance_lost)
        {
            // Cancel reverse immediately and engage global standstill gate before turning.
            Enter_Reverse_Standstill(1U, true, in, out);
        }
        else if (reverse_done)
        {
            if (!in.use_motor_feedback_seq && !in.chassis_active && in.wheels_still)
            {
                Reverse_Motion_In_Flight = false;
                Sub_Phase = 2U;
                State_Enter_Ms = in.now_ms;
                Command_Turn_Move(Pending_Escape_Turn_Sign * Pending_Escape_Turn_Rad, 4000U, out);
            }
            else
            {
                Enter_Reverse_Standstill(1U, false, in, out);
            }
        }
        else
        {
            if (Escape_Straight_Reverse)
            {
                out.drive_action = DRIVE_ACTION_KEEP;
            }
            else
            {
                Output_Escape_Wiggle_Reverse(rev_elapsed_ms, out);
            }
        }
    }
    else if (Sub_Phase == 1U)
    {
        const bool reverse_clearance_lost = Is_Reverse_Clearance_Lost(ctx.rear_sensor_clear);
        const bool hard_stop =
            Standstill_Abrupt_Stop || reverse_clearance_lost || ctx.opponent_alert || in.chassis_stalled;
        if (!Wait_Chassis_Still_Or_Fault(in, hard_stop, out))
        {
            Sub_Phase = 2U;
            State_Enter_Ms = in.now_ms;
            Command_Turn_Move(Pending_Escape_Turn_Sign * Pending_Escape_Turn_Rad, 4000U, out);
        }
    }
    else if (Sub_Phase == 2U)
    {
        if (in.chassis_motion_done)
        {
            if (Escape_Relocate_On_Done)
            {
                // 清门放弃：已拉离紫坡 30 cm 并背离转过 90°，交由 BACK_OUT_SEPARATE 抬杆放下 + 退 18 cm + 再转 60°。
                const float away_sign = Pending_Escape_Turn_Sign;
                Clear_Cargo();
                Reset_Drop_Recovery();
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
                Pending_Separate_Turn_Rad = Config.drop_relocate_leave_turn_rad;
                Pending_Separate_Turn_Sign = away_sign;
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            else if (Pending_Escape_Forward_M > 0.01f)
            {
                // 第 3 次换角复推：倒退 15 cm 并偏转 55° 后，闭杆直线前进 13 cm 移出死角，再回正寻区重推。
                Sub_Phase = 5U;
                State_Enter_Ms = in.now_ms;
                Command_Distance_Move(Pending_Escape_Forward_M, Config.drop_detour_arc_speed_mps, 3000U, out);
            }
            else if (Pending_Escape_Arc_M > 0.01f)
            {
                // 冲坡前绕角：转完切向初角后，立即以平滑圆弧向前外摆并向安全区侧回弯。
                Sub_Phase = 4U;
                State_Enter_Ms = in.now_ms;
                Escape_Arc_Travelled_M = 0.0f;
                Escape_Arc_Turned_Rad = 0.0f;
                out.drive_action = DRIVE_ACTION_VELOCITY;
                out.linear_mps = Config.drop_detour_arc_speed_mps;
                out.angular_rad_s = -Pending_Escape_Turn_Sign * Pending_Escape_Arc_Omega_Rad_S;
            }
            else
            {
                if (Gate_Closed_Cmd)
                {
                    // 前杆已闭框带货，脱困完成后直接保持平视回 FIND_HOME 继续搜区。
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_FIND_HOME, in.now_ms);
                }
                else
                {
                    const int8_t scan_dir = (Pending_Escape_Turn_Sign >= 0.0f) ? 1 : -1;
                    Has_Last_Target_Err = false;
                    Camera_Near_Cmd = false;
                    Enter_State(MISSION_SEARCH_TARGET, in.now_ms);
                    Search_Scan_Dir = scan_dir;
                }
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
        }
        else if (in.chassis_stalled || in.chassis_motion_aborted || !in.chassis_active)
        {
            if (Escape_Relocate_On_Done)
            {
                const float away_sign = Pending_Escape_Turn_Sign;
                Clear_Cargo();
                Reset_Drop_Recovery();
                Gate_Closed_Cmd = false;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_BACK_OUT_SEPARATE, in.now_ms);
                Pending_Separate_Turn_Rad = Config.drop_relocate_leave_turn_rad;
                Pending_Separate_Turn_Sign = away_sign;
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
            }
            else if (Pending_Escape_Forward_M > 0.01f)
            {
                Last_Target_Err_Rad = -Pending_Escape_Turn_Sign * 0.5f;
                Has_Last_Target_Err = true;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_FIND_HOME, in.now_ms);
                out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
            }
            else
            {
                // Turn failed/stalled/timed out: consume escape budget rather than treating as success.
                Start_Escape(in, 0.0f, out);
            }
        }
        else
        {
            out.drive_action = DRIVE_ACTION_KEEP;
        }
    }
    else if (Sub_Phase == 4U)
    {
        // Sub_Phase 4: 闭杆平滑圆弧绕近，后半段锁定安全区后无缝切入 MISSION_APPROACH_HOME。
        if (ctx.fwd_d > 0.0f)
        {
            Escape_Arc_Travelled_M += ctx.fwd_d;
        }
        Escape_Arc_Turned_Rad += std::fabs(ctx.yaw_d);
        const uint32_t arc_elapsed_ms = static_cast<uint32_t>(in.now_ms - State_Enter_Ms);
        const float max_arc_turn_rad = Pending_Escape_Turn_Rad + 0.35f;

        if (ctx.opponent_alert || in.chassis_stalled || in.chassis_motion_aborted)
        {
            Last_Target_Err_Rad = -Pending_Escape_Turn_Sign * 0.5f;
            Has_Last_Target_Err = true;
            Camera_Near_Cmd = false;
            Enter_State(Gate_Closed_Cmd ? MISSION_FIND_HOME : MISSION_SEARCH_TARGET, in.now_ms);
            out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
        }
        else if (Gate_Closed_Cmd &&
                 Escape_Arc_Travelled_M >= Config.drop_detour_arc_min_m &&
                 in.camera_settled && Latest_Vision.camera_view == CAMERA_VIEW_FAR &&
                 (Latest_Vision.flags & VIS_FLAG_HOME_VALID) != 0U)
        {
            const float err_rad = Bearing_Err_To_Rad(Latest_Vision.home_err_x_mrad);
            const float abs_err = std::fabs(err_rad);
            if (abs_err <= Config.drop_detour_arc_handoff_err_rad)
            {
                Last_Target_Seen_Ms = in.now_ms;
                Last_Target_Err_Rad = err_rad;
                Has_Last_Target_Err = true;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_APPROACH_HOME, in.now_ms);
                const float linear =
                    (abs_err <= Config.approach_forward_err_rad) ? Compute_Approach_Linear_Mps(abs_err) : 0.0f;
                const float min_omega =
                    (linear > 0.0f) ? Config.align_move_min_omega_rad_s : Config.align_min_omega_rad_s;
                const float omega = Compute_Align_Omega(err_rad, min_omega);
                out.drive_action = DRIVE_ACTION_VELOCITY;
                out.linear_mps = linear;
                out.angular_rad_s = omega;
            }
            else if (Escape_Arc_Travelled_M >= Pending_Escape_Arc_M ||
                     Escape_Arc_Turned_Rad >= max_arc_turn_rad ||
                     arc_elapsed_ms >= Config.drop_detour_arc_timeout_ms)
            {
                Last_Target_Err_Rad = err_rad;
                Has_Last_Target_Err = true;
                Camera_Near_Cmd = false;
                Enter_State(MISSION_FIND_HOME, in.now_ms);
                out.drive_action = DRIVE_ACTION_SOFT_STOP;
            }
            else
            {
                out.drive_action = DRIVE_ACTION_VELOCITY;
                out.linear_mps = Config.drop_detour_arc_speed_mps;
                out.angular_rad_s = -Pending_Escape_Turn_Sign * Pending_Escape_Arc_Omega_Rad_S;
            }
        }
        else if (Escape_Arc_Travelled_M >= Pending_Escape_Arc_M ||
                 Escape_Arc_Turned_Rad >= max_arc_turn_rad ||
                 arc_elapsed_ms >= Config.drop_detour_arc_timeout_ms)
        {
            Last_Target_Err_Rad = -Pending_Escape_Turn_Sign * 0.5f;
            Has_Last_Target_Err = true;
            Camera_Near_Cmd = false;
            Enter_State(Gate_Closed_Cmd ? MISSION_FIND_HOME : MISSION_SEARCH_TARGET, in.now_ms);
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
        else
        {
            out.drive_action = DRIVE_ACTION_VELOCITY;
            out.linear_mps = Config.drop_detour_arc_speed_mps;
            out.angular_rad_s = -Pending_Escape_Turn_Sign * Pending_Escape_Arc_Omega_Rad_S;
        }
    }
    else
    {
        // Sub_Phase 5: 第 3 次换角复推的偏角直行段，结束后向安全区方向回转对正并重推。
        if (ctx.opponent_alert || in.chassis_stalled || in.chassis_motion_aborted)
        {
            Last_Target_Err_Rad = -Pending_Escape_Turn_Sign * 0.5f;
            Has_Last_Target_Err = true;
            Camera_Near_Cmd = false;
            Enter_State(MISSION_FIND_HOME, in.now_ms);
            out.drive_action = DRIVE_ACTION_EMERGENCY_STOP;
        }
        else if (in.chassis_motion_done || (!in.chassis_active && (uint32_t)(in.now_ms - State_Enter_Ms) > 20U))
        {
            Last_Target_Err_Rad = -Pending_Escape_Turn_Sign * 0.5f;
            Has_Last_Target_Err = true;
            Camera_Near_Cmd = false;
            Enter_State(MISSION_FIND_HOME, in.now_ms);
            out.drive_action = DRIVE_ACTION_SOFT_STOP;
        }
        else
        {
            out.drive_action = DRIVE_ACTION_KEEP;
        }
    }
}
