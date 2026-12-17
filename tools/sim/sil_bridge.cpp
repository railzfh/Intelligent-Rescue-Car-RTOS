// Read-only Software-in-the-Loop (SIL) C ABI bridge for Intelligent Rescue Car.
// Compiles the unmodified firmware modules (Class_Rescue_Mission, Class_Chassis_Drive,
// Class_Wheel_LADRC, Class_Servo_Controller) and mirrors the 1 ms control loop wiring
// from User_File/4_Task/tsk_config_and_callback.cpp.

#include "1_Middleware/Protocol/rescue_protocol.h"
#include "2_Device/Servo/dvc_servo.h"
#include "3_Robot/Drive/chassis_drive.h"
#include "3_Robot/Drive/straight_drive.h"
#include "3_Robot/Mission/rescue_mission.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

#if defined(_WIN32)
#define SIL_EXPORT extern "C" __declspec(dllexport)
#else
#define SIL_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace {

// Exact calibrated constants mirrored from User_File/4_Task/tsk_config_and_callback.cpp.
static constexpr float kPi = 3.14159265358979323846f;
static constexpr float kRpmToRadps = kPi / 30.0f;

static constexpr float kWheelDiameterMm = 58.0f;
static constexpr float kOdometryScale = 0.90f;
static constexpr float kTrackWidthM = 0.22f;
static constexpr float kWheelRadiusM = kWheelDiameterMm * 0.0005f * kOdometryScale;
static constexpr float kMaxForwardRpm = 75.0f;
static constexpr float kTorqueLimitNm = 1.2f;
static constexpr float kLadrcB0 = 40.0f;

static constexpr uint16_t kServoMinUs = 900U;
static constexpr uint16_t kServoMaxUs = 2100U;
static constexpr uint16_t kGateOpenUs = 2100U;
static constexpr uint16_t kGateOpenNearUs = 1928U; // Near-view open-gate ceiling (clears lowered camera)
static constexpr uint16_t kGateClosedUs = 1513U;   // Remote_Knob_Pulse_Us(1017U)
static constexpr uint16_t kPitchFarUs = 1310U;
static constexpr uint16_t kPitchNearUs = 1000U;
static constexpr uint16_t kPitchOpenGateMinUs = 1150U;
static constexpr uint16_t kPitchOpenGateMaxUs = 1550U;

static constexpr uint16_t Desired_Gate_Pulse_Us(bool gate_closed, uint16_t pitch_us)
{
    if (gate_closed)
    {
        return kGateClosedUs;
    }
    return (pitch_us < kPitchOpenGateMinUs) ? kGateOpenNearUs : kGateOpenUs;
}

static constexpr float kDtS = 0.001f;
// Wheel plant matched to LADRC b0 = 40 (effective inertia J = 1 / 40 = 0.025 kg*m^2).
static constexpr float kWheelInertia = 0.025f;
static constexpr float kWheelViscous = 0.035f;
static constexpr float kWheelCoulomb = 0.045f;

static constexpr Struct_Chassis_Config Make_Chassis_Config()
{
    Struct_Chassis_Config cfg{};
    cfg.wheel_radius_m = kWheelRadiusM;
    cfg.track_width_m = kTrackWidthM;
    cfg.max_wheel_rad_s = kMaxForwardRpm * kRpmToRadps;
    cfg.wheel_ramp_rad_s2 = 150.0f * kRpmToRadps;
    cfg.torque_limit_nm = kTorqueLimitNm;
    cfg.stall_torque_ratio = 0.78f;
    cfg.stall_speed_rad_s = 0.35f;
    cfg.stall_duration_ms = 1200U;
    cfg.remote_wheel_ramp_rad_s2 = 120.0f * kRpmToRadps;
    return cfg;
}

static constexpr Struct_Servo_Config kGateServoConfig = {kServoMinUs, kServoMaxUs, kGateOpenUs, 2000.0f, 120U};
static constexpr Struct_Servo_Config kPitchServoConfig = {kServoMinUs, kServoMaxUs, kPitchFarUs, 1800.0f, 150U};

struct SilInstance
{
    Class_Rescue_Mission mission;
    Class_Chassis_Drive chassis;
    Class_Servo_Controller gate_servo;
    Class_Servo_Controller pitch_servo;

    uint32_t now_ms = 0U;
    std::array<float, 2> wheel_angle = {0.0f, 0.0f};
    std::array<float, 2> wheel_speed = {0.0f, 0.0f};
    std::array<float, 2> last_torque = {0.0f, 0.0f};
    std::array<float, 2> prev_odom_angle = {0.0f, 0.0f};
    float imu_heading_rad = 0.0f;
    float prev_odom_heading_rad = 0.0f;
    float imu_yaw_rate_rad_s = 0.0f;
    bool prev_odom_valid = false;

    uint32_t motor_fb_seq[2] = {1U, 1U};
    uint32_t motor_fb_ms[2] = {0U, 0U};
    bool zero_tx_pending = false;
    bool uart_rx_healthy = true;
    bool hardware_ready = true;
    bool gate_above_near_safe = true; // Tracks >1928 us high-gate zone (including unsettled descent)
    uint32_t pre_match_rx_fences = 0U;

    // Optional simulation-only tactical experiment override (inactive by default -> unmodified firmware).
    bool ovr_active = false;
    bool ovr_gate_closed = false;
    bool ovr_camera_near = false;
    uint16_t ovr_pitch_us = 0U; // 0 -> use ovr_camera_near ? kPitchNearUs : kPitchFarUs
    float ovr_vx_mps = 0.0f;
    float ovr_omega_rad_s = 0.0f;
    bool enable_turn_pi = false;
    bool turn_pi_active = false;
    bool turn_pi_done = false;
    bool turn_pi_aborted = false;
    float turn_pi_target_yaw = 0.0f;
    float turn_pi_max_omega = 0.95f;
    uint32_t turn_pi_deadline_ms = 0U;
    uint8_t fast_exit_mode = 0U; // 0=none, 1=finish INSPECT Sub0->Sub1, 2=finish BACK_OUT->SEARCH, 3=abort INSPECT->SEARCH, 4=finalize DROP->SEARCH
    float drop_push_min_m = 0.0f; // 0 -> unmodified mission push distance; >0 -> enforce minimum push distance in DROP_OPEN_AND_PUSH

    SilInstance()
        : mission(Struct_Mission_Config{}),
          chassis(Make_Chassis_Config(), kLadrcB0, kLadrcB0)
    {
        gate_servo.Init(kGateServoConfig);
        pitch_servo.Init(kPitchServoConfig);
    }

    uint8_t Compute_Active_Settle_Gen(uint16_t status_flags) const
    {
        if ((status_flags & TEL_FLAG_GATE_SETTLED) == 0U ||
            (status_flags & TEL_FLAG_CAMERA_SETTLED) == 0U)
        {
            return 0U;
        }
        const Enum_Mission_State st = mission.Get_State();
        if (st == MISSION_PRE_MATCH &&
            !mission.Is_Gate_Closed_Cmd() && !mission.Is_Camera_Near_Cmd())
        {
            return mission.Get_Pre_Match_Settle_Gen();
        }
        if (st == MISSION_CLOSE_GATE_VERIFY &&
            mission.Is_Gate_Closed_Cmd() && mission.Is_Camera_Near_Cmd())
        {
            return mission.Get_Gate_Close_Settle_Gen();
        }
        if (st == MISSION_DROP_OPEN_AND_PUSH && !mission.Is_Drop_Pushing() &&
            !mission.Is_Gate_Closed_Cmd() && mission.Is_Camera_Near_Cmd())
        {
            return mission.Get_Gate_Open_Settle_Gen();
        }
        return 0U;
    }

    uint16_t Build_Telemetry_Status_Flags() const
    {
        const bool eff_gate_cmd = ovr_active ? ovr_gate_closed : mission.Is_Gate_Closed_Cmd();
        const bool eff_cam_near = ovr_active ? ovr_camera_near : mission.Is_Camera_Near_Cmd();
        const bool pub_pitch_tracking = (!ovr_active) && mission.Is_Pitch_Track_Active();
        const uint16_t pub_pitch_us =
            ovr_active ? ((ovr_pitch_us != 0U) ? ovr_pitch_us : (ovr_camera_near ? kPitchNearUs : kPitchFarUs))
                       : (pub_pitch_tracking ? mission.Get_Pitch_Track_Us()
                                             : (eff_cam_near ? kPitchNearUs : kPitchFarUs));
        const uint16_t pub_gate_us = Desired_Gate_Pulse_Us(eff_gate_cmd, pub_pitch_us);

        uint16_t flags = 0U;
        if (mission.Is_Config_Locked()) { flags |= TEL_FLAG_CONFIG_LOCKED; }
        if (hardware_ready)
        {
            flags |= TEL_FLAG_BATTERY_OK | TEL_FLAG_IMU_OK | TEL_FLAG_MOTORS_OK;
        }
        if (mission.Is_Vision_Fresh(now_ms) && uart_rx_healthy) { flags |= TEL_FLAG_VISION_FRESH; }
        if (mission.Is_First_Green_Unlocked()) { flags |= TEL_FLAG_FIRST_GREEN_UNLOCKED; }
        if (eff_gate_cmd) { flags |= TEL_FLAG_GATE_CLOSED; }
        if (gate_servo.Is_Settled() && gate_servo.Get_Target_Us() == pub_gate_us)
        {
            flags |= TEL_FLAG_GATE_SETTLED;
        }
        if (eff_cam_near) { flags |= TEL_FLAG_CAMERA_NEAR; }
        if (pub_pitch_tracking || (pitch_servo.Is_Settled() && pitch_servo.Get_Target_Us() == pub_pitch_us))
        {
            flags |= TEL_FLAG_CAMERA_SETTLED;
        }
        if (chassis.Is_Stalled()) { flags |= TEL_FLAG_STALLED; }
        if (mission.Is_Link_Alive(now_ms)) { flags |= TEL_FLAG_LINK_ALIVE; }
        if (mission.Is_Carrying_Casualty()) { flags |= TEL_FLAG_CARRYING_CASUALTY; }
        if (mission.Is_Drop_Pushing()) { flags |= TEL_FLAG_DROP_PUSHING; }
        const uint8_t gen = Compute_Active_Settle_Gen(flags);
        flags |= static_cast<uint16_t>((gen & 0x3U) << TEL_FLAG_SETTLE_GEN_SHIFT);
        return flags;
    }
};

} // namespace

struct SilVisionStateC
{
    uint16_t frame_seq;
    uint8_t camera_view;
    uint8_t target_type;
    uint16_t flags;
    int16_t target_err_x_mrad;
    uint16_t target_bottom_y;
    int16_t home_err_x_mrad;
    uint16_t home_bottom_y;
    uint8_t corral_green_cnt;
    uint8_t corral_black_cnt;
    uint8_t corral_orange_cnt;
    uint8_t corral_cyan_cnt;
    uint8_t corral_unknown_cnt;
    uint8_t confidence;
};

struct SilPlantEnvC
{
    uint8_t button_pressed;
    uint8_t blocked_forward;
    uint8_t blocked_reverse;
    uint8_t blocked_turn;
    float linear_slip;          // [0, 0.9] fraction of forward speed lost
    float angular_slip;         // [0, 0.9] fraction of turn rate lost (skid-steer slip)
    float yaw_drift_rad_s;      // external yaw disturbance (bump kick / asymmetric track)
    float ext_load_right_nm;    // opposing resistance magnitude on right wheel (Nm, >= 0)
    float ext_load_left_nm;     // opposing resistance magnitude on left wheel (Nm, >= 0)
    float gyro_bias_rad_s;      // IMU gyro additive bias
    float gyro_noise_rad_s;     // IMU gyro noise for this step
};

struct SilStepOutputC
{
    uint32_t now_ms;
    uint32_t match_elapsed_ms;
    uint8_t mission_state;
    uint8_t chassis_mode;
    uint8_t drive_action;
    uint8_t gate_closed_cmd;
    uint8_t camera_near_cmd;
    uint8_t pitch_track_active;
    uint8_t gate_settled;
    uint8_t camera_settled;
    uint8_t stalled;
    uint8_t wheels_still;
    uint8_t first_green_unlocked;
    uint8_t carrying_casualty;
    uint8_t delivered_green;
    uint8_t delivered_black;
    uint8_t delivered_orange;
    uint8_t consecutive_escapes;
    uint8_t pre_match_rx_fenced;
    uint8_t trans_count;
    uint16_t gate_us;
    uint16_t pitch_us;
    uint16_t telemetry_status_flags;
    uint16_t _pad0;
    float dx_local_m;
    float dy_local_m;
    float dtheta_rad;
    float vx_mps;
    float omega_rad_s;
    float wheel_speed_r;
    float wheel_speed_l;
    float torque_r;
    float torque_l;
    float imu_heading_rad;
    float proven_rear_clear_m;
    uint8_t trans_from[8];
    uint8_t trans_to[8];
    uint32_t trans_ms[8];
};

SIL_EXPORT void *sil_create()
{
    return new SilInstance();
}

SIL_EXPORT void sil_destroy(void *handle)
{
    delete static_cast<SilInstance *>(handle);
}

SIL_EXPORT uint8_t sil_set_config(void *handle, uint8_t team, uint8_t start_zone,
                                  uint8_t run_mode, uint8_t max_materials)
{
    if (!handle) { return 0U; }
    auto *inst = static_cast<SilInstance *>(handle);
    Struct_Match_Config_Cmd cmd{};
    cmd.team = team;
    cmd.start_zone = start_zone;
    cmd.run_mode = run_mode;
    cmd.max_materials_per_trip = max_materials;
    return inst->mission.On_Set_Config(cmd) ? 1U : 0U;
}

SIL_EXPORT void sil_on_heartbeat(void *handle, uint32_t vision_uptime_ms, uint8_t camera_ok, uint8_t ui_state)
{
    if (!handle) { return; }
    auto *inst = static_cast<SilInstance *>(handle);
    Struct_Vision_Heartbeat hb{};
    hb.vision_uptime_ms = vision_uptime_ms;
    hb.camera_ok = camera_ok;
    hb.ui_state = ui_state;
    inst->mission.On_Heartbeat(hb, inst->now_ms);
}

SIL_EXPORT uint8_t sil_on_vision_state(void *handle, const SilVisionStateC *vis_c)
{
    if (!handle || !vis_c) { return 0U; }
    auto *inst = static_cast<SilInstance *>(handle);
    Struct_Vision_State vis{};
    vis.frame_seq = vis_c->frame_seq;
    vis.camera_view = vis_c->camera_view;
    vis.target_type = vis_c->target_type;
    vis.flags = vis_c->flags;
    vis.target_err_x_mrad = vis_c->target_err_x_mrad;
    vis.target_bottom_y = vis_c->target_bottom_y;
    vis.home_err_x_mrad = vis_c->home_err_x_mrad;
    vis.home_bottom_y = vis_c->home_bottom_y;
    vis.corral_green_cnt = vis_c->corral_green_cnt;
    vis.corral_black_cnt = vis_c->corral_black_cnt;
    vis.corral_orange_cnt = vis_c->corral_orange_cnt;
    vis.corral_cyan_cnt = vis_c->corral_cyan_cnt;
    vis.corral_unknown_cnt = vis_c->corral_unknown_cnt;
    vis.confidence = vis_c->confidence;
    return inst->mission.On_Vision_State(vis, inst->now_ms) ? 1U : 0U;
}

struct SilTacticOverrideC
{
    uint8_t active;
    uint8_t gate_closed;
    uint8_t camera_near;
    uint8_t enable_turn_pi;
    uint16_t pitch_us;
    uint8_t fast_exit_mode; // 0=none, 1=finish INSPECT Sub0->Sub1, 2=finish BACK_OUT->SEARCH, 3=abort INSPECT->SEARCH, 4=finalize DROP->SEARCH
    uint8_t _pad0;
    float vx_mps;
    float omega_rad_s;
    float drop_push_min_m;
};

SIL_EXPORT void sil_set_tactic_override(void *handle, const SilTacticOverrideC *ovr)
{
    if (!handle || !ovr) { return; }
    auto *inst = static_cast<SilInstance *>(handle);
    inst->ovr_active = (ovr->active != 0U);
    inst->ovr_gate_closed = (ovr->gate_closed != 0U);
    inst->ovr_camera_near = (ovr->camera_near != 0U);
    inst->enable_turn_pi = (ovr->enable_turn_pi != 0U);
    inst->ovr_pitch_us = ovr->pitch_us;
    inst->ovr_vx_mps = ovr->vx_mps;
    inst->ovr_omega_rad_s = ovr->omega_rad_s;
    inst->drop_push_min_m = ovr->drop_push_min_m;
    if (ovr->fast_exit_mode != 0U)
    {
        inst->fast_exit_mode = ovr->fast_exit_mode;
    }
    if (inst->ovr_active)
    {
        inst->turn_pi_active = false;
        inst->turn_pi_done = false;
        inst->turn_pi_aborted = false;
    }
}

SIL_EXPORT void sil_step(void *handle, uint32_t dt_ms, const SilPlantEnvC *env_in, SilStepOutputC *out)
{
    if (!handle || !out) { return; }
    auto *inst = static_cast<SilInstance *>(handle);
    SilPlantEnvC env{};
    if (env_in)
    {
        env = *env_in;
    }
    const float lin_eff = std::clamp(1.0f - env.linear_slip, 0.05f, 1.0f);
    const float ang_eff = std::clamp(1.0f - env.angular_slip, 0.05f, 1.0f);

    std::memset(out, 0, sizeof(*out));
    float dx_local = 0.0f;
    float dy_local = 0.0f;
    float dtheta = 0.0f;
    float last_vx = 0.0f;
    float last_omega = 0.0f;
    Struct_Mission_Output last_cmd{};
    bool fenced_any = false;

    const uint32_t steps = (dt_ms == 0U) ? 1U : dt_ms;
    for (uint32_t tick = 0U; tick < steps; ++tick)
    {
        inst->now_ms += 1U;
        // 1 kHz motor feedback updates arrive fresh every tick.
        inst->motor_fb_seq[0] += 1U;
        inst->motor_fb_seq[1] += 1U;
        inst->motor_fb_ms[0] = inst->now_ms;
        inst->motor_fb_ms[1] = inst->now_ms;

        // Mirrors Drive_Update_Odometry_Delta in tsk_config_and_callback.cpp.
        float forward_delta_m = 0.0f;
        float yaw_delta_rad = 0.0f;
        if (inst->prev_odom_valid)
        {
            forward_delta_m = 0.5f * kWheelRadiusM *
                              ((inst->wheel_angle[0] - inst->prev_odom_angle[0]) +
                               (inst->wheel_angle[1] - inst->prev_odom_angle[1]));
            yaw_delta_rad = inst->imu_heading_rad - inst->prev_odom_heading_rad;
        }
        inst->prev_odom_angle = inst->wheel_angle;
        inst->prev_odom_heading_rad = inst->imu_heading_rad;
        inst->prev_odom_valid = true;

        const bool wheels_still =
            (std::fabs(inst->wheel_speed[0]) < 0.1f && std::fabs(inst->wheel_speed[1]) < 0.1f);
        const bool pitch_tracking_prev = inst->mission.Is_Pitch_Track_Active();
        const uint16_t desired_pitch_us =
            pitch_tracking_prev ? inst->mission.Get_Pitch_Track_Us()
                                : (inst->mission.Is_Camera_Near_Cmd() ? kPitchNearUs : kPitchFarUs);
        const uint16_t desired_gate_us =
            Desired_Gate_Pulse_Us(inst->mission.Is_Gate_Closed_Cmd(), desired_pitch_us);

        // Optional clean state handoff when a simulation tactical maneuver returns control to mission.
        if (!inst->ovr_active && inst->fast_exit_mode != 0U)
        {
            const Enum_Mission_State cur_m = inst->mission.Get_State();
            if (inst->fast_exit_mode == 1U && cur_m == MISSION_INSPECT_CORRAL)
            {
                // Advance INSPECT_CORRAL Sub 0 -> Sub 1 without repeating the 8 cm creep.
                Struct_Mission_Inputs fin{};
                fin.now_ms = inst->now_ms;
                fin.hardware_ready = inst->hardware_ready;
                fin.can_launch = true;
                fin.uart_rx_healthy = true;
                fin.chassis_active = false;
                fin.wheels_still = true;
                fin.chassis_motion_done = true;
                fin.gate_settled = true;
                fin.camera_settled = true;
                fin.use_motor_feedback_seq = false;
                inst->mission.Update(fin);
                inst->chassis.Emergency_Stop();
                inst->fast_exit_mode = 0U;
            }
            else if (inst->fast_exit_mode == 2U && cur_m == MISSION_BACK_OUT_SEPARATE)
            {
                // Step BACK_OUT_SEPARATE cleanly through zero-motion transitions -> SEARCH_TARGET.
                for (int k = 0; k < 8 && inst->mission.Get_State() == MISSION_BACK_OUT_SEPARATE; ++k)
                {
                    Struct_Mission_Inputs fin{};
                    fin.now_ms = inst->now_ms;
                    fin.hardware_ready = inst->hardware_ready;
                    fin.can_launch = true;
                    fin.uart_rx_healthy = true;
                    fin.chassis_active = false;
                    fin.wheels_still = true;
                    fin.chassis_motion_done = true;
                    fin.gate_settled = true;
                    fin.camera_settled = true;
                    fin.motor_feedback_seq[0] = inst->motor_fb_seq[0] + static_cast<uint32_t>(k + 2);
                    fin.motor_feedback_seq[1] = inst->motor_fb_seq[1] + static_cast<uint32_t>(k + 2);
                    fin.motor_feedback_ms[0] = inst->now_ms;
                    fin.motor_feedback_ms[1] = inst->now_ms;
                    fin.use_motor_feedback_seq = false;
                    inst->mission.Update(fin);
                }
                inst->chassis.Emergency_Stop();
                inst->fast_exit_mode = 0U;
            }
            else if (inst->fast_exit_mode == 3U &&
                     (cur_m == MISSION_INSPECT_CORRAL || cur_m == MISSION_BACK_OUT_SEPARATE))
            {
                // Cleanly abort INSPECT_CORRAL (with caller's monotonic reject frame) -> BACK_OUT -> SEARCH in 0 ms.
                for (int k = 0;
                     k < 12 &&
                     (inst->mission.Get_State() == MISSION_INSPECT_CORRAL ||
                      inst->mission.Get_State() == MISSION_BACK_OUT_SEPARATE);
                     ++k)
                {
                    Struct_Mission_Inputs fin{};
                    fin.now_ms = inst->now_ms;
                    fin.hardware_ready = inst->hardware_ready;
                    fin.can_launch = true;
                    fin.uart_rx_healthy = true;
                    fin.chassis_active = false;
                    fin.wheels_still = true;
                    fin.chassis_motion_done = true;
                    fin.gate_settled = true;
                    fin.camera_settled = true;
                    fin.motor_feedback_seq[0] = inst->motor_fb_seq[0] + static_cast<uint32_t>(k + 2);
                    fin.motor_feedback_seq[1] = inst->motor_fb_seq[1] + static_cast<uint32_t>(k + 2);
                    fin.motor_feedback_ms[0] = inst->now_ms;
                    fin.motor_feedback_ms[1] = inst->now_ms;
                    fin.use_motor_feedback_seq = false;
                    inst->mission.Update(fin);
                }
                inst->chassis.Emergency_Stop();
                inst->fast_exit_mode = 0U;
            }
            else if (inst->fast_exit_mode == 4U &&
                     ((cur_m == MISSION_DROP_OPEN_AND_PUSH && inst->mission.Is_Drop_Pushing()) ||
                      cur_m == MISSION_DROP_BACKOUT_VERIFY))
            {
                // Cleanly finalize a simulation closed-gate drop push + open-gate backout + 150-deg turn
                // through firmware's real delivery accounting & first_green_unlocked -> SEARCH_TARGET.
                for (int k = 0;
                     k < 16 &&
                     (inst->mission.Get_State() == MISSION_DROP_OPEN_AND_PUSH ||
                      inst->mission.Get_State() == MISSION_DROP_BACKOUT_VERIFY);
                     ++k)
                {
                    Struct_Mission_Inputs fin{};
                    fin.now_ms = inst->now_ms;
                    fin.hardware_ready = inst->hardware_ready;
                    fin.can_launch = true;
                    fin.uart_rx_healthy = true;
                    fin.chassis_active = false;
                    fin.wheels_still = true;
                    fin.chassis_motion_done = true;
                    fin.gate_settled = true;
                    fin.camera_settled = true;
                    fin.motor_feedback_seq[0] = inst->motor_fb_seq[0] + static_cast<uint32_t>(k + 2);
                    fin.motor_feedback_seq[1] = inst->motor_fb_seq[1] + static_cast<uint32_t>(k + 2);
                    fin.motor_feedback_ms[0] = inst->now_ms;
                    fin.motor_feedback_ms[1] = inst->now_ms;
                    fin.use_motor_feedback_seq = false;
                    inst->mission.Update(fin);
                }
                inst->chassis.Emergency_Stop();
                inst->fast_exit_mode = 0U;
            }
            else
            {
                inst->fast_exit_mode = 0U;
            }
        }

        // Update optional BMI088 yaw-rate PI turn controller before mission polls chassis flags.
        if (!inst->ovr_active && inst->turn_pi_active)
        {
            const float err = inst->turn_pi_target_yaw - inst->imu_heading_rad;
            if (std::fabs(err) <= 0.05f)
            {
                inst->turn_pi_active = false;
                inst->turn_pi_done = true;
                inst->chassis.Request_Stop(inst->now_ms);
            }
            else if (static_cast<int32_t>(inst->now_ms - inst->turn_pi_deadline_ms) >= 0)
            {
                inst->turn_pi_active = false;
                inst->turn_pi_aborted = true;
                inst->chassis.Request_Stop(inst->now_ms);
            }
            else
            {
                const float mag = std::clamp(0.25f + 2.4f * std::fabs(err), 0.25f, inst->turn_pi_max_omega);
                const float w_cmd = (err >= 0.0f) ? mag : -mag;
                inst->chassis.Set_Velocity(0.0f, w_cmd, inst->wheel_speed, inst->now_ms);
            }
        }

        Struct_Mission_Output cmd{};
        if (inst->ovr_active)
        {
            cmd.drive_action = DRIVE_ACTION_VELOCITY;
            cmd.linear_mps = inst->ovr_vx_mps;
            cmd.angular_rad_s = inst->ovr_omega_rad_s;
            cmd.gate_closed = inst->ovr_gate_closed;
            cmd.camera_near = inst->ovr_camera_near;
            cmd.pitch_track_active = (inst->ovr_pitch_us != 0U);
            cmd.pitch_track_us = inst->ovr_pitch_us;
            last_cmd = cmd;
            inst->chassis.Set_Velocity(cmd.linear_mps, cmd.angular_rad_s, inst->wheel_speed, inst->now_ms);
        }
        else
        {
            Struct_Mission_Inputs min{};
            min.now_ms = inst->now_ms;
            min.hardware_ready = inst->hardware_ready;
            min.can_launch = inst->hardware_ready && wheels_still && inst->uart_rx_healthy;
            min.uart_rx_healthy = inst->uart_rx_healthy;
            min.button_pressed = (tick == 0U) && (env.button_pressed != 0U);
            min.chassis_active = inst->turn_pi_active || inst->chassis.Is_Active();
            min.wheels_still = wheels_still;
            min.chassis_motion_done = inst->turn_pi_done || inst->chassis.Is_Motion_Done();
            min.chassis_motion_aborted = inst->turn_pi_aborted || inst->chassis.Is_Motion_Aborted();
            min.chassis_stalled = inst->chassis.Is_Stalled();
            min.gate_settled =
                inst->gate_servo.Is_Settled() && (inst->gate_servo.Get_Target_Us() == desired_gate_us);
            min.camera_settled =
                pitch_tracking_prev ||
                (inst->pitch_servo.Is_Settled() && (inst->pitch_servo.Get_Target_Us() == desired_pitch_us));
            min.forward_delta_m = forward_delta_m;
            min.yaw_delta_rad = yaw_delta_rad;
            min.heading_rad = inst->imu_heading_rad;
            min.heading_valid = std::isfinite(inst->imu_heading_rad);
            min.motor_feedback_seq[0] = inst->motor_fb_seq[0];
            min.motor_feedback_seq[1] = inst->motor_fb_seq[1];
            min.motor_feedback_ms[0] = inst->motor_fb_ms[0];
            min.motor_feedback_ms[1] = inst->motor_fb_ms[1];
            min.use_motor_feedback_seq = true;

            const Enum_Mission_State prev_st = inst->mission.Get_State();
            cmd = inst->mission.Update(min);
            last_cmd = cmd;
            const Enum_Mission_State cur_st = inst->mission.Get_State();
            if (cur_st != prev_st && out->trans_count < 8U)
            {
                out->trans_from[out->trans_count] = static_cast<uint8_t>(prev_st);
                out->trans_to[out->trans_count] = static_cast<uint8_t>(cur_st);
                out->trans_ms[out->trans_count] = inst->now_ms;
                out->trans_count += 1U;
            }
            if (inst->mission.Consume_Pre_Match_Rx_Fence())
            {
                inst->pre_match_rx_fences += 1U;
                fenced_any = true;
            }

            if (cmd.drive_action != DRIVE_ACTION_KEEP)
            {
                inst->turn_pi_done = false;
                inst->turn_pi_aborted = false;
                if (cmd.drive_action != DRIVE_ACTION_START_TURN)
                {
                    inst->turn_pi_active = false;
                }
            }

            // Mirrors Drive_Compute_Chassis_Torque_Locked.
            switch (cmd.drive_action)
            {
            case DRIVE_ACTION_VELOCITY:
                inst->chassis.Set_Velocity(cmd.linear_mps, cmd.angular_rad_s, inst->wheel_speed, inst->now_ms);
                break;
            case DRIVE_ACTION_START_DISTANCE:
            {
                float dist_m = cmd.distance_m;
                if (inst->drop_push_min_m > 0.0f && cur_st == MISSION_DROP_OPEN_AND_PUSH && dist_m > 0.0f)
                {
                    dist_m = std::max(dist_m, inst->drop_push_min_m);
                }
                inst->chassis.Start_Distance(dist_m, cmd.speed_mps, inst->wheel_angle, inst->wheel_speed,
                                             inst->imu_heading_rad, inst->now_ms, cmd.motion_timeout_ms);
                break;
            }
            case DRIVE_ACTION_START_TURN:
                if (inst->enable_turn_pi)
                {
                    inst->turn_pi_active = true;
                    inst->turn_pi_done = false;
                    inst->turn_pi_aborted = false;
                    inst->turn_pi_target_yaw = inst->imu_heading_rad + cmd.delta_yaw_rad;
                    inst->turn_pi_max_omega = std::max(0.35f, std::fabs(cmd.angular_rad_s));
                    inst->turn_pi_deadline_ms =
                        inst->now_ms + ((cmd.motion_timeout_ms > 0U) ? cmd.motion_timeout_ms : 4000U);
                }
                else
                {
                    inst->chassis.Start_Turn(cmd.delta_yaw_rad, cmd.angular_rad_s, inst->wheel_speed,
                                             inst->imu_heading_rad, inst->now_ms, cmd.motion_timeout_ms);
                }
                break;
            case DRIVE_ACTION_SOFT_STOP:
                inst->chassis.Request_Stop(inst->now_ms);
                break;
            case DRIVE_ACTION_EMERGENCY_STOP:
            case DRIVE_ACTION_IDLE:
                inst->chassis.Emergency_Stop();
                break;
            case DRIVE_ACTION_KEEP:
            default:
                break;
            }
        }

        const float measured_yaw_rate = inst->imu_yaw_rate_rad_s + env.gyro_bias_rad_s + env.gyro_noise_rad_s;
        const std::array<float, 2> torque = inst->chassis.Update(
            inst->wheel_angle, inst->wheel_speed, inst->imu_heading_rad, measured_yaw_rate, inst->now_ms, false);
        inst->last_torque = torque;

        // Mirrors Drive_Update_Standstill_Boundary_Locked (zero-torque CAN TX completion latches boundary).
        if (torque[0] == 0.0f && torque[1] == 0.0f && inst->mission.Is_Standstill_Gate_Pending_Boundary())
        {
            if (inst->zero_tx_pending)
            {
                const uint32_t post_seq[2] = {inst->motor_fb_seq[0], inst->motor_fb_seq[1]};
                const uint32_t post_ms[2] = {inst->motor_fb_ms[0], inst->motor_fb_ms[1]};
                inst->mission.Latch_Standstill_Boundary(post_seq, post_ms);
                inst->zero_tx_pending = false;
            }
            else
            {
                inst->zero_tx_pending = true;
            }
        }
        else if (!inst->mission.Is_Standstill_Gate_Pending_Boundary())
        {
            inst->zero_tx_pending = false;
        }

        // Mirrors exact dual-mode gate/pitch anti-collision interlock in tsk_config_and_callback.cpp.
        const bool gate_closed = cmd.gate_closed;
        const uint16_t mission_pitch_us =
            cmd.pitch_track_active ? cmd.pitch_track_us
                                   : (cmd.camera_near ? kPitchNearUs : kPitchFarUs);

        if (inst->gate_servo.Get_Current_Us() > kGateOpenNearUs ||
            inst->gate_servo.Get_Target_Us() > kGateOpenNearUs)
        {
            inst->gate_above_near_safe = true;
        }
        else if (inst->gate_servo.Is_Settled())
        {
            inst->gate_above_near_safe = false;
        }

        const uint16_t raw_gate_target_us = Desired_Gate_Pulse_Us(gate_closed, mission_pitch_us);
        const bool camera_high_for_full_open = (inst->pitch_servo.Get_Current_Us() >= kPitchOpenGateMinUs);
        const uint16_t safe_gate_us =
            (raw_gate_target_us > kGateOpenNearUs && !camera_high_for_full_open)
                ? kGateOpenNearUs
                : raw_gate_target_us;

        if (safe_gate_us > kGateOpenNearUs)
        {
            inst->gate_above_near_safe = true;
        }
        const uint16_t safe_pitch_us =
            inst->gate_above_near_safe
                ? std::clamp<uint16_t>(mission_pitch_us, kPitchOpenGateMinUs, kPitchOpenGateMaxUs)
                : mission_pitch_us;

        inst->gate_servo.Set_Target_Us(safe_gate_us);
        inst->pitch_servo.Set_Target_Us(safe_pitch_us);
        inst->gate_servo.Update_1ms();
        inst->pitch_servo.Update_1ms();

        // 1 ms motor + track dynamics plant.
        const float ext_loads[2] = {std::max(0.0f, env.ext_load_right_nm), std::max(0.0f, env.ext_load_left_nm)};
        for (uint8_t i = 0U; i < 2U; ++i)
        {
            const float w = inst->wheel_speed[i];
            const float tau_cmd = torque[i];
            const float resist_mag = kWheelCoulomb + ext_loads[i];
            float net_tau = tau_cmd - kWheelViscous * w;
            if (std::fabs(w) > 0.05f)
            {
                net_tau -= (w > 0.0f ? resist_mag : -resist_mag);
            }
            else if (std::fabs(net_tau) <= resist_mag)
            {
                net_tau = 0.0f;
                inst->wheel_speed[i] = 0.0f;
            }
            else
            {
                net_tau -= (net_tau > 0.0f ? resist_mag : -resist_mag);
            }
            float next_w = inst->wheel_speed[i] + (net_tau / kWheelInertia) * kDtS;
            // Prevent Coulomb oscillation around zero when uncommanded.
            if (std::fabs(tau_cmd) < 1e-4f && (w * next_w < 0.0f))
            {
                next_w = 0.0f;
            }
            inst->wheel_speed[i] = std::clamp(next_w, -18.0f, 18.0f);
        }

        // Apply hard kinematic wall/obstacle clamps so stalled tracks genuinely hold near 0 rad/s.
        float wheel_vx = 0.5f * kWheelRadiusM * (inst->wheel_speed[0] + inst->wheel_speed[1]);
        float wheel_omega = kWheelRadiusM * (inst->wheel_speed[0] - inst->wheel_speed[1]) / kTrackWidthM;
        if (env.blocked_forward && wheel_vx > 0.0f)
        {
            wheel_vx = 0.0f;
        }
        if (env.blocked_reverse && wheel_vx < 0.0f)
        {
            wheel_vx = 0.0f;
        }
        if (env.blocked_turn)
        {
            wheel_omega = 0.0f;
        }
        if (env.blocked_forward || env.blocked_reverse || env.blocked_turn)
        {
            // Back-project clamped body motion onto tracked wheels when physically pinned.
            const float wr_clamped = (wheel_vx + 0.5f * kTrackWidthM * wheel_omega) / kWheelRadiusM;
            const float wl_clamped = (wheel_vx - 0.5f * kTrackWidthM * wheel_omega) / kWheelRadiusM;
            // Blend heavily toward pinned speed (small compliance so stall detector sees < 0.35 rad/s).
            inst->wheel_speed[0] = 0.1f * inst->wheel_speed[0] + 0.9f * wr_clamped;
            inst->wheel_speed[1] = 0.1f * inst->wheel_speed[1] + 0.9f * wl_clamped;
            wheel_vx = 0.5f * kWheelRadiusM * (inst->wheel_speed[0] + inst->wheel_speed[1]);
            wheel_omega = kWheelRadiusM * (inst->wheel_speed[0] - inst->wheel_speed[1]) / kTrackWidthM;
        }

        inst->wheel_angle[0] += inst->wheel_speed[0] * kDtS;
        inst->wheel_angle[1] += inst->wheel_speed[1] * kDtS;

        // Ground body velocity includes track slip and external yaw disturbance.
        const float actual_vx = wheel_vx * lin_eff;
        const float actual_omega =
            wheel_omega * ang_eff + ((std::fabs(actual_vx) > 0.01f || std::fabs(wheel_omega) > 0.05f) ? env.yaw_drift_rad_s : 0.0f);

        const float mid_yaw = dtheta + 0.5f * actual_omega * kDtS;
        dx_local += actual_vx * std::cos(mid_yaw) * kDtS;
        dy_local += actual_vx * std::sin(mid_yaw) * kDtS;
        dtheta += actual_omega * kDtS;
        inst->imu_yaw_rate_rad_s = actual_omega;
        inst->imu_heading_rad += (actual_omega + env.gyro_bias_rad_s) * kDtS;

        last_vx = actual_vx;
        last_omega = actual_omega;
    }

    const uint16_t tel_flags = inst->Build_Telemetry_Status_Flags();
    out->now_ms = inst->now_ms;
    out->match_elapsed_ms = inst->mission.Get_Match_Elapsed_Ms(inst->now_ms);
    out->mission_state = static_cast<uint8_t>(inst->mission.Get_State());
    out->chassis_mode = static_cast<uint8_t>(inst->chassis.Get_Mode());
    out->drive_action = static_cast<uint8_t>(last_cmd.drive_action);
    out->gate_closed_cmd = (inst->ovr_active ? inst->ovr_gate_closed : inst->mission.Is_Gate_Closed_Cmd()) ? 1U : 0U;
    out->camera_near_cmd = (inst->ovr_active ? inst->ovr_camera_near : inst->mission.Is_Camera_Near_Cmd()) ? 1U : 0U;
    out->pitch_track_active = ((!inst->ovr_active) && inst->mission.Is_Pitch_Track_Active()) ? 1U : 0U;
    out->gate_settled = ((tel_flags & TEL_FLAG_GATE_SETTLED) != 0U) ? 1U : 0U;
    out->camera_settled = ((tel_flags & TEL_FLAG_CAMERA_SETTLED) != 0U) ? 1U : 0U;
    out->stalled = inst->chassis.Is_Stalled() ? 1U : 0U;
    out->wheels_still =
        (std::fabs(inst->wheel_speed[0]) < 0.1f && std::fabs(inst->wheel_speed[1]) < 0.1f) ? 1U : 0U;
    out->first_green_unlocked = inst->mission.Is_First_Green_Unlocked() ? 1U : 0U;
    out->carrying_casualty = inst->mission.Is_Carrying_Casualty() ? 1U : 0U;
    out->delivered_green = inst->mission.Get_Delivered_Green();
    out->delivered_black = inst->mission.Get_Delivered_Black();
    out->delivered_orange = inst->mission.Get_Delivered_Orange();
    out->consecutive_escapes = inst->mission.Get_Consecutive_Escapes();
    out->pre_match_rx_fenced = fenced_any ? 1U : 0U;
    out->gate_us = inst->gate_servo.Get_Current_Us();
    out->pitch_us = inst->pitch_servo.Get_Current_Us();
    out->telemetry_status_flags = tel_flags;
    out->dx_local_m = dx_local;
    out->dy_local_m = dy_local;
    out->dtheta_rad = dtheta;
    out->vx_mps = last_vx;
    out->omega_rad_s = last_omega;
    out->wheel_speed_r = inst->wheel_speed[0];
    out->wheel_speed_l = inst->wheel_speed[1];
    out->torque_r = inst->last_torque[0];
    out->torque_l = inst->last_torque[1];
    out->imu_heading_rad = inst->imu_heading_rad;
    out->proven_rear_clear_m = inst->mission.Get_Proven_Rear_Clear_M();
}
