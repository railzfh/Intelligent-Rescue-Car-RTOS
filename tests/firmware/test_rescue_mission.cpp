#include "3_Robot/Mission/rescue_mission.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

static Struct_Vision_State Make_Far_Vision(uint16_t seq, uint8_t target, uint16_t flags,
                                           int16_t err_mrad = 0, uint16_t bottom_y = 90U)
{
    Struct_Vision_State v{};
    v.frame_seq = seq;
    v.camera_view = CAMERA_VIEW_FAR;
    v.target_type = target;
    v.flags = flags;
    v.target_err_x_mrad = err_mrad;
    v.target_bottom_y = bottom_y;
    v.home_err_x_mrad = err_mrad;
    v.home_bottom_y = bottom_y;
    v.confidence = 90U;
    return v;
}

static Struct_Vision_State Make_Near_Vision(uint16_t seq, uint8_t green, uint8_t black,
                                            uint8_t orange, uint8_t cyan, uint8_t unknown,
                                            uint16_t flags = 0U, int16_t blocker_err_mrad = 0)
{
    Struct_Vision_State v{};
    v.frame_seq = seq;
    v.camera_view = CAMERA_VIEW_NEAR;
    v.flags = flags;
    v.target_err_x_mrad = blocker_err_mrad;
    v.corral_green_cnt = green;
    v.corral_black_cnt = black;
    v.corral_orange_cnt = orange;
    v.corral_cyan_cnt = cyan;
    v.corral_unknown_cnt = unknown;
    v.confidence = 95U;
    return v;
}

struct Mission_Harness
{
    Class_Rescue_Mission m;
    Struct_Mission_Inputs in{};
    uint16_t seq = 1U;
    uint32_t t = 1000U;

    explicit Mission_Harness(const Struct_Mission_Config &cfg = Struct_Mission_Config()) : m(cfg)
    {
        in.hardware_ready = true;
        in.can_launch = true;
        in.uart_rx_healthy = true;
        in.wheels_still = true;
        in.gate_settled = true;
        in.camera_settled = true;
    }

    // Complete default two-stage drop backout (0.15 m right-rear curved unhook + 0.20 m straight back).
    void complete_drop_backout()
    {
        assert(m.Get_State() == MISSION_DROP_BACKOUT_VERIFY && m.Get_Sub_Phase() == 0U);
        assert(far(TARGET_NONE, 0U, 0U, 0));
        auto out = tick(40U);
        assert(!out.gate_closed && !out.camera_near && out.drive_action == DRIVE_ACTION_VELOCITY);
        assert(std::fabs(out.linear_mps + 0.20f) < 0.001f);
        assert(std::fabs(out.angular_rad_s - 0.40f) < 0.001f);

        in.forward_delta_m = -0.15f;
        assert(far(TARGET_NONE, 0U, 0U, 0));
        out = tick(40U);
        in.forward_delta_m = 0.0f;
        assert(!out.gate_closed && out.drive_action == DRIVE_ACTION_START_DISTANCE);
        assert(std::fabs(out.distance_m + 0.20f) < 0.005f);

        in.chassis_motion_done = true;
        assert(far(TARGET_NONE, 0U, 0U, 0));
        tick(40U);
        in.chassis_motion_done = false;
        assert(m.Get_State() == MISSION_DROP_BACKOUT_VERIFY && m.Get_Sub_Phase() == 2U);
    }

    Struct_Mission_Output tick(uint32_t dt = 20U)
    {
        in.now_ms = (t += dt);
        return m.Update(in);
    }

    bool far(uint8_t target, uint16_t flags, uint16_t bottom_y = 100U, int16_t err_mrad = 0)
    {
        return m.On_Vision_State(Make_Far_Vision(seq++, target, flags, err_mrad, bottom_y), t);
    }

    bool far_split(uint8_t target, uint16_t flags, uint16_t target_y, int16_t target_err,
                   uint16_t home_y, int16_t home_err)
    {
        Struct_Vision_State v = Make_Far_Vision(seq++, target, flags, target_err, target_y);
        v.home_bottom_y = home_y;
        v.home_err_x_mrad = home_err;
        return m.On_Vision_State(v, t);
    }

    bool near(uint8_t g, uint8_t b, uint8_t o, uint8_t c, uint8_t u = 0U, uint16_t flags = 0U,
              int16_t blocker_err_mrad = 0)
    {
        return m.On_Vision_State(Make_Near_Vision(seq++, g, b, o, c, u, flags, blocker_err_mrad), t);
    }

    void launch_to_search(uint8_t team = RESCUE_TEAM_RED, uint8_t start_zone = 1U)
    {
        assert(m.On_Set_Config({team, start_zone, RESCUE_MODE_COMPETITION, 1U}));
        assert(far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 100U));
        in.button_pressed = true;
        const auto out = tick();
        assert(m.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE);
        in.button_pressed = false;
        in.chassis_motion_done = true;
        assert(far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 100U));
        tick();
        in.chassis_motion_done = false;
        assert(m.Get_State() == MISSION_SEARCH_TARGET);
    }

    // Track target down in pitch (1310 -> <=1015 us) at y2 >= 211 px until MISSION_INSPECT_CORRAL Sub_Phase 0.
    void approach_to_inspect_creep()
    {
        assert(far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
        tick();
        assert(m.Get_State() == MISSION_APPROACH_TARGET);
        assert(m.Is_Pitch_Track_Active());
        for (int k = 0; k < 25 && m.Get_State() == MISSION_APPROACH_TARGET; ++k)
        {
            assert(far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
            tick(50U);
        }
        assert(m.Get_State() == MISSION_INSPECT_CORRAL);
        assert(!m.Is_Gate_Closed_Cmd() && m.Is_Camera_Near_Cmd());
    }

    void creep_to_inspect_closed()
    {
        in.chassis_motion_done = true;
        assert(far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
        const auto out = tick(50U);
        in.chassis_motion_done = false;
        assert(m.Get_State() == MISSION_INSPECT_CORRAL);
        assert(out.gate_closed && out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
    }
};

static void Test_Freshness_Nonconsecutive_Replay_Wrap_And_Restart()
{
    Class_Rescue_Mission mission;
    Struct_Mission_Inputs in{};
    in.hardware_ready = true;
    in.can_launch = true;
    in.wheels_still = true;
    in.gate_settled = true;
    in.camera_settled = true;

    // Cannot launch competition without team & fresh vision.
    in.now_ms = 100U;
    in.button_pressed = true;
    auto out = mission.Update(in);
    assert(mission.Get_State() == MISSION_PRE_MATCH);
    assert(out.launch_rejected_cue);

    assert(mission.On_Set_Config({RESCUE_TEAM_RED, 2U, RESCUE_MODE_COMPETITION, 2U}));
    // Heartbeat alone must NOT satisfy vision freshness.
    mission.On_Heartbeat({1000U, 1U, 0U, 0U}, 110U);
    assert(mission.Is_Link_Alive(110U));
    assert(!mission.Is_Vision_Fresh(110U));

    // Forward seq accepted; duplicate or isolated backwards replay never refreshes vision.
    assert(mission.On_Vision_State(Make_Far_Vision(300U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 120U));
    assert(mission.On_Vision_State(Make_Far_Vision(301U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 170U));
    assert(!mission.On_Vision_State(Make_Far_Vision(301U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 220U));
    assert(!mission.On_Vision_State(Make_Far_Vision(1U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 270U));
    assert(mission.Is_Vision_Fresh(960U));
    assert(!mission.Is_Vision_Fresh(980U));

    // After outage, 3 consecutive advancing frames resync the session cleanly.
    assert(!mission.On_Vision_State(Make_Far_Vision(301U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 1250U));
    assert(!mission.On_Vision_State(Make_Far_Vision(1U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 1300U));
    assert(!mission.On_Vision_State(Make_Far_Vision(2U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 1350U));
    assert(!mission.Is_Vision_Fresh(1350U));
    assert(mission.On_Vision_State(Make_Far_Vision(3U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 1400U));
    assert(mission.Is_Vision_Fresh(1400U));

    // 16-bit wraparound (65535 -> 0 -> 1) works cleanly.
    Class_Rescue_Mission wrap_m;
    assert(wrap_m.On_Vision_State(Make_Far_Vision(65535U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 100U));
    assert(wrap_m.On_Vision_State(Make_Far_Vision(0U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 150U));
    assert(wrap_m.On_Vision_State(Make_Far_Vision(1U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 200U));
    assert(!wrap_m.On_Vision_State(Make_Far_Vision(65535U, TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID), 250U));

    // With team set, fresh vision, and settled open/FAR servos, competition launches and locks config.
    in.now_ms = 1400U;
    in.button_pressed = true;
    out = mission.Update(in);
    assert(mission.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
    assert(mission.Is_Config_Locked());
    assert(!mission.On_Set_Config({RESCUE_TEAM_BLUE, 1U, RESCUE_MODE_COMPETITION, 3U}));
    assert(!mission.On_Bench_Actuator({BENCH_SERVO_POS_B, BENCH_SERVO_POS_B, 0U}));
}

static void Test_Vision_Restart_Evidence()
{
    auto far = [](uint16_t seq) { return Make_Far_Vision(seq, TARGET_NONE, 0U); };

    // Buffered, duplicated, out-of-order and expired candidates do not prove a live restart.
    Class_Rescue_Mission replay;
    assert(replay.On_Vision_State(far(500U), 1000U));
    assert(!replay.On_Vision_State(far(1U), 1050U));
    assert(!replay.On_Vision_State(far(2U), 1100U));
    assert(!replay.On_Vision_State(far(3U), 1101U));
    assert(!replay.On_Vision_State(far(1U), 1200U));
    assert(!replay.On_Vision_State(far(2U), 1200U));
    assert(!replay.On_Vision_State(far(3U), 1202U));
    assert(!replay.On_Vision_State(far(4U), 1203U));
    assert(!replay.On_Vision_State(far(3U), 1250U));
    assert(!replay.On_Vision_State(far(2U), 1300U));
    assert(!replay.On_Vision_State(far(3U), 1350U));
    assert(!replay.On_Vision_State(far(6U), 2200U));
    assert(!replay.Is_Vision_Fresh(2200U));
    assert(replay.On_Vision_State(far(501U), 2250U));

    // Natural uptime wrap is not a restart; a real regression allows an arbitrary new frame sequence.
    Class_Rescue_Mission heartbeat;
    heartbeat.On_Heartbeat({0xFFFFFFF0U, 1U, 0U, 0U}, 1000U);
    assert(heartbeat.On_Vision_State(far(500U), 1000U));
    heartbeat.On_Heartbeat({100U, 1U, 0U, 0U}, 1120U);
    assert(heartbeat.Is_Vision_Fresh(1120U));
    assert(!heartbeat.On_Vision_State(far(20U), 1120U));
    heartbeat.On_Heartbeat({20U, 1U, 0U, 0U}, 1200U);
    assert(!heartbeat.Is_Vision_Fresh(1200U));
    assert(heartbeat.On_Vision_State(far(20U), 1200U));
    assert(!heartbeat.On_Vision_State(far(20U), 1250U));
    assert(!heartbeat.On_Vision_State(far(19U), 1300U));
    assert(heartbeat.On_Vision_State(far(21U), 1350U));

    // Allow a delayed startup after a long outage, but not a replay of mature sequence numbers.
    Class_Rescue_Mission late;
    assert(late.On_Vision_State(far(500U), 1000U));
    assert(!late.On_Vision_State(far(400U), 2000U));
    assert(!late.On_Vision_State(far(401U), 2050U));
    assert(!late.On_Vision_State(far(402U), 2100U));
    assert(!late.On_Vision_State(far(20U), 2150U));
    assert(!late.On_Vision_State(far(21U), 2200U));
    assert(late.On_Vision_State(far(22U), 2250U));

    // A small wrap is normal while the stream is live; after a long outage it needs 3 frames.
    Class_Rescue_Mission live_wrap;
    assert(live_wrap.On_Vision_State(far(65534U), 1000U));
    assert(live_wrap.On_Vision_State(far(1U), 1200U));
    Class_Rescue_Mission quiet_wrap;
    assert(quiet_wrap.On_Vision_State(far(65534U), 1000U));
    assert(!quiet_wrap.On_Vision_State(far(1U), 2000U));
    assert(!quiet_wrap.On_Vision_State(far(2U), 2050U));
    assert(quiet_wrap.On_Vision_State(far(3U), 2100U));
}

static void Test_Bench_Exit_Requires_Settled_Servos()
{
    Mission_Harness h;
    assert(h.m.On_Set_Config({RESCUE_TEAM_RED, 1U, RESCUE_MODE_BENCH_STRAIGHT, 1U}));
    assert(h.m.On_Bench_Actuator({BENCH_SERVO_POS_B, BENCH_SERVO_POS_B, 0U}));
    assert(h.m.Is_Gate_Closed_Cmd() && h.m.Is_Camera_Near_Cmd());
    assert(h.m.On_Set_Config({RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION, 1U}));
    assert(!h.m.Is_Gate_Closed_Cmd() && !h.m.Is_Camera_Near_Cmd());

    // While servos are not yet settled after leaving bench mode, launch must be refused.
    h.in.gate_settled = false;
    h.in.camera_settled = false;
    assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 100U));
    h.in.button_pressed = true;
    auto out = h.tick();
    assert(h.m.Get_State() == MISSION_PRE_MATCH);
    assert(out.launch_rejected_cue && out.drive_action == DRIVE_ACTION_IDLE);

    // Once servos settle and vision is fresh, competition launches cleanly.
    h.in.gate_settled = true;
    h.in.camera_settled = true;
    assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 100U));
    out = h.tick();
    assert(h.m.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
    assert(out.drive_action == DRIVE_ACTION_START_DISTANCE);
}

static void Test_Dynamic_Pitch_Tracking_Deadband_And_Lost_Hold()
{
    Mission_Harness h;
    h.launch_to_search();

    // Target inside +/-4 deg (70 mrad) deadband -> zero angular velocity, drives straight forward.
    assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 107U, 30));
    auto out = h.tick(40U);
    assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
    assert(out.pitch_track_active && out.pitch_track_us == 1310U);

    assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 107U, 30));
    out = h.tick(40U);
    assert(out.drive_action == DRIVE_ACTION_VELOCITY);
    assert(out.angular_rad_s == 0.0f && out.linear_mps > 0.05f);

    // Large bearing error (>10 deg = 180 mrad) -> turns in place without advancing.
    assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 107U, 250));
    out = h.tick(40U);
    assert(out.drive_action == DRIVE_ACTION_VELOCITY);
    assert(out.linear_mps == 0.0f && out.angular_rad_s > 0.1f);

    // Brief dropout (< 500 ms) holds lock cleanly at zero velocity instead of immediately re-searching.
    assert(h.far(TARGET_NONE, 0U, 0U, 0));
    out = h.tick(200U);
    assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
    assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps == 0.0f && out.angular_rad_s == 0.0f);

    // Dropout past 500 ms returns to SEARCH_TARGET and turns back toward the last seen target side (+).
    assert(h.far(TARGET_NONE, 0U, 0U, 0));
    out = h.tick(350U);
    assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
    assert(h.far(TARGET_NONE, 0U, 0U, 0));
    out = h.tick(40U);
    assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s > 0.0f);

    // Re-acquire close target: pitch tracks monotonically down to [1000, 1015] before entering INSPECT_CORRAL,
    // and once below 1150 us stays latched <= 1145 us so a noisy distant frame does not chatter the open gate.
    assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
    out = h.tick(40U);
    assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
    uint16_t prev_pitch = out.pitch_track_us;
    assert(prev_pitch == 1310U);
    bool checked_hysteresis = false;
    bool entered_inspect = false;
    for (int k = 0; k < 25; ++k)
    {
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
        out = h.tick(50U);
        if (h.m.Get_State() == MISSION_INSPECT_CORRAL)
        {
            entered_inspect = true;
            assert(k >= 6 && k <= 12 && prev_pitch <= 1053U);
            assert(!out.gate_closed && out.camera_near);
            assert(out.drive_action == DRIVE_ACTION_START_DISTANCE);
            assert(std::fabs(out.distance_m - 0.08f) < 0.001f);
            break;
        }
        assert(out.pitch_track_us >= 1000U && out.pitch_track_us <= prev_pitch);
        prev_pitch = out.pitch_track_us;
        if (!checked_hysteresis && prev_pitch < 1150U)
        {
            // Inject several high-in-frame (far) frames: must stay <= 1145 us without crossing 1150 us.
            checked_hysteresis = true;
            for (int j = 0; j < 4; ++j)
            {
                assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 70U, 0));
                const auto h_out = h.tick(50U);
                assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
                assert(h_out.pitch_track_us <= 1145U);
            }
            prev_pitch = 1145U;
        }
    }
    assert(checked_hysteresis && entered_inspect);

    // Exact capture threshold check: 210 px does NOT trigger capture even at pitch_track_min_us; 211 px triggers.
    Mission_Harness h_edge;
    h_edge.launch_to_search();
    for (int k = 0; k < 25; ++k)
    {
        assert(h_edge.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 210U, 0));
        h_edge.tick(50U);
    }
    assert(h_edge.m.Get_State() == MISSION_APPROACH_TARGET);
    assert(h_edge.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 211U, 0));
    h_edge.tick(50U);
    assert(h_edge.m.Get_State() == MISSION_INSPECT_CORRAL);
}

static void Test_Full_First_Green_Delivery_And_PA15_Reset()
{
    Mission_Harness h;
    h.launch_to_search();
    h.approach_to_inspect_creep();
    h.creep_to_inspect_closed();

    // 3 consecutive NEAR frames with 1 green block confirm cargo and enter FIND_HOME directly.
    for (int k = 0; k < 3; ++k)
    {
        assert(h.near(1U, 0U, 0U, 0U));
        h.tick(50U);
    }
    assert(h.m.Get_State() == MISSION_FIND_HOME);
    assert(h.m.Is_Gate_Closed_Cmd() && !h.m.Is_Camera_Near_Cmd());

    // Find and approach home zone (197 px must NOT trigger drop; >= 198 px triggers).
    assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 100U, 0));
    h.tick(50U);
    assert(h.m.Get_State() == MISSION_APPROACH_HOME);

    assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 197U, 0));
    auto out = h.tick(50U);
    assert(h.m.Get_State() == MISSION_APPROACH_HOME);

    assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 198U, 0));
    out = h.tick(50U);
    assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && h.m.Is_Drop_Pushing());
    // Default skips NEAR precheck and directly starts 0.40 m closed-gate push with head lowered (1000 us).
    assert(out.gate_closed && out.camera_near && out.drive_action == DRIVE_ACTION_START_DISTANCE);
    assert(std::fabs(out.distance_m - 0.40f) < 0.001f);

    // While pushing, keep gate closed and camera lowered (1000 us) so block climbing the ramp stays visible.
    h.in.chassis_active = true;
    h.in.wheels_still = false;
    assert(h.near(1U, 0U, 0U, 0U));
    out = h.tick(50U);
    assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && h.m.Is_Drop_Pushing());
    assert(out.gate_closed && out.camera_near && out.drive_action == DRIVE_ACTION_KEEP);

    // Complete closed-gate push -> enters DROP_BACKOUT_VERIFY Sub_Phase 0 and commands gate OPEN & pitch FAR!
    h.in.chassis_motion_done = true;
    assert(h.near(1U, 0U, 0U, 0U));
    out = h.tick(50U);
    assert(h.m.Get_State() == MISSION_DROP_BACKOUT_VERIFY);
    assert(!out.gate_closed && !out.camera_near);
    assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);

    // Standstill confirmed while gate is still opening -> MUST wait for gate_settled before reversing!
    h.in.chassis_motion_done = false;
    h.in.chassis_active = false;
    h.in.wheels_still = true;
    h.in.gate_settled = false;
    assert(h.far(TARGET_NONE, 0U, 0U, 0));
    out = h.tick(40U);
    assert(!out.gate_closed && out.drive_action == DRIVE_ACTION_SOFT_STOP);

    // Gate finishes opening -> first 0.15 m right-rear curved unhook (v=-0.20, +0.40 rad/s CCW -> nose left,
    // pulling the left fixed-arm catch hook leftward away from the block), then straight -0.20 m backout!
    h.in.gate_settled = true;
    assert(h.far(TARGET_NONE, 0U, 0U, 0));
    out = h.tick(40U);
    assert(!out.gate_closed && !out.camera_near && out.drive_action == DRIVE_ACTION_VELOCITY);
    assert(std::fabs(out.linear_mps + 0.20f) < 0.001f);
    assert(std::fabs(out.angular_rad_s - 0.40f) < 0.001f);

    // Mid-unhook (0.08 m < 0.15 m) continues curved unhook reverse.
    h.in.forward_delta_m = -0.08f;
    assert(h.far(TARGET_NONE, 0U, 0U, 0));
    out = h.tick(40U);
    assert(out.drive_action == DRIVE_ACTION_VELOCITY && std::fabs(out.angular_rad_s - 0.40f) < 0.001f);

    // Reaching 0.15 m seamlessly transitions to straight -0.20 m distance reverse.
    h.in.forward_delta_m = -0.07f;
    assert(h.far(TARGET_NONE, 0U, 0U, 0));
    out = h.tick(40U);
    h.in.forward_delta_m = 0.0f;
    assert(!out.gate_closed && out.drive_action == DRIVE_ACTION_START_DISTANCE);
    assert(std::fabs(out.distance_m + 0.20f) < 0.005f);

    // Complete backout reverse at standstill -> requires 3 confirmed FAR frames (no front residual)
    // before unlocking first green, crediting delivery, and starting ~150 deg turn away from safe zone!
    h.in.chassis_motion_done = true;
    assert(h.far(TARGET_NONE, 0U, 0U, 0));
    h.tick(50U);
    h.in.chassis_motion_done = false;
    for (int k = 0; k < 2; ++k)
    {
        assert(h.far(TARGET_NONE, VIS_FLAG_DROP_CONFIRMED, 0U, 0));
        out = h.tick(50U);
        assert(!h.m.Is_First_Green_Unlocked() && h.m.Get_Delivered_Green() == 0U);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
    }
    assert(h.far(TARGET_NONE, VIS_FLAG_DROP_CONFIRMED, 0U, 0));
    out = h.tick(50U);
    assert(h.m.Is_First_Green_Unlocked());
    assert(h.m.Get_Delivered_Green() == 1U);
    assert(h.m.Get_State() == MISSION_DROP_BACKOUT_VERIFY);
    assert(out.drive_action == DRIVE_ACTION_START_TURN);
    assert(std::fabs(std::fabs(out.delta_yaw_rad) - 2.617994f) < 0.001f);

    // Turning in progress keeps the turn active; completion enters SEARCH_TARGET cleanly.
    h.in.chassis_active = true;
    h.in.wheels_still = false;
    assert(h.far(TARGET_NONE, 0U, 0U, 0));
    out = h.tick(50U);
    assert(h.m.Get_State() == MISSION_DROP_BACKOUT_VERIFY);
    assert(out.drive_action == DRIVE_ACTION_KEEP);

    h.in.chassis_motion_done = true;
    h.in.chassis_active = false;
    h.in.wheels_still = true;
    assert(h.far(TARGET_NONE, 0U, 0U, 0));
    out = h.tick(50U);
    h.in.chassis_motion_done = false;
    assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
    assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
    assert(h.m.Get_Delivered_Green() == 1U);

    // Operator stop button ends match; pressing PA15 again at standstill resets back to PRE_MATCH!
    h.in.button_pressed = true;
    h.tick(50U);
    assert(h.m.Get_State() == MISSION_MATCH_FINISHED);
    h.in.button_pressed = false;
    h.tick(50U);
    h.in.button_pressed = true;
    h.tick(50U);
    assert(h.m.Get_State() == MISSION_PRE_MATCH);
    assert(!h.m.Is_Config_Locked() && !h.m.Is_First_Green_Unlocked() && h.m.Get_Delivered_Green() == 0U);

    // Post-drop turn interrupted by stale vision must NOT double-credit or re-turn back toward safe zone.
    Mission_Harness h2;
    h2.launch_to_search();
    h2.approach_to_inspect_creep();
    h2.creep_to_inspect_closed();
    for (int k = 0; k < 3; ++k)
    {
        assert(h2.near(1U, 0U, 0U, 0U));
        h2.tick(50U);
    }
    assert(h2.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 100U, 0));
    h2.tick(50U);
    assert(h2.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
    h2.tick(50U);
    assert(h2.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && h2.m.Is_Drop_Pushing());
    h2.in.chassis_motion_done = true;
    assert(h2.near(1U, 0U, 0U, 0U));
    h2.tick(50U);
    h2.in.chassis_motion_done = false;
    h2.complete_drop_backout();
    for (int k = 0; k < 3; ++k)
    {
        assert(h2.far(TARGET_NONE, VIS_FLAG_DROP_CONFIRMED, 0U, 0));
        out = h2.tick(50U);
    }
    assert(h2.m.Get_State() == MISSION_DROP_BACKOUT_VERIFY);
    assert(out.drive_action == DRIVE_ACTION_START_TURN);
    assert(h2.m.Get_Delivered_Green() == 1U);

    // Vision goes stale mid-turn -> soft stop, then upon fresh vision cleanly exits to SEARCH_TARGET without re-crediting.
    h2.in.chassis_active = true;
    h2.in.wheels_still = false;
    out = h2.tick(850U);
    assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
    assert(h2.far(TARGET_NONE, 0U, 0U, 0));
    out = h2.tick(40U);
    assert(h2.m.Get_State() == MISSION_SEARCH_TARGET);
    assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);
    assert(h2.m.Get_Delivered_Green() == 1U);
}

static void Test_Cyan_Backout_Waits_For_Gate_Open_Before_Reversing()
{
    Mission_Harness h;
    h.launch_to_search();
    h.approach_to_inspect_creep();
    h.creep_to_inspect_closed();

    // Cyan detected in closed corral -> commands gate open + enters MISSION_BACK_OUT_SEPARATE.
    assert(h.near(0U, 0U, 0U, 1U));
    auto out = h.tick(50U);
    assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE);
    assert(!out.gate_closed && !out.camera_near);

    // While gate is still opening (!gate_settled), MUST NOT reverse (would drag cyan backward!).
    h.in.gate_settled = false;
    for (int k = 0; k < 10; ++k)
    {
        assert(h.far(TARGET_NONE, 0U, 100U, 0));
        out = h.tick(50U);
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
    }

    // Once gate finishes opening (gate_settled == true), cleanly starts LEFT_BACKOUT CCW unhook arc
    // (0.15 m @ v=-0.20, omega=+0.40) followed by straight -0.11 m backout.
    h.in.gate_settled = true;
    assert(h.far(TARGET_NONE, 0U, 100U, 0));
    out = h.tick(50U);
    assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < -0.15f && out.angular_rad_s > 0.30f);
    h.in.forward_delta_m = -0.16f;
    assert(h.far(TARGET_NONE, 0U, 100U, 0));
    out = h.tick(50U);
    h.in.forward_delta_m = 0.0f;
    assert(out.drive_action == DRIVE_ACTION_START_DISTANCE);
    assert(std::fabs(out.distance_m + 0.10f) < 0.02f);

    // Fallback check: if gate_settled never arrives past 1500 ms timeout, backout still proceeds without deadlocking.
    Mission_Harness h2;
    h2.launch_to_search();
    h2.approach_to_inspect_creep();
    h2.creep_to_inspect_closed();
    assert(h2.near(0U, 0U, 0U, 1U));
    h2.tick(50U);
    assert(h2.m.Get_State() == MISSION_BACK_OUT_SEPARATE);
    h2.in.gate_settled = false;
    bool started_after_timeout = false;
    for (int k = 0; k < 40; ++k)
    {
        assert(h2.far(TARGET_NONE, 0U, 100U, 0));
        out = h2.tick(50U);
        if (out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < 0.0f && out.angular_rad_s > 0.0f)
        {
            started_after_timeout = true;
            break;
        }
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
    }
    assert(started_after_timeout);
}

static void Test_Stale_Vision_Uart_Fault_And_Reverse_Standstill_Interlocks()
{
    // 1. Stale vision (> 800 ms) during LAUNCH_CROSS_BUMPS stops immediately; >= 10 s latches FAULT_STOP.
    {
        Mission_Harness h;
        assert(h.m.On_Set_Config({RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION, 1U}));
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 100U));
        h.in.button_pressed = true;
        assert(h.tick().drive_action == DRIVE_ACTION_START_DISTANCE);
        h.in.button_pressed = false;
        h.in.chassis_active = true;
        auto out = h.tick(850U);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
        assert(h.m.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);

        out = h.tick(10000U);
        assert(h.m.Get_State() == MISSION_FAULT_STOP);
        assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);
    }

    // 2. UART RX fault mid-gate-close (!gate_settled) immediately retracts gate open.
    {
        Mission_Harness h;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        h.in.gate_settled = false;
        h.in.uart_rx_healthy = false;
        auto out = h.tick(20U);
        assert(!out.gate_closed && !h.m.Is_Gate_Closed_Cmd());
        assert(!h.m.Is_Vision_Fresh(h.t));

        // Restoring UART without a new frame keeps vision invalidated; new frame restores freshness.
        h.in.uart_rx_healthy = true;
        h.tick(20U);
        assert(!h.m.Is_Vision_Fresh(h.t));
        assert(h.near(1U, 0U, 0U, 0U));
        assert(h.m.Is_Vision_Fresh(h.t));
    }

    // 3. Reverse abort (stall) engages standstill gate & waits for wheels_still; operator button during reverse uses EMERGENCY_STOP.
    {
        Mission_Harness h;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        assert(h.near(0U, 0U, 0U, 1U));
        h.tick(50U);
        assert(h.far(TARGET_NONE, 0U, 100U));
        auto out = h.tick(50U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < 0.0f && out.angular_rad_s > 0.0f);

        // Stall mid-reverse while wheels still moving -> immediate EMERGENCY_STOP, waits standstill before turn!
        h.in.chassis_active = true;
        h.in.wheels_still = false;
        h.in.chassis_stalled = true;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);

        h.in.chassis_stalled = false;
        h.in.chassis_active = false;
        h.in.wheels_still = false;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);

        // Once wheels reach standstill, stall-aborted backout releases cleanly into separation turn!
        h.in.wheels_still = true;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE);
        assert(out.drive_action == DRIVE_ACTION_START_TURN);
    }

    // 3b. Vision outage (> 800 ms) during reverse braking retains standstill gate until wheels_still == true.
    {
        Mission_Harness h;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        assert(h.near(0U, 0U, 0U, 1U));
        h.tick(50U);
        assert(h.far(TARGET_NONE, 0U, 100U));
        auto out = h.tick(50U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < 0.0f && out.angular_rad_s > 0.0f);
        h.in.forward_delta_m = -0.16f;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        h.in.forward_delta_m = 0.0f;
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && out.distance_m < 0.0f);

        // Reverse finishes distance into braking Sub_Phase 2 while wheels are still moving.
        h.in.chassis_motion_done = true;
        h.in.chassis_active = false;
        h.in.wheels_still = false;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
        h.in.chassis_motion_done = false;

        // Vision outage (> 800 ms) engages standstill gate + EMERGENCY_STOP even after vision recovers while moving!
        out = h.tick(850U);
        assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);

        // Once wheels confirm standstill, cleanly transitions to SEARCH_TARGET.
        h.in.wheels_still = true;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
        assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);
    }

    // 4. Operator stop button during active reverse uses EMERGENCY_STOP (never SOFT_STOP).
    {
        Mission_Harness h;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        assert(h.near(0U, 0U, 0U, 1U));
        h.tick(50U);
        assert(h.far(TARGET_NONE, 0U, 100U));
        auto out = h.tick(50U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < 0.0f && out.angular_rad_s > 0.0f);

        h.in.chassis_active = true;
        h.in.wheels_still = false;
        h.in.button_pressed = true;
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_MATCH_FINISHED);
        assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);
    }

    // 5. Forward motor stall in SEARCH_TARGET triggers ESCAPE_RECOVERY (stop -> wiggle-reverse -0.18 m -> turn -> SEARCH_TARGET).
    {
        Mission_Harness h;
        h.launch_to_search();
        h.in.chassis_active = true;
        h.in.wheels_still = false;
        h.in.chassis_stalled = true;
        assert(h.far(TARGET_NONE, 0U, 100U));
        auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY);
        assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);

        h.in.chassis_stalled = false;
        h.in.chassis_active = false;
        h.in.wheels_still = true;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY);
        assert(out.linear_mps < -0.10f);
        const float first_wiggle = out.angular_rad_s;
        assert(std::fabs(first_wiggle - 0.45f) < 0.001f);

        // Advance past escape_wiggle_half_period_ms (350 ms) while reversing: angular wiggle flips sign, linear stays reverse.
        h.in.chassis_active = true;
        h.in.wheels_still = false;
        h.in.forward_delta_m = -0.05f;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(360U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY);
        assert(out.linear_mps < -0.10f);
        assert(out.angular_rad_s * first_wiggle < 0.0f);

        // Reaching -0.18 m reverse travel stops cleanly, then turns 45 deg -> SEARCH_TARGET.
        h.in.forward_delta_m = -0.14f;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);

        h.in.forward_delta_m = 0.0f;
        h.in.chassis_active = false;
        h.in.wheels_still = true;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_START_TURN);

        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
    }
}

static void Test_Closed_Gate_Find_Home_Turn_Speed_And_Escape_Returns_Find_Home()
{
    // 1. In FIND_HOME with gate closed, search uses 0.95 rad/s and small alignment error uses >= 0.20 rad/s;
    //    stall escape completes back into FIND_HOME (gate closed, FAR view), never legacy CLOSE_GATE_VERIFY.
    {
        Mission_Harness h;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);

        assert(h.far(TARGET_NONE, 0U, 100U, 0));
        auto out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY);
        assert(std::fabs(std::fabs(out.angular_rad_s) - 1.25f) < 0.001f);

        // Stall during FIND_HOME -> ESCAPE_RECOVERY -> reverse -> turn -> back directly to FIND_HOME (FAR, closed).
        h.in.chassis_active = true;
        h.in.wheels_still = false;
        h.in.chassis_stalled = true;
        assert(h.far(TARGET_NONE, 0U, 100U, 0));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY);

        h.in.chassis_stalled = false;
        h.in.chassis_active = false;
        h.in.wheels_still = true;
        assert(h.far(TARGET_NONE, 0U, 100U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < -0.10f);

        h.in.forward_delta_m = -0.18f;
        assert(h.far(TARGET_NONE, 0U, 100U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_START_TURN);
        assert(std::fabs(out.angular_rad_s - 1.35f) < 0.001f);
        h.in.forward_delta_m = 0.0f;

        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 100U, 0));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_FIND_HOME);
        assert(out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
        h.in.chassis_motion_done = false;

        // Slight home bearing error (80 mrad, just outside 70 mrad deadband) must output >= 0.20 rad/s.
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 78U, 80));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY);
        assert(out.angular_rad_s >= 0.20f - 1e-4f);
    }

    // 2. Stale vision mid-escape while gate is closed also recovers into FIND_HOME (FAR, closed).
    {
        Mission_Harness h;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);

        h.in.chassis_active = true;
        h.in.wheels_still = false;
        h.in.chassis_stalled = true;
        assert(h.far(TARGET_NONE, 0U, 100U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY);

        h.in.chassis_stalled = false;
        h.tick(850U); // vision stale
        assert(h.far(TARGET_NONE, 0U, 100U, 0));
        auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_FIND_HOME);
        assert(out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);
    }
}

static void Test_Launch_Bump_Resume_And_Drop_Push_Stall_Finishes_Delivery()
{
    // 1. LAUNCH_CROSS_BUMPS uses 0.75 m / 0.28 m/s, ignores stall (no ESCAPE_RECOVERY in start zone),
    //    and resumes remaining distance after heading-drift abort or transient vision stop (up to 2 retries).
    {
        Mission_Harness h;
        assert(h.m.On_Set_Config({RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION, 1U}));
        assert(h.far(TARGET_NONE, 0U, 100U));
        h.in.button_pressed = true;
        auto out = h.tick(20U);
        assert(h.m.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE);
        assert(std::fabs(out.distance_m - 0.75f) < 0.001f);
        assert(std::fabs(out.speed_mps - 0.28f) < 0.001f);
        h.in.button_pressed = false;

        // Stall on speed bumps MUST NOT jump into ESCAPE_RECOVERY.
        h.in.chassis_active = true;
        h.in.wheels_still = false;
        h.in.chassis_stalled = true;
        h.in.forward_delta_m = 0.25f;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(out.drive_action == DRIVE_ACTION_KEEP);
        h.in.chassis_stalled = false;
        h.in.forward_delta_m = 0.0f;

        // Heading-drift abort mid-bumps retries remaining ~0.50 m instead of spinning in start zone.
        h.in.chassis_motion_aborted = true;
        h.in.chassis_active = false;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE);
        assert(std::fabs(out.distance_m - 0.50f) < 0.005f);
        h.in.chassis_motion_aborted = false;

        // Brief vision outage (> 800 ms) stops chassis, then recovery resumes remaining ~0.30 m (retry #2).
        h.in.chassis_active = true;
        h.in.forward_delta_m = 0.20f;
        assert(h.far(TARGET_NONE, 0U, 100U));
        h.tick(40U);
        h.in.forward_delta_m = 0.0f;
        out = h.tick(850U); // vision stale
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
        h.in.chassis_active = false;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE);
        assert(std::fabs(out.distance_m - 0.30f) < 0.005f);

        // Normal completion transitions cleanly into SEARCH_TARGET.
        h.in.chassis_active = true;
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 100U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
    }

    // 2. DROP_OPEN_AND_PUSH uses 0.40 m, ignores global ESCAPE_RECOVERY, and treats stall at safe-zone fence
    //    as push-complete -> DROP_BACKOUT_VERIFY (-0.35 m) -> credits first green delivery & unlocks first green.
    {
        Mission_Harness h;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);

        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        Struct_Mission_Output out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && h.m.Is_Drop_Pushing());
        assert(out.gate_closed && out.camera_near && out.drive_action == DRIVE_ACTION_START_DISTANCE);
        assert(std::fabs(out.distance_m - 0.40f) < 0.001f);

        // Stall against safe-zone fence -> directly enters DROP_BACKOUT_VERIFY and commands gate OPEN & pitch FAR (NEVER ESCAPE_RECOVERY!).
        h.in.chassis_active = true;
        h.in.wheels_still = false;
        h.in.chassis_stalled = true;
        assert(h.near(1U, 0U, 0U, 0U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_BACKOUT_VERIFY);
        assert(!out.gate_closed && !out.camera_near && out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);

        // Gate must settle open before reversing (0.15 m curved unhook + 0.20 m straight) -> credit delivery & unlock first green -> 150-deg turn-away.
        h.in.chassis_stalled = false;
        h.in.chassis_active = false;
        h.in.wheels_still = true;
        h.in.gate_settled = false;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        out = h.tick(40U);
        assert(!out.gate_closed && out.drive_action == DRIVE_ACTION_SOFT_STOP);

        h.in.gate_settled = true;
        h.complete_drop_backout();
        for (int k = 0; k < 3; ++k)
        {
            assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_DROP_CONFIRMED, 176U, 0));
            out = h.tick(40U);
        }
        assert(h.m.Is_First_Green_Unlocked());
        assert(h.m.Get_Delivered_Green() == 1U);
        assert(out.drive_action == DRIVE_ACTION_START_TURN);
    }

    // 3. ESCAPE_RECOVERY wiggle-reverse exits cleanly on timeout if wheels slip with zero odometry progress.
    {
        Mission_Harness h;
        h.launch_to_search();
        h.in.chassis_active = true;
        h.in.wheels_still = false;
        h.in.chassis_stalled = true;
        assert(h.far(TARGET_NONE, 0U, 100U));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY);

        h.in.chassis_stalled = false;
        h.in.chassis_active = false;
        h.in.wheels_still = true;
        assert(h.far(TARGET_NONE, 0U, 100U));
        auto out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < 0.0f);

        // Slip in place (forward_delta_m == 0) until escape_reverse_timeout_ms (2500 ms).
        bool transitioned_to_turn = false;
        for (int step = 0; step < 30; ++step)
        {
            assert(h.far(TARGET_NONE, 0U, 100U));
            out = h.tick(100U);
            if (out.drive_action == DRIVE_ACTION_START_TURN)
            {
                transitioned_to_turn = true;
                break;
            }
        }
        assert(transitioned_to_turn);
    }
}

static float Wrap_Test_Angle_Rad(float angle_rad)
{
    constexpr float pi = 3.14159265359f;
    constexpr float two_pi = 6.28318530718f;
    float wrapped = std::fmod(angle_rad + pi, two_pi);
    if (wrapped < 0.0f)
    {
        wrapped += two_pi;
    }
    return wrapped - pi;
}

static void Test_Home_Runway_Alignment_With_BMI088_Heading()
{
    constexpr float pi = 3.14159265359f;
    constexpr float half_pi = 1.57079632679f;

    // 1. Verify launch heading latch for Z1..Z4 x RED/BLUE, plus Start_Zone == 0 / invalid heading fallback.
    auto check_latch = [&](uint8_t team, uint8_t zone, float launch_heading, bool expect_valid, float expect_entry) {
        Mission_Harness h;
        h.in.heading_rad = launch_heading;
        h.in.heading_valid = true;
        assert(h.m.On_Set_Config({team, zone, RESCUE_MODE_COMPETITION, 1U}));
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 100U));
        h.in.button_pressed = true;
        h.tick();
        assert(h.m.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
        assert(h.m.Is_Home_Heading_Valid() == expect_valid);
        if (expect_valid)
        {
            const float diff = Wrap_Test_Angle_Rad(h.m.Get_Home_Entry_Heading_Rad() - expect_entry);
            assert(std::fabs(diff) < 1e-4f);
        }
    };
    check_latch(RESCUE_TEAM_RED, 1U, -half_pi, true, half_pi);         // Z1 launches South -> Red entry North (+pi)
    check_latch(RESCUE_TEAM_RED, 2U, 0.25f, true, 0.25f - pi);         // Z2 launches South -> Red entry North (+pi)
    check_latch(RESCUE_TEAM_RED, 3U, half_pi, true, half_pi);          // Z3 launches North -> Red entry North (0)
    check_latch(RESCUE_TEAM_RED, 4U, 0.25f, true, 0.25f);              // Z4 launches North -> Red entry North (0)
    check_latch(RESCUE_TEAM_BLUE, 1U, -half_pi, true, -half_pi);       // Z1 launches South -> Blue entry South (0)
    check_latch(RESCUE_TEAM_BLUE, 2U, -0.30f, true, -0.30f);           // Z2 launches South -> Blue entry South (0)
    check_latch(RESCUE_TEAM_BLUE, 3U, half_pi, true, -half_pi);        // Z3 launches North -> Blue entry South (+pi)
    check_latch(RESCUE_TEAM_BLUE, 4U, -0.30f, true, -0.30f + pi);      // Z4 launches North -> Blue entry South (+pi)
    check_latch(RESCUE_TEAM_RED, 0U, -half_pi, false, 0.0f);           // Unset start zone -> graceful fallback

    // Helper to launch with valid heading, capture 1 green block, and enter FIND_HOME.
    auto setup_at_find_home = [&](Mission_Harness &h, uint8_t team, uint8_t zone, float launch_heading) {
        h.in.heading_rad = launch_heading;
        h.in.heading_valid = true;
        assert(h.m.On_Set_Config({team, zone, RESCUE_MODE_COMPETITION, 1U}));
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 100U));
        h.in.button_pressed = true;
        h.tick();
        h.in.button_pressed = false;
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 100U));
        h.tick();
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);
    };

    // 2. Instantaneous sign, linear speed under bias, near-ramp taper, and 180-deg wrong-zone sanity guard.
    {
        Mission_Harness h;
        setup_at_find_home(h, RESCUE_TEAM_RED, 1U, -half_pi); // Home_Entry_Heading_Rad == +pi/2 (North)

        // Oblique from right side of Red zone: heading = +135 deg, vis_err = 0 -> alpha = +45 deg > 0 -> +bias -> turn LEFT (+omega).
        h.in.heading_rad = half_pi + 0.785398f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
        auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s > 0.20f);

        // Once nose tracks the biased heading (vis_err = -300 mrad cancels +0.30 rad bias -> steer_err == 0),
        // robot MUST drive forward briskly (not stall waiting for raw |vis_err| <= 180 mrad).
        h.in.heading_rad = half_pi + 0.785398f + 0.30f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, -300));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY);
        assert(out.angular_rad_s == 0.0f && out.linear_mps > 0.14f);

        // Symmetric check from left side (fresh approach): heading = +45 deg, vis_err = 0 -> alpha = -45 deg -> turn RIGHT (-omega).
        {
            Mission_Harness hl;
            setup_at_find_home(hl, RESCUE_TEAM_RED, 1U, -half_pi);
            hl.in.heading_rad = half_pi - 0.785398f;
            assert(hl.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
            const auto out_l = hl.tick(40U);
            assert(out_l.drive_action == DRIVE_ACTION_VELOCITY && out_l.angular_rad_s < -0.20f);
        }

        // Missing home_bottom_y (0) must yield zero bias (never underflow to full bias).
        h.in.heading_rad = half_pi + 0.785398f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 0U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s == 0.0f && out.linear_mps > 0.14f);

        // Midpoint between far (119 px) and near (176 px) tapers bias smoothly between 0 and full.
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
        const float full_omega = h.tick(40U).angular_rad_s;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 148U, 0));
        const float mid_omega = h.tick(40U).angular_rad_s;
        assert(mid_omega > 0.0f && mid_omega < full_omega);

        // Near ramp (y2 >= 176 px): bias tapers completely to 0 so robot centers directly on target half before drop.
        h.in.heading_rad = half_pi + 0.785398f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 183U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s == 0.0f && out.linear_mps > 0.14f);

        // 180-deg flipped launch sanity guard (fresh approach, alpha == pi > 1.80 rad): bias is zero, pure visual approach preserved.
        {
            Mission_Harness hf;
            setup_at_find_home(hf, RESCUE_TEAM_RED, 1U, -half_pi);
            hf.in.heading_rad = -half_pi;
            assert(hf.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
            (void)hf.tick(1U); // FIND_HOME -> APPROACH_HOME (transition tick holds linear == 0)
            assert(hf.m.Get_State() == MISSION_APPROACH_HOME);
            const auto out_f = hf.tick(1U);
            assert(out_f.drive_action == DRIVE_ACTION_VELOCITY && out_f.angular_rad_s == 0.0f && out_f.linear_mps > 0.14f);
        }

        // Between vision frames (same frame_seq / Vision_Accept_Counter), 1 kHz heading drift must NOT shift the held bias.
        {
            Mission_Harness hh;
            setup_at_find_home(hh, RESCUE_TEAM_RED, 1U, -half_pi);
            hh.in.heading_rad = half_pi + 0.30f; // alpha = 0.30 -> bias = 0.15 rad (unsaturated)
            assert(hh.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
            (void)hh.tick(1U); // FIND_HOME -> APPROACH_HOME
            const auto out0 = hh.tick(1U);
            assert(out0.angular_rad_s > 0.0f && out0.linear_mps > 0.0f);
            hh.in.heading_rad = half_pi + 0.55f; // no new vision frame yet!
            const auto out1 = hh.tick(1U);
            assert(std::fabs(out1.angular_rad_s - out0.angular_rad_s) < 1e-6f);
            assert(std::fabs(out1.linear_mps - out0.linear_mps) < 1e-6f);
            // A single-frame vision jitter spike shifts alpha by LPF=0.20 (not 100%).
            hh.in.heading_rad = half_pi + 0.30f;
            assert(hh.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 200)); // raw_alpha = 0.50 -> filtered = 0.34, bias = 0.17, steer = 0.37
            const auto out_jit = hh.tick(50U);
            const float expect_jit = 0.20f + 1.95f * (0.37f - 0.07f);
            assert(std::fabs(out_jit.angular_rad_s - expect_jit) < 1e-3f);
        }

        // Anti-flip hysteresis (trips > 1.80 rad, stays blocked at 1.70 rad, resumes < 1.60 rad) + wrap across +/-pi.
        {
            Mission_Harness hg;
            setup_at_find_home(hg, RESCUE_TEAM_RED, 1U, -half_pi);
            hg.in.heading_rad = half_pi + 3.00f;
            assert(hg.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
            assert(hg.tick(40U).angular_rad_s == 0.0f);
            // Crossing across +/-pi to -3.00 must stay blocked (shortest arc goes through pi, not 0).
            hg.in.heading_rad = half_pi - 3.00f;
            assert(hg.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
            assert(hg.tick(40U).angular_rad_s == 0.0f);
            // Pull filtered alpha to ~1.70 rad: still blocked by 1.60 rad resume threshold.
            Mission_Harness hg2;
            setup_at_find_home(hg2, RESCUE_TEAM_RED, 1U, -half_pi);
            hg2.in.heading_rad = half_pi + 1.85f;
            assert(hg2.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
            assert(hg2.tick(40U).angular_rad_s == 0.0f);
            for (int k = 0; k < 2; ++k)
            {
                hg2.in.heading_rad = half_pi + 1.45f; // after 2 frames: 1.85 -> 1.77 -> 1.706
                assert(hg2.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
                assert(hg2.tick(40U).angular_rad_s == 0.0f);
            }
            for (int k = 0; k < 4; ++k)
            {
                hg2.in.heading_rad = half_pi + 1.30f; // pulls below 1.60 -> resumes
                assert(hg2.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
                (void)hg2.tick(40U);
            }
            hg2.in.heading_rad = half_pi + 1.30f;
            assert(hg2.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
            assert(hg2.tick(40U).angular_rad_s > 0.20f);
        }

        // Tightened 0.37 rad raw visual bearing guardrail for 57 deg (+/-28.5 deg) HFOV + softer moving min omega.
        {
            Mission_Harness hm;
            setup_at_find_home(hm, RESCUE_TEAM_RED, 1U, -half_pi);
            // vis_err = -0.38 rad exceeds 0.37 rad guardrail -> linear == 0, uses in-place 0.20 rad/s floor.
            hm.in.heading_rad = half_pi + 1.0f;
            assert(hm.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, -380));
            (void)hm.tick(1U); // FIND_HOME -> APPROACH_HOME
            const auto out_stop = hm.tick(1U);
            assert(out_stop.linear_mps == 0.0f);
            assert(std::fabs(out_stop.angular_rad_s + (0.20f + 1.95f * (0.08f - 0.07f))) < 1e-3f);

            // vis_err = -0.36 rad passes guardrail (bias=+0.30 -> steer_err=-0.06 inside deadband) -> drives forward.
            Mission_Harness hm2;
            setup_at_find_home(hm2, RESCUE_TEAM_RED, 1U, -half_pi);
            hm2.in.heading_rad = half_pi + 1.0f;
            assert(hm2.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, -360));
            (void)hm2.tick(1U); // FIND_HOME -> APPROACH_HOME
            const auto out_go = hm2.tick(1U);
            assert(out_go.linear_mps > 0.05f && out_go.angular_rad_s == 0.0f);

            // Advancing with steer_err = +0.12 rad uses softer 0.08 rad/s floor (not 0.20 rad/s).
            Mission_Harness hm3;
            setup_at_find_home(hm3, RESCUE_TEAM_RED, 1U, -half_pi);
            hm3.in.heading_rad = half_pi; // alpha = +0.08 -> bias = +0.04, steer = 0.12
            assert(hm3.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 80));
            (void)hm3.tick(1U); // FIND_HOME -> APPROACH_HOME
            const auto out_mv = hm3.tick(1U);
            assert(out_mv.linear_mps > 0.05f);
            const float expect_mv = 0.08f + 1.95f * (0.12f - 0.07f);
            assert(std::fabs(out_mv.angular_rad_s - expect_mv) < 1e-3f);
        }
        // 4. VIS_FLAG_HOME_PLANNED zeroes out STM32's old runway bias; clearing it restores the bias.
        {
            Mission_Harness hp;
            setup_at_find_home(hp, RESCUE_TEAM_RED, 1U, -half_pi);
            hp.in.heading_rad = half_pi + 0.785398f; // +45 deg oblique: old runway bias would be +0.30 rad
            assert(hp.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 83U, 0));
            (void)hp.tick(40U); // FIND_HOME -> APPROACH_HOME
            assert(hp.m.Get_State() == MISSION_APPROACH_HOME);
            const auto out_planned = hp.tick(40U);
            assert(out_planned.drive_action == DRIVE_ACTION_VELOCITY);
            assert(out_planned.angular_rad_s == 0.0f && out_planned.linear_mps > 0.14f);

            // Clearing VIS_FLAG_HOME_PLANNED restores STM32's old runway alignment bias immediately.
            assert(hp.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 83U, 0));
            const auto out_unplanned = hp.tick(40U);
            assert(out_unplanned.drive_action == DRIVE_ACTION_VELOCITY && out_unplanned.angular_rad_s > 0.20f);
        }
    }

    // 3. Closed-loop 2D kinematic approach simulation: oblique 45 deg approaches converge toward perpendicular
    //    entry while keeping the safe zone inside camera FOV (+/-34 deg) for both RED (Z1) and BLUE (Z3).
    auto run_closed_loop = [&](uint8_t team, uint8_t zone, float launch_heading, float true_entry_heading,
                               float x0, float y0) {
        Mission_Harness h;
        setup_at_find_home(h, team, zone, launch_heading);
        float x = x0;
        float y = y0;
        float th = std::atan2(-y, -x); // Start pointing straight at home target (0, 0)
        float max_vis_err = 0.0f;
        bool reached_drop = false;
        constexpr float dt_s = 0.02f;
        for (int step = 0; step < 1200; ++step)
        {
            const float r_m = std::hypot(-x, -y);
            const float psi_los = std::atan2(-y, -x);
            const float vis_err = Wrap_Test_Angle_Rad(psi_los - th);
            max_vis_err = std::max(max_vis_err, std::fabs(vis_err));
            assert(std::fabs(vis_err) < 0.48f); // Inside +/-0.497 rad (28.5 deg) real 57 deg half-HFOV
            const uint16_t home_y2 = static_cast<uint16_t>(std::clamp(std::lround(40.0f + 30.0f / std::max(0.08f, r_m)), 1L, 224L));
            const int16_t err_mrad = static_cast<int16_t>(std::lround(vis_err * 1000.0f));
            h.in.heading_rad = th;
            h.in.heading_valid = true;
            assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, home_y2, err_mrad));
            const auto out = h.tick(20U);
            if (h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH)
            {
                reached_drop = true;
                const float final_alpha = std::fabs(Wrap_Test_Angle_Rad(psi_los - true_entry_heading));
                const float final_head_err = std::fabs(Wrap_Test_Angle_Rad(th - true_entry_heading));
                // Oblique 45 deg (0.785 rad) approach must be pulled well below 22 deg (0.38 rad) before push.
                assert(final_alpha < 0.35f);
                assert(final_head_err < 0.42f);
                break;
            }
            assert(out.drive_action == DRIVE_ACTION_VELOCITY);
            x += out.linear_mps * std::cos(th) * dt_s;
            y += out.linear_mps * std::sin(th) * dt_s;
            th += out.angular_rad_s * dt_s;
        }
        assert(reached_drop);
        assert(max_vis_err < 0.44f);
    };

    // RED from Z1 (launches South -pi/2, enters North +pi/2): 45 deg oblique from right & left.
    run_closed_loop(RESCUE_TEAM_RED, 1U, -half_pi, half_pi, 0.80f, -0.80f);
    run_closed_loop(RESCUE_TEAM_RED, 1U, -half_pi, half_pi, -0.80f, -0.80f);
    // BLUE from Z3 (launches North +pi/2, enters South -pi/2): 45 deg oblique from west & east.
    run_closed_loop(RESCUE_TEAM_BLUE, 3U, half_pi, -half_pi, -0.80f, 0.80f);
    run_closed_loop(RESCUE_TEAM_BLUE, 3U, half_pi, -half_pi, 0.80f, 0.80f);
}

static void Test_Pre_Push_Near_Inspection_Corral_And_Front_Cyan_Guards()
{
    Struct_Mission_Config precheck_cfg{};
    precheck_cfg.drop_precheck_enabled = true;
    auto reach_drop_precheck = [](Mission_Harness &h) {
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        const auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH);
        assert(out.gate_closed && out.camera_near && out.drive_action == DRIVE_ACTION_SOFT_STOP);
    };

    // 1. Cyan hazard inside corral during pre-push NEAR inspection -> immediately opens gate and separates (never pushes!).
    {
        Mission_Harness h(precheck_cfg);
        reach_drop_precheck(h);
        assert(h.near(1U, 0U, 0U, 1U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        const auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE);
        assert(!out.gate_closed && !out.camera_near);
        assert(!h.m.Is_First_Green_Unlocked() && h.m.Get_Delivered_Green() == 0U);
    }

    // 2. Cyan hazard in front of closed gate (VIS_FLAG_DROP_PATH_CLEAR == 0):
    //    - A single transient blocked frame resets confirm streak without aborting;
    //    - Same-tick UART drain (blocked frame followed by clear frame) MUST NOT hide the block;
    //    - 3 consecutive blocked frames abort push while keeping gate closed, lift camera, and run ESCAPE_RECOVERY -> FIND_HOME!
    {
        Mission_Harness h(precheck_cfg);
        reach_drop_precheck(h);
        // 2 clean frames, then 1 transient blocked frame -> must NOT push on the 3rd tick.
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        assert(h.tick(40U).drive_action == DRIVE_ACTION_SOFT_STOP);
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        assert(h.tick(40U).drive_action == DRIVE_ACTION_SOFT_STOP);
        // Same-tick drain: blocked frame followed by clear frame -> still blocked!
        assert(h.near(1U, 0U, 0U, 0U, 0U, 0U));
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && out.drive_action == DRIVE_ACTION_SOFT_STOP);

        // Two more consecutive blocked frames (total 3) -> abort push, keep gate closed, lift camera, escape-reapproach!
        assert(h.near(1U, 0U, 0U, 0U, 0U, 0U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && out.drive_action == DRIVE_ACTION_SOFT_STOP);
        assert(h.near(1U, 0U, 0U, 0U, 0U, 0U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY);
        assert(out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && std::fabs(out.distance_m + 0.30f) < 0.005f);
        assert(!h.m.Is_First_Green_Unlocked() && h.m.Get_Delivered_Green() == 0U);
    }

    // 3. Corral empty for 3 consecutive NEAR frames (block lost en route) -> aborts to BACK_OUT_SEPARATE without false credit.
    {
        Mission_Harness h(precheck_cfg);
        reach_drop_precheck(h);
        Struct_Mission_Output out{};
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(0U, 0U, 0U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
            out = h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE);
        assert(!out.gate_closed && !out.camera_near);
        assert(!h.m.Is_First_Green_Unlocked() && h.m.Get_Delivered_Green() == 0U);
    }

    // 4. Pre-push inspection timeout without 3 clean NEAR frames -> aborts safely to BACK_OUT_SEPARATE (never blind-pushes!).
    {
        Mission_Harness h(precheck_cfg);
        reach_drop_precheck(h);
        for (int k = 0; k < 25; ++k)
        {
            assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
            const auto out = h.tick(110U);
            if (h.m.Get_State() == MISSION_BACK_OUT_SEPARATE)
            {
                assert(!out.gate_closed && !out.camera_near);
                break;
            }
            assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && out.drive_action == DRIVE_ACTION_SOFT_STOP);
        }
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE);
    }

    // 5. Single-frame non-cyan excess glitch (e.g. outside orange grazing corral) resets push confirmation
    //    WITHOUT immediately opening the gate; 3 subsequent blocked frames still take closed-gate ESCAPE_RECOVERY.
    //    Meanwhile, 3 consecutive frames of genuine non-cyan excess DO open gate -> BACK_OUT_SEPARATE.
    {
        Mission_Harness h(precheck_cfg);
        reach_drop_precheck(h);
        // 2 clean frames, then 1 transient orange-graze excess frame -> must NOT push and must NOT open gate!
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        assert(h.tick(40U).drive_action == DRIVE_ACTION_SOFT_STOP);
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        assert(h.tick(40U).drive_action == DRIVE_ACTION_SOFT_STOP);
        assert(h.near(1U, 0U, 1U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && out.gate_closed && out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
        // Next clean frame cannot immediately push (Confirm_Count was reset to 0).
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && out.drive_action == DRIVE_ACTION_SOFT_STOP);
        // 3 consecutive front-blocked frames with valid green cargo -> closed-gate ESCAPE_RECOVERY!
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U, 0U, 0U));
            out = h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY);
        assert(out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && std::fabs(out.distance_m + 0.30f) < 0.005f);

        // Genuine 3 consecutive frames of non-cyan mixed cargo -> opens gate to BACK_OUT_SEPARATE.
        Mission_Harness h2(precheck_cfg);
        reach_drop_precheck(h2);
        for (int k = 0; k < 2; ++k)
        {
            assert(h2.near(1U, 0U, 1U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
            out = h2.tick(40U);
            assert(h2.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && out.gate_closed);
        }
        assert(h2.near(1U, 0U, 1U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        out = h2.tick(40U);
        assert(h2.m.Get_State() == MISSION_BACK_OUT_SEPARATE);
        assert(!out.gate_closed && !out.camera_near);
    }

    // 6. Flickering front conflict block (alternating clear/blocked with valid cargo) until drop_verify_timeout_ms
    //    MUST fall back to closed-gate ESCAPE_RECOVERY instead of opening the gate and dropping valid cargo!
    {
        Mission_Harness h(precheck_cfg);
        reach_drop_precheck(h);
        bool escaped_closed = false;
        for (int k = 0; k < 40; ++k)
        {
            const uint16_t flags = (k % 2 == 0) ? 0U : VIS_FLAG_DROP_PATH_CLEAR;
            assert(h.near(1U, 0U, 0U, 0U, 0U, flags));
            const auto out = h.tick(100U);
            if (h.m.Get_State() == MISSION_ESCAPE_RECOVERY)
            {
                assert(out.gate_closed && !out.camera_near);
                assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && std::fabs(out.distance_m + 0.30f) < 0.005f);
                escaped_closed = true;
                break;
            }
            assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && out.gate_closed);
        }
        assert(escaped_closed);
    }

    // 7. Even after seeing valid cargo + blocked path, a cyan frame arriving on the timeout tick (even in a
    //    same-tick UART drain followed by a clean frame) MUST still immediately open gate -> BACK_OUT_SEPARATE.
    {
        Mission_Harness h(precheck_cfg);
        reach_drop_precheck(h);
        assert(h.near(1U, 0U, 0U, 0U, 0U, 0U));
        assert(h.tick(100U).gate_closed);
        // Advance close to timeout with alternating clear/blocked frames, then inject cyan in same tick as timeout.
        for (int k = 0; k < 23; ++k)
        {
            const uint16_t flags = (k % 2 == 0) ? VIS_FLAG_DROP_PATH_CLEAR : 0U;
            assert(h.near(1U, 0U, 0U, 0U, 0U, flags));
            assert(h.tick(100U).gate_closed);
        }
        assert(h.near(1U, 0U, 0U, 1U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        assert(h.near(1U, 0U, 0U, 0U, 0U, 0U));
        const auto out = h.tick(150U);
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE);
        assert(!out.gate_closed && !out.camera_near);
    }
}

static void Test_Pre_Drop_Curved_Arc_Detour_And_Seamless_Handoff()
{
    constexpr float half_pi = 1.57079632679f;
    Struct_Mission_Config precheck_cfg{};
    precheck_cfg.drop_precheck_enabled = true;
    auto setup_drop_precheck = [&](Mission_Harness &h) {
        h.in.heading_rad = -half_pi; // Z1 launches South -> Red entry North (+pi/2)
        h.in.heading_valid = true;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);
        h.in.heading_rad = half_pi;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        const auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH);
        assert(out.gate_closed && out.camera_near);
    };

    // 1. Right-side front blocker (err = -300 mrad) -> closed-gate straight back -0.30 m -> turn LEFT (+65 deg)
    //    -> smooth forward curved arc (v=+0.20, omega=-0.71 curving back right) -> seamless handoff into
    //    APPROACH_HOME once arc >= 0.22 m & |home_err| <= 15 deg, with runway pull-back bias paused!
    {
        Mission_Harness h(precheck_cfg);
        setup_drop_precheck(h);
        Struct_Mission_Output out{};
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U, 0U, 0U, -300));
            out = h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY);
        assert(out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && std::fabs(out.distance_m + 0.30f) < 0.005f);

        // Straight reverse completes -> turns LEFT (+65 deg ~ +1.134 rad) away from right-side blocker.
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY && out.gate_closed);
        assert(out.drive_action == DRIVE_ACTION_START_TURN);
        assert(out.delta_yaw_rad > 1.05f && out.delta_yaw_rad < 1.25f);

        // Turn completes -> immediately starts smooth forward curved arc (v=+0.20, omega=-0.71, R~0.28 m).
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY && out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY);
        assert(std::fabs(out.linear_mps - 0.20f) < 0.005f);
        assert(std::fabs(out.angular_rad_s + 0.71f) < 0.005f);

        // Early in arc (0.10 m < 0.22 m): even if home appears centered, keep curving to gain lateral offset.
        h.in.forward_delta_m = 0.10f;
        h.in.yaw_delta_rad = -0.35f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 120U, -100));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY && out.gate_closed);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s < -0.40f);

        // Past arc min (0.24 m >= 0.22 m) with home visible at -120 mrad (~-6.9 deg): seamless handoff to APPROACH_HOME!
        h.in.forward_delta_m = 0.14f;
        h.in.yaw_delta_rad = -0.50f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 145U, -120));
        out = h.tick(40U);
        h.in.forward_delta_m = 0.0f;
        h.in.yaw_delta_rad = 0.0f;
        assert(h.m.Get_State() == MISSION_APPROACH_HOME && out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps > 0.05f);

        // Post-detour APPROACH_HOME pauses BMI088 runway pull-back bias (heading off by +45 deg, vis_err == 0 -> straight!).
        h.in.heading_rad = half_pi + 0.785398f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 100U, 0));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s == 0.0f && out.linear_mps > 0.14f);

        // Retry #2 (blocked again on same trip) -> flips to opposite side (RIGHT, negative delta_yaw, wider ~70 deg & 0.44 m arc).
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH);
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U, 0U, 0U, -300));
            out = h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY && out.gate_closed);
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(out.drive_action == DRIVE_ACTION_START_TURN && out.delta_yaw_rad < -1.15f);
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps > 0.10f && out.angular_rad_s > 0.40f);
    }

    // 2. Left-side front blocker (err = +300 mrad) -> turns RIGHT (-65 deg) -> forward arc curves LEFT (+0.71 rad/s),
    //    and opponent alert mid-arc immediately stops and returns closed-gate to FIND_HOME.
    {
        Mission_Harness h(precheck_cfg);
        setup_drop_precheck(h);
        Struct_Mission_Output out{};
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U, 0U, 0U, +300));
            out = h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY && out.gate_closed);
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(out.drive_action == DRIVE_ACTION_START_TURN && out.delta_yaw_rad < -1.05f);
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps > 0.10f && out.angular_rad_s > 0.45f);

        // Opponent alert during arc -> immediate emergency stop back to FIND_HOME with gate still closed.
        assert(h.far(TARGET_NONE, VIS_FLAG_OPPONENT_NEAR, 0U, 0));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_FIND_HOME && out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_EMERGENCY_STOP);
    }
}

static void Test_Drop_Backout_Residual_Repush_Reposition_And_Relocate()
{
    auto drive_approach_to_backout_sub2 = [](Mission_Harness &h) {
        // From APPROACH_TARGET (or SEARCH_TARGET), capture 1 green -> FIND_HOME -> APPROACH_HOME ->
        // closed-gate push -> open gate & -0.35 m backout -> stop at DROP_BACKOUT_VERIFY Sub_Phase 2.
        if (h.m.Get_State() == MISSION_SEARCH_TARGET)
        {
            h.approach_to_inspect_creep();
        }
        else
        {
            assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
            for (int k = 0; k < 25 && h.m.Get_State() == MISSION_APPROACH_TARGET; ++k)
            {
                assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
                h.tick(50U);
            }
            assert(h.m.Get_State() == MISSION_INSPECT_CORRAL);
        }
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U));
            h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && h.m.Is_Drop_Pushing());
        h.in.chassis_motion_done = true;
        assert(h.near(1U, 0U, 0U, 0U));
        h.tick(40U);
        h.in.chassis_motion_done = false;
        h.complete_drop_backout();
    };

    // 1. Front residual detected after push -> does NOT credit/unlock/turn-away, runs Way-B retry #1,
    //    and credits delivery cleanly once post-retry FAR frames confirm VIS_FLAG_DROP_CONFIRMED.
    {
        Mission_Harness h;
        h.launch_to_search();
        drive_approach_to_backout_sub2(h);

        Struct_Mission_Output out{};
        for (int k = 0; k < 3; ++k)
        {
            assert(h.far_split(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_HOME_VALID, 173U, +64, 144U, +2));
            out = h.tick(40U);
        }
        assert(!h.m.Is_First_Green_Unlocked() && h.m.Get_Delivered_Green() == 0U);
        assert(h.m.Get_Drop_Repush_Count() == 1U);
        assert(h.m.Get_State() == MISSION_APPROACH_TARGET && !out.gate_closed && !out.camera_near);

        // Retry #1 (Way B) pushes it cleanly inside -> 3 confirmed FAR frames unlock first green & turn 150 deg away.
        drive_approach_to_backout_sub2(h);
        for (int k = 0; k < 3; ++k)
        {
            assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_DROP_CONFIRMED, 144U, 0));
            out = h.tick(40U);
        }
        assert(h.m.Is_First_Green_Unlocked() && h.m.Get_Delivered_Green() == 1U);
        assert(h.m.Get_Drop_Repush_Count() == 0U);
        assert(out.drive_action == DRIVE_ACTION_START_TURN);
        assert(std::fabs(std::fabs(out.delta_yaw_rad) - 2.617994f) < 0.001f);
    }

    // 2. Full escalation: 2x Way-B retries fail -> 3rd retry captures, pulls back -0.15 m closed-gate,
    //    turns toward safe-zone center (-55 deg when block is at +64 mrad and home at +2 mrad),
    //    advances +0.13 m, re-aligns via FIND_HOME and pushes -> still residual -> 4th step grabs,
    //    pulls back -0.30 m closed-gate, turns away (+90 deg), enters BACK_OUT_SEPARATE (open gate,
    //    -0.18 m backout, +60 deg turn) -> SEARCH_TARGET with zero credited delivery.
    {
        Mission_Harness h;
        h.launch_to_search();
        drive_approach_to_backout_sub2(h);

        auto trigger_residual = [&](uint8_t expected_count) {
            for (int k = 0; k < 3; ++k)
            {
                assert(h.far_split(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_HOME_VALID,
                                   173U, +64, 144U, +2));
                h.tick(40U);
            }
            assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
            assert(h.m.Get_Drop_Repush_Count() == expected_count);
            assert(!h.m.Is_First_Green_Unlocked() && h.m.Get_Delivered_Green() == 0U);
        };

        // Failure #1 -> Way-B retry #1
        trigger_residual(1U);
        drive_approach_to_backout_sub2(h);
        // Failure #2 -> Way-B retry #2
        trigger_residual(2U);
        drive_approach_to_backout_sub2(h);
        // Failure #3 -> Reposition retry #3
        trigger_residual(3U);

        // Capture in APPROACH_TARGET -> INSPECT_CORRAL -> closed-gate confirmation launches reposition!
        for (int k = 0; k < 25 && h.m.Get_State() == MISSION_APPROACH_TARGET; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL);
        h.creep_to_inspect_closed();
        Struct_Mission_Output out{};
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U));
            out = h.tick(40U);
        }
        // Step 3a: straight closed-gate reverse -0.15 m
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY && out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && std::fabs(out.distance_m + 0.15f) < 0.001f);

        // Step 3b: turn toward safe-zone center (-55 deg CW, since home=+2 < target=+64 -> center is to the RIGHT)
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(out.drive_action == DRIVE_ACTION_START_TURN);
        assert(std::fabs(out.delta_yaw_rad + 0.959931f) < 0.001f);

        // Step 3c: closed-gate straight forward +0.13 m to shift off ramp corner
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(out.gate_closed && out.drive_action == DRIVE_ACTION_START_DISTANCE);
        assert(std::fabs(out.distance_m - 0.13f) < 0.001f);

        // Step 3d: returns to FIND_HOME turning back LEFT (+omega) toward safe zone, then pushes & backs out
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_FIND_HOME && out.gate_closed);
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s > 0.5f);

        // Complete the 3rd angled push -> still residual -> triggers Step 4 Relocate!
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        h.tick(40U);
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && h.m.Is_Drop_Pushing());
        h.in.chassis_motion_done = true;
        assert(h.near(1U, 0U, 0U, 0U));
        h.tick(40U);
        h.in.chassis_motion_done = false;
        h.complete_drop_backout();

        trigger_residual(4U);

        // Step 4: grab once -> closed-gate reverse -0.30 m -> turn +90 deg away from safe zone ->
        // BACK_OUT_SEPARATE opens gate, reverses -0.18 m, turns +60 deg -> SEARCH_TARGET.
        for (int k = 0; k < 25 && h.m.Get_State() == MISSION_APPROACH_TARGET; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL);
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U));
            out = h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY && out.gate_closed);
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && std::fabs(out.distance_m + 0.30f) < 0.001f);

        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(out.gate_closed && out.drive_action == DRIVE_ACTION_START_TURN);
        assert(std::fabs(out.delta_yaw_rad - 1.570796f) < 0.001f);

        // Finish 90 deg turn -> hands off to BACK_OUT_SEPARATE with gate OPEN!
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE && !out.gate_closed);
        assert(h.m.Get_Drop_Repush_Count() == 0U);

        // Wait gate open -> LEFT_BACKOUT (0.15 m CCW unhook + -0.11 m straight) -> turn +60 deg -> SEARCH_TARGET!
        h.in.gate_settled = false;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
        h.in.gate_settled = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < -0.15f && out.angular_rad_s > 0.30f);
        h.in.forward_delta_m = -0.155f;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.forward_delta_m = 0.0f;
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && std::fabs(out.distance_m + 0.105f) < 0.01f);

        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(out.drive_action == DRIVE_ACTION_START_TURN);
        assert(std::fabs(out.delta_yaw_rad - 1.047198f) < 0.001f);

        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
        assert(!h.m.Is_First_Green_Unlocked() && h.m.Get_Delivered_Green() == 0U);
    }

    // 3. Relocate grab encountering cyan in INSPECT_CORRAL aborts relocation cleanly and turns 150 deg away.
    {
        Mission_Harness h;
        h.launch_to_search();
        for (int attempt = 0; attempt < 4; ++attempt)
        {
            if (attempt < 3)
            {
                drive_approach_to_backout_sub2(h);
                for (int k = 0; k < 3; ++k)
                {
                    assert(h.far_split(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_HOME_VALID,
                                       173U, +64, 144U, +2));
                    h.tick(40U);
                }
            }
            if (attempt == 2)
            {
                // Complete Step 3 reposition + push to reach attempt 4 (relocate).
                for (int k = 0; k < 25 && h.m.Get_State() == MISSION_APPROACH_TARGET; ++k)
                {
                    assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
                    h.tick(50U);
                }
                h.creep_to_inspect_closed();
                for (int k = 0; k < 3; ++k) { assert(h.near(1U, 0U, 0U, 0U)); h.tick(40U); }
                for (int leg = 0; leg < 3; ++leg)
                {
                    h.in.chassis_motion_done = true;
                    assert(h.far(TARGET_NONE, 0U, 0U, 0));
                    h.tick(40U);
                    h.in.chassis_motion_done = false;
                }
                assert(h.m.Get_State() == MISSION_FIND_HOME);
                assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0)); h.tick(40U);
                assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 207U, 0)); h.tick(40U);
                assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && h.m.Is_Drop_Pushing());
                h.in.chassis_motion_done = true; assert(h.near(1U, 0U, 0U, 0U)); h.tick(40U); h.in.chassis_motion_done = false;
                h.complete_drop_backout();
                for (int k = 0; k < 3; ++k)
                {
                    assert(h.far_split(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_HOME_VALID,
                                       173U, +64, 144U, +2));
                    h.tick(40U);
                }
                break;
            }
        }
        assert(h.m.Get_Drop_Repush_Count() == 4U && h.m.Get_State() == MISSION_APPROACH_TARGET);
        for (int k = 0; k < 25 && h.m.Get_State() == MISSION_APPROACH_TARGET; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
            h.tick(50U);
        }
        h.creep_to_inspect_closed();
        assert(h.near(1U, 0U, 0U, 1U)); // Cyan rolled in during relocate grab!
        auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE && !out.gate_closed);
        assert(h.m.Get_Drop_Repush_Count() == 0U);
        // Backout (0.15 m CCW unhook + -0.11 m straight) -> turns 150 deg away from safe zone (+2.618 rad).
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < -0.15f && out.angular_rad_s > 0.30f);
        h.in.forward_delta_m = -0.155f;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.forward_delta_m = 0.0f;
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && std::fabs(out.distance_m + 0.105f) < 0.01f);
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(out.drive_action == DRIVE_ACTION_START_TURN);
        assert(std::fabs(out.delta_yaw_rad - 2.617994f) < 0.001f);
        assert(!h.m.Is_First_Green_Unlocked() && h.m.Get_Delivered_Green() == 0U);
    }
}

static void Test_Step_Telemetry_Codes_And_Progress()
{
    Mission_Harness h;
    h.in.gate_settled = false;
    h.tick(20U);
    assert(h.m.Get_Step_Code() == MISSION_STEP_PRE_WAIT_SERVO);

    h.in.gate_settled = true;
    h.tick(20U);
    assert(h.m.Get_Step_Code() == MISSION_STEP_PRE_WAIT_FAR_FRAME);

    const uint8_t gen = h.m.Get_Pre_Match_Settle_Gen();
    assert(gen >= 1U && gen <= 3U);
    assert(h.far(TARGET_NONE, static_cast<uint16_t>(gen << VIS_FLAG_PRE_MATCH_GEN_SHIFT), 0U, 0));
    h.tick(20U);
    assert(h.m.Get_Step_Code() == MISSION_STEP_PRE_WAIT_TEAM);

    assert(h.m.On_Set_Config({RESCUE_TEAM_RED, 1U, RESCUE_MODE_COMPETITION, 1U}));
    h.tick(20U);
    assert(h.m.Get_Step_Code() == MISSION_STEP_PRE_READY);

    // Launch -> crossing bumps
    h.in.button_pressed = true;
    h.tick(20U);
    h.in.button_pressed = false;
    assert(h.m.Get_State() == MISSION_LAUNCH_CROSS_BUMPS);
    assert(h.m.Get_Step_Code() == MISSION_STEP_LAUNCH_CROSSING && h.m.Get_Step_Progress() == 0U);

    // Finish bumps -> search scan
    h.in.chassis_motion_done = true;
    h.tick(20U);
    h.in.chassis_motion_done = false;
    assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
    assert(h.m.Get_Step_Code() == MISSION_STEP_SEARCH_SCAN);

    // See green target -> approach advance -> inspect creep -> inspect confirm
    assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 120U, 0));
    h.tick(40U);
    assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
    assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 140U, 0));
    h.tick(40U);
    assert(h.m.Get_Step_Code() == MISSION_STEP_APPROACH_ADVANCE);

    for (int k = 0; k < 25 && h.m.Get_State() == MISSION_APPROACH_TARGET; ++k)
    {
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
        h.tick(50U);
    }
    assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 0U);
    assert(h.m.Get_Step_Code() == MISSION_STEP_INSPECT_CREEP);

    h.in.chassis_motion_done = true;
    h.tick(40U);
    h.in.chassis_motion_done = false;
    assert(h.m.Get_Sub_Phase() == 1U && h.m.Get_Step_Code() == MISSION_STEP_INSPECT_WAIT_NEAR);

    assert(h.near(1U, 0U, 0U, 0U));
    h.tick(40U);
    assert(h.m.Get_Step_Code() == MISSION_STEP_INSPECT_CONFIRM && h.m.Get_Step_Progress() == 1U);
    assert(h.near(1U, 0U, 0U, 0U));
    h.tick(40U);
    assert(h.m.Get_Step_Code() == MISSION_STEP_INSPECT_CONFIRM && h.m.Get_Step_Progress() == 2U);
    assert(h.near(1U, 0U, 0U, 0U));
    h.tick(40U);
    assert(h.m.Get_State() == MISSION_FIND_HOME);

    // Arrive at home -> default directly enters DROP_PUSHING (Sub 2, camera lowered)
    assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 205U, 0));
    h.tick(40U);
    assert(h.m.Get_State() == MISSION_APPROACH_HOME);
    assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 205U, 0));
    h.tick(40U);
    assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && h.m.Get_Sub_Phase() == 2U);
    assert(h.m.Get_Step_Code() == MISSION_STEP_DROP_PUSHING);
    assert(h.m.Is_Gate_Closed_Cmd() && h.m.Is_Camera_Near_Cmd());

    // Vision stale hold reports HOLD_VISION_STALE cleanly
    h.tick(900U);
    assert(h.m.Get_Step_Code() == MISSION_STEP_HOLD_VISION_STALE);

    // Optional precheck step codes remain covered when drop_precheck_enabled=true.
    Struct_Mission_Config precheck_cfg{};
    precheck_cfg.drop_precheck_enabled = true;
    Mission_Harness hp(precheck_cfg);
    hp.launch_to_search();
    hp.approach_to_inspect_creep();
    hp.creep_to_inspect_closed();
    for (int k = 0; k < 3; ++k) { assert(hp.near(1U, 0U, 0U, 0U)); hp.tick(40U); }
    assert(hp.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 205U, 0));
    hp.tick(40U);
    assert(hp.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 205U, 0));
    hp.tick(40U);
    assert(hp.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && hp.m.Get_Sub_Phase() == 0U);
    assert(hp.near(1U, 0U, 0U, 0U, 0U, 0U, +120));
    hp.tick(40U);
    assert(hp.m.Get_Step_Code() == MISSION_STEP_DROP_PRECHECK_BLOCKED && hp.m.Get_Step_Progress() == 1U);
    assert(hp.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
    hp.tick(40U);
    assert(hp.m.Get_Step_Code() == MISSION_STEP_DROP_PRECHECK_VERIFY && hp.m.Get_Step_Progress() == 1U);
    for (int k = 0; k < 2; ++k)
    {
        assert(hp.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_DROP_PATH_CLEAR));
        hp.tick(40U);
    }
    assert(hp.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && hp.m.Get_Sub_Phase() == 2U);
    assert(hp.m.Get_Step_Code() == MISSION_STEP_DROP_PUSHING);
    assert(hp.m.Is_Gate_Closed_Cmd() && hp.m.Is_Camera_Near_Cmd());
}

static void Test_Arena_Run2_Batch1_Fixes()
{
    constexpr float kHalfPi = 1.5707963f;

    // 1. FIND_HOME reverse blind-spin fix: losing home during planned detour_left while raw home exited RIGHT
    //    (VIS_FLAG_HOME_RAW_RIGHT = 1, even when planned_err = +167 mrad or -62 mrad inside deadband)
    //    MUST immediately scan RIGHT (-0.95 rad/s) instead of spinning 300+ deg left!
    {
        Mission_Harness h;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k) { assert(h.near(1U, 0U, 0U, 0U)); h.tick(40U); }
        assert(h.m.Get_State() == MISSION_FIND_HOME);

        // Enter APPROACH_HOME with planned_err = +250 mrad (14.3 deg) and VIS_FLAG_HOME_RAW_RIGHT set.
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED | VIS_FLAG_HOME_RAW_RIGHT, 120U, +250));
        auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);

        // Rolling detour cone: 250 mrad (<= 0.32 rad) MUST roll forward (linear > 0) while curving!
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED | VIS_FLAG_HOME_RAW_RIGHT, 120U, +250));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps > 0.05f && out.angular_rad_s > 0.0f);

        // Close to drop line (y2 >= 198) at 250 mrad MUST still NOT trigger drop until |err| <= 0.18 rad!
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED | VIS_FLAG_HOME_RAW_RIGHT, 202U, +250));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);

        // Unplanned frame at 250 mrad MUST still stop and align in place (linear == 0).
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID, 120U, +250));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps == 0.0f);

        // Re-establish planned detour_left with raw home exiting right (-429 mrad -> RAW_RIGHT) and deadband planned_err = +55 mrad.
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED | VIS_FLAG_HOME_RAW_RIGHT, 120U, +55));
        h.tick(40U);

        // Blue zone disappears past right FOV edge -> hold 500 ms -> FIND_HOME scans RIGHT (-0.95 rad/s)!
        for (int k = 0; k < 15 && h.m.Get_State() == MISSION_APPROACH_HOME; ++k)
        {
            assert(h.far(TARGET_NONE, 0U, 0U, 0));
            h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s < -0.90f);
    }

    // 2. Fresh FIND_HOME uses shortest-angle Home_Entry_Heading_Rad prior when heading is valid.
    {
        Mission_Harness h;
        h.in.heading_valid = true;
        h.in.heading_rad = kHalfPi; // Z4 faces North (+90 deg); BLUE home entry is South (-90 deg).
        assert(h.m.On_Set_Config({RESCUE_TEAM_BLUE, 4U, RESCUE_MODE_COMPETITION, 1U}));
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 100U));
        h.in.button_pressed = true;
        h.tick(20U);
        h.in.button_pressed = false;
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(20U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);

        // Start_Zone == 4 (BLUE) scans LEFT (+0.95 rad/s) toward arena center instead of East wall!
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        auto out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s > 0.90f);

        // Grab 1 green block -> enter FIND_HOME facing -30 deg (South=-90 deg is 60 deg RIGHT -> -0.95 rad/s).
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        h.in.heading_rad = -0.5236f; // -30 deg
        for (int k = 0; k < 3; ++k) { assert(h.near(1U, 0U, 0U, 0U)); h.tick(40U); }
        assert(h.m.Get_State() == MISSION_FIND_HOME);
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s < -0.90f);
    }

    // 3. Start_Zone == 2 (RED) scans RIGHT (-0.95 rad/s) toward arena center.
    {
        Mission_Harness h;
        assert(h.m.On_Set_Config({RESCUE_TEAM_RED, 2U, RESCUE_MODE_COMPETITION, 1U}));
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.in.button_pressed = true;
        h.tick(20U);
        h.in.button_pressed = false;
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(20U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        const auto out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s < -0.90f);
    }

    // 4. INSPECT_CORRAL debounces 1-frame non-cyan excess, aborts after 3 consecutive excess frames,
    //    and BACK_OUT_SEPARATE backs out -0.26 m and turns 1.50 rad in a consistent direction (no ping-pong).
    {
        Mission_Harness h;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();

        // Single transient 2-green frame MUST NOT immediately abort INSPECT_CORRAL.
        assert(h.near(2U, 0U, 0U, 0U));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL);
        // Following with 3 clean 1-green frames confirms cargo normally!
        for (int k = 0; k < 3; ++k) { assert(h.near(1U, 0U, 0U, 0U)); h.tick(40U); }
        assert(h.m.Get_State() == MISSION_FIND_HOME);

        // Fresh harness (with C_SWEEP disabled): 3 consecutive 2-green frames abort to LEFT_BACKOUT
        // (0.15 m CCW unhook + -0.11 m straight, +1.50 rad) twice in same sign!
        Struct_Mission_Config no_sweep_cfg{};
        no_sweep_cfg.sweep_reject_threshold = 0U;
        Mission_Harness h2(no_sweep_cfg);
        h2.launch_to_search();
        float first_turn = 0.0f;
        float second_turn = 0.0f;
        for (int round = 0; round < 2; ++round)
        {
            h2.approach_to_inspect_creep();
            h2.creep_to_inspect_closed();
            for (int k = 0; k < 2; ++k)
            {
                assert(h2.near(2U, 0U, 0U, 0U));
                h2.tick(40U);
                assert(h2.m.Get_State() == MISSION_INSPECT_CORRAL);
            }
            assert(h2.near(2U, 0U, 0U, 0U));
            h2.tick(40U);
            assert(h2.m.Get_State() == MISSION_BACK_OUT_SEPARATE);

            assert(h2.far(TARGET_NONE, 0U, 0U, 0));
            auto out = h2.tick(40U);
            assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < -0.15f && out.angular_rad_s > 0.30f);
            h2.in.forward_delta_m = -0.155f;
            assert(h2.far(TARGET_NONE, 0U, 0U, 0));
            out = h2.tick(40U);
            h2.in.forward_delta_m = 0.0f;
            assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && std::fabs(out.distance_m + 0.105f) < 0.01f);

            h2.in.chassis_motion_done = true;
            assert(h2.far(TARGET_NONE, 0U, 0U, 0));
            out = h2.tick(40U);
            h2.in.chassis_motion_done = false;
            assert(out.drive_action == DRIVE_ACTION_START_TURN);
            assert(std::fabs(std::fabs(out.delta_yaw_rad) - 1.50f) < 0.001f);
            if (round == 0) { first_turn = out.delta_yaw_rad; }
            else { second_turn = out.delta_yaw_rad; }

            h2.in.chassis_motion_done = true;
            assert(h2.far(TARGET_NONE, 0U, 0U, 0));
            h2.tick(40U);
            h2.in.chassis_motion_done = false;
            assert(h2.m.Get_State() == MISSION_SEARCH_TARGET);
        }
        assert(first_turn * second_turn > 0.0f); // Same consistent sweep sign, never ping-ponging!
    }
}

static void Test_Batch2_Pitch_Cap_LowFps_And_Swallow_Jump_Guard()
{
    // 1. Distant block (y2 = 45) must NEVER lift pitch above calibrated FAR (1310 us).
    {
        Mission_Harness h;
        h.launch_to_search();
        for (int k = 0; k < 12; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 45U, 0));
            const auto out = h.tick(50U);
            assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
            assert(out.pitch_track_active && out.pitch_track_us == 1310U);
        }
    }

    // 2. Low-FPS vision (133 ms / frame = 7.5 FPS) must still track pitch down at >= 760 us/s
    //    and enter INSPECT_CORRAL in <= 5 frames (~0.66 s) instead of being outrun by the chassis.
    {
        Mission_Harness h;
        h.launch_to_search();
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
        auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
        bool entered = false;
        for (int k = 1; k <= 6; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
            out = h.tick(133U);
            if (h.m.Get_State() == MISSION_INSPECT_CORRAL)
            {
                assert(k <= 5);
                entered = true;
                break;
            }
        }
        assert(entered);
    }

    // 3. Gate-drop interlock sync: while Pitch_Track_Low_Zone is active and gate_settled==false,
    //    virtual pitch holds at 1145 us and does NOT trigger INSPECT_CORRAL prematurely.
    {
        Mission_Harness h;
        h.launch_to_search();
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
        h.tick(40U);
        h.in.gate_settled = false;
        for (int k = 0; k < 10; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
            const auto out = h.tick(50U);
            assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
            if (out.pitch_track_us < 1150U)
            {
                assert(out.pitch_track_us == 1145U);
            }
        }
        h.in.gate_settled = true;
        bool entered = false;
        for (int k = 0; k < 8; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
            h.tick(50U);
            if (h.m.Get_State() == MISSION_INSPECT_CORRAL)
            {
                entered = true;
                break;
            }
        }
        assert(entered);
    }

    // 4. Swallowed-block jump guard (reproduces Trip 2 93.8 s orange overrun):
    //    once locked in Pitch_Track_Low_Zone after seeing a close centered target (y2 >= 195),
    //    6 consecutive frames jumping to a distant target (y2 = 76) must stop & close gate into INSPECT Sub 1.
    {
        Mission_Harness h;
        h.launch_to_search();
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 210U, 0));
        h.tick(40U);
        // Push pitch below 1150 us while close centered target (y2 = 205 < 211) stays below capture threshold.
        for (int k = 0; k < 6; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 205U, 0));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
        assert(h.m.Get_Pitch_Track_Us() < 1150U);
        // Target vanishes under front bar and vision switches to a far second block (y2 = 76).
        for (int j = 0; j < 5; ++j)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 76U, -120));
            h.tick(50U);
            assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
        }
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 76U, -120));
        const auto out = h.tick(50U);
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL);
        assert(h.m.Get_Sub_Phase() == 1U);
        assert(out.gate_closed && out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);
    }
}

static void Test_Oblique_Drop_Alignment_And_Spin_Rate_Gate()
{
    constexpr float kHalfPi = 1.57079633f;
    // 1. High spin rate at ramp foot holds SOFT_STOP until settled, then enters DROP_OPEN_AND_PUSH when aligned.
    {
        Mission_Harness h;
        h.in.heading_valid = true;
        h.in.heading_rad = -kHalfPi; // Z1 launches South -> RED Home_Entry_Heading_Rad = +pi/2 (North)
        h.launch_to_search();
        // Capture green -> FIND_HOME -> APPROACH_HOME
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
        h.tick(40U);
        for (int k = 0; k < 25 && h.m.Get_State() != MISSION_INSPECT_CORRAL; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL);
        h.in.chassis_motion_done = true;
        h.tick(40U);
        h.in.chassis_motion_done = false;
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR));
            h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);

        // Straight aligned approach (+10 deg from North) builds proven rear clearance, then sweeps at -0.70 rad/s.
        h.in.heading_rad = kHalfPi + 0.17f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 120U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);
        h.in.forward_delta_m = 0.20f;
        h.in.yaw_rate_rad_s = -0.70f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 210U, -10));
        auto out = h.tick(40U);
        h.in.forward_delta_m = 0.0f;
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);
        assert(out.drive_action == DRIVE_ACTION_SOFT_STOP);

        // Once spin settles (|yaw_rate| <= 0.35 rad/s), cleanly enters direct lowered-head push!
        h.in.yaw_rate_rad_s = -0.12f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 210U, -10));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && h.m.Is_Drop_Pushing());
        assert(out.gate_closed && out.camera_near && out.drive_action == DRIVE_ACTION_START_DISTANCE);
    }

    // 1b. Default config disables 32 deg oblique realign: even at 64 deg oblique, robot pushes directly instead of
    //     burning match time in repeated back-out loops (regression for match_20261220_205244).
    {
        Mission_Harness h;
        h.in.heading_valid = true;
        h.in.heading_rad = -kHalfPi;
        h.launch_to_search();
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k) { assert(h.near(1U, 0U, 0U, 0U)); h.tick(40U); }
        h.in.heading_rad = kHalfPi - 1.11f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 120U, 0));
        h.tick(40U);
        h.in.forward_delta_m = 0.20f;
        h.in.yaw_rate_rad_s = 0.0f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 212U, -15));
        const auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH && h.m.Is_Drop_Pushing());
        assert(out.gate_closed && out.camera_near && out.drive_action == DRIVE_ACTION_START_DISTANCE);
    }

    // 2. When optional oblique realign is explicitly enabled (home_drop_max_realign_attempts = 2),
    //    64-deg arrival with proven rear clearance retreats closed-gate and turns back toward Home_Entry_Heading_Rad.
    {
        Struct_Mission_Config realign_cfg{};
        realign_cfg.home_drop_max_realign_attempts = 2U;
        Mission_Harness h(realign_cfg);
        h.in.heading_valid = true;
        h.in.heading_rad = -kHalfPi; // RED entry normal = +pi/2
        h.launch_to_search();
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
        h.tick(40U);
        for (int k = 0; k < 25 && h.m.Get_State() != MISSION_INSPECT_CORRAL; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID, 222U, 0));
            h.tick(50U);
        }
        h.in.chassis_motion_done = true;
        h.tick(40U);
        h.in.chassis_motion_done = false;
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR));
            h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);

        // Approach 64 deg RIGHT of normal (heading = pi/2 - 1.11 rad) with 0.20 m proven straight approach.
        h.in.heading_rad = kHalfPi - 1.11f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 120U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_HOME);
        h.in.forward_delta_m = 0.20f;
        h.in.yaw_rate_rad_s = 0.0f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 212U, -15));
        auto out = h.tick(40U);
        h.in.forward_delta_m = 0.0f;
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY);
        assert(out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_START_DISTANCE && out.distance_m <= -0.19f);
        // Complete straight reverse -> turns LEFT (+delta_yaw) back toward Home_Entry_Heading_Rad.
        h.in.chassis_motion_done = true;
        h.in.chassis_active = false;
        h.in.wheels_still = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(out.drive_action == DRIVE_ACTION_START_TURN && out.delta_yaw_rad >= 0.65f);
        // Complete turn -> returns cleanly to FIND_HOME with gate closed.
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_FIND_HOME && out.gate_closed);

        // Exhausting the 2-attempt budget (attempt #2 -> then #3) allows final push so mission never deadlocks.
        h.in.heading_rad = kHalfPi - 1.11f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 120U, 0));
        h.tick(40U);
        h.in.forward_delta_m = 0.20f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 212U, 0));
        out = h.tick(40U); // Attempt #2
        h.in.forward_delta_m = 0.0f;
        assert(h.m.Get_State() == MISSION_ESCAPE_RECOVERY);
        h.in.chassis_motion_done = true;
        h.tick(40U);
        h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_FIND_HOME);
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 120U, 0));
        h.tick(40U);
        h.in.forward_delta_m = 0.20f;
        assert(h.far(TARGET_NONE, VIS_FLAG_HOME_VALID | VIS_FLAG_HOME_PLANNED, 212U, 0));
        out = h.tick(40U); // Attempt #3 exceeds budget (2) -> enters DROP_OPEN_AND_PUSH
        assert(h.m.Get_State() == MISSION_DROP_OPEN_AND_PUSH);
    }
}

static void Test_Active_Cluster_Separation_DHook_LeftBackout_And_NoseLeft_CSweep()
{
    // 1. D_HOOK happy path: VIS_FLAG_TARGET_HOOK_NEEDED triggers early at y2=125 (snap_002633 hook mouth),
    //    runs Sub 0 creep (8 cm) -> Sub 2 CW seat (-0.21 rad) -> Sub 3 HOOK_PULL (v=-0.14, omega=-0.55)
    //    checking >= 400 ms + 2 fresh NEAR frames (legal + SWEEP_CLEAR) -> Sub 4 stop -> Sub 1 closed verify -> FIND_HOME.
    {
        Mission_Harness h;
        h.launch_to_search();
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_TARGET_HOOK_NEEDED, 160U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_TARGET);

        // Drive pitch tracking down to 1000 us while target sits at y2=190 (below normal 211 trigger, above 125 hook trigger).
        // Even if VIS_FLAG_TARGET_HOOK_NEEDED drops after entering low pitch zone (neighbor off-screen), hook mode stays latched!
        for (int k = 0; k < 25 && h.m.Get_State() == MISSION_APPROACH_TARGET; ++k)
        {
            const uint16_t fl = (k < 4)
                                    ? static_cast<uint16_t>(VIS_FLAG_TARGET_VALID | VIS_FLAG_TARGET_HOOK_NEEDED)
                                    : VIS_FLAG_TARGET_VALID;
            const uint16_t y2 = (k < 12) ? 190U : 130U; // 130 px >= hook_capture_bottom_y (125) and << 211!
            assert(h.far(TARGET_GREEN_MATERIAL, fl, y2, 0));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 0U);
        assert(h.m.Get_Step_Code() == MISSION_STEP_INSPECT_CREEP);
        assert(!h.m.Is_Gate_Closed_Cmd() && h.m.Is_Camera_Near_Cmd());

        // Complete Sub 0 creep -> enters Sub 2 HOOK_SEAT (-0.21 rad CW, gate still open, camera still near).
        h.in.chassis_motion_done = true;
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE));
        auto out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 2U);
        assert(h.m.Get_Step_Code() == MISSION_STEP_INSPECT_HOOK_SEAT);
        assert(!out.gate_closed && out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_START_TURN && std::fabs(out.delta_yaw_rad + 0.21f) < 0.01f);

        // Complete Sub 2 seat -> enters Sub 3 HOOK_PULL (v=-0.14, omega=-0.55 CW).
        h.in.chassis_motion_done = true;
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 3U);
        assert(h.m.Get_Step_Code() == MISSION_STEP_INSPECT_HOOK_PULL);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < -0.10f && out.angular_rad_s < -0.45f);

        // Frames BEFORE hook_pull_min_ms (400 ms) MUST NOT prematurely terminate pull even with SWEEP_CLEAR.
        for (int k = 0; k < 6; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR));
            out = h.tick(50U);
            assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 3U);
        }
        // Past 400 ms: right-side block still in sweep zone (SWEEP_CLEAR=0, Image 4) MUST keep pulling!
        for (int k = 0; k < 4; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE));
            out = h.tick(50U);
            assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 3U);
            assert(h.m.Get_Step_Progress() == 0U);
        }
        // 2 consecutive fresh NEAR frames with 1G + SWEEP_CLEAR -> enters Sub 4 HOOK_STOP (standstill before closing!).
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR));
        out = h.tick(50U);
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 3U);
        assert(h.m.Get_Step_Progress() == 1U);

        h.in.chassis_active = true;
        h.in.wheels_still = false;
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR));
        out = h.tick(50U);
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 4U);
        assert(h.m.Get_Step_Code() == MISSION_STEP_INSPECT_HOOK_STOP);
        assert(!out.gate_closed && out.camera_near && out.drive_action == DRIVE_ACTION_SOFT_STOP);

        // Once wheels come to standstill -> transitions to Sub 1, closes gate, 3 fresh frames -> FIND_HOME!
        h.in.chassis_active = false;
        h.in.wheels_still = true;
        assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR));
        out = h.tick(50U);
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 1U);
        assert(out.gate_closed && out.camera_near);
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(1U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_FIND_HOME);
    }

    // 2. Two consecutive non-cyan rejects escalate to open-gate right-offset nose-LEFT (+omega CCW) C_SWEEP:
    //    Sub 4 keeps gate OPEN, backs out -0.16 m -> turns CW -0.58 rad -> advances +0.18 m to right side of cluster
    //    -> Sub 5 open-gate nose-LEFT (+1.15 rad/s CCW, 1.40 rad) -> Sub 6 retreat -> Sub 7 standstill -> SEARCH (+omega).
    {
        Mission_Harness h;
        h.launch_to_search();

        // Reject #1 (D_HOOK pull timeout) -> LEFT_BACKOUT (Sub 0..3), NOT C_SWEEP yet.
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_TARGET_HOOK_NEEDED, 190U, 0));
        h.tick(40U);
        for (int k = 0; k < 25 && h.m.Get_State() == MISSION_APPROACH_TARGET; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_TARGET_HOOK_NEEDED, 190U, 0));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 0U);
        h.in.chassis_motion_done = true;
        h.tick(40U); // -> Sub 2
        h.tick(40U); // -> Sub 3 HOOK_PULL
        h.in.chassis_motion_done = false;
        assert(h.m.Get_Sub_Phase() == 3U);
        for (int k = 0; k < 35 && h.m.Get_State() == MISSION_INSPECT_CORRAL; ++k)
        {
            assert(h.near(2U, 0U, 0U, 0U, 0U, 0U)); // Still 2 blocks in corral -> pull times out at 1500 ms
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE && h.m.Get_Sub_Phase() == 0U);
        assert(!h.m.Is_Gate_Closed_Cmd());
        // Complete LEFT_BACKOUT -> SEARCH_TARGET
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        auto out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < 0.0f && out.angular_rad_s > 0.0f);
        h.in.forward_delta_m = -0.16f;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U);
        h.in.forward_delta_m = 0.0f;
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U); // -> turn
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U); // -> SEARCH_TARGET
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);

        // Reject #2 (non-cyan excess in Sub 1) -> escalates to open-gate right-offset C_SWEEP (Sub 4 -> 5 -> 6 -> 7)!
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k)
        {
            assert(h.near(2U, 0U, 0U, 0U));
            out = h.tick(40U);
        }
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE && h.m.Get_Sub_Phase() == 4U);
        assert(h.m.Get_Step_Code() == MISSION_STEP_SEPARATE_SWEEP_CLOSE && h.m.Get_Step_Progress() == 0U);
        assert(!out.gate_closed && !out.camera_near); // Gate MUST stay OPEN (never closes for C_SWEEP)!

        // Sub 4 Stage 0 (gate settled open) -> Stage 1 backout (-0.16 m)
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(h.m.Get_Sub_Phase() == 4U && h.m.Get_Step_Progress() == 1U);
        assert(!out.gate_closed && out.drive_action == DRIVE_ACTION_START_DISTANCE && out.distance_m < -0.12f);

        // Sub 4 Stage 1 backout done -> Stage 3 CW turn right (-0.58 rad)
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_Sub_Phase() == 4U && h.m.Get_Step_Progress() == 3U);
        assert(!out.gate_closed && out.drive_action == DRIVE_ACTION_START_TURN && out.delta_yaw_rad < -0.50f);

        // Sub 4 Stage 3 CW turn done -> Stage 4 advance (+0.18 m to right side of cluster)
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_Sub_Phase() == 4U && h.m.Get_Step_Progress() == 4U);
        assert(!out.gate_closed && out.drive_action == DRIVE_ACTION_START_DISTANCE && out.distance_m > 0.14f);

        // Sub 4 Stage 4 advance done -> Sub 5 open-gate nose-LEFT (+omega CCW) sweep!
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_Sub_Phase() == 5U && h.m.Get_Step_Code() == MISSION_STEP_SEPARATE_SWEEP_TURN);
        assert(!out.gate_closed && !out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps > 0.0f && out.angular_rad_s >= 1.05f);

        // Accumulate >= 1.40 rad CCW turn -> Sub 6 SWEEP_RETREAT (gate stays open).
        h.in.yaw_delta_rad = 0.50f;
        for (int k = 0; k < 3; ++k)
        {
            assert(h.far(TARGET_NONE, 0U, 0U, 0));
            out = h.tick(40U);
        }
        h.in.yaw_delta_rad = 0.0f;
        assert(h.m.Get_Sub_Phase() == 6U && h.m.Get_Step_Code() == MISSION_STEP_SEPARATE_SWEEP_RETREAT);
        assert(!out.gate_closed && !out.camera_near);

        // Sub 6 starts retreat (v < 0, omega < 0 CW back toward scattered blocks).
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.linear_mps < -0.10f && out.angular_rad_s < -0.25f);

        // Complete 0.18 m retreat -> Sub 7 standstill -> SEARCH_TARGET scanning LEFT (+omega).
        h.in.forward_delta_m = -0.19f;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.forward_delta_m = 0.0f;
        assert(h.m.Get_Sub_Phase() == 7U && h.m.Get_Step_Code() == MISSION_STEP_SEPARATE_SWEEP_STANDSTILL);
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET && !out.gate_closed);

        // Cyan in corral MUST NEVER escalate to C_SWEEP even past cooldown and >= 2 rejects!
        h.tick(7500U); // advance past 7000 ms cooldown (vision stale briefly, then re-feed)
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U);
        for (int r = 0; r < 2; ++r)
        {
            h.approach_to_inspect_creep();
            h.creep_to_inspect_closed();
            assert(h.near(0U, 0U, 0U, 1U)); // Cyan!
            out = h.tick(40U);
            assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE && h.m.Get_Sub_Phase() == 0U && !out.gate_closed);
            assert(h.far(TARGET_NONE, 0U, 0U, 0));
            h.tick(40U);
            h.in.forward_delta_m = -0.16f;
            assert(h.far(TARGET_NONE, 0U, 0U, 0));
            h.tick(40U);
            h.in.forward_delta_m = 0.0f;
            h.in.chassis_motion_done = true;
            assert(h.far(TARGET_NONE, 0U, 0U, 0));
            h.tick(40U);
            assert(h.far(TARGET_NONE, 0U, 0U, 0));
            h.tick(40U);
            h.in.chassis_motion_done = false;
            assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
        }
    }

    // 3. D_HOOK Sub 3 pull timeout after >= 10 cm CW reverse skips redundant Sub 4 backout/CW turn
    //    and advances directly (+0.18 m) to the right side of the cluster before open-gate nose-LEFT sweep;
    //    stale vision mid-C_SWEEP safely returns to SEARCH_TARGET with gate open.
    {
        Mission_Harness h;
        h.launch_to_search();

        // Reject #1 (Sub 1 excess) -> LEFT_BACKOUT
        h.approach_to_inspect_creep();
        h.creep_to_inspect_closed();
        for (int k = 0; k < 3; ++k) { assert(h.near(2U, 0U, 0U, 0U)); h.tick(40U); }
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE && h.m.Get_Sub_Phase() == 0U);
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U);
        h.in.forward_delta_m = -0.16f;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U);
        h.in.forward_delta_m = 0.0f;
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U);
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);

        // Reject #2 via D_HOOK Sub 3 pull timeout with >= 0.15 m reverse travel -> Sub 4 skips Stage 1..3 -> Stage 4 advance!
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_TARGET_HOOK_NEEDED, 190U, 0));
        h.tick(40U);
        for (int k = 0; k < 25 && h.m.Get_State() == MISSION_APPROACH_TARGET; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_TARGET_HOOK_NEEDED, 190U, 0));
            h.tick(50U);
        }
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 0U);
        h.in.chassis_motion_done = true;
        h.tick(40U); // -> Sub 2
        h.tick(40U); // -> Sub 3 HOOK_PULL
        h.in.chassis_motion_done = false;
        h.in.forward_delta_m = -0.007f; // ~21 cm over 30 ticks
        for (int k = 0; k < 35 && h.m.Get_State() == MISSION_INSPECT_CORRAL; ++k)
        {
            assert(h.near(0U, 0U, 0U, 0U, 0U, VIS_FLAG_CORRAL_SAFE | VIS_FLAG_SWEEP_CLEAR));
            h.tick(50U);
        }
        h.in.forward_delta_m = 0.0f;
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE && h.m.Get_Sub_Phase() == 4U);
        // Gate settled open -> skips Stage 1/2/3 straight to Stage 4 (+0.18 m advance)!
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        auto out = h.tick(40U);
        assert(h.m.Get_Sub_Phase() == 4U && h.m.Get_Step_Progress() == 4U);
        assert(!out.gate_closed && out.drive_action == DRIVE_ACTION_START_DISTANCE && out.distance_m > 0.14f);
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        h.in.chassis_motion_done = false;
        assert(h.m.Get_Sub_Phase() == 5U && !out.gate_closed);
        // Vision goes stale mid-C_SWEEP -> recovers with fresh frame -> returns to SEARCH_TARGET with gate open!
        out = h.tick(900U);
        assert(h.m.Get_Step_Code() == MISSION_STEP_HOLD_VISION_STALE);
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET && !out.gate_closed);
    }

    // 4. Regression (013411 14s-70s): Z3 default search is CW (-omega), but after a CCW (+1.50 rad) SEPARATE_TURN,
    //    SEARCH_TARGET MUST continue scanning CCW (+omega) instead of unwinding back into the same rejected cluster!
    //    Also verify D_HOOK mode encountering swallowed_jump_to_far keeps gate OPEN and enters Sub 2 HOOK_SEAT.
    {
        Mission_Harness h;
        h.launch_to_search(RESCUE_TEAM_RED, 3U); // Z3: initial post-launch search scans CW (-omega)
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        auto out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s < -1.0f);

        // Enter APPROACH in D_HOOK mode, drop into Pitch_Track_Low_Zone with close target y2=210, then jump to y2=95 for 6 frames.
        assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_TARGET_HOOK_NEEDED, 210U, 0));
        h.tick(40U);
        assert(h.m.Get_State() == MISSION_APPROACH_TARGET);
        h.in.gate_settled = false; // Simulate gate lowering 2100 -> 1928 us so pitch holds at 1145 us
        for (int k = 0; k < 6; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_TARGET_HOOK_NEEDED, 210U, 0));
            h.tick(50U);
        }
        h.in.gate_settled = true;
        for (int k = 0; k < 6 && h.m.Get_State() == MISSION_APPROACH_TARGET; ++k)
        {
            assert(h.far(TARGET_GREEN_MATERIAL, VIS_FLAG_TARGET_VALID | VIS_FLAG_TARGET_HOOK_NEEDED, 95U, 0));
            out = h.tick(50U);
        }
        // MUST enter D_HOOK Sub 2 (HOOK_SEAT) with gate OPEN, NOT blind-close Sub 1!
        assert(h.m.Get_State() == MISSION_INSPECT_CORRAL && h.m.Get_Sub_Phase() == 2U);
        assert(h.m.Get_Step_Code() == MISSION_STEP_INSPECT_HOOK_SEAT);
        assert(!out.gate_closed && out.camera_near);
        assert(out.drive_action == DRIVE_ACTION_START_TURN && std::fabs(out.delta_yaw_rad + 0.21f) < 0.01f);

        // Cyan in Sub 2 immediately aborts to LEFT_BACKOUT -> CCW SEPARATE_TURN (+1.50 rad) -> SEARCH_TARGET.
        assert(h.near(1U, 0U, 0U, 1U));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_BACK_OUT_SEPARATE && h.m.Get_Sub_Phase() == 0U && !out.gate_closed);
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U); // -> Sub 1 unhook arc
        h.in.forward_delta_m = -0.16f;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U); // -> straight back
        h.in.forward_delta_m = 0.0f;
        h.in.chassis_motion_done = true;
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U); // -> Sub 3 SEPARATE_TURN (+1.50 rad CCW)
        assert(out.drive_action == DRIVE_ACTION_START_TURN && out.delta_yaw_rad > 1.0f);
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        h.tick(40U); // -> SEARCH_TARGET
        h.in.chassis_motion_done = false;
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);

        // First scan tick in SEARCH_TARGET MUST continue CCW (+omega), NOT reverse CW back into Z3 default!
        assert(h.far(TARGET_NONE, 0U, 0U, 0));
        out = h.tick(40U);
        assert(h.m.Get_State() == MISSION_SEARCH_TARGET);
        assert(out.drive_action == DRIVE_ACTION_VELOCITY && out.angular_rad_s > 1.0f);
    }
}

int main()
{
    Test_Freshness_Nonconsecutive_Replay_Wrap_And_Restart();
    Test_Vision_Restart_Evidence();
    Test_Bench_Exit_Requires_Settled_Servos();
    Test_Dynamic_Pitch_Tracking_Deadband_And_Lost_Hold();
    Test_Full_First_Green_Delivery_And_PA15_Reset();
    Test_Cyan_Backout_Waits_For_Gate_Open_Before_Reversing();
    Test_Stale_Vision_Uart_Fault_And_Reverse_Standstill_Interlocks();
    Test_Closed_Gate_Find_Home_Turn_Speed_And_Escape_Returns_Find_Home();
    Test_Launch_Bump_Resume_And_Drop_Push_Stall_Finishes_Delivery();
    Test_Home_Runway_Alignment_With_BMI088_Heading();
    Test_Pre_Push_Near_Inspection_Corral_And_Front_Cyan_Guards();
    Test_Pre_Drop_Curved_Arc_Detour_And_Seamless_Handoff();
    Test_Drop_Backout_Residual_Repush_Reposition_And_Relocate();
    Test_Step_Telemetry_Codes_And_Progress();
    Test_Arena_Run2_Batch1_Fixes();
    Test_Batch2_Pitch_Cap_LowFps_And_Swallow_Jump_Guard();
    Test_Oblique_Drop_Alignment_And_Spin_Rate_Gate();
    Test_Active_Cluster_Separation_DHook_LeftBackout_And_NoseLeft_CSweep();
    std::puts("PASS: rescue mission replay/restart, pitch track & batch2 guards, oblique-drop alignment gate, D_HOOK/LEFT_BACKOUT/nose-left C_SWEEP, delivery, pre-push near inspection, curved detour arc, post-drop residual repush/reposition/relocate, backout gate-wait, stale/UART/stall interlocks, PA15 reset, find-home escape, bump resume, wiggle escape, BMI088 home alignment, step telemetry, arena run2 batch1 fixes");
    return 0;
}
