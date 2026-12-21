#include "3_Robot/Drive/chassis_drive.h"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

static constexpr Struct_Chassis_Config Default_Config{
    0.0261f, // wheel_radius_m (58mm * 0.90 / 2)
    0.22f,   // track_width_m
    5.236f,  // max_wheel_rad_s (50 rpm)
    6.283f,  // wheel_ramp_rad_s2 (60 rpm/s)
    0.9f,    // torque_limit_nm
    0.78f,   // stall_torque_ratio
    0.35f,   // stall_speed_rad_s
    600U,    // stall_duration_ms
};

static void Test_Twist_Signs_And_Curvature_Scaling()
{
    Class_Chassis_Drive chassis(Default_Config, 40.0f, 40.0f);
    std::array<float, 2> angle{};
    std::array<float, 2> speed{};

    // Positive omega (CCW / left turn): right wheel must turn forward faster than left wheel.
    assert(chassis.Set_Velocity(0.05f, 0.8f, speed, 0));
    for (uint32_t ms = 1; ms <= 1500; ++ms)
    {
        const auto torque = chassis.Update(angle, speed, 0.0f, 0.0f, ms);
        for (unsigned i = 0; i < 2; ++i)
        {
            angle[i] += speed[i] * 0.001f;
            speed[i] += 40.0f * torque[i] * 0.001f;
        }
    }
    assert(speed[0] > speed[1]);
    assert(chassis.Get_Angular_Speed_Rad_S(speed) > 0.5f);

    // Overspeed twist should scale both wheels proportionally while respecting max_wheel_rad_s.
    assert(chassis.Set_Velocity(1.0f, 5.0f, speed, 1501));
    for (uint32_t ms = 1502; ms <= 3000; ++ms)
    {
        const auto torque = chassis.Update(angle, speed, 0.0f, 0.0f, ms);
        for (unsigned i = 0; i < 2; ++i)
        {
            angle[i] += speed[i] * 0.001f;
            speed[i] += 40.0f * torque[i] * 0.001f;
        }
    }
    assert(std::fabs(speed[0]) <= Default_Config.max_wheel_rad_s + 0.1f);
    assert(std::fabs(speed[1]) <= Default_Config.max_wheel_rad_s + 0.1f);
    assert(speed[0] > speed[1]);
}

static void Test_Signed_Forward_And_Reverse_Distance()
{
    // Forward 0.55 m (speed-bump crossing)
    {
        Class_Chassis_Drive chassis(Default_Config, 40.0f, 40.0f);
        std::array<float, 2> angle{};
        std::array<float, 2> speed{};
        float heading = 0.0f;
        assert(chassis.Start_Distance(0.55f, 0.12f, angle, speed, heading, 0));
        for (uint32_t ms = 1; ms < 12000 && chassis.Is_Active(); ++ms)
        {
            const auto torque = chassis.Update(angle, speed, heading, 0.0f, ms);
            for (unsigned i = 0; i < 2; ++i)
            {
                angle[i] += speed[i] * 0.001f;
                speed[i] += 40.0f * torque[i] * 0.001f;
            }
        }
        assert(!chassis.Is_Active());
        assert(chassis.Is_Motion_Done());
        assert(std::fabs(chassis.Get_Travelled_M() - 0.55f) < 0.03f);
    }

    // Reverse -0.25 m (post-drop backout) with left-drift heading correction check
    {
        Class_Chassis_Drive chassis(Default_Config, 40.0f, 40.0f);
        std::array<float, 2> angle{10.0f, -4.0f};
        std::array<float, 2> speed{};
        float heading = 0.2f;
        assert(chassis.Start_Distance(-0.25f, 0.10f, angle, speed, heading, 100));
        // Left heading drift (+0.05 rad) must make right wheel reverse faster (more negative torque) than left.
        const auto steer_check = chassis.Update(angle, speed, heading + 0.05f, 0.0f, 101);
        assert(steer_check[0] < steer_check[1]);

        for (uint32_t ms = 102; ms < 10000 && chassis.Is_Active(); ++ms)
        {
            const auto torque = chassis.Update(angle, speed, heading, 0.0f, ms);
            for (unsigned i = 0; i < 2; ++i)
            {
                angle[i] += speed[i] * 0.001f;
                speed[i] += 40.0f * torque[i] * 0.001f;
            }
        }
        assert(!chassis.Is_Active());
        assert(chassis.Is_Motion_Done());
        assert(std::fabs(chassis.Get_Travelled_M() - (-0.25f)) < 0.03f);
    }
}

static void Test_Closed_Loop_Turn_Left_And_Right()
{
    for (float delta_yaw : {1.5707963f, -0.7853981f})
    {
        Class_Chassis_Drive chassis(Default_Config, 40.0f, 40.0f);
        std::array<float, 2> angle{};
        std::array<float, 2> speed{};
        float heading = 0.5f;
        float yaw_rate = 0.0f;
        assert(chassis.Start_Turn(delta_yaw, 1.0f, speed, heading, 0));
        for (uint32_t ms = 1; ms < 8000 && chassis.Is_Active(); ++ms)
        {
            const auto torque = chassis.Update(angle, speed, heading, yaw_rate, ms);
            for (unsigned i = 0; i < 2; ++i)
            {
                angle[i] += speed[i] * 0.001f;
                speed[i] += 40.0f * torque[i] * 0.001f;
            }
            yaw_rate = chassis.Get_Angular_Speed_Rad_S(speed);
            heading += yaw_rate * 0.001f;
        }
        assert(!chassis.Is_Active());
        assert(chassis.Is_Motion_Done());
        assert(std::fabs((heading - 0.5f) - delta_yaw) < 0.05f);
    }
}

static void Test_Stall_Detection_And_Nan_Safety()
{
    Class_Chassis_Drive chassis(Default_Config, 40.0f, 40.0f);
    const std::array<float, 2> zero{};
    assert(chassis.Set_Velocity(0.10f, 0.0f, zero, 0));
    bool triggered = false;
    for (uint32_t ms = 1; ms <= 1500; ++ms)
    {
        chassis.Update(zero, zero, 0.0f, 0.0f, ms);
        if (chassis.Is_Stalled())
        {
            // Must trigger around stall_duration_ms after ramp crosses stall cmd threshold, well under 1.5 s.
            assert(ms >= Default_Config.stall_duration_ms);
            triggered = true;
            break;
        }
    }
    assert(triggered);
    // Repeated Set_Velocity while already in CHASSIS_MODE_VELOCITY must preserve the stall latch.
    assert(chassis.Set_Velocity(0.10f, 0.0f, zero, 1501));
    assert(chassis.Is_Stalled());
    // Request_Stop() must clear a latched stall even after a mode has already settled to IDLE.
    chassis.Request_Stop(1502);
    assert(!chassis.Is_Stalled());
    chassis.Emergency_Stop();

    // Stall latched during CHASSIS_MODE_DISTANCE must NOT leak into IDLE->Request_Stop() or CHASSIS_MODE_VELOCITY.
    {
        Class_Chassis_Drive leak_chk(Default_Config, 40.0f, 40.0f);
        std::array<float, 2> ang{};
        std::array<float, 2> spd{};
        assert(leak_chk.Start_Distance(0.30f, 0.15f, ang, spd, 0.0f, 0U, 8000U));
        uint32_t t_end = 1U;
        for (; t_end <= 1500U && !leak_chk.Is_Stalled(); ++t_end)
        {
            leak_chk.Update(ang, zero, 0.0f, 0.0f, t_end);
        }
        assert(leak_chk.Is_Stalled());
        // Complete the distance move after un-stalling -> internal Request_Stop() clears latched stall automatically.
        for (; t_end < 8000U && leak_chk.Is_Active(); ++t_end)
        {
            const auto tq = leak_chk.Update(ang, spd, 0.0f, 0.0f, t_end);
            for (unsigned i = 0; i < 2; ++i)
            {
                ang[i] += spd[i] * 0.001f;
                spd[i] += 40.0f * tq[i] * 0.001f;
            }
        }
        assert(leak_chk.Is_Motion_Done() && !leak_chk.Is_Active() && !leak_chk.Is_Stalled());

        // Switching directly from stalled DISTANCE to CHASSIS_MODE_VELOCITY must also clear stall via Prepare_Active_Mode().
        assert(leak_chk.Start_Distance(0.30f, 0.15f, ang, zero, 0.0f, t_end + 1U, 8000U));
        uint32_t t2 = t_end + 2U;
        for (; t2 < t_end + 2000U && !leak_chk.Is_Stalled(); ++t2)
        {
            leak_chk.Update(ang, zero, 0.0f, 0.0f, t2);
        }
        assert(leak_chk.Is_Stalled());
        assert(leak_chk.Set_Velocity(0.0f, 0.6f, zero, t2 + 1U));
        assert(!leak_chk.Is_Stalled());
    }

    chassis.Clear_Stall();
    assert(!chassis.Is_Stalled());

    // NaN sensor input must immediately emergency-stop with zero torque.
    const float nan_v = std::numeric_limits<float>::quiet_NaN();
    assert(!chassis.Set_Velocity(nan_v, 0.0f, zero, 2000));
    const auto safe_torque = chassis.Update(zero, zero, nan_v, 0.0f, 2001);
    assert(!chassis.Is_Active());
    assert(safe_torque[0] == 0.0f && safe_torque[1] == 0.0f);
    // Mode switch from active reverse DISTANCE directly to TURN must re-seed from measured speed
    // and never retain old negative wheel targets from the prior reverse.
    Class_Chassis_Drive switch_chassis(Default_Config, 40.0f, 40.0f);
    std::array<float, 2> angle{};
    std::array<float, 2> rev_speed{};
    assert(switch_chassis.Start_Distance(-0.20f, 0.10f, angle, rev_speed, 0.0f, 0));
    for (uint32_t ms = 1; ms <= 250; ++ms)
    {
        const auto tq = switch_chassis.Update(angle, rev_speed, 0.0f, 0.0f, ms);
        for (unsigned i = 0; i < 2; ++i)
        {
            angle[i] += rev_speed[i] * 0.001f;
            rev_speed[i] += 40.0f * tq[i] * 0.001f;
        }
    }
    assert(rev_speed[0] < -0.5f && rev_speed[1] < -0.5f);
    // Switch to left turn (+yaw) from standstill speeds: right wheel torque must be positive immediately.
    assert(switch_chassis.Start_Turn(0.5f, 0.7f, zero, 0.0f, 251, 4000));
    const auto turn_tq = switch_chassis.Update(angle, zero, 0.0f, 0.0f, 252);
    assert(turn_tq[0] > 0.0f && turn_tq[1] < 0.0f);
}

static void Test_Velocity_Imu_Yaw_Rate_PI_Tracks_Under_Slip()
{
    Struct_Chassis_Config fast_cfg = Default_Config;
    fast_cfg.max_wheel_rad_s = 7.854f; // 75 rpm
    fast_cfg.wheel_ramp_rad_s2 = 15.708f;

    // 1. Simulate 50% tracked skid slip (actual yaw_rate = 0.5 * kinematic wheel angular speed):
    //    IMU PI loop must boost differential wheel speed until true yaw_rate converges to 0.95 rad/s.
    Class_Chassis_Drive chassis(fast_cfg, 40.0f, 40.0f);
    std::array<float, 2> angle{};
    std::array<float, 2> speed{};
    float yaw_rate = 0.0f;
    assert(chassis.Set_Velocity(0.0f, 0.95f, speed, 0));
    for (uint32_t ms = 1; ms <= 2000; ++ms)
    {
        const auto torque = chassis.Update(angle, speed, 0.0f, yaw_rate, ms, false);
        for (unsigned i = 0; i < 2; ++i)
        {
            angle[i] += speed[i] * 0.001f;
            speed[i] += 40.0f * torque[i] * 0.001f;
        }
        yaw_rate = 0.50f * chassis.Get_Angular_Speed_Rad_S(speed);
    }
    assert(std::fabs(yaw_rate - 0.95f) < 0.08f);
    assert(chassis.Get_Angular_Speed_Rad_S(speed) > 1.5f);

    // 2. Reversing turn direction resets integral cleanly and tracks -0.95 rad/s under 50% slip.
    assert(chassis.Set_Velocity(0.0f, -0.95f, speed, 2001));
    for (uint32_t ms = 2002; ms <= 4500; ++ms)
    {
        const auto torque = chassis.Update(angle, speed, 0.0f, yaw_rate, ms, false);
        for (unsigned i = 0; i < 2; ++i)
        {
            angle[i] += speed[i] * 0.001f;
            speed[i] += 40.0f * torque[i] * 0.001f;
        }
        yaw_rate = 0.50f * chassis.Get_Angular_Speed_Rad_S(speed);
    }
    assert(std::fabs(yaw_rate - (-0.95f)) < 0.08f);

    // 3. Zero velocity command must hold still despite small gyro bias (never creep).
    assert(chassis.Set_Velocity(0.0f, 0.0f, speed, 4501));
    for (uint32_t ms = 4502; ms <= 6000; ++ms)
    {
        const auto torque = chassis.Update(angle, speed, 0.0f, 0.02f, ms, false);
        for (unsigned i = 0; i < 2; ++i)
        {
            angle[i] += speed[i] * 0.001f;
            speed[i] += 40.0f * torque[i] * 0.001f;
        }
    }
    assert(std::fabs(speed[0]) < 0.05f && std::fabs(speed[1]) < 0.05f);

    // 4. Manual remote mode (remote_velocity=true) with chassis lifted off ground (yaw_rate == 0)
    //    must stay lightly damped without integral runaway to max_wheel_rad_s.
    Class_Chassis_Drive remote_chassis(fast_cfg, 40.0f, 40.0f);
    std::array<float, 2> r_angle{};
    std::array<float, 2> r_speed{};
    assert(remote_chassis.Set_Velocity(0.0f, 0.40f, r_speed, 0));
    for (uint32_t ms = 1; ms <= 2000; ++ms)
    {
        const auto torque = remote_chassis.Update(r_angle, r_speed, 0.0f, 0.0f, ms, true);
        for (unsigned i = 0; i < 2; ++i)
        {
            r_angle[i] += r_speed[i] * 0.001f;
            r_speed[i] += 40.0f * torque[i] * 0.001f;
        }
    }
    assert(remote_chassis.Get_Angular_Speed_Rad_S(r_speed) < 0.60f);
}

static void Test_Ramp_Anti_Windup_And_Distance_Heading_Authority()
{
    Struct_Chassis_Config fast_cfg = Default_Config;
    fast_cfg.max_wheel_rad_s = 7.854f; // 75 rpm
    fast_cfg.wheel_ramp_rad_s2 = 15.708f;

    // 1. Real arena floor where imu_w ≈ 1.08 * wheel_w: ramp-phase anti-windup must suppress startup
    //    overshoot (< 1.06 rad/s for cmd=0.95) and negative integral trim must settle to 0.95 rad/s.
    {
        Class_Chassis_Drive chassis(fast_cfg, 40.0f, 40.0f);
        std::array<float, 2> angle{};
        std::array<float, 2> speed{};
        float yaw_rate = 0.0f;
        float peak_yaw_rate = 0.0f;
        assert(chassis.Set_Velocity(0.0f, 0.95f, speed, 0U));
        for (uint32_t ms = 1U; ms <= 2000U; ++ms)
        {
            const auto torque = chassis.Update(angle, speed, 0.0f, yaw_rate, ms, false);
            for (unsigned i = 0; i < 2; ++i)
            {
                angle[i] += speed[i] * 0.001f;
                speed[i] += 40.0f * torque[i] * 0.001f;
            }
            yaw_rate = 1.08f * chassis.Get_Angular_Speed_Rad_S(speed);
            if (yaw_rate > peak_yaw_rate)
            {
                peak_yaw_rate = yaw_rate;
            }
        }
        assert(peak_yaw_rate < 1.06f);
        assert(std::fabs(yaw_rate - 0.95f) < 0.03f);
    }

    // 2. Asymmetric purple-ramp lateral yaw disturbance during 0.40 m drop push (CHASSIS_MODE_DISTANCE):
    //    widened corr_limit (1.8 rad/s -> +/-427 mrad/s) holds heading well below 0.60 rad abort limit.
    {
        Class_Chassis_Drive chassis(fast_cfg, 40.0f, 40.0f);
        std::array<float, 2> angle{};
        std::array<float, 2> speed{};
        float heading = 0.0f;
        float yaw_rate = 0.0f;
        float max_abs_heading = 0.0f;
        assert(chassis.Start_Distance(0.40f, 0.165f, angle, speed, heading, 0U, 8000U));
        for (uint32_t ms = 1U; ms < 8000U && chassis.Is_Active(); ++ms)
        {
            const auto torque = chassis.Update(angle, speed, heading, yaw_rate, ms, false);
            for (unsigned i = 0; i < 2; ++i)
            {
                angle[i] += speed[i] * 0.001f;
                speed[i] += 40.0f * torque[i] * 0.001f;
            }
            // Inject -0.32 rad/s external rightward slip disturbance while climbing ramp (exceeds old 0.214 limit).
            const float dist_rad_s = (ms >= 400U && ms <= 1800U) ? -0.32f : 0.0f;
            yaw_rate = chassis.Get_Angular_Speed_Rad_S(speed) + dist_rad_s;
            heading += yaw_rate * 0.001f;
            if (std::fabs(heading) > max_abs_heading)
            {
                max_abs_heading = std::fabs(heading);
            }
        }
        assert(chassis.Is_Motion_Done() && !chassis.Is_Motion_Aborted());
        assert(max_abs_heading < 0.30f);
    }

    // 3. Stage-1 speed-up profile (110 rpm max wheel, 220 rpm/s ramp): startup turn at 1.35 rad/s stays
    //    well-damped (< 1.46 rad/s peak) and 0.23 m/s ramp push holds heading under lateral disturbance.
    {
        Struct_Chassis_Config stage1_cfg = Default_Config;
        stage1_cfg.max_wheel_rad_s = 11.519f;    // 110 rpm (~0.301 m/s)
        stage1_cfg.wheel_ramp_rad_s2 = 23.038f;  // 220 rpm/s (~0.60 m/s^2)

        Class_Chassis_Drive chassis(stage1_cfg, 40.0f, 40.0f);
        std::array<float, 2> angle{};
        std::array<float, 2> speed{};
        float yaw_rate = 0.0f;
        float peak_yaw_rate = 0.0f;
        assert(chassis.Set_Velocity(0.0f, 1.35f, speed, 0U));
        for (uint32_t ms = 1U; ms <= 2000U; ++ms)
        {
            const auto torque = chassis.Update(angle, speed, 0.0f, yaw_rate, ms, false);
            for (unsigned i = 0; i < 2; ++i)
            {
                angle[i] += speed[i] * 0.001f;
                speed[i] += 40.0f * torque[i] * 0.001f;
            }
            yaw_rate = 1.08f * chassis.Get_Angular_Speed_Rad_S(speed);
            if (yaw_rate > peak_yaw_rate)
            {
                peak_yaw_rate = yaw_rate;
            }
        }
        assert(peak_yaw_rate < 1.46f);
        assert(std::fabs(yaw_rate - 1.35f) < 0.04f);

        Class_Chassis_Drive push_chassis(stage1_cfg, 40.0f, 40.0f);
        angle = {};
        speed = {};
        float heading = 0.0f;
        yaw_rate = 0.0f;
        float max_abs_heading = 0.0f;
        assert(push_chassis.Start_Distance(0.40f, 0.23f, angle, speed, heading, 0U, 8000U));
        for (uint32_t ms = 1U; ms < 8000U && push_chassis.Is_Active(); ++ms)
        {
            const auto torque = push_chassis.Update(angle, speed, heading, yaw_rate, ms, false);
            for (unsigned i = 0; i < 2; ++i)
            {
                angle[i] += speed[i] * 0.001f;
                speed[i] += 40.0f * torque[i] * 0.001f;
            }
            const float dist_rad_s = (ms >= 300U && ms <= 1400U) ? -0.32f : 0.0f;
            yaw_rate = push_chassis.Get_Angular_Speed_Rad_S(speed) + dist_rad_s;
            heading += yaw_rate * 0.001f;
            if (std::fabs(heading) > max_abs_heading)
            {
                max_abs_heading = std::fabs(heading);
            }
        }
        assert(push_chassis.Is_Motion_Done() && !push_chassis.Is_Motion_Aborted());
        assert(max_abs_heading < 0.30f);
    }
}

int main()
{
    Test_Twist_Signs_And_Curvature_Scaling();
    Test_Signed_Forward_And_Reverse_Distance();
    Test_Closed_Loop_Turn_Left_And_Right();
    Test_Stall_Detection_And_Nan_Safety();
    Test_Velocity_Imu_Yaw_Rate_PI_Tracks_Under_Slip();
    Test_Ramp_Anti_Windup_And_Distance_Heading_Authority();
    std::puts("PASS: chassis twist, IMU yaw-rate PI under slip & anti-windup, signed distance ramp authority, closed-loop turn, stall detection, mode-switch reset, NaN guards");
}
