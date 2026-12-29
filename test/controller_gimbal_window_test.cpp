// Field-of-regard limit for the pitch-only gimbal with a body-relative MISSION window
// (AdvancedHybridController::set_gimbal_window).
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_gimbal_window_test.cpp -o /tmp/cgt && /tmp/cgt
#include "../src/advanced_hybrid_controller.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
    void require(bool condition, const char *message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    constexpr double DEG = M_PI / 180.0;
    const double HALF_V = std::atan((960.0 / 1536.0) * std::tan(36.0 * DEG));   // 24.41 deg

    AdvancedHybridController controller(bool with_window)
    {
        AdvancedHybridController c(5.0, 5.0, 20.0, 65.0, HALF_V,
                                   36.0 * DEG, 0.65, 12.0, true,
                                   0.0, 3.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_gimbal(true);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(2.0, 4.0, 12.0);                       // K_fwd 2, K_az 4
        c.set_terminal_arrival(1.4, 35.0);                            // arrival laws on, as in flight
        if (with_window) {
            c.set_gimbal_window(20.0, 0.5);                            // a 20 deg window (the bound is 32 - los_el)
        }
        return c;
    }

    struct Step {
        double dz;            // m, target height above the vehicle (horizontal distance 30 m)
        double v_fwd;         // m/s, own closing speed
        double boresight;     // rad, measured camera elevation (NaN = none)
    };

    // The observer's output as handed while it is inactive but a scale-free range is in hand
    // (the node has a range only once the observer is active; the range-keyed laws - the arrival
    // envelope here - are the same code).
    LesoInput range_in_hand()
    {
        LesoInput leso;
        leso.range_valid = true;
        return leso;
    }

    // One guidance tick; the vehicle is level and already flies at the commanded climb rate,
    // so a_z is zero and the forward tilt is shaped by the axial channel alone.
    std::vector<double> tick(AdvancedHybridController &c, const Step &s, double t)
    {
        const Eigen::Vector3d relative(30.0, 0.0, s.dz);
        const double elevation = std::atan2(s.dz, 30.0);
        const double vz = std::min(std::max(s.dz * 1.5, 0.0), 20.0);
        return c.compute_control(Eigen::Matrix3d::Identity(), 0.0, 0.0, relative, elevation, t, s.v_fwd, vz, 0.0,
                                 Eigen::Vector3d::Zero(), s.boresight, range_in_hand());
    }

    void run(AdvancedHybridController &c, const Step &s, int ticks)
    {
        for (int i = 0; i < ticks; ++i) {
            tick(c, s, i * 0.01);
        }
    }
}

int main()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double keep = 0.5 * HALF_V;

    // ---- 1. the limit is off by default and a zero window leaves everything unchanged --------
    {
        const Step low{3.0, 25.0, nan};
        auto off = controller(false);
        auto zero = controller(true);
        zero.set_gimbal_window(0.0, 0.5);
        run(off, low, 120);
        run(zero, low, 120);
        const auto a = tick(off, low, 1.2), b = tick(zero, low, 1.2);
        for (int i = 0; i < 4; ++i) {
            require(a[i] == b[i], "a zero window must not change the command");
        }
        require(off.last_debug_.for_excess == 0.0, "no excess without a window");
    }

    // ---- 2. braking toward a low target: nose-up demand is cut to the window bound -----------
    // Target 3 m above at 30 m (elevation 5.71 deg), closing at 25 m/s: a_fwd = 2*(20-25+1.5)
    // = -7 m/s^2 asks for a 35.5 deg nose-up tilt (there is no static nose-up cap since
    // 2026-12-14, so without the window this is the reference as it comes). With the
    // camera bound 20 deg above the nose the target may sit at most `keep` below the boresight:
    // tf >= 20 - 5.71 - 12.21 = +2.08 deg, i.e. slightly nose-DOWN.
    {
        const Step low{3.0, 25.0, nan};
        const double elevation = std::atan2(3.0, 30.0);
        const double tf_lo = 20.0 * DEG - elevation - keep;
        require(tf_lo > 0.0, "test geometry: the bound must force nose-down");

        auto off = controller(false);
        run(off, low, 150);
        require(std::abs(off.last_debug_.a_fwd + 7.0) < 1e-6, "test geometry: a_fwd must be -7 m/s^2");
        require(std::abs(off.last_debug_.tilt_fwd_raw + std::atan2(7.0, 9.81)) < 1e-3,
                "test geometry: the raw demand is a 35.5 deg nose-up tilt");
        require(off.last_debug_.tilt_fwd < -30.0 * DEG, "without the window the reference is hard nose-up");

        auto on = controller(true);
        run(on, low, 150);
        require(std::abs(on.last_debug_.tilt_fwd_raw + std::atan2(7.0, 9.81)) < 1e-3,
                "the raw demand is unchanged by the window");
        require(std::abs(on.last_debug_.a_fwd + 7.0) < 1e-6, "the axial command itself is untouched");
        require(std::abs(on.last_debug_.tilt_fwd - tf_lo) < 1e-3,
                "with the window the reference is the window bound");
        const auto cmd = tick(on, low, 1.5);
        require(cmd[2] >= 0.0, "level vehicle: the pitch-rate command must not be nose-up");
        require(cmd[0] > 9.8, "vertical thrust is preserved");
    }

    // ---- 3. a target high enough: the window never binds --------------------------------------
    // Target 15 m above (26.57 deg), closing at 23 m/s: a_fwd = -3 m/s^2 asks 17.0 deg nose-up,
    // inside the bound 20 - 26.57 - 12.21 = -18.6 deg: bit-identical to the window-free controller.
    {
        const Step high{15.0, 23.0, nan};
        auto off = controller(false);
        auto on = controller(true);
        run(off, high, 150);
        run(on, high, 150);
        require(std::abs(off.last_debug_.tilt_fwd_raw + std::atan2(3.0, 9.81)) < 1e-3,
                "test geometry: 17 deg nose-up demand");
        const auto a = tick(off, high, 1.5), b = tick(on, high, 1.5);
        for (int i = 0; i < 4; ++i) {
            require(a[i] == b[i], "an open window must not change the command");
        }
        require(on.last_debug_.tilt_fwd < 0.0, "the nose-up reference is kept");
    }

    // ---- 4. diagnostic: how far the target is below the keep zone of the MEASURED boresight ----
    // The limit above is open loop (it trusts the attitude estimate), so the node needs to see
    // the real shortfall: level vehicle, camera on the bound (20 deg), target at 5.71 deg ->
    // 14.29 - 12.21 = 2.08 deg below the keep zone.
    {
        const double elevation = std::atan2(3.0, 30.0);
        const double excess = (20.0 * DEG - elevation) - keep;
        auto on = controller(true);
        run(on, Step{3.0, 20.0, 20.0 * DEG}, 20);
        require(std::abs(on.last_debug_.for_excess - excess) < 1e-9, "excess = boresight - los - keep");

        // a tracked target, a missing camera measurement and a disabled window report nothing
        auto tracked = controller(true);
        run(tracked, Step{3.0, 20.0, elevation + 0.5 * keep}, 20);
        require(tracked.last_debug_.for_excess == 0.0, "no excess inside the keep zone");
        auto blind = controller(true);
        run(blind, Step{3.0, 20.0, nan}, 20);
        require(blind.last_debug_.for_excess == 0.0, "no boresight, no measurement");
        auto off = controller(false);
        run(off, Step{3.0, 20.0, 20.0 * DEG}, 20);
        require(off.last_debug_.for_excess == 0.0, "no window, no diagnostic");
    }

    // ---- 5. heading-rate limit: a bearing error cannot outrun the tracker ---------------------
    // Level vehicle, target ahead but 5 deg right of the boresight, 30 m away: the heading
    // P-law asks K_yaw * 5 deg = 0.436 rad/s of yaw; the pitch-only camera would sweep the
    // target across the image at that rate. With the limit the command is capped and nothing
    // else changes.
    {
        auto call = [](AdvancedHybridController &c) {
            return c.compute_control(Eigen::Matrix3d::Identity(), 0.0, 5.0 * DEG,
                                     Eigen::Vector3d(30.0, 0.0, 10.0), std::atan2(10.0, 30.0), 0.0, 20.0, 15.0, 0.0,
                                     Eigen::Vector3d::Zero(), std::atan2(10.0, 30.0), range_in_hand());
        };
        auto free_c = controller(false);
        const auto a = call(free_c);
        require(std::abs(a[3] - 5.0 * 5.0 * DEG) < 1e-9, "test geometry: yaw command = K_yaw * bearing error");
        auto limited = controller(false);
        limited.set_max_yaw_rate(0.15);
        const auto b = call(limited);
        require(std::abs(b[3] - 0.15) < 1e-12, "yaw command is capped at the heading-rate limit");
        require(b[0] == a[0] && b[1] == a[1] && b[2] == a[2], "the limit touches only the yaw command");
        limited.set_max_yaw_rate(0.0);
        const auto c = call(limited);
        require(c[3] == a[3], "0 restores the plain body-rate clamp");
    }

    std::printf("controller_gimbal_window_test: ALL PASS\n");
    return 0;
}
