// Unit tests of the ground-launch boost (AdvancedHybridController,
// src/advanced_hybrid_controller.h): the craft sits on the launcher's latch in the attitude it
// was mounted in, so while it is held nothing of the guidance is followed, the attitude is held
// as a whole (the rotation back to the launch attitude, whatever the camera boresight) and the
// thrust is a fixed thrust-to-weight along the body axis, the same at any launch inclination.
// The exits by speed and by timeout pinned here are the FALLBACK for a detector that does not
// fire (2026-12-03): the designed exit is the latch release seen in the accelerometer, pinned by
// controller_launch_release_test.cpp. These tests pass no accelerometer reading (the controller's
// default: detector off), so only the fallback runs. It is the only boost since 2026-12-04 (the
// unheld one for a tray the craft merely lies on is gone, with controller_thrust_test.cpp's
// checks of it); the bit-for-bit regression of the untouched guidance is
// controller_rail_exit_test.cpp.
//
// Build and run (one line):
//   g++ -std=c++17 -O2 -Wall -Wextra -Wno-unused-parameter -Werror -I/usr/include/eigen3 test/controller_launch_hold_test.cpp -o /tmp/launch_hold && /tmp/launch_hold
#include "../src/advanced_hybrid_controller.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <vector>

namespace
{
    int checks = 0;

    void require(bool condition, const char* message)
    {
        ++checks;
        if (!condition)
            throw std::runtime_error(message);
    }

    constexpr double G = 9.81;
    constexpr double kDeg = M_PI / 180.0;

    AdvancedHybridController controller_with(double k_att, double k_yaw)
    {
        const double half_v = std::atan((960.0 / 1536.0) * std::tan(36.0 * M_PI / 180.0));
        AdvancedHybridController c(k_att, k_yaw, 20.0, 65.0, half_v,
                                   36.0 * M_PI / 180.0, 0.65, 12.0, true,
                                   0.0, 3.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_gimbal(true);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(2.0, 4.0, 12.0);
        return c;
    }

    // The launch attitude: the craft mounted nose-down by `nose_down_deg` (the AirSim tray:
    // 44 deg), i.e. its thrust axis tilted that far from vertical toward +x.
    Eigen::Matrix3d mounted(double nose_down_deg)
    {
        return Eigen::AngleAxisd(nose_down_deg * kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix();
    }

    struct State {
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        double az_bore = 0.0;            // measured camera boresight azimuth (world)
        double los_az_err = 0.0;
        double dz = 0.0;                 // target height over the craft, 30 m ahead
        double t = 0.0;
        double v_z = 0.0;
        Eigen::Vector3d v_own = Eigen::Vector3d::Zero();
        double yaw_ff = 0.0;
        double los_rate = 0.0;
    };

    // One control tick: [thrust, wx, wy, wz]; the target 30 m ahead at height dz. The observer
    // is active, with its scale-free range in hand as the node hands it once it is.
    std::vector<double> tick(AdvancedHybridController& c, const State& s)
    {
        const Eigen::Vector3d relative(30.0, 0.0, s.dz);
        const double elevation = std::atan2(s.dz, 30.0);
        LesoInput leso;
        leso.active = true;
        leso.range_valid = true;
        leso.yaw_rate_ff = s.yaw_ff;
        return c.compute_control(s.R, s.az_bore, s.los_az_err, relative, elevation, s.t, 0.0, s.v_z, s.los_rate,
                                 Eigen::Vector3d::Zero(), elevation, leso, s.v_own);
    }

    double rate(const std::vector<double>& cmd)
    {
        return std::hypot(cmd[1], std::hypot(cmd[2], cmd[3]));
    }

    // The controller of controller_thrust_test.cpp (K_att 5, K_yaw 5, max body rate 3 rad/s).
    AdvancedHybridController controller() { return controller_with(5.0, 5.0); }

    // A ground launch of thrust_g, fallback exit speed exit_speed, timeout max_duration.
    void set_launch(AdvancedHybridController& c, double exit_speed = 3.0, double thrust_g = 2.0,
                    double max_duration = 3.0)
    {
        c.set_launch_boost(thrust_g, exit_speed, max_duration);
        c.begin_ground_launch();
    }
}

int run()
{
    // ---- 1. at the launch attitude nothing moves, whatever the inclination ------------------
    // Level, 15, 30, 44 (the AirSim tray), 60 and 80 deg: the first command of the boost asks
    // for no rotation, and the boost is still on after it.
    for (double deg : {0.0, 15.0, 30.0, 44.0, 60.0, 80.0}) {
        State s; s.R = mounted(deg); s.dz = 10.0; s.los_az_err = 0.2;
        auto hold = controller(); set_launch(hold);
        const auto h = tick(hold, s);
        char msg[160];
        std::snprintf(msg, sizeof msg, "boost at a %.0f deg launch attitude: no rotation asked (%.3f rad/s)", deg, rate(h));
        require(rate(h) < 1e-9, msg);
        std::snprintf(msg, sizeof msg, "boost at %.0f deg is still on after the first tick", deg);
        require(hold.launch_boost_active(), msg);
    }
    // The first command asks for no yaw although the target is 0.2 rad beside the boresight and
    // the LESO yaw lock feeds 0.3 rad/s: the heading is where it was. And the camera boresight
    // plays no part: wherever it points to, nothing moves at the launch attitude.
    {
        State s; s.los_az_err = 0.2; s.yaw_ff = 0.3; s.dz = 10.0;
        auto c = controller(); set_launch(c);
        const auto h = tick(c, s);
        require(std::abs(h[3]) < 1e-9, "boost: the LOS azimuth is not chased and the yaw lock is not followed");
        State a = s; a.az_bore = 2.3; a.los_az_err = 0.4; a.yaw_ff = 0.9;
        auto anywhere = controller(); set_launch(anywhere);
        require(rate(tick(anywhere, a)) < 1e-9, "boost: the camera boresight does not enter the hold");
    }
    // A lateral demand of the bearing-rate law during the hold asks for no roll (the 12-06-28
    // launch sweep: the body banked +-60 deg during a launch pitch-over and walked the target out
    // of the FOV): mounted 44 deg nose-down, the target 30 m ahead and 10 m below, a bearing rate
    // of 0.5 rad/s, the observer inactive as in the launch quarantine (no scale-free range).
    {
        const Eigen::Vector3d below(30.0, 0.0, -10.0);
        const double el = std::atan2(-10.0, 30.0);
        auto lateral = [&](AdvancedHybridController& c) {
            return c.compute_control(mounted(44.0), 0.0, 0.0, below, el, 0.0, 10.0, 0.0, 0.5,
                                     Eigen::Vector3d::Zero(), el);
        };
        auto free_c = controller();
        require(std::abs(lateral(free_c)[1]) > 0.3,
                "reference for the test: the lateral PN demand rolls the controller without a launch");
        auto held = controller(); set_launch(held);
        const auto h = lateral(held);
        require(std::abs(h[1]) < 1e-9 && std::abs(h[2]) < 1e-9 && std::abs(h[3]) < 1e-9,
                "boost: a lateral PN demand during the hold asks for no rotation at all");
        require(std::abs(h[0] - 2.0 * G) < 1e-9, "boost: ...and the thrust is thrust_g along the body axis");
    }

    // ---- 2. the boost's thrust is along the body axis, the same at any inclination ------------
    // A co-altitude target (the guidance asks no more than hover thrust): the boost asks exactly
    // 2 g of thrust-to-weight at every launch attitude.
    for (double deg : {0.0, 15.0, 30.0, 44.0, 60.0}) {
        State s; s.R = mounted(deg);
        auto hold = controller(); set_launch(hold);
        const auto h = tick(hold, s);
        char msg[160];
        std::snprintf(msg, sizeof msg, "boost at %.0f deg on a co-altitude target: thrust %.3f, expected 2 g = %.3f", deg, h[0], 2.0 * G);
        require(std::abs(h[0] - 2.0 * G) < 1e-9, msg);
        auto plain = controller();
        const auto p = tick(plain, s);
        require(p[0] <= 2.0 * G + 1e-9, "reference for the test: without the boost the co-altitude target asks no more than 2 g");
    }
    // Whatever the guidance asks: a target 10 m up has the guidance ask more than 2 g, and the
    // boost still asks exactly 2 g - it is the boost's thrust, not a floor under the guidance's
    // demand. (Following the demand along a tilted launch axis was the first version: 25 m/s^2 of
    // vertical demand at 44 deg is 4.9 g along the axis for over a second, and the craft reached
    // the balloon 1.3 s early, climbing 13 m/s, 0.65-0.71 m beside it, in 3 of 4 AirSim flights.)
    for (double deg : {0.0, 44.0}) {
        State s; s.R = mounted(deg); s.dz = 10.0;
        auto plain = controller();
        const auto p = tick(plain, s);
        require(p[0] > 2.0 * G, "reference for the test: the climb to a target 10 m up asks more than 2 g");
        auto hold = controller(); set_launch(hold);
        const auto h = tick(hold, s);
        char msg[160];
        std::snprintf(msg, sizeof msg, "boost at %.0f deg, target 10 m up: thrust %.3f, expected 2 g = %.3f (the guidance alone asks %.3f)", deg, h[0], 2.0 * G, p[0]);
        require(std::abs(h[0] - 2.0 * G) < 1e-9, msg);
        // The guidance's thrust is back once the boost ends: a boost that ends on its first tick
        // (the fallback exit speed is already built) gives the guidance's thrust, to the digit.
        s.v_z = 4.0;
        auto flying = controller(); set_launch(flying);
        const auto f = tick(flying, s);
        auto plain_flying = controller();
        const auto pf = tick(plain_flying, s);
        require(!flying.launch_boost_active() && std::abs(f[0] - pf[0]) < 1e-12,
                "boost: the guidance's thrust is back once the boost ends");
    }
    // A nearly horizontal launch attitude (80 deg): the throttle law divides by a cosine that is
    // floored there (the body up axis' world-z component at least max(cos(max_tilt + 0.2), 0.25),
    // which is the 0.25 with the 65 deg cap of this controller). The thrust must be expressed
    // with the same floored cosine, or the craft would get less than 2 g: a target 10 m below
    // (the guidance alone asks the 2 m/s^2 throttle minimum).
    {
        State s; s.R = mounted(80.0); s.dz = -10.0;
        auto plain = controller();
        const auto p = tick(plain, s);
        require(p[0] < 2.0 * G, "reference for the test: the descent to a target 10 m below asks less than 2 g");
        auto c = controller(); set_launch(c);
        const auto h = tick(c, s);
        char msg[160];
        std::snprintf(msg, sizeof msg, "boost at 80 deg, target 10 m below: thrust %.3f, expected 2 g = %.3f (guidance alone %.3f)", h[0], 2.0 * G, p[0]);
        require(std::abs(h[0] - 2.0 * G) < 1e-9, msg);
        require(rate(h) < 1e-9, "boost at 80 deg: no rotation asked");
    }
    // The thrust is 2 g along the body axis wherever the body actually is, not only at the
    // launch attitude: the throttle law divides by the CURRENT cosine, so must the boost. Mounted
    // 44 deg, the body 20 / 60 / 80 deg off on the next tick (a co-altitude target): exactly 2 g,
    // and the rate command points back toward the launch attitude.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_launch(c);
        tick(c, s);
        for (double body : {20.0, 60.0, 80.0}) {
            s.t += 0.01; s.R = mounted(body);
            const auto h = tick(c, s);
            char msg[160];
            std::snprintf(msg, sizeof msg, "boost, launch 44 deg, body at %.0f deg: thrust %.4f, expected 2 g = %.3f", body, h[0], 2.0 * G);
            require(std::abs(h[0] - 2.0 * G) < 1e-9, msg);
            std::snprintf(msg, sizeof msg, "boost, launch 44 deg, body at %.0f deg: the rate command points back toward the launch attitude (wy = %.3f)", body, h[2]);
            require((body < 44.0 && h[2] > 0.0) || (body > 44.0 && h[2] < 0.0), msg);
        }
        require(c.launch_boost_active(), "boost: still on while the body is off its launch attitude");
    }
    // Through the hold the guidance keeps computing behind the boost (its vertical demand is
    // the cascade's) but nothing of it reaches the attitude reference: at every tick of a 1 s
    // hold on a target 10 m up the reference is the launch attitude's tilt and the vertical
    // command the boost's.
    {
        State s; s.R = mounted(44.0); s.dz = 10.0;
        auto c = controller(); set_launch(c);
        for (int k = 0; k < 100; ++k) {
            s.t = 0.01 * k;
            tick(c, s);
            char msg[200];
            std::snprintf(msg, sizeof msg, "hold tick %d: attitude reference %.6f, expected the launch attitude's %.6f", k,
                          c.last_debug_.tilt_fwd, 44.0 * kDeg);
            require(std::abs(c.last_debug_.tilt_fwd - 44.0 * kDeg) < 1e-9, msg);
            std::snprintf(msg, sizeof msg, "hold tick %d: vertical command %.4f, expected thrust_g's %.4f (the cascade behind asks %.2f)", k,
                          c.last_debug_.a_z_final, 2.0 * G * std::cos(44.0 * kDeg) - G, c.last_debug_.a_z);
            require(std::abs(c.last_debug_.a_z_final - (2.0 * G * std::cos(44.0 * kDeg) - G)) < 1e-9 &&
                    std::abs(c.last_debug_.a_z - c.last_debug_.a_z_final) > 5.0, msg);
        }
        require(c.launch_boost_active(), "boost: 1 s into the hold, still on (nothing has shown the craft free)");
    }
    // Another thrust, another value.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_launch(c, 3.0, 2.5);
        require(std::abs(tick(c, s)[0] - 2.5 * G) < 1e-9, "the thrust follows launch.thrust_g");
    }

    // ---- 3. a disturbance of the attitude is corrected back toward the launch attitude -------
    // Mounted 44 deg nose-down, the body 4 deg short of it on the next tick: the command is the
    // rate law's, toward the launch attitude (K_att x 4 deg nose-down, nothing else).
    {
        State s; s.R = mounted(44.0); s.dz = 10.0; s.los_az_err = 0.2;
        auto c = controller(); set_launch(c);
        require(rate(tick(c, s)) < 1e-9, "boost: nothing to correct at the launch attitude");
        s.t = 0.01; s.R = mounted(40.0);
        const auto h = tick(c, s);
        char msg[160];
        std::snprintf(msg, sizeof msg, "boost, body 4 deg short of the launch attitude: wy = %.4f, expected %.4f", h[2], 5.0 * 4.0 * kDeg);
        require(std::abs(h[2] - 5.0 * 4.0 * kDeg) < 0.02, msg);
        require(std::abs(h[1]) < 0.02 && std::abs(h[3]) < 0.02, "boost: a pitch disturbance asks for no roll or yaw");
    }
    // Mounted level, the body rolled 0.1 rad on the next tick: roll back at K_att x 0.1.
    {
        State s; s.dz = 10.0; s.los_az_err = 0.2;
        auto c = controller(); set_launch(c);
        tick(c, s);
        s.t = 0.01; s.R = Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitX()).toRotationMatrix();
        const auto h = tick(c, s);
        require(std::abs(h[1] + 5.0 * 0.1) < 0.02, "boost: a roll disturbance is rolled back at K_att x the angle");
        require(std::abs(h[2]) < 0.02 && std::abs(h[3]) < 0.02, "boost: a roll disturbance asks for no pitch or yaw");
        // A heading disturbance: the body turned 0.05 rad about the vertical is turned back at
        // K_att x 0.05, nothing else - and with K_att 4, K_yaw 7 at 4 x 0.05 (the hold is the
        // attitude law's, not the heading channel's).
        for (double k_att : {5.0, 4.0}) {
            auto d = controller_with(k_att, 7.0); set_launch(d);
            s.R = Eigen::Matrix3d::Identity(); s.t = 0.0; s.az_bore = 0.0;
            tick(d, s);
            s.t = 0.01; s.R = Eigen::AngleAxisd(0.05, Eigen::Vector3d::UnitZ()).toRotationMatrix(); s.az_bore = 1.7;
            const auto y = tick(d, s);
            char msg[160];
            std::snprintf(msg, sizeof msg, "boost: a heading disturbance of 0.05 rad is turned back at K_att x 0.05 (wz = %.4f, K_att %.0f)", y[3], k_att);
            require(std::abs(y[3] + k_att * 0.05) < 1e-9 && std::abs(y[1]) < 1e-9 && std::abs(y[2]) < 1e-9, msg);
        }
        // Closed loop, a tilted launcher: the body follows the commanded body rates with a 50 ms
        // lag; the camera is mounted on the body, aimed `camera_deg` above the horizon while the
        // craft sits on the tray, and its boresight azimuth is handed in as the node hands it in
        // (boresightAzimuth). A 1 deg disturbance about any body axis decays - about the thrust
        // axis too, with the camera pointed steeply, where the earlier pair "thrust axis +
        // boresight azimuth" fed itself (a 1 deg roll about the thrust axis moved the boresight
        // azimuth by sin(tray) / cos(camera): 1.5 / 2.3 / 4.2 deg of error at 0.3 / 0.8 / 1.5 s
        // on the 44 deg tray with the camera 60 deg up, 30 deg at 1.5 s with it 70 deg up).
        for (double tray : {15.0, 30.0, 44.0, 60.0}) {
            for (double camera_deg : {30.0, 60.0, 80.0}) {
                for (int axis = 0; axis < 3; ++axis) {
                // the craft sits nose-down by `tray`: the camera's elevation in the body frame is
                // the one it has in the world plus the tray angle
                const Eigen::Matrix3d R_b2c = Eigen::AngleAxisd((90.0 - (camera_deg + tray)) * kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix();
                State q; q.R = mounted(tray); q.los_az_err = 0.3; q.dz = 10.0;
                auto cl = controller(); set_launch(cl);
                tick(cl, q);                                   // the capture, at the launch attitude
                const Eigen::Matrix3d launch = q.R;
                Eigen::Vector3d seed_body = Eigen::Vector3d::Zero(); seed_body[axis] = 0.0174533;
                q.R = Eigen::AngleAxisd(0.0174533, (launch * seed_body).normalized()) * launch;
                Eigen::Vector3d omega = Eigen::Vector3d::Zero();   // world
                double e03 = 9.0, e08 = 9.0, e15 = 9.0;
                for (int k = 1; k <= 150; ++k) {
                    q.t = 0.01 * k;
                    const Eigen::Matrix3d R_c2n = q.R * R_b2c;
                    q.az_bore = boresightAzimuth(q.R, &R_c2n);
                    const auto cmd = tick(cl, q);
                    const Eigen::Vector3d cmd_world = q.R * Eigen::Vector3d(cmd[1], cmd[2], cmd[3]);
                    omega += (0.01 / 0.05) * (cmd_world - omega);
                    if (omega.norm() > 1e-12)
                        q.R = Eigen::AngleAxisd(std::min(omega.norm() * 0.01, M_PI), omega.normalized()) * q.R;
                    const Eigen::Matrix3d back = launch * q.R.transpose();
                    const double err = 180.0 / M_PI * std::acos(std::clamp(0.5 * (back.trace() - 1.0), -1.0, 1.0));
                    if (k == 30) e03 = err;
                    if (k == 80) e08 = err;
                    if (k == 150) e15 = err;
                }
                    char msg[220];
                    std::snprintf(msg, sizeof msg, "boost closed loop, launcher %.0f deg, camera %.0f deg up, 1 deg about body axis %d: attitude error %.2f / %.2f / %.2f deg at 0.3 / 0.8 / 1.5 s",
                                  tray, camera_deg, axis, e03, e08, e15);
                    require(e03 < 0.65 && e08 < 0.30 && e15 < 0.15, msg);
                }
            }
        }
    }

    // ---- 4. the fallback exits: speed, then the timeout ----------------------------------------
    // No accelerometer reading reaches these controllers (the detector is off), so the boost
    // ends when the craft flies at exit_speed. The speed along the LAUNCH axis: mounted 60 deg,
    // climbing 1.5 m/s while moving at 4 m/s along the launch axis. The climb rate alone (1.5)
    // would not.
    {
        State s; s.R = mounted(60.0); s.v_z = 1.5; s.dz = 10.0;
        s.v_own = 4.0 * (s.R * Eigen::Vector3d::UnitZ());
        auto c = controller(); set_launch(c);
        tick(c, s);
        require(!c.launch_boost_active(), "boost ends at exit_speed along the launch axis (the fallback)");
        require(!c.launch_released(), "...and that is not 'released': no accelerometer said so");
        // The same climb, straight up (0.75 m/s along the launch axis): still boosting, thrust on
        // (a co-altitude target, so that the guidance alone asks less).
        s.v_own = Eigen::Vector3d(0.0, 0.0, 1.5); s.dz = 0.0;
        auto k = controller(); set_launch(k);
        const auto still = tick(k, s);
        require(k.launch_boost_active() && std::abs(still[0] - 2.0 * G) < 1e-9,
                "boost stays on below exit_speed along the launch axis and below the climb rate");
        // No own velocity given: the climb rate alone ends it.
        s.v_own = Eigen::Vector3d::Zero(); s.v_z = 3.5;
        auto q = controller(); set_launch(q);
        tick(q, s);
        require(!q.launch_boost_active(), "boost ends at exit_speed of climb rate (the fallback's other clause)");
        // A speed across the launch axis is not along it.
        s.v_z = 0.0; s.v_own = Eigen::Vector3d(0.0, 5.0, 0.0);
        auto x = controller(); set_launch(x);
        tick(x, s);
        require(x.launch_boost_active(), "boost: a speed across the launch axis does not end it");
    }
    // The fallback's speed is measured along the LAUNCH axis, not the body's current one: mounted
    // 44 deg, the body 30 deg off it on the next tick and moving at 4 m/s along the BODY axis
    // (3.46 m/s along the launch axis, 1.10 m/s of climb) with exit_speed 3.8 - still boosting;
    // the same 4 m/s along the launch axis ends it (2.88 m/s of climb: the axis clause alone).
    {
        State s; s.R = mounted(44.0); s.dz = 0.0;
        auto c = controller(); set_launch(c, 3.8);
        tick(c, s);
        s.t = 0.01; s.R = mounted(74.0);
        s.v_own = 4.0 * (s.R * Eigen::Vector3d::UnitZ()); s.v_z = s.v_own(2);
        const auto h = tick(c, s);
        require(c.launch_boost_active() && std::abs(h[0] - 2.0 * G) < 1e-9,
                "fallback: 4 m/s along the BODY axis 30 deg off the launch axis (3.46 along it) does not end the boost");
        require(std::abs(c.launch_axis_speed() - 3.464) < 0.001, "launch_axis_speed is the speed along the LAUNCH axis");
        State o; o.R = mounted(44.0); o.dz = 0.0;
        auto k = controller(); set_launch(k, 3.8);
        tick(k, o);
        o.t = 0.01; o.R = mounted(74.0);
        o.v_own = 4.0 * (mounted(44.0) * Eigen::Vector3d::UnitZ()); o.v_z = o.v_own(2);
        tick(k, o);
        require(!k.launch_boost_active(), "fallback: the same 4 m/s along the launch axis ends the boost");
    }
    // A non-finite own velocity hands nothing to the fallback: the climb-rate clause alone counts,
    // and the tick's own command stays finite with the boost's thrust.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_launch(c);
        tick(c, s);
        s.t = 0.01; s.v_own = Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
        const auto h = tick(c, s);
        for (int i = 0; i < 4; ++i) require(std::isfinite(h[i]), "boost: a non-finite own velocity gives finite commands");
        require(c.launch_boost_active() && std::abs(h[0] - 2.0 * G) < 1e-9, "boost: a non-finite own velocity changes nothing by itself");
    }
    // The safety timeout, and the first tick already flying.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_launch(c);
        tick(c, s);
        s.t = 2.99;
        tick(c, s);
        require(c.launch_boost_active(), "boost: on at 2.99 s after its first tick");
        s.t = 3.01;
        tick(c, s);
        require(!c.launch_boost_active(), "boost: off past max_duration");
        s.t = 0.0; s.v_z = 4.0;
        auto f = controller(); set_launch(f);
        tick(f, s);
        require(!f.launch_boost_active(), "boost: a mission that starts with the exit speed already built does not boost");
    }
    // Running out of time with the craft not up to speed - nothing showed it free - is flagged
    // for the node to warn; up to speed on the launch axis at the timeout tick it is not a stall;
    // a new launch clears it.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_launch(c);
        tick(c, s);
        require(!c.launch_stalled() && std::abs(c.launch_axis_speed()) < 1e-12, "boost: no stall while it lasts");
        s.t = 3.01; s.v_own = Eigen::Vector3d(0.4, 0.0, 0.2);
        tick(c, s);
        require(!c.launch_boost_active() && c.launch_stalled(), "boost: out of time with the craft not up to speed is a stall");
        require(std::abs(c.launch_axis_speed() - s.v_own.dot(mounted(44.0).col(2))) < 1e-12, "launch_axis_speed: the craft's speed along the launch thrust axis");
        auto k = controller(); set_launch(k);
        State q; q.R = mounted(44.0);
        tick(k, q);
        q.t = 3.01; q.v_own = 3.5 * (q.R * Eigen::Vector3d::UnitZ());
        tick(k, q);
        require(!k.launch_boost_active() && !k.launch_stalled(), "boost: up to speed along the launch axis at the timeout is no stall");
        c.begin_ground_launch();
        require(!c.launch_stalled(), "a new launch clears the stall flag");
    }

    // ---- 5. after the boost the guidance is followed ------------------------------------------------
    // Mounted 44 deg nose-down on a co-altitude target 30 m ahead: once the craft flies, the
    // thrust is no longer the boost's and the attitude reference leaves the launch attitude.
    {
        State s; s.R = mounted(44.0);
        auto c = controller(); set_launch(c);
        const auto first = tick(c, s);
        require(std::abs(first[0] - 2.0 * G) < 1e-9, "boost: its thrust while it lasts");
        s.t = 0.01; s.v_z = 4.0;
        const auto next = tick(c, s);
        require(!c.launch_boost_active(), "boost ends at the exit speed of climb rate (the fallback)");
        require(next[0] < first[0], "boost: the thrust is the guidance's again once it ends (a 4 m/s climb on a co-altitude target is braked)");
        require(c.last_debug_.a_z_final == c.last_debug_.a_z, "boost: nothing of it outlives its end (the vertical command is the guidance's)");
        // The attitude reference leaves the launch attitude through the reference EMA (0.15 s):
        // the rate command grows over the next ticks toward the guidance's tilt.
        double away = 0.0;
        for (int k = 2; k < 22; ++k) {
            s.t = 0.01 * k; s.v_z = 4.0;
            away = std::max(away, rate(tick(c, s)));
        }
        require(away > 0.3, "boost: the guidance's tilt is followed once it ends");
        // ... and so are the LOS azimuth and the LESO yaw lock: a level body after the boost with
        // the target 0.1 rad beside the boresight and 0.2 rad/s of yaw feedforward yaws at
        // K_yaw x 0.1 + 0.2, exactly as a controller that never boosted.
        State h; h.los_az_err = 0.1; h.yaw_ff = 0.2; h.v_z = 0.0;
        auto after = controller(); set_launch(after);
        const auto hdg_hold = tick(after, h);
        require(after.launch_boost_active() && std::abs(hdg_hold[3]) < 1e-9,
                "boost: stays in hold on the first tick before yaw resumption");
        h.t = 0.01; h.v_z = 4.0;
        const auto hdg = tick(after, h);
        auto never_boosted = controller();
        State h_nb; h_nb.los_az_err = 0.1; h_nb.yaw_ff = 0.2; h_nb.v_z = 4.0; h_nb.t = 0.01;
        const auto nb = tick(never_boosted, h_nb);
        require(!after.launch_boost_active() && std::abs(hdg[3] - (5.0 * 0.1 + 0.2)) < 1e-12 && std::abs(hdg[3] - nb[3]) < 1e-12,
                "boost: the LOS azimuth and the yaw lock are followed again once it ends");
    }

    // ---- 6. the launch attitude is the one at the first boost tick, captured afresh; the gate ----
    {
        State s; s.R = mounted(44.0); s.dz = 10.0;
        auto c = controller();
        c.set_launch_boost(2.0, 3.0, 3.0);
        c.begin_ground_launch();
        s.R = mounted(20.0);                              // armed on the ground, first tick elsewhere
        require(rate(tick(c, s)) < 1e-9, "the attitude at the first boost tick is the one held");
        s.t = 0.01; s.R = mounted(30.0);                   // 10 deg past the first attitude
        require(std::abs(tick(c, s)[2] + 5.0 * 10.0 * kDeg) < 0.02,
                "reference for the test: the next tick is pulled back toward that first attitude");
        // A non-finite attitude on a boost tick captures nothing: the command stays finite, and
        // the attitude held is the one at the first FINITE tick.
        State nf; nf.R = mounted(44.0); nf.R(2, 2) = std::numeric_limits<double>::quiet_NaN();
        auto k = controller(); set_launch(k);
        const auto bad = tick(k, nf);
        for (int i = 0; i < 4; ++i) require(std::isfinite(bad[i]), "boost: a non-finite attitude on the first tick gives finite commands");
        nf.t = 0.01; nf.R = mounted(44.0);
        require(rate(tick(k, nf)) < 1e-9, "boost: a non-finite attitude captures nothing; the next finite tick's attitude is the one held");
        nf.t = 0.02; nf.R = mounted(40.0);
        const auto back = tick(k, nf);
        require(std::abs(back[2] - 5.0 * 4.0 * kDeg) < 0.02, "boost: and that is the attitude a later disturbance is pulled back to");
        s.t = 0.01; s.v_z = 4.0;
        tick(c, s);
        require(!c.launch_boost_active(), "reference for the test: the boost ended");
        c.reset_dynamic_state();                          // the node resets the controller at every mission start
        c.begin_ground_launch();
        s.t = 0.02; s.v_z = 0.0; s.R = mounted(50.0);      // a second launch: mounted differently
        require(rate(tick(c, s)) < 1e-9, "a new launch holds the new attitude, not the old one");
        c.reset_dynamic_state();
        require(!c.launch_boost_active() && !c.ground_launch(), "reset disarms the boost and clears the ground-launch gate");
        auto never = controller(); never.set_launch_boost(2.0, 3.0, 3.0);
        State grounded; grounded.R = mounted(10.0);
        const auto n = tick(never, grounded);
        require(!never.launch_boost_active() && !never.ground_launch() && n[0] <= 2.0 * G + 1e-9 && rate(n) > 0.1,
                "the boost must not fire without a ground launch (the guidance asks for the tilt, no boost thrust)");
        // The ground-launch gate - the bearing-rate law's from-rest form during the observer's
        // quarantine (controller_rail_exit_test.cpp pins the law) - is latched by begin_ground_launch()
        // alone: it outlives the boost and is cleared only with the other launch state.
        {
            State q; q.R = mounted(44.0);
            auto g = controller(); g.set_launch_boost(2.0, 3.0, 3.0);
            tick(g, q);
            require(!g.ground_launch(), "configure the boost: no ground-launch gate");
            g.begin_ground_launch();
            require(g.ground_launch(), "begin_ground_launch latches the ground-launch gate");
            q.t = 0.01; q.v_z = 4.0;
            tick(g, q);
            require(!g.launch_boost_active() && g.ground_launch(), "the gate outlives the boost (it covers the quarantine after it)");
        }
    }

    // ---- 7. pursuit max_yaw_rate does not throttle the body-attitude hold; pi disturbance recovers --
    {
        auto c = controller();
        c.set_max_yaw_rate(0.15);
        set_launch(c);
        State s; s.R = Eigen::Matrix3d::Identity();
        tick(c, s);
        s.t = 0.01; s.R = Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const auto hold_z = tick(c, s);
        require(std::abs(hold_z[3] + 5.0 * 0.2) < 1e-9,
                "boost: max_yaw_rate must not clamp body-Z attitude hold below max_body_rate");
        s.t = 0.02; s.R = Eigen::Matrix3d::Identity(); s.v_z = 4.0; s.los_az_err = 0.2;
        const auto post_z = tick(c, s);
        require(!c.launch_boost_active() && std::abs(post_z[3] - 0.15) < 1e-9,
                "after the boost ends, max_yaw_rate resumes clamping guidance yaw");
        // Exact 180 deg rotation edge case: sin_angle == 0 must recover on the right axis (both Z and oblique)
        auto pi_c = controller(); set_launch(pi_c);
        State p; p.R = Eigen::Matrix3d::Identity();
        tick(pi_c, p);
        p.t = 0.01; p.R = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const auto pi_cmd = tick(pi_c, p);
        require(std::abs(pi_cmd[3]) > 2.9 && std::abs(pi_cmd[1]) < 1e-9 && std::abs(pi_cmd[2]) < 1e-9,
                "boost: exact pi Z rotation must recover cleanly about body Z");
        auto pi_obl = controller(); set_launch(pi_obl);
        State po; po.R = Eigen::Matrix3d::Identity();
        tick(pi_obl, po);
        const Eigen::Vector3d obl_axis = Eigen::Vector3d(1.0, 1.0, 0.0).normalized();
        po.t = 0.01; po.R = Eigen::AngleAxisd(M_PI, obl_axis).toRotationMatrix();
        const auto obl_cmd = tick(pi_obl, po);
        require(std::abs(obl_cmd[1] - obl_cmd[2]) < 1e-9 && std::abs(obl_cmd[1]) > 2.9 && std::abs(obl_cmd[3]) < 1e-9,
                "boost: oblique pi rotation must recover along the rotation axis");
    }

    // ---- 8. parameters ---------------------------------------------------------------------------------
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    for (double bad : {0.0, -1.0, nan, inf}) {
        bool rejected = false;
        try {
            auto c = controller();
            c.set_launch_boost(bad, 3.0, 3.0);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "an invalid launch thrust_g is rejected");
        rejected = false;
        try {
            auto c = controller();
            c.set_launch_boost(2.0, bad, 3.0);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "an invalid launch exit_speed is rejected");
        rejected = false;
        try {
            auto c = controller();
            c.set_launch_boost(2.0, 3.0, bad);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected, "an invalid launch max_duration is rejected");
    }

    std::printf("controller_launch_hold_test: %d checks passed\n", checks);
    return 0;
}

int main()
{
    try {
        return run();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "controller_launch_hold_test: FAILED after %d checks: %s\n", checks, e.what());
        return 1;
    }
}
