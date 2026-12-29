// Unit tests of the latch release of the ground-launch boost (AdvancedHybridController,
// src/advanced_hybrid_controller.h): the boost's one job is to get the craft off the launcher's
// latch. While the latch holds nothing of the guidance is followed (pinned by
// controller_launch_hold_test.cpp); the moment it lets go the guidance owns everything.
// The release is read from the accelerometer: on the latch the craft does not move however hard
// the motors push, so the specific force along the body up axis is g cos(tilt); once free it
// rises by the craft's own axial acceleration.
//
// Build and run (one line):
//   g++ -std=c++17 -O2 -Wall -Wextra -Wno-unused-parameter -Werror -I/usr/include/eigen3 test/controller_launch_release_test.cpp -o /tmp/launch_release && /tmp/launch_release
#include "../src/advanced_hybrid_controller.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <tuple>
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
    constexpr double DT = 0.01;                       // control period
    const double NAN_V = std::numeric_limits<double>::quiet_NaN();

    AdvancedHybridController controller()
    {
        const double half_v = std::atan((960.0 / 1536.0) * std::tan(36.0 * M_PI / 180.0));
        AdvancedHybridController c(5.0, 5.0, 20.0, 65.0, half_v,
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
        return Eigen::AngleAxisd(nose_down_deg * M_PI / 180.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
    }

    struct State {
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        double dz = 10.0;                 // target height over the craft, 30 m ahead
        int k = 0;                        // control tick (t = k * DT)
        double v_z = 0.0;
        Eigen::Vector3d v_own = Eigen::Vector3d::Zero();
        double f_axis = NAN_V;            // accelerometer, specific force along body up (m/s^2)
        double t() const { return k * DT; }
    };

    // One control tick: [thrust, wx, wy, wz]; the observer inactive, as in a launch (no scale-free
    // range in hand).
    std::vector<double> tick(AdvancedHybridController& c, const State& s)
    {
        const Eigen::Vector3d relative(30.0, 0.0, s.dz);
        const double elevation = std::atan2(s.dz, 30.0);
        return c.compute_control(s.R, 0.0, 0.0, relative, elevation, s.t(), 0.0, s.v_z, 0.0,
                                 Eigen::Vector3d::Zero(), elevation, LesoInput(), s.v_own, s.f_axis);
    }

    // The accelerometer's reading on the latch: the craft does not move, the latch makes up the rest.
    double latched(const Eigen::Matrix3d& R) { return G * R(2, 2); }

    // A launch of thrust_g with the release detector armed (threshold, debounce); the fallback
    // exit speed is the helper's 5 m/s.
    AdvancedHybridController launch(double release_accel, double debounce, double thrust_g = 4.0,
                                    double max_duration = 2.0)
    {
        auto c = controller();
        c.set_launch_boost(thrust_g, 5.0, max_duration);
        c.set_launch_release(release_accel, debounce);
        c.begin_ground_launch();
        return c;
    }
}

int run()
{
    char msg[256];

    // ---- 1. on the latch the boost holds, however hard the motors push ----------------------
    // The reading is g cos(tilt) for a full second at thrust_g 4 (far more than the craft
    // weighs): no release, the boost is still on, asking exactly thrust_g along the body axis and
    // no rotation. Whatever the launch inclination. (So the detector does not react to the thrust
    // itself: it is the craft's acceleration it sees, and on the latch there is none.)
    for (double deg : {0.0, 15.0, 30.0, 44.0, 60.0}) {
        State s; s.R = mounted(deg); s.f_axis = latched(s.R);
        auto c = launch(2.0, 0.02);
        std::vector<double> cmd;
        for (s.k = 0; s.k < 100; ++s.k) cmd = tick(c, s);
        std::snprintf(msg, sizeof msg, "%.0f deg: a second on the latch at 4 g is not a release", deg);
        require(c.launch_boost_active() && !c.launch_released(), msg);
        std::snprintf(msg, sizeof msg, "%.0f deg: thrust_g along the body axis while latched (%.6f)", deg, cmd[0]);
        require(std::abs(cmd[0] - 4.0 * G) < 1e-9, msg);
        require(std::hypot(cmd[1], std::hypot(cmd[2], cmd[3])) < 1e-9, "no rotation while latched");
        std::snprintf(msg, sizeof msg, "%.0f deg: the body-axis acceleration reads ~0 on the latch (%.3e)", deg, c.launch_axis_accel());
        require(std::isfinite(c.launch_axis_accel()) && std::abs(c.launch_axis_accel()) < 1e-9, msg);
        std::snprintf(msg, sizeof msg, "%.0f deg: the latch-held range of the body-axis acceleration is ~0 .. ~0 (%.3e .. %.3e)",
                      deg, c.launch_axis_accel_lo(), c.launch_axis_accel_hi());
        require(std::abs(c.launch_axis_accel_lo()) < 1e-9 && std::abs(c.launch_axis_accel_hi()) < 1e-9, msg);
    }
    // A thrust-g that would never open a real latch stays latched to the timeout (section 8).

    // ---- 2. the release ends the boost on the debounce tick, not before ----------------------
    // The reading steps to g cos(tilt) + 5 (the craft accelerates at 5 m/s^2 along its axis) at
    // t = 0.5: the first tick above arms the detector, the next one is still inside the 20 ms
    // debounce, and the boost is over by the tick after that - with the craft at 0.3 m/s, far
    // below the 5 m/s the boost used to wait for (the fallback exit speed).
    {
        State s; s.R = mounted(44.0); s.f_axis = latched(s.R);
        auto c = launch(2.0, 0.02);
        auto plain = controller();                       // the same flight with no boost at all
        for (s.k = 0; s.k < 50; ++s.k) { tick(c, s); tick(plain, s); }
        require(c.launch_boost_active(), "latched up to t = 0.5");
        s.f_axis = latched(s.R) + 5.0; s.v_own = 0.3 * s.R.col(2);      // 0.3 m/s along the launch axis
        const auto first = tick(c, s); tick(plain, s);                  // k = 50: above the threshold
        require(c.launch_boost_active() && !c.launch_released(), "the first tick above the threshold only arms the debounce");
        require(std::abs(first[0] - 4.0 * G) < 1e-9, "...and still commands thrust_g");
        s.k = 51; tick(c, s); tick(plain, s);
        require(c.launch_boost_active(), "10 ms above the threshold: inside the 20 ms debounce");
        s.k = 52;
        std::vector<double> ended, plain_cmd;
        for (; c.launch_boost_active() && s.k < 60; ++s.k) {   // until the boost is over (a rounding step at the edge of the debounce is allowed)
            ended = tick(c, s); plain_cmd = tick(plain, s);
        }
        require(!c.launch_boost_active(), "20 ms above the threshold: the boost is over");
        require(c.launch_released(), "...and it ended on the latch release");
        require(s.k - 50 <= 3, "the boost is over by the third control tick after the reading first exceeded the threshold (it was not before the second)");
        require(std::abs(c.launch_axis_accel_lo()) < 1e-9 && std::abs(c.launch_axis_accel_hi()) < 1e-9,
                "the latch-held range is the below-threshold readings only: the ticks that armed the detector are not in it");
        require(std::abs(c.launch_axis_accel() - 5.0) < 1e-9, "the body-axis acceleration is the reading over g cos(tilt)");
        require(std::abs(c.launch_axis_speed() - 0.3) < 1e-9, "the craft is still at 0.3 m/s along the launch axis");
        (void)ended;
        // The guidance's thrust is back on that very tick: exactly the thrust of the same flight
        // launched without a boost (the vertical demand tracked the guidance throughout the hold).
        std::snprintf(msg, sizeof msg, "on the tick the boost ends the thrust is the no-boost thrust (%.6f vs %.6f)",
                      ended[0], plain_cmd[0]);
        require(std::abs(ended[0] - plain_cmd[0]) < 1e-9 && std::abs(ended[0] - 4.0 * G) > 1.0, msg);
        // The rate command on that tick is the guidance's law again, from the launch attitude: it
        // asks for the rotation the no-boost flight asks for, in the same direction, with the
        // attitude reference only just leaving the launch attitude (its usual slew and EMA).
        for (int i = 1; i < 4; ++i) {
            std::snprintf(msg, sizeof msg, "the rate command %d on that tick turns the way the no-boost flight turns (%.6f vs %.6f)",
                          i, ended[i], plain_cmd[i]);
            require(ended[i] * plain_cmd[i] >= 0.0 && std::abs(ended[i]) <= std::abs(plain_cmd[i]) + 1e-9, msg);
        }
        require(std::hypot(ended[1], std::hypot(ended[2], ended[3])) > 0.0,
                "the attitude starts back toward the guidance's on the tick the latch opens (the hold is over)");
        require(std::abs(c.last_debug_.a_z_final - c.last_debug_.a_z) < 1e-12,
                "nothing of the boost touches the vertical demand once the latch is open");
    }

    // ---- 3. the threshold is the craft's acceleration, not the thrust ------------------------
    // 1.5 m/s^2 along the axis (below the 2 m/s^2 threshold) for a second is not a release; the
    // same reading 0.01 above the threshold is.
    {
        State s; s.R = mounted(44.0); s.f_axis = latched(s.R) + 1.5;
        auto c = launch(2.0, 0.02);
        for (s.k = 0; s.k < 100; ++s.k) tick(c, s);
        require(c.launch_boost_active(), "1.5 m/s^2 of body-axis acceleration is below the 2 m/s^2 threshold");
        s.f_axis = latched(s.R) + 2.01;
        tick(c, s); s.k = 101; tick(c, s); s.k = 102; tick(c, s); s.k = 103;
        if (c.launch_boost_active()) tick(c, s);
        require(!c.launch_boost_active() && c.launch_released(), "just above the threshold is a release");
        // ...and the detector is free of the launch inclination: 3 m/s^2 over g cos(tilt) at 0,
        // 44 and 60 deg all release within the debounce.
        for (double deg : {0.0, 44.0, 60.0}) {
            State q; q.R = mounted(deg); q.f_axis = latched(q.R) + 3.0;
            auto d = launch(2.0, 0.02);
            for (int i = 0; i < 4; ++i) { tick(d, q); ++q.k; }
            std::snprintf(msg, sizeof msg, "%.0f deg: 3 m/s^2 over g cos(tilt) releases", deg);
            require(!d.launch_boost_active() && d.launch_released(), msg);
        }
    }

    // ---- 4. one vibration spike is not a release ----------------------------------------------
    // On a real launcher the accelerometer shakes while the motors run up. One tick above the
    // threshold, then the latch reading again: nothing happens, and the debounce starts over at
    // the next spike rather than accumulating.
    {
        State s; s.R = mounted(44.0); s.f_axis = latched(s.R);
        auto c = launch(2.0, 0.02);
        for (int i = 0; i < 150; ++i) {                    // 1.5 s with a spike every 10 ticks
            s.f_axis = (i % 10 == 0) ? latched(s.R) + 9.0 : latched(s.R);
            tick(c, s); ++s.k;
        }
        require(c.launch_boost_active() && !c.launch_released(), "15 single-tick spikes of 9 m/s^2 in 1.5 s are not a release");
        require(std::abs(c.launch_axis_accel_hi()) < 1e-9, "and they are not in the latch-held range either (an above-threshold tick never is)");
        // Two consecutive ticks above, then one below, then two above: still not released...
        for (int n = 0; n < 2; ++n) { s.f_axis = latched(s.R) + 9.0; tick(c, s); ++s.k; }
        s.f_axis = latched(s.R); tick(c, s); ++s.k;
        for (int n = 0; n < 2; ++n) { s.f_axis = latched(s.R) + 9.0; tick(c, s); ++s.k; }
        require(c.launch_boost_active(), "two ticks above, a gap, two above: the gap restarts the debounce");
        // ...and the real release, sustained, ends it.
        for (int i = 0; i < 4; ++i) { s.f_axis = latched(s.R) + 9.0; tick(c, s); ++s.k; }
        require(!c.launch_boost_active() && c.launch_released(), "a sustained 9 m/s^2 is the release");
    }

    // ---- 5. no debounce: the first tick above the threshold ends it ---------------------------
    {
        State s; s.R = mounted(44.0); s.f_axis = latched(s.R);
        auto c = launch(2.0, 0.0);
        tick(c, s); s.k = 1; tick(c, s);
        require(c.launch_boost_active(), "debounce 0: the latch reading is not a release");
        s.k = 2; s.f_axis = latched(s.R) + 2.5; tick(c, s);
        require(!c.launch_boost_active() && c.launch_released(), "debounce 0: the first tick above ends the boost");
        // A launcher without a latch (the craft is free and already accelerating at the first
        // tick): the boost is over after the debounce, nothing is held on a craft that flies.
        State q; q.R = mounted(44.0); q.f_axis = latched(q.R) + 6.0;
        auto d = launch(2.0, 0.02);
        tick(d, q); ++q.k; tick(d, q); ++q.k; tick(d, q);
        require(!d.launch_boost_active(), "free and accelerating from the first tick: released within the debounce");
    }

    // ---- 6. nothing delays the release: a craft already at the fallback speed is not held either --
    {
        State s; s.R = mounted(44.0); s.f_axis = latched(s.R);
        auto c = launch(2.0, 0.02);
        for (s.k = 0; s.k < 50; ++s.k) tick(c, s);
        s.f_axis = latched(s.R) + 5.0;
        for (int i = 0; i < 4; ++i) { tick(c, s); ++s.k; }
        require(!c.launch_boost_active() && c.launch_released(), "a release seen at t = 0.5 ends the boost");
        // The fallback speed alone ends it from the first tick (the hold is not a minimum time).
        State q; q.R = mounted(44.0); q.v_own = 8.0 * q.R.col(2);     // above the 5 m/s from the first tick
        auto d = launch(2.0, 0.02);
        tick(d, q);
        require(!d.launch_boost_active() && !d.launch_released(), "fallback: 8 m/s along the axis end the boost on the first tick");
    }

    // ---- 7. the fallback: no accelerometer reading reaches the controller ---------------------
    // NaN (no reading), a non-finite attitude component, or the detector switched off
    // (release_accel 0): the speed fallback alone ends the boost - at exit_speed along the launch
    // axis - and launch_released() stays false, so a log never blames the latch for it.
    {
        auto run_fallback = [&](double release_accel, double f_axis) {
            State s; s.R = mounted(44.0); s.f_axis = f_axis;
            auto c = launch(release_accel, 0.02);
            for (int i = 0; i < 60; ++i) { s.v_own = 3.0 * s.R.col(2); tick(c, s); ++s.k; }   // 3 m/s: below 5
            const bool held = c.launch_boost_active();
            s.v_own = 5.0 * s.R.col(2);
            const auto cmd = tick(c, s);
            return std::make_tuple(held, c.launch_boost_active(), c.launch_released(), cmd[0]);
        };
        bool held, active, released; double thrust;
        std::tie(held, active, released, thrust) = run_fallback(2.0, NAN_V);
        require(held && !active && !released, "no accelerometer reading (NaN): the boost ends at 5 m/s along the launch axis, not 'released'");
        std::tie(held, active, released, thrust) = run_fallback(2.0, std::numeric_limits<double>::infinity());
        require(held && !active && !released, "a non-finite reading: no acceleration to judge -> the speed exit");
        std::tie(held, active, released, thrust) = run_fallback(0.0, latched(mounted(44.0)) + 50.0);
        require(held && !active && !released, "release_accel 0: the detector is off, the speed exit alone ends the boost");
        // A non-finite attitude component is never a release either (the node drops such IMU
        // frames; here only the verdict matters): the boost runs to its timeout, flagged a stall.
        State q; q.R = mounted(44.0); q.R(2, 2) = NAN_V; q.f_axis = latched(mounted(44.0)) + 50.0;
        auto d = launch(2.0, 0.02);
        for (q.k = 0; q.k < 202; ++q.k) tick(d, q);
        require(!d.launch_boost_active() && !d.launch_released() && d.launch_stalled() && std::isnan(d.launch_axis_accel()),
                "a non-finite attitude: no verdict from the accelerometer, the timeout ends the boost");
    }

    // ---- 8. the timeout ----------------------------------------------------------------------------
    // Still on the latch at max_duration: the boost ends and the node is told the latch did not
    // open (launch_stalled). Open but below the fallback speed: same verdict, nothing showed the
    // release. Up to the fallback speed at the timeout without a release seen: not a stall.
    {
        State s; s.R = mounted(44.0); s.f_axis = latched(s.R);
        auto c = launch(2.0, 0.02);
        for (s.k = 0; s.k < 200; ++s.k) tick(c, s);
        require(c.launch_boost_active(), "still boosting at t = 1.99");
        s.k = 200; tick(c, s);
        require(c.launch_boost_active(), "held_for == max_duration is not past it");
        s.k = 201; tick(c, s);
        require(!c.launch_boost_active(), "the boost ends just past max_duration");
        require(c.launch_stalled() && !c.launch_released(), "the latch never opened: launch_stalled, not 'released'");

        // ...and when the latch opens 10 ms before the timeout: on the timeout tick the
        // accelerometer is above its threshold, inside its debounce. The boost ends there (it is
        // the timeout), but the latch did open: not a stall.
        {
            State w; w.R = mounted(44.0); w.f_axis = latched(w.R);
            auto g = launch(2.0, 0.02);
            for (w.k = 0; w.k < 200; ++w.k) tick(g, w);               // latched through t = 1.99
            w.k = 200; w.f_axis = latched(w.R) + 9.0; tick(g, w);     // opens at t = 2.00: arms the debounce
            require(g.launch_boost_active(), "the latch opens at t = 2.00: inside the debounce, the boost is still on");
            w.k = 201; tick(g, w);                                    // the timeout tick, 10 ms into the debounce
            require(!g.launch_boost_active() && !g.launch_stalled() && !g.launch_released(),
                    "open 10 ms before the timeout: the boost ends at the timeout and that is not a stall");
        }

        State q; q.R = mounted(44.0);
        auto d = launch(2.0, 0.02);
        for (q.k = 0; q.k < 202; ++q.k) tick(d, q);           // no reading, no speed
        require(!d.launch_boost_active() && d.launch_stalled() && !d.launch_released(),
                "no reading and no speed at the timeout: a stall");

        State r; r.R = mounted(44.0);
        auto e = launch(2.0, 0.02);
        for (r.k = 0; r.k < 202; ++r.k) { r.v_own = 6.0 * r.R.col(2); tick(e, r); }
        require(!e.launch_boost_active() && !e.launch_stalled(), "up to the fallback speed without a release seen: not a stall");
        // ...up to it on the very tick of the timeout, after a slow run: still not a stall.
        State u; u.R = mounted(44.0);
        auto f = launch(2.0, 0.02);
        for (u.k = 0; u.k < 201; ++u.k) { u.v_own = 4.9 * u.R.col(2); tick(f, u); }
        require(f.launch_boost_active(), "4.9 m/s is below the fallback speed: still boosting at t = 2.0");
        u.k = 201; u.v_own = 5.0 * u.R.col(2); tick(f, u);
        require(!f.launch_boost_active() && !f.launch_stalled() && !f.launch_released(),
                "the fallback speed reached on the tick of the timeout: the speed exit, not a stall, not a release");
    }

    // ---- 9. once the latch is open the guidance is the only thing steering -----------------------
    // After the release the commands converge to those of the same controller launched with no
    // boost at all: nothing of the launch outlives the hold (the attitude reference leaves the
    // launch attitude at its usual slew/EMA pace, as after any mode change).
    {
        State s; s.R = mounted(44.0); s.f_axis = latched(s.R);
        auto c = launch(2.0, 0.02);
        auto plain = controller();
        double max_rel = 0.0;
        for (s.k = 0; s.k < 600; ++s.k) {
            if (s.k >= 50) { s.f_axis = latched(s.R) + 20.0; s.v_own = 0.02 * s.k * s.R.col(2); }
            const auto a = tick(c, s);
            const auto b = tick(plain, s);
            if (s.k >= 450) {                                     // 4 s after the release
                for (int i = 0; i < 4; ++i) {
                    const double scale = std::max(1.0, std::abs(b[i]));
                    max_rel = std::max(max_rel, std::abs(a[i] - b[i]) / scale);
                }
            }
        }
        std::snprintf(msg, sizeof msg, "4 s after the release the commands are the no-boost commands (max rel diff %.2e)", max_rel);
        require(!c.launch_boost_active() && c.launch_released(), "the launch released at t = 0.5");
        require(max_rel < 1e-6, msg);
    }

    // ---- 10. the detector is re-armed per launch and cleared with the rest -----------------------
    {
        State s; s.R = mounted(44.0); s.f_axis = latched(s.R);
        auto c = launch(2.0, 0.02);
        for (int i = 0; i < 10; ++i) { tick(c, s); ++s.k; }          // on the latch: a finite range
        s.f_axis = latched(s.R) + 9.0;
        for (int i = 0; i < 4; ++i) { tick(c, s); ++s.k; }
        require(c.launch_released() && std::isfinite(c.launch_axis_accel_lo()) && std::isfinite(c.launch_axis_accel_hi()),
                "the first launch released, with a finite latch-held range");
        // Re-armed alone (no reset in between), on the node's continuing clock (its t never restarts):
        // the verdict, the reading and the latch-held range are gone, and a spool-up vibration spike
        // on the new launch's very first tick is not a release by itself.
        c.begin_ground_launch();
        require(!c.launch_released() && !c.launch_stalled() && std::isnan(c.launch_axis_accel()) &&
                std::isnan(c.launch_axis_accel_lo()) && std::isnan(c.launch_axis_accel_hi()),
                "begin_ground_launch by itself clears the previous launch's verdict, reading and range");
        State w; w.R = mounted(44.0); w.k = 6000; w.f_axis = latched(w.R) + 9.0;     // t = 60 s, one spike
        tick(c, w);
        require(c.launch_boost_active() && !c.launch_released(),
                "a spike on the first tick of the new launch (t = 60 s) arms the debounce, nothing more");
        ++w.k; w.f_axis = latched(w.R); tick(c, w);
        require(c.launch_boost_active() && !c.launch_released(), "...and the latch reading disarms it");
        for (int i = 0; i < 20; ++i) { tick(c, w); ++w.k; }
        require(c.launch_boost_active() && !c.launch_released(), "and the second launch holds on the latch");
        c.reset_dynamic_state();
        require(!c.launch_released() && !c.launch_stalled() && !c.launch_boost_active() && std::isnan(c.launch_axis_accel()) &&
                std::isnan(c.launch_axis_accel_lo()) && std::isnan(c.launch_axis_accel_hi()),
                "reset_dynamic_state clears the launch verdict, reading and range");
        c.begin_ground_launch();
        require(!c.launch_released() && !c.launch_stalled() && std::isnan(c.launch_axis_accel()) &&
                std::isnan(c.launch_axis_accel_lo()) && std::isnan(c.launch_axis_accel_hi()),
                "begin_ground_launch re-arms with no verdict, no reading and no range");
    }

    // ---- 11. the detector's parameters are checked -------------------------------------------------
    {
        auto c = controller();
        for (double bad : {NAN_V, std::numeric_limits<double>::infinity()}) {
            bool threw = false;
            try { c.set_launch_release(bad, 0.02); } catch (const std::invalid_argument&) { threw = true; }
            require(threw, "a non-finite release threshold is rejected");
            threw = false;
            try { c.set_launch_release(2.0, bad); } catch (const std::invalid_argument&) { threw = true; }
            require(threw, "a non-finite debounce is rejected");
        }
        bool threw = false;
        try { c.set_launch_release(2.0, -0.01); } catch (const std::invalid_argument&) { threw = true; }
        require(threw, "a negative debounce is rejected");
        threw = false;
        try { c.set_launch_release(-1.0, 0.02); } catch (const std::invalid_argument&) { threw = true; }
        require(threw, "a negative threshold is rejected (0 switches the detector off)");
        c.set_launch_release(0.0, 0.0);                 // valid: off, no debounce
    }

    // ---- 12. the latch-held range: each end by itself --------------------------------------------
    // What a real launcher's shake looks like to the detector: 10 ticks 3 m/s^2 under the latch
    // reading, 10 ticks 1.5 over it (under the 2 m/s^2 threshold), 10 on it, then the release.
    // The launch messages report -3 .. +1.5: the upper end is what the threshold has to clear.
    {
        State s; s.R = mounted(44.0);
        auto c = launch(2.0, 0.02);
        for (int i = 0; i < 10; ++i) { s.f_axis = latched(s.R) - 3.0; tick(c, s); ++s.k; }
        for (int i = 0; i < 10; ++i) { s.f_axis = latched(s.R) + 1.5; tick(c, s); ++s.k; }
        for (int i = 0; i < 10; ++i) { s.f_axis = latched(s.R); tick(c, s); ++s.k; }
        require(c.launch_boost_active(), "a 3 m/s^2 dip and a 1.5 m/s^2 bump under the threshold are not a release");
        s.f_axis = latched(s.R) + 9.0;
        for (int i = 0; i < 4; ++i) { tick(c, s); ++s.k; }
        require(!c.launch_boost_active() && c.launch_released(), "then the release");
        char msg[160];
        std::snprintf(msg, sizeof msg, "the latch-held range is %.3f .. %.3f, expected -3 .. +1.5", c.launch_axis_accel_lo(), c.launch_axis_accel_hi());
        require(std::abs(c.launch_axis_accel_lo() + 3.0) < 1e-9 && std::abs(c.launch_axis_accel_hi() - 1.5) < 1e-9, msg);
    }

    return checks;
}

int main()
{
    try {
        const int n = run();
        std::printf("controller_launch_release_test: %d checks passed\n", n);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "controller_launch_release_test: FAILED after %d checks: %s\n", checks, e.what());
        return 1;
    }
}
