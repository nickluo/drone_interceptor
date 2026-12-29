// Vertical-reachability axial cap of the arrival laws
// (AdvancedHybridController::set_arrival_axial_cap): inside the arrival envelope the closing speed
// is capped at arrival_axial_margin * max(|v_z|, 2) * r_xy / |dz|, never below arrival_axial_floor;
// a margin of 0 switches the cap off and leaves the rest of the controller alone.
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_arrival_axial_cap_test.cpp -o /tmp/cac && /tmp/cac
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

    void near(double got, double want, double tol, const char *message)
    {
        if (!(std::abs(got - want) <= tol)) {
            char buffer[160];
            std::snprintf(buffer, sizeof(buffer), "%s (got %.6f, want %.6f)", message, got, want);
            throw std::runtime_error(buffer);
        }
    }

    constexpr double DEG = M_PI / 180.0;
    const double HALF_V = std::atan((960.0 / 1536.0) * std::tan(36.0 * DEG));   // 24.41 deg

    AdvancedHybridController controller()
    {
        AdvancedHybridController c(5.0, 5.0, 20.0, 65.0, HALF_V,
                                   36.0 * DEG, 0.65, 12.0, true,
                                   0.0, 3.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(2.0, 4.0, 12.0);   // K_fwd 2, K_az 4
        c.set_terminal_arrival(1.4, 35.0);                            // arrival laws on, as in flight
        return c;
    }

    struct Step {
        double dx;            // m, horizontal distance to the target
        double dz;            // m, target height above the vehicle
        double v_fwd;         // m/s, own closing speed
        double vz;            // m/s, own climb rate
    };

    // The observer's output as handed while it is inactive but a scale-free range is in hand:
    // the arrival envelope and its axial cap are keyed on the range (the node has a range only
    // once the observer is active; the laws are the same code).
    LesoInput range_in_hand()
    {
        LesoInput leso;
        leso.range_valid = true;
        return leso;
    }

    // One guidance tick; the vehicle is level and already flies at the commanded climb rate,
    // so a_z is zero and only the axial channel shapes the command.
    std::vector<double> tick(AdvancedHybridController &c, const Step &s, double t)
    {
        const Eigen::Vector3d relative(s.dx, 0.0, s.dz);
        const double elevation = std::atan2(s.dz, s.dx);
        return c.compute_control(Eigen::Matrix3d::Identity(), 0.0, 0.0, relative, elevation, t, s.v_fwd, s.vz, 0.0,
                                 Eigen::Vector3d::Zero(), std::numeric_limits<double>::quiet_NaN(), range_in_hand());
    }

    // Speed demand of the last tick, after the controller has settled on this geometry.
    double settle(AdvancedHybridController &c, const Step &s)
    {
        std::vector<double> cmd;
        for (int i = 0; i < 150; ++i) {
            cmd = tick(c, s, i * 0.01);
        }
        (void)cmd;
        return c.last_debug_.v_des_eff;
    }
}

int main()
{
    // The engagement as measured in the 30 flights of batch acc8 (2026-11-27): the target 9 m above
    // at 30 m, closing at 16 m/s while climbing at only 1.3 m/s.
    const Step engagement{30.0, 9.0, 16.0, 1.3};
    const double cap = 1.15 * 2.0 * 30.0 / 9.0;   // 7.667 m/s: the realized climb rate is floored at 2 m/s

    // ---- 1. defaults: the cap as flown so far ------------------------------------------------
    {
        auto c = controller();
        near(settle(c, engagement), cap, 1e-6, "default margin 1.15, floor 4 m/s");
    }

    // ---- 2. cap off: the closure keeps its demand --------------------------------------------
    {
        auto off = controller();
        off.set_arrival_axial_cap(0.0, 4.0);
        const double v_off = settle(off, engagement);
        require(v_off > cap + 3.0, "cap off: the closing speed must not be held at the cap");
        auto ref = controller();
        ref.set_terminal_arrival(1.4, 35.0);
        ref.set_arrival_axial_cap(0.0, 4.0);
        near(settle(ref, {30.0, 0.3, 16.0, 1.3}), v_off, 1e-9,
             "test geometry: without the cap the demand does not depend on the height error");
        std::printf("   cap off at 31.6 m: v_des_eff %.2f m/s (with the cap %.2f m/s)\n", v_off, cap);
    }

    // ---- 3. the floor: never slower than it --------------------------------------------------
    {
        auto c = controller();
        c.set_arrival_axial_cap(1.15, 12.0);
        near(settle(c, engagement), 12.0, 1e-6, "floor 12 m/s");
    }

    // ---- 4. the margin scales the cap --------------------------------------------------------
    {
        auto c = controller();
        c.set_arrival_axial_cap(1.5, 4.0);
        near(settle(c, engagement), 1.5 * 2.0 * 30.0 / 9.0, 1e-6, "margin 1.5");
        auto climb = controller();
        near(settle(climb, Step{30.0, 9.0, 16.0, 4.0}), 1.15 * 4.0 * 30.0 / 9.0, 1e-6,
             "a realized climb of 4 m/s raises the cap");
        auto floor_small = controller();
        near(settle(floor_small, Step{20.0, 20.0, 16.0, 1.3}), 4.0, 1e-6,
             "a cap below the floor (1.15 x 2 x 20 / 20 = 2.3 m/s) is held at 4 m/s");
    }

    // ---- 5. outside the envelope, or with a small height error, the cap does nothing ----------
    {
        auto on = controller();
        auto off = controller();
        off.set_arrival_axial_cap(0.0, 4.0);
        near(settle(on, Step{40.0, 9.0, 16.0, 1.3}), settle(off, Step{40.0, 9.0, 16.0, 1.3}), 1e-9,
             "41 m is outside the 35 m envelope");
        on = controller();
        off = controller();
        off.set_arrival_axial_cap(0.0, 4.0);
        near(settle(on, Step{30.0, 0.4, 16.0, 1.3}), settle(off, Step{30.0, 0.4, 16.0, 1.3}), 1e-9,
             "0.4 m of height error is below the 0.5 m gate");
    }

    // ---- 6. switching the cap off leaves the vertical arrival law on --------------------------
    // Target 5 m above at 8.66 m (range 10 m), closing at 16 m/s and climbing at 5.5 m/s: the
    // vertical arrival law demands 1.4 x 5 x 16 / 10 = 11.2 m/s of climb, more than the proportional
    // 1.5 x 5 = 7.5 m/s, so it changes the thrust (a_z = K_az x (11.2 - 5.5) = 22.7, held at the
    // 12 m/s^2 limit, against 8 m/s^2). With the cap on the closing speed would be held at
    // 1.15 x 5.5 x 8.66 / 5 = 10.95 m/s.
    {
        const Step close{8.66, 5.0, 16.0, 5.5};
        auto cap_off = controller();
        cap_off.set_arrival_axial_cap(0.0, 4.0);
        auto both_off = controller();
        both_off.set_terminal_arrival(0.0, 35.0);
        both_off.set_arrival_axial_cap(0.0, 4.0);
        auto both_on = controller();
        std::vector<double> a, b, c;
        for (int i = 0; i < 150; ++i) {
            a = tick(cap_off, close, i * 0.01);
            b = tick(both_off, close, i * 0.01);
            c = tick(both_on, close, i * 0.01);
        }
        near(a[0] - b[0], 4.0, 1e-6, "the vertical arrival law still adds thrust with the cap off");
        near(cap_off.last_debug_.v_des_eff, both_off.last_debug_.v_des_eff, 1e-9,
             "with the cap off the speed demand is the same as with both laws off");
        near(both_on.last_debug_.v_des_eff, 1.15 * 5.5 * 8.66 / 5.0, 1e-3, "with the cap on it binds at 10.95 m/s");
        (void)c;
    }

    // ---- 7. invalid parameters are refused ---------------------------------------------------
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        bool threw = false;
        try { controller().set_arrival_axial_cap(-0.1, 4.0); } catch (const std::invalid_argument &) { threw = true; }
        require(threw, "a negative margin is refused");
        threw = false;
        try { controller().set_arrival_axial_cap(1.15, -1.0); } catch (const std::invalid_argument &) { threw = true; }
        require(threw, "a negative floor is refused");
        threw = false;
        try { controller().set_arrival_axial_cap(nan, 4.0); } catch (const std::invalid_argument &) { threw = true; }
        require(threw, "a NaN margin is refused");
    }

    std::printf("controller_arrival_axial_cap_test: PASS\n");
    return 0;
}
