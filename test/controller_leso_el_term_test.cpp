// Cap of the observer's additive vertical term (LesoInput::el_term_max, node parameter
// leso.el_term_max). In the additive mode (leso.vertical_pn = false) the elevation channel's
// command enters the vertical acceleration as a term ramped in inside the terminal band and
// clamped to +-(leso.el_term_max). The parameter was declared by the node but never read until
// 2026-11-30, so the clamp always ran at the member default 3.0 m/s^2.
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_leso_el_term_test.cpp -o /tmp/let && /tmp/let
#include "../src/advanced_hybrid_controller.h"

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>

namespace
{
    void near(double got, double want, double tol, const char *message)
    {
        if (!(std::abs(got - want) <= tol)) {
            char buffer[160];
            std::snprintf(buffer, sizeof(buffer), "%s (got %.6f, want %.6f)", message, got, want);
            throw std::runtime_error(buffer);
        }
    }

    constexpr double DEG = M_PI / 180.0;
    const double HALF_V = std::atan((960.0 / 1536.0) * std::tan(36.0 * DEG));
    const double RANGE = 15.0;                 // m: half-way into the 30 m terminal band
    const double RAMP = (30.0 - RANGE) / 30.0; // the additive term's ramp at that range: 0.5

    AdvancedHybridController controller()
    {
        AdvancedHybridController c(5.0, 5.0, 20.0, 65.0, HALF_V,
                                   36.0 * DEG, 0.65, 12.0, true,
                                   0.0, 3.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(2.0, 4.0, 12.0);
        c.set_terminal_arrival(0.0, 35.0);   // arrival laws off: the cascade asks for no climb
        return c;
    }

    // Collective throttle of one tick on a level vehicle flying straight at a co-altitude target
    // RANGE metres away, climbing at the rate the cascade asks for (none).
    double tick(AdvancedHybridController &c, double t, const LesoInput &leso)
    {
        const Eigen::Vector3d relative(RANGE, 0.0, 0.0);
        const std::vector<double> cmd = c.compute_control(
            Eigen::Matrix3d::Identity(), 0.0, 0.0, relative,
            0.0, t, 16.0, 0.0, 0.0, Eigen::Vector3d::Zero(),
            std::numeric_limits<double>::quiet_NaN(), leso);
        return cmd[0];
    }

    LesoInput elevation(double a_el, double el_term_max, bool vertical_pn = false)
    {
        LesoInput leso;
        leso.active = true;
        leso.range_valid = true;   // the node has a range in hand only once the observer is active; the
                                   // terminal band's ramp is keyed on it (the law is the same code)
        leso.a_el = a_el;          // m/s^2 along e_el; at zero elevation all of it is vertical
        leso.lam_el = 0.0;
        leso.el_term_max = el_term_max;
        leso.vertical_pn = vertical_pn;
        return leso;
    }

    // Vertical acceleration the LESO input adds, once the slew limiter has settled: throttle
    // is (a_z + g) on a level vehicle, so the difference to the same tick without the input.
    double addedVertical(const LesoInput &leso)
    {
        auto with = controller();
        auto without = controller();
        double a = 0.0, b = 0.0;
        for (int i = 0; i < 150; ++i) {
            a = tick(with, i * 0.01, leso);
            b = tick(without, i * 0.01, LesoInput());
        }
        return a - b;
    }
}

int main()
{
    // ---- 1. the cap follows the parameter ------------------------------------------------------
    near(addedVertical(elevation(10.0, 3.0)), RAMP * 3.0, 1e-6, "el_term_max 3.0 caps a 10 m/s^2 term at 3");
    near(addedVertical(elevation(10.0, 1.0)), RAMP * 1.0, 1e-6, "el_term_max 1.0 caps it at 1");
    near(addedVertical(elevation(10.0, 0.0)), 0.0, 1e-9, "el_term_max 0 removes the additive term");
    near(addedVertical(elevation(-10.0, 1.0)), -RAMP * 1.0, 1e-6, "the cap is symmetric");

    // ---- 2. it only limits: a smaller command passes unchanged -----------------------------------
    near(addedVertical(elevation(0.8, 1.0)), RAMP * 0.8, 1e-6, "a term below the cap is not scaled");
    near(addedVertical(elevation(0.8, 3.0)), RAMP * 0.8, 1e-6, "... whatever the cap");

    // ---- 3. as the vertical law (vertical_pn) the elevation channel is capped by the vertical
    //         acceleration limit instead: the parameter has no role there --------------------------
    near(addedVertical(elevation(10.0, 1.0, true)), 10.0, 1e-6, "vertical_pn: full command, cap 1");
    near(addedVertical(elevation(10.0, 3.0, true)), 10.0, 1e-6, "vertical_pn: full command, cap 3");

    std::printf("controller_leso_el_term_test: PASS\n");
    return 0;
}
