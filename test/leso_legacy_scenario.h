#pragma once
// A synthetic engagement for the regression tests of the LESO stack (src/leso_guidance.h), shared
// by the test that pins the legacy configuration and by the program that produced its values.
//
//   g++ -std=c++17 -I/usr/include/eigen3 -I src test/leso_eta_slope_test.cpp -o /tmp/est && /tmp/est
//
// Control ticks 10 ms apart for 9 s (the stamp advances by dt per tick) at a target closing from
// 70 m at 20 m/s; a box every third tick (30 Hz) with 3 % size noise and 2 mrad angle noise; two
// dropouts without frames; a two-frame line-of-sight jump (a detector re-initialisation); an
// ownship closing speed that is NaN on five ticks and +inf on one. Deterministic (an LCG, seed 777).
// (Until 2026-12-01 the stamp advanced 1 s per tick here: every time clamp was exercised and
// nothing of the normal regime.)
#include <cmath>
#include <limits>

#include <Eigen/Dense>

namespace leso_test {

// The output fields LesoOutput had before 2026-12-01 (the eta / b0 source change), in a fixed
// order; the booleans as 0 / 1.
template <class Out>
void legacyFields(const Out& o, double* v)
{
    v[0] = o.a_az; v[1] = o.a_el; v[2] = o.yaw_rate_ff;
    v[3] = o.lam_az; v[4] = o.lam_el; v[5] = o.lam_az_dot; v[6] = o.lam_el_dot;
    v[7] = o.d_az; v[8] = o.d_el; v[9] = o.b0; v[10] = o.eta; v[11] = o.att;
    v[12] = o.sft_active ? 1.0 : 0.0; v[13] = o.a_R_tau; v[14] = o.el_term_full; v[15] = o.vc_own;
    v[16] = o.x2_az_f; v[17] = o.x2_el_f; v[18] = o.eta_ema;
    v[19] = o.innov_az; v[20] = o.innov_el; v[21] = o.gs_az; v[22] = o.gs_el;
    v[23] = o.fed_az; v[24] = o.fed_el; v[25] = o.fed_t; v[26] = o.fed_ok ? 1.0 : 0.0;
    v[27] = o.a_pn_az; v[28] = o.a_bias_az;
}

constexpr int kLegacyFields = 29;

// Resets the stack, feeds it the engagement, and calls onTick(k, out) after every control tick
// whose output is valid.
template <class Stack, class OnTick>
void runEngagement(Stack& st, OnTick onTick)
{
    const double fx = 1057.0613149, W = 1.3, tReset = 100.0;
    st.reset(tReset);
    unsigned state = 777u;
    auto noise = [&state]() { state = state * 1664525u + 1013904223u; return state / 4294967296.0 - 0.5; };
    double t = tReset;
    for (int k = 0; k < 900; ++k) {
        const double tau = k * 0.01, R = std::max(70.0 - 20.0 * tau, 0.5);
        const bool dropout = (k >= 300 && k < 352) || (k >= 610 && k < 640);
        const bool glitch = (k == 500 || k == 503);
        if (k % 3 == 1 && !dropout) {
            const double size = fx * W / R * (1.0 + 0.03 * noise());
            double az = 0.4 + 0.2 * std::sin(0.7 * tau) + 0.002 * noise();
            double el = 0.1 + 0.1 * std::sin(0.4 * tau) + 0.002 * noise();
            if (glitch) {
                az += 0.5;
                el -= 0.3;
            }
            st.visionUpdate(az, el, size, fx, t, t);
        }
        const Eigen::Vector3d aWorld(3.0 * std::sin(0.9 * tau), -2.0 * std::cos(0.5 * tau), 1.5 * std::sin(0.3 * tau));
        double vc = 20.0 * tau / (1.0 + tau);
        if (k >= 700 && k < 705)
            vc = std::nan("");
        if (k == 710)
            vc = std::numeric_limits<double>::infinity();
        const auto out = st.step(t, 0.01, aWorld, 20.0, vc);
        if (out.valid)
            onTick(k, out);
        t += 0.01;
    }
}

// The acceptance profile's values of the parameters that existed before 2026-12-01.
template <class Params>
Params acceptanceParams()
{
    Params p;
    p.quarantine_s = 2.5; p.wo = 8.0; p.N = 5.0; p.N_low = 4.0; p.x2_ctrl_tau = 0.08;
    p.x2_deadband = 0.004; p.a_lat_max = 14.0; p.eta_q = 0.01; p.eta_sigma_frac = 0.15;
    p.sigma_px = 3.0; p.eta_r_floor = 0.01; p.att_eta_on = 0.5; p.atten_floor = 0.4;
    return p;
}

}  // namespace leso_test
