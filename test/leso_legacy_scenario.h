#pragma once
// The acceptance profile's parameter values for the regression tests of the LESO stack
// (src/leso_guidance.h); leso_eta_slope_test.cpp runs its tracker-mark test of the stack on them.
//
//   g++ -std=c++17 -I/usr/include/eigen3 -I src test/leso_eta_slope_test.cpp -o /tmp/est && /tmp/est

namespace leso_test {

// The acceptance profile's values of the parameters that existed before 2026-12-01.
template <class Params>
Params acceptanceParams()
{
    Params p;
    p.quarantine_s = 2.5; p.wo = 8.0; p.N = 5.0; p.N_low = 4.0; p.x2_ctrl_tau = 0.08;
    p.x2_deadband = 0.004; p.a_lat_max = 14.0; p.att_eta_on = 0.5; p.atten_floor = 0.4;
    return p;
}

}  // namespace leso_test
