// The elevation command's along-LOS part (LesoInput::el_along_los, node parameter
// leso.el_along_los). With elevation PN as the vertical law (leso.vertical_pn) the command a_el
// is the normal acceleration along e_el; the controller realised only its vertical part
// a_el*cos(el) until 2026-12-16, so the acceleration normal to the LOS in the vertical plane was
// a_el*cos^2(el). With the flag, -a_el*sin(el) is added along the LOS's horizontal direction,
// bounded by LesoInput::a_el_max; both parts are built from ONE rate-limited a_el (the vertical
// part's own slew, a_z_slew_), so the vertical part's dynamics are unchanged up to 60 deg of LOS
// elevation and the two halves cannot point different ways.
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_leso_along_los_test.cpp -o /tmp/lal && /tmp/lal
#include "../src/advanced_hybrid_controller.h"

#include <Eigen/Geometry>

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
    constexpr double G = 9.81;             // the controller's own default (physics.g)
    const double HALF_V = std::atan((960.0 / 1536.0) * std::tan(36.0 * DEG));
    const double RANGE = 15.0;                 // m: the target this far away along +x

    AdvancedHybridController controller(double a_z_slew = 20.0)
    {
        AdvancedHybridController c(5.0, 5.0, 20.0, 65.0, HALF_V,
                                   36.0 * DEG, 0.65, 12.0, true,
                                   0.0, 3.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(2.0, 4.0, 12.0);   // a_z_limit 12.0
        c.set_terminal_arrival(0.0, 35.0);   // arrival laws off: the speed law alone sets a_fwd
        c.set_a_z_slew(a_z_slew);
        return c;
    }

    // A body pitched `nose_down_deg` nose-down (level: the identity).
    Eigen::Matrix3d body(double nose_down_deg = 0.0)
    {
        return Eigen::AngleAxisd(nose_down_deg * DEG, Eigen::Vector3d::UnitY()).toRotationMatrix();
    }

    struct Tick
    {
        double a_along;     // m/s^2, the along-LOS part that was added
        double a_fwd;       // m/s^2, the speed law's own axial command
        double a_z;         // m/s^2, the vertical command (after its slew)
        double tilt_raw;    // rad, forward tilt reference before the FOV / window clamps
    };

    // One tick at time t on a vehicle at RANGE from a target `el` above the horizontal, flying
    // 16 m/s toward it, with attitude R. `los_el` is the controller's own elevation input (it
    // differs from the observer's lam_el wherever the measured sight line and the observer's
    // filtered elevation disagree).
    Tick step(AdvancedHybridController &c, double t, const LesoInput &leso, double el, double los_el,
              const Eigen::Matrix3d &R = Eigen::Matrix3d::Identity())
    {
        const Eigen::Vector3d relative(RANGE * std::cos(el), 0.0, RANGE * std::sin(el));
        c.compute_control(R, 0.0, 0.0, relative,
                          los_el, t, 16.0, 0.0, 0.0, Eigen::Vector3d::Zero(),
                          std::numeric_limits<double>::quiet_NaN(), leso);
        return {c.last_debug_.a_along, c.last_debug_.a_fwd, c.last_debug_.a_z, c.last_debug_.tilt_fwd_raw};
    }

    // One tick, at t = 0, on a fresh controller with attitude R (level by default).
    Tick tick(const LesoInput &leso, double el, const Eigen::Matrix3d &R = Eigen::Matrix3d::Identity())
    {
        auto c = controller();
        return step(c, 0.0, leso, el, el, R);
    }

    LesoInput elevation(double a_el, double el, bool along = false, bool vertical_pn = true,
                        double a_el_max = 12.0)
    {
        LesoInput leso;
        leso.active = true;
        leso.range_valid = true;   // the node has a range in hand only once the observer is active; the
                                   // range-keyed laws (terminal tilt, speed caps) read it - the same code
        leso.a_el = a_el;          // m/s^2 along e_el
        leso.lam_el = el;
        leso.vertical_pn = vertical_pn;
        leso.el_along_los = along;
        leso.a_el_max = a_el_max;
        return leso;
    }
}

int main()
{
    const double EL = 60.0 * DEG;
    // ---- 1. off: nothing is added, and the vertical part alone sets the tilt ---------------------
    // a_el = 5 at 60 deg gives a_z = 5*cos(60) = 2.5, the same vertical command as a_el = 2.5 at a
    // level target; with no along-LOS part the two ticks tilt the craft identically.
    const Tick level = tick(elevation(2.5, 0.0), 0.0);
    const Tick off = tick(elevation(5.0, EL, false), EL);
    near(off.a_along, 0.0, 1e-12, "flag off: no along-LOS part");
    near(off.a_fwd, level.a_fwd, 1e-9, "flag off: the speed law's command is the reference one");
    near(off.a_z, 2.5, 1e-9, "vertical part a_el*cos(el)");
    near(off.tilt_raw, level.tilt_raw, 1e-9, "flag off: the tilt is the vertical part's alone");

    // ---- 2. on: -a_el*sin(el) along the LOS joins the forward acceleration ----------------------
    const Tick on = tick(elevation(5.0, EL, true), EL);
    near(on.a_along, -5.0 * std::sin(EL), 1e-9, "along-LOS part is -a_el*sin(el): a brake from below");
    near(on.a_fwd, level.a_fwd, 1e-9, "the speed law's own command is untouched");
    near(on.a_z, 2.5, 1e-9, "the vertical part is unchanged by the flag");
    near(on.tilt_raw, std::atan2(level.a_fwd - 5.0 * std::sin(EL), 2.5 + G), 1e-9,
         "the thrust vector carries both parts of a_el along e_el");

    // ---- 3. a target below: the same command accelerates forward --------------------------------
    const double DOWN = -45.0 * DEG;
    const Tick below = tick(elevation(5.0, DOWN, true), DOWN);
    near(below.a_along, -5.0 * std::sin(DOWN), 1e-9, "sign follows sin(el): +a_el toward a target below");

    // ---- 4. the bound: LesoInput::a_el_max, both sides -------------------------------------------
    // a_el = 20: the vertical part is 20*cos(60) = 10 (inside its own limit), the along-LOS part
    // would be -20*sin(60) = -17.3 and is held at the bound.
    const Tick bounded = tick(elevation(20.0, EL, true, true, 12.0), EL);
    near(bounded.a_along, -12.0, 1e-9, "the along-LOS part is bounded by a_el_max");
    near(bounded.a_z, 10.0, 1e-9, "... while the vertical part keeps its own value");
    const Tick loose = tick(elevation(20.0, EL, true, true, 40.0), EL);
    near(loose.a_along, -20.0 * std::sin(EL), 1e-9, "a wider bound passes the part unchanged");
    near(loose.a_z, 10.0, 1e-9, "... and the vertical part is the same");
    // ... and towards a target below: +20*sin(60) = +17.3 held at +12.
    const Tick bounded_below = tick(elevation(20.0, -EL, true, true, 12.0), -EL);
    near(bounded_below.a_along, 12.0, 1e-9, "the bound holds on the accelerating side too");
    // The bound is the along-LOS part's alone: with a_el_max = 4 the vertical part stays 10
    // (inside a_z_limit = 12) while the along-LOS part is held at -4.
    const Tick split_bound = tick(elevation(20.0, EL, true, true, 4.0), EL);
    near(split_bound.a_along, -4.0, 1e-9, "a small a_el_max bounds the along-LOS part");
    near(split_bound.a_z, 10.0, 1e-9, "... and not the vertical part (its limit is a_z_limit)");

    // ---- 5. only with elevation PN as the vertical law ------------------------------------------
    const Tick cascade = tick(elevation(5.0, EL, true, false), EL);
    near(cascade.a_along, 0.0, 1e-12, "no along-LOS part while the cascade owns the vertical law");

    // ---- 6. a level target: the part vanishes with sin(el) --------------------------------------
    const Tick flat = tick(elevation(5.0, 0.0, true), 0.0);
    near(flat.a_along, 0.0, 1e-12, "level target: no along-LOS part");

    // ---- 7. the part is built from the OBSERVER's lam_el, the vertical part's own elevation ------
    // (not the controller's los_el input, which the cascade's additive el term uses).
    {
        auto c = controller();
        const Tick observer_el = step(c, 0.0, elevation(5.0, EL, true), EL, 50.0 * DEG);
        near(observer_el.a_along, -5.0 * std::sin(EL), 1e-9, "a_along = -a_el*sin(lam_el)");
        near(observer_el.a_z, 5.0 * std::cos(EL), 1e-9, "the vertical part uses the same lam_el");
    }

    // ---- 8. one rate limit on a_el: the vertical part's own slew, a_z_slew_ = 20 m/s^3 here ---------
    {
        auto c = controller(20.0);
        const Tick first = step(c, 0.0, elevation(10.0, EL, true), EL, EL);
        near(first.a_along, -10.0 * std::sin(EL), 1e-9, "first tick: the part is there at once");
        // a_el reverses +10 -> -10. The scalar moves a_z_slew*dt / cos(el) = 4 m/s^2 in 0.1 s, to
        // +6: the vertical part moves exactly a_z_slew*dt (5 -> 3, what its own slew allowed
        // before the flag), and the along-LOS part is -6*sin(el) - the two still add up to a_el
        // along e_el: nothing leaks along the LOS.
        const Tick reversed = step(c, 0.1, elevation(-10.0, EL, true), EL, EL);
        near(reversed.a_z, 10.0 * std::cos(EL) - 20.0 * 0.1, 1e-9, "reversal: a_z moved a_z_slew*dt, as before the flag");
        near(reversed.a_along, -6.0 * std::sin(EL), 1e-9, "... and the along-LOS part follows the same limited a_el");
        near(reversed.a_z * std::sin(EL) + reversed.a_along * std::cos(EL), 0.0, 1e-9,
             "no acceleration leaks along the LOS during the reversal");
        near(reversed.a_z * std::cos(EL) - reversed.a_along * std::sin(EL), 6.0, 1e-9,
             "the normal acceleration in the vertical plane is the limited a_el");
        // The limit sits on the SCALAR, before the split: at 70 deg (cos floored at 0.5) the same
        // 0.1 s reversal moves a_z by a_z_slew*dt/cos(70)*cos(70) = 1.37 m/s^2, less than a_z's own
        // slew would allow from the raw command (2.0): the vertical part follows the limited a_el.
        auto d = controller(20.0);
        const double STEEP = 70.0 * DEG;
        step(d, 0.0, elevation(10.0, STEEP, true), STEEP, STEEP);
        const Tick steep = step(d, 0.1, elevation(-10.0, STEEP, true), STEEP, STEEP);
        near(steep.a_z, 10.0 * std::cos(STEEP) - (20.0 / 0.5) * 0.1 * std::cos(STEEP), 1e-9,
             "steep LOS: the vertical part moves with the limited a_el, not with its own slew alone");
        // 0.8 s on it has been allowed 32 m/s^2: the new command (16 m/s^2 away) is reached.
        const Tick later = step(c, 0.9, elevation(-10.0, EL, true), EL, EL);
        near(later.a_along, 10.0 * std::sin(EL), 1e-9, "it reaches the new command once the slew allows");
        // a gap over 1 s is not a slew interval (as for a_z): the part jumps to its command,
        // however far that is (-10 -> -60 in a_el; a 1.05 s window of 42 m/s^2 would stop it at -52).
        const Tick after_gap = step(c, 1.95, elevation(-60.0, EL, true, true, 60.0), EL, EL);
        near(after_gap.a_along, 60.0 * std::sin(EL), 1e-9, "after a gap over 1 s the part follows at once");
    }

    // ---- 9. the elevation law dropped for a frame: the command ramps out, it does not step off ----
    {
        auto c = controller(20.0);
        step(c, 0.0, elevation(10.0, EL, true), EL, EL);
        // one rejected frame, 33 ms: the limited a_el moves a_z_slew*dt / cos(el) towards 0
        // (a_z, held by its slew over the same tick, moves at most a_z_slew*dt).
        const Tick dropped = step(c, 0.033, elevation(10.0, EL, true, false), EL, EL);
        near(dropped.a_along, -(10.0 - (20.0 / std::cos(EL)) * 0.033) * std::sin(EL), 1e-9,
             "one dropped frame: a_z_slew*dt/cos(el) towards 0");
        // vision gone for good: 0.5 s later the part is back at 0.
        const Tick gone = step(c, 0.533, elevation(10.0, EL, true, false), EL, EL);
        near(gone.a_along, 0.0, 1e-9, "ramps to 0 while the elevation law is dropped");
    }

    // ---- 10. the rate limit follows a_z_slew_: disabled (<= 0), the part is the raw command -----------
    {
        auto c = controller(0.0);
        step(c, 0.0, elevation(10.0, EL, true), EL, EL);
        const Tick reversed = step(c, 0.02, elevation(-10.0, EL, true), EL, EL);
        near(reversed.a_along, 10.0 * std::sin(EL), 1e-9, "a_z_slew <= 0: no rate limit");
        near(reversed.a_z, -10.0 * std::cos(EL), 1e-9, "... on the vertical part either");
    }

    // ---- 11. the flag turned off resets the limit: nothing survives into the vertical-only law ---------
    {
        auto c = controller(20.0);
        step(c, 0.0, elevation(10.0, EL, true), EL, EL);
        const Tick off_again = step(c, 0.1, elevation(10.0, EL, false), EL, EL);
        near(off_again.a_along, 0.0, 1e-12, "flag off after on: no along-LOS part");
        // ... and its state is forgotten: a fresh first tick appears at once (a stale +10 would
        // have been slewn to +6, i.e. -5.2, instead).
        const Tick on_again = step(c, 0.2, elevation(-10.0, EL, true), EL, EL);
        near(on_again.a_along, 10.0 * std::sin(EL), 1e-9, "... and its state is forgotten (starts afresh)");
    }

    // ---- 12. reset_dynamic_state() forgets the rate-limit state ------------------------------------
    {
        auto c = controller(20.0);
        step(c, 0.0, elevation(10.0, EL, true), EL, EL);
        c.reset_dynamic_state();
        const Tick fresh = step(c, 0.1, elevation(-10.0, EL, true), EL, EL);
        near(fresh.a_along, 10.0 * std::sin(EL), 1e-9, "after reset the part starts from its command");
    }

    // ---- 13. nose-down gate: in the deep-pitch regime a BACKWARD part is withheld, the vertical
    // part and forward parts are not (the thrust-azimuth budget would rotate a backward horizontal
    // command forward there).
    {
        const double EL_DOWN = -50.0 * DEG;          // the target below the craft: a_el < 0 brakes
        // (-a_el*sin(el) = 5*sin(-50 deg) = -3.83 m/s^2, a backward horizontal command)
        const LesoInput brake = elevation(-5.0, EL_DOWN, true);
        const Tick level_body = tick(brake, EL_DOWN);
        near(level_body.a_along, 5.0 * std::sin(EL_DOWN), 1e-9, "level body: the brake is delivered (-a_el*sin(el) < 0)");
        near(level_body.a_z, -5.0 * std::cos(EL_DOWN), 1e-9, "level body: vertical part a_el*cos(el)");
        const Tick diving = tick(brake, EL_DOWN, body(55.0));
        near(diving.a_along, 0.0, 1e-12, "55 deg nose-down (past 48.6 deg): the along-LOS part is withheld");
        near(diving.a_z, -5.0 * std::cos(EL_DOWN), 1e-9, "... the vertical part is not");
        // ... on the ticks after the gate has shut too (the gate is read one tick later there)
        auto d2 = controller();
        step(d2, 0.0, brake, EL_DOWN, EL_DOWN, body(55.0));
        const Tick diving_on = step(d2, 0.02, brake, EL_DOWN, EL_DOWN, body(55.0));
        near(diving_on.a_along, 0.0, 1e-12, "55 deg nose-down, gate shut: still no along-LOS part");
        near(diving_on.a_z, -5.0 * std::cos(EL_DOWN), 1e-9, "55 deg nose-down, gate shut: the vertical part still is");
        // ... and only the BACKWARD part is withheld: a forward one (a_el > 0 toward a target below:
        // -a_el*sin(el) = +3.83 m/s^2) is not rotated by the budget and is delivered there too
        const Tick diving_forward = tick(elevation(5.0, EL_DOWN, true), EL_DOWN, body(55.0));
        near(diving_forward.a_along, -5.0 * std::sin(EL_DOWN), 1e-9,
             "55 deg nose-down: a forward along-LOS part is delivered");
        near(diving_forward.a_z, 5.0 * std::cos(EL_DOWN), 1e-9, "... with its vertical part");
        // hysteresis 0.75 / 0.70: back at 46 deg it stays withheld, at 43 deg it returns
        auto c = controller();
        step(c, 0.0, brake, EL_DOWN, EL_DOWN, body(55.0));
        near(step(c, 0.02, brake, EL_DOWN, EL_DOWN, body(46.0)).a_along, 0.0, 1e-12, "46 deg: still withheld");
        near(step(c, 0.04, brake, EL_DOWN, EL_DOWN, body(43.0)).a_along, 5.0 * std::sin(EL_DOWN), 1e-9,
             "43 deg: back");
        // nose-up, however steep, is not that regime
        near(tick(elevation(10.0, EL, true), EL, body(-60.0)).a_along, -10.0 * std::sin(EL), 1e-9,
             "60 deg nose-up: delivered");
    }

    std::printf("controller_leso_along_los_test: PASS\n");
    return 0;
}
