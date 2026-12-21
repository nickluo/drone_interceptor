// The leso backend's scale-free relative vector and speed laws (2026-12-21; LesoInput::range_valid
// in src/advanced_hybrid_controller.h). With guidance.backend = leso the node hands
// the controller a relative vector whose direction is the measured line of sight and whose magnitude
// is the scale-free range (ownship closing speed / optical expansion), or leso::kRangeUnknown along
// the sight line while none is in hand. No pixel threshold gates anything geometric on that backend,
// so the command does not depend on the box size; the range-keyed laws read the scale-free range
// when it is trusted, and the launch-phase speed law applies while it is not.
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_scale_free_test.cpp -o /tmp/csft && /tmp/csft
#include "../src/advanced_hybrid_controller.h"
#include "../src/leso_guidance.h"

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>

namespace
{
    int checks = 0;

    void require(bool condition, const char *message)
    {
        ++checks;
        if (!condition)
            throw std::runtime_error(message);
    }

    void near(double got, double want, double tol, const char *message)
    {
        ++checks;
        if (!(std::abs(got - want) <= tol)) {
            char buffer[200];
            std::snprintf(buffer, sizeof(buffer), "%s (got %.9f, want %.9f)", message, got, want);
            throw std::runtime_error(buffer);
        }
    }

    constexpr double DEG = M_PI / 180.0;
    const double G = 9.80665;
    const double HALF_V = std::atan((480.0 / 1057.0613149));      // the simulator camera: 1536x960, 72 deg
    const double K_FWD = 1.5;
    const double SLOPE = 1.4554137179594566;                       // the profile's image speed slope
    const double NaN = std::numeric_limits<double>::quiet_NaN();

    // The controller as the node configures it for the vehicle profile (a level craft, a target on
    // the +x axis), with the leso backend's three range-law settings.
    AdvancedHybridController vehicle(double v_des = 40.0, double cap_factor = 0.5)
    {
        AdvancedHybridController c(3.5, 5.0, 5.0, v_des, 65.0, HALF_V,
                                   36.0 * DEG, 0.65, 12.0, true,
                                   0.0, 3.0, 5.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_g(G);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(K_FWD, 4.0, 25.0, 0.1, 0.3, 15.0, 80.0);
        c.set_terminal_arrival(1.4, 35.0);
        c.set_arrival_axial_cap(0.0, 4.0);
        c.set_terminal_speed_floor(12.0, 40.0, 0.6);
        c.set_turn_radius_cap_factor(cap_factor);
        c.set_axial_deadband(0.05);
        c.set_lateral_tilt_attenuation(65.0, 85.0);
        c.set_lateral_bank_attenuation(45.0, 60.0);
        c.set_max_yaw_rate(0.15);
        c.set_range_smooth_tc(0.3);
        c.set_apn_gain(0.6, 40.0);
        c.set_visual_speed_gain(0.0, 11.0);                       // the profile's image cap floor (px form off)
        c.set_scale_free_speed_laws(SLOPE, 18.0, 34.0);
        return c;
    }

    // One tick of the leso backend: the craft level, flying at v_fwd along the sight line, the
    // target on the +x axis at the scale-free range (kRangeUnknown while there is none).
    struct Frame {
        double range = 50.0;
        bool valid = true;
        bool active = true;            // the observer out of its launch quarantine
        double v_fwd = 10.0;
        double bbox = 40.0;            // px
        double los_rate = 0.0;
        // (set by name) hand `range` as the magnitude although there is no valid range: the
        // flag, not the magnitude, is what the laws read
        bool raw_magnitude = false;
    };

    std::vector<double> tick(AdvancedHybridController &c, double t, const Frame &f)
    {
        LesoInput in;
        in.backend = true;
        in.active = f.active;
        in.range_valid = f.valid;
        in.vertical_pn = f.active;
        in.a_az = 2.0;
        in.a_el = 0.5;
        in.lam_el = 0.0;
        in.pn_n = 5.0;
        const Eigen::Vector3d relative(((f.valid || f.raw_magnitude) ? f.range : leso::kRangeUnknown), 0.0, 0.0);
        return c.compute_control(Eigen::Matrix3d::Identity(), 0.0, 0.0, relative, Eigen::Vector3d::Zero(),
                                 0.0, t, f.v_fwd, f.bbox, 0.0, 0.0, f.los_rate, Eigen::Vector3d::Zero(),
                                 NaN, false, false, in, Eigen::Vector3d(f.v_fwd, 0.0, 0.0));
    }

    double turn_cap(double range, double factor = 0.5, double tilt_deg = 65.0)
    {
        return factor * std::sqrt(G * std::tan(tilt_deg * DEG) * range);
    }

    bool finite4(const std::vector<double> &v)
    {
        return v.size() == 4 && std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]) && std::isfinite(v[3]);
    }
}

int main()
{
    const double unknown_cap = leso::kRangeUnknown;

    // ---- 1. the command does not depend on the box size --------------------------------------
    // the same sight line, range and speed with boxes 8, 40 and 200 px wide: in the quarantine
    // (legacy law, unknown range), in the quarantine with a valid range, and engaged
    for (const Frame base : {Frame{60.0, false, false, 10.0}, Frame{60.0, true, false, 10.0},
                             Frame{50.0, true, true, 10.0}, Frame{20.0, true, true, 12.0}}) {
        std::vector<double> first;
        for (double bbox : {8.0, 40.0, 200.0}) {
            AdvancedHybridController c = vehicle();
            Frame f = base;
            f.bbox = bbox;
            f.los_rate = 0.05;
            std::vector<double> last;
            for (int i = 0; i < 120; ++i)
                last = tick(c, i * 0.01, f);
            require(finite4(last), "1: finite commands");
            if (first.empty())
                first = last;
            else
                require(last == first, "1: the command is the same for boxes 8, 40 and 200 px wide");
        }
    }
    // ...and not on the legacy pixel gain either: with the px form configured (the imm_ukf
    // backend's) the leso backend's command is the same
    {
        std::vector<double> a, b;
        AdvancedHybridController ca = vehicle(), cb = vehicle();
        cb.set_visual_speed_gain(2000.0, 11.0);
        Frame f = Frame{20.0, true, true, 12.0, 600.0};      // 600 px: the px cap would be 3.3 m/s
        for (int i = 0; i < 150; ++i) {
            a = tick(ca, i * 0.01, f);
            b = tick(cb, i * 0.01, f);
        }
        near(ca.last_debug_.v_des_eff, 12.0, 1e-9, "1: the terminal floor holds (the px form would cap at 11)");
        require(a == b, "1: a configured pixel gain does not reach the leso backend");
    }

    // ---- 2. the launch phase: the range is not (yet) trusted ---------------------------------
    // no valid range, observer in its quarantine: the speed demand is the quarantine ceiling, not v_des
    {
        AdvancedHybridController c = vehicle();
        Frame f = Frame{50.0, false, false, 10.0, 40.0};
        std::vector<double> cmd;
        for (int i = 0; i < 150; ++i)
            cmd = tick(c, i * 0.01, f);
        require(finite4(cmd), "2: finite commands while the range is unknown");
        near(c.last_debug_.v_des_eff, 18.0, 1e-12, "2: v_des_eff is the launch speed ceiling, not v_des");
        // the axial law runs at the launch quarantine's 0.88 floor: a_fwd = K_fwd (v_des_eff (1 - 0.88) - deadband)
        near(c.last_debug_.a_fwd, K_FWD * (18.0 * 0.12 - 0.05), 1e-9, "2: a_fwd at the 0.88 speed floor on the launch ceiling");
        AdvancedHybridController c20 = vehicle(20.0);
        Frame f20 = f;
        for (int i = 0; i < 150; ++i)
            tick(c20, i * 0.01, f20);
        near(c20.last_debug_.v_des_eff, 18.0, 1e-12, "2: ...also with v_des 20");
        // no launch ceiling configured: the cruise ceiling alone
        AdvancedHybridController c0 = vehicle();
        c0.set_scale_free_speed_laws(SLOPE, 0.0, 34.0);
        for (int i = 0; i < 150; ++i)
            tick(c0, i * 0.01, f);
        near(c0.last_debug_.v_des_eff, 40.0, 1e-12, "2: launch ceiling 0: v_des_eff is v_des");
    }
    // the flag decides, not the magnitude: a 12 m magnitude handed with range_valid false (the
    // node hands kRangeUnknown instead; this proves the laws do not look at the number) caps and
    // floors nothing - and is not smoothed into the axial EMA: the first valid tick seeds it
    {
        AdvancedHybridController c = vehicle();
        Frame f = Frame{12.0, false, false, 10.0};     // a range that would cap and floor the speed
        f.raw_magnitude = true;
        std::vector<double> cmd;
        for (int i = 0; i < 150; ++i)
            cmd = tick(c, i * 0.01, f);
        require(finite4(cmd), "2: finite commands with a range that is not valid");
        near(c.last_debug_.v_des_eff, 18.0, 1e-12, "2: a magnitude without the flag caps nothing: the quarantine ceiling");
        f.valid = true;                                          // the quarantine ends; the range jumps to 60 m
        f.range = 60.0;
        tick(c, 1.5, f);
        near(c.last_debug_.v_des_eff, std::min(40.0, turn_cap(60.0)), 1e-9,
             "2: the first trusted tick seeds the axial range EMA (no trace of the earlier range)");
    }
    // a trusted range, half a second without one, another trusted range: the first trusted
    // tick after the gap seeds the axial range EMA again (nothing of the 60 m carries over)
    {
        AdvancedHybridController c = vehicle();
        Frame f = Frame{60.0, true, true, 10.0, 40.0};
        for (int i = 0; i < 100; ++i)
            tick(c, i * 0.01, f);
        near(c.last_debug_.v_des_eff, turn_cap(60.0), 1e-9, "2: trusted at 60 m");
        f.valid = false;
        f.valid = false;
        for (int i = 100; i < 150; ++i)
            tick(c, i * 0.01, f);
        near(c.last_debug_.v_des_eff, 18.0, 1e-12, "2: half a second without a range: the launch ceiling again");
        f = Frame{20.0, true, true, 10.0, 40.0};
        tick(c, 1.5, f);
        near(c.last_debug_.v_des_eff, 12.0, 1e-9,
             "2: the first trusted tick after a short gap seeds the range EMA (no carry from 60 m)");
    }
    // the quarantine law's target-acceleration reconstruction is not fed the unknown-range
    // sentinel (a sentinel there made |atp| ~1e3, and the 0.88 speed floor for the rest of the
    // flight): once engaged with the range still unknown, its memory holds what the two range-free
    // terms make - zero for a steady sight line, 2 x LOS rate x closing speed for a turning one
    for (const double rate : {0.0, 0.05}) {
        AdvancedHybridController c = vehicle();
        Frame f = Frame{50.0, false, false, 10.0, 40.0, rate};
        for (int i = 0; i < 150; ++i)
            tick(c, i * 0.01, f);
        f.active = true;                                      // the observer takes over; still no range
        f.los_rate = 0.0;
        for (int i = 150; i < 200; ++i)
            tick(c, i * 0.01, f);
        near(c.last_debug_.v_des_eff, 18.0, 1e-12, "2: engaged without a range: still the launch ceiling");
        const double frac = (2.0 * rate * 10.0 > 0.5) ? 0.88 : 0.8;
        near(c.last_debug_.a_fwd, K_FWD * (18.0 * (1.0 - frac) - 0.05), 1e-9,
             "2: engaged without a range: the speed floor its range-free reconstruction selects");
    }

    // ...with the sight line turning in the quarantine (its rate stepping up, then off): the
    // range-free terms alone select the level - 0.8 for a slow craft. (The unknown-range sentinel
    // in the range term made |atp| ~1e3, and the 0.88 floor for the rest of the flight.)
    {
        AdvancedHybridController c = vehicle();
        Frame f = Frame{50.0, false, false, 3.0, 40.0, 0.0};
        for (int i = 0; i < 100; ++i)
            tick(c, i * 0.01, f);
        f.los_rate = 0.05;
        for (int i = 100; i < 200; ++i)
            tick(c, i * 0.01, f);
        f.active = true;
        f.los_rate = 0.0;
        for (int i = 200; i < 250; ++i)               // the axial jerk limit (12 m/s^3) takes 0.2 s to change a_fwd
            tick(c, i * 0.01, f);
        near(c.last_debug_.a_fwd, K_FWD * (18.0 * 0.20 - 0.05), 1e-9,
             "2: a sight line that turned in the quarantine, a slow craft: still the 0.8 floor");
    }
    // engaged without a range and turning: no lateral speed is known (0.8); the sentinel's would
    // have made it 0.82
    {
        AdvancedHybridController c = vehicle();
        Frame f = Frame{50.0, false, false, 3.0, 40.0, 0.0};
        for (int i = 0; i < 150; ++i)
            tick(c, i * 0.01, f);
        f.active = true;
        f.los_rate = 0.05;
        for (int i = 150; i < 300; ++i)
            tick(c, i * 0.01, f);
        near(c.last_debug_.a_fwd, K_FWD * (18.0 * 0.20 - 0.05), 1e-9,
             "2: engaged, turning, no range: the 0.8 floor (2 x 0.05 x 3 m/s is under the 0.88 level)");
    }
    // the quarantine law's APN acts inside its range gate on the valid scale-free range - a
    // target 20 m off at the launch: as with the gate off, and not as without APN
    {
        const Frame f = Frame{20.0, true, false, 3.0, 40.0, 0.30};     // 2 x 0.3 x 3 = 1.8 m/s^2
        AdvancedHybridController gated = vehicle(), always = vehicle(), never = vehicle();
        always.set_apn_gain(0.6, 0.0);
        never.set_apn_gain(0.0, 40.0);
        double a = 0.0, b = 0.0, n = 0.0;
        for (int i = 0; i < 120; ++i) {
            tick(gated, i * 0.01, f);
            tick(always, i * 0.01, f);
            tick(never, i * 0.01, f);
            a = gated.last_debug_.a_lat;
            b = always.last_debug_.a_lat;
            n = never.last_debug_.a_lat;
        }
        near(a, b, 1e-9, "2: APN inside the gate on the valid scale-free range");
        near(a - n, 0.6 * 2.0 * 0.30 * 3.0, 1e-9, "2: the APN term is K_apn x 2 x LOS rate x closing speed (no range term once the rate is steady)");
    }
    // ...without a valid range the gate stays shut and the range term is left out: no APN at all
    {
        Frame f = Frame{20.0, false, false, 3.0, 40.0, 0.30};          // the same numbers, no valid range
        f.raw_magnitude = true;                                          // (20 m would be inside the gate)
        AdvancedHybridController gated = vehicle(), never = vehicle();
        never.set_apn_gain(0.0, 40.0);
        double a = 0.0, n = 0.0;
        for (int i = 0; i < 120; ++i) {
            tick(gated, i * 0.01, f);
            tick(never, i * 0.01, f);
            a = gated.last_debug_.a_lat;
            n = never.last_debug_.a_lat;
        }
        near(a, n, 1e-9, "2: no valid range: the APN gate is shut and the range term is left out");
    }
    // ...and a valid range 60 m off: outside the gate, no APN
    {
        const Frame f = Frame{60.0, true, false, 3.0, 40.0, 0.30};
        AdvancedHybridController gated = vehicle(), never = vehicle();
        never.set_apn_gain(0.0, 40.0);
        double a = 0.0, n = 0.0;
        for (int i = 0; i < 120; ++i) {
            tick(gated, i * 0.01, f);
            tick(never, i * 0.01, f);
            a = gated.last_debug_.a_lat;
            n = never.last_debug_.a_lat;
        }
        near(a, n, 1e-9, "2: a valid range outside the 40 m gate: no APN");
    }

    // ---- 3. the trusted range drives the caps ------------------------------------------------------
    {
        for (double range : {60.0, 50.0, 40.0, 31.0}) {
            AdvancedHybridController c = vehicle();
            AdvancedHybridController c20 = vehicle(20.0);
            Frame f = Frame{range, true, true, 10.0, 40.0};
            for (int i = 0; i < 100; ++i) {
                tick(c, i * 0.01, f);
                tick(c20, i * 0.01, f);
            }
            near(c.last_debug_.v_des_eff, turn_cap(range), 1e-9, "3: v_des_eff is the turn-radius cap on the scale-free range");
            near(c20.last_debug_.v_des_eff, std::min(20.0, turn_cap(range)), 1e-9, "3: ...bounded by v_des");
        }
        // the axial EMA follows a range step by dt / tc
        AdvancedHybridController c = vehicle();
        Frame f = Frame{50.0, true, true, 10.0, 40.0};
        for (int i = 0; i < 100; ++i)
            tick(c, i * 0.01, f);
        f.range = 30.0;
        tick(c, 1.0, f);
        near(c.last_debug_.v_des_eff, turn_cap(50.0 + (0.01 / 0.3) * (30.0 - 50.0)), 1e-9,
             "3: the cap reads the 0.3 s range EMA");
    }
    // the terminal speed floor: allowed inside terminal_speed_range (34 m), not outside. 20 m:
    // the turn cap (68 deg of tilt inside the 30 m terminal band) is 11.03 m/s, below the floor
    {
        const double cap20 = turn_cap(20.0, 0.5, 68.0);
        AdvancedHybridController c = vehicle();
        Frame f = Frame{20.0, true, true, 10.0, 20.0};       // a 20 px box: below the old 40 px gate
        for (int i = 0; i < 100; ++i)
            tick(c, i * 0.01, f);
        near(c.last_debug_.v_des_eff, 12.0, 1e-9, "3: inside 34 m the floor holds the speed at 12 (box 20 px)");
        AdvancedHybridController shut = vehicle();
        shut.set_scale_free_speed_laws(SLOPE, 18.0, 18.0);
        for (int i = 0; i < 100; ++i)
            tick(shut, i * 0.01, f);
        near(shut.last_debug_.v_des_eff, cap20, 1e-9, "3: outside an 18 m gate the cap stands");
        AdvancedHybridController never = vehicle();
        never.set_scale_free_speed_laws(SLOPE, 18.0, 0.0);
        for (int i = 0; i < 100; ++i)
            tick(never, i * 0.01, f);
        near(never.last_debug_.v_des_eff, cap20, 1e-9, "3: terminal_speed_range 0: the floor never engages");
        AdvancedHybridController big = vehicle();
        for (int i = 0; i < 100; ++i) {
            Frame g = f;
            g.bbox = 400.0;                                       // a 400 px box: the old gate would say "large"
            tick(big, i * 0.01, g);
        }
        near(big.last_debug_.v_des_eff, 12.0, 1e-9, "3: the box size does not open or shut the gate");
        AdvancedHybridController turning = vehicle();
        Frame g = f;
        g.los_rate = 0.7;                                         // above the 0.6 rad/s condition
        for (int i = 0; i < 100; ++i)
            tick(turning, i * 0.01, g);
        near(turning.last_debug_.v_des_eff, cap20, 1e-9, "3: a large LOS rate keeps the cap");
    }
    // the image speed cap is the slope x the scale-free range (the pixel gain is not used)
    {
        AdvancedHybridController on = vehicle(40.0, 1.0), off = vehicle(40.0, 1.0);
        off.set_scale_free_speed_laws(0.0, 18.0, 0.0);
        on.set_scale_free_speed_laws(SLOPE, 18.0, 0.0);
        Frame f = Frame{6.0, true, true, 10.0, 300.0};      // turn cap 12.06 (68 deg); slope x R = 8.73
        for (int i = 0; i < 100; ++i) {
            tick(on, i * 0.01, f);
            tick(off, i * 0.01, f);
        }
        near(off.last_debug_.v_des_eff, turn_cap(6.0, 1.0, 68.0), 1e-9, "3: slope off: the turn cap alone");
        near(on.last_debug_.v_des_eff, 11.0, 1e-9, "3: the image cap floors at visual_speed_floor (11 m/s) over the slope x range");
        f.range = 9.0;                                            // slope x R = 13.1 against the turn cap 14.78
        for (int i = 100; i < 200; ++i)                           // (the turn cap reads the range EMA: let it settle)
            tick(on, i * 0.01, f);
        near(on.last_debug_.v_des_eff, SLOPE * 9.0, 1e-9, "3: the image cap is the slope x the scale-free range");
    }

    // ---- 4. the dither is off on the leso backend, on on the imm_ukf backend -------------------------
    {
        AdvancedHybridController leso = vehicle(), legacy = vehicle();
        Frame f = Frame{60.0, false, false, 10.0, 20.0, 0.05};
        double t = 0.17;                                          // the 0.3 Hz dither is not at a zero here
        std::vector<double> a = tick(leso, t, f);
        LesoInput in;                                             // the legacy law on the imm_ukf backend
        const Eigen::Vector3d relative(60.0, 0.0, 0.0);
        const std::vector<double> b = legacy.compute_control(
            Eigen::Matrix3d::Identity(), 0.0, 0.0, relative, Eigen::Vector3d::Zero(), 0.0, t, f.v_fwd, f.bbox, 0.0, 0.0,
            f.los_rate, Eigen::Vector3d::Zero(), NaN, false, false, in, Eigen::Vector3d(f.v_fwd, 0.0, 0.0));
        near(leso.last_debug_.a_lat, 2.0 * 12.0 * 0.05, 1e-9, "4: leso backend, quarantine: the lateral law without the dither");
        near(legacy.last_debug_.a_lat, 2.0 * 12.0 * 0.05 + 0.1 * std::sin(2.0 * M_PI * 0.3 * t), 1e-9,
             "4: imm_ukf backend: the dither is in the lateral command as before");
        (void)a; (void)b; (void)unknown_cap;
    }

    // ---- 5. the flags are the leso backend's: the imm_ukf backend ignores them -----------------------
    {
        AdvancedHybridController plain = vehicle(), flagged = vehicle();
        Frame f = Frame{20.0, true, true, 12.0, 60.0, 0.05};
        const Eigen::Vector3d relative(20.0, 0.0, 0.0);
        for (int i = 0; i < 100; ++i) {
            LesoInput untrusted;                                 // backend off: the flags must not matter
            untrusted.range_valid = false;
            const std::vector<double> a = plain.compute_control(
                Eigen::Matrix3d::Identity(), 0.0, 0.0, relative, Eigen::Vector3d::Zero(), 0.0, i * 0.01, f.v_fwd, f.bbox, 0.0,
                0.0, f.los_rate, Eigen::Vector3d::Zero(), NaN, false, false, LesoInput(), Eigen::Vector3d(f.v_fwd, 0.0, 0.0));
            const std::vector<double> b = flagged.compute_control(
                Eigen::Matrix3d::Identity(), 0.0, 0.0, relative, Eigen::Vector3d::Zero(), 0.0, i * 0.01, f.v_fwd, f.bbox, 0.0,
                0.0, f.los_rate, Eigen::Vector3d::Zero(), NaN, false, false, untrusted, Eigen::Vector3d(f.v_fwd, 0.0, 0.0));
            require(a == b, "5: imm_ukf backend: range flags off change nothing");
        }
        require(plain.last_debug_.v_des_eff == 12.0, "5: imm_ukf backend: the pixel gate still floors the speed (60 px box)");
    }

    // ---- 6. the settings are validated ------------------------------------------------------------
    {
        bool threw = false;
        try {
            vehicle().set_scale_free_speed_laws(-1.0, 18.0, 34.0);
        } catch (const std::invalid_argument &) {
            threw = true;
        }
        require(threw, "6: a negative slope is refused");
        threw = false;
        try {
            vehicle().set_scale_free_speed_laws(SLOPE, NaN, 34.0);
        } catch (const std::invalid_argument &) {
            threw = true;
        }
        require(threw, "6: a non-finite ceiling is refused");
        threw = false;
        try {
            vehicle().set_scale_free_speed_laws(SLOPE, 18.0, -2.0);
        } catch (const std::invalid_argument &) {
            threw = true;
        }
        require(threw, "6: a negative terminal range is refused");
    }

    // ---- 7. the steep-shot climb floor (controller.vertical_floor_el_deg) -----------------------
    // While the target is above and the sight line is at least this steep, the elevation channel may
    // not command a descent (a_el < 0 -> 0). The observable is the collective thrust: with the
    // elevation PN active, a_z = a_el * cos(lam_el), so a descent command throttles below hover and
    // the floor holds hover. Everything else must stay untouched.
    {
        // one tick of a steep engagement: the target above at `el_deg`, the elevation channel
        // commanding a_el, the craft level. Returns the thrust command.
        auto steep_thrust = [](AdvancedHybridController &c, double el_deg, double a_el, bool above) {
            LesoInput in;
            in.backend = true;
            in.active = true;
            in.range_valid = true;
            in.vertical_pn = true;
            in.a_az = 0.0;
            in.a_el = a_el;
            in.lam_el = el_deg * DEG;
            in.pn_n = 5.0;
            const double r = 30.0, dz = (above ? 1.0 : -1.0) * r * std::sin(el_deg * DEG);
            const Eigen::Vector3d relative(r * std::cos(el_deg * DEG), 0.0, dz);
            const std::vector<double> out = c.compute_control(
                Eigen::Matrix3d::Identity(), 0.0, 0.0, relative, Eigen::Vector3d::Zero(), 0.0, 0.5,
                12.0, 60.0, 0.0, 0.0, 0.02, Eigen::Vector3d::Zero(), NaN, false, false, in,
                Eigen::Vector3d(12.0, 0.0, 0.0));
            return out[0];
        };
        AdvancedHybridController off = vehicle();
        AdvancedHybridController on = vehicle();
        on.set_vertical_floor_el_deg(55.0);
        // steep and below: the descent command is clamped to zero, so the command equals the
        // same engagement with a_el = 0 - and it throttles well above the unfloored descent
        const double t_off = steep_thrust(off, 60.0, -18.0, true);
        const double t_on = steep_thrust(on, 60.0, -18.0, true);
        const double t_zero = steep_thrust(on, 60.0, 0.0, true);
        require(t_on > t_off + 3.0, "7: steep and below: the floor removes the descent command (the thrust rises)");
        near(t_on, t_zero, 1e-9, "7: steep and below: the floored command is exactly the a_el = 0 command");
        // a shallower sight line than the gate: the floor is inert
        near(steep_thrust(on, 50.0, -18.0, true), steep_thrust(off, 50.0, -18.0, true), 1e-12,
             "7: below the gate's elevation: nothing changes");
        // the target BELOW the craft: the descent command stands (the floor guards the climb only)
        near(steep_thrust(on, -60.0, -18.0, false), steep_thrust(off, -60.0, -18.0, false), 1e-12,
             "7: the target below: the descent command stands");
        // a climb command is never touched, and the gate disabled is the old law
        near(steep_thrust(on, 60.0, 5.0, true), steep_thrust(off, 60.0, 5.0, true), 1e-12,
             "7: a climb command passes the floor untouched");
        AdvancedHybridController zero = vehicle();
        zero.set_vertical_floor_el_deg(0.0);
        near(steep_thrust(zero, 60.0, -18.0, true), t_off, 1e-12, "7: the gate at 0 is the old law");
        // with the elevation's along-LOS rate limit on, the floor feeds the same slew: a floored
        // descent command and an explicit a_el = 0 give the same command on EVERY tick (the rate
        // limiter sees the same target), and the unfloored descent stays below them
        {
            const auto el_along = [](AdvancedHybridController &c, double t, double a_el) {
                LesoInput in;
                in.backend = true; in.active = true; in.range_valid = true; in.vertical_pn = true;
                in.el_along_los = true;
                in.a_az = 0.0; in.a_el = a_el; in.lam_el = 60.0 * DEG; in.pn_n = 5.0;
                const Eigen::Vector3d relative(15.0, 0.0, 30.0 * std::sin(60.0 * DEG));
                return c.compute_control(Eigen::Matrix3d::Identity(), 0.0, 0.0, relative,
                                         Eigen::Vector3d::Zero(), 0.0, t, 12.0, 60.0, 0.0, 0.0, 0.02,
                                         Eigen::Vector3d::Zero(), NaN, false, false, in,
                                         Eigen::Vector3d(12.0, 0.0, 0.0))[0];
            };
            AdvancedHybridController floored = vehicle(), zeroed = vehicle(), plain = vehicle();
            floored.set_vertical_floor_el_deg(55.0);
            zeroed.set_vertical_floor_el_deg(55.0);
            double worst_gap = 0.0;
            for (int i = 0; i < 120; ++i) {
                const double a = el_along(floored, i * 0.01, -18.0);   // the descent command, floored
                const double b = el_along(zeroed, i * 0.01, 0.0);      // the same, said as zero
                const double c = el_along(plain, i * 0.01, -18.0);     // the descent command, unfloored
                worst_gap = std::max(worst_gap, std::abs(a - b));
                require(a >= c - 1e-9, "7: with the rate limit: the floored command never throttles below the unfloored one");
            }
            require(worst_gap < 1e-9, "7: with the rate limit: the floored descent equals an explicit a_el = 0 tick for tick");
            require(el_along(plain, 0.0, -18.0) < el_along(floored, 0.0, -18.0) - 3.0,
                    "7: with the rate limit: the unfloored descent command throttles below the floor");
        }
        // the gate is validated
        for (const double bad : {-1.0, 91.0, NaN}) {
            bool threw = false;
            try {
                vehicle().set_vertical_floor_el_deg(bad);
            } catch (const std::invalid_argument &) {
                threw = true;
            }
            require(threw, "7: the floor's elevation gate is validated");
        }
    }

    std::printf("controller_scale_free_test: PASS (%d checks)\n", checks);
    return 0;
}
