// Unit tests of the ground-launch branches of the guidance (AdvancedHybridController,
// src/advanced_hybrid_controller.h; observer stack src/leso_guidance.h).
//
// Part 1 pins, bit-for-bit against a table in test/rail_exit_golden.h (the observer-stack table,
// re-recorded on 2026-12-21 for the width-free stack and the azimuth clamp's order) what the
// ground-launch branches must leave untouched: the observer stack reset without a ground launch. A
// deterministic 4.5 s run drives LesoStack through its quarantine and authority ramp.
//
// Part 2 covers the ground-launch-only guidance: the bearing-rate law's form during the observer's
// launch quarantine (from rest against the airborne closed form), and the observer's two azimuth
// floors.
//
// Build and run (one line; the package's own flags, the ones the stack table was recorded with;
// no -march=native / -mfma / -ffast-math, FMA contraction changes the hash):
//   g++ -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -Wno-unused-parameter -Werror -I/usr/include/eigen3 test/controller_rail_exit_test.cpp -o /tmp/rail_exit && /tmp/rail_exit
// Record mode re-baselines the table against the source it is built with, built with the flags
// above - only with a deliberate reason:
//   g++ -std=gnu++17 -O3 -DNDEBUG -I/usr/include/eigen3 -DRAIL_EXIT_HEAD_GOLDEN test/controller_rail_exit_test.cpp -o /tmp/rail_exit_head && /tmp/rail_exit_head --record > test/rail_exit_golden.h
#include "../src/advanced_hybrid_controller.h"
#include "../src/leso_guidance.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef RAIL_EXIT_HEAD_GOLDEN
// Recording run against the pre-change source: the same layout the generated header carries.
namespace rail_exit_golden
{
    constexpr int kGoldenRows = 13;
    constexpr int kGoldenValues = 12;
    struct Golden
    {
        const char* name;
        uint64_t hash;
        size_t count;
        int per_row;
        int rows;
        int ticks[kGoldenRows];
        double checkpoint[kGoldenRows][kGoldenValues];
    };
}
#else
#include "rail_exit_golden.h"
#endif

namespace
{
    using rail_exit_golden::Golden;

    int checks = 0;

    void require(bool condition, const std::string& message)
    {
        ++checks;
        if (!condition)
            throw std::runtime_error(message);
    }

    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;
    constexpr double kDt = 0.01;
    constexpr int kTicks = 400;
    constexpr double kFocal = 768.0 / std::tan(36.0 * kDeg);   // AirSim camera 1536x960, FOV 72 deg
    constexpr double kFovHalfV = 480.0 / kFocal;
    constexpr double kFovHalfH = 768.0 / kFocal;

    AdvancedHybridController flight_controller_speeds(double v_des, double v_pn_ref);

    // The controller exactly as the node configures it for the AirSim interceptor profile
    // (2026-12-03 flight 15710: interceptor_parameters.yaml), minus the launch boost.
    AdvancedHybridController flight_controller()
    {
        return flight_controller_speeds(60.0, 12.0);
    }

    // ...with another controller.v_des / controller.v_pn_ref pair.
    AdvancedHybridController flight_controller_speeds(double v_des, double v_pn_ref)
    {
        AdvancedHybridController c(5.0, 5.0, v_des, 65.0, kFovHalfV, kFovHalfH, 0.65, 12.0, true,
                                   kPi / 2.0, 3.0, v_pn_ref, 2.0, 0.15, 68.0, 30.0);
        c.set_a_z_slew(20.0);
        c.set_gimbal(true);
        c.set_g(9.80665);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(1.5, 4.0, 25.0);
        c.set_range_smooth_tc(0.3);
        c.set_apn_gain(0.6, 40.0);
        c.set_vertical_braking(0.0, 0.5);
        c.set_terminal_arrival(1.4, 35.0);
        c.set_arrival_axial_cap(0.0, 4.0);
        c.set_terminal_speed_floor(12.0, 0.6);
        c.set_turn_radius_cap_factor(0.8);
        c.set_axial_deadband(0.05);
        c.set_lateral_tilt_attenuation(65.0, 85.0);
        c.set_lateral_bank_attenuation(20.0, 45.0);
        c.set_gimbal_window(20.0, 0.5);
        c.set_max_yaw_rate(0.15);
        return c;
    }

    // Everything compute_control reads at one 100 Hz tick.
    struct Inputs {
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        double az_bore = 0.0, los_az_err = 0.0, los_el = 0.0;
        double v_fwd_body = 0.0, v_z = 0.0, los_rate = 0.0;
        double boresight_el = std::numeric_limits<double>::quiet_NaN();
        Eigen::Vector3d r_est = Eigen::Vector3d::Zero();
        Eigen::Vector3d a_own = Eigen::Vector3d::Zero();
        Eigen::Vector3d v_own = Eigen::Vector3d::Zero();
        LesoInput leso;
    };

    // A deterministic engagement: the target ahead (+y), 44 m up, closing from 58 m to 1.5 m; the
    // craft nose-down (thrust axis tilted `tilt` toward the target), gathering speed to 18 m/s;
    // the observer stack silent for the first 2.5 s (the launch quarantine), then the elevation
    // PN owning the vertical channel. The attitude is the launch one: held until the craft flies,
    // then pitched up. Part 2 builds its ground-launch ticks on these (launch_tick).
    Inputs engagement(int k)
    {
        const double t = k * kDt;
        const double s = k / double(kTicks - 1);
        Inputs in;
        const double r_x = (0.4 * std::sin(0.03 * k) + 0.1 * std::sin(0.21 * k)) * (1.0 - s);
        const double r_y = 1.5 + 56.5 * std::pow(1.0 - s, 1.6);
        const double dz = 44.0 * std::pow(1.0 - s, 1.3) + 0.3 * std::sin(0.05 * k) * (1.0 - s);
        in.r_est = Eigen::Vector3d(r_x, r_y, dz);
        const double v_fwd = 18.0 * std::min(1.0, t / 1.8) + 0.3 * std::sin(0.17 * k);
        const double v_side = 1.5 * std::sin(0.05 * k) * (1.0 - s);
        const double v_up = 15.0 * std::min(1.0, t / 1.7) * (1.0 - 0.9 * s)
                         + 0.2 * std::sin(0.13 * k);
        in.v_own = Eigen::Vector3d(v_side, v_fwd, v_up);
        in.v_z = v_up;
        in.v_fwd_body = std::hypot(v_side, v_fwd);
        const double az_los = std::atan2(r_x, r_y);
        in.az_bore = az_los - 0.02 * std::sin(0.07 * k);
        in.los_az_err = az_los - in.az_bore;
        in.los_el = std::atan2(dz, std::hypot(r_x, r_y));
        in.boresight_el = in.los_el + 0.01 * std::sin(0.11 * k);
        in.los_rate = 0.05 * std::sin(0.09 * k) + 0.02 * std::sin(0.5 * k);
        in.a_own = Eigen::Vector3d(0.5 * std::sin(0.3 * k), 3.0 * std::cos(0.2 * k), 8.0 * (1.0 - s));
        const double tilt_deg = (t < 0.8) ? 42.8 : std::min(42.8, std::max(20.0, 42.8 - 36.0 * (t - 0.8)));
        const double bank = (k > 250) ? 0.15 * std::sin(0.04 * k) : 0.0;
        const Eigen::Matrix3d ry = Eigen::AngleAxisd(tilt_deg * kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix();
        const Eigen::Matrix3d rx = Eigen::AngleAxisd(bank, Eigen::Vector3d::UnitX()).toRotationMatrix();
        in.R = ry * rx;
        if (k >= 250) {
            in.leso.active = true;
            in.leso.vertical_pn = (k % 7) != 0;
            in.leso.a_az = 6.0 * std::sin(0.05 * k) * (k > 300 ? 1.5 : 1.0);
            in.leso.a_el = -3.0 + 4.0 * std::sin(0.04 * k);
            in.leso.lam_el = in.los_el - 0.01;
            in.leso.vc_own = 0.95 * v_fwd + 0.2 * std::sin(0.3 * k);
            in.leso.yaw_rate_ff = 0.02 * std::sin(0.2 * k);
        }
        return in;
    }

    // The observer stack exactly as the node configures it for the AirSim profile: 4.5 s at
    // 100 Hz, frames every third tick (33 Hz) carrying a settling LOS, a growing box and a
    // deterministic jitter, the launch quarantine over the first 2.5 s.
    constexpr int kLesoSteps = 450;
    constexpr int kLesoValues = 12;

    leso::LesoParams flight_leso()
    {
        leso::LesoParams p;
        p.N = 5.0;
        p.N_low = 4.0;
        p.a_lat_max = 14.0;
        p.apn_kr = 0.0;
        p.att_eta_on = 0.5;
        p.att_eta_tau = 0.5;
        p.atten_floor = 0.4;
        p.d_ff_gain = 0.0;
        p.quarantine_s = 2.5;
        p.wo = 8.0;
        p.x2_ctrl_tau = 0.08;
        p.x2_deadband = 0.004;
        p.sft_enable = false;
        // the ground-launch floors at the schedules they replace: a stack that is never reset for
        // a ground launch (the reset's flag is what applies them)
        p.ground_launch_att_floor_az = 0.15;
        p.ground_launch_atten_floor_az = 0.4;
        return p;
    }

    // `ground_launch`: the stack is reset for a mission that began with a ground launch.
    std::vector<double> run_leso(const leso::LesoParams& p, double growth = 0.010, bool ground_launch = false)
    {
        leso::LesoStack stack(p);
        const double t0 = 100.0;
        stack.reset(t0, ground_launch);
        std::vector<double> values;
        values.reserve(kLesoSteps * kLesoValues);
        for (int i = 0; i < kLesoSteps; ++i) {
            const double t = t0 + i * kDt;
            if (i % 3 == 0) {
                const int f = i / 3;
                const double tf = f * 0.03;
                const double lam_az = 1.57 + 0.02 * std::sin(2.0 * kPi * 0.7 * tf)
                                    + 0.004 * std::sin(2.0 * kPi * 13.0 * tf);
                const double lam_el = 0.65 - 0.09 * f / 150.0 + 0.003 * std::sin(2.0 * kPi * 9.0 * tf);
                const double size = 19.0 * std::exp(growth * f) * (1.0 + 0.01 * std::sin(2.3 * f));
                stack.visionUpdate(lam_az, lam_el, size, t0 + tf, t0 + tf + 0.02,
                                   0.93 * size, false);
            }
            const Eigen::Vector3d a_world(12.0 * std::sin(0.7 * i * kDt), 5.0 * std::cos(0.9 * i * kDt),
                                          20.0 - 2.0 * i * kDt);
            const leso::LesoOutput out = stack.step(t, kDt, a_world, 60.0, 5.0 + 3.0 * i * kDt);
            const double row[kLesoValues] = {
                out.valid ? 1.0 : 0.0, out.a_az, out.a_el, out.att, out.lam_az, out.lam_el,
                out.x2_az_f, out.x2_el_f, out.eta, out.eta_ema, out.b0, out.eta_meas};
            for (double v : row)
                values.push_back(v);
        }
        return values;
    }

    // ---- the golden table --------------------------------------------------------------
    // One FNV-1a hash over the raw bytes of EVERY value (complete, exact) plus readable
    // checkpoints at the listed rows (layout: rail_exit_golden::Golden).
    uint64_t fnv1a(const std::vector<double>& values)
    {
        uint64_t h = 1469598103934665603ULL;
        for (double v : values) {
            uint64_t bits;
            std::memcpy(&bits, &v, sizeof(bits));
            for (int b = 0; b < 8; ++b) {
                h ^= (bits >> (8 * b)) & 0xFFULL;
                h *= 1099511628211ULL;
            }
        }
        return h;
    }

    const int kLesoTicks[] = {0, 60, 120, 180, 240, 260, 280, 300, 330, 360, 420, 449};

    [[maybe_unused]] void emit(const char* name, const std::vector<double>& values, int per_row,
              const int* ticks, int row_count)
    {
        std::printf("    static const Golden %s = {\n        \"%s\", 0x%016llxULL, %zu, %d, %d,\n        {",
                    name, name, static_cast<unsigned long long>(fnv1a(values)), values.size(),
                    per_row, row_count);
        for (int i = 0; i < row_count; ++i)
            std::printf("%s%d", i ? ", " : "", ticks[i]);
        std::printf("},\n        {\n");
        for (int i = 0; i < row_count; ++i) {
            std::printf("            {");
            for (int j = 0; j < rail_exit_golden::kGoldenValues; ++j)
                std::printf("%s%a", j ? ", " : "", j < per_row ? values[ticks[i] * per_row + j] : 0.0);
            std::printf("}%s\n", i + 1 < row_count ? "," : "");
        }
        std::printf("        }};\n");
    }

    [[maybe_unused]] void compare(const Golden& g, const std::vector<double>& values)
    {
        require(values.size() == g.count, std::string(g.name) + ": value count differs from the golden table");
        require(fnv1a(values) == g.hash,
                std::string(g.name) + ": differs from its table in test/rail_exit_golden.h");
        for (int i = 0; i < g.rows; ++i) {
            for (int j = 0; j < g.per_row; ++j) {
                const double a = values[static_cast<size_t>(g.ticks[i]) * g.per_row + j];
                const double b = g.checkpoint[i][j];
                require(a == b, std::string(g.name) + ": checkpoint " + std::to_string(g.ticks[i])
                        + " value " + std::to_string(j) + " differs");
            }
        }
    }
}

#ifndef RAIL_EXIT_HEAD_GOLDEN
// Part 2: the ground-launch-only guidance ("rail" in the file's name: the launcher was modelled
// as a rail when the golden table was first recorded).
namespace
{
    bool near(double a, double b, double tol = 1e-9)
    {
        return std::abs(a - b) <= tol * std::max(1.0, std::abs(a) + std::abs(b));
    }

    // A ground-launch engagement tick: the craft is off the launcher, flying at `speed` along the
    // launch azimuth (+y) with 8 m/s of climb; the target `range` ahead, 44 m up; the observer is
    // still in its launch quarantine (inactive, no scale-free range in hand - r_gate infinite, the
    // APN gate shut - and the observer's navigation constant 5).
    Inputs launch_tick(int k, double speed, double range, double los_rate)
    {
        Inputs in = engagement(k);
        in.R = Eigen::AngleAxisd(42.8 * kDeg, Eigen::Vector3d::UnitY()).toRotationMatrix();
        in.r_est = Eigen::Vector3d(0.0, range, 44.0);
        in.v_own = Eigen::Vector3d(0.0, speed, 8.0);
        in.v_z = 8.0;
        in.v_fwd_body = speed;
        in.az_bore = kPi / 2.0;
        in.los_az_err = 0.0;
        in.los_el = std::atan2(44.0, range);
        in.boresight_el = in.los_el;
        in.los_rate = los_rate;
        in.a_own = Eigen::Vector3d(0.0, 0.0, 8.0);
        in.leso = LesoInput();
        in.leso.pn_n = 5.0;
        return in;
    }

    // A controller whose mission began with a ground launch (the boost armed: thrust_g 4, fallback
    // exit 5 m/s; no accelerometer reading).
    AdvancedHybridController launch_controller()
    {
        AdvancedHybridController c = flight_controller();
        c.set_launch_boost(4.0, 5.0, 2.0);
        c.begin_ground_launch();
        return c;
    }

    // Ten identical ticks from `from`; the lateral command of the last (last_debug_.a_lat, before
    // the thrust-vector caps).
    double lateral_command(AdvancedHybridController& c, const Inputs& in0, int from = 40)
    {
        double a = 0.0;
        for (int k = from; k < from + 10; ++k) {
            const std::vector<double> ctrl = c.compute_control(
                in0.R, in0.az_bore, in0.los_az_err, in0.r_est, in0.los_el, k * kDt,
                in0.v_fwd_body, in0.v_z, in0.los_rate, in0.a_own, in0.boresight_el,
                in0.leso, in0.v_own);
            require(ctrl.size() == 4, "compute_control must return thrust and three rates");
            a = c.last_debug_.a_lat;
        }
        return a;
    }

    // The bearing-rate law's two closed forms, on the rate past its 0.02 rad/s deadband and under
    // its 1 rad/s clip (every rate here is inside both). A mission that began from rest takes the
    // observer's N (LesoInput::pn_n, 5 here) and min(v_des, max(v_pn_ref, the craft's closing speed
    // along the sight line)); a mission that starts in the air takes kQuarantineN - 2.0, the former
    // N schedule's far-range value, where it sat for every controller.N without a range - and
    // min(v_des, v_pn_ref): its own speed is not the law's. Without a range the APN adds nothing.
    double from_rest_law(double v_des, double v_pn_ref, double closing_speed, double los_rate)
    {
        return 5.0 * std::min(v_des, std::max(v_pn_ref, closing_speed)) * los_rate;
    }

    double airborne_law(double v_des, double v_pn_ref, double los_rate)
    {
        return 2.0 * std::min(v_des, v_pn_ref) * los_rate;
    }

    void ground_launch_tests()
    {
        // ---- 1. the gate latches on a ground launch only --------------------------------
        {
            AdvancedHybridController launched = launch_controller();
            require(launched.ground_launch(), "a ground launch latches the gate");
            const Inputs in = launch_tick(40, 10.0, 60.0, 0.0);
            launched.compute_control(in.R, in.az_bore, in.los_az_err, in.r_est, in.los_el, 0.4,
                                     in.v_fwd_body, in.v_z, in.los_rate, in.a_own, in.boresight_el,
                                     in.leso, in.v_own);
            require(launched.ground_launch(), "the gate must outlive the boost (it covers the quarantine after it)");
            launched.reset_dynamic_state();
            require(!launched.ground_launch(), "the gate must clear with the other launch state");
            AdvancedHybridController airborne = flight_controller();
            airborne.compute_control(in.R, in.az_bore, in.los_az_err, in.r_est, in.los_el, 0.0,
                                     in.v_fwd_body, 8.0, in.los_rate, in.a_own, in.boresight_el,
                                     in.leso, in.v_own);
            require(!airborne.ground_launch(), "a mission that never began a ground launch has no gate");
            AdvancedHybridController configured = flight_controller();
            configured.set_launch_boost(4.0, 5.0, 2.0);
            require(!configured.ground_launch(), "configuring the boost does not latch the gate: begin_ground_launch does");
            // ...so an airborne mission keeps the airborne law even with a finite ownship speed:
            // everything the gate needs but the ground launch (its own closing speed, 16 m/s here,
            // would lift the from-rest law's PN speed above v_pn_ref: it is not this law's)
            require(AdvancedHybridController::kQuarantineN == 2.0,
                    "the airborne law's navigation constant is 2.0, the former schedule's far-range value");
            const double airborne_value = airborne_law(60.0, 12.0, 0.05);
            require(near(lateral_command(airborne, launch_tick(40, 16.0, 60.0, 0.05)), airborne_value),
                    "an airborne mission runs the airborne law: kQuarantineN x min(v_des, v_pn_ref) x LOS rate, its own speed notwithstanding");
            require(near(lateral_command(configured, launch_tick(40, 16.0, 60.0, 0.05)), airborne_value),
                    "...and so does one whose boost is configured but was never armed");
        }

        // ---- 2. during the quarantine the from-rest law uses the observer's N and the craft's own speed ----
        {
            for (double speed : {2.0, 7.0, 12.0, 16.0, 20.0}) {
                for (double range : {60.0, 40.0, 20.0}) {
                    for (double los_rate : {0.03, 0.05, 0.09}) {
                        AdvancedHybridController c = launch_controller();
                        const Inputs in = launch_tick(40, speed, range, los_rate);
                        const double a_rail = lateral_command(c, in);
                        require(near(a_rail, from_rest_law(60.0, 12.0, speed, los_rate)),
                                "ground-launch quarantine: lateral command must be N x closing speed x LOS rate");
                        require(a_rail > airborne_law(60.0, 12.0, los_rate),
                                "the from-rest law commands more than the airborne law (kQuarantineN x v_pn_ref x LOS rate)");
                    }
                }
            }
            // the floors: v_pn never below v_pn_ref nor above v_des.
            {
                AdvancedHybridController c = launch_controller();
                Inputs in = launch_tick(40, 2.0, 60.0, 0.05);
                require(near(lateral_command(c, in), 5.0 * 12.0 * 0.05),
                        "the PN speed is floored at v_pn_ref");
                // ...the craft's closing speed ALONG the LOS (a side component does not count),
                // and never above v_des (60 here)
                AdvancedHybridController side = launch_controller();
                Inputs oblique = launch_tick(40, 16.0, 60.0, 0.05);
                oblique.v_own = Eigen::Vector3d(12.0, 16.0, 8.0);
                require(near(lateral_command(side, oblique), 5.0 * 16.0 * 0.05),
                        "the PN speed is the closing speed along the LOS, not the horizontal speed");
                AdvancedHybridController capped = launch_controller();
                require(near(lateral_command(capped, launch_tick(40, 70.0, 60.0, 0.05)), 5.0 * 60.0 * 0.05),
                        "the PN speed is capped at v_des");
            }
            // controller.v_pn_ref above controller.v_des (a low-speed run with the packaged 12 m/s):
            // the reference speed follows v_des down. The controller clamps it at construction, and
            // neither law commands more than N x v_des x LOS rate (2026-12-15; the AirSim mission
            // script used to write min(v_des, v_pn_ref) into the yaml for the same effect).
            {
                AdvancedHybridController airborne = flight_controller_speeds(10.0, 12.0);
                require(near(airborne.v_pn_ref_, 10.0), "v_pn_ref is clamped to v_des at construction");
                require(near(flight_controller().v_pn_ref_, 12.0), "a v_pn_ref below v_des is kept as configured");
                Inputs in = launch_tick(40, 30.0, 60.0, 0.05);
                require(near(lateral_command(airborne, in), airborne_law(10.0, 12.0, 0.05)),
                        "airborne law: the PN proxy speed is v_des when v_pn_ref is configured above it");
                AdvancedHybridController launched = flight_controller_speeds(10.0, 12.0);
                launched.set_launch_boost(4.0, 5.0, 2.0);
                launched.begin_ground_launch();
                require(near(lateral_command(launched, launch_tick(40, 2.0, 60.0, 0.05)),
                             5.0 * 10.0 * 0.05),
                        "launch law: the v_pn_ref floor cannot lift the PN speed above v_des");
                require(near(lateral_command(launched, launch_tick(40, 30.0, 60.0, 0.05)),
                             5.0 * 10.0 * 0.05),
                        "launch law: a closing speed above both is still capped at v_des");
            }
        }

        // ---- 3. the gate needs a ground launch and a finite ownship speed ----
        {
            const Inputs in = launch_tick(40, 16.0, 60.0, 0.05);
            const double airborne_value = airborne_law(60.0, 12.0, 0.05);   // what a tick outside the gate runs
            // the node's switch restores the airborne law on the same controller
            AdvancedHybridController switched = launch_controller();
            switched.set_ground_launch_pn(false);
            require(near(lateral_command(switched, in), airborne_value),
                    "controller.ground_launch_pn off must restore the airborne law");
            switched.set_ground_launch_pn(true);
            require(near(lateral_command(switched, in), 5.0 * 16.0 * 0.05),
                    "controller.ground_launch_pn on engages the ground-launch law again");
            // a non-finite ownship speed cannot reach the gate: compare past the boost's timeout
            AdvancedHybridController c_nan = launch_controller();
            Inputs nan_speed = in;
            nan_speed.v_own = Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 16.0, 8.0);
            require(near(lateral_command(c_nan, nan_speed, 250), airborne_value),
                    "a non-finite ownship speed must leave the airborne law in place");
            AdvancedHybridController c_ok = launch_controller();
            require(near(lateral_command(c_ok, in, 250), 5.0 * 16.0 * 0.05),
                    "a finite ownship speed engages the ground-launch law past the boost's end too");
        }

        // ---- 4. observer stack: for a ground launch the two floors act on the azimuth channel only ------
        {
            const leso::LesoParams base = flight_leso();
            const std::vector<double> defaults = run_leso(base);
            // the flag alone (the floors at the schedules they replace) and the floors alone (no
            // flag) are both the former stack, bit for bit
            require(run_leso(base, 0.010, true) == defaults,
                    "the ground-launch flag changes nothing while the floors are the former schedules' values");
            leso::LesoParams unfloored = base;
            unfloored.ground_launch_att_floor_az = 1.0;
            unfloored.ground_launch_atten_floor_az = 0.7;
            require(run_leso(unfloored) == defaults, "the floors change nothing without the ground-launch flag");
            for (double growth : {0.045, 0.090})   // fast closures: where the close floor would bind
                require(run_leso(unfloored, growth) == run_leso(base, growth),
                        "the floors change nothing without the ground-launch flag, on a fast closure too");
            {
                leso::LesoStack st(base);
                st.reset(1.0, true);
                require(st.groundLaunch(), "reset(t, true) tells the stack the mission began with a ground launch");
                st.reset(2.0);
                require(!st.groundLaunch(), "the next reset (an airborne mission) clears it");
            }
            // far-range authority floor 1.0: a_az is scaled by the former attenuation's eta/stale
            // part only, a_el is untouched
            leso::LesoParams floor = base;
            floor.ground_launch_att_floor_az = 1.0;
            const std::vector<double> floored = run_leso(floor, 0.010, true);
            require(floored.size() == defaults.size(), "the floor must not change the stack's output count");
            // row: valid, a_az, a_el, att, lam_az, lam_el, x2_az_f, x2_el_f, eta, eta_ema, b0, eta_meas
            constexpr int kAAz = 1, kAEl = 2, kAtt = 3, kEta = 8, kEtaEma = 9;
            int raised = 0;
            for (size_t i = 0; i < floored.size(); i += kLesoValues) {
                const double att0 = defaults[i + kAtt], att1 = floored[i + kAtt];
                if (defaults[i] == 0.0) {           // not valid yet
                    require(floored[i] == 0.0, "the floor must not make the observer valid earlier");
                    continue;
                }
                const double far = 0.15 + 0.85 * std::min(1.0, std::max(0.0, defaults[i + kEtaEma] / 0.5));
                const double eta_part = (defaults[i + kEta] > 1.0)
                    ? std::min(1.0, std::max(0.4, (3.0 - defaults[i + kEta]) / 2.0)) : 1.0;
                require(near(att0, eta_part * far), "default azimuth attenuation: eta part x far-range ramp");
                require(near(att1, eta_part), "ground-launch floor 1.0: azimuth attenuation is the eta part alone");
                require(near(floored[i + kAAz] * att0, defaults[i + kAAz] * att1, 1e-9),
                        "a_az must scale with the applied attenuation and nothing else");
                for (int j : {kAEl, 4, 5, 6, 7, kEta, kEtaEma, 10, 11})   // a_el, angles, x2 filters, eta, b0, eta_meas
                    require(floored[i + j] == defaults[i + j], "the floor must not touch any other channel");
                if (att1 > att0)
                    ++raised;
            }
            require(raised > 100, "the floor must raise the azimuth authority on most ticks");
            // eta-keyed close-attenuation floor: needs a fast closure for eta to pass 1
            for (double growth : {0.045, 0.090}) {
                const std::vector<double> d0 = run_leso(base, growth);
                leso::LesoParams close = base;
                close.ground_launch_atten_floor_az = 0.7;
                const std::vector<double> d1 = run_leso(close, growth, true);
                int tapered = 0;
                for (size_t i = 0; i < d0.size(); i += kLesoValues) {
                    if (d0[i] == 0.0)
                        continue;
                    const double far = 0.15 + 0.85 * std::min(1.0, std::max(0.0, d0[i + kEtaEma] / 0.5));
                    const double raw = (d0[i + kEta] > 1.0) ? (3.0 - d0[i + kEta]) / 2.0 : 1.0;
                    const double e0 = std::min(1.0, std::max(0.4, raw));
                    const double e1 = std::min(1.0, std::max(0.7, raw));
                    require(near(d0[i + kAtt], e0 * far), "default: eta-keyed attenuation floored at atten_floor");
                    require(near(d1[i + kAtt], e1 * far), "ground launch: eta-keyed attenuation floored at the ground-launch floor");
                    require(d1[i + kAEl] == d0[i + kAEl], "the close floor must not touch a_el");
                    if (e1 > e0)
                        ++tapered;
                }
                if (growth > 0.06)
                    require(tapered > 50, "a fast closure must exercise the close attenuation");
            }
            // both floors at their former values are the former schedules (bit-for-bit)
            leso::LesoParams same = base;
            same.ground_launch_att_floor_az = 0.15;
            same.ground_launch_atten_floor_az = 0.4;
            require(fnv1a(run_leso(same, 0.010, true)) == rail_exit_golden::kLesoStack.hash,
                    "the ground-launch floors at the former schedules' values reproduce the former stack exactly");
            // odd floors, on a fast closure so the close floor is in play: above 1 is clamped to 1,
            // a non-finite value keeps the schedule's own floor
            leso::LesoParams bad = base;
            bad.ground_launch_att_floor_az = std::numeric_limits<double>::quiet_NaN();
            bad.ground_launch_atten_floor_az = 7.0;
            leso::LesoParams bad_ref = base;
            bad_ref.ground_launch_att_floor_az = 0.15;      // the far schedule's own floor
            bad_ref.ground_launch_atten_floor_az = 1.0;     // 7.0, clamped
            require(run_leso(bad, 0.045, true) == run_leso(bad_ref, 0.045, true),
                    "a non-finite ground-launch floor keeps the schedule's own value, one above 1 is clamped to 1");
            leso::LesoParams over = base;
            over.ground_launch_att_floor_az = 1.5;
            over.ground_launch_atten_floor_az = 1.5;
            leso::LesoParams one_ref = base;
            one_ref.ground_launch_att_floor_az = 1.0;
            one_ref.ground_launch_atten_floor_az = 1.0;
            require(run_leso(over, 0.045, true) == run_leso(one_ref, 0.045, true),
                    "a ground-launch floor above 1 is clamped to 1 (both floors)");
            // the close floor never lowers the attenuation below atten_floor
            leso::LesoParams high = base;
            high.atten_floor = 0.9;
            high.ground_launch_atten_floor_az = 0.7;
            leso::LesoParams high_ref = base;
            high_ref.atten_floor = 0.9;
            require(run_leso(high, 0.090, true) == run_leso(high_ref, 0.090, true),
                    "a ground-launch close floor below atten_floor changes nothing");
            // re-configuring the stack must not drop the running mission's flag
            {
                leso::LesoStack st(base);
                st.reset(1.0, true);
                st.setParams(base);
                require(st.groundLaunch(), "setParams must not drop the ground-launch flag of the running mission");
            }
        }

        // ---- 5. the diagnostics the flights are read with -------------------------------------
        {
            AdvancedHybridController c = launch_controller();
            const Inputs in = launch_tick(40, 10.0, 60.0, 0.05);
            lateral_command(c, in);
            require(c.last_debug_.a_z_final == c.last_debug_.a_z, "past the boost the vertical command is the guidance's");
            AdvancedHybridController boosting = launch_controller();
            Inputs slow = in;
            slow.v_own = Eigen::Vector3d(0.0, 0.0, 0.0);          // still on the rail: the boost runs
            slow.v_z = 0.0;
            const std::vector<double> ctrl = boosting.compute_control(
                slow.R, slow.az_bore, slow.los_az_err, slow.r_est, slow.los_el, 0.0,
                slow.v_fwd_body, slow.v_z, slow.los_rate, slow.a_own, slow.boresight_el,
                slow.leso, slow.v_own);
            require(near(ctrl[0], 4.0 * 9.80665), "the held boost commands thrust_g along the body axis");
            // the guidance behind the boost already demands its own +25 (the cascade's rail); the boost
            // replaces it by thrust_g's vertical component
            require(near(boosting.last_debug_.a_z, 25.0), "the cascade behind the boost demands a_z_limit while the craft has no climb");
            require(near(boosting.last_debug_.a_z_final, 4.0 * 9.80665 * std::cos(42.8 * kDeg) - 9.80665),
                    "during the boost the vertical command is the boost's, not the guidance's");
        }

        // ---- 6. a standing start (a hover handover): the from-rest lateral laws, none of the boost ---
        {
            auto tick = [](AdvancedHybridController& c, const Inputs& in, int k) {
                return c.compute_control(
                    in.R, in.az_bore, in.los_az_err, in.r_est, in.los_el, k * kDt,
                    in.v_fwd_body, in.v_z, in.los_rate, in.a_own, in.boresight_el,
                    in.leso, in.v_own);
            };
            // a craft at rest at its first tick, no lateral demand: the ground launch's boost
            // would own this tick (4 g along the body axis)
            Inputs rest = launch_tick(0, 0.0, 60.0, 0.0);
            rest.v_own.setZero();
            rest.v_z = 0.0;
            rest.v_fwd_body = 0.0;
            AdvancedHybridController airborne = flight_controller();
            const std::vector<double> a0 = tick(airborne, rest, 0);
            AdvancedHybridController launched = launch_controller();
            require(near(tick(launched, rest, 0)[0], 4.0 * 9.80665),
                    "reference: the ground launch's first tick is the boost's");
            AdvancedHybridController standing = flight_controller();
            standing.set_launch_boost(4.0, 5.0, 2.0);     // configured, as it is on the vehicle
            standing.begin_standing_start();
            require(standing.ground_launch(), "a standing start latches the from-rest gate");
            require(!standing.launch_armed(), "a standing start arms no boost");
            require(launched.launch_armed(), "reference: begin_ground_launch arms it");
            // The from-rest climb bound (controller.standing_start_climb_margin, 2026-12-17) is the
            // one from-rest law that reaches the vertical channel, so it is switched off for this
            // identity: with no lateral demand a standing start's first tick is an airborne
            // mission's, command for command - the boost is not behind it.
            standing.set_standing_start_climb_margin(0.0);
            const std::vector<double> s0 = tick(standing, rest, 0);
            require(s0 == a0, "climb bound off: with no lateral demand a standing start's first tick is an airborne "
                              "mission's, command for command: the boost is not behind it");
            // ...and on (the default 1.5): the same tick differs in the vertical command alone. A
            // craft at rest 44 m below its target is held level - no climb until it has horizontal
            // closure to climb with (test/controller_standing_start_climb_test.cpp) - where the
            // airborne mission asks for the v_climb cap.
            AdvancedHybridController bounded = flight_controller();
            bounded.set_launch_boost(4.0, 5.0, 2.0);
            bounded.begin_standing_start();
            const std::vector<double> b0 = tick(bounded, rest, 0);
            require(airborne.last_debug_.a_z > 0.0 && bounded.last_debug_.a_z == 0.0,
                    "climb bound on: the airborne mission demands the climb, the standing start holds its altitude");
            // The thrust follows (smaller: no climb to support) and with it the attitude reference
            // (the same horizontal acceleration over a different thrust); the axial and lateral
            // demands of the tick are the airborne mission's.
            require(b0.size() == a0.size() && b0[0] < a0[0], "climb bound on: the thrust is the hover's, not the climb's");
            require(bounded.last_debug_.a_fwd == airborne.last_debug_.a_fwd &&
                        bounded.last_debug_.a_lat == airborne.last_debug_.a_lat,
                    "climb bound on: the axial and lateral demands of the tick are the airborne mission's");
            require(!standing.launch_armed() && !standing.launch_released() && !standing.launch_stalled(),
                    "the first tick starts no boost and leaves no launch verdict");
            // ...and none starts later: over the whole 4 s engagement, with the quarantine law
            // switched off, a standing start IS the airborne engagement, value for value
            standing.set_ground_launch_pn(false);
            for (int k = 1; k < kTicks; ++k) {     // `airborne` ran the same first tick above
                const Inputs in = engagement(k);
                const std::vector<double> a = tick(airborne, in, k);
                const std::vector<double> s = tick(standing, in, k);
                require(a == s, "controller.ground_launch_pn off: a standing start must be the airborne engagement");
            }
            require(!standing.launch_armed() && !standing.launch_released() && !standing.launch_stalled(),
                    "a standing start never runs the boost: nothing armed, no verdict, not at the timeout either");
            standing.reset_dynamic_state();
            require(!standing.ground_launch(), "the gate must clear with the other launch state");
            // the law itself, from rest: N (the observer's, unscheduled) x the PN speed floored at
            // v_pn_ref x LOS rate - what a ground launch commands once its boost is over
            AdvancedHybridController from_rest = flight_controller();
            from_rest.set_launch_boost(4.0, 5.0, 2.0);
            from_rest.begin_standing_start();
            require(near(lateral_command(from_rest, launch_tick(40, 0.0, 60.0, 0.05)),
                         5.0 * 12.0 * 0.05),
                    "a standing start at rest commands N x v_pn_ref x LOS rate");
            AdvancedHybridController moving = flight_controller();
            moving.set_launch_boost(4.0, 5.0, 2.0);
            moving.begin_standing_start();
            require(near(lateral_command(moving, launch_tick(40, 16.0, 60.0, 0.05)),
                         5.0 * 16.0 * 0.05),
                    "...and N x its own closing speed x LOS rate once it is faster than v_pn_ref");
            AdvancedHybridController last = flight_controller();
            last.set_launch_boost(4.0, 5.0, 2.0);
            last.begin_standing_start();
            // the airborne law (what a mission that starts in the air runs) under-commands a craft
            // at rest: kQuarantineN x v_pn_ref against the observer's N x v_pn_ref
            require(lateral_command(last, launch_tick(40, 0.0, 60.0, 0.05)) > airborne_law(60.0, 12.0, 0.05),
                    "the airborne law (what a mission that starts in the air runs) under-commands a craft at rest");
        }
    }
}
#endif

int main(int argc, char** argv)
{
    try {
        const bool record = (argc > 1 && std::string(argv[1]) == "--record");
        const std::vector<double> stack = run_leso(flight_leso());
        if (record) {
            std::printf("// Generated by test/controller_rail_exit_test.cpp in record mode, against the drone_interceptor\n"
                        "// source it was built with. The committed table was recorded on 2026-12-21 for the\n"
                        "// width-free stack (b0 from the scale-free range, the expansion estimator fed in the launch\n"
                        "// quarantine, nothing measured in it), built with the package's flags (-O3 -DNDEBUG), and\n"
                        "// again that afternoon for the azimuth clamp's order (the kinematic factor now sits\n"
                        "// inside the clamp: rounding on every tick, a_lat_max x att instead of a_lat_max x\n"
                        "// cos(el) x att where the channel saturates). Do not edit by hand;\n"
                        "// do not build the test with -march=native, -mfma or -ffast-math (FMA contraction\n"
                        "// changes the hash).\n"
                        "//   kLesoStack: the observer stack, no ground launch\n#pragma once\n#include <cstddef>\n#include <cstdint>\n\n"
                        "namespace rail_exit_golden\n{\n"
                        "    constexpr int kGoldenRows = 13;\n"
                        "    constexpr int kGoldenValues = 12;\n"
                        "    struct Golden\n    {\n"
                        "        const char* name;        uint64_t hash;        size_t count;\n"
                        "        int per_row;        int rows;        int ticks[kGoldenRows];\n"
                        "        double checkpoint[kGoldenRows][kGoldenValues];\n    };\n\n");
            emit("kLesoStack", stack, kLesoValues, kLesoTicks, 12);
            std::printf("}\n");
            std::fprintf(stderr, "controller_rail_exit_test: golden table written\n");
            return 0;
        }
#ifndef RAIL_EXIT_HEAD_GOLDEN
        compare(rail_exit_golden::kLesoStack, stack);
        ground_launch_tests();
#endif
        std::printf("controller_rail_exit_test: %d checks passed\n", checks);
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "controller_rail_exit_test: FAILED after %d checks: %s\n", checks, e.what());
        return 1;
    }
}
