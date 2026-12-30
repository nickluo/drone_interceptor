// The closed-loop bench of the camera-azimuth hold (controller.yaw_hold_rate_max /
// yaw_hold_twist_frac / lateral_rate_max, 2026-12-29), built on the golden test's Engagement: the
// real observer stack, the real controller and the node glue restated tick by tick, in closed loop
// with the small deterministic plant (a point mass with a first-order rate loop, a pitch-only
// camera joint that tracks the target's elevation, a 33 Hz tracker with 90 ms latency and sinusoid
// pixel noise). The bench INCLUDES guidance_chain_test.cpp (its main() renamed) so that it runs on
// the very restatement the golden test pins bit for bit - a copy of the Engagement would drift
// from it. The Scenario's additive fields and Engagement's metrics (both marked "additive" there)
// are what the bench adds to that engagement; with every one at its default the engagement is the
// golden one, and the default mode below proves it against the golden table's hash.
//
// Modes:
//   (none)   what ctest runs: (1) a scenario with all new fields at their defaults hashes to
//            guidance_chain_golden::kLatch - the additions are inert - and its metrics check
//            themselves against the run's own quantities; (2) five engagements with the
//            hold on are hashed over the same 56 values per tick plus the nine per-tick values of
//            the bench (the hold's swing, world and twist rates, fade, lateral cap, twist
//            sensitivity; the truth's camera azimuth error, its rate, the bank) against
//            test/attitude_decoupling_golden.h.
//   --record re-records test/attitude_decoupling_golden.h against the source it is built with.
//   --bench  the parametric table: arms x scenarios x plant fidelities, the pointing AND the
//            thrust-vector / lateral motion side by side (a world-vertical hold is not a small
//            disturbance: it is proportional to the tilt channel's own command, and with the camera
//            near the thrust axis it holds the camera by holding the thrust vector's azimuth).
//   --calib  the hold-off arm next to the measured AirSim baseline of 2026-12-29, PASS/FAIL within
//            30 % per quantity, and a sweep of the plant parameters for whatever fails.
//   --sens    where the twist allocation has authority: |g| = |dlambda_c/dk| about the thrust axis
//            over the mid-course window, per scenario, and the share of ticks below g0 = 0.25.
//   --trace <arm> <scenario>   the per-tick series of one engagement as CSV.
//
// Build with the package's flags (the law-on golden's hash depends on them; the same as
// guidance_chain_test's):
//   g++ -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -Wno-unused-parameter -Werror -I/usr/include/eigen3 test/attitude_decoupling_bench.cpp -o /tmp/attitude_decoupling_bench && /tmp/attitude_decoupling_bench
#define main guidance_chain_test_main
#include "guidance_chain_test.cpp"
#undef main

#ifdef ATTITUDE_DECOUPLING_RECORD
// Recording run: the same layout the generated header carries.
namespace attitude_decoupling_golden
{
    constexpr int kGoldenRows = 12;
    constexpr int kGoldenValues = kValues + kDiagValues;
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
#include "attitude_decoupling_golden.h"
#endif

#include <algorithm>
#include <cstring>
#include <string>
#include <vector>

namespace adg = attitude_decoupling_golden;
namespace gcg = guidance_chain_golden;

namespace
{
#ifndef ATTITUDE_DECOUPLING_RECORD
    static_assert(adg::kGoldenValues == kValues + kDiagValues, "the law-on row layout changed: re-record deliberately");
#endif

    // The ticks whose rows the law-on table keeps readable: from the observer's take-over (the
    // quarantine ends at 2.5 s) through the pass.
    constexpr int kHoldTicks[adg::kGoldenRows] = {258, 262, 266, 270, 280, 290, 300, 320, 340, 380, 420, 460};

    // ---- the engagements with the hold on -----------------------------------------------------------------
    // (a) the golden latch engagement with the hold at budget 1.0 rad/s, all of it on the world vertical
    Scenario hold_latch_scenario()
    {
        Scenario s = scenarios()[0];
        s.name = "hold_latch";
        s.yaw_hold_rate_max = 1.0;
        return s;
    }

    // (b) ... plus the lateral slew cap 0.5 rad/s and the tracker's box lagging 50 ms
    Scenario hold_latch_lat_scenario()
    {
        Scenario s = hold_latch_scenario();
        s.name = "hold_latch_lat";
        s.lateral_rate_max = 0.5;
        s.tracker_lag_s = 0.05;
        return s;
    }

    // (c) the twist allocation: the whole hold on a rotation about the thrust axis (Tikhonov, g0 =
    //     0.25), the camera pose streamed every second tick
    Scenario hold_twist_scenario()
    {
        Scenario s = scenarios()[0];
        s.name = "hold_twist";
        s.yaw_hold_rate_max = 1.0;
        s.yaw_hold_twist_frac = 1.0;
        s.gimbal_stream_ticks = 2;
        return s;
    }

    // (d) a hover handover (the golden standing engagement: controller.standing_start, no boost, a 5 m
    //     orbit at 3 m/s 30 m up) with the hold at 1.0 rad/s and the lateral slew cap 0.5 rad/s: a
    //     standing start has no launch quarantine, so the cap acts from the first tick here - the
    //     ground-launch engagements cannot tell the cap's gate (leso.active) from its absence
    Scenario hold_standing_lat_scenario()
    {
        Scenario s = scenarios()[1];
        s.name = "hold_standing_lat";
        s.yaw_hold_rate_max = 1.0;
        s.lateral_rate_max = 0.5;
        return s;
    }

    // (e) the latch engagement with the balloon steep - 55 m up, 30 m ahead (63 deg at the trigger,
    //     rising as the craft flies up the sight line): the camera passes 60 deg of elevation, where
    //     the hold fades out (cos^2 el 0.2 -> 0.1), so the fade reaches the law here and nowhere else
    //     in the set; the joint's window is the vehicle's (45..110 deg)
    Scenario hold_steep_scenario()
    {
        Scenario s = scenarios()[0];
        s.name = "hold_steep";
        s.centre = Eigen::Vector3d(0.0, 30.0, 55.0);
        s.joint_max_deg = 110.0;
        s.yaw_hold_rate_max = 1.0;
        return s;
    }

    // The values the law-on golden hashes: per tick the engagement's 56, then the bench's 9.
    std::vector<double> law_on_values(const std::vector<double>& values, const std::vector<double>& diag)
    {
        std::vector<double> both;
        both.reserve(kTicks * adg::kGoldenValues);
        for (int k = 0; k < kTicks; ++k) {
            for (int i = 0; i < kValues; ++i)
                both.push_back(values[static_cast<size_t>(k) * kValues + i]);
            for (int j = 0; j < kDiagValues; ++j)
                both.push_back(diag[static_cast<size_t>(k) * kDiagValues + j]);
        }
        return both;
    }

    [[maybe_unused]] void emit_hold(const char* name, const std::vector<double>& both)
    {
        std::printf("    static const Golden %s = {\n        \"%s\", 0x%016llxULL, %zu, %d, %d,\n        {",
                    name, name, static_cast<unsigned long long>(fnv1a(both)), both.size(),
                    adg::kGoldenValues, adg::kGoldenRows);
        for (int i = 0; i < adg::kGoldenRows; ++i)
            std::printf("%s%d", i ? ", " : "", kHoldTicks[i]);
        std::printf("},\n        {\n");
        for (int i = 0; i < adg::kGoldenRows; ++i) {
            std::printf("            {");
            for (int j = 0; j < adg::kGoldenValues; ++j) {
                const double v = both[static_cast<size_t>(kHoldTicks[i]) * adg::kGoldenValues + j];
                const char* literal = "ATTITUDE_DECOUPLING_NAN";
                if (v == v) literal = (v == std::numeric_limits<double>::infinity()) ? "ATTITUDE_DECOUPLING_INF"
                          : (v == -std::numeric_limits<double>::infinity()) ? "-ATTITUDE_DECOUPLING_INF" : nullptr;
                if (literal)
                    std::printf("%s%s", j ? ", " : "", literal);
                else
                    std::printf("%s%a", j ? ", " : "", v);
            }
            std::printf("}%s\n", i + 1 < adg::kGoldenRows ? "," : "");
        }
        std::printf("        }};\n");
    }

    [[maybe_unused]] void compare_hold(const adg::Golden& g, const std::vector<double>& both)
    {
        require(both.size() == g.count, std::string(g.name) + ": value count differs from the law-on table");
        for (int i = 0; i < g.rows; ++i) {
            require(g.ticks[i] == kHoldTicks[i], std::string(g.name) + ": the checkpoint ticks differ from the test's");
            for (int j = 0; j < g.per_row; ++j) {
                const double a = both[static_cast<size_t>(g.ticks[i]) * g.per_row + j];
                const double b = g.checkpoint[i][j];
                require(a == b || (a != a && b != b), std::string(g.name) + ": tick " +
                        std::to_string(g.ticks[i]) + " value " + std::to_string(j) +
                        " differs from the table (" + std::to_string(a) + " against " + std::to_string(b) + ")");
            }
        }
        require(fnv1a(both) == g.hash, std::string(g.name) + ": differs from the law-on table recorded on 2026-12-29");
    }

    // ---- statistics ------------------------------------------------------------------------------------
    double quantile(std::vector<double> v, double q)
    {
        if (v.empty())
            return kNaN;
        std::sort(v.begin(), v.end());
        const double x = q * static_cast<double>(v.size() - 1);
        const size_t i = static_cast<size_t>(x);
        if (i + 1 >= v.size())
            return v.back();
        return v[i] + (x - static_cast<double>(i)) * (v[i + 1] - v[i]);
    }

    double maximum(const std::vector<double>& v)
    {
        double m = kNaN;
        for (double x : v)
            if (std::isfinite(x) && !(x <= m))
                m = x;
        return m;
    }

    double mean_of(const std::vector<double>& v)
    {
        double sum = 0.0;
        int n = 0;
        for (double x : v)
            if (std::isfinite(x)) {
                sum += x;
                ++n;
            }
        return n ? sum / n : kNaN;
    }

    // f(x) for the table: a fixed-width number, "n/a" when not a number.
    std::string f(double x, int width, int prec)
    {
        char buffer[32];
        if (!std::isfinite(x))
            std::snprintf(buffer, sizeof(buffer), "%*s", width, "n/a");
        else
            std::snprintf(buffer, sizeof(buffer), "%*.*f", width, prec, x);
        return buffer;
    }

    // ---- the arms and the scenarios of the parametric table ----------------------------------------------
    struct Arm
    {
        const char* name;
        double yaw_hold = 0.0;       // controller.yaw_hold_rate_max
        double twist_frac = 0.0;     // controller.yaw_hold_twist_frac
        double lateral = 0.0;        // controller.lateral_rate_max
        bool yaw_ff = false;         // leso.yaw_ff_gain 1.0 (the `features` scenario's)
    };

    // base: the law as it was; hold06 / hold10: the world-vertical hold at 0.6 / 1.0 rad/s; hl06: 0.6
    // plus the lateral slew cap 0.5 rad/s; lat05: the cap alone; twist10: the twist allocation at
    // budget 1.0; yawff: the observer's yaw feed-forward alone
    const Arm kArms[] = {
        {"base"}, {"hold06", 0.6, 0.0, 0.0, false}, {"hold10", 1.0, 0.0, 0.0, false},
        {"hl06", 0.6, 0.0, 0.5, false}, {"lat05", 0.0, 0.0, 0.5, false},
        {"twist10", 1.0, 1.0, 0.0, false}, {"yawff", 0.0, 0.0, 0.0, true},
    };

    // The plant's fidelity: the tracker's box lag, the gimbal stream's rate, the camera joint's
    // window (the vehicle's MISSION window is 45..110 deg above the nose; the golden plant's -10..100).
    struct Fidelity
    {
        double tracker_lag_s = 0.0;
        double gimbal_tau_s = 0.02;     // the camera joint's lag (the bridge's MISSION loop: FF 1.0 + P 2.0 is a 0.5 s error loop over a 0.12 s filter)
        int gimbal_stream_ticks = 1;
        bool vehicle_window = false;
        int tracker_loss_frames = 0;
    };

    // The AirSim geometries of the mission yaml: the balloon's centre 60 m ahead and 50 m up of the
    // launcher, the launcher at 41 deg, the latch opening at 0.45 s; the camera starts on the balloon
    // (the tracker is locked before the launch), i.e. the joint at the launcher's tilt plus the
    // balloon's elevation as seen from the launcher.
    Scenario launcher_scenario(const char* name, double orbit_r, double speed, double v_des)
    {
        Scenario s;
        s.name = name;
        s.ground_launch = true;
        s.latch_s = 0.45;
        s.launch_tilt_deg = 41.0;
        s.centre = Eigen::Vector3d(0.0, 60.0, 50.0);
        s.orbit_r = orbit_r;
        s.target_speed = speed;
        s.v_des = v_des;
        // the balloon enters its orbit at the point farthest from the launcher (the mission script's
        // --handover-phase 0: "the orbit point farthest from the takeoff site, where the balloon crosses
        // the line of sight at its full speed"): straight ahead, crossing
        s.phase0_deg = 90.0;
        s.joint0_deg = s.launch_tilt_deg + std::atan2(s.centre.z(), s.centre.y() + s.orbit_r) / kDeg;
        return s;
    }

    // The spec's Test 3: a target 100 m out crossing the sight line at 15 m/s (it starts straight
    // ahead and flies toward +x; the orbit's radius is 2 km, so the track is straight), weaving
    // across its track at a_lat (0.5 g / 2 g) with a 4 s period - across its track is along the
    // sight line here: amplitude a_lat / omega^2, the velocity the exact derivative
    // (Engagement::target). v_des 30. (A target receding at 45 deg at the same speed is out of the
    // 7 s engagement: still 61 m away at 7 s.)
    Scenario snake_scenario(const char* name, double g_lat)
    {
        constexpr double kSpeed = 15.0, kPeriodS = 4.0, kRangeM = 100.0;
        const double omega = 2.0 * kPi / kPeriodS;
        Scenario s = launcher_scenario(name, 2000.0, kSpeed, 30.0);
        s.phase0_deg = -90.0;
        const double phase = s.phase0_deg * kDeg;
        s.centre = Eigen::Vector3d(0.0, kRangeM, 50.0) - s.orbit_r * Eigen::Vector3d(std::cos(phase), std::sin(phase), 0.0);
        s.joint0_deg = s.launch_tilt_deg + std::atan2(50.0, kRangeM) / kDeg;
        s.snake_omega = omega;
        s.snake_amplitude_m = g_lat * kG / (omega * omega);
        return s;
    }

    std::vector<Scenario> bench_scenarios()
    {
        std::vector<Scenario> out;
        out.push_back(launcher_scenario("acceptance", 8.0, 2.5, 30.0));
        out.push_back(launcher_scenario("user", 20.0, 5.0, 40.0));
        out.push_back(launcher_scenario("hh10x6", 10.0, 6.0, 30.0));
        out.push_back(snake_scenario("snake05", 0.5));
        out.push_back(snake_scenario("snake20", 2.0));
        return out;
    }

    Scenario find_scenario(const std::vector<Scenario>& list, const std::string& name)
    {
        for (const Scenario& s : list)
            if (name == s.name)
                return s;
        throw std::runtime_error("no scenario named " + name);
    }

    const Arm& find_arm(const std::string& name)
    {
        for (const Arm& a : kArms)
            if (name == a.name)
                return a;
        throw std::runtime_error("no arm named " + name);
    }

    // One engagement of the table: the scenario under the arm and the fidelity.
    Engagement run_engagement(Scenario s, const Arm& arm, const Fidelity& fid)
    {
        s.yaw_hold_rate_max = arm.yaw_hold;
        s.yaw_hold_twist_frac = arm.twist_frac;
        s.lateral_rate_max = arm.lateral;
        s.yaw_ff = s.yaw_ff || arm.yaw_ff;
        s.tracker_lag_s = fid.tracker_lag_s;
        s.gimbal_tau_s = fid.gimbal_tau_s;
        s.gimbal_stream_ticks = fid.gimbal_stream_ticks;
        s.tracker_loss_frames = fid.tracker_loss_frames;
        if (fid.vehicle_window) {
            s.joint_min_deg = 45.0;
            s.joint_max_deg = 110.0;
        }
        Engagement e(s);
        e.run();
        if (!e.plant_finite())
            throw std::runtime_error(std::string(s.name) + ": the plant's state is not finite");
        return e;
    }

    // What one engagement shows, for the table.
    struct Row
    {
        std::string arm, scenario;
        bool hit = false;
        double min_range = kNaN, miss = kNaN;
        double az50 = kNaN, az95 = kNaN, azmax = kNaN, cam_mean = kNaN, peak = kNaN, el50 = kNaN;
        double cam_rate95 = kNaN, img_rate95 = kNaN, bank_max = kNaN, b3_rate95 = kNaN, b3_err50 = kNaN;
        double rail_frac = kNaN, swing_max = kNaN, twist_max = kNaN, sens50 = kNaN, sens_min = kNaN, sens_max = kNaN;
        int hold_ticks = 0, fade0_ticks = 0, lost = 0, reanchors = 0, reversals = 0;
        double t_leso = kNaN, reversal50 = kNaN;
    };

    Row row_of(const std::string& arm_name, const Scenario& s, const Engagement& e)
    {
        const Engagement::Metrics& m = e.m;
        Row r;
        r.arm = arm_name;
        r.scenario = s.name;
        r.hit = m.min_range < Engagement::kHitRadiusM;
        r.min_range = m.min_range;
        r.miss = m.miss;
        r.az50 = quantile(m.az_err_deg, 0.5);
        r.az95 = quantile(m.az_err_deg, 0.95);
        r.azmax = maximum(m.az_err_deg);
        r.cam_mean = mean_of(m.boresight_err_deg);
        r.peak = maximum(m.boresight_err_deg);
        r.el50 = quantile(m.el_err_deg, 0.5);
        r.cam_rate95 = quantile(m.cam_az_rate, 0.95) / kDeg;
        r.img_rate95 = quantile(m.img_rate_px, 0.95);
        r.bank_max = maximum(m.bank_deg);
        r.b3_rate95 = quantile(m.b3_az_rate, 0.95) / kDeg;
        r.b3_err50 = quantile(m.b3_az_err_deg, 0.5);
        r.rail_frac = m.cmd_ticks ? static_cast<double>(m.wz_at_rail) / m.cmd_ticks : kNaN;
        r.swing_max = maximum(m.swing_abs);
        std::vector<double> twist_abs, sens = m.sens_abs;
        for (size_t k = 0; k < e.diag.size() / kDiagValues; ++k) {
            const double twist = e.diag[k * kDiagValues + 2];
            if (std::isfinite(twist))
                twist_abs.push_back(std::abs(twist));
        }
        r.twist_max = maximum(twist_abs);
        r.sens50 = quantile(sens, 0.5);
        r.sens_min = sens.empty() ? kNaN : *std::min_element(sens.begin(), sens.end());
        r.sens_max = sens.empty() ? kNaN : *std::max_element(sens.begin(), sens.end());
        r.hold_ticks = m.hold_ticks;
        r.fade0_ticks = m.fade0_ticks;
        r.lost = m.lost_frames;
        r.reanchors = m.reanchors;
        r.reversals = static_cast<int>(m.reversal_s.size());
        r.t_leso = m.leso_active_t;
        r.reversal50 = quantile(m.reversal_s, 0.5);
        return r;
    }

    void print_table_header()
    {
        std::printf("%-8s %-10s %3s %6s | %6s %6s %6s %6s %6s | %6s %7s %5s | %6s %6s | %6s %5s %5s %6s %6s | %4s %4s %5s %5s\n",
                    "arm", "scenario", "hit", "miss", "az50", "az95", "azmax", "camMu", "peak", "el50",
                    "camR95", "imgR95", "bank", "b3R95", "b3E50", "rail%", "hold", "swing", "twist",
                    "lost", "r/an", "tLeso", "rev50");
        std::printf("%-8s %-10s %3s %6s | %6s %6s %6s %6s %6s | %6s %7s %5s | %6s %6s | %6s %5s %5s %6s %6s | %4s %4s %5s %5s\n",
                    "", "", "", "m", "deg", "deg", "deg", "deg", "deg", "deg", "deg/s", "px/s", "deg",
                    "deg/s", "deg", "", "", "rad/s", "rad/s", "", "", "s", "s");
    }

    void print_row(const Row& r)
    {
        std::printf("%-8s %-10s %3s %6s | %s %s %s %s %s | %s %7s %5s | %s %s | %s %4s %5d %s %s | %4d %4d %s %s\n",
                    r.arm.c_str(), r.scenario.c_str(), r.hit ? "Y" : "n", f(r.miss, 6, 3).c_str(),
                    f(r.az50, 6, 2).c_str(), f(r.az95, 6, 2).c_str(), f(r.azmax, 6, 2).c_str(),
                    f(r.cam_mean, 6, 2).c_str(), f(r.peak, 6, 2).c_str(), f(r.el50, 6, 2).c_str(),
                    f(r.cam_rate95, 6, 1).c_str(), f(r.img_rate95, 7, 0).c_str(), f(r.bank_max, 5, 1).c_str(),
                    f(r.b3_rate95, 6, 1).c_str(), f(r.b3_err50, 6, 2).c_str(),
                    f(100.0 * r.rail_frac, 4, 0).c_str(), r.hold_ticks, f(r.swing_max, 6, 3).c_str(),
                    f(r.twist_max, 6, 3).c_str(), r.lost, r.reanchors, f(r.t_leso, 5, 2).c_str(),
                    f(r.reversal50, 5, 2).c_str());
    }

    void print_legend()
    {
        std::printf("  hit: min true range < %.0f m; miss: the pass without the capture (relative position and velocity of the last\n"
                    "  guided tick carried to the closest approach). az50/az95/azmax: camera azimuth error over range > %.0f m;\n"
                    "  camMu/peak: mean and peak of the TOTAL boresight error there; el50: elevation error median; camR95: camera\n"
                    "  azimuth rate p95; imgR95: focal x that; bank: max bank; b3R95: thrust-vector azimuth rate p95; b3E50:\n"
                    "  thrust-vector azimuth error (commanded direction over truth) median; rail%%: body-z at its rail (error law's\n"
                    "  %.2f rad/s, widened by the hold's budget where it acted); hold/swing/twist: hold ticks in the window, max\n"
                    "  |swing|, max |twist|; lost/r-an: tracker frames lost and re-anchors; tLeso: observer activation (s); rev50:\n"
                    "  median bank reversal time (side to side over +-5 deg).\n",
                    Engagement::kHitRadiusM, Engagement::kMetricRangeM, kMaxYawRate);
    }

    // A comma-separated list of words.
    std::vector<std::string> split(const char* arg)
    {
        std::vector<std::string> out;
        const std::string v = arg;
        size_t p = 0;
        while (p <= v.size()) {
            const size_t c = v.find(',', p);
            out.push_back(v.substr(p, c == std::string::npos ? std::string::npos : c - p));
            if (c == std::string::npos)
                break;
            p = c + 1;
        }
        return out;
    }

    // ---- the bench ----------------------------------------------------------------------------------------
    // The table: arms x scenarios for every plant fidelity given (tracker lag, camera joint lag,
    // gimbal stream rate, joint window, loss rule). --phases N runs every scenario at N orbit phases
    // of the target at the trigger and prints the hit count and the medians of the per-phase values.
    int bench(int argc, char** argv)
    {
        std::vector<double> lags = {0.0, 0.05};
        std::vector<double> taus = {0.02};
        std::vector<int> streams = {1};
        std::vector<bool> windows = {false};
        int loss_frames = 0;
        std::vector<std::string> arm_names, scen_names;
        int phases = 1;
        for (int i = 2; i < argc; ++i) {
            const std::string a = argv[i];
            const bool has = i + 1 < argc;
            if (a == "--lag" && has) {
                lags.clear();
                for (const std::string& x : split(argv[++i])) lags.push_back(std::atof(x.c_str()));
            } else if (a == "--tau" && has) {
                taus.clear();
                for (const std::string& x : split(argv[++i])) taus.push_back(std::atof(x.c_str()));
            } else if (a == "--stream" && has) {
                streams.clear();
                for (const std::string& x : split(argv[++i])) streams.push_back(std::max(1, std::atoi(x.c_str())));
            } else if (a == "--window" && has) {
                windows.clear();
                for (const std::string& x : split(argv[++i])) {
                    if (x == "default" || x == "both") windows.push_back(false);
                    if (x == "vehicle" || x == "both") windows.push_back(true);
                }
            } else if (a == "--loss" && has) {
                loss_frames = std::atoi(argv[++i]);
            } else if (a == "--arms" && has) {
                arm_names = split(argv[++i]);
            } else if (a == "--scen" && has) {
                scen_names = split(argv[++i]);
            } else if (a == "--phases" && has) {
                phases = std::max(1, std::atoi(argv[++i]));
            } else {
                std::fprintf(stderr, "bench: unknown option %s\n", a.c_str());
                return 2;
            }
        }
        if (arm_names.empty())
            for (const Arm& a : kArms) arm_names.push_back(a.name);
        std::vector<Scenario> scenarios_all = bench_scenarios();
        scenarios_all.push_back(launcher_scenario("fast", 10.0, 3.0, 60.0));
        scenarios_all.push_back(launcher_scenario("handheld", 8.0, 2.5, 30.0));
        if (scen_names.empty())
            scen_names = {"acceptance", "user", "hh10x6", "snake05", "snake20"};
        std::printf("arms: base (hold 0) | hold06 / hold10: yaw_hold_rate_max 0.6 / 1.0 rad/s | hl06: 0.6 + lateral_rate_max 0.5 | lat05: lateral cap alone | twist10: twist fraction 1.0, budget 1.0 | yawff: leso yaw feed-forward\n");
        for (double lag : lags) {
            for (double tau : taus) {
                for (int stream : streams) {
                    for (bool vehicle : windows) {
                        const Fidelity fid = {lag, tau, stream, vehicle, loss_frames};
                        std::printf("\n== tracker lag %.2f s, joint tau %.2f s, gimbal stream every %d tick(s), joint window %s, loss rule %d frame(s)\n",
                                    fid.tracker_lag_s, fid.gimbal_tau_s, fid.gimbal_stream_ticks,
                                    fid.vehicle_window ? "45..110 deg (vehicle)" : "-10..100 deg", fid.tracker_loss_frames);
                        print_table_header();
                        for (const std::string& an : arm_names) {
                            const Arm& arm = find_arm(an);
                            for (const std::string& sn : scen_names) {
                                const Scenario s = find_scenario(scenarios_all, sn);
                                if (phases > 1) {
                                    // the target's orbit phase at the trigger, every 360/phases deg: the hit and
                                    // the miss depend on it (the hand-held batches of 2026-12-17)
                                    std::vector<Row> rows;
                                    for (int p = 0; p < phases; ++p) {
                                        Scenario sp = s;
                                        if (sp.snake_omega > 0.0)       // the serpentine's phase at the trigger ...
                                            sp.snake_phase0_deg = 360.0 * p / phases;
                                        else                            // ... else the orbit's
                                            sp.phase0_deg = 360.0 * p / phases;
                                        rows.push_back(row_of(an, sp, run_engagement(sp, arm, fid)));
                                    }
                                    int hits = 0, hold = 0, lost = 0, rean = 0;
                                    std::vector<double> miss, az50, az95, azmax, cam_mean, peak, el50, cam_rate95, img_rate95, bank, b3r, b3e, rail, sw, tw, tleso;
                                    for (const Row& x : rows) {
                                        hits += x.hit;
                                        miss.push_back(x.miss);
                                        az50.push_back(x.az50);
                                        az95.push_back(x.az95);
                                        azmax.push_back(x.azmax);
                                        cam_mean.push_back(x.cam_mean);
                                        peak.push_back(x.peak);
                                        el50.push_back(x.el50);
                                        cam_rate95.push_back(x.cam_rate95);
                                        img_rate95.push_back(x.img_rate95);
                                        bank.push_back(x.bank_max);
                                        b3r.push_back(x.b3_rate95);
                                        b3e.push_back(x.b3_err50);
                                        rail.push_back(x.rail_frac);
                                        sw.push_back(x.swing_max);
                                        tw.push_back(x.twist_max);
                                        tleso.push_back(x.t_leso);
                                        hold += x.hold_ticks;
                                        lost += x.lost;
                                        rean += x.reanchors;
                                    }
                                    std::printf("%-8s %-10s %3d %6s | %s %s %s %s %s | %s %s %5s | %s %s | %s %4s %5d %s %s | %4d %4d %s %5s  <medians over %d phases, hit count>\n",
                                                an.c_str(), sn.c_str(), hits, f(quantile(miss, 0.5), 6, 3).c_str(),
                                                f(quantile(az50, 0.5), 6, 2).c_str(), f(quantile(az95, 0.5), 6, 2).c_str(), f(quantile(azmax, 0.5), 6, 2).c_str(),
                                                f(quantile(cam_mean, 0.5), 6, 2).c_str(), f(quantile(peak, 0.5), 6, 2).c_str(), f(quantile(el50, 0.5), 6, 2).c_str(),
                                                f(quantile(cam_rate95, 0.5), 6, 1).c_str(), f(quantile(img_rate95, 0.5), 7, 0).c_str(), f(quantile(bank, 0.5), 5, 1).c_str(),
                                                f(quantile(b3r, 0.5), 6, 1).c_str(), f(quantile(b3e, 0.5), 6, 2).c_str(), f(100.0 * quantile(rail, 0.5), 4, 0).c_str(),
                                                hold / phases, f(quantile(sw, 0.5), 6, 3).c_str(), f(quantile(tw, 0.5), 6, 3).c_str(), lost / phases, rean / phases,
                                                f(quantile(tleso, 0.5), 5, 2).c_str(), f(kNaN, 5, 2).c_str(), phases);
                                    continue;
                                }
                                print_row(row_of(an, s, run_engagement(s, arm, fid)));
                            }
                        }
                    }
                }
            }
        }
        print_legend();
        return 0;
    }

    // ---- the calibration against the AirSim baseline ------------------------------------------------------
    // What the hold-off arm must reproduce within 30 % before the bench ranks anything (the
    // verification critic's gate of 2026-12-29). The AirSim numbers are the 2026-12-29 batches of
    // the final binary (commit 65bf48f, the hold off): camera = the mean of trajectory.csv's
    // camera_error_deg over stage == mission && dist > 12 m; peak = report.json's
    // peak_midcourse_camera_error_deg; miss = summarize.py's contact_geometry miss (the pass without
    // the strike); bank = the per-flight maximum.
    struct Baseline
    {
        const char* scenario;
        double camera_mean;        // deg, NaN: not measured
        double peak_lo, peak_hi;   // deg, the per-flight range
        double miss_lo, miss_hi;   // m
        double bank_median;        // deg, NaN: not measured
        const char* flights;
    };

    const Baseline kBaseline[] = {
        {"user", 8.65, 19.5, 23.2, 0.45, 0.47, 14.0,
         "20 flights: per-flight means median 8.6, p95 of the per-flight p95 18.6, max 29.8; peak mid-course median 21.2; max bank median 14 deg, max 50; 19-20 of 20 hit"},
        {"acceptance", kNaN, 7.7, 8.8, 0.36, 0.39, kNaN, "3 flights, all hit"},
        {"fast (r 10 m @ 3 m/s, v_des 60)", kNaN, 9.0, 10.5, 0.44, 0.44, kNaN, "the fast scenario's flights"},
        {"handheld", kNaN, 8.8, 15.3, 0.42, 0.42, kNaN, "the acceptance geometry with the hand's tremor - not modelled in the Engagement; the acceptance geometry is run"},
    };

    // The scenario a baseline row was measured on.
    Scenario baseline_scenario(const Baseline& b)
    {
        const std::string name = b.scenario;
        if (name == "user")
            return launcher_scenario("user", 20.0, 5.0, 40.0);
        if (name == "fast (r 10 m @ 3 m/s, v_des 60)")
            return launcher_scenario("fast", 10.0, 3.0, 60.0);
        return launcher_scenario("acceptance", 8.0, 2.5, 30.0);   // the acceptance geometry (the handheld row's too)
    }

    int calib()
    {
        int failures = 0;
        std::vector<std::string> failed_scenarios;
        std::printf("calibration: the hold-off arm (base) next to the measured AirSim baseline, PASS within 30 %% of the measured centre (or inside the range)\n");
        for (const Baseline& b : kBaseline) {
            const Scenario s = baseline_scenario(b);
            const Row r = row_of("base", s, run_engagement(s, find_arm("base"), Fidelity()));
            std::printf("\n  %s - %s\n", b.scenario, b.flights);
            auto check = [&](const char* what, double got, double lo, double hi) {
                if (!std::isfinite(lo)) {
                    std::printf("    %-28s bench %8s   measured      n/a\n", what, f(got, 8, 2).c_str());
                    return;
                }
                const double centre = 0.5 * (lo + hi);
                const bool pass = (got >= lo && got <= hi) || (std::isfinite(got) && std::abs(got - centre) <= 0.30 * std::max(centre, 1e-9));
                std::printf("    %-28s bench %8s   measured %6s-%-6s  %s%s\n", what, f(got, 8, 2).c_str(), f(lo, 6, 2).c_str(),
                            f(hi, 6, 2).c_str(), pass ? "PASS" : "FAIL",
                            std::isfinite(got) && centre > 0.0 ? std::string(" (" + f(100.0 * (got - centre) / centre, 5, 0) + "%)").c_str() : "");
                if (!pass) {
                    ++failures;
                    if (std::find(failed_scenarios.begin(), failed_scenarios.end(), b.scenario) == failed_scenarios.end())
                        failed_scenarios.push_back(b.scenario);
                }
            };
            check("camera error mean, deg", r.cam_mean, b.camera_mean, b.camera_mean);
            check("peak mid-course error, deg", r.peak, b.peak_lo, b.peak_hi);
            check("pre-strike miss, m", r.miss, b.miss_lo, b.miss_hi);
            check("max bank, deg", r.bank_max, b.bank_median, b.bank_median);
            std::printf("    %-28s bench %8s   (hit: %s, min range %.2f m; observer active at %.2f s; camera azimuth error median %s deg, p95 %s deg)\n",
                        "camera azimuth error median, deg", f(r.az50, 8, 2).c_str(), r.hit ? "yes" : "no", r.min_range, r.t_leso,
                        f(r.az50, 5, 2).c_str(), f(r.az95, 5, 2).c_str());
        }
        if (failures == 0) {
            std::printf("\ncalibration: PASS (every measured quantity within 30 %%)\n");
            return 0;
        }
        // The sweep: which plant parameter moves the failing quantities (the law is not tuned to fit).
        std::printf("\n%d quantity(ies) outside 30 %%: the plant's parameters swept for the base arm (tracker lag 0 / 0.05 / 0.1 s,\n"
                    "camera joint lag 0.02 / 0.12 / 0.5 s, gimbal stream every 1 / 2 ticks, joint window -10..100 / 45..110 deg)\n", failures);
        for (const std::string& name : failed_scenarios) {
            Scenario s = baseline_scenario({name.c_str(), kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, ""});
            std::printf("\n  %s\n   %5s %5s %6s %6s | %6s %6s %6s %6s %6s %6s %6s %6s\n", name.c_str(), "lag", "tau", "stream", "window",
                        "camMu", "peak", "miss", "bank", "az50", "az95", "el50", "camR95");
            for (double lag : {0.0, 0.05, 0.1}) {
                for (double tau : {0.02, 0.12, 0.5}) {
                    for (int stream : {1, 2}) {
                        for (bool vehicle : {false, true}) {
                            const Fidelity fid = {lag, tau, stream, vehicle, 0};
                            const Row r = row_of("base", s, run_engagement(s, find_arm("base"), fid));
                            std::printf("   %5.2f %5.2f %6d %6s | %s %s %s %s %s %s %s %s\n", lag, tau, stream, vehicle ? "45..110" : "-10..100",
                                        f(r.cam_mean, 6, 2).c_str(), f(r.peak, 6, 2).c_str(), f(r.miss, 6, 3).c_str(),
                                        f(r.bank_max, 6, 1).c_str(), f(r.az50, 6, 2).c_str(), f(r.az95, 6, 2).c_str(),
                                        f(r.el50, 6, 2).c_str(), f(r.cam_rate95, 6, 1).c_str());
                        }
                    }
                }
            }
        }
        return 1;
    }

    // ---- the trace -----------------------------------------------------------------------------------------
    // The per-tick series of one engagement as CSV: the tick, the mission time, the truth's range and
    // speed, the observer's output and what it was given, the command's body-z rate and tilt reference,
    // the truth's camera azimuth error, its rate and the bank, then the hold's diagnostics.
    int trace(const std::string& arm_name, const std::string& scen_name, double lag, double tau, int stream, bool vehicle,
              double phase0)
    {
        const std::vector<Scenario> list = bench_scenarios();
        Scenario s = find_scenario(list, scen_name);
        if (std::isfinite(phase0))
            s.phase0_deg = phase0;   // "nan": the scenario's own phase
        const Fidelity fid = {lag, tau, stream, vehicle, 0};
        const Arm& arm = find_arm(arm_name);
        s.yaw_hold_rate_max = arm.yaw_hold;
        s.yaw_hold_twist_frac = arm.twist_frac;
        s.lateral_rate_max = arm.lateral;
        s.yaw_ff = s.yaw_ff || arm.yaw_ff;
        s.tracker_lag_s = fid.tracker_lag_s;
        s.gimbal_tau_s = fid.gimbal_tau_s;
        s.gimbal_stream_ticks = fid.gimbal_stream_ticks;
        s.tracker_loss_frames = fid.tracker_loss_frames;
        if (fid.vehicle_window) {
            s.joint_min_deg = 45.0;
            s.joint_max_deg = 110.0;
        }
        Engagement e(s);
        const std::vector<double> values = e.run();
        std::printf("k,t,range,v,valid,az_guid,el_guid,wz,tilt_fwd,tilt_left,a_az,a_el,swing,world,twist,fade,lat_rate,sens,az_err_deg,cam_az_rate,bank_deg\n");
        for (int k = 0; k < kTicks; ++k) {
            const double* row = &values[static_cast<size_t>(k) * kValues];
            const double* d = &e.diag[static_cast<size_t>(k) * kDiagValues];
            char buf[1024];
            int n = std::snprintf(buf, sizeof(buf), "%d,%.2f,%.3f,%.2f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f", k, k * kDt, row[54], row[55],
                                  static_cast<int>(row[16]), row[51], row[52], row[4], row[7], row[10], row[17], row[18]);
            for (int j = 0; j < kDiagValues; ++j) {
                if (!std::isfinite(d[j]))
                    n += std::snprintf(buf + n, sizeof(buf) - n, ",nan");
                else
                    n += std::snprintf(buf + n, sizeof(buf) - n, ",%.5f", d[j]);
            }
            std::printf("%s\n", buf);
        }
        std::fprintf(stderr, "%s %s: hit %d, min range %.3f m, miss %.3f m, observer active at %.2f s, hold ticks %d, lost %d, re-anchors %d\n",
                     arm_name.c_str(), scen_name.c_str(), e.m.min_range < Engagement::kHitRadiusM ? 1 : 0, e.m.min_range, e.m.miss,
                     e.m.leso_active_t, e.m.hold_ticks, e.m.lost_frames, e.m.reanchors);
        return 0;
    }

    // Where the twist allocation has authority: the camera azimuth's sensitivity |g| to a rotation about
    // the thrust axis (lambda_dot_c(b3) = cos(eps) / cos(eps - theta) at zero bank, eps the camera's
    // angle off the thrust axis) over the mid-course window of the base arm, and the share of the
    // window's ticks below the Tikhonov constant g0 = 0.25, where the allocation fades to nothing.
    int sens_table()
    {
        std::printf("the twist allocation's authority: |g| = |dlambda_c/dk| about the thrust axis, base arm, over range > %.0f m (g0 = 0.25)\n",
                    Engagement::kMetricRangeM);
        std::printf("%-10s %5s | %6s %6s %6s %6s | %7s | %6s %6s %6s\n", "scenario", "lag", "|g| p5", "p50", "p95", "max",
                    "|g|<g0", "eps p5", "p50", "p95");
        for (const Scenario& s0 : bench_scenarios()) {
            for (double lag : {0.0, 0.05}) {
                Scenario s = s0;
                const Fidelity fid = {lag, 0.02, 1, false, 0};
                const Engagement e = run_engagement(s, find_arm("base"), fid);
                std::vector<double> g = e.m.sens_abs, eps = e.m.eps_deg;
                std::sort(g.begin(), g.end());
                size_t below = 0;
                for (double x : g) below += x < 0.25;
                std::printf("%-10s %5.2f | %s %s %s %s | %6.0f%% | %s %s %s\n", s.name, lag, f(quantile(g, 0.05), 6, 3).c_str(),
                            f(quantile(g, 0.5), 6, 3).c_str(), f(quantile(g, 0.95), 6, 3).c_str(), f(maximum(g), 6, 3).c_str(),
                            100.0 * static_cast<double>(below) / std::max<size_t>(g.size(), 1), f(quantile(eps, 0.05), 6, 1).c_str(),
                            f(quantile(eps, 0.5), 6, 1).c_str(), f(quantile(eps, 0.95), 6, 1).c_str());
            }
        }
        return 0;
    }

    // The metrics against what the engagement has independently of them: the closest approach the run
    // tracked itself, the carried-out pass against a grid search over the same samples, the truth at
    // the trigger (the camera on the target, no bank, no camera rate yet), the bank held through the
    // boost, the observer's take-over after the launch quarantine (2.5 s), and the counts' bounds.
    void check_metrics(const Engagement& e)
    {
        const Engagement::Metrics& m = e.m;
        const std::string name = e.s.name;
        require(m.min_range == e.min_range, name + ": metrics: the closest approach differs from the run's own");
        const int pre = (m.capture_tick >= 0) ? m.capture_tick - 1 : m.min_range_tick;
        require(pre >= 0 && pre < static_cast<int>(e.rel_hist.size()), name + ": metrics: no sample to carry the pass from");
        const Eigen::Vector3d r = e.rel_hist[pre], v = e.vrel_hist[pre];
        double grid = 1e9;
        for (int i = 0; i <= 10000; ++i)
            grid = std::min(grid, (r + v * (i * 1e-4)).norm());
        require(std::isfinite(m.miss) && m.miss <= grid + 1e-9 && grid - m.miss <= v.norm() * 1e-4 + 1e-6,
                name + ": metrics: the carried-out pass " + std::to_string(m.miss) + " m is not the grid search's " + std::to_string(grid) + " m");
        require(m.cmd_ticks > 0 && m.cmd_ticks <= m.window_ticks && m.wz_at_rail >= 0 && m.wz_at_rail <= m.cmd_ticks,
                name + ": metrics: the window's counts are inconsistent");
        require(m.leso_active_t > 2.4 && m.leso_active_t < 2.7, name + ": metrics: the observer's activation is not after the 2.5 s quarantine");
        require(e.diag.size() == static_cast<size_t>(kTicks) * kDiagValues, name + ": metrics: the diag is not filled");
        // at the trigger the camera axis is the launcher's up axis (joint at 90 deg): its azimuth is the
        // launcher heading's, +y; the target's azimuth comes from the scenario
        const Eigen::Vector3d t0 = e.target(0.0);
        const double want_az_err = std::abs(wrapAngle(std::atan2(t0.y(), t0.x()) - kPi / 2.0)) / kDeg;
        require(std::abs(e.diag[6] - want_az_err) < 1e-9, name + ": metrics: the camera azimuth error at the trigger, " +
                std::to_string(e.diag[6]) + " deg, is not the geometry's " + std::to_string(want_az_err) + " deg");
        require(std::isnan(e.diag[kDiagValues * 0 + 7]), name + ": metrics: a camera azimuth rate at the first tick");
        if (e.s.ground_launch) {            // the attitude is held until the latch opens at 0.45 s
            for (int k = 0; k <= 45; ++k)
                require(e.diag[k * kDiagValues + 8] == 0.0, name + ": metrics: the bank is not zero while the craft is held (tick " +
                        std::to_string(k) + ")");
        }
        require(std::isfinite(e.diag[kDiagValues + 7]), name + ": metrics: the camera azimuth rate at tick 1 is not finite");
    }
}

int main(int argc, char** argv)
{
    const bool record = argc > 1 && std::strcmp(argv[1], "--record") == 0;
    const bool bench_mode = argc > 1 && std::strcmp(argv[1], "--bench") == 0;
    const bool calib_mode = argc > 1 && std::strcmp(argv[1], "--calib") == 0;
    const bool trace_mode = argc > 1 && std::strcmp(argv[1], "--trace") == 0;
    const bool sens_mode = argc > 1 && std::strcmp(argv[1], "--sens") == 0;
    int status = 0;
    try {
        if (bench_mode)
            return bench(argc, argv);
        if (calib_mode)
            return calib();
        if (sens_mode)
            return sens_table();
        if (trace_mode)
            return trace(argc > 2 ? argv[2] : "base", argc > 3 ? argv[3] : "acceptance", argc > 4 ? std::atof(argv[4]) : 0.0,
                         argc > 5 ? std::atof(argv[5]) : 0.02, argc > 6 ? std::atoi(argv[6]) : 1,
                         argc > 7 ? std::strcmp(argv[7], "vehicle") == 0 : false, argc > 8 ? std::atof(argv[8]) : kNaN);
        if (argc > 1 && !record) {
            std::fprintf(stderr, "usage: attitude_decoupling_bench [--record | --bench [options] | --calib | --sens | --trace <arm> <scenario> [lag] [joint tau] [stream] [window] [phase0]]\n");
            std::fprintf(stderr, "       --bench options: --lag 0,0.05 --tau 0.02,0.12,0.5 --stream 1,2 --window default,vehicle --loss N --arms a,b --scen a,b --phases N\n");
            return 2;
        }
        // (1) the additions are inert: the golden latch engagement with every new field at its default
        if (!record) {
            Scenario s = scenarios()[0];
            Engagement e(s);
            const std::vector<double> values = e.run();
            require(fnv1a(values) == gcg::kLatch.hash,
                    "the golden latch engagement with the bench's fields at their defaults no longer hashes to guidance_chain_golden::kLatch");
            require(values.size() == gcg::kLatch.count, "the latch engagement's value count differs from the golden table");
            require(e.m.hold_ticks == 0 && e.diag.size() == static_cast<size_t>(kTicks) * kDiagValues, "the hold-off engagement: no hold tick, the diag filled");
            for (size_t k = 0; k < e.diag.size() / kDiagValues; ++k)
                require(std::isnan(e.diag[k * kDiagValues + 0]), "the hold off: yaw_hold_swing must stay NaN on every tick");
            require(e.m.lost_frames == 0 && e.m.reanchors == 0, "the default tracker never loses the target");
            check_metrics(e);
            // the golden engagement's counts, recorded 2026-12-29 with the window "mission ticks with the true
            // range above 12 m": they move only with the window rule or the engagement (which the hash pins)
            require(e.m.window_ticks == 455 && e.m.cmd_ticks == 446, "the latch engagement's window: " +
                    std::to_string(e.m.window_ticks) + " window ticks, " + std::to_string(e.m.cmd_ticks) + " with a command (455 / 446 recorded)");
            require(e.m.capture_tick == 479 && e.m.min_range_tick == 489, "the latch engagement's capture at tick " +
                    std::to_string(e.m.capture_tick) + ", closest approach at " + std::to_string(e.m.min_range_tick) + " (479 / 489 recorded)");
            std::printf("[ok] the golden latch engagement with the bench's fields at its defaults: hash 0x%016llx, bit for bit against commit 2f012bd (%d published, %d boxes, min range %.3f m at tick %d; capture tick %d; miss %.3f m, %d command ticks over %d window ticks)\n",
                        static_cast<unsigned long long>(gcg::kLatch.hash), e.published, e.boxes, e.min_range, e.m.min_range_tick,
                        e.m.capture_tick, e.m.miss, e.m.cmd_ticks, e.m.window_ticks);
        }
#ifndef ATTITUDE_DECOUPLING_RECORD
        // (2) the law-on golden
        const adg::Golden* tables[] = {&adg::kHoldLatch, &adg::kHoldLatchLat, &adg::kHoldTwist, &adg::kHoldStandingLat,
                                       &adg::kHoldSteep};
        static_assert(sizeof(tables) / sizeof(tables[0]) == 5, "one table per law-on engagement");
        const Scenario holds[] = {hold_latch_scenario(), hold_latch_lat_scenario(), hold_twist_scenario(),
                                  hold_standing_lat_scenario(), hold_steep_scenario()};
        const char* names[] = {"kHoldLatch", "kHoldLatchLat", "kHoldTwist", "kHoldStandingLat", "kHoldSteep"};
        for (int i = 0; i < 5; ++i) {
            Engagement e(holds[i]);
            const std::vector<double> values = e.run();
            require(e.plant_finite(), std::string(holds[i].name) + ": the plant's state is not finite");
            // a command on nearly every guided tick from the first frame's arrival (9) until the capture
            // (the golden standing engagement itself publishes 510 of its 514)
            require(e.published >= std::min(kTicks, e.m.capture_tick < 0 ? kTicks : e.m.capture_tick) - 20,
                    std::string(holds[i].name) + ": the node published too few commands");
            // the engagement must create the condition: the hold acted, with a swing worth holding
            require(e.m.hold_ticks > 40, std::string(holds[i].name) + ": the hold acted on too few ticks");
            if (i == 4) {
                // the steep engagement must create the fade: ticks with the fade strictly between 0 and 1
                // (the camera between 60 and 72 deg of elevation: 61 of them on 2026-12-29)
                int partial = 0;
                for (size_t k = 0; k < e.diag.size() / kDiagValues; ++k) {
                    const double fade = e.diag[k * kDiagValues + 3];
                    partial += std::isfinite(fade) && fade > 0.0 && fade < 1.0;
                }
                require(partial > 20, std::string(holds[i].name) + ": the camera never reached the hold's fade (" +
                        std::to_string(partial) + " partial-fade ticks)");
            }
            require(maximum(e.m.swing_abs) > 0.1, std::string(holds[i].name) + ": the tilt channel never swung the camera by more than 0.1 rad/s");
            check_metrics(e);
            // the allocation each engagement runs: with the fraction 0 no thrust-axis part is asked or
            // used; with the fraction 1 the twist has authority (|sens| well above the regulariser) and
            // is used; the lateral cap in force is max_att_rate (2 rad/s) without lateral_rate_max,
            // the 0.5 of the scenario with it
            double twist_max = 0.0, lat_max = 0.0, lat_min = 1e9, sens_max = 0.0;
            for (size_t k = 0; k < e.diag.size() / kDiagValues; ++k) {
                const double* d = &e.diag[k * kDiagValues];
                if (!std::isfinite(d[0]))
                    continue;
                twist_max = std::max(twist_max, std::abs(d[2]));
                lat_max = std::max(lat_max, d[4]);
                lat_min = std::min(lat_min, d[4]);
                sens_max = std::max(sens_max, std::abs(d[5]));
            }
            if (holds[i].yaw_hold_twist_frac == 0.0)
                require(twist_max == 0.0 && sens_max == 0.0, std::string(holds[i].name) + ": with the fraction 0 the hold must put nothing on the thrust axis");
            else
                require(twist_max > 0.1 && maximum(e.m.sens_abs) > 0.3, std::string(holds[i].name) + ": the twist allocation had no authority to use");
            if (holds[i].lateral_rate_max > 0.0)
                require(lat_max <= holds[i].lateral_rate_max + 1e-9 && lat_min > 0.0, std::string(holds[i].name) + ": the lateral cap in force is not the scenario's");
            else
                require(lat_max == 2.0 && lat_min == 2.0, std::string(holds[i].name) + ": without lateral_rate_max the cap in force must be max_att_rate, 2 rad/s");
            const std::vector<double> both = law_on_values(values, e.diag);
            compare_hold(*tables[i], both);
            std::printf("[ok] %s: bit for bit against the law-on table of 2026-12-29 (hash 0x%016llx, %d published, %d boxes, min range %.3f m, miss %.3f m; hold on %d window ticks, max swing %.3f rad/s, max |twist| %.3f rad/s)\n",
                        holds[i].name, static_cast<unsigned long long>(fnv1a(both)), e.published, e.boxes, e.min_range, e.m.miss,
                        e.m.hold_ticks, maximum(e.m.swing_abs), row_of(names[i], holds[i], e).twist_max);
        }
        std::printf("%d checks, 0 failures\n", checks);
#endif
        if (record) {
            std::printf("// Generated by test/attitude_decoupling_bench.cpp --record: do not edit.\n"
                         "#pragma once\n\n"
                         "#include <cstdint>\n"
                         "#include <limits>\n\n"
                         "// A value that is not a number in the record (no command on that tick, the hold off) and the two infinities.\n"
                         "#define ATTITUDE_DECOUPLING_NAN std::numeric_limits<double>::quiet_NaN()\n"
                         "#define ATTITUDE_DECOUPLING_INF std::numeric_limits<double>::infinity()\n\n"
                         "// The camera-azimuth hold's law-on engagements: every value (the engagement's 56 per tick and the\n"
                         "// bench's 9: the hold's swing, world and twist rates, fade, lateral cap, twist sensitivity; the truth's\n"
                         "// camera azimuth error, its rate, the bank) hashed with FNV-1a, and twelve readable rows each.\n"
                         "// Recorded on 2026-12-29 from the working tree = commit 65bf48f plus the camera-azimuth hold\n"
                         "// (second recording of that day: the first table was of the hold's first form - the world-vertical\n"
                         "// part a hard clamp at the budget, the thrust-axis part added as a world vector to the body rates\n"
                         "// (controller_camera_hold_test found that); this one is of the second - the thrust-axis part in the\n"
                         "// body frame, the world-vertical part letting go of a swing it cannot cancel)\n"
                         "// (controller.yaw_hold_rate_max / yaw_hold_twist_frac / lateral_rate_max), with the package's flags\n"
                         "// (g++ -std=gnu++17 -O3 -DNDEBUG); the md5 of src/advanced_hybrid_controller.h at the recording\n"
                         "// is stated at the end of this header. The engagements (the golden latch engagement: a launcher\n"
                         "// start with the held boost released at 0.45 s, the strapdown attitude, a 5 m orbit at 2.5 m/s,\n"
                         "// 50 m up, 70 m ahead):\n"
                         "//   kHoldLatch     yaw_hold_rate_max 1.0 rad/s (the world-vertical form)\n"
                         "//   kHoldLatchLat  ... plus lateral_rate_max 0.5 rad/s and the tracker's box lagging 50 ms\n"
                         "//   kHoldTwist     yaw_hold_rate_max 1.0, yaw_hold_twist_frac 1.0 (the twist allocation), the camera\n"
                         "//                  pose streamed every second tick\n"
                         "//   kHoldStandingLat  the golden standing engagement (a hover handover from rest, no boost, a 5 m orbit\n"
                         "//                  at 3 m/s, 30 m up) with yaw_hold_rate_max 1.0 and lateral_rate_max 0.5\n"
                         "//   kHoldSteep     the latch engagement with the balloon 55 m up and 30 m ahead (the camera passes 60 deg\n"
                         "//                  of elevation: the hold's fade reaches the law), yaw_hold_rate_max 1.0, joint window 45..110\n"
                         "// Build and re-record only with a deliberate reason (the last line of the file is the md5 of\n"
                         "// src/advanced_hybrid_controller.h at the recording, appended by the command):\n"
                         "//   g++ -std=gnu++17 -O3 -DNDEBUG -I/usr/include/eigen3 -DATTITUDE_DECOUPLING_RECORD test/attitude_decoupling_bench.cpp -o /tmp/adb && /tmp/adb --record > test/attitude_decoupling_golden.h && echo \"// md5 of src/advanced_hybrid_controller.h at the recording: $(md5sum src/advanced_hybrid_controller.h | cut -d' ' -f1)\" >> test/attitude_decoupling_golden.h\n"
                         "namespace attitude_decoupling_golden\n"
                         "{\n"
                         "    constexpr int kGoldenRows = %d;\n"
                         "    constexpr int kGoldenValues = %d;\n"
                         "    struct Golden\n"
                         "    {\n"
                         "        const char* name;\n"
                         "        uint64_t hash;\n"
                         "        size_t count;\n"
                         "        int per_row;\n"
                         "        int rows;\n"
                         "        int ticks[kGoldenRows];\n"
                         "        double checkpoint[kGoldenRows][kGoldenValues];\n"
                         "    };\n\n",
                         adg::kGoldenRows, adg::kGoldenValues);
            const Scenario holds[] = {hold_latch_scenario(), hold_latch_lat_scenario(), hold_twist_scenario(),
                                      hold_standing_lat_scenario(), hold_steep_scenario()};
            const char* names[] = {"kHoldLatch", "kHoldLatchLat", "kHoldTwist", "kHoldStandingLat", "kHoldSteep"};
            for (int i = 0; i < 5; ++i) {
                Engagement e(holds[i]);
                const std::vector<double> values = e.run();
                emit_hold(names[i], law_on_values(values, e.diag));
                std::fprintf(stderr, "%s: hash 0x%016llx, %d published, %d boxes, min range %.3f m at tick %d, capture tick %d, miss %.3f m, hold ticks %d, max swing %.3f\n",
                             holds[i].name, static_cast<unsigned long long>(fnv1a(law_on_values(values, e.diag))), e.published, e.boxes,
                             e.min_range, e.m.min_range_tick, e.m.capture_tick, e.m.miss, e.m.hold_ticks, maximum(e.m.swing_abs));
            }
            std::printf("}\n");
            std::fprintf(stderr, "recorded: %d checks\n", checks);
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "attitude_decoupling_bench: FAIL - %s\n", e.what());
        status = 1;
    }
    return status;
}
