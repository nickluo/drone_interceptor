#include "../src/advanced_hybrid_controller.h"

namespace
{
    void require(bool condition, const char *message)
    {
        if (!condition)
            throw std::runtime_error(message);
    }

    AdvancedHybridController controller(bool fov = true)
    {
        const double half_v = std::atan((960.0 / 1536.0) * std::tan(36.0 * M_PI / 180.0));
        AdvancedHybridController c(5.0, 5.0, 20.0, 65.0, half_v,
                                   36.0 * M_PI / 180.0, 0.65, 12.0, fov,
                                   0.0, 3.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_gimbal(true);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(2.0, 4.0, 12.0);
        return c;
    }

    std::vector<double> command(AdvancedHybridController &c, double dz, double offset,
                                double time = 0.0, double vz = 0.0,
                                const Eigen::Matrix3d &rotation = Eigen::Matrix3d::Identity())
    {
        const Eigen::Vector3d relative(30.0, 0.0, dz);
        const double elevation = std::atan2(dz, 30.0);
        return c.compute_control(rotation, 0.0, 0.0, relative, elevation, time, 0.0, vz, 0.0,
                                 Eigen::Vector3d::Zero(), elevation + offset);
    }
}

int main()
{
    constexpr double camera_offset = 20.0 * M_PI / 180.0;
    auto baseline = controller(false);
    const auto climb = command(baseline, 10.0, camera_offset);
    require(climb[0] > 9.81, "baseline must request ground climb");
    auto corrected = controller();
    for (int tick = 0; tick < 200; ++tick) {
        const auto result = command(corrected, 10.0, camera_offset, tick * 0.01);
        require(std::abs(result[0] - climb[0]) < 1e-10,
                "upper target below boresight must not suppress climb");
    }
    auto centered = controller();
    require(std::abs(command(centered, 10.0, 0.0)[0] - climb[0]) < 1e-10,
            "centered upper target behavior changed");
    for (double offset : {-camera_offset, camera_offset}) {
        corrected = controller();
        require(std::abs(command(corrected, 0.0, offset)[0] - 9.81) < 1e-10,
                "co-altitude camera pointing error must not inject climb or descent");
    }

    baseline = controller(false);
    const auto descent = command(baseline, -10.0, -camera_offset);
    corrected = controller();
    require(std::abs(command(corrected, -10.0, -camera_offset)[0] - descent[0]) < 1e-10,
            "lower target above boresight must not turn descent into climb");

    corrected = controller();
    require(command(corrected, -10.0, camera_offset)[0] == 2.0,
            "normal lower-target descent must remain available");
    corrected = controller();
    require(command(corrected, 10.0, -camera_offset)[0] >= 9.81,
            "normal upper-target FOV climb must remain available");

    baseline = controller(false);
    corrected = controller();
    const auto brake = command(baseline, 1.0, camera_offset, 0.0, 4.0);
    require(brake[0] < 9.81, "baseline must brake an existing climb");
    require(std::abs(command(corrected, 1.0, camera_offset, 0.0, 4.0)[0] - brake[0]) < 1e-10,
            "vertical braking must not be replaced with a takeoff thrust floor");

    for (double roll : {0.0, 0.5, 1.0}) {
        const Eigen::Matrix3d rotation = Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()).toRotationMatrix();
        baseline = controller(false);
        corrected = controller();
        require(std::abs(command(corrected, 10.0, camera_offset, 0.0, 0.0, rotation)[0] -
                         command(baseline, 10.0, camera_offset, 0.0, 0.0, rotation)[0]) < 1e-10,
                "actual-attitude thrust compensation changed");
    }

    // ---- Ground-launch boost: nothing without a ground launch --------------------------------------------------
    // Configured but not armed (an airborne handover): the guidance's command, no boost. The
    // boost itself - the held attitude, thrust_g, the latch release, the fallback exits - is
    // controller_launch_hold_test.cpp and controller_launch_release_test.cpp.
    auto plain = controller();
    plain.set_launch_boost(2.0, 3.0, 3.0);
    require(std::abs(command(plain, 0.0, 0.0)[0] - 9.81) < 1e-9,
            "boost must not fire without a ground launch (airborne handover)");

    // ---- 2026-11-08 orbit-intercept regression: bank-keyed lateral taper --------------------
    // A banked body must lose LATERAL guidance authority: with a single-axis gimbal the
    // rolled image derotation injects false azimuth (err ~ j*sin(roll)); the bearing-rate
    // law chasing it deepens the bank and the loop ran away on 2026-11-08 orbit-intercept
    // runs (roll to -74 deg, rates saturated, target walked out of the FOV). Differential
    // test: the roll-rate response to a measured bearing rate (los_rate) at 50 deg of bank
    // must nearly vanish (taper zero past a_lat_bank_end_=45 deg), while a level body keeps
    // the full lateral response; 25 deg of bank keeps a reduced response. The law runs as in
    // a mission's launch quarantine, no scale-free range in hand (the observer inactive).
    // The 20..45 window checked first is the header's (and the frozen harness profile's);
    // the vehicle profile flies 45/60 since 2026-12-17 (checked below): full authority to
    // 45 deg of bank, the taper's zero kept at the 60 deg the real loop ran away past.
    for (double start_deg : {20.0, 45.0})
    {
        const double end_deg = (start_deg == 20.0) ? 45.0 : 60.0;
        const Eigen::Vector3d rel(30.0, 0.0, -5.0);
        const double el = std::atan2(-5.0, 30.0);
        const double bearing_rate = 0.3;  // rad/s measured LOS rate -> lateral PN demand
        auto taper = [&](double bank_deg) {
            const double s0 = std::sin(start_deg * M_PI / 180.0), s1 = std::sin(end_deg * M_PI / 180.0);
            const double key = std::sin(bank_deg * M_PI / 180.0);      // level body: |R(2,1)| = sin(roll)
            return std::max(0.0, std::min(1.0, (s1 - key) / (s1 - s0)));
        };
        auto lateral_response = [&](const Eigen::Matrix3d &rotation) {
            auto quiet = controller();
            quiet.set_lateral_bank_attenuation(start_deg, end_deg);
            const auto cmd_quiet = quiet.compute_control(
                rotation, 0.0, 0.0, rel, el, 0.0, 0.0, 0.0, 0.0, Eigen::Vector3d::Zero(), el);
            auto tracking = controller();
            tracking.set_lateral_bank_attenuation(start_deg, end_deg);
            const auto cmd_track = tracking.compute_control(
                rotation, 0.0, 0.0, rel, el, 0.0, 0.0, 0.0, bearing_rate, Eigen::Vector3d::Zero(), el);
            return std::abs(cmd_track[1] - cmd_quiet[1]);
        };
        const double level_response = lateral_response(Eigen::Matrix3d::Identity());
        // the lateral demand is the taper times the level demand, and the roll-rate answer is
        // monotone in it: check the taper at the angles that matter, then the response at two
        auto at = [&](double bank_deg) {
            return lateral_response(
                Eigen::AngleAxisd(bank_deg * M_PI / 180.0, Eigen::Vector3d::UnitX()).toRotationMatrix());
        };
        require(level_response > 0.2,
            "level body must answer a measured bearing rate with lateral (roll-rate) demand");
        if (start_deg == 20.0) {
            const double banked25_response = at(25.0), banked50_response = at(50.0);
            require(banked25_response < 0.9 * level_response,
                    "25 deg of bank must reduce the lateral response (taper window 20..45 deg)");
            require(banked50_response < 0.1 * level_response + 1e-9,
                    "50 deg of bank must nearly eliminate the lateral response (taper ends at 45 deg)");
            std::fprintf(stderr, "bank taper 20/45: level=%.4f bank25=%.4f bank50=%.4f\n",
                         level_response, banked25_response, banked50_response);
        } else {
            // the vehicle profile's window (2026-12-17)
            for (double bank_deg : {0.0, 20.0, 30.0, 40.0, 44.9})
                require(std::abs(taper(bank_deg) - 1.0) < 1e-9, "45/60: full authority below 45 deg of bank");
            require(std::abs(taper(50.0) - 0.629) < 0.002 && std::abs(taper(55.0) - 0.295) < 0.002,
                    "45/60: 63 % at 50 deg, 29 % at 55 deg");
            require(taper(60.0) == 0.0 && taper(70.0) == 0.0, "45/60: no lateral authority from 60 deg of bank");
            // this engagement sits at the tilt cap, where the roll-rate answer already falls with
            // the bank inside the window (0.85 at 10 deg, 0.55 at 30 deg for every window): what the
            // window decides is where it vanishes - 45 deg for 20/45, 60 deg for 45/60
            const double banked50_response = at(50.0), banked55_response = at(55.0), banked62_response = at(62.0);
            require(banked50_response > 0.15 * level_response && banked55_response > 0.10 * level_response,
                    "45/60: 50 and 55 deg of bank keep a lateral response (zero with the 20/45 window)");
            require(banked62_response < 0.1 * level_response + 1e-9,
                    "45/60: past 60 deg of bank the lateral response vanishes");
            std::fprintf(stderr, "bank taper 45/60: level=%.4f bank50=%.4f bank55=%.4f bank62=%.4f\n",
                         level_response, banked50_response, banked55_response, banked62_response);
        }
    }

    // ---- no static nose-up cap ---------------------------------------------------------------
    // controller.gimbal_nose_up_max_deg (35 deg, "the C20S +40 deg up-travel") was an
    // identity-mount figure and was removed on 2026-12-14. Target BEHIND the boresight
    // (azimuth error pi) asks for a 65 deg nose-up tilt; the former cap rotated it up to
    // -35 deg. Nothing limits the nose-up tilt statically any more: the reference keeps its
    // raw tilt and every command stays finite and bounded. (The pitch-plane clamp operator
    // is exercised where it still binds - the field-of-regard limit - in
    // controller_gimbal_window_test.)
    auto uncapped = controller();
    uncapped.set_guidance_tuning(10.0, 4.0, 12.0);
    const Eigen::Vector3d behind(-30.0, 0.0, -10.0);
    const double el_behind = std::atan2(-10.0, 30.0);
    const auto behind_cmd = uncapped.compute_control(
        Eigen::Matrix3d::Identity(), 0.0, M_PI, behind, el_behind,
        0.0, 0.0, 0.0, 0.0, Eigen::Vector3d::Zero(), el_behind);
    require(std::isfinite(behind_cmd[0]) && behind_cmd[0] >= 1.99 && behind_cmd[0] < 50.0,
            "an uncapped nose-up demand must leave a finite, bounded thrust");
    require(std::abs(uncapped.last_debug_.tilt_fwd_raw + 65.0 * M_PI / 180.0) < 0.5 * M_PI / 180.0,
            "test geometry: the raw demand is a 65 deg nose-up tilt");
    require(uncapped.last_debug_.tilt_fwd < -60.0 * M_PI / 180.0,
            "no static nose-up cap: the reference keeps its nose-up tilt");
    for (double c : behind_cmd)
        require(std::isfinite(c) && std::abs(c) < 50.0,
                "an uncapped nose-up demand must leave finite, bounded commands");

    // ---- NaN r_est quarantine ---------------------------------------------------------------
    // A single NaN guidance frame must (1) still produce fully finite commands (the reference
    // holds the last finite attitude), and (2) leave no NaN in the EMA/slew states — the next
    // clean tick must resume with live rate commands and the outputs must reconverge to the
    // never-poisoned run. Before the quarantine, one NaN frame froze the rate law at zero
    // permanently (crn = NaN skips the cross-product branch) while thrust continued, and
    // clamped the vertical accel to the full-climb rail (clamp(NaN, lo, hi) = hi).
    constexpr double qnan = std::numeric_limits<double>::quiet_NaN();
    auto clean_run = controller();
    auto poisoned_run = controller();
    const auto tick = [](AdvancedHybridController &c, double t, double rx) {
        const Eigen::Vector3d rel(rx, 0.0, -10.0);
        const double el = std::atan2(-10.0, 30.0);
        return c.compute_control(Eigen::Matrix3d::Identity(), 0.0, 0.0, rel, el, t, 0.0, 0.0, 0.0,
                                 Eigen::Vector3d::Zero(), el);
    };
    tick(clean_run, 0.0, 30.0);
    tick(poisoned_run, 0.0, 30.0);
    const auto nan_cmd = tick(poisoned_run, 0.01, qnan);
    for (double c : nan_cmd)
        require(std::isfinite(c), "NaN frame must still produce finite commands (held reference)");
    const auto resumed = tick(poisoned_run, 0.02, 30.0);
    require(std::isfinite(resumed[2]) && resumed[2] != 0.0,
            "rate law must resume after a NaN frame (previously frozen at zero)");
    for (int i = 3; i <= 150; ++i) {
        tick(clean_run, i * 0.01, 30.0);
        tick(poisoned_run, i * 0.01, 30.0);
    }
    const auto clean_final = tick(clean_run, 1.51, 30.0);
    const auto poison_final = tick(poisoned_run, 1.51, 30.0);
    for (size_t i = 0; i < 4; ++i)
        require(std::abs(clean_final[i] - poison_final[i]) < 1e-3,
                "controller must fully reconverge after a NaN frame (EMA/slew state clean)");
    bool invalid_launch_rejected = false;
    try {
        plain.set_launch_boost(-1.0, 3.0, 3.0);
    } catch (const std::invalid_argument&) {
        invalid_launch_rejected = true;
    }
    require(invalid_launch_rejected, "invalid launch boost parameters accepted");
}
