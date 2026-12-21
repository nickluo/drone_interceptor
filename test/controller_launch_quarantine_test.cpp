// A ground launch's settings for the observer's launch quarantine (2026-12-18):
// AdvancedHybridController::set_launch_climb_margin, set_launch_climb_accel,
// set_launch_lateral_rate_max, set_launch_los_rate_tau and set_launch_yaw_rate_max.
//  - the climb: while the observer is held, the cascade asks for no more climb than margin x (own
//    horizontal speed along the sight line) x |dz| / horizontal range - the collision course's
//    own climb rate as the craft is realising it - instead of physics.v_climb from the first tick,
//    and the vertical acceleration is clamped to accel meanwhile: the craft approaches the bound
//    instead of running into it. Latched like the standing start's: a later dropout of the
//    elevation law runs the cascade bounded too.
//  - the lateral tilt reference: its slew is capped, and it continues from the attitude the craft
//    was held in when the boost ends, instead of from a reference that ran ahead during the boost;
//  - the quarantine law's measured LOS rate: low-passed with its own time constant;
//  - the heading channel: it turns against the camera azimuth swing that the tilt channel's
//    rotation imparts to the camera the pitch gimbal actually holds (the joint keeps the camera's
//    world elevation; the camera axis from the gimbal pose), within the launch's own budget; the
//    error law itself keeps max_yaw_rate.
// All five at 0 (the controller's and the node's defaults) leave every command as it was; the
// three pointing settings act in a ground launch's quarantine alone - not a standing start's (its
// hover handover keeps the law it has flown on), not once the observer is active, not with
// controller.ground_launch_pn off, not without the leso backend.
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_launch_quarantine_test.cpp -o /tmp/clq && /tmp/clq
#include "../src/advanced_hybrid_controller.h"

#include <algorithm>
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
            char buffer[200];
            std::snprintf(buffer, sizeof(buffer), "%s (got %.6f, want %.6f)", message, got, want);
            throw std::runtime_error(buffer);
        }
    }

    constexpr double DEG = M_PI / 180.0;
    constexpr double K_ATT = 5.0;        // the profile's attitude gain
    constexpr double K_YAW = 5.0;
    constexpr double K_AZ = 4.0;         // 1/s, vertical-speed tracking gain of the profile
    constexpr double G = 9.80665;
    constexpr double NaN = std::numeric_limits<double>::quiet_NaN();

    // The controller as the node configures it for the AirSim interceptor profile, with a boost
    // whose release the accelerometer shows and no dither.
    AdvancedHybridController flight_controller()
    {
        AdvancedHybridController c(3.5, K_ATT, K_YAW, 40.0, 65.0, 0.6, 0.6, 0.65, 12.0, true,
                                   M_PI / 2.0, 3.0, 5.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_a_z_slew(20.0);
        c.set_lateral_decay_floor(0.4);
        c.set_lat_decay_start(25.0);
        c.set_gimbal(true);
        c.set_g(G);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(1.5, K_AZ, 25.0, 0.0, 0.3, 15.0, 80.0);
        c.set_range_smooth_tc(0.3);
        c.set_apn_gain(0.6, 40.0);
        c.set_vertical_braking(0.0, 0.5);
        c.set_terminal_arrival(1.4, 35.0);
        c.set_arrival_axial_cap(0.0, 4.0);
        c.set_visual_speed_gain(2000.0, 11.0);
        c.set_terminal_speed_floor(12.0, 40.0, 0.6);
        c.set_turn_radius_cap_factor(0.5);
        c.set_axial_deadband(0.05);
        c.set_motion_gate_factor(1.0);
        c.set_lateral_tilt_attenuation(65.0, 85.0);
        c.set_lateral_bank_attenuation(45.0, 60.0);
        c.set_gimbal_window(20.0, 0.5);
        c.set_max_yaw_rate(0.15);
        c.set_launch_boost(4.0, 5.0, 2.0);
        c.set_launch_release(2.0, 0.02);
        return c;
    }

    struct Settings {
        double climb = 0.0, accel = 0.0, lateral = 0.0, tau = 0.0, yaw = 0.0;
    };
    const Settings OFF{};
    const Settings ON{1.5, 10.0, 0.5, 0.3, 1.2};       // the profile's values

    // ...with the launch settings, armed for a ground launch (the boost on its first tick), a
    // standing start, or nothing (a mission that starts in the air moving).
    AdvancedHybridController launch(const Settings &s, int kind = 0)
    {
        AdvancedHybridController c = flight_controller();
        c.set_launch_climb_margin(s.climb);
        c.set_launch_climb_accel(s.accel);
        c.set_launch_lateral_rate_max(s.lateral);
        c.set_launch_los_rate_tau(s.tau);
        c.set_launch_yaw_rate_max(s.yaw);
        if (kind == 0)
            c.begin_ground_launch();
        else if (kind == 1)
            c.begin_standing_start();
        return c;
    }

    Eigen::Matrix3d rpy(double roll, double pitch, double yaw)
    {
        const double cr = std::cos(roll), sr = std::sin(roll);
        const double cp = std::cos(pitch), sp = std::sin(pitch);
        const double cy = std::cos(yaw), sy = std::sin(yaw);
        Eigen::Matrix3d R;
        R << cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
             sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
             -sp,     cp * sr,                 cp * cr;
        return R;
    }

    Eigen::Vector3d rotated(const Eigen::Vector3d &axis, double angle, const Eigen::Vector3d &v)
    {
        return v * std::cos(angle) + axis.cross(v) * std::sin(angle) + axis * axis.dot(v) * (1.0 - std::cos(angle));
    }

    constexpr int HELD = 4;             // ticks on the latch: two below the release threshold, then the debounce
    const Eigen::Vector3d TARGET(60.0, 0.0, 45.0);   // 60 m ahead, 45 m up
    const double LOS_EL = std::atan2(45.0, 60.0);
    const Eigen::Vector3d STILL(3.0, 0.0, 0.0);
    const Eigen::Matrix3d LEVEL = Eigen::Matrix3d::Identity();
    // The camera-model checks' four attitudes: the hand-held launch (rolled 20 deg, nose-down 45
    // deg) as held and turned 30 deg in heading, rolled 24 deg and level, rolled -24 deg on a
    // heading of 70 deg; the camera on its pitch joint 10 deg off the thrust axis or 45 deg up it.
    const Eigen::Vector3d ON_AXIS(-std::sin(10.0 * DEG), 0.0, std::cos(10.0 * DEG));
    const Eigen::Vector3d OFF_AXIS(std::sin(45.0 * DEG), 0.0, std::cos(45.0 * DEG));
    const Eigen::Matrix3d MODEL_ATTITUDES[4] = {rpy(20.0 * DEG, 45.0 * DEG, 0.0), rpy(24.0 * DEG, 0.0, 0.0),
                                                rpy(20.0 * DEG, 45.0 * DEG, 30.0 * DEG), rpy(-24.0 * DEG, 0.0, 70.0 * DEG)};
    const Eigen::Vector3d MODEL_CAMERAS[4] = {ON_AXIS, OFF_AXIS, ON_AXIS, OFF_AXIS};

    // What one tick hands the controller. The craft level, its pitch gimbal looking at the target
    // (the camera's boresight elevation is the LOS elevation; NaN = no measurement, when the
    // field-of-view override takes a level camera for real).
    struct Frame {
        Eigen::Matrix3d R = LEVEL;
        double los_rate = 0.0;
        double camera_el = LOS_EL;
        Eigen::Vector3d v_own = STILL;
        double los_az_err = 0.0;
        double az_bore = NaN;           // NaN: the body's forward axis (boresightAzimuth)
        bool backend = true;
        bool held_reading = false;      // on the latch (i < 2) the accelerometer reads g cos(tilt), not 9 m/s^2
        double f_axis = NaN;            // NaN: 9 m/s^2 on the latch (i < 2), 30 free - the release is at HELD
    };

    // ...at TARGET (LOS_EL is its elevation), closing at 3 m/s, unless said otherwise.
    std::vector<double> tick(AdvancedHybridController &c, int i, const Frame &f = Frame(),
                              const LesoInput &leso = LesoInput(), const Eigen::Vector3d &target = TARGET,
                              double v_fwd = 3.0)
    {
        LesoInput in = leso;
        in.backend = f.backend;
        const double f_axis = std::isfinite(f.f_axis) ? f.f_axis
                           : (i >= 2) ? 30.0 : (f.held_reading ? G * f.R(2, 2) : 9.0);
        const double az_bore = std::isfinite(f.az_bore) ? f.az_bore : boresightAzimuth(f.R, nullptr);
        const double los_el = std::atan2(target(2), target.head<2>().norm());
        return c.compute_control(f.R, az_bore, f.los_az_err, target, Eigen::Vector3d::Zero(), los_el, i * 0.01,
                                 v_fwd, 0.0, f.v_own(2), 0.0, f.los_rate, Eigen::Vector3d::Zero(), f.camera_el,
                                 false, false, in, f.v_own, f_axis);
    }

    LesoInput observer_active(bool vertical_pn = true)
    {
        LesoInput active;
        active.backend = true;
        active.active = true;
        active.vertical_pn = vertical_pn;
        active.a_el = 0.0;
        active.lam_el = LOS_EL;
        active.a_az = 18.0;
        return active;
    }

    // The vertical command once the slew has settled on this state (200 ticks at 100 Hz).
    double settled_az(const Settings &s, const Eigen::Vector3d &v_own, const Frame &f = Frame(), int kind = 0)
    {
        AdvancedHybridController c = launch(s, kind);
        Frame frame = f;
        frame.v_own = v_own;
        for (int i = 0; i < 200; ++i)
            tick(c, i, frame);
        return c.last_debug_.a_z;
    }

    // Two controllers through the same 80 ticks: a stepped LOS rate, no camera elevation, an
    // alternating bearing error - not one command may differ.
    void same_commands(AdvancedHybridController &x, AdvancedHybridController &y, const char *message)
    {
        for (int i = 0; i < 80; ++i) {
            Frame f;
            f.los_rate = (i < 10) ? 0.0 : 0.3;
            f.camera_el = NaN;
            f.los_az_err = (i % 2) ? 0.3 : -0.3;
            f.v_own = Eigen::Vector3d(12.0, 0.0, 2.0);
            require(tick(x, i, f) == tick(y, i, f), message);
        }
    }

    void test_defaults_leave_every_command_as_it_was()
    {
        // one pair of controllers through the whole sequence (the EMA and slew states of the
        // reference, where two of the settings act, only exist from the second tick on)
        AdvancedHybridController plain = flight_controller(), off = launch(OFF);
        plain.begin_ground_launch();
        for (int i = 0; i < 300; ++i) {
            Frame f;
            f.los_rate = 0.02 * i;
            f.camera_el = 40.0 * DEG;
            f.v_own = Eigen::Vector3d(3.0, 0.0, 12.0);
            require(tick(plain, i, f) == tick(off, i, f),
                    "with all five settings at 0 every command must be the former law's");
        }
        AdvancedHybridController hover_plain = flight_controller(), hover_off = launch(OFF, 1);
        hover_plain.begin_standing_start();
        for (int i = 0; i < 300; ++i) {
            Frame f;
            f.los_rate = 0.02 * i;
            f.camera_el = 40.0 * DEG;
            f.v_own = Eigen::Vector3d(3.0, 0.0, 12.0);
            require(tick(hover_plain, i, f) == tick(hover_off, i, f),
                    "with all five settings at 0 a standing start must fly the former law too");
        }
    }

    void test_the_climb_follows_the_course_the_craft_is_realising()
    {
        // 1.5 s into the quarantine: 8 m/s along the sight line, 45 m over 60 m of range - the
        // course's climb rate is 6 m/s - and the craft already climbing at 14 m/s.
        const Eigen::Vector3d climbing(8.0, 0.0, 14.0);
        near(settled_az(OFF, climbing), 24.0, 1e-6,
             "off: the cascade asks for the v_climb cap, a_z = K_az (20 - 14)");
        Settings s;
        s.climb = 1.0;
        near(settled_az(s, climbing), -25.0, 1e-6, "margin 1: no more than the course's 6 m/s - braked at the clamp");
        s.climb = 1.5;
        near(settled_az(s, climbing), -20.0, 1e-6, "margin 1.5: 9 m/s of climb, a_z = K_az (9 - 14)");
        // on the course nothing is asked for
        near(settled_az(s, Eigen::Vector3d(8.0, 0.0, 9.0)), 0.0, 1e-6, "margin 1.5 at 9 m/s of climb: the bound does not act");
        // slower along the sight line, less climb; moving off the target, none
        near(settled_az(s, Eigen::Vector3d(4.0, 0.0, 9.0)), -18.0, 1e-6,
             "half the speed along the sight line: half the climb (4.5 m/s), braked at K_az x 4.5");
        near(settled_az(s, Eigen::Vector3d(-4.0, 0.0, 0.5)), -2.0, 1e-6,
             "moving off the target: no climb allowed (K_az x (0 - 0.5))");
        // the target BELOW the craft: the same bound on the descent's side - the course's own 9 m/s
        // (a wrong sign on dz would order a climb at a target below)
        {
            const Eigen::Vector3d below(60.0, 0.0, -45.0);
            const double el_below = std::atan2(-45.0, 60.0);
            AdvancedHybridController c = launch(s);
            for (int i = 0; i < 200; ++i) {
                LesoInput leso;
                leso.backend = true;
                c.compute_control(LEVEL, 0.0, 0.0, below, Eigen::Vector3d::Zero(), el_below, i * 0.01, 3.0, 0.0, -14.0,
                                  0.0, 0.0, Eigen::Vector3d::Zero(), el_below, false, false, leso,
                                  Eigen::Vector3d(8.0, 0.0, -14.0), (i < 2) ? 9.0 : 30.0);
            }
            near(c.last_debug_.a_z, 20.0, 1e-6, "target 45 m below, sinking at 14 m/s: K_az x (-9 - (-14))");
        }
        // a demand of the cascade's own below the bound stands: the bound is a cap, never a demand
        near(settled_az(s, Eigen::Vector3d(8.0, 0.0, 2.0)), 25.0, 1e-6, "climbing at 2 m/s: the cascade's 18 m/s demand is below the bound");
        // without the craft's own velocity (the vertical-speed reading still there), or with the
        // from-rest law switched off, the cascade as it was
        AdvancedHybridController no_velocity = launch(s);
        for (int i = 0; i < 200; ++i) {
            LesoInput leso;
            leso.backend = true;
            no_velocity.compute_control(LEVEL, 0.0, 0.0, TARGET, Eigen::Vector3d::Zero(), LOS_EL,
                                        i * 0.01, 3.0, 0.0, 14.0, 0.0, 0.0, Eigen::Vector3d::Zero(), LOS_EL, false, false,
                                        leso, Eigen::Vector3d(NaN, NaN, NaN), (i < 2) ? 9.0 : 30.0);
        }
        near(no_velocity.last_debug_.a_z, 24.0, 1e-6, "no own velocity: no bound");
        AdvancedHybridController off = launch(s);
        off.set_ground_launch_pn(false);
        for (int i = 0; i < 200; ++i) {
            Frame f;
            f.v_own = climbing;
            tick(off, i, f);
        }
        near(off.last_debug_.a_z, 24.0, 1e-6, "controller.ground_launch_pn off: no bound");
    }

    void test_the_climb_acceleration_is_capped_while_the_bound_is_in_force()
    {
        // 12 m/s along the sight line and not climbing: the bound is 13.5 m/s, the cascade asks
        // for its own 25 - and the vertical command is held at the cap while the bound is in force
        Settings s;
        s.climb = 1.5;
        s.accel = 10.0;
        AdvancedHybridController c = launch(s);
        for (int i = 0; i < 200; ++i) {
            Frame f;
            f.v_own = Eigen::Vector3d(12.0, 0.0, 0.0);
            tick(c, i, f);
            require(c.last_debug_.a_z <= 10.0 + 1e-9, "the vertical command never passes the cap under the bound");
        }
        near(c.last_debug_.a_z, 10.0, 1e-6, "capped at 10 m/s^2");
        // the cap is no demand: 1 m/s under the bound the cascade's own K_az x 1 stands
        near(settled_az(s, Eigen::Vector3d(8.0, 0.0, 8.0)), K_AZ, 1e-6, "1 m/s under the bound (9 m/s): K_az x 1, under the cap");
        // off with the cap at 0: the cascade's clamp; and a cap without the bound does nothing
        s.accel = 0.0;
        near(settled_az(s, Eigen::Vector3d(12.0, 0.0, 0.0)), 25.0, 1e-6, "no cap: physics.a_z_limit");
        Settings only_cap;
        only_cap.accel = 10.0;
        near(settled_az(only_cap, Eigen::Vector3d(12.0, 0.0, 0.0)), 25.0, 1e-6, "a cap without the bound does nothing");
    }

    void test_the_climb_bound_is_latched_like_the_standing_start_s()
    {
        // after the quarantine, on a tick the elevation law is handed back (the observer active,
        // vertical PN dropped: its feed went stale), the cascade runs bounded as it did while the
        // observer was held - the standing start's own rule for its bound
        Frame f;
        f.v_own = Eigen::Vector3d(8.0, 0.0, 14.0);
        AdvancedHybridController c = launch(ON);
        for (int i = 0; i < 260; ++i)
            tick(c, i, f, (i < 60) ? LesoInput() : observer_active(false));
        near(c.last_debug_.a_z, -10.0, 1e-6, "handed back after the quarantine: still the bound's K_az x (9 - 14), at the cap");
        AdvancedHybridController h = launch(OFF, 1);
        for (int i = 0; i < 260; ++i)
            tick(h, i, f, (i < 60) ? LesoInput() : observer_active(false));
        near(h.last_debug_.a_z, K_AZ, 1e-6, "a standing start's hand-back: its 2.5 x course (15 m/s), un-capped");
    }

    void test_a_standing_start_keeps_its_own_laws()
    {
        const Eigen::Vector3d climbing(8.0, 0.0, 14.0);
        // the hover handover: standing_start_climb_margin 2.5 (15 m/s at this state) whoever else is set
        near(settled_az(ON, climbing, Frame(), 1), 4.0, 1e-6, "its 2.5 x course (15 m/s), not the launch's 1.5 or its cap");
        near(settled_az(OFF, climbing, Frame(), 1), 4.0, 1e-6, "...as without the launch settings");
        // the quarantine law's LOS rate, the lateral reference's slew and the heading are the former
        // ones: a stepped rate, so the EMA is not transparent to it
        AdvancedHybridController bare = launch(OFF, 1), set = launch(ON, 1);
        for (int i = 0; i < 60; ++i) {
            Frame f;
            f.los_rate = (i < 10) ? 0.0 : 0.30;
            f.camera_el = 45.0 * DEG;
            f.los_az_err = 0.3;
            require(tick(bare, i, f) == tick(set, i, f), "a standing start: not one command differs");
        }
    }

    void test_the_pointing_settings_act_in_a_ground_launch_s_quarantine_alone()
    {
        // a mission that starts in the air moving: all five on against all five off
        AdvancedHybridController airborne_on = launch(ON, 2), airborne_off = launch(OFF, 2);
        same_commands(airborne_on, airborne_off, "an airborne mission must not see the launch settings");
        // controller.ground_launch_pn off: the three pointing settings too, not only the climb
        AdvancedHybridController pn_off_a = launch(OFF), pn_off_b = launch(Settings{0.0, 0.0, 0.5, 0.3, 0.7});
        pn_off_a.set_ground_launch_pn(false);
        pn_off_b.set_ground_launch_pn(false);
        same_commands(pn_off_a, pn_off_b, "controller.ground_launch_pn off: the pointing settings must not act");
        // without the leso backend (the observer never takes over there)
        AdvancedHybridController nobe_on = launch(Settings{0.0, 0.0, 0.5, 0.3, 0.7}), nobe_off = launch(OFF);
        for (int i = 0; i < 60; ++i) {
            Frame f;
            f.backend = false;
            f.los_rate = (i < 10) ? 0.0 : 0.3;
            f.camera_el = 45.0 * DEG;
            f.los_az_err = 0.3;
            require(tick(nobe_on, i, f) == tick(nobe_off, i, f), "without the backend the pointing settings must not act");
        }
    }

    void test_the_lateral_reference_moves_under_the_cap_once_the_boost_ends()
    {
        // a lateral demand (LOS rate 0.3 rad/s: 18 m/s^2) on a level craft: the reference runs for
        // the full tilt at max_att_rate without the cap, at the cap with it. The body is held level
        // here, so the roll command is K_att x the reference's lateral tilt.
        std::vector<double> uncapped, capped;
        AdvancedHybridController a = launch(OFF), b = launch(Settings{0.0, 0.0, 0.5});
        for (int i = 0; i < 40; ++i) {
            Frame f;
            f.los_rate = 0.30;
            f.camera_el = NaN;
            uncapped.push_back(tick(a, i, f)[1]);
            capped.push_back(tick(b, i, f)[1]);
        }
        for (int i = 0; i < HELD; ++i)
            near(uncapped[i], 0.0, 1e-12, "on the latch the attitude is held: no roll command");
        for (int i = HELD; i < 40; ++i) {
            near(capped[i], -K_ATT * 0.5 * 0.01 * (i - HELD + 1), 1e-9,
                 "with the cap the roll command grows K_att x 0.5 rad/s x time since the release (the release tick is the first step)");
            if (HELD + 2 <= i && i <= HELD + 4)   // while both references are slew-limited: the
                // capped one started again from the held attitude (level) at the release, so
                // compare how fast each moves, not where each is
                require(std::abs(uncapped[i] - uncapped[i - 1]) > 3.9 * std::abs(capped[i] - capped[i - 1]),
                        "without the cap the reference runs four times faster (max_att_rate 2.0)");
        }
        // the forward tilt keeps the common governor: with the lateral cap its reference is the
        // one without it, and its first step after the release (the attitude EMA's: 0.0067 rad
        // here) is past the 0.005 rad the lateral cap's own would have allowed. (0.0096 rad
        // until 2026-12-21: the leso backend's launch quarantine now runs its axial law at the
        // 0.88 speed floor - the level every recorded dash flies -, where a_fwd is
        // K_fwd x (v_des_eff x 0.12 - deadband) = 3.5 m/s^2 on the 25 m/s^2 climb demand.)
        AdvancedHybridController u = launch(OFF), v = launch(Settings{0.0, 0.0, 0.5});
        for (int i = 0; i < HELD + 2; ++i) {
            Frame f;
            f.los_rate = 0.30;
            f.camera_el = NaN;
            tick(u, i, f);
            tick(v, i, f);
            near(v.last_debug_.tilt_fwd, u.last_debug_.tilt_fwd, 1e-12,
                 "the forward tilt keeps the common governor: the lateral cap does not hold it back");
            if (i == HELD)
                require(v.last_debug_.tilt_fwd > 0.006 && v.last_debug_.tilt_fwd < 0.0075,
                        "this check wants the forward reference's first step past the lateral cap's");
        }
        // the thrust is not the cap's business
        AdvancedHybridController c = launch(OFF), d = launch(Settings{0.0, 0.0, 0.5});
        for (int i = 0; i < 40; ++i) {
            Frame f;
            f.los_rate = 0.30;
            f.camera_el = NaN;
            near(tick(d, i, f)[0], tick(c, i, f)[0], 1e-12, "the thrust is the same");
        }
        // out of the quarantine the common governor is back at once
        std::vector<double> late_plain, late_capped;
        AdvancedHybridController e = launch(OFF), g = launch(Settings{0.0, 0.0, 0.5});
        for (int i = 0; i < 60; ++i) {
            late_plain.push_back(tick(e, i, Frame(), (i < 40) ? LesoInput() : observer_active())[1]);
            late_capped.push_back(tick(g, i, Frame(), (i < 40) ? LesoInput() : observer_active())[1]);
        }
        require(late_capped == late_plain, "once the observer is active the lateral cap is gone");
    }

    void test_the_quarantine_law_s_los_rate_is_low_passed()
    {
        // the measured rate steps from 0 to 0.3 rad/s at the release: through a 0.3 s EMA the
        // law's rate is exactly 0.3 x (1 - (29/30)^30) 30 ticks on - the time constant itself
        {
            AdvancedHybridController c = launch(Settings{0.0, 0.0, 0.5, 0.3});
            for (int i = 0; i < HELD + 30; ++i) {
                Frame f;
                f.los_rate = (i < HELD) ? 0.0 : 0.3;
                f.camera_el = NaN;
                tick(c, i, f);
            }
            near(c.last_debug_.launch_lr, 0.3 * (1.0 - std::pow(29.0 / 30.0, 30)), 1e-9,
                 "the EMA's state after 30 ticks of 0.3: the asked time constant");
        }
        // both arms under the same lateral cap, so the roll command tells the EMA alone: through
        // it the law sees the step arrive a thirtieth at a time, and a one-tick spike is all but gone;
        // once both demands exceed the cap the two references move together, the filtered one
        // behind by what the EMA delayed it
        AdvancedHybridController plain = launch(Settings{0.0, 0.0, 0.5}), filtered = launch(Settings{0.0, 0.0, 0.5, 0.3});
        std::vector<double> step_plain, step_filtered;
        for (int i = 0; i < 80; ++i) {
            Frame f;
            f.los_rate = (i < HELD) ? 0.0 : 0.3;
            f.camera_el = NaN;
            step_plain.push_back(tick(plain, i, f)[1]);
            step_filtered.push_back(tick(filtered, i, f)[1]);
        }
        // the capped reference moves 0.005 rad a tick while the demand exceeds it, so the EMA shows
        // only in the first tick after the step (0.3 x 1/30 of the demand reaching the law)
        require(std::abs(step_filtered[HELD]) < 0.5 * std::abs(step_plain[HELD]) && std::abs(step_plain[HELD]) > 0.01,
                "the step reaches the law through the EMA: a thirtieth of it in its first tick");
        near(step_plain[40] - step_plain[35], step_filtered[40] - step_filtered[35], 1e-9,
             "once both demands exceed the cap the two references move at the same rate");
        require(std::abs(step_filtered[40] - step_plain[40]) > 0.05, "...the filtered one behind by what the EMA delayed it");
        // a one-tick spike of the measured rate (tracker lag) is spread over the time constant
        // at the law's input: a thirtieth of it reaches the law in its tick, decaying with the
        // rest - an energy-preserving filter: the lateral reference's own slew cap is what keeps
        // a spike out of the attitude
        {
            AdvancedHybridController c = launch(Settings{0.0, 0.0, 0.0, 0.3});
            for (int i = 0; i < 21; ++i) {
                Frame f;
                f.los_rate = (i == 20) ? 2.0 : 0.0;
                f.camera_el = NaN;
                tick(c, i, f);
            }
            near(c.last_debug_.launch_lr, 2.0 / 30.0, 1e-12, "a one-tick spike reaches the law a thirtieth at a time");
            for (int i = 21; i < 26; ++i) {
                Frame f;
                f.camera_el = NaN;
                tick(c, i, f);
            }
            near(c.last_debug_.launch_lr, (2.0 / 30.0) * std::pow(29.0 / 30.0, 5), 1e-12, "...and decays with the time constant");
        }
    }

    // The quarantine law's geometric APN (range x d(LOS rate)/dt + 2 x LOS rate x closing speed,
    // gain 0.6 within 40 m of the target) reads the same filtered rate as its PN term - both of
    // the rate's appearances, not only the PN's - and does not differentiate across the filter
    // going away. The APN is what a tracker-lag spike would reach otherwise: range times its
    // slope, 30 m x 200 rad/s^2 for a 2 rad/s spike.
    void test_the_geometric_apn_reads_the_filtered_rate_too()
    {
        const Eigen::Vector3d NEAR(24.0, 0.0, 18.0);      // 30 m off, the same elevation as TARGET
        constexpr double N = 3.5, V_PN = 12.0, K_APN = 0.6, RANGE = 30.0, YDOT_TC = 0.8;
        // the measured rate steps from 0 to 0.3 rad/s at the release, closing at 30 m/s. Through
        // the 0.3 s EMA the law's rate is 0.3 x 1/30: under the PN deadband, so the lateral
        // command is the APN's alone - its derivative term on the law's slope (1 rad/s^2, the
        // same as the measured one) and its transport term on the law's rate
        {
            AdvancedHybridController filtered = launch(Settings{0.0, 0.0, 0.0, 0.3}), plain = launch(OFF);
            for (int i = 0; i <= HELD; ++i) {
                Frame f;
                f.los_rate = (i < HELD) ? 0.0 : 0.3;
                f.camera_el = NaN;
                tick(filtered, i, f, LesoInput(), NEAR, 30.0);
                tick(plain, i, f, LesoInput(), NEAR, 30.0);
            }
            const double slope_ema = 0.01 / YDOT_TC;       // the EMA gain on d(rate)/dt per 10 ms tick
            near(filtered.last_debug_.a_lat, K_APN * (RANGE * slope_ema * (0.01 / 0.01) + 2.0 * 0.01 * 30.0), 1e-9,
                 "through the EMA the APN's two terms read the filtered rate, a thirtieth of the step");
            near(plain.last_debug_.a_lat,
                 N * V_PN * 0.3 + K_APN * (RANGE * slope_ema * (0.3 / 0.01) + 2.0 * 0.3 * 30.0), 1e-9,
                 "unfiltered the same step: the PN term, and the APN's on the measured rate");
        }
        // a one-tick spike of the measured rate (the tracker's box lagging a roll): unfiltered it
        // asks 94.2 m/s^2 - the PN term at its 1 rad/s clip and the APN's derivative on 200 rad/s^2;
        // through the EMA the whole law sees a thirtieth of it, the APN included
        {
            AdvancedHybridController filtered = launch(Settings{0.0, 0.0, 0.0, 0.3}), plain = launch(OFF);
            for (int i = 0; i < HELD + 6; ++i) {
                Frame f;
                f.los_rate = (i == HELD + 5) ? 2.0 : 0.0;
                f.camera_el = NaN;
                tick(filtered, i, f, LesoInput(), NEAR);
                tick(plain, i, f, LesoInput(), NEAR);
            }
            near(plain.last_debug_.a_lat, N * V_PN * 1.0 + K_APN * (RANGE * (0.01 / YDOT_TC) * 200.0 + 2.0 * 2.0 * 3.0), 1e-9,
                 "unfiltered: a 2 rad/s spike is 94.2 m/s^2 of lateral command");
            const double law_rate = 2.0 / 30.0;            // a thirtieth of the spike in its tick
            near(filtered.last_debug_.a_lat,
                 N * V_PN * law_rate + K_APN * (RANGE * (0.01 / YDOT_TC) * (law_rate / 0.01) + 2.0 * law_rate * 3.0), 1e-9,
                 "through the EMA: 4.54 m/s^2, the APN's derivative on the law's 6.67 rad/s^2");
        }
        // The law unfiltered on the tick after a filtered one (the filter's setting gone between
        // two ticks, or a non-finite measured rate): the APN's derivative restarts on the measured
        // rate - it does not take the step from the filtered value up to it for a slope. The rate
        // is 0.05 rad/s from the release: unfiltered its step wakes the APN (3.4 m/s^2 on top of
        // the PN term's 2.1); through the EMA neither answers. The filter is removed two ticks on:
        // the PN term's 2.1 m/s^2 alone from then on (the 4.67 rad/s^2 step taken for a slope
        // would have added 1.3 m/s^2 on that tick).
        {
            AdvancedHybridController c = launch(Settings{0.0, 0.0, 0.0, 0.3}), plain = launch(OFF);
            std::vector<double> plain_lat;
            for (int i = 0; i < HELD + 3; ++i) {
                Frame f;
                f.los_rate = (i < HELD) ? 0.0 : 0.05;
                f.camera_el = NaN;
                if (i == HELD + 2)
                    c.set_launch_los_rate_tau(0.0);
                tick(plain, i, f, LesoInput(), NEAR);
                plain_lat.push_back(plain.last_debug_.a_lat);
                tick(c, i, f, LesoInput(), NEAR);
                if (i < HELD + 2)
                    near(c.last_debug_.a_lat, 0.0, 1e-12, "through the EMA the step reaches neither the PN term nor the APN");
                else
                    near(c.last_debug_.a_lat, N * V_PN * 0.05, 1e-9,
                         "the filter gone: the PN term on the measured rate, and no step into the APN's derivative");
            }
            near(plain_lat[HELD], N * V_PN * 0.05 + K_APN * (RANGE * (0.01 / YDOT_TC) * (0.05 / 0.01) + 2.0 * 0.05 * 3.0), 1e-9,
                 "for contrast, unfiltered from the release: the step does wake the APN");
        }
    }

    void test_the_lateral_reference_continues_from_the_attitude_the_craft_was_held_in()
    {
        // The craft is held rolled 20 deg and nose-down 45 deg, and swings 30 deg in heading
        // while it is held (the hand). The reference states follow the launch axis - a vector
        // fixed in the world - in the camera's frame throughout the hold, so by the release they
        // have run to that axis's lateral tilt in the turned frame, which is not the craft's own
        // (the craft turned with its camera). With the cap on the lateral reference restarts from
        // the craft's own lateral tilt - and moves for the guidance's demand (none) at the cap.
        // The accelerometer reads g cos(tilt) on the latch, so HELD is the release.
        const Eigen::Matrix3d held = rpy(20.0 * DEG, 45.0 * DEG, 0.0);
        const Eigen::Matrix3d turned = rpy(20.0 * DEG, 45.0 * DEG, 30.0 * DEG);
        const Eigen::Vector3d z_now = turned.col(2);
        const double az_turned = boresightAzimuth(turned, nullptr);
        const double tilt_now = std::atan2(z_now.head<2>().norm(), z_now(2)) *
                               z_now.head<2>().normalized().dot(Eigen::Vector2d(-std::sin(az_turned), std::cos(az_turned)));
        const Eigen::Vector3d z_launch = held.col(2);
        const double tilt_launch_axis = std::atan2(z_launch.head<2>().norm(), z_launch(2)) *
                                        z_launch.head<2>().normalized().dot(Eigen::Vector2d(-std::sin(az_turned), std::cos(az_turned)));
        require(std::abs(tilt_launch_axis - tilt_now) > 0.3 && std::abs(tilt_now) > 0.3,
                "this check wants the launch axis and the craft's own tilt well apart in the turned frame");
        AdvancedHybridController plain = launch(OFF), cont = launch(Settings{0.0, 0.0, 0.5});
        std::vector<double> roll, roll0;
        for (int i = 0; i < 40; ++i) {
            Frame f;
            f.R = (i == 0) ? held : turned;                 // the launch attitude is taken at the first tick
            f.held_reading = true;
            f.camera_el = NaN;
            const auto a = tick(plain, i, f);
            const auto b = tick(cont, i, f);
            near(b[0], a[0], 1e-9, "the thrust is not the lateral continuity's business");
            roll.push_back(b[1]);
            roll0.push_back(a[1]);
            if (i == HELD) {
                near(cont.last_debug_.tilt_left, tilt_now, 1e-9,
                     "at the release the lateral reference is the craft's own lateral tilt in the camera's current frame");
                // without the continuity the reference is where the launch axis in the turned
                // frame had pulled it (its state after the hold's three EMA steps)...
                const double ran = tilt_now + (tilt_launch_axis - tilt_now) * (1.0 - std::pow(29.0 / 30.0, 3));
                require(std::abs(plain.last_debug_.tilt_left - tilt_now) > 0.5 * std::abs(ran - tilt_now),
                        "without the continuity the reference is well away from the craft's own tilt at the release");
            }
            if (i == HELD + 10)
                near(cont.last_debug_.tilt_left, tilt_now + 10 * 0.5 * 0.01, 1e-9,
                     "then it is worked off towards the demand (level) at the cap");
        }
        (void)roll; (void)roll0;
        // controller.ground_launch_pn switches the continuity off with the cap's law
        AdvancedHybridController x = launch(Settings{0.0, 0.0, 0.5}), y = launch(OFF);
        x.set_ground_launch_pn(false);
        y.set_ground_launch_pn(false);
        for (int i = 0; i < HELD + 2; ++i) {
            Frame f;
            f.R = (i == 0) ? held : turned;
            f.held_reading = true;
            f.camera_el = NaN;
            require(tick(x, i, f) == tick(y, i, f), "controller.ground_launch_pn off: no continuity either");
        }
    }

    void test_the_heading_turns_against_the_camera_swing_of_the_roll()
    {
        // level craft, camera on its gimbal 45 deg up the boresight azimuth, a lateral demand to
        // the left: the tilt channel rolls about the forward axis and the camera's azimuth turns
        // with it, one for one at 45 deg of elevation - so the heading channel turns at the
        // opposite roll rate about the vertical.
        AdvancedHybridController on = launch(Settings{0.0, 0.0, 0.5, 0.0, 0.7});     // the lateral reference under its cap
        for (int i = HELD + 1; i < 30; ++i) {
            Frame f;
            f.los_rate = 0.30;
            f.camera_el = 45.0 * DEG;
            const auto q = tick(on, i, f);
            require(std::abs(q[1]) < 0.7, "this check wants the roll rate inside the budget");
            near(q[3], q[1], 1e-9, "yaw = roll rate: the camera's azimuth is held (45 deg of camera elevation)");
        }
        // at 60 deg of camera elevation a roll swings the azimuth harder: the compensation follows
        // the geometry (az_dot = p x tan(el) for a camera in the body's symmetry plane)
        AdvancedHybridController high = launch(Settings{0.0, 0.0, 0.5, 0.0, 0.7});
        for (int i = HELD + 2; i < 12; ++i) {
            Frame f;
            f.los_rate = 0.30;
            f.camera_el = 60.0 * DEG;
            const auto q = tick(high, i, f);
            near(q[3], q[1] * std::tan(60.0 * DEG), 1e-9, "the compensation is the azimuth rate the commanded roll imparts");
        }
        // the camera axis is taken at the boresight's azimuth, not the sight line's: with the
        // balloon 0.3 rad off the boresight the geometry is still the boresight's
        {
            AdvancedHybridController off_axis = launch(Settings{0.0, 0.0, 0.5, 0.0, 0.7});
            std::vector<double> yaw, roll;
            for (int i = 0; i < 13; ++i) {
                Frame f;
                f.los_rate = 0.30;
                f.camera_el = 45.0 * DEG;
                f.los_az_err = 0.3;
                const auto q = tick(off_axis, i, f);
                yaw.push_back(q[3]);
                roll.push_back(q[1]);
            }
            for (std::size_t i = HELD + 1; i < yaw.size(); ++i)
                near(yaw[i] - 0.15, roll[i] * std::tan(45.0 * DEG), 1e-9,
                     "the camera axis is the boresight's, wherever the balloon is in the image");
        }
        // off without the budget, without a camera elevation to place the camera axis, out of the
        // quarantine, and for a standing start
        for (int kind = 0; kind < 5; ++kind) {
            AdvancedHybridController c = (kind == 4) ? launch(Settings{0.0, 0.0, 0.0, 0.0, 0.7}, 1)
                                       : (kind == 0) ? launch(OFF) : launch(Settings{0.0, 0.0, 0.0, 0.0, 0.7});
            for (int i = 0; i < 30; ++i) {
                Frame f;
                f.los_rate = 0.30;
                f.camera_el = (kind == 1) ? NaN : (kind == 2) ? 85.0 * DEG : 45.0 * DEG;
                const auto q = tick(c, i, f, (kind == 3) ? observer_active() : LesoInput());
                near(q[3], 0.0, 1e-12, "no compensation here");
            }
        }
        // the zenith fade: full below 63.4 deg of camera elevation (cos^2 0.2), fading to nothing
        // at 71.6 deg (cos^2 0.1) - no step of the whole budget where the swing is largest
        for (int k = 0; k < 3; ++k) {
            const double el = (k == 0) ? 60.0 : (k == 1) ? 68.0 : 72.0;
            AdvancedHybridController c = launch(Settings{0.0, 0.0, 0.0, 0.0, 5.0});   // the budget is never met
            for (int i = 0; i < HELD + 3; ++i) {
                Frame f;
                f.los_rate = 0.30;
                f.camera_el = el * DEG;
                const auto q = tick(c, i, f);
                if (i != HELD + 2)
                    continue;
                const double c2 = std::cos(el * DEG) * std::cos(el * DEG);
                const double fade = std::max(0.0, std::min(1.0, (c2 - 0.1) / 0.1));
                near(q[3], fade * q[1] * std::tan(el * DEG), 1e-9,
                     (k == 2) ? "past 71.6 deg: no compensation" : "the fade over cos^2 0.2 -> 0.1");
            }
        }
    }

    void test_the_compensation_holds_the_camera_the_gimbal_keeps()
    {
        // The hand-held launch: the craft held rolled 20 deg and nose-down 45 deg, the camera on
        // its pitch joint 10 deg off the thrust axis. The joint turns to keep the camera's world
        // elevation while the body moves, so the camera's azimuth under the commanded body rates
        // is not what a body-fixed axis would do (for a body-fixed camera the pitch-over of a
        // rolled body swings the azimuth one way; for the camera the gimbal holds, the other).
        // One 20 ms step of the commanded rates - the body by them, the joint about the body's y
        // axis back onto the camera's elevation - and the camera's azimuth change with the
        // compensation against without it, for four attitudes and both directions of demand.
        const Eigen::Matrix3d *const attitudes = MODEL_ATTITUDES;
        const Eigen::Vector3d *const cameras = MODEL_CAMERAS;
        int exercised = 0;
        for (int variant = 0; variant < 4; ++variant) {
            const Eigen::Matrix3d R = attitudes[variant];
            const Eigen::Vector3d c_b = cameras[variant];
            const Eigen::Vector3d c_w = R * c_b;
            const double az_bore = std::atan2(c_w(1), c_w(0));
            const double el = std::asin(std::max(-1.0, std::min(1.0, c_w(2))));
            auto swing = [&](const Settings &s, double los_rate) {
                AdvancedHybridController c = launch(s);
                Frame f;
                f.R = R;
                f.camera_el = el;
                f.az_bore = az_bore;
                f.los_rate = los_rate;
                std::vector<double> q;
                for (int i = 0; i < HELD + 10; ++i)                // released, the reference well on its way
                    q = tick(c, i, f);
                const Eigen::Vector3d w = R * Eigen::Vector3d(q[1], q[2], q[3]);   // the commanded world rates
                const double dt = 0.02;
                const Eigen::Vector3d k = w / std::max(w.norm(), 1e-12);
                Eigen::Matrix3d K;
                K << 0.0, -k(2), k(1), k(2), 0.0, -k(0), -k(1), k(0), 0.0;
                const Eigen::Matrix3d dR = Eigen::Matrix3d::Identity() + std::sin(w.norm() * dt) * K +
                                           (1.0 - std::cos(w.norm() * dt)) * (K * K);
                const Eigen::Matrix3d R2 = dR * R;
                const Eigen::Vector3d y_b = R2.col(1);
                // the joint angle that brings the camera's elevation closest to the one before the
                // step: a coarse scan, then a fine one around the best (a 0.005 rad joint step
                // still moves the azimuth by ~0.1 rad/s over 20 ms)
                double best = 0.0, best_gap = 1e9;
                for (int pass = 0; pass < 2; ++pass) {
                    const double step = (pass == 0) ? 0.005 : 0.00005;
                    const int span = (pass == 0) ? 240 : 110;
                    const double centre = (pass == 0) ? 0.0 : best;
                    for (int j = -span; j <= span; ++j) {
                        const double gap = std::abs(rotated(y_b, centre + j * step, R2 * c_b)(2) - c_w(2));
                        if (gap < best_gap) {
                            best_gap = gap;
                            best = centre + j * step;
                        }
                    }
                }
                const Eigen::Vector3d c1 = rotated(y_b, best, R2 * c_b);
                const double daz = std::remainder(std::atan2(c1(1), c1(0)) - az_bore, 2.0 * M_PI);
                return daz / dt;
            };
            // the same lateral cap in both arms, so the tilt channel's rotation is the same and
            // only the heading's compensation differs
            for (double los_rate : {0.3, -0.3}) {
                const double bare = swing(Settings{0.0, 0.0, 0.5}, los_rate);
                const double held = swing(Settings{0.0, 0.0, 0.5, 0.0, 0.7}, los_rate);
                char message[160];
                std::snprintf(message, sizeof(message), "attitude %d, LOS rate %.1f: the compensation leaves %.3f of the %.3f rad/s swing",
                             variant, los_rate, held, bare);
                // within the budget the swing is cut to a fraction; a swing the budget cannot
                // cover loses the budget's worth, no less. (A demand that happens not to swing
                // this camera says nothing: six of the eight cases must really exercise it.)
                if (std::abs(bare) <= 0.1) {
                    std::printf("      (attitude %d, LOS rate %.1f: a %.3f rad/s swing, nothing to hold)\n", variant, los_rate, bare);
                    continue;
                }
                ++exercised;
                const bool covered = std::abs(bare) < 0.75;
                require(std::abs(held) < 0.4 * std::abs(bare) || (!covered && std::abs(held) < std::abs(bare) - 0.4), message);
            }
        }
        require(exercised >= 6, "the held-camera check wants at least six cases with a real swing");
    }

    // The compensation is the camera model's formula to the digit, at attitudes where the joint
    // term is not zero. It is measured as the world-vertical rate the heading channel adds with
    // the budget on against off - the tilt channel's rotation is then the same in both, and is
    // taken from the arm without it - and set against
    //   -fade x (w.z - (w.c) c.z + w_s y_b.z) / cos^2(el),  w_s = -(w x c).z x authority / (authority^2 + 0.04).
    // In these eight cases the joint term is a fifth of the whole at least (for the camera the
    // gimbal holds the swing is the other way from a body-fixed axis's in four), and its
    // regularisation a tenth of it. The budget is never met and max_yaw_rate is the body rate's,
    // so that no clamp hides any of it.
    void test_the_compensation_is_the_camera_model_s_formula()
    {
        int joint_cases = 0;
        for (int variant = 0; variant < 4; ++variant) {
            const Eigen::Matrix3d R = MODEL_ATTITUDES[variant];
            const Eigen::Vector3d c_model = R * MODEL_CAMERAS[variant];
            const double az_bore = std::atan2(c_model(1), c_model(0));
            const double el = std::asin(std::max(-1.0, std::min(1.0, c_model(2))));
            const double c_hor = std::cos(el), c_hor2 = c_hor * c_hor;
            const Eigen::Vector3d c(std::cos(az_bore) * c_hor, std::sin(az_bore) * c_hor, std::sin(el));
            const Eigen::Vector3d y_b = R.col(1);
            const double authority = y_b.cross(c)(2);
            const double fade = std::max(0.0, std::min(1.0, (c_hor2 - 0.1) / 0.1));
            for (double los_rate : {0.3, -0.3}) {
                AdvancedHybridController bare = launch(Settings{0.0, 0.0, 0.5}), budgeted = launch(Settings{0.0, 0.0, 0.5, 0.0, 5.0});
                bare.set_max_yaw_rate(3.0);
                budgeted.set_max_yaw_rate(3.0);
                double joint_share = 0.0;
                for (int i = HELD + 1; i < HELD + 11; ++i) {
                    Frame f;
                    f.R = R;
                    f.camera_el = el;
                    f.az_bore = az_bore;
                    f.los_rate = los_rate;
                    const std::vector<double> q0 = tick(bare, i, f), q1 = tick(budgeted, i, f);
                    char message[160];
                    std::snprintf(message, sizeof(message), "attitude %d, LOS rate %.1f, tick %d:", variant, los_rate, i);
                    require(q0[0] == q1[0], "the thrust is not the compensation's business");
                    require(std::abs(q0[1]) < 2.99 && std::abs(q0[2]) < 2.99 && std::abs(q0[3]) < 2.99 &&
                            std::abs(q1[1]) < 2.99 && std::abs(q1[2]) < 2.99 && std::abs(q1[3]) < 2.99,
                            "this check wants every commanded body rate inside the body clamp");
                    const Eigen::Vector3d w = R * Eigen::Vector3d(q0[1], q0[2], q0[3]);          // the tilt channel's rotation
                    const Eigen::Vector3d w_held = R * Eigen::Vector3d(q1[1], q1[2], q1[3]);     // ...and the heading's with it
                    const double w_s = std::max(-9.0, std::min(9.0, -w.cross(c)(2) * authority / (authority * authority + 0.04)));
                    const double swing = w(2) - w.dot(c) * c(2) + w_s * y_b(2);
                    near(w_held(2) - w(2), std::max(-5.0, std::min(5.0, -fade * swing / c_hor2)), 1e-9, message);
                    if (i == HELD + 10)
                        joint_share = std::abs(w_s * y_b(2)) / std::max(std::abs(swing), 1e-9);
                }
                if (joint_share >= 0.2)
                    ++joint_cases;
            }
        }
        require(joint_cases >= 4, "the joint term is a fifth of the compensation at least, in four of the eight cases");
    }

    void test_the_launch_yaw_budget_is_the_compensation_s_alone()
    {
        // a bearing error the error law answers beyond max_yaw_rate: turned towards at the former
        // rate, whatever the launch's budget
        AdvancedHybridController former = launch(OFF), budgeted = launch(Settings{0.0, 0.0, 0.0, 0.0, 0.7});
        for (int i = 0; i < HELD + 3; ++i) {
            Frame f;
            f.camera_el = NaN;
            f.los_az_err = 0.3;
            const auto a = tick(former, i, f);
            const auto b = tick(budgeted, i, f);
            if (i <= HELD)
                continue;                                   // on the latch, and the tick the boost ends
            near(a[3], 0.15, 1e-12, "the former budget: max_yaw_rate");
            near(b[3], 0.15, 1e-12, "the launch's budget is not the error law's (a box the tracker re-initialised on)");
            near(b[0], a[0], 1e-12, "the thrust is not the budget's business");
        }
        // with a lateral demand and a camera to hold: the error law's 0.15 and the compensation's
        // share both stand, up to the sum of the two budgets - and that sum exactly
        {
            AdvancedHybridController both = launch(Settings{0.0, 0.0, 0.0, 0.0, 0.7});
            std::vector<double> yaw;
            for (int i = 0; i < 30; ++i) {
                Frame f;
                f.los_rate = 0.30;
                f.camera_el = 45.0 * DEG;
                f.los_az_err = -0.3;
                yaw.push_back(tick(both, i, f)[3]);
            }
            for (std::size_t i = HELD + 2; i < yaw.size(); ++i)
                require(yaw[i] < -0.15 - 1e-9, "the compensation is added on top of the error law's saturated turn");
            near(*std::min_element(yaw.begin(), yaw.end()), -0.85, 1e-12, "the body clamp is the sum of the two budgets");
        }
        // the error law's share unsaturated (-0.02 rad of error: -0.10): the raw sum inside the
        // budget, and the compensation alone clamped at the budget beyond it
        {
            AdvancedHybridController both = launch(Settings{0.0, 0.0, 0.0, 0.0, 0.7});
            std::vector<double> yaw, roll;
            for (int i = 0; i < 30; ++i) {
                Frame f;
                f.los_rate = 0.30;
                f.camera_el = 45.0 * DEG;
                f.los_az_err = -0.02;
                const auto q = tick(both, i, f);
                yaw.push_back(q[3]);
                roll.push_back(q[1]);
            }
            near(yaw[10], -0.10 + roll[10], 1e-9, "inside the budget: the error law's turn plus the whole compensation");
            near(yaw[29], -0.80, 1e-12, "the compensation alone is clamped at the launch's budget");
        }
        // a budget below max_yaw_rate does not reach the error law
        {
            AdvancedHybridController small = launch(Settings{0.0, 0.0, 0.0, 0.0, 0.1});
            std::vector<double> q;
            for (int i = 0; i < HELD + 1; ++i) {
                Frame f;
                f.camera_el = NaN;
                f.los_az_err = 0.3;
                q = tick(small, i, f);
            }
            near(q[3], 0.15, 1e-12, "a smaller launch budget leaves the error law its own");
        }
        AdvancedHybridController huge = launch(Settings{0.0, 0.0, 0.0, 0.0, 50.0});
        std::vector<double> q;
        for (int i = 0; i <= HELD + 1; ++i) {
            Frame f;
            f.camera_el = NaN;
            f.los_az_err = 0.3;
            q = tick(huge, i, f);
        }
        near(q[3], 0.15, 1e-12, "max_body_rate cannot be exceeded by the error law either way");
    }

    void test_the_settings_are_validated()
    {
        typedef void (AdvancedHybridController::*Setter)(double);
        const Setter setters[] = {&AdvancedHybridController::set_launch_climb_margin,
                                  &AdvancedHybridController::set_launch_climb_accel,
                                  &AdvancedHybridController::set_launch_lateral_rate_max,
                                  &AdvancedHybridController::set_launch_los_rate_tau,
                                  &AdvancedHybridController::set_launch_yaw_rate_max};
        for (const Setter setter : setters) {
            for (double bad : {-1.0, NaN, std::numeric_limits<double>::infinity()}) {
                AdvancedHybridController c = flight_controller();
                bool thrown = false;
                try {
                    (c.*setter)(bad);
                } catch (const std::invalid_argument &) {
                    thrown = true;
                }
                require(thrown, "a negative or non-finite setting is refused");
            }
        }
    }
}

int main()
{
    const struct { const char *name; void (*fn)(); } tests[] = {
        {"defaults leave every command as it was", test_defaults_leave_every_command_as_it_was},
        {"the climb follows the course the craft is realising", test_the_climb_follows_the_course_the_craft_is_realising},
        {"the climb acceleration is capped while the bound is in force", test_the_climb_acceleration_is_capped_while_the_bound_is_in_force},
        {"the climb bound is latched like the standing start's", test_the_climb_bound_is_latched_like_the_standing_start_s},
        {"a standing start keeps its own laws", test_a_standing_start_keeps_its_own_laws},
        {"the pointing settings act in a ground launch's quarantine alone", test_the_pointing_settings_act_in_a_ground_launch_s_quarantine_alone},
        {"the lateral reference moves under the cap once the boost ends", test_the_lateral_reference_moves_under_the_cap_once_the_boost_ends},
        {"the quarantine law's LOS rate is low-passed", test_the_quarantine_law_s_los_rate_is_low_passed},
        {"the geometric APN reads the filtered rate too", test_the_geometric_apn_reads_the_filtered_rate_too},
        {"the lateral reference continues from the attitude the craft was held in",
         test_the_lateral_reference_continues_from_the_attitude_the_craft_was_held_in},
        {"the heading turns against the camera swing of the roll", test_the_heading_turns_against_the_camera_swing_of_the_roll},
        {"the compensation holds the camera the gimbal keeps", test_the_compensation_holds_the_camera_the_gimbal_keeps},
        {"the compensation is the camera model's formula", test_the_compensation_is_the_camera_model_s_formula},
        {"the launch yaw budget is the compensation's alone", test_the_launch_yaw_budget_is_the_compensation_s_alone},
        {"the settings are validated", test_the_settings_are_validated},
    };
    int failed = 0;
    for (const auto &test : tests) {
        try {
            test.fn();
            std::printf("PASS %s\n", test.name);
        } catch (const std::exception &exc) {
            ++failed;
            std::printf("FAIL %s: %s\n", test.name, exc.what());
        }
    }
    std::printf("%d of %zu failed\n", failed, sizeof(tests) / sizeof(tests[0]));
    return failed ? 1 : 0;
}
