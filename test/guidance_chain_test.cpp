// Bit identity of the leso backend's guidance chain: the observer stack (src/leso_guidance.h), the
// controller (src/advanced_hybrid_controller.h) and the part of the node's glue that feeds them (the
// leso path of bbox_callback - the pixel to sight line, the re-initialisation flag, the measured
// rates - and the control timer up to the controller call: its guidance-state block and the first
// trigger of the capture latch), restated here tick by tick, in closed loop with a small
// deterministic plant: a point mass with a first-order rate loop, a pitch-only camera and a 33 Hz
// tracker whose frames reach the node 90 ms after their exposure.
//
// Not restated, and so not compared here: the mission state machine, the terminal dropout (COAST /
// LEVELHOLD), the overshoot and range-reopened capture triggers and the brake-to-hold flight after a
// capture (the restatement hovers), the published body rates' coefficient, the radar relay and the
// callbacks' strapdown. In src/interceptor_node.cpp those parts are textually unchanged by the
// reduction of 2026-12-28. The one line of the restated path that differs from the pre-change node -
// the controller is not handed a range of zero (range_known_ctrl / r_ctrl, the correction of
// 2026-12-29) - is restated below, where it is inert: none of the five engagements reaches a zero
// scale-free range (the four that close in are
// captured at 0.5 m first; the airborne one's scale-free range never drops below 69 m, its true
// range reaching 31 m). The rule itself is exercised
// by controller_scale_free_test (section 8) and by the static tests; the parts not restated here
// were compared by reading (doc/leso_dev_plan.md, P15).
//
// The tables in test/guidance_chain_golden.h were recorded on 2026-12-28 from commit 2f012bd, the
// last source that carried the imm_ukf backend, the radar fusion and the legacy size-Kalman
// expansion filter, with all of them out of the loop - the leso backend as the profile flies it -
// and re-recorded on 2026-12-29 from the same commit: the first recording left leso.N_low at the
// struct's 4.5 where the profile flies 4.0, and wrote the hash's offset basis without its last
// digit. Reducing the node to that backend must leave the five engagements bit for bit: what the
// reduction deleted was dead on this path. The engagements:
//   latch      a launcher start with the held boost, released by the accelerometer at 0.45 s; the
//              strapdown attitude; a 5 m orbit at 2.5 m/s, 50 m up
//   standing   a hover handover from rest (controller.standing_start), no boost
//   airborne   moving at the trigger with an own velocity the node cannot know, the cascaded
//              altitude track (leso.vertical_pn false), a 20 m orbit at 4 m/s
//   features   the optional leso features on together (the scale-free terminal, the disturbance
//              feed-forward, the APN bias, the yaw feed-forward, the cos^2 zenith guard) and the
//              elevation command's along-LOS part off; a 60 deg launch against an 8 m/s orbit
//   dropout    no launch quarantine and no from-rest law, the closing speed from the observer
//              (controller.use_imu_axial_speed false), a second without boxes and the tracker's
//              re-initialisation after it, the flight controller's attitude (no strapdown)
//
// Build and run (the package's own flags, the ones the tables were recorded with; no
// -march=native / -mfma / -ffast-math: FMA contraction changes the hash):
//   g++ -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -Wno-unused-parameter -Werror -I/usr/include/eigen3 test/guidance_chain_test.cpp -o /tmp/guidance_chain && /tmp/guidance_chain
// --dump prints every value of every engagement as hex floats (two builds, one diff).
// Record mode re-records the tables against the source it is built with - only with a deliberate
// reason. Both recordings (2026-12-28 and 2026-12-29) ran it on commit 2f012bd without
// -DLESO_ONLY_API:
//   g++ -std=gnu++17 -O3 -DNDEBUG -I/usr/include/eigen3 -DGUIDANCE_CHAIN_HEAD_GOLDEN test/guidance_chain_test.cpp -o /tmp/guidance_chain_head && /tmp/guidance_chain_head --record > test/guidance_chain_golden.h
#include "../src/advanced_hybrid_controller.h"
#include "../src/leso_guidance.h"
#include "../src/camera_pose_history.h"
#include "../src/imu_strapdown.h"
// The leso-only node has no estimator header: pixelToLosNav lives in guidance_limits.h and the
// controller / observer API is the one source. Against the pre-reduction drop (the recording
// source, where src/relative_imm_ukf.h still exists) the old estimator's static helper and the
// old controller signatures are used instead. -DLESO_ONLY_API forces the new API.
#if !defined(LESO_ONLY_API) && __has_include("../src/relative_imm_ukf.h")
#define LESO_ONLY_API_OFF
#endif
#ifndef LESO_ONLY_API_OFF
#ifndef LESO_ONLY_API
#define LESO_ONLY_API 1
#endif
#endif
#ifdef LESO_ONLY_API_OFF
#include "../src/relative_imm_ukf.h"
#else
#include "../src/guidance_limits.h"
#endif

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef GUIDANCE_CHAIN_HEAD_GOLDEN
// Recording run against the pre-change source: the same layout the generated header carries.
namespace guidance_chain_golden
{
    constexpr int kGoldenRows = 12;
    constexpr int kGoldenValues = 56;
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
#include "guidance_chain_golden.h"
#endif

namespace
{
    using guidance_chain_golden::Golden;

    int checks = 0;

    void require(bool condition, const std::string& message)
    {
        ++checks;
        if (!condition)
            throw std::runtime_error(message);
    }

    constexpr double kPi = 3.14159265358979323846;
    constexpr double kDeg = kPi / 180.0;
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    constexpr double kDt = 0.01;            // s: the IMU and the control tick (control.rate 100)
    constexpr int kFrameTicks = 3;          // a tracker frame every third tick (33 Hz) ...
    constexpr int kLatencyTicks = 9;        // ... in the node 90 ms after its exposure
    constexpr int kTicks = 700;             // 7 s per engagement
    constexpr double kRate = 100.0;
    constexpr double kG = 9.80665;          // physics.g
    constexpr double kImgW = 1920.0;        // camera.width_px
    constexpr double kImgH = 1200.0;        // camera.height_px
    const double kFocal = (kImgW / 2.0) / std::tan(71.51 * kDeg / 2.0);   // camera.fov_deg: fx = fy
    const double kFovHalfV = (kImgH / 2.0) / kFocal;
    const double kFovHalfH = (kImgW / 2.0) / kFocal;
    constexpr double kDrag = 0.028;         // the plant's drag along its up axis: the profile's coefficient
    constexpr int kValues = 56;
#ifndef GUIDANCE_CHAIN_HEAD_GOLDEN
    static_assert(guidance_chain_golden::kGoldenValues == kValues, "the row layout changed: re-record deliberately");
#endif

    // What one tick records (index: quantity):
    //   0 nothing published (0), a command (1), the capture latch (2: brake-to-hold from here);
    //   1..4 thrust, wx, wy, wz (NaN without a command)
    //   5..15 the controller's diagnostics: a_fwd, v_des_eff, tilt_fwd_raw, tilt_fwd, for_excess,
    //       tilt_left, launch_lr, a_lat, a_along, a_z, a_z_final
    //   16..50 the observer's output: valid, a_az, a_el, att, lam_az, lam_el, lam_az_dot, lam_el_dot,
    //       d_az, d_el, x2_az_f, x2_el_f, eta, eta_ema, b0, eta_meas, eta_slope_raw, range_sf,
    //       range_valid, range_measured, vc_own, t_go, eta_window, eta_fit_sigma, eta_fit_n, eta_fit_age,
    //       innov_az, innov_el, gs_az, gs_el, sft_active, a_R_tau, el_term_full, a_pn_az, a_bias_az
    //   51..53 what the guidance was given: az, el, range (the scale-free one; kRangeUnknown without)
    //   54..55 the plant: true range, true own speed
    // the ticks whose rows the tables keep readable: the first frame's arrival (9), the latch
    // release (45, 46), and the observer's take-over around the 2.5 s quarantine (258, 262)
    constexpr int kCheckpointTicks[] = {9, 45, 46, 100, 200, 258, 262, 300, 340, 400, 500, 650};
    static_assert(sizeof(kCheckpointTicks) / sizeof(kCheckpointTicks[0]) == guidance_chain_golden::kGoldenRows,
                  "one checkpoint tick per golden row");
    constexpr double kT0 = 1000.0;         // the mission trigger on the clocks

    // ---- the engagements -----------------------------------------------------------------------
    struct Scenario
    {
        const char* name;
        bool ground_launch = false;         // on the launcher's latch at the trigger: the boost armed
        bool standing_start = false;        // airborne and at rest: controller.standing_start
        double latch_s = 0.0;               // mission time at which the latch opens
        double launch_tilt_deg = 0.0;       // the thrust axis' tilt from vertical toward +y at the trigger
        Eigen::Vector3d v0 = Eigen::Vector3d::Zero();   // own velocity at the trigger (the node's is zero)
        double joint0_deg = 0.0;            // the camera joint at the trigger (90: along the body up axis)
        Eigen::Vector3d centre = Eigen::Vector3d::Zero();   // the target orbits this point ...
        double orbit_r = 5.0;
        double target_speed = 2.5;          // ... at this speed (m/s)
        double target_width = 0.8;          // m
        // node parameters that differ from the profile
        bool vertical_pn = true;
        bool el_along_los = true;
        bool imu_axial_speed = true;
        bool gyro_attitude = true;
        bool ground_launch_pn = true;
        double quarantine_s = 2.5;
        double aim_drop = 0.1;
        bool sft = false, dff = false, apn = false, yaw_ff = false, zen2 = false;
        double dropout0 = -1.0;             // no box on the frames exposed in [dropout0, dropout1)
        double dropout1 = -1.0;
    };

    std::vector<Scenario> scenarios()
    {
        std::vector<Scenario> out(5);
        Scenario& latch = out[0];
        latch.name = "latch";
        latch.ground_launch = true;
        latch.latch_s = 0.45;
        latch.launch_tilt_deg = 47.0;
        latch.joint0_deg = 90.0;
        latch.centre = Eigen::Vector3d(0.0, 70.0, 50.0);
        latch.orbit_r = 5.0;
        latch.target_speed = 2.5;

        Scenario& standing = out[1];
        standing.name = "standing";
        standing.standing_start = true;
        standing.centre = Eigen::Vector3d(0.0, 60.0, 30.0);
        standing.orbit_r = 5.0;
        standing.target_speed = 3.0;

        Scenario& airborne = out[2];
        airborne.name = "airborne";
        airborne.v0 = Eigen::Vector3d(6.0, 14.0, 0.0);
        airborne.centre = Eigen::Vector3d(0.0, 70.0, 15.0);
        airborne.orbit_r = 20.0;
        airborne.target_speed = 4.0;
        airborne.vertical_pn = false;

        Scenario& features = out[3];
        features.name = "features";
        features.ground_launch = true;
        features.latch_s = 0.45;
        features.launch_tilt_deg = 60.0;
        features.joint0_deg = 90.0;
        features.centre = Eigen::Vector3d(0.0, 50.0, 45.0);
        features.orbit_r = 10.0;
        features.target_speed = 8.0;
        features.el_along_los = false;
        features.aim_drop = 0.2;
        features.sft = features.dff = features.apn = features.yaw_ff = features.zen2 = true;

        Scenario& dropout = out[4];
        dropout.name = "dropout";
        dropout.v0 = Eigen::Vector3d(0.0, 12.0, 0.0);
        dropout.centre = Eigen::Vector3d(0.0, 80.0, 20.0);
        dropout.orbit_r = 8.0;
        dropout.target_speed = 2.5;
        dropout.imu_axial_speed = false;
        dropout.gyro_attitude = false;
        dropout.ground_launch_pn = false;
        dropout.quarantine_s = 0.0;
        dropout.dropout0 = 3.0;
        dropout.dropout1 = 4.0;
        return out;
    }

    // ---- what the node is configured with: the profile of commit 2f012bd -------------------------
    // (config/relative_imm_ukf_params.yaml as that file was named at 2f012bd - interceptor_params.yaml
    // since 2026-12-28: the real machine's and the AirSim simulator's) and the scenario's own settings.
    leso::LesoParams profile_leso(const Scenario& s)
    {
        leso::LesoParams p;
        p.wo = 8.0;
        p.N = 5.0;
        p.N_low = 4.0;
        p.x2_ctrl_tau = 0.08;
        p.x2_deadband = 0.004;
        p.a_lat_max = 18.0;
        p.az_zenith_cos2 = s.zen2;
        p.atten_floor = 0.4;
        p.d_ff_gain = s.dff ? 0.3 : 0.0;
        p.att_eta_on = 0.5;
        p.att_eta_tau = 0.5;
        p.ground_launch_att_floor_az = 1.0;
        p.ground_launch_atten_floor_az = 1.0;
        p.quarantine_s = s.quarantine_s;
        p.range_window_s = 0.6;
        p.apn_kr = s.apn ? 0.5 : 0.0;
        p.sft_enable = s.sft;
        p.sft_range_on = 35.0;
        return p;   // (vertical_pn, el_along_los, aim_drop and the yaw feed-forward's gain, time
                    //  constant and cap are the node's own members)
    }

    AdvancedHybridController profile_controller(const Scenario& s)
    {
#ifdef LESO_ONLY_API
        // (controller.N, controller.terminal_brake_range and the two lateral-decay keys are gone:
        // the bearing-rate law only runs with no range in hand, where none of them reached a command)
        AdvancedHybridController c(5.0, 5.0, 30.0, 65.0, kFovHalfV, kFovHalfH, 0.65, 12.0, true,
                                   kPi / 2.0, 3.0, 12.0, 2.0, 0.15, 68.0, 30.0);
#else
        AdvancedHybridController c(3.5, 5.0, 5.0, 30.0, 65.0, kFovHalfV, kFovHalfH, 0.65, 12.0, true,
                                   kPi / 2.0, 3.0, 5.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_lateral_decay_floor(0.4);
        c.set_lat_decay_start(25.0);
#endif
        c.set_a_z_slew(20.0);
        c.set_gimbal(true);
        c.set_g(kG);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
#ifdef LESO_ONLY_API
        c.set_guidance_tuning(2.5, 4.0, 25.0);
#else
        c.set_guidance_tuning(2.5, 4.0, 25.0, 0.1, 0.3, 15.0, 80.0);
#endif
        c.set_ground_launch_pn(s.ground_launch_pn);
        c.set_standing_start_climb_margin(2.5);
        c.set_launch_climb_margin(1.5);
        c.set_launch_climb_accel(10.0);
        c.set_launch_lateral_rate_max(0.5);
        c.set_launch_yaw_rate_max(1.2);
        c.set_launch_los_rate_tau(0.3);
        c.set_launch_boost(4.0, 5.0, 2.0);
        c.set_launch_release(2.0, 0.02);
        c.set_range_smooth_tc(0.3);
        c.set_apn_gain(0.6, 40.0);
        c.set_vertical_braking(0.0, 0.5);
        c.set_terminal_arrival(1.4, 35.0);
        c.set_vertical_floor_el_deg(55.0);
        c.set_arrival_axial_cap(0.0, 4.0);
#ifdef LESO_ONLY_API
        c.set_scale_free_speed_laws(1.4554137179594566, 11.0, 20.0, 44.0);
        c.set_terminal_speed_floor(30.0, 0.6);
#else
        c.set_visual_speed_gain(0.0, 11.0);
        c.set_scale_free_speed_laws(1.4554137179594566, 20.0, 44.0);
        c.set_terminal_speed_floor(30.0, 40.0, 0.6);
        c.set_motion_gate_factor(1.0);
#endif
        c.set_turn_radius_cap_factor(1.0);
        c.set_axial_deadband(0.05);
        c.set_lateral_tilt_attenuation(65.0, 85.0);
        c.set_lateral_bank_attenuation(45.0, 60.0);
        c.set_gimbal_window(45.0, 0.5);
        c.set_axial_along_los(true);
        c.set_axial_speed_floor_frac(0.9);
        c.set_axis_drag_coeff(kDrag);
        c.set_max_yaw_rate(0.15);
        return c;
    }

    // ---- the two sources' interfaces, one form ---------------------------------------------------
    // The sight line of a principal-point-relative pixel: the estimator's static helper while the
    // estimator exists, the guidance header's after it is gone (the same three lines).
    Eigen::Vector3d losNav(double u, double v, const Eigen::Matrix3d& R_b2n, const Eigen::Matrix3d& R_b2c)
    {
#ifdef LESO_ONLY_API
        return pixelToLosNav(u, v, kFocal, kFocal, R_b2n, R_b2c);
#else
        return RelativeIMMUKFEstimator::pixel_to_los_nav(u, v, kFocal, kFocal, R_b2n, R_b2c);
#endif
    }

    struct Command
    {
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        double az_bore = 0.0, los_az = 0.0, los_el = 0.0, t = 0.0;
        double axial_speed = 0.0, v_z = 0.0, los_rate = 0.0, bbox_size = 0.0;
        Eigen::Vector3d r = Eigen::Vector3d::Zero();
        Eigen::Vector3d a_own = Eigen::Vector3d::Zero();
        double boresight_el = kNaN;
        LesoInput leso;
        Eigen::Vector3d v_own = Eigen::Vector3d::Zero();
        double f_axis = kNaN;
    };

    std::vector<double> compute(AdvancedHybridController& c, const Command& in)
    {
#ifdef LESO_ONLY_API
        return c.compute_control(in.R, in.az_bore, in.los_az, in.r, in.los_el, in.t, in.axial_speed,
                                 in.v_z, in.los_rate, in.a_own, in.boresight_el, in.leso, in.v_own, in.f_axis);
#else
        return c.compute_control(in.R, in.az_bore, in.los_az, in.r, Eigen::Vector3d::Zero(), in.los_el, in.t,
                                 in.axial_speed, in.bbox_size, in.v_z, 0.0, in.los_rate, in.a_own, in.boresight_el,
                                 false, false, in.leso, in.v_own, in.f_axis);
#endif
    }

    // ---- the engagement: the node's leso glue and the plant --------------------------------------
    struct Engagement
    {
        const Scenario& s;
        AdvancedHybridController c;
        leso::LesoParams lp;
        leso::LesoStack stack;
        const double cx = kImgW / 2.0, cy = kImgH / 2.0;
        const double v_des = 30.0;
        const double yaw_ff_gain, yaw_ff_tau = 0.05, yaw_ff_max = 0.5, el_term_max = 3.0;
        const bool vertical_pn, el_along_los;      // leso.vertical_pn, leso.el_along_los
        const double aim_drop;                     // leso.aim_drop_m
        const double imu_bias_z = 0.0675;       // imu_bias[2] of the profile

        // ---- node state (the leso backend's; radar off, so vision is locked from the first frame) ----
        struct Cache
        {
            bool valid = false, has_bbox = false;
            double los_az_world = 0.0, los_el = 0.0, los_rate = 0.0, los_el_rate = 0.0;
            double source_time = 0.0, update_time = 0.0, bbox_size = 0.0;
            Eigen::Vector3d a_own = Eigen::Vector3d::Zero();
        } cache;
        Eigen::Matrix3d R_b2n = Eigen::Matrix3d::Identity();   // the attitude the node flies on
        Eigen::Vector3d gyro_prev = Eigen::Vector3d::Zero();
        Eigen::Vector3d a_world = Eigen::Vector3d::Zero(), own_vel = Eigen::Vector3d::Zero();
        Eigen::Vector3d dv_acc = Eigen::Vector3d::Zero(), last_dv_own = Eigen::Vector3d::Zero();
        double f_axis = kNaN, last_imu_t = -1.0, sim_start_t = -1.0;
        Eigen::Quaterniond mission_q = Eigen::Quaterniond::Identity();
        bool mission_q_init = false;
        CameraPoseHistory gimbal_history;
        Eigen::Quaterniond latest_q = Eigen::Quaterniond::Identity();
        bool gimbal_received = false;
        Eigen::Matrix3d R_b2c = Eigen::Matrix3d::Identity();
        double last_leso_step_t = -1.0, yaw_ff_ema = 0.0, prev_az = 0.0, prev_el = 0.0;
        bool reinit_pending = false, raw_valid = false, vision_initialized = false;
        leso::LesoOutput dbg;
        double raw_az = 0.0, raw_el = 0.0, raw_t = -1.0;
        bool has_prev_los = false;
        double prev_los_az_world = 0.0, prev_los_el = 0.0, prev_los_t = -1.0, los_rate_ema = 0.0, los_el_rate_ema = 0.0;
        double dt_cam = 0.033, last_bbox_cam_t = -1.0;
        // ---- plant ----
        Eigen::Matrix3d R_plant = Eigen::Matrix3d::Identity();   // body FLU -> world
        Eigen::Vector3d p = Eigen::Vector3d::Zero(), v = Eigen::Vector3d::Zero();
        Eigen::Vector3d w = Eigen::Vector3d::Zero();            // true body rates
        double joint = 0.0;                                     // camera pitch joint (90 deg: along body up)
        double f_axis_next = kNaN;                              // what the accelerometer reads at the next tick
        Eigen::Vector3d w_cmd = Eigen::Vector3d::Zero();
        double thrust_cmd = 0.0;
        bool captured = false;                                  // the node's capture latch (range below 0.5 m)
        // what the run saw (sanity checks of the recording)
        int published = 0, boxes = 0;
        double min_range = 1e9;

        explicit Engagement(const Scenario& scenario)
            : s(scenario), c(profile_controller(scenario)), lp(profile_leso(scenario)), stack(lp),
              yaw_ff_gain(s.yaw_ff ? 1.0 : 0.0), vertical_pn(s.vertical_pn), el_along_los(s.el_along_los),
              aim_drop(s.aim_drop)
        {
            v = s.v0;
            joint = s.joint0_deg * kDeg;
            R_plant = launch_attitude(s.launch_tilt_deg);
            R_b2c = gimbal_R_b2c();
        }

        // FLU body -> RDF camera: the standard extrinsic (a frame convention, not a tuning parameter).
        static Eigen::Matrix3d flu_to_rdf()
        {
            Eigen::Matrix3d R;
            R << 0.0, -1.0, 0.0,
                 0.0,  0.0, -1.0,
                 1.0,  0.0,  0.0;
            return R;
        }

        // The node's initial body->camera mount: the camera pitched -90 deg (its optical axis along
        // the body up axis), through the extrinsic.
        static Eigen::Matrix3d gimbal_R_b2c()
        {
            constexpr double angle = -kPi / 2.0;
            Eigen::Matrix3d R_g;
            R_g << 1.0, 0.0, 0.0,
                   0.0, std::cos(angle), -std::sin(angle),
                   0.0, std::sin(angle),  std::cos(angle);
            return R_g * flu_to_rdf();
        }

        // The attitude at the trigger: the thrust axis `tilt` off vertical toward +y, the nose in that
        // plane (heading +y, left = -x).
        static Eigen::Matrix3d launch_attitude(double tilt_deg)
        {
            const double t = tilt_deg * kDeg;
            Eigen::Matrix3d R;
            R.col(0) = Eigen::Vector3d(0.0, std::cos(t), -std::sin(t));
            R.col(1) = Eigen::Vector3d(-1.0, 0.0, 0.0);
            R.col(2) = Eigen::Vector3d(0.0, std::sin(t), std::cos(t));
            return R;
        }

        Eigen::Vector3d target(double t_mission) const
        {
            const double phase = (s.orbit_r > 0.0) ? s.target_speed / s.orbit_r * t_mission : 0.0;
            return s.centre + Eigen::Vector3d(s.orbit_r * std::cos(phase), s.orbit_r * std::sin(phase), 0.0);
        }

        // The camera's orientation now, as the bridge publishes it: q_C_W in the FLU camera frame
        // (x forward, y left, z up), converted to RDF at intake as the node does.
        Eigen::Quaterniond camera_pose() const
        {
            const Eigen::Vector3d x_b = R_plant.col(0), y_b = R_plant.col(1);
            const Eigen::Vector3d f = std::cos(joint) * x_b + std::sin(joint) * R_plant.col(2);
            Eigen::Matrix3d R_flu;
            R_flu.col(0) = f;
            R_flu.col(1) = y_b;
            R_flu.col(2) = f.cross(y_b);
            return Eigen::Quaterniond(R_flu).normalized() * Eigen::Quaterniond(flu_to_rdf().transpose());
        }

        // The mission trigger (mission_launch_callback): the controller's launch, the observer reset
        // for a mission that began from rest or not, the strapdown state zeroed.
        void mission_launch(double now)
        {
            R_b2n = R_plant;    // the flight controller's attitude
            c.reset_dynamic_state();
            cache = Cache();
            stack.reset(now, s.ground_launch || s.standing_start);
            last_leso_step_t = -1.0;
            dbg = leso::LesoOutput();
            raw_valid = false;
            raw_t = -1.0;
            reinit_pending = false;
            yaw_ff_ema = 0.0;
            dv_acc.setZero();
            last_dv_own.setZero();
            last_imu_t = -1.0;
            mission_q_init = false;
            sim_start_t = -1.0;
            last_bbox_cam_t = -1.0;
            dt_cam = 0.033;
            own_vel.setZero();
            has_prev_los = false;
            los_rate_ema = 0.0;
            los_el_rate_ema = 0.0;
            prev_los_t = -1.0;
            vision_initialized = false;
            if (s.ground_launch)
                c.begin_ground_launch();
            else if (s.standing_start)
                c.begin_standing_start();
        }

        // imu_callback: the attitude (the flight controller's, or the strapdown one during the
        // mission), the accelerometer's specific force along body up, the own-velocity integral.
        void imu(double t, const Eigen::Vector3d& gyro_true)
        {
            if (s.gyro_attitude) {
                if (!mission_q_init) {
                    mission_q = Eigen::Quaterniond(R_plant).normalized();
                    mission_q_init = true;
                } else if (last_imu_t > 0.0) {
                    const Eigen::Vector3d gyro_mid = 0.5 * (gyro_prev + gyro_true);
                    const double dt = std::min(t - last_imu_t, 0.05);
                    mission_q = integrate_body_gyro(mission_q, gyro_mid, dt);
                }
                R_b2n = mission_q.toRotationMatrix();
            } else {
                R_b2n = Eigen::Quaterniond(R_plant).normalized().toRotationMatrix();
            }
            {
                const double f = f_axis_next - imu_bias_z;
                f_axis = std::isfinite(f) ? f : kNaN;
            }
            if (last_imu_t > 0.0 && t > last_imu_t) {
                const double dt = std::min(t - last_imu_t, 0.05);
                const Eigen::Vector3d f_body(0.0, 0.0, f_axis_next);
                a_world = R_b2n * f_body - Eigen::Vector3d(0.0, 0.0, kG);
                dv_acc += a_world * dt;
                own_vel += a_world * dt;
            }
            last_imu_t = t;
            gyro_prev = gyro_true;
        }

        // A tracker frame in the node: bbox_callback's leso parts. The frame arrived now, kLatencyTicks
        // after its exposure `t_exp`; the camera pose is the /fpv/gimbal sample at the box's stamp.
        // Returns false when no pose matches the stamp (the node skips such a frame).
        bool bbox(double t_exp, bool has_bbox, double u, double v, double sx, double sy, bool reanchored)
        {
            const std::optional<Eigen::Quaterniond> matched = gimbal_history.at(t_exp);
            if (!matched)
                return false;   // the node: "Skipping bbox without a timestamp-matched camera pose"
            const Eigen::Quaterniond& q_at = *matched;
            const bool had_reinit_pending = reinit_pending;
            if (has_bbox && reanchored)
                reinit_pending = true;

            const Eigen::Matrix3d R = R_b2n;
            const Eigen::Vector3d dv_own = dv_acc;
            dv_acc.setZero();
            last_dv_own = dv_own;
            if (last_bbox_cam_t > 0.0 && t_exp > last_bbox_cam_t) {
                const double dt_measured = t_exp - last_bbox_cam_t;
                if (dt_measured > 1e-3 && dt_measured < 0.2)
                    dt_cam = dt_measured;
            }
            last_bbox_cam_t = t_exp;

            // gimbal mode: R_b2c_ = q_C_W^T R_b2n, so that the sight line is the camera ray in the world
            R_b2c = q_at.normalized().toRotationMatrix().transpose() * R;

            // the IMM-UKF initialised on the first frame that carried a usable box: the node's gate for
            // the observer's first feed and the guidance cache
            const bool bbox_ok = has_bbox;
            if (!bbox_ok && !had_reinit_pending)
                reinit_pending = false;
            if (bbox_ok)
                vision_initialized = true;
            if (!vision_initialized)
                return true;

            double los_az_world = 0.0, los_el = 0.0;
            if (!bbox_ok && raw_valid) {
                // no box on this frame: the measured sight line of the last one, carried on at its rates
                const double age = clamp(t_exp - raw_t, 0.0, 1.0);
                los_az_world = raw_az + los_rate_ema * age;
                los_el = raw_el + los_el_rate_ema * age;
            }
            if (bbox_ok) {
                const Eigen::Vector3d los_nav = losNav(u - cx, v - cy, R, R_b2c);
                los_az_world = std::atan2(los_nav(1), los_nav(0));
                los_el = std::asin(clamp(los_nav(2), -1.0, 1.0));
                // the observer's measurement: the measured sight line, aimed leso.aim_drop_m below the
                // box centre once a scale-free range is in hand
                double lam_az_feed = los_az_world;
                double lam_el_feed = los_el;
                if (stack.rangeValid() && aim_drop != 0.0) {
                    Eigen::Vector3d aimed = leso::losRAz(los_az_world, los_el) * stack.rangeSf();
                    aimed(2) -= aim_drop;
                    lam_az_feed = std::atan2(aimed(1), aimed(0));
                    lam_el_feed = std::asin(clamp(aimed(2) / std::max(aimed.norm(), 0.1), -1.0, 1.0));
                }
                const double t_state = (last_leso_step_t > 0.0) ? last_leso_step_t : t_exp;
#ifdef LESO_ONLY_API
                stack.visionUpdate(lam_az_feed, lam_el_feed, sx, t_exp, t_state, sy, reinit_pending);
#else
                stack.visionUpdate(lam_az_feed, lam_el_feed, sx, kFocal, t_exp, t_state, sy, reinit_pending);
#endif
                reinit_pending = false;
                raw_az = los_az_world;
                raw_el = los_el;
                raw_t = t_exp;
                raw_valid = true;
            }

            // smoothed inertial LOS bearing rate from the measured bearing (EMA over ~3 frames); on
            // this backend only frames with a box feed it
            const bool measured_frame = bbox_ok;
            if (has_prev_los && measured_frame) {
                double daz = los_az_world - prev_los_az_world;
                while (daz > kPi) daz -= 2.0 * kPi;
                while (daz < -kPi) daz += 2.0 * kPi;
                const double dlos_t = t_exp - prev_los_t;
                if (dlos_t > 1e-3 && dlos_t < 1.0) {
                    const double raw_rate = daz / dlos_t;
                    constexpr double alpha_los = 0.25;
                    los_rate_ema = (1.0 - alpha_los) * los_rate_ema + alpha_los * raw_rate;
                    los_el_rate_ema = (1.0 - alpha_los) * los_el_rate_ema +
                                      alpha_los * ((los_el - prev_los_el) / dlos_t);
                }
            }
            if (measured_frame) {
                prev_los_el = los_el;
                prev_los_az_world = los_az_world;
                prev_los_t = t_exp;
                has_prev_los = true;
            }

            cache.valid = true;
            cache.has_bbox = bbox_ok;
            cache.los_az_world = los_az_world;
            cache.los_el = los_el;
            cache.los_rate = los_rate_ema;
            cache.los_el_rate = los_el_rate_ema;
            cache.source_time = t_exp;
            cache.update_time = t_exp + kLatencyTicks * kDt;   // the arrival (the control tick's clock)
            cache.bbox_size = bbox_ok ? sx : 0.0;
            cache.a_own = last_dv_own / std::max(dt_cam, 1e-3);
            return true;
        }

        // control_timer_callback's leso parts up to the command; fills one row of the record.
        void control(double now, double* row)
        {
            for (int i = 1; i < kValues; ++i)
                row[i] = kNaN;
            row[0] = 0.0;
            const double t_imu = (last_imu_t > 0.0) ? last_imu_t : now;
            row[54] = (target(t_imu - kT0) - p).norm();
            row[55] = v.norm();
            if (!cache.valid)
                return;
            if (now - cache.update_time > std::max(2.5, 2.0 / std::max(1.0, kRate)))
                return;

            // [guidance-state]
            const leso::LesoOutput lout = dbg;    // the previous tick's observer output
            const bool range_valid_guid = lout.range_valid;
            const double range_guid = lout.range_valid ? lout.range_sf : leso::kRangeUnknown;
            double az_guid = cache.los_az_world, el_guid = cache.los_el;
            if (lout.valid) {
                az_guid = lout.lam_az;
                el_guid = lout.lam_el;
            } else if (cache.has_bbox) {
                const double delay = clamp(now - cache.source_time, 0.0, 0.25);
                az_guid = wrapAngle(cache.los_az_world + cache.los_rate * delay);
                el_guid = cache.los_el + cache.los_el_rate * delay;
            }
            const Eigen::Vector3d r_guid = range_guid * leso::losRAz(az_guid, el_guid);
            // what the controller is given (the node's range_known_ctrl / r_ctrl): the range while
            // it is positive, kRangeUnknown along the same sight line while none is formed or it is
            // zero - the terminal arrival law divides by the range
            const bool range_known_ctrl = range_valid_guid && range_guid > 0.0;
            const Eigen::Vector3d r_ctrl = range_known_ctrl
                ? r_guid : leso::kRangeUnknown * leso::losRAz(az_guid, el_guid);
            const double closing_guid = std::max(lout.vc_own, 0.0);
            // the node's capture latch (its first trigger: the range inside controller.capture_range,
            // 0.5 m in the profile, after the terminal phase began). From there the node flies its
            // brake-to-hold and never calls the controller again; the plant is left hovering.
            if (range_guid < 0.5)
                captured = true;
            if (captured) {
                row[0] = 2.0;
                w_cmd.setZero();
                thrust_cmd = kG;
                return;
            }

            const Eigen::Matrix3d R = R_b2n;
            const Eigen::Vector3d own_vel_now = own_vel;
            const Eigen::Vector3d a_world_now = a_world;
            const double f_axis_now = f_axis;
            const double t_now = t_imu;
            if (sim_start_t < 0.0)
                sim_start_t = t_now;
            const double t_rel = t_now - sim_start_t;

            Eigen::Matrix3d R_c2n_gimbal;
            const bool have_gimbal_pose = gimbal_received;
            double boresight_el_meas = kNaN;
            if (have_gimbal_pose) {
                R_c2n_gimbal = latest_q.normalized().toRotationMatrix();
                boresight_el_meas = std::asin(clamp(R_c2n_gimbal(2, 2), -1.0, 1.0));
            }
            const double az_bore = boresightAzimuth(R, have_gimbal_pose ? &R_c2n_gimbal : nullptr);
            const double measured_axial_speed = s.imu_axial_speed
                ? own_vel_now.x() * std::cos(az_bore) + own_vel_now.y() * std::sin(az_bore)
                : closing_guid;   // the observer's ownship closing speed

            // the observer step (the control rate, the measured ownship world accel)
            LesoInput in;
#ifdef LESO_ONLY_API
            // (one backend: nothing to switch)
#else
            in.backend = true;
#endif
            in.pn_n = lp.N;
            if (stack.initialized()) {
                const bool first_leso_step = !(last_leso_step_t > 0.0);
                const double dt_leso = clamp(first_leso_step ? 1.0 / kRate : t_now - last_leso_step_t, 0.001, 0.05);
                last_leso_step_t = t_now;
                const double basis_az = first_leso_step ? az_guid : prev_az;
                const double basis_el = first_leso_step ? el_guid : prev_el;
                const double vc_own = own_vel_now.dot(leso::losRAz(basis_az, basis_el));
                const leso::LesoOutput out = stack.step(t_now, dt_leso, a_world_now, v_des, vc_own);
                prev_az = out.lam_az;
                prev_el = out.lam_el;
                dbg = out;
                if (out.valid) {
                    in.sft_active = out.sft_active;
                    in.a_R_tau = out.a_R_tau;
                    in.vc_own = out.vc_own;
                    in.lam_el = out.lam_el;
                    in.vertical_pn = vertical_pn && out.fed_ok && (t_now - out.fed_t) < 0.3;
                    in.active = true;
                    in.a_az = out.a_az;
                    in.a_el = out.a_el;
                    // the yaw feed-forward: EMA + cap
                    double ff = yaw_ff_gain * out.yaw_rate_ff;
                    if (yaw_ff_tau > 1e-6) {
                        const double a_ff = clamp(dt_leso / yaw_ff_tau, 0.0, 1.0);
                        yaw_ff_ema += a_ff * (ff - yaw_ff_ema);
                        ff = yaw_ff_ema;
                    } else {
                        yaw_ff_ema = ff;
                    }
                    in.yaw_rate_ff = clamp(ff, -yaw_ff_max, yaw_ff_max);
                    in.el_term_max = el_term_max;
                    in.el_along_los = el_along_los;
                    in.a_el_max = lp.a_lat_max;
                }
            }
            in.range_valid = range_known_ctrl;

            Command cmd;
            cmd.R = R;
            cmd.az_bore = az_bore;
            cmd.los_az = wrapAngle(az_guid - az_bore);
            cmd.r = r_ctrl;
            cmd.los_el = el_guid;
            cmd.t = t_rel;
            cmd.axial_speed = measured_axial_speed;
            cmd.v_z = own_vel_now(2);
            cmd.los_rate = cache.los_rate;
            cmd.a_own = cache.a_own;
            cmd.boresight_el = boresight_el_meas;
            cmd.leso = in;
            cmd.v_own = own_vel_now;
            cmd.f_axis = f_axis_now;
            cmd.bbox_size = cache.bbox_size;
            const std::vector<double> ctrl = compute(c, cmd);
            if (ctrl.size() != 4 || !std::isfinite(ctrl[0]) || !std::isfinite(ctrl[1]) ||
                !std::isfinite(ctrl[2]) || !std::isfinite(ctrl[3]))
                return;   // the node publishes nothing on a non-finite command

            row[0] = 1.0;
            for (int i = 0; i < 4; ++i)
                row[1 + i] = ctrl[i];
            const AdvancedHybridController::LastDebug& d = c.last_debug_;
            row[5] = d.a_fwd;
            row[6] = d.v_des_eff;
            row[7] = d.tilt_fwd_raw;
            row[8] = d.tilt_fwd;
            row[9] = d.for_excess;
            row[10] = d.tilt_left;
            row[11] = d.launch_lr;
            row[12] = d.a_lat;
            row[13] = d.a_along;
            row[14] = d.a_z;
            row[15] = d.a_z_final;
            put_leso(row, dbg);
            row[51] = az_guid;
            row[52] = el_guid;
            row[53] = range_guid;
            w_cmd = Eigen::Vector3d(ctrl[1], ctrl[2], ctrl[3]);
            thrust_cmd = ctrl[0];
            ++published;
        }

        static void put_leso(double* row, const leso::LesoOutput& o)
        {
            row[16] = o.valid ? 1.0 : 0.0;
            row[17] = o.a_az;
            row[18] = o.a_el;
            row[19] = o.att;
            row[20] = o.lam_az;
            row[21] = o.lam_el;
            row[22] = o.lam_az_dot;
            row[23] = o.lam_el_dot;
            row[24] = o.d_az;
            row[25] = o.d_el;
            row[26] = o.x2_az_f;
            row[27] = o.x2_el_f;
            row[28] = o.eta;
            row[29] = o.eta_ema;
            row[30] = o.b0;
            row[31] = o.eta_meas;
            row[32] = o.eta_slope_raw;
            row[33] = o.range_sf;
            row[34] = o.range_valid ? 1.0 : 0.0;
            row[35] = o.range_measured ? 1.0 : 0.0;
            row[36] = o.vc_own;
            row[37] = o.t_go;
            row[38] = o.eta_window;
            row[39] = o.eta_fit_sigma;
            row[40] = static_cast<double>(o.eta_fit_n);
            row[41] = o.eta_fit_age;
            row[42] = o.innov_az;
            row[43] = o.innov_el;
            row[44] = o.gs_az;
            row[45] = o.gs_el;
            row[46] = o.sft_active ? 1.0 : 0.0;
            row[47] = o.a_R_tau;
            row[48] = o.el_term_full;
            row[49] = o.a_pn_az;
            row[50] = o.a_bias_az;
        }

        // The plant over one tick: the flight controller's rate loop (30 ms, 3 rad/s), the point mass
        // with its drag along the up axis, the camera joint (20 ms). The latch holds the craft
        // until it opens.
        void plant(int k)
        {
            const double t_rel = k * kDt;
            const bool free = !s.ground_launch || t_rel >= s.latch_s - 1e-9;
            if (!free) {
                w.setZero();
                f_axis_next = kG * R_plant.col(2).dot(Eigen::Vector3d::UnitZ());   // held: g cos(tilt)
            } else {
                w += (w_cmd - w) * (kDt / 0.03);
                for (int i = 0; i < 3; ++i)
                    w(i) = clamp(w(i), -3.0, 3.0);
                const double speed = w.norm();
                if (speed > 1e-12)
                    R_plant = R_plant * Eigen::AngleAxisd(speed * kDt, w / speed).toRotationMatrix();
                const Eigen::Vector3d z_b = R_plant.col(2);
                const double v_up = v.dot(z_b);
                const double a_axis = thrust_cmd - kDrag * v_up * std::abs(v_up);
                const Eigen::Vector3d a_w = a_axis * z_b - Eigen::Vector3d(0.0, 0.0, kG);
                v += a_w * kDt;
                p += v * kDt;
                f_axis_next = a_axis;
            }
            // the camera joint follows the target's elevation in the body's pitch plane
            const Eigen::Vector3d d = target(t_rel + kDt) - p;
            const double theta_des = std::atan2(d.dot(R_plant.col(2)), d.dot(R_plant.col(0)));
            joint += wrapAngle(theta_des - joint) * (kDt / 0.02);
            joint = clamp(joint, -10.0 * kDeg, 100.0 * kDeg);
        }

        // The tracker's frame exposed at tick ke (the plant's state at that tick's start): the
        // target's box in the image of the camera's pose then, or no box when the target is out of
        // the image or the tracker is down.
        struct Frame
        {
            bool has_bbox = false, reanchored = false;
            double u = 0.0, v = 0.0, sx = 0.0, sy = 0.0;
        };

        Frame frame(int ke, int f, bool after_dropout) const
        {
            Frame fr;
            const double t_mission = ke * kDt;
            const Eigen::Vector3d d = target(t_mission) - p;
            const Eigen::Vector3d ray = camera_pose().normalized().toRotationMatrix().transpose() * d;   // RDF
            const bool dropout = t_mission >= s.dropout0 && t_mission < s.dropout1;
            fr.reanchored = f == 150 || (after_dropout && !dropout);
            if (dropout || ray.z() <= 0.5)
                return fr;
            const double u_rel = kFocal * ray.x() / ray.z();
            const double v_rel = kFocal * ray.y() / ray.z();
            if (std::abs(u_rel) > kImgW / 2.0 - 8.0 || std::abs(v_rel) > kImgH / 2.0 - 8.0)
                return fr;
            const double size = kFocal * s.target_width / ray.z();
            fr.has_bbox = true;
            fr.u = u_rel + cx + 0.8 * std::sin(2.1 * f) + 0.5 * std::sin(0.7 * f);
            fr.v = v_rel + cy + 0.6 * std::cos(1.3 * f) + 0.4 * std::sin(0.29 * f);
            fr.sx = size * (1.0 + 0.012 * std::sin(1.7 * f) + 0.006 * std::sin(0.37 * f));
            fr.sy = 0.93 * size * (1.0 + 0.010 * std::cos(1.1 * f));
            return fr;
        }

        bool plant_finite() const { return p.allFinite() && v.allFinite() && w.allFinite() && R_plant.allFinite(); }

        // One engagement: mission trigger, then IMU, the frames that land, the control tick and the
        // plant, tick by tick. Every tick's row.
        std::vector<double> run()
        {
            const double t0 = kT0;
            mission_launch(t0);
            std::vector<double> values;
            values.reserve(kTicks * kValues);
            std::vector<Frame> frames(kTicks);               // the frame exposed at each tick (most: none)
            bool after_dropout = false;
            double row[kValues];
            for (int k = 0; k < kTicks; ++k) {
                const double t = t0 + k * kDt;
                // gimbal_callback: the camera's orientation now
                const Eigen::Quaterniond q = camera_pose();
                gimbal_history.add(t, q);
                latest_q = q;
                gimbal_received = true;
                min_range = std::min(min_range, (target(k * kDt) - p).norm());
                // the frame exposed now (the tracker runs at 33 Hz)
                if (k % kFrameTicks == 0) {
                    frames[k] = frame(k, k / kFrameTicks, after_dropout);
                    const bool dropout = k * kDt >= s.dropout0 && k * kDt < s.dropout1;
                    after_dropout = dropout;
                    if (frames[k].has_bbox)
                        ++boxes;
                }
                // imu_callback
                imu(t, w);
                // the frame that lands now
                if (k >= kLatencyTicks && (k - kLatencyTicks) % kFrameTicks == 0) {
                    const int ke = k - kLatencyTicks;
                    const Frame& fr = frames[ke];
                    bbox(t0 + ke * kDt, fr.has_bbox, fr.u, fr.v, fr.sx, fr.sy, fr.reanchored);
                }
                // control_timer_callback
                w_cmd.setZero();
                thrust_cmd = 0.0;
                control(t, row);
                for (int i = 0; i < kValues; ++i)
                    values.push_back(row[i]);
                plant(k);
            }
            return values;
        }
    };

    // ---- the golden tables -----------------------------------------------------------------------
    // One FNV-1a hash over the raw bytes of EVERY value (complete, exact) plus readable checkpoints
    // at the listed ticks (layout: guidance_chain_golden::Golden). The offset basis is the 64-bit
    // FNV-1a one (until 2026-12-29 it was written without its last digit; the table was re-recorded).
    uint64_t fnv1a(const std::vector<double>& values)
    {
        uint64_t h = 14695981039346656037ULL;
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

    [[maybe_unused]] void emit(const char* name, const std::vector<double>& values)
    {
        std::printf("    static const Golden %s = {\n        \"%s\", 0x%016llxULL, %zu, %d, %d,\n        {",
                    name, name, static_cast<unsigned long long>(fnv1a(values)), values.size(),
                    kValues, guidance_chain_golden::kGoldenRows);
        for (int i = 0; i < guidance_chain_golden::kGoldenRows; ++i)
            std::printf("%s%d", i ? ", " : "", kCheckpointTicks[i]);
        std::printf("},\n        {\n");
        for (int i = 0; i < guidance_chain_golden::kGoldenRows; ++i) {
            std::printf("            {");
            for (int j = 0; j < guidance_chain_golden::kGoldenValues; ++j) {
                const double v = values[kCheckpointTicks[i] * kValues + j];
                const char* literal = "GUIDANCE_CHAIN_NAN";
                if (v == v) literal = (v == std::numeric_limits<double>::infinity()) ? "GUIDANCE_CHAIN_INF"
                          : (v == -std::numeric_limits<double>::infinity()) ? "-GUIDANCE_CHAIN_INF" : nullptr;
                if (literal)
                    std::printf("%s%s", j ? ", " : "", literal);
                else
                    std::printf("%s%a", j ? ", " : "", v);
            }
            std::printf("}%s\n", i + 1 < guidance_chain_golden::kGoldenRows ? "," : "");
        }
        std::printf("        }};\n");
    }

    // The plant's sanity with the engagements (the recording must have been made of real
    // engagements: commands out, boxes in, and four of the five closing on
    // their target - the airborne one flies the cascaded altitude track on an unknown range, which
    // is no way to intercept anything and is in the set for the code it runs, not its aim).
    void check_engagements(const std::vector<Scenario>& sc, const std::vector<int>& published,
                           const std::vector<int>& boxes, const std::vector<double>& min_range)
    {
        int closing = 0;
        for (size_t i = 0; i < sc.size(); ++i) {
            require(published[i] > kTicks / 2, std::string(sc[i].name) + ": the node published too few commands");
            require(boxes[i] > 100, std::string(sc[i].name) + ": the tracker delivered too few boxes");
            if (min_range[i] < 5.0)
                ++closing;
        }
        require(closing >= 4, "fewer than four engagements closed on their target");
    }

    [[maybe_unused]] void compare(const Golden& g, const std::vector<double>& values)
    {
        require(values.size() == g.count, std::string(g.name) + ": value count differs from the golden table");
        for (int i = 0; i < g.rows; ++i) {
            for (int j = 0; j < g.per_row; ++j) {
                const double a = values[static_cast<size_t>(g.ticks[i]) * g.per_row + j];
                const double b = g.checkpoint[i][j];
                require(a == b || (a != a && b != b), std::string(g.name) + ": tick " +
                        std::to_string(g.ticks[i]) + " value " + std::to_string(j) +
                        " differs from the table (" + std::to_string(a) + " against " + std::to_string(b) + ")");
            }
        }
        require(fnv1a(values) == g.hash,
                std::string(g.name) + ": differs from commit 2f012bd, the source before the node was reduced "
                "to the leso backend, between the checkpoint ticks - build both sources with --dump and diff");
    }
}

int main(int argc, char** argv)
{
    const bool record = argc > 1 && std::strcmp(argv[1], "--record") == 0;
    const bool dump = argc > 1 && std::strcmp(argv[1], "--dump") == 0;
    if (argc > 1 && !record && !dump) {
        std::fprintf(stderr, "usage: guidance_chain_test [--record | --dump]\n");
        return 2;
    }
    int status = 0;
    try {
        if (record) {
            std::printf("// Generated by test/guidance_chain_test.cpp --record: do not edit.\n"
                         "#pragma once\n\n"
                         "#include <cstdint>\n"
                         "#include <limits>\n\n"
                         "// A value that is not a number in the record (no command on that tick) and the two infinities.\n"
                         "#define GUIDANCE_CHAIN_NAN std::numeric_limits<double>::quiet_NaN()\n"
                         "#define GUIDANCE_CHAIN_INF std::numeric_limits<double>::infinity()\n\n"
                         "// The five engagements' every value (an FNV-1a hash of the raw doubles) and twelve\n"
                         "// readable rows each; recorded on 2026-12-28 from commit 2f012bd, the source before the\n"
                         "// node was reduced to the leso backend, and re-recorded on 2026-12-29 from the same commit\n"
                         "// (with the flown leso.N_low and the FNV-1a offset basis written correctly; the test\n"
                         "// file's header comment has the engagements and the profile).\n"
                         "namespace guidance_chain_golden\n"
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
                         guidance_chain_golden::kGoldenRows, guidance_chain_golden::kGoldenValues);
        }
        const std::vector<Scenario> sc = scenarios();
        const char* names[] = {"kLatch", "kStanding", "kAirborne", "kFeatures", "kDropout"};
        std::vector<std::vector<double>> runs;
        std::vector<int> published, boxes;
        std::vector<double> min_range;
        for (const Scenario& scenario : sc) {
            Engagement e(scenario);
            runs.push_back(e.run());
            published.push_back(e.published);
            boxes.push_back(e.boxes);
            min_range.push_back(e.min_range);
            require(e.plant_finite(), std::string(scenario.name) + ": the plant's state is not finite");
        }
        check_engagements(sc, published, boxes, min_range);
        for (size_t i = 0; i < sc.size(); ++i) {
            const std::vector<double>& values = runs[i];
            if (dump) {
                std::printf("# %s: %d published, %d boxes, min range %.3f m\n", sc[i].name, published[i],
                            boxes[i], min_range[i]);
                for (size_t k = 0; k < values.size() / kValues; ++k) {
                    std::printf("%s %zu", sc[i].name, k);
                    for (int j = 0; j < kValues; ++j)
                        std::printf(" %a", values[k * kValues + j]);
                    std::printf("\n");
                }
                continue;
            }
            if (record) {
                emit(names[i], values);
                std::fprintf(stderr, "%s: hash 0x%016llx, %d published, %d boxes, min range %.3f m\n",
                             sc[i].name, static_cast<unsigned long long>(fnv1a(values)), published[i],
                             boxes[i], min_range[i]);
                continue;
            }
#ifndef GUIDANCE_CHAIN_HEAD_GOLDEN
            const Golden* tables[] = {&guidance_chain_golden::kLatch, &guidance_chain_golden::kStanding,
                                      &guidance_chain_golden::kAirborne, &guidance_chain_golden::kFeatures,
                                      &guidance_chain_golden::kDropout};
            static_assert(sizeof(tables) / sizeof(tables[0]) == 5, "one table per engagement");
            compare(*tables[i], values);
            std::printf("[ok] %s: bit for bit against commit 2f012bd (hash 0x%016llx, %d published, "
                        "%d boxes, min range %.3f m)\n", sc[i].name,
                        static_cast<unsigned long long>(fnv1a(values)), published[i], boxes[i], min_range[i]);
#endif
        }
        if (record) {
            std::printf("}\n");
            std::fprintf(stderr, "recorded: %d checks\n", checks);
        } else if (!dump) {
            std::printf("%d checks, 0 failures\n", checks);
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "guidance_chain_test: FAIL - %s\n", e.what());
        status = 1;
    }
    return status;
}
