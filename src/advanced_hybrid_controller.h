#pragma once

// AdvancedHybridController: the guidance and the attitude/thrust allocation of the
// interceptor node (interceptor_node.cpp), on the observer's output (leso_guidance.h).
// Analytical (no optimal control): proportional navigation on the measured bearing
// rate while the observer has no output (a mission's launch quarantine), the
// observer's two channel commands once it is active, an axial speed law with
// maneuverability and image-size caps on the scale-free range, the elevation channel
// or a cascaded vertical track, and a P-law onto the attitude reference with
// slew/EMA shaping. (Until 2026-12-28 the same tail served a second guidance backend,
// PN/IBVS over a relative IMM-UKF estimator: gone with that estimator.)

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include "guidance_limits.h"
#include "utils.h"

// ============================================================================
// Attitude-geometry helpers (shared by the controller and the node fallbacks).
// Quaternion/two-channel attitude interface: valid through +-90 deg of body pitch,
// where the former Euler (theta, phi, yaw) interface was singular and its no-wrap
// P-laws produced full-authority transients on representation flips.
// ============================================================================

// Wrap an angle to (-pi, pi].
inline double wrapAngle(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

// Two-channel TILT rates: rotate the thrust axis z_meas onto z_cmd about the axis perpendicular
// to both, carrying no heading (rotated-camera-plane) component. At low pitch this is the former
// Euler roll/pitch P-law pair; at high pitch it stays decoupled from the heading channel.
// Non-singular at any attitude.
inline Eigen::Vector3d tiltChannelRates(const Eigen::Matrix3d& R_b2n, const Eigen::Vector3d& z_cmd,
                                        double k_tilt, double max_rate)
{
    const Eigen::Vector3d z_meas = R_b2n.col(2);
    const Eigen::Vector3d cr = z_meas.cross(z_cmd);
    const double crn = cr.norm();
    Eigen::Vector3d omega_world = Eigen::Vector3d::Zero();
    if (crn > 1e-9) {
        omega_world = (k_tilt * std::atan2(crn, z_meas.dot(z_cmd))) * (cr / crn);
    }
    const Eigen::Vector3d omega_body = R_b2n.transpose() * omega_world;
    return Eigen::Vector3d(clamp(omega_body.x(), -max_rate, max_rate),
                           clamp(omega_body.y(), -max_rate, max_rate),
                           clamp(omega_body.z(), -max_rate, max_rate));
}

// The rate at which a world-frame rotation `omega` turns the CAMERA's azimuth when the camera sits
// on a pitch joint about the body's y axis `y_b` whose servo holds the camera's world elevation
// (the bridge's MISSION loop, the simulator's plant): the camera axis is not fixed in the body,
// it turns with the joint at the rate w_s that keeps the elevation, so
//     az_dot = (w.z - (w.c) c.z + w_s y_b.z) / |c_h|^2 ,  w_s = -(w x c).z / (y_b x c).z ,
// regularised where the joint has little authority (the 0.04). The algebra is exact for the
// joint rate it is given; the regularised joint rate is authority^2/(authority^2 + 0.04) of the
// one that holds the elevation, so with the body banked (y_b.z != 0: the joint's share of the
// azimuth rate is not zero) the formula reads low - up to about 10 % of the total where
// |y_b x c|.z is around 0.75, far more within a few degrees of the thrust axis; nothing at
// level flight, where that share vanishes. On recordings it fits the measured camera azimuth
// rate with a correlation of 0.89-0.96; controller_camera_hold_test measures the
// regularisation's cost against the exact joint rate. `c_w` is the camera axis in the world,
// `c_hor2` the squared cosine of its elevation. This is the arithmetic of the launch quarantine's roll compensation in
// compute_control (yaw_roll_comp), kept as a second copy so that those lines stay verbatim;
// controller_camera_hold_test pins the two equal, bit for bit.
inline double cameraAzimuthRate(const Eigen::Vector3d& omega_world, const Eigen::Vector3d& c_w,
                                const Eigen::Vector3d& y_b, double c_hor2, double max_rate)
{
    const double authority = y_b.cross(c_w)(2);
    const double w_s = clamp(-omega_world.cross(c_w)(2) * authority / (authority * authority + 0.04),
                             -3.0 * max_rate, 3.0 * max_rate);
    return (omega_world(2) - omega_world.dot(c_w) * c_w(2) + w_s * y_b(2)) / c_hor2;
}

// Camera boresight azimuth in the world frame. Prefers the actual gimbal pose (R_c2n:
// camera->world rotation; boresight = camera +Z) — non-singular at any body pitch, since the
// semi-strapdown pitch gimbal keeps the boresight near horizontal. Without a gimbal, falls back
// to the body forward axis, then to the thrust axis as the forward axis goes vertical (the
// pitch-90 degeneracy of the Euler heading).
inline double boresightAzimuth(const Eigen::Matrix3d& R_b2n, const Eigen::Matrix3d* R_c2n)
{
    if (R_c2n != nullptr) {
        const Eigen::Vector3d b = R_c2n->col(2);
        if (Eigen::Vector2d(b.x(), b.y()).norm() > 0.1) {
            return std::atan2(b.y(), b.x());
        }
    }
    const Eigen::Vector3d bx = R_b2n.col(0);
    if (Eigen::Vector2d(bx.x(), bx.y()).norm() > 0.2) {
        return std::atan2(bx.y(), bx.x());
    }
    const Eigen::Vector3d bz = R_b2n.col(2);
    return std::atan2(bz.y(), bz.x());
}

// What the node hands the controller from the observer stack (leso_guidance.h: the
// per-angle LESO, the expansion estimator and their guards). Default-constructed = the
// observer has no output: the launch quarantine of a mission from rest, or the ticks
// before the first frame, with no scale-free range in hand. In that state the bearing-rate
// law below runs the lateral channel and the cascaded altitude track the vertical one; with
// `active` the observer's channel commands do, and with `vertical_pn` the elevation channel.
// The WHOLE tail machinery (tilt caps, thrust-azimuth budget, FOV clamp, EMA, slew
// governor, two-channel rates, vertical-priority throttle) is shared by both.
struct LesoInput {
    bool active = false;
    double a_az = 0.0;          // m/s^2, along +e_az (signed, pre-attenuated)
    double a_el = 0.0;          // m/s^2, along +e_el (signed, pre-attenuated)
    double yaw_rate_ff = 0.0;   // rad/s, world-z rate feedforward (x2_az)
    double el_term_max = 3.0;   // m/s^2, cap on the additive vertical el term
    // Scale-free terminal (SFT): bypass the r_est-keyed axial chain with the
    // tau law (a_R_tau). a_az stays on the basis of the relative vector the
    // controller is handed (e_perp_xy) - do NOT move it to the LESO's own
    // lam_az basis: the lateral and heading channels must share one basis
    // (2026-11-20 harness: split bases -> roll-rate rail divergence).
    bool   sft_active = false;
    double a_R_tau = 0.0;       // m/s^2 axial accel along the LOS (tau law)
    double vc_own = 0.0;        // m/s MEASURED ownship closing - anchors the
                                // vertical closure ratio to the REAL axial
                                // speed (2026-11-20 AirSim: every miss was a
                                // vertical overfly - the closure cap keyed on
                                // v_des_eff while the real closure ran 2x)
    double lam_el = 0.0;        // filtered LOS elevation (SFT vertical law)
    // Elevation PN as THE vertical law (2026-11-25): a_el is the normal-accel
    // command along e_el; its vertical component a_el*cos(el) replaces the
    // cascaded altitude track and its horizontal part -a_el*sin(el) is added
    // along the LOS, so the vehicle flies the collision course in the vertical
    // plane. Closed loop on a bearing-only rate with the IMU ownship accel
    // inside the observer -> robust to the thrust deficit along the axis (the
    // plant's aero drag: AirSim realises ~0.71x of the commanded collective at
    // 13 m/s along the thrust axis, its rotor chain being 1:1 before drag; see
    // AdvancedHybridController::axis_drag_coeff_) and to own-velocity bias,
    // which the velocity P-law cascade was not (needed climb 9-14 m/s vs
    // realised 4-9 m/s -> 0.73 m low pass in the first fixed-observer flight).
    bool   vertical_pn = false;
    // The elevation command's along-LOS part (node parameter leso.el_along_los, 2026-12-16). The
    // paragraph above says it is added along the LOS; until this flag no code did, so the normal
    // acceleration realised in the vertical plane was a_el*cos^2(el) - 0.49 of the command at 46
    // deg of LOS elevation, 0.28 at 57 deg - N_eff under 2 past 51 deg. A craft below a target 50
    // m up then ran out of elevation authority in the last second and passed 1-4 m low (orbit
    // 10 m at 5 m/s: 20 of 20 flights, 2026-12-16). When set, -a_el*sin(el) is added along the
    // LOS's horizontal direction, bounded by a_el_max: pulling up onto the collision course from
    // below also brakes the closure, so the climb has the time to close the height. Rate-limited
    // at the vertical part's slew (a_z_slew_), ramping to 0 whenever the elevation law is dropped;
    // delivered only up to the camera's field-of-regard bound (see compute_control, section B).
    // The part moves at a_z_slew_*tan(lam_el) (17-35 m/s^3 over 40-60 deg): the axial jerk limit
    // that bounds a_fwd does not bound it, and lam_el's own motion (the pass) is not rate-limited.
    bool   el_along_los = false;
    double a_el_max = 12.0;     // m/s^2, bound of that part (the observer's per-channel clamp)
    // The observer azimuth channel's navigation constant (LesoParams.N; 0 = not given): the
    // from-rest form of the bearing-rate law uses it, so the lateral gain does not step at the
    // quarantine's end.
    double pn_n = 0.0;
    // The relative vector (`r_est`): its direction is the measured line of sight and its
    // magnitude the scale-free range - the ownship closing speed over the optical expansion,
    // own closing speed x time-to-go; no target width, no estimator state.
    // range_valid: a scale-free range is in hand (first measured outside the observer's launch
    //   quarantine; the node then hands it as the magnitude while it is positive - a formed range
    //   of exactly zero reaches the controller as no range at all, its terminal arrival law
    //   divides by the range; the node keeps that zero for its own rules). False: none is - the
    //   node hands leso::kRangeUnknown along the sight line, and the flag, not that magnitude,
    //   is what the laws read. While it is false the launch-phase speed law applies: no
    //   turn-radius cap, no terminal floor, the quarantine speed ceiling instead (2026-12-21).
    //   No pixel threshold gates anything geometric.
    bool   range_valid = false;
};

class AdvancedHybridController {
public:
    double K_att;
    double K_yaw;
    double v_des;
    double max_tilt_rad;
    double g = 9.81;             // gravity (set from physics.g config via set_g)
    double fov_half_v_ = M_PI;
    double fov_half_h_ = M_PI;
    double fov_keep_margin_ = 0.85;
    double axial_jerk_max_ = 1e9;
    bool enable_fov_clamp_ = false;
    double mount_pitch_ = 0.0;
    double last_axial_accel_ = 0.0;
    double last_t_ = -1.0;
    bool has_last_ = false;
    // Vertical-accel slew-limit state (Fix C): bounds |da_z/dt|.
    double last_a_z_ = 0.0;
    double last_az_t_ = -1.0;
    bool has_last_az_ = false;
    double a_z_slew_ = 8.0;   // m/s^3, rate limit on the vertical accel command
    // The elevation command's rate-limit state (LesoInput::el_along_los): the limited scalar a_el
    // the vertical and the along-LOS part are both built from, at a_z_slew_ / el_cos_; and the
    // nose-down gate of the along-LOS part (see compute_control, section B).
    double a_el_limited_ = 0.0;
    double last_a_el_t_ = -1.0;
    bool has_last_a_el_ = false;
    double el_cos_ = 1.0;
    double el_sin_last_ = 0.0;    // sin(lam_el) of the last tick the elevation law was valid
    bool along_pitch_ok_ = true;
    double max_body_rate_ = 3.0;
    // The bearing-rate law's navigation constant while no scale-free range is in hand (the law
    // runs only there: the range is formed inside the observer's step, and the law stops at the
    // observer's first output). Until 2026-12-28 a schedule from controller.N to this value over
    // 15..50 m of the IMM-UKF's range; with no range it sat here for every controller.N.
    static constexpr double kQuarantineN = 2.0;
    // Decoupled gains (config-driven via set_guidance_tuning).
    double K_fwd_ = 2.0;        // axial: a_fwd = K_fwd * (v_des - v_fwd_body)
    double K_az_ = 2.0;         // vertical-speed tracking gain: a_z = K_az*(v_z_desired - v_z)
    double a_z_limit_ = 8.0;    // vertical accel clamp (m/s^2) — airframe thrust/accel limit
    double vertical_brake_accel_ = 0.0;
    double vertical_brake_delay_ = 0.0;
    // The image-speed cap (m/s per metre of the scale-free range): max(floor, slope * range),
    // camera- and target-independent. 0 = off. controller.quarantine_speed_ceiling (m/s) closes
    // the speed demand while no range is in hand (the observer's launch quarantine); 0 = the
    // cruise ceiling v_des alone. controller.terminal_speed_range (m): the range inside which the
    // terminal speed floor may engage; 0 = the floor never engages.
    double visual_speed_slope_ = 0.0;
    double visual_speed_floor_ = 0.0;
    double quarantine_speed_ceiling_ = 0.0;
    double terminal_speed_range_ = 34.0;
    double terminal_speed_floor_ = 0.0;
    double terminal_speed_los_rate_threshold_ = 0.05;
    // Turn-radius cap scaling factor. The cap v ≤ factor·sqrt(g·tan(tilt)·r) is the adaptive
    // mid-course speed reducer. The terminal floor is enabled only from current visual
    // observability, so it does not depend on the target scenario.
    double turn_radius_cap_factor_ = 0.8;
    // Axial deadband: coast (a_fwd=0) within ±this of v_des_eff - kills speed-estimate-driven
    // pitch oscillation.
    double axial_deadband_ = 1.5;
    // Semi-strapdown single-axis pitch gimbal: keeps the camera boresight world-stabilized
    // regardless of body pitch (the true boresight elevation is measured and fed in each
    // control cycle), so the vertical FOV is DECOUPLED from theta_cmd. When true, the
    // fixed-mount pitch FOV clamp is skipped and vertical keep-in-frame is done through
    // ALTITUDE (a_z) instead (see compute_control).
    bool has_gimbal_ = false;
    // Vertical cascade (cascaded velocity-limited altitude track): v_climb_/v_descent_ = max
    // commanded climb/sink rate [m/s] (the cap); K_dz_up_/dn_ = dz->rate gain [1/s] (closure
    // tau = 1/K). Asymmetric: climb more responsive than descent (avoid below-FOV over-dive).
    double v_climb_   = 8.0;
    double v_descent_ = 8.0;
    double K_dz_up_   = 2.0;
    double K_dz_dn_   = 1.0;
    // Terminal arrival-margin law (see compute_control section B): inside terminal_arrival_range_,
    // demand |v_z| >= terminal_arrival_margin_ * |dz| / t_go so the residual vertical error is
    // removed BY arrival. margin <= 0 (default) disables — pure profile tracking as before.
    double terminal_arrival_margin_ = 0.0;
    double terminal_arrival_range_  = 0.0;
    // Steep-shot climb floor (degrees of sight-line elevation; 0 = off): while the target is
    // above and the sight line is at least this steep, the elevation channel may not command a
    // descent. The elevation PN follows the sight line's rate - near a target orbiting almost
    // overhead (a hand-held launch at a balloon 21 m out and 50 m up, 2026-12-21) the rate
    // swings to -1 rad/s while the craft is 10-30 m below, and the channel rails to -a_lat_max
    // of "stop climbing" for half the mid-course: the climb decays 13 -> 9.6 m/s and the craft
    // arrives 2-3 m low. On the standard scenarios the descent-while-below commands sit below
    // this elevation for 93 % of their ticks (they are -0.7..-3.4 m/s^2 corrections) - the
    // floor does not touch them.
    double vertical_floor_el_deg_ = 0.0;
    // Vertical-reachability axial cap, the second of the two arrival laws (compute_control section
    // A): inside terminal_arrival_range_, cap the closing speed at
    // arrival_axial_margin_ * max(|v_z_realized|, 2) * r_xy / |dz|, but not below arrival_axial_floor_.
    // The cap needs both margins above 0: this one 0 switches the cap off alone, the vertical law's 0 both.
    double arrival_axial_margin_ = 1.15;
    double arrival_axial_floor_  = 4.0;
    // Speed-scheduled PN + attitude reference slew governor (v_des=20 oscillation fixes).
    // v_pn_ref: the PN proxy speed - the floor of the closing speed in the from-rest law, the
    // proxy itself in the airborne law - and never above v_des: the constructor clamps it
    // (2026-12-15; the AirSim mission script used to write min(v_des, v_pn_ref) into the yaml for
    // the same effect). The observer's channel commands run on the ownship closing speed and
    // read neither.
    double v_pn_ref_ = 1e9;       // <= v_des, m/s: bounds effective N*v at high speed
    double max_att_rate_ = 1e9;   // max |d(tilt_fwd)/dt|, |d(tilt_left)/dt| [rad/s] (slew governor)
    double last_tilt_fwd_ = 0.0;  // governor state (dedicated; axial block reuses last_t_/has_last_)
    double last_tilt_left_ = 0.0;
    double last_att_t_ = -1.0;
    bool   has_last_att_ = false;
    // Attitude-reference EMA low-pass (suppresses camera-rate content / roll limit-cycle).
    double att_ref_tc_ = 0.15;    // EMA time constant on (tilt_fwd, tilt_left) [s]
    double last_tilt_fwd_f_ = 0.0;  // EMA-filtered reference state
    double last_tilt_left_f_ = 0.0;
    // sin(pitch)-keyed lateral-authority attenuation (a_lat -> 0 over the window): the single-axis
    // pitch gimbal cannot compensate roll, so banking swings the boresight azimuth by ~sin(pitch)
    // per radian of roll — lateral PN increasingly costs pointing as the nose-down pitch deepens.
    // Dormant in the validated <=68 deg flight envelope; authoritative pointing at the bench/missile
    // 90 deg regime, where the bearing rate cannot self-extinguish without ownship translation.
    double a_lat_tilt_start_ = 65.0 * M_PI / 180.0;   // window start, in sin(pitch) units
    double a_lat_tilt_end_ = 85.0 * M_PI / 180.0;
    // Bank-keyed lateral-authority taper (2026-11-09): a lateral demand that deepens the body
    // bank is self-reinforcing with a single-axis gimbal — the rolled image (and its derotation
    // through the gimbal attitude stream) produces false azimuth (err ~ j*sin(roll), see the
    // ground-launch roll-neutralization note below), PN chases it and banks further; past
    // ~+-60 deg of bank this loop ran away and tumbled the craft (2026-11-08 intercept runs,
    // roll -74 deg -> rates saturated -> target out of FOV). Taper ALL lateral authority (the
    // bearing-rate law, the observer's command) with the measured bank of the body lateral axis
    // out of the horizontal plane
    // (|R_b2n(2,1)|, pitch-insensitive): full authority below a_lat_bank_start_, zero above
    // a_lat_bank_end_. Wings-level pursuit keeps full authority; the loop cannot close.
    double a_lat_bank_start_ = 20.0 * M_PI / 180.0;   // |bank| below: full lateral authority, in sin(bank) units
    double a_lat_bank_end_ = 45.0 * M_PI / 180.0;     // ... above: a_lat -> 0
    // Ground-launch boost: a mission triggered on the ground (the node checks the landed state
    // at the trigger) starts with the craft on the launcher's latch, in the attitude it was
    // mounted in. The boost's ONE job is to get it off that latch, nothing more:
    //   while the craft is held : the whole attitude is held where it was at the first tick (the
    //                             rate command is K_att x the rotation from the measured attitude
    //                             back to the launch attitude, so it does not depend on where the
    //                             camera points: the launch vibration does not reach the tracker
    //                             as attitude motion) and the thrust is launch_thrust_g_ of
    //                             thrust-to-weight along the body axis, the same at any launch
    //                             inclination - set with margin above what the latch needs;
    //   the moment it is free    : the guidance owns thrust, tilt and lateral motion, as in an
    //                             airborne launch, and nothing of the boost outlives it.
    // "Free" is read from the accelerometer. Held, the craft does not move however hard it is
    // pushed, so the accelerometer reads g cos(tilt) along the body up axis whatever the thrust
    // (the latch makes up the rest); free, the whole thrust accelerates the craft and the same
    // reading rises by its acceleration along the axis. That excess (f_axis_up - g cos(tilt),
    // sustained for launch_release_debounce_) above launch_release_accel_ is the release
    // (AirSim 2026-12-03: 0 m/s^2 to within 0.04 for 0.45 s on the latch, then 1.6, 4.3, 7.0
    // m/s^2 at 11 ms steps; the boost ended 17-22 ms after the latch opened, at 0.2-0.5 m/s).
    // launch_exit_speed_ (climb rate, or speed along the launch axis) is the FALLBACK exit for a
    // detector that does not fire - no reading, release_accel 0, or a threshold above what the
    // craft accelerates at: the craft is handed over at that speed instead of flying open-loop
    // until launch_max_duration_, the safety timeout.
    // (Until 2026-12-04 a second, unheld boost existed for a tray the craft merely lies on: a_z
    // floor launch.accel, thrust within launch.max_tilt_deg of vertical, roll neutralised. The
    // held one flies the AirSim tray too, and is the only one.)
    bool   launch_pending_ = false;   // set by begin_ground_launch, latched to t on first tick
    bool   launch_active_ = false;
    double launch_start_t_ = 0.0;
    double launch_thrust_g_ = 2.5;       // thrust-to-weight along the body axis while the craft is held
    double launch_exit_speed_ = 3.0;     // m/s, FALLBACK exit (see above)
    double launch_max_duration_ = 3.0;   // s, safety timeout
    // The latch release, from the accelerometer.
    double launch_release_accel_ = 0.0;      // m/s^2, body-axis acceleration above which the craft is free (0: not detected, the fallback exit alone ends the boost)
    double launch_release_debounce_ = 0.02;  // s, it must stay above that for this long (one vibration spike is not a release)
    double launch_release_since_t_ = -1.0;   // mission time since which it has been above (< 0: it is not)
    double launch_axis_accel_ = std::numeric_limits<double>::quiet_NaN();  // last boost tick's body-axis acceleration (m/s^2)
    // The smallest / largest body-axis acceleration of the ticks the latch held (every boost tick
    // that did not arm the detector; NaN = none yet). What the launch messages report: the upper
    // one is what launch_release_accel_ has to clear on a launcher that shakes.
    double launch_axis_accel_lo_ = std::numeric_limits<double>::quiet_NaN();
    double launch_axis_accel_hi_ = std::numeric_limits<double>::quiet_NaN();
    bool   launch_released_ = false;         // the boost ended on the latch release
    bool   launch_att_captured_ = false;     // the launch attitude is in hand
    Eigen::Matrix3d launch_R_ = Eigen::Matrix3d::Identity();   // attitude (body->world) at the launch
    Eigen::Vector3d launch_z_ = Eigen::Vector3d::UnitZ();      // thrust axis at the launch (world)
    double launch_axis_speed_ = 0.0;     // m/s, ownship speed along the launch axis at the last boost tick
    bool   launch_stalled_ = false;      // the boost ran out of time with nothing showing the latch open:
                                         // neither the accelerometer above its threshold, nor the craft at the fallback speed
    // This mission began from rest: on the launcher (latched by begin_ground_launch) or hovering
    // (latched by begin_standing_start); cleared with the other launch state. The from-rest
    // guidance branches - the bearing-rate law's from-rest form during the observer's launch quarantine,
    // and the cascade's climb bound - the standing start's, standing_start_climb_margin_, and a
    // launcher or hand launch's, launch_climb_margin_ - apply
    // to it, and to nothing that starts in the air moving.
    bool   ground_launch_ = false;
    // ...and the switch for that branch (controller.ground_launch_pn). Off = the former law everywhere.
    bool   ground_launch_pn_ = true;
    // ...a standing start among them (latched by begin_standing_start only): its climb is
    // bounded by the horizontal closure the craft is realising, see compute_control section (B).
    bool   standing_start_ = false;
    // controller.standing_start_climb_margin: how many times the collision course's climb rate
    // that bound allows (1 = exactly on the course; 0 = off, the cascade as before).
    double standing_start_climb_margin_ = 2.5;
    // launch.climb_margin (2026-12-18): the same bound for a mission that began on a
    // launcher or in a hand (a ground launch that is not a standing start), under the same
    // switch as the lateral law (controller.ground_launch_pn): while the observer is in its
    // launch quarantine the cascade asks for physics.v_climb from its first tick, whatever the
    // craft's own speed, and its closure limit stands on the DEMANDED speed. A hand-held launch
    // (AirSim 2026-12-17, balloon 45 deg up 70 m away) climbed at 17-18 m/s while it was
    // gathering 10 m/s of horizontal speed, twice to three times its collision course's climb
    // rate, and had to brake from the quarantine's second second: 0.2-5 m/s^2 of thrust for
    // 1.4 s across the observer's take-over, with a lateral command of 4-12 m/s^2 of which the
    // craft realised a third to a half. The bound is margin x (own horizontal speed along the
    // sight line) x |dz| / horizontal range, the course's own climb rate, so the climb follows
    // the speed the craft is realising: 1 = on the course. 0 = off (the cascade as before).
    double launch_climb_margin_ = 0.0;
    // launch.climb_accel (2026-12-18): the vertical acceleration's clamp while that
    // bound is in force (m/s^2; 0 = physics.a_z_limit). The bound is a rate the climb may not
    // exceed, and the cascade runs for it at the full clamp: in the first replay of the bound
    // (AirSim 2026-12-17 recording) the craft reached the bound at 25 m/s^2 of climb
    // acceleration, the vertical command's own slew (20 m/s^3) then needed 1.2 s to take that
    // back, and the climb overshot the bound by 70 % - the braking the bound was made to avoid.
    double launch_climb_accel_ = 0.0;
    // launch.lateral_rate_max (2026-12-18): slew cap on the LATERAL tilt reference
    // while the observer is in its launch quarantine (rad/s; 0 = the common governor alone).
    // The camera sits near the thrust axis, so a roll swings its azimuth about degree for
    // degree while the target is high, and the tracker's box lags that image motion: the
    // lagging bearing rate feeds the quarantine law, which rolls harder (AirSim 2026-12-17,
    // hand-held launches: roll rates of +-100 deg/s, the balloon 30-50 deg off the boresight,
    // against +-12 deg/s and under 3 deg on the slow orbit). Bounding the lateral reference's
    // rate bounds the camera's.
    double launch_lateral_rate_max_ = 0.0;
    // launch.yaw_rate_max (2026-12-18): the heading channel's rate budget while the
    // observer is in its launch quarantine (rad/s, on the body's yaw axis as max_yaw_rate is; 0 =
    // max_yaw_rate, and no roll compensation). With it on, the heading channel also turns
    // against the camera azimuth rate the tilt channel's own rotation imparts (the camera axis is
    // known from the gimbal pose): the thrust axis may then roll at the lateral cap without
    // dragging the balloon off the boresight. In the hand-held launches of AirSim 2026-12-17
    // (max_yaw_rate 0.15) the heading ran at its limit from the first second and the balloon
    // still left the image when the craft rolled faster than about 12 deg/s.
    double launch_yaw_rate_max_ = 0.0;
    // launch.los_rate_tau (2026-12-18): an EMA of that time constant on the measured
    // LOS rate that feeds the quarantine law (s; 0 = none). The course's bearing rate changes
    // over seconds; what the tracker's lagging box adds under the pitch-over's image motion
    // changes over tenths (0.3-2 rad/s swings in the hand-held launches of AirSim 2026-12-17).
    double launch_los_rate_tau_ = 0.0;
    double launch_lr_ema_ = 0.0;        // that EMA's state
    double last_launch_lr_t_ = -1.0;
    bool   has_last_launch_lr_ = false;
    bool   was_launch_rate_filtered_ = false;   // the last tick ran inside that window
    // the boost ended with the lateral cap on: the lateral reference continues from the attitude
    // the craft is in at that moment (one tick)
    bool   lateral_ref_from_launch_ = false;
    // Field-of-regard limit for a pitch-only gimbal with a body-relative MISSION window
    // (bridge: gimbal.pitch_mission_max). On the window's lower bound the camera holds a
    // direction only gimbal_window_min_ above the body nose, so once the nose rises to within
    // that angle of the target the camera is dragged up with it and the target leaves the
    // bottom of the image while the tracker still reports a valid LOS (AirSim 2026-11-25:
    // four engagements lost at 18-52 m with the joint pinned at its 20 deg bound).
    // 0 disables the limit.
    double gimbal_window_min_ = 0.0;                  // rad, camera-to-nose angle at the lower window bound
    double gimbal_window_keep_frac_ = 0.5;            // fraction of the vertical half-FOV kept clear below the boresight
    // Axial push along the sight line (2026-12-25). Off: a_fwd is horizontal, along the LOS's
    // azimuth. Toward a target above, a horizontal push turns the velocity vector away from a
    // climbing collision course; the elevation law restores it only through the LOS rate it
    // measures, so the craft sags below the course while it gathers speed and climbs late.
    // At 20 m/s of closure that ended 0.6-1.9 m low (AirSim, hover handover at 22 deg of LOS
    // elevation), and the only cure in the profile was to slow the axial closure to the climb
    // the craft realises (arrival_axial_margin), which against a receding target brought the
    // craft to a stand-off. On: a positive a_fwd (a push) is split over the LOS direction -
    // a_fwd*cos(los_el) along its azimuth and a_fwd*sin(los_el) upward, the latter added to a_z
    // and added to a_z before its slew, under the elevation law and in the launch quarantine
    // alike; a brake stays the horizontal command it was (up the sight line it would be a
    // descent) - so accelerating toward
    // an elevated target also builds the climb rate the course needs (v_z = v_h*tan(los_el) from
    // rest), the approach is the straight climb from below that the launch geometry starts
    // with (the sight line keeps its elevation instead of steepening over a craft that sags), and
    // the elevation law has no axial disturbance to fight: with the horizontal push its steady
    // answer to a_fwd was a_el = a_fwd*sin(los_el), a brake along the sight line. The thrust
    // axis then sits atan(g*cos(los_el)/(a_fwd + g*sin(los_el))) above the sight line - about
    // 32 deg at 6.8 m/s^2 and 37 deg, 38 at 4 m/s^2 - so the closer the pointing is wanted, the
    // harder the craft has to keep accelerating. Only while the target is above (los_el > 0):
    // toward a target below the push stays horizontal and the elevation law descends onto it.
    // In the launch quarantine the standing-start and ground launch climb bounds hold the
    // cascade on the line's own climb rate (their margins are not applied: they exist to let
    // the climb lead a horizontal push), so the hand-over to the elevation law finds the craft
    // on the line.
    bool axial_along_los_ = false;
    // The axial law's speed floor as one level (controller.axial_speed_floor_frac; 0 = the
    // scene-adaptive three the law picks: 0.88, 0.82, 0.8). Below the floor the push is
    // K_fwd*((1-frac)*v_des_eff - deadband): with the three that is 12-20 percent of the demand,
    // which in a 60-80 m engagement from rest leaves the craft 17-19 m/s of horizontal speed at
    // the target whatever the demand (AirSim, 2026-12-25). With the push along the sight line
    // (axial_along_los_) a harder push costs nothing in the vertical plane and points the thrust
    // axis at the target; above the floor the law is as before (K_fwd*(v_des_eff - v)).
    double axial_speed_floor_frac_ = 0.0;
    // Aero drag along the body up axis, fed forward into the thrust magnitude (node parameter
    // controller.axis_drag_coeff in (m/s^2)/(m/s)^2; 0 = none). The drag along that axis is
    // quadratic in the craft's own speed component along it (in AirSim: the propeller discs),
    // and the accelerometer reports the specific force net of it, so the acceleration the laws
    // ask for is not what the craft gets: the axial law's push balances the drag at a speed
    // well below its demand while most of the plant's thrust is unused. The thrust command adds
    // coeff x v_up x |v_up| - v_up is the ownship velocity along the measured body up axis - so
    // the commanded acceleration is delivered up to the plant's full thrust. The coefficient is
    // the plant's own: the simulator's follows from its drag model (the mission script writes it),
    // the vehicle's is computed from its geometry as a lower bound (the profile's). The drag along
    // the body's other axes is left to the feedback loops (a tenth of the axis coefficient in AirSim).
    double axis_drag_coeff_ = 0.0;
    // Heading-rate limit (rad/s), 0 = only max_body_rate_. The pitch-only camera yaws with the
    // body, so the heading channel's P-law turns a bearing error into an image sweep the
    // tracker must follow; beyond what it can follow the box lags or freezes, the measured
    // bearing stops converging and the loop runs away (AirSim 2026-11-25: 2 of 30 flights, a
    // 2-5 deg bearing error at activation grew into a 38-46 deg boresight swing and 57-61
    // deg of bank; the 24 hits never exceeded 8 deg/s of yaw command).
    double max_yaw_rate_ = 0.0;
    // Camera-azimuth hold once the observer is active (2026-12-29): the launch quarantine's roll
    // compensation for the rest of a mission. The camera sits on a pitch joint, so the body
    // carries its azimuth: the tilt channel's own rotation - a bank, a pitch-over with bank on -
    // swings the camera azimuth at s = lambda_dot_c(omega_tilt) (cameraAzimuthRate above), the
    // tracker's box lags that image motion, and the lagging bearing reaches the observer as a
    // false LOS rate (AirSim 2026-12-17, 10 m at 6 m/s: 0.5-2 rad/s against a truth under 0.2;
    // bank reversals at 180-300 deg/s). In the user scenario of 2026-12-29 the camera stayed
    // within 3 deg of the balloon through the quarantine while the heading swung at 48 deg/s, and
    // was 10-28 deg off in azimuth from the first tick after, where the compensation ends: the
    // lateral manoeuvre keeps dragging the camera azimuth back at about 1 rad/s while the heading
    // loop sits on its 0.15 rad/s rail.
    // The hold turns the body against s, within its own budget, by two rotations.
    //  - About the THRUST AXIS (yaw_hold_twist_frac of the swing, first): it never moves the
    //    thrust axis. The camera follows it at g = lambda_dot_c(b3) = cos(eps) / cos(eps - theta)
    //    at zero bank (eps the camera's elevation above the nose) - 0.45-0.92 over the acceptance
    //    flight of 2026-12-29, 0 and of changing sign with the camera on the axis - so the rate is
    //    s / g, Tikhonov-regularised in g (g0 = 0.25) so that it goes to nothing where the camera
    //    nears the axis; it rolls the image at k x (b3 . c).
    //  - About the WORLD VERTICAL (what is left): 1:1 on the camera azimuth at any attitude short
    //    of the zenith, the elevation unchanged - but it turns the thrust vector's azimuth 1:1 as
    //    well, so with the camera near the thrust axis it holds the camera by holding the thrust
    //    vector, and the lateral law pays (AirSim 2026-12-29, 8 interleaved pairs on the
    //    acceptance geometry: the camera 0.7 deg closer, the pre-strike miss 0.20 m wider,
    //    p = 0.05). Its budget is (1 - frac) x budget, and it only acts while it can cancel: in
    //    full up to the budget, letting a larger swing go linearly to nothing at three times it.
    //    A hard clamp fought the swing it could not cancel and made it worse (the camera 24 deg
    //    off against 12.5 in the terminal phase, the miss 0.70-0.98 m against 0.55).
    // With the fraction 1 the whole hold is the thrust-axis rotation and the thrust axis is left
    // alone; with 0 it is the quarantine's form with the let-go.
    double yaw_hold_rate_max_ = 0.0;    // rad/s, the hold's budget (the thrust-axis rate's clamp; the world-vertical rate's before the fraction); 0 = off
    double yaw_hold_twist_frac_ = 0.0;  // 0..1, the share of the swing put on the rotation about the thrust axis; the world-vertical part's budget is (1 - this) x budget
    // Slew cap on the LATERAL tilt reference once the observer is active (rad/s; 0 = max_att_rate
    // alone): launch.lateral_rate_max for the rest of the mission. At zero bank the camera azimuth
    // swings at tan(camera elevation) x the lateral slew, so bounding the reference's rate bounds
    // the image motion the tracker has to follow; the forward reference keeps the common governor.
    // Not flyable at 0.5 rad/s in the turning geometries (the closed-loop bench: the 10 m orbit at
    // 6 m/s 40 m short with the camera 52-158 deg off) - it takes the bank reversal the terminal
    // phase needs; inert in the acceptance geometry.
    double lateral_rate_max_ = 0.0;
    // Diagnostics of the last compute_control() call (published by the node).
    struct LastDebug {
        double a_fwd = 0.0;         // m/s^2, axial command after the caps and the jerk limit
        double v_des_eff = 0.0;     // m/s, speed demand after every cap
        double tilt_fwd_raw = 0.0;  // rad, forward tilt before the FOV / window clamps
        double tilt_fwd = 0.0;      // rad, final attitude reference (after EMA and slew)
        double tilt_left = 0.0;     // rad, the lateral tilt reference after the same (toward the boresight's left)
        double for_excess = 0.0;    // rad, measured target below the gimbal-window keep zone (0 = inside)
        double launch_lr = 0.0;     // rad/s, the quarantine law's LOS rate after launch.los_rate_tau
        double a_lat = 0.0;         // m/s^2, lateral command along e_perp_xy before the thrust-vector caps
        double a_along = 0.0;       // m/s^2, the elevation command's along-LOS part (LesoInput.el_along_los)
        double a_z = 0.0;           // m/s^2, vertical command after the slew and the FOV override, before the boost
        double a_z_final = 0.0;     // m/s^2, the vertical command the thrust is built from (after the boost)
        // The camera-azimuth hold (controller.yaw_hold_rate_max) and the lateral slew cap of the tick
        double yaw_hold_swing = 0.0;   // rad/s, the camera azimuth rate the tilt channel's rotation imparts (NaN when the hold cannot act)
        double yaw_hold_sens = 0.0;    // the camera azimuth's sensitivity to a rotation about the thrust axis, rad/s per rad/s
        double yaw_hold_twist = 0.0;   // rad/s, the hold's part about the thrust axis (after the fade)
        double yaw_hold_world = 0.0;   // rad/s, the hold's part about the world vertical (after the fade)
        double yaw_hold_fade = 0.0;    // the zenith fade of the hold (0 when it is off)
        double lateral_rate = 0.0;     // rad/s, the lateral reference's slew cap in force on the tick
    };
    LastDebug last_debug_;
    // Terminal authority (maneuvering-target tracking): relax the roll clamp inside terminal_tilt_range_.
    // max_tilt_terminal_rad_ is ALSO the bank used by the turn-radius speed cap in that band, so raising
    // it both permits tighter turns AND raises the close-range speed cap (win-win for terminal maneuverability).
    double max_tilt_terminal_rad_ = 45.0 * M_PI / 180.0;  // roll clamp + cap tilt inside terminal_tilt_range_
    double terminal_tilt_range_ = 15.0;  // m, below this range phi_cmd and the speed cap use max_tilt_terminal_rad_
    // Axial-only range EMA: isolates the turn-radius speed cap from a jumping range; the cap is
    // its one reader. r_norm elsewhere (the laws, dz) stays unsmoothed. The EMA lags a closing range (over-estimates it), so the cap allows slightly
    // more speed; controller.range_smooth_tc, 0 = off.
    double r_norm_smooth_tc_ = 0.0;    // s, 0 = off (passthrough)
    double r_norm_ema_ = 0.0;
    double last_rn_ema_t_ = -1.0;
    bool   has_rn_ema_ = false;
    // Geometric APN: recover the target lateral accel from TRUE-PN geometry + IMU:
    // a_t_perp = range*ydot + 2*lambda_dot*v_range + a_own_perp, where ydot = d(lambda_dot)/dt.
    // The bearing-rate law's optional lead (K_apn). Its EMAs also feed the axial law's
    // scene-adaptive speed floor (|atp_ema_|), which is not optional.
    double K_apn_ = 0.8;
    double K_apn_min_at_ = 0.5;        // m/s^2, gate on |a_t_perp_geom|
    // APN range gate: a_t_perp = r*ydot + ... scales the LOS-acceleration NOISE by r, so at
    // long range (80-90 m standoff) a converging monocular estimate injects spurious lateral
    // accel and banks the vehicle early (observed: camera boresight error to 80 deg within
    // 3 s of launch, mission camera-guard abort). APN is a TERMINAL lead term — apply it only
    // inside this radius where the lead matters and the noise is bounded. 0 disables the gate.
    double K_apn_max_range_ = 40.0;    // m
    double ydot_tc_ = 0.8;             // s, EMA time constant on d(lambda_dot)/dt
    double atp_tc_ = 0.6;              // s, EMA time constant on a_t_perp_geom
    double prev_los_rate_ = 0.0;
    double prev_lr_t_ = -1.0;
    bool   has_prev_lr_ = false;
    double ydot_ema_ = 0.0;
    double atp_ema_ = 0.0;
    double aown_perp_ema_ = 0.0;
    double last_los_dt_ = 0.02;   // s, last valid LOS-sample dt (for atp EMA alpha); updated each camera frame

    AdvancedHybridController(double K_att_val, double K_yaw_val, double v_des_val, double max_tilt_deg,
                             double fov_half_v, double fov_half_h, double fov_keep_margin,
                             double axial_jerk_max, bool enable_fov_clamp,
                             double mount_pitch_rad,
                             double max_body_rate,
                             double v_pn_ref, double max_att_rate, double att_ref_tc,
                             double max_tilt_terminal_deg, double terminal_tilt_range)
        : K_att(K_att_val),
          K_yaw(K_yaw_val), v_des(v_des_val), max_tilt_rad(max_tilt_deg * M_PI / 180.0),
          fov_half_v_(fov_half_v), fov_half_h_(fov_half_h), fov_keep_margin_(fov_keep_margin),
          axial_jerk_max_(axial_jerk_max), enable_fov_clamp_(enable_fov_clamp),
          mount_pitch_(mount_pitch_rad),
          max_body_rate_(max_body_rate),
          v_pn_ref_(std::min(v_pn_ref, v_des_val)), max_att_rate_(max_att_rate), att_ref_tc_(att_ref_tc),
          max_tilt_terminal_rad_(max_tilt_terminal_deg * M_PI / 180.0),
          terminal_tilt_range_(terminal_tilt_range) {}

    void reset_dynamic_state() {
        last_axial_accel_ = 0.0;
        last_t_ = -1.0;
        has_last_ = false;
        last_tilt_fwd_ = 0.0;
        last_tilt_left_ = 0.0;
        last_att_t_ = -1.0;
        has_last_att_ = false;
        last_tilt_fwd_f_ = 0.0;
        last_tilt_left_f_ = 0.0;
        last_a_z_ = 0.0;
        last_az_t_ = -1.0;
        has_last_az_ = false;
        a_el_limited_ = 0.0;
        last_a_el_t_ = -1.0;
        has_last_a_el_ = false;
        el_cos_ = 1.0;
        el_sin_last_ = 0.0;
        along_pitch_ok_ = true;
        prev_los_rate_ = 0.0;
        prev_lr_t_ = -1.0;
        has_prev_lr_ = false;
        ydot_ema_ = 0.0;
        atp_ema_ = 0.0;
        aown_perp_ema_ = 0.0;
        last_los_dt_ = 0.02;
        r_norm_ema_ = 0.0;
        last_rn_ema_t_ = -1.0;
        has_rn_ema_ = false;
        launch_pending_ = false;
        launch_active_ = false;
        launch_att_captured_ = false;
        launch_R_ = Eigen::Matrix3d::Identity();
        launch_z_ = Eigen::Vector3d::UnitZ();
        launch_axis_speed_ = 0.0;
        launch_stalled_ = false;
        launch_release_since_t_ = -1.0;
        launch_axis_accel_ = std::numeric_limits<double>::quiet_NaN();
        launch_axis_accel_lo_ = std::numeric_limits<double>::quiet_NaN();
        launch_axis_accel_hi_ = std::numeric_limits<double>::quiet_NaN();
        launch_released_ = false;
        ground_launch_ = false;
        standing_start_ = false;
        lateral_ref_from_launch_ = false;
        launch_lr_ema_ = 0.0;
        last_launch_lr_t_ = -1.0;
        has_last_launch_lr_ = false;
        was_launch_rate_filtered_ = false;
    }
    void set_a_z_slew(double v) { a_z_slew_ = (v > 0.0) ? v : 1e9; }  // <=0 disables the slew limit
    void set_launch_boost(double thrust_g, double exit_speed, double max_duration) {
        if (!std::isfinite(thrust_g) || thrust_g <= 0.0 ||
            !std::isfinite(exit_speed) || exit_speed <= 0.0 ||
            !std::isfinite(max_duration) || max_duration <= 0.0)
            throw std::invalid_argument("invalid ground-launch boost parameters");
        launch_thrust_g_ = thrust_g;
        launch_exit_speed_ = exit_speed;
        launch_max_duration_ = max_duration;
    }
    // The latch release, from the accelerometer (m/s^2 along the body up axis over g cos(tilt);
    // 0 disables it, the fallback exit then ends the boost) and how long it must be seen (s).
    void set_launch_release(double accel, double debounce) {
        if (!std::isfinite(accel) || accel < 0.0 || !std::isfinite(debounce) || debounce < 0.0)
            throw std::invalid_argument("invalid ground-launch release parameters");
        launch_release_accel_ = accel;
        launch_release_debounce_ = debounce;
    }
    bool launch_boost_active() const { return launch_active_; }
    // the boost is armed for this mission (waiting for its first tick, or running)
    bool launch_armed() const { return launch_pending_ || launch_active_; }
    // the boost ended on the accelerometer: the craft is off the latch (cleared with the other launch state)
    bool launch_released() const { return launch_released_; }
    // the last body-axis acceleration the boost saw (m/s^2; NaN without an accelerometer reading)
    double launch_axis_accel() const { return launch_axis_accel_; }
    // the body-axis acceleration's range over the ticks the latch held (m/s^2; NaN = no reading yet)
    double launch_axis_accel_lo() const { return launch_axis_accel_lo_; }
    double launch_axis_accel_hi() const { return launch_axis_accel_hi_; }
    // the boost ran out of time (max_duration) with nothing showing the latch open: most likely the
    // thrust is not above what the latch needs, or the release threshold above what the craft
    // accelerates at; stays until the next launch
    bool launch_stalled() const { return launch_stalled_; }
    double launch_axis_speed() const { return launch_axis_speed_; }
    void begin_ground_launch() {
        launch_pending_ = true; launch_active_ = false; launch_att_captured_ = false; launch_stalled_ = false;
        launch_release_since_t_ = -1.0; launch_released_ = false; launch_axis_accel_ = std::numeric_limits<double>::quiet_NaN();
        launch_axis_accel_lo_ = std::numeric_limits<double>::quiet_NaN(); launch_axis_accel_hi_ = std::numeric_limits<double>::quiet_NaN();
        ground_launch_ = true;
        standing_start_ = false;
    }
    // A standing start that is not a ground launch: the craft is airborne and at rest when the
    // mission triggers (a handover from an RC takeoff; the node's controller.standing_start).
    // Nothing of the boost - the craft is already flying, the guidance owns it from its first
    // tick - but the mission has a ground launch's first seconds: the target's lateral motion
    // against a craft that has yet to build speed. Latches the from-rest laws: the lateral
    // ones (the quarantine law, controller.ground_launch_pn; the observer's
    // azimuth floors come from the node passing the same verdict to LesoStack::reset) and the
    // climb bound that is the standing start's alone (standing_start_climb_margin_, 2026-12-17).
    void begin_standing_start() {
        launch_pending_ = false; launch_active_ = false; launch_att_captured_ = false; launch_stalled_ = false;
        launch_release_since_t_ = -1.0; launch_released_ = false;
        ground_launch_ = true;
        standing_start_ = true;
    }
    // true once a ground launch has been started for this mission (cleared with the other launch state)
    bool ground_launch() const { return ground_launch_; }
    // true for a standing start (begin_standing_start; cleared with the other launch state)
    bool standing_start() const { return standing_start_; }
    void set_ground_launch_pn(bool on) { ground_launch_pn_ = on; }
    // A standing start's climb bound (see compute_control section B): the collision course's climb
    // rate times this margin. Finite and nonnegative; 0 switches the bound off.
    void set_standing_start_climb_margin(double v) {
        if (!std::isfinite(v) || v < 0.0)
            throw std::invalid_argument("standing-start climb margin must be finite and nonnegative");
        standing_start_climb_margin_ = v;
    }
    // A ground launch's climb bound (see launch_climb_margin_): finite and nonnegative; 0 off.
    void set_launch_climb_margin(double v) {
        if (!std::isfinite(v) || v < 0.0)
            throw std::invalid_argument("launch climb margin must be finite and nonnegative");
        launch_climb_margin_ = v;
    }
    // The lateral tilt reference's slew cap in the launch quarantine (rad/s); 0 = the common governor alone.
    void set_launch_lateral_rate_max(double v) {
        if (!std::isfinite(v) || v < 0.0)
            throw std::invalid_argument("launch lateral rate must be finite and nonnegative");
        launch_lateral_rate_max_ = v;
    }
    // The vertical acceleration's clamp while the launch climb bound is in force (m/s^2); 0 = a_z_limit.
    void set_launch_climb_accel(double v) {
        if (!std::isfinite(v) || v < 0.0)
            throw std::invalid_argument("launch climb acceleration must be finite and nonnegative");
        launch_climb_accel_ = v;
    }
    // The EMA time constant on the quarantine law's LOS rate (s); 0 = none.
    void set_launch_los_rate_tau(double v) {
        if (!std::isfinite(v) || v < 0.0)
            throw std::invalid_argument("launch LOS rate time constant must be finite and nonnegative");
        launch_los_rate_tau_ = v;
    }
    // The heading channel's rate budget in the launch quarantine (rad/s); 0 = max_yaw_rate alone.
    void set_launch_yaw_rate_max(double v) {
        if (!std::isfinite(v) || v < 0.0)
            throw std::invalid_argument("launch yaw rate must be finite and nonnegative");
        launch_yaw_rate_max_ = v;
    }
    // The camera-azimuth hold's budget once the observer is active (rad/s, on the world-vertical
    // rate as set_launch_yaw_rate_max is); 0 = off, the law as before.
    void set_yaw_hold_rate_max(double v) {
        if (!std::isfinite(v) || v < 0.0)
            throw std::invalid_argument("yaw hold rate must be finite and nonnegative");
        yaw_hold_rate_max_ = v;
    }
    // The share of the hold put on a rotation about the thrust axis first (0..1, clamped).
    void set_yaw_hold_twist_frac(double v) {
        if (!std::isfinite(v))
            throw std::invalid_argument("yaw hold twist fraction must be finite");
        yaw_hold_twist_frac_ = clamp(v, 0.0, 1.0);
    }
    // The lateral tilt reference's slew cap once the observer is active (rad/s); 0 = max_att_rate alone.
    void set_lateral_rate_max(double v) {
        if (!std::isfinite(v) || v < 0.0)
            throw std::invalid_argument("lateral rate must be finite and nonnegative");
        lateral_rate_max_ = v;
    }
    void set_g(double g_val) { g = g_val; }
    void set_gimbal(bool has_gimbal) {
        has_gimbal_ = has_gimbal;
    }
    // Vertical-cascade tuning (cascaded velocity-limited altitude track). Independent so the
    // operator can set the climb/sink RATE (m/s, the cap — calibrate to the airframe's real
    // capability so the commanded rate is achievable) and the RESPONSIVENESS (K_dz 1/s, closure
    // tau = 1/K) separately for climb vs descent.
    void set_vertical_climb(double v_climb, double v_descent, double K_dz_up, double K_dz_dn) {
        v_climb_   = std::max(0.5, v_climb);
        v_descent_ = std::max(0.5, v_descent);
        K_dz_up_   = std::max(0.1, K_dz_up);
        K_dz_dn_   = std::max(0.1, K_dz_dn);
    }
    // Terminal arrival-margin law: inside `range`, demand |v_z| >= margin * |dz| / t_go
    // (t_go = range / closing speed) so the vertical error is removed by arrival instead of
    // asymptotically at K_dz. margin <= 0 disables.
    void set_terminal_arrival(double margin, double range) {
        if (!std::isfinite(margin) || margin < 0 || !std::isfinite(range) || range < 0)
            throw std::invalid_argument("invalid terminal arrival parameters");
        terminal_arrival_margin_ = margin;
        terminal_arrival_range_  = range;
    }
    void set_vertical_floor_el_deg(double degrees)
    {
        if (!std::isfinite(degrees) || degrees < 0.0 || degrees > 90.0)
            throw std::invalid_argument("vertical floor elevation must be finite in [0, 90] deg");
        vertical_floor_el_deg_ = degrees;
    }
    // Vertical-reachability axial cap of the arrival laws: `margin` scales the realized climb rate
    // in the cap (0 switches the cap off), `floor` is the closing speed it never goes below.
    void set_arrival_axial_cap(double margin, double floor) {
        if (!std::isfinite(margin) || margin < 0 || !std::isfinite(floor) || floor < 0)
            throw std::invalid_argument("invalid arrival axial cap parameters");
        arrival_axial_margin_ = margin;
        arrival_axial_floor_  = floor;
    }
    // Guidance tuning (operator-facing): axial gain, vertical tracking gain + accel limit.
    void set_guidance_tuning(double K_fwd, double K_az, double a_z_limit) {
        K_fwd_           = std::max(0.1, K_fwd);
        K_az_            = std::max(0.1, K_az);
        a_z_limit_       = std::max(1.0, a_z_limit);
    }
    // Axial-only range EMA time constant. <=0 disables (passthrough r_norm).
    void set_range_smooth_tc(double tc) { r_norm_smooth_tc_ = std::max(0.0, tc); }
    void set_apn_gain(double gain, double max_range) {
        if (!std::isfinite(gain) || gain < 0 || !std::isfinite(max_range) || max_range < 0)
            throw std::invalid_argument("controller.K_apn must be finite and nonnegative");
        K_apn_ = gain;
        K_apn_max_range_ = max_range;
    }
    void set_vertical_braking(double deceleration, double delay) {
        if (!std::isfinite(deceleration) || deceleration < 0 ||
            !std::isfinite(delay) || delay < 0)
            throw std::invalid_argument("invalid vertical braking parameters");
        vertical_brake_accel_ = deceleration;
        vertical_brake_delay_ = delay;
    }
    // The terminal speed floor (m/s) and the LOS rate (rad/s) below which it engages
    // (guidance_limits.h, terminal_speed_floor_cap). Each finite and nonnegative.
    void set_terminal_speed_floor(double floor, double los_rate_threshold) {
        if (!std::isfinite(floor) || floor < 0 ||
            !std::isfinite(los_rate_threshold) || los_rate_threshold < 0)
            throw std::invalid_argument("invalid terminal speed floor parameters");
        terminal_speed_floor_ = floor;
        terminal_speed_los_rate_threshold_ = los_rate_threshold;
    }
    // The speed laws on the scale-free range (see the members): the image-speed cap per metre of
    // range and its floor, the quarantine speed ceiling and the terminal floor's range gate. Each
    // finite and nonnegative.
    void set_scale_free_speed_laws(double visual_speed_slope, double visual_speed_floor,
                                   double quarantine_speed_ceiling, double terminal_speed_range) {
        if (!std::isfinite(visual_speed_slope) || visual_speed_slope < 0 ||
            !std::isfinite(visual_speed_floor) || visual_speed_floor < 0 ||
            !std::isfinite(quarantine_speed_ceiling) || quarantine_speed_ceiling < 0 ||
            !std::isfinite(terminal_speed_range) || terminal_speed_range < 0)
            throw std::invalid_argument("invalid scale-free speed law parameters");
        visual_speed_slope_ = visual_speed_slope;
        visual_speed_floor_ = visual_speed_floor;
        quarantine_speed_ceiling_ = quarantine_speed_ceiling;
        terminal_speed_range_ = terminal_speed_range;
    }
    // Turn-radius cap factor: clamped to [0.3, 1.0] (1.0 = physics limit; <1 brakes sooner). The cap is
    // the maneuverability-based speed reducer (see compute_control). Out-of-range is WARNed at the
    // call site so a stale yaml "3.0 = disabled" is not silently swallowed.
    void set_turn_radius_cap_factor(double v) { turn_radius_cap_factor_ = clamp(v, 0.3, 1.0); }
    void set_axial_deadband(double v) { axial_deadband_ = std::max(0.0, v); }
    void set_lateral_tilt_attenuation(double start_deg, double end_deg) {
        a_lat_tilt_start_ = std::max(0.0, start_deg) * M_PI / 180.0;
        a_lat_tilt_end_ = std::max(a_lat_tilt_start_ + 1e-3, end_deg) * M_PI / 180.0;
    }
    void set_lateral_bank_attenuation(double start_deg, double end_deg) {
        a_lat_bank_start_ = std::max(0.0, start_deg) * M_PI / 180.0;
        a_lat_bank_end_ = std::max(a_lat_bank_start_ + 1e-3, end_deg) * M_PI / 180.0;
    }
    // Pitch-only gimbal MISSION window: window_min_deg = 90 - gimbal.pitch_mission_max (the
    // camera-to-nose angle at the lower bound). keep_frac of the vertical half-FOV is kept
    // clear between the target and the bottom of the image.
    void set_max_yaw_rate(double rad_s) { max_yaw_rate_ = std::max(0.0, rad_s); }
    void set_gimbal_window(double window_min_deg, double keep_frac) {
        gimbal_window_min_ = std::max(0.0, window_min_deg) * M_PI / 180.0;
        gimbal_window_keep_frac_ = clamp(keep_frac, 0.05, 1.0);
    }
    // The axial push along the three-dimensional sight line (node parameter
    // controller.axial_along_los): a_fwd is directed along the LOS, not along its horizontal
    // projection, while the target is above the craft. See the member.
    void set_axial_along_los(bool on) { axial_along_los_ = on; }
    // One level for the axial law's speed floor in place of its scene-adaptive three (node
    // parameter controller.axial_speed_floor_frac; 0 or non-finite = the three). See the member.
    void set_axial_speed_floor_frac(double frac) {
        axial_speed_floor_frac_ = (std::isfinite(frac) && frac > 0.0) ? clamp(frac, 0.3, 0.95) : 0.0;
    }
    // The thrust-axis drag feed-forward (node parameter controller.axis_drag_coeff; 0, negative
    // or non-finite = none). See the member.
    void set_axis_drag_coeff(double coeff) {
        axis_drag_coeff_ = (std::isfinite(coeff) && coeff > 0.0) ? coeff : 0.0;
    }

    // The control law of one tick (odometry-free). Inputs:
    //   R_b2n        : measured body->world attitude (rotation matrix). The attitude interface is
    //                  quaternion/two-channel - no Euler extraction, valid through +-90 deg of
    //                  body pitch (bench rig operating point / missile-mode dives), where the
    //                  former (roll, pitch, yaw) Euler interface was singular.
    //   az_bore      : measured camera boresight azimuth in the world frame (rad; from the gimbal
    //                  pose when available - non-singular heading reference at any body pitch).
    //   los_az_err   : bearing error relative to the boresight, wrap(az_los - az_bore) (rad).
    //   r_est        : the target's RELATIVE position in the world frame - the scale-free one
    //                  (LesoInput: the measured line of sight at the scale-free range)
    //   los_el       : target elevation in world frame (rad, 0 = level, negative = below)
    //   t            : mission-relative time (s)
    //   v_fwd_body   : closing speed proxy (positive = approaching); NOT odom: the node's is
    //                  the ownship speed along the boresight azimuth (controller.use_imu_axial_speed)
    //                  or the observer's ownship closing speed
    //   v_z          : ownship vertical speed (IMU strapdown, the node's)
    //   los_rate     : EMA-smoothed measured bearing rate (lambda_dot): the bearing-rate law's input
    //   a_own_world  : ownship world accel over the last camera window (IMU preintegration)
    //   boresight_el_meas: the camera boresight's world elevation (NaN = no gimbal pose)
    //   leso         : the observer's output (LesoInput)
    //   v_own_world  : ownship velocity in the world frame (IMU strapdown, zero at the mission
    //                  start): the launch boost's FALLBACK exit is exit_speed along the launch
    //                  axis (left at zero, the climb rate v_z alone ends it); the from-rest
    //                  form of the bearing-rate law takes its closing speed from it; the
    //                  thrust-axis drag feed-forward its component along the body up axis
    //   f_axis_up    : the accelerometer's specific force along the body up axis (m/s^2, bias
    //                  removed; NaN = no reading). Only the launch boost reads it: minus g cos(tilt)
    //                  it is the craft's acceleration along its axis, zero on the latch.
    std::vector<double> compute_control(const Eigen::Matrix3d& R_b2n, double az_bore, double los_az_err,
                                        const Eigen::Vector3d& r_est, double los_el, double t,
                                        double v_fwd_body = 0.0,
                                        double v_z = 0.0,
                                        double los_rate = 0.0,
                                        const Eigen::Vector3d& a_own_world = Eigen::Vector3d::Zero(),
                                        double boresight_el_meas = std::numeric_limits<double>::quiet_NaN(),
                                        const LesoInput& leso = LesoInput(),
                                        const Eigen::Vector3d& v_own_world = Eigen::Vector3d::Zero(),
                                        double f_axis_up = std::numeric_limits<double>::quiet_NaN()) {
        if (launch_pending_) {   // latch the mission-relative time base on the first control tick
            launch_pending_ = false;
            launch_active_ = true;
            launch_start_t_ = t;
            launch_release_since_t_ = -1.0;
        }
        const double az_los = wrapAngle(az_bore + los_az_err);
        // sin(pitch) is the roll->boresight-azimuth coupling factor (a roll of phi at nose-down
        // pitch theta swings the boresight azimuth by ~sin(theta)*phi): 0 at level (roll is pure
        // image roll), ~1 at the 90 deg dive. Used by the lateral attenuation and the
        // thrust-azimuth budget below. R(2,0) is the world-z component of the body forward axis
        // (negative when nose-down), so sin(pitch) = -R(2,0) with nose-down positive.
        const double sin_pitch = clamp(-R_b2n(2, 0), -1.0, 1.0);
        // Lateral-authority tilt attenuation: banking costs pointing increasingly with nose-down
        // pitch (the single-axis pitch gimbal cannot compensate roll). In free flight PN
        // self-extinguishes (ownship translation converges the bearing) before deep pitch, so
        // this is dormant in the validated <=68 deg envelope; on a translation-locked bench the
        // bearing rate NEVER decays and full lateral authority destabilizes pointing.
        const double att_lat = clamp((std::sin(a_lat_tilt_end_) - sin_pitch) /
                                      std::max(std::sin(a_lat_tilt_end_) - std::sin(a_lat_tilt_start_), 1e-6),
                                      0.0, 1.0);
        // Bank-keyed lateral taper: |R_b2n(2,1)| is the world-z (up) component of the body
        // lateral axis = sin(bank)*cos(pitch) for a ZYX attitude — a pitch-insensitive bank
        // measure read straight off the rotation matrix (no Euler extraction, valid through
        // +-90 deg of body pitch). See a_lat_bank_start_ for why lateral authority must
        // vanish with bank on a single-axis-gimbal seeker.
        const double bank_lat_sin = clamp(std::abs(R_b2n(2, 1)), 0.0, 1.0);
        const double att_bank = clamp((std::sin(a_lat_bank_end_) - bank_lat_sin) /
                                      std::max(std::sin(a_lat_bank_end_) - std::sin(a_lat_bank_start_), 1e-6),
                                      0.0, 1.0);
        const double r_norm = r_est.norm();
        // What the relative vector is: a SCALE-FREE one. Direction = the measured line of
        // sight, magnitude = the scale-free range - the ownship closing speed over the optical
        // expansion (own closing speed x time-to-go) - no target width, no estimator state, no
        // pixel gate with a geometric meaning (LesoInput::range_valid). range_known: a
        // scale-free range is in hand and the range-keyed laws may read the magnitude; r_gate is
        // what they compare against - infinite while none is, so every one of them is inert, as
        // for a target far beyond it. The bearing-rate law's target-acceleration reconstruction
        // needs a range too: without one its range term is left out (the sentinel there would
        // poison its memory for the whole flight).
        // The node forms the range inside the observer's step, so it is in hand only once the
        // observer is active: the bearing-rate law (the observer's `else`) always runs with
        // r_gate infinite, where its navigation schedule sat at kQuarantineN and its close-range
        // lateral attenuation (both of the former IMM-UKF range) were constants.
        const bool range_known = leso.range_valid;
        const double r_gate = range_known ? r_norm : std::numeric_limits<double>::infinity();
        // Axial-only range EMA: isolates the turn-radius speed cap from a jumping range; the cap is
        // its one reader. r_norm elsewhere (the laws, dz) stays unsmoothed. The EMA lags a closing
        // range (over-estimates it), so the cap allows slightly more speed; controller.range_smooth_tc,
        // 0 = off. While the range is unknown nothing is smoothed: the next known tick seeds it.
        // Smooth it ONLY for the turn-radius cap (the EMA's one reader). Lag is conservative on closing.
        double r_norm_axial = r_norm;
        if (range_known && r_norm_smooth_tc_ > 1e-6) {
            if (has_rn_ema_ && t > last_rn_ema_t_ && (t - last_rn_ema_t_) < 1.0) {
                const double dt_rn = t - last_rn_ema_t_;
                const double a_rn = clamp(dt_rn / r_norm_smooth_tc_, 0.0, 1.0);
                r_norm_ema_ += a_rn * (r_norm - r_norm_ema_);
                r_norm_axial = r_norm_ema_;
            } else {
                r_norm_ema_ = r_norm;
                has_rn_ema_ = true;
            }
        } else if (!range_known) {
            has_rn_ema_ = false;
        }
        last_rn_ema_t_ = t;

        // ---- (A) Bearing-only lateral guidance -------------------------------------------
        // Lateral direction in world horizontal plane: perpendicular to LOS projected to xy.
        Eigen::Vector2d e_los_xy(r_est(0), r_est(1));
        if (e_los_xy.norm() < 1e-3) e_los_xy << 1.0, 0.0;
        e_los_xy.normalize();
        Eigen::Vector2d e_perp_xy(-e_los_xy(1), e_los_xy(0));  // 90 deg CCW = +e_az
        // A mission that began from rest (launcher, hand, hover), with the from-rest lateral law
        // switched on; while the observer is still in its launch quarantine it is also the
        // window of the launch's three pointing settings: the quarantine law's form is the same,
        // the lateral tilt reference's slew (launch.lateral_rate_max) and the heading
        // channel's budget and roll compensation (launch.yaw_rate_max).
        const bool from_rest_pn = ground_launch_ && ground_launch_pn_ &&
                                  v_own_world.allFinite() && e_los_xy.allFinite();
        // ...and a ground launch's own (a standing start keeps its former launch: its hover
        // handover has flown on it and is not touched by the launch's settings).
        const bool launch_quarantine = from_rest_pn && !leso.active && !standing_start_;
        Eigen::Vector2d a_lat_world = Eigen::Vector2d::Zero();
        if (leso.active) {
            // The lateral law is the (already-guarded, signed) az-channel command along +e_az;
            // only the shared authority attenuations apply here (bank taper, pitch-keyed tilt
            // taper). The observer's channels carry the lead (x3): nothing of the bearing-rate
            // law below is added to it - PN and the geometric APN reconstruct the same quantity,
            // running both double-counts the lead.
            a_lat_world = (att_lat * att_bank * leso.a_az) * e_perp_xy;
        } else {
        // The bearing-rate law: while the observer has no output - the ticks before its first
        // frame, and a from-rest mission's launch quarantine. (Until 2026-12-28 also the whole
        // lateral law of the imm_ukf backend, on its estimator's range.)
        // LOS rate from the measured bearing ONLY (clean, no 1/r blowup).
        double lambda_dot = los_rate;
        // In a ground launch's quarantine the measured rate may be low-passed first
        // (launch.los_rate_tau), on that window alone: afterwards the observer's
        // azimuth channel runs on its own estimate. The whole law reads the filtered
        // rate there - the geometric APN below, not only the PN term. Should the law run unfiltered
        // after a filtered tick (its setting gone, a non-finite rate), the APN's derivative restarts.
        const bool launch_rate_filtered = launch_quarantine && launch_los_rate_tau_ > 1e-6 &&
                                          std::isfinite(los_rate);
        if (launch_rate_filtered) {
            if (has_last_launch_lr_ && t > last_launch_lr_t_ && (t - last_launch_lr_t_) < 1.0) {
                const double a_lr = clamp((t - last_launch_lr_t_) / launch_los_rate_tau_, 0.0, 1.0);
                launch_lr_ema_ += a_lr * (los_rate - launch_lr_ema_);
            } else {
                launch_lr_ema_ = los_rate;     // the first tick, or after a gap: no step
            }
            lambda_dot = launch_lr_ema_;
        }
        const double rate_for_law = lambda_dot;
        if (was_launch_rate_filtered_ && !launch_rate_filtered)
            has_prev_lr_ = false;
        was_launch_rate_filtered_ = launch_rate_filtered;
        has_last_launch_lr_ = true;
        last_launch_lr_t_ = t;
        last_debug_.launch_lr = launch_lr_ema_;
        // Deadband: a steady bearing (<0.02 rad/s) yields ZERO lateral lead. Stops residual bearing
        // noise around zero from sign-flipping a_lat.
        if (std::abs(lambda_dot) < 0.02) {
            lambda_dot = 0.0;
        }
        const double omega_los_mag = std::min(std::abs(lambda_dot), 1.0);
        // Ground launch while the observer is still in its launch quarantine
        // (controller.ground_launch_pn). The airborne law's two schedules (kQuarantineN, v_pn_ref)
        // were tuned for a tray launch with an early pitch-over, which closes at only ~8 m/s for
        // its first 4 s. A craft held on its launch attitude until it is free has the target's
        // lateral motion against it from its first free tick: with the former schedules the
        // cross-track error of a 3 m/s orbit kept growing until t+3.6 s (5.9 m; this law
        // under-commands, and the observer's azimuth authority then ramps up from 15 %) and was
        // worked off late and fast (3.6 m/s of lateral velocity at t+5.2 s); with the observer's
        // navigation constant unscheduled and the craft's own closing speed as the PN speed
        // (floored at v_pn_ref: the strapdown speed is exact) it stops growing at t+2.4 s (4.3 m).
        // AirSim 2026-12-03, latch-only boost, orbit 10 m at 3 m/s, all hits: pre-strike miss
        // 0.02-0.31 m (median 0.12, 7 flights) with them, 0.26-0.46 m (median 0.33, 4 flights)
        // without. (First tried against the former boost's 5.1 s engagements: 1.3 m misses to
        // 1.0 m, no hits.)
        // The same law runs for a standing start off a hover (controller.standing_start, 2026-12-07):
        // a target crossing at full speed while the craft is still building speed is that ground
        // launch's first seconds without its tray.
        const bool launch_pn = from_rest_pn;
        const double vc_h = launch_pn ? std::max(0.0, v_own_world.head<2>().dot(e_los_xy)) : 0.0;
            // The navigation constant (no scale-free range is in hand here, see r_gate): the
            // former schedule's far-range value, kQuarantineN. A from-rest mission takes the
            // observer azimuth channel's constant instead (LesoInput::pn_n), so the lateral gain
            // does not step at the quarantine's end.
            double N_eff = kQuarantineN;
            const double v_pn = launch_pn ? std::min(v_des, std::max(v_pn_ref_, vc_h))
                                          : std::min(v_des, v_pn_ref_);
            if (launch_pn) {
                N_eff = (leso.pn_n > 0.0) ? leso.pn_n : N_eff;
            }
            double a_lat_mag = N_eff * v_pn * omega_los_mag;
            // (Until 2026-12-28 a close-range lateral attenuation over [terminal_brake_range,
            // lateral_decay_start] scaled this toward a floor - keyed on the IMM-UKF's range, and
            // with no range in hand an identity.)
            a_lat_mag *= att_lat * att_bank;
            const double turn_sign = (lambda_dot >= 0.0) ? 1.0 : -1.0;
            a_lat_world = turn_sign * a_lat_mag * e_perp_xy;
            // Geometric APN: classic PN lags a turning target. Recover the target lateral accel from
            // TRUE-PN geometry + IMU: a_t_perp = range*ydot + 2*lambda_dot*v_range + a_own_perp.
            // EMA a_own_perp with the SAME tc as ydot so the ownship component cancels for a
            // static/CV target; EMA a_t_perp_geom so pixel-noise spikes average toward 0.
            // (An optional lead: controller.K_apn under its range gate controller.K_apn_max_range,
            // which no scale-free range opens while this law runs - 0 switches the gate off.)
        if (has_prev_lr_ && t > prev_lr_t_) {
            const double dt_lr = t - prev_lr_t_;
            if (dt_lr > 1e-3 && dt_lr < 1.0) {
                const double ydot_raw = (rate_for_law - prev_los_rate_) / dt_lr;
                const double a_ydot = clamp(dt_lr / ydot_tc_, 0.0, 1.0);
                ydot_ema_ += a_ydot * (ydot_raw - ydot_ema_);
                const double a_ao = clamp(dt_lr / ydot_tc_, 0.0, 1.0);
                const double a_own_perp = a_own_world.head<2>().dot(e_perp_xy);
                aown_perp_ema_ += a_ao * (a_own_perp - aown_perp_ema_);
                last_los_dt_ = dt_lr;
            }
        }
        prev_los_rate_ = rate_for_law;
        prev_lr_t_ = t;
        has_prev_lr_ = true;
        // the range x d(LOS rate)/dt term needs a range: the scale-free one while there is one,
        // none while there is not (r_gate then also keeps the APN gate shut)
        const double a_t_perp_geom = (range_known ? r_norm : 0.0) * ydot_ema_ + 2.0 * rate_for_law * v_fwd_body + aown_perp_ema_;
        {
            const double a_atp = clamp(last_los_dt_ / atp_tc_, 0.0, 1.0);
            atp_ema_ += a_atp * (a_t_perp_geom - atp_ema_);
        }
        if (K_apn_max_range_ <= 0.0 || r_gate < K_apn_max_range_) {
            if (std::abs(a_t_perp_geom) > K_apn_min_at_) {
                a_lat_world += K_apn_ * att_lat * att_bank * a_t_perp_geom * e_perp_xy;
            }
        }
        }  // !leso.active (the bearing-rate lateral law)

        last_debug_.a_lat = a_lat_world.dot(e_perp_xy);

        // ---- (A) Axial guidance: cruise ceiling with maneuverability and visual proximity caps ----
        double v_des_eff = v_des;
        // Turn-radius maneuverability cap: v ≤ factor·sqrt(g·tan(tilt)·r). Uses the range-appropriate
        // bank (terminal tilt inside terminal_tilt_range) so the raised terminal bank translates into
        // sustained close-range speed AND tighter turns.
        const double tilt_for_cap = (r_norm_axial < terminal_tilt_range_) ? max_tilt_terminal_rad_ : max_tilt_rad;
        // tan() is negative past 90 deg of tilt (sqrt of a negative): clamp the cap tilt into the
        // valid turn-radius domain — past 90 deg of bank the "turn radius" concept has already
        // conceded all maneuverability anyway.
        const double tilt_for_cap_valid = std::min(tilt_for_cap, 89.0 * M_PI / 180.0);
        if (range_known) {
            v_des_eff = std::min(v_des_eff, turn_radius_cap_factor_ * std::sqrt(g * std::tan(tilt_for_cap_valid) * r_norm_axial));
        } else if (quarantine_speed_ceiling_ > 0.0) {
            // The launch phase (the observer's quarantine, or a range not yet formed): the box's
            // growth does not follow the launch acceleration there, so
            // nothing is measured and the caps wait for a range. Meanwhile the closing speed is
            // held at the launch speed ceiling: about what the caps allow at the range the
            // standard scenarios start at, never faster toward a target of unknown distance.
            v_des_eff = std::min(v_des_eff, quarantine_speed_ceiling_);
        }
        // The image-size speed cap per metre of range, on the scale-free range: slope x R over
        // its floor (controller.visual_speed_slope, controller.visual_speed_floor).
        if (range_known && visual_speed_slope_ > 0.0) {
            v_des_eff = std::min(v_des_eff, std::max(visual_speed_floor_, visual_speed_slope_ * r_norm));
        }
        // Once the target is large and the measured LOS is stable, preserve a useful terminal
        // closing speed. This is driven by current observations and is therefore shared by
        // stationary and moving-target missions. A large LOS rate keeps the maneuverability cap.
        // "Large" is the scale-free range inside controller.terminal_speed_range (a pixel
        // threshold would move with the target's width).
        v_des_eff = terminal_speed_floor_cap(v_des, v_des_eff, terminal_speed_floor_,
                                             range_known && terminal_speed_range_ > 0.0 && r_norm <= terminal_speed_range_,
                                             los_rate, terminal_speed_los_rate_threshold_);
        // Vertical-reachability axial cap — the dual of the terminal arrival law in section (B).
        // The arrival law DEMANDS the climb that nulls dz by arrival, but when the realized
        // vertical rate cannot follow (thrust shared with 14-17 m/s of axial drag leaves
        // ~1.5-3 m/s of vertical-rate tracking lag), the demand alone still passes ~1-2 m low.
        // Inside the arrival envelope, ALSO slow the axial closure to what the REALIZED
        // vertical rate can match, so both channels converge dz/r_xy onto the arrival
        // geometry instead of the axial channel outrunning the vertical one. Floored at a
        // maneuvering closure (target lateral motion), dies out as dz -> 0, and never engages
        // outside the envelope (launch dash, mid-course) or when the height error is small.
        if (arrival_axial_margin_ > 0.0 && terminal_arrival_margin_ > 0.0 && terminal_arrival_range_ > 0.0 &&
            r_gate < terminal_arrival_range_ && std::abs(r_est(2)) > 0.5) {
            const double r_xy_arr = r_est.head<2>().norm();
            if (r_xy_arr > 0.5) {
                // margin 1.15 with the envelope at 35 m: the early engagement manages the
                // closure down to ~10 m/s before the terminal, so 1.15 no longer lets a
                // 15-17 m/s far-side dash outrun the climb (that failure was with the
                // envelope at 20 m); 1.0 starved the endgame closure and left ~0.85 m of
                // horizontal shortfall at the pass.
                const double v_axial_cap = axial_speed_for_arrival(
                    std::max(std::abs(v_z), 2.0), r_xy_arr, r_est(2), arrival_axial_margin_);
                v_des_eff = std::max(std::min(v_des_eff, v_axial_cap), arrival_axial_floor_);
            }
        }
        // v_fwd_body (= v_closing from v_rel) is under-observable along-LOS until scale converges;
        // a low v_closing inflates a_fwd -> ownship over-accelerates ON-AXIS, starving lateral PN
        // lead. Scene-adaptive 3-level floor: turning target (|atp_ema| large) -> 0.88 (don't blast
        // through a circle); laterally-moving target (v_perp > 1) -> 0.82; static/slow -> 0.8.
        // Braking (v_closing above the floor) passes through unchanged.
        // The launch quarantine (the observer not yet active) runs at the turning-target level:
        // that is what the reconstruction selects in every recorded dash with a range in hand
        // (0.883 on 100 % of the ticks of 26 flights), and without one its range x d(LOS
        // rate)/dt term is missing.
        const bool launch_floor = !leso.active;
        const double v_perp = range_known ? std::abs(r_norm * los_rate) : 0.0;
        const double v_floor_frac = (launch_floor || std::abs(atp_ema_) > 0.5) ? 0.88 : ((v_perp > 1.0) ? 0.82 : 0.8);
        // controller.axial_speed_floor_frac: the profile's one level in place of the three above
        const double v_floor_frac_used = axial_speed_floor_frac_ > 0.0 ? axial_speed_floor_frac_ : v_floor_frac;
        const double v_fwd_for_afwd = std::max(v_fwd_body, v_floor_frac_used * v_des_eff);
        // Axial deadband: coast (a_fwd=0) within ±axial_deadband_ of v_des_eff. Kills the pitch
        // oscillation from closing-speed noise — the interceptor
        // cruises at v_des±deadband (all plenty for a kinetic-energy intercept) instead of chasing
        // every noise sample. Outside the band K_fwd applies, shifted by the deadband (no step).
        const double v_error = v_des_eff - v_fwd_for_afwd;
        double a_fwd;
        if (std::abs(v_error) <= axial_deadband_) {
            a_fwd = 0.0;
        } else {
            a_fwd = K_fwd_ * (v_error - std::copysign(axial_deadband_, v_error));
        }
        if (leso.active && leso.sft_active) {
            // SFT: the tau law REPLACES the r_est-keyed axial stack — W never
            // enters the endgame axial channel
            a_fwd = leso.a_R_tau;
        }
        if (has_last_ && t > last_t_) {
            const double dt = t - last_t_;
            if (dt > 0.0 && dt < 1.0) {
                a_fwd = clamp(a_fwd, last_axial_accel_ - axial_jerk_max_ * dt,
                              last_axial_accel_ + axial_jerk_max_ * dt);
            }
        }
        last_axial_accel_ = a_fwd;
        last_t_ = t;
        has_last_ = true;
        last_debug_.a_fwd = a_fwd;
        last_debug_.v_des_eff = v_des_eff;
        // axial_along_los_: the push along the sight line (see the member). The horizontal part
        // rides with the lateral and elevation parts below; the upward part joins a_z before its
        // slew (section B).
        // Only a PUSH is turned up the sight line. A brake (a_fwd < 0) stays the horizontal one it
        // was: turned up the sight line it would be a descent, past the steep-shot climb floor and
        // every protection that keeps the thrust upright. A non-finite command is not split either.
        const bool axial_along = axial_along_los_ && std::isfinite(los_el) && los_el > 0.0;
        const bool push_along = axial_along && a_fwd > 0.0;
        const double a_fwd_up = push_along ? a_fwd * std::sin(los_el) : 0.0;
        Eigen::Vector2d a_fwd_world =
            (a_fwd * (push_along ? std::max(std::cos(los_el), 0.0) : 1.0)) * e_los_xy;

        // ---- (B) Decoupled vertical: cascaded velocity-limited altitude track ------------
        const double dz_target = r_est(2);
        // Command a vertical SPEED toward the target altitude (capped), then accelerate to track it.
        // (1) the cap prevents runaway dive/overshoot; (2) cap saturation makes a biased monocular
        // dz (wrong target width) NOT inflate the descent — robust to wrong_w. Damping rides on the
        // IMU own vertical velocity. v_climb/v_descent (m/s, max commanded climb/sink rate) and
        // K_dz_up/dn (1/s, responsiveness; closure tau = 1/K) are INDEPENDENT config params
        // (set_vertical_climb). CLIMB uses a higher gain than DESCENT so an upper-FOV target does not
        // asymptotically stall ~1 m short, while a below-FOV target still brakes without over-dive.
        // Set v_climb/v_descent to the airframe's real climb/sink capability so the commanded rate
        // is achievable (else lag -> stall).
        // K_az (vertical-speed tracking gain) and a_z_limit (vertical accel clamp) are config-driven
        // members (set_guidance_tuning); see the controller params in the yaml.
        double v_z_desired;
        if (dz_target > 0.0) {
            v_z_desired = clamp(dz_target * K_dz_up_, 0.0, v_climb_);
        } else {
            v_z_desired = clamp(dz_target * K_dz_dn_, -v_descent_, 0.0);
        }
        if (range_known && visual_speed_slope_ > 0.0) {
            // Axial image braking must also slow the climb, or the vehicle reaches the
            // target altitude early and passes above it while still closing horizontally.
            // KEY (2026-11-20): anchor the ratio to the MEASURED ownship closing
            // when the LESO provides it — keying on v_des_eff caps vz for a
            // commanded 11 m/s while the REAL closure runs ~21, so dz lags and
            // the interceptor overflies by 2-3.5 m (every AirSim miss).
            const double v_ratio_anchor = (leso.active && leso.vc_own > 1.0)
                ? leso.vc_own : v_des_eff;
            const double closure_limit = vertical_closure_speed_limit(
                v_ratio_anchor, r_est.head<2>().norm(), dz_target);
            v_z_desired = clamp(v_z_desired, -closure_limit, closure_limit);
        }
        // A standing start's climb is bounded by the horizontal closure it is REALISING - a
        // from-rest law under the same switch as the lateral one (controller.ground_launch_pn),
        // sized by controller.standing_start_climb_margin. The cascade above asks for the
        // v_climb cap from its first tick whatever the craft's own speed is, and its closure
        // limit stands on the DEMANDED speed while the observer is silent. A hovering craft
        // 46.7 m below its balloon (AirSim 2026-12-17, orbit 20 m at 5 m/s, 92.6 m away) climbed
        // at the 20 m/s cap while it was still gathering horizontal speed and stood 21-31 m
        // above the straight collision course 3 s after the trigger - a climb that cannot be
        // taken back in under 2 s (a level craft decelerates it by g at most). With the
        // horizontal closure building slowly (controller.turn_radius_cap_factor 0.5) 8 of 12
        // such handovers hit, against 11 of 12 with the factor at 0.8 (one 1.6 m below the
        // balloon after crossing 7.5 m above it). The bound is margin x (own horizontal speed
        // along the sight line) x |dz| / horizontal range, the collision course's own climb
        // rate: level and gathering speed first, then climbing. In AirSim it does not lift the
        // hit rate (4 of 4 engaged against 5 of 5 without, in one batch: the misses were a
        // tracker flap and the swings after the climb) and the craft stays a few metres BELOW
        // the course, arriving in a steep final climb - the profile's comment has the measured
        // geometry. It binds the cascade's own demand; the terminal arrival law and the
        // field-of-view override still sit above it, the latch lives as long as the launch
        // state (a later dropout of the elevation law runs the cascade bounded: its closure
        // limit on vc_own is then usually tighter), it is never applied without the craft's
        // own velocity, and 0 leaves the cascade as it was. A launch from a launcher is not
        // affected (standing_start_ is cleared there).
        if (standing_start_ && ground_launch_pn_ && standing_start_climb_margin_ > 0.0 && dz_target != 0.0 &&
            v_own_world.allFinite()) {
            const double r_xy_start = r_est.head<2>().norm();
            if (std::isfinite(r_xy_start) && r_xy_start > 1.0) {
                const double v_xy_los = v_own_world.head<2>().dot(e_los_xy);
                const double course_climb = std::max(v_xy_los, 0.0) * std::abs(dz_target) / r_xy_start;
                // with the axial push along the sight line the craft is already climbing on the
                // line: its own climb rate, no lead (see axial_along_los_)
                const double bound = (axial_along ? 1.0 : standing_start_climb_margin_) * course_climb;
                v_z_desired = clamp(v_z_desired, -bound, bound);
            }
        }
        // A ground launch's climb (launch.climb_margin): the standing start's bound,
        // for a craft that leaves a launcher or a hand. Latched like the standing start's - it
        // lasts as long as the launch state, so a later dropout of the elevation law runs the
        // cascade bounded too - and read by the cascade only while the observer is held or
        // dropped (with vertical PN on, the cascade is not flown). For a craft that leaves a launcher or
        // a hand - the cascade above asks for the v_climb cap from its first tick whatever the
        // craft's own speed, and its closure limit stands on the DEMANDED speed. A hand-held
        // launch (AirSim 2026-12-17, balloon 45 deg up 70 m away) climbed at 17-18 m/s on
        // 10 m/s of horizontal speed, twice to three times its collision course's climb rate, and
        // had to brake from the quarantine's second second: 0.2-5 m/s^2 of thrust for 1.4 s
        // across the observer's take-over, with a lateral command of 4-12 m/s^2 of which the
        // craft realised a third to a half. With the bound the climb follows the horizontal
        // speed the craft is realising: level and gathering speed first, then climbing, and the
        // elevation law takes over from a trajectory it has nothing to undo. Same terms as the
        // standing start's (which keeps its own margin), same place in the stack (the terminal
        // arrival law and the field-of-view override still sit above it), 0 leaves the cascade
        // as it was. The acceleration cap rides on the same latch.
        const bool launch_climb_bound = !standing_start_ && ground_launch_ && ground_launch_pn_ &&
                                         launch_climb_margin_ > 0.0;
        if (launch_climb_bound && dz_target != 0.0 && v_own_world.allFinite()) {
            const double r_xy_launch = r_est.head<2>().norm();
            if (std::isfinite(r_xy_launch) && r_xy_launch > 1.0) {
                const double v_xy_los_l = v_own_world.head<2>().dot(e_los_xy);
                const double course_climb_l = std::max(v_xy_los_l, 0.0) * std::abs(dz_target) / r_xy_launch;
                // as the standing start's: no lead with the axial push along the sight line
                const double bound_l = (axial_along ? 1.0 : launch_climb_margin_) * course_climb_l;
                v_z_desired = clamp(v_z_desired, -bound_l, bound_l);
            }
        }
        // Terminal arrival margin: the two laws above converge the climb gently ONTO the
        // simultaneous-arrival profile — the proportional term shrinks with the residual error
        // and the profile cap carries no margin for the vertical tracking lag (K_az, a_z_limit,
        // thrust shared with the axial channel). A target engaged from below is therefore
        // arrived at with roughly the vertical error it had a couple of loop time-constants out
        // (observed in AirSim: a systematic ~1 m low pass at 12 m/s closure). Inside the
        // terminal envelope DEMAND at least margin x dz/t_go so the residual is removed by
        // arrival; margin > 1 leaves headroom for the tracking lag. Bounded by v_climb/v_descent
        // here and by a_z_limit downstream. Gated on measured closure, and on the range window
        // where the monocular estimate is reliable.
        if (terminal_arrival_margin_ > 0.0 && terminal_arrival_range_ > 0.0 &&
            r_gate < terminal_arrival_range_ && v_fwd_body > 1.0) {
            const double v_z_arrival = terminal_arrival_vertical_speed(
                dz_target, r_norm, v_fwd_body, terminal_arrival_margin_);
            if (dz_target > 0.0)
                v_z_desired = clamp(std::max(v_z_desired, v_z_arrival), 0.0, v_climb_);
            else if (dz_target < 0.0)
                v_z_desired = clamp(std::min(v_z_desired, v_z_arrival), -v_descent_, 0.0);
        }
        if (vertical_brake_accel_ > 0) {
            const double speed_limit = braking_speed_limit(std::abs(dz_target),
                                                           vertical_brake_accel_, vertical_brake_delay_);
            v_z_desired = clamp(v_z_desired, -speed_limit, speed_limit);
        }
        // NaN quarantine (vertical channel): a non-finite vertical demand (e.g. a NaN r_est
        // frame makes braking_speed_limit -> NaN, and clamp(NaN, lo, hi) returns HIGH) would
        // silently rail the vertical accel to the full-climb side for one tick; the slew state
        // below then walks it back over seconds at a_z_slew_. Hold the last finite command
        // instead (0 before the first tick).
        // LESO elevation PN as the vertical law (see LesoInput.vertical_pn). The
        // cascade above still runs so its state stays warm for the hand-back.
        const bool vertical_pn = leso.active && leso.vertical_pn &&
                                 std::isfinite(leso.a_el) && std::isfinite(leso.lam_el);
        // The elevation command the vertical part and the along-LOS part are both built from
        // (LesoInput::el_along_los). With the flag the SCALAR a_el is rate-limited ONCE, at
        // a_z_slew_ / max(cos(lam_el), 0.5): up to 60 deg of LOS elevation the vertical part
        // a_el*cos(lam_el) then changes exactly as fast as its own slew below allowed before the
        // flag (above 60 deg it is slower: 13.7 m/s^3 at 70 deg, 6.9 at 80 deg), and the
        // along-LOS part is derived from the same limited value, so the two halves of a_el cannot
        // point different ways. The along-LOS part itself then moves at a_z_slew_*tan(lam_el)
        // (17-35 m/s^3 over 40-60 deg): the axial jerk limit that bounds a_fwd does not bound it,
        // the attitude governor does (2 rad/s, never exceeded in replay).
        // The limit matters at the end of an engagement: a_el reverses by 10-25 m/s^2 within
        // 0.2-0.3 s before and after the pass. While the elevation law is dropped (a rejected
        // frame, vision stale) the command RAMPS TO 0 at the same rate - a single dropped frame
        // moves it a_z_slew_ * 33 ms / cos(el) - so the along-LOS part does not step off while
        // a_z is held by its slew over that tick (adversarial review, 2026-12-16).
        // The steep-shot climb floor (see the member): while the target is above and the sight
        // line is steep enough, the elevation channel's descent commands are clamped to zero -
        // the vertical law keeps whatever climb it has instead of following the sight line's
        // rate down. Applied to the channel's command before the rate limit, so the vertical
        // and the along-LOS halves still move together below.
        double a_el_channel = leso.a_el;
        if (vertical_pn && vertical_floor_el_deg_ > 0.0 && a_el_channel < 0.0 &&
            dz_target > 0.0 && leso.lam_el >= vertical_floor_el_deg_ * M_PI / 180.0) {
            a_el_channel = 0.0;
        }
        double a_el_used = a_el_channel;
        if (leso.el_along_los) {
            if (vertical_pn) {
                el_cos_ = std::max(std::cos(leso.lam_el), 0.5);
                el_sin_last_ = std::sin(leso.lam_el);
            }
            const double a_el_target = vertical_pn ? a_el_channel : 0.0;
            a_el_used = a_el_target;
            if (has_last_a_el_ && t > last_a_el_t_) {
                const double dt_el = t - last_a_el_t_;
                if (dt_el > 0.0 && dt_el < 1.0) {
                    const double rate = a_z_slew_ / el_cos_;
                    a_el_used = clamp(a_el_target, a_el_limited_ - rate * dt_el,
                                      a_el_limited_ + rate * dt_el);
                }
            }
            a_el_limited_ = a_el_used;
            last_a_el_t_ = t;
            has_last_a_el_ = true;
        } else {
            a_el_limited_ = 0.0;
            last_a_el_t_ = -1.0;
            has_last_a_el_ = false;
            el_cos_ = 1.0;
            el_sin_last_ = 0.0;
        }
        double a_z;
        if (vertical_pn) {
            a_z = clamp(a_el_used * std::cos(leso.lam_el), -a_z_limit_, a_z_limit_);
            // No climb-rate term here: one on the line's climb rate for the craft's own speed
            // (K_az x (v_h x dz/r_xy - v_z)) was flown on 2026-12-25 and took the lead out of the
            // elevation law - it turns the velocity onto the CURRENT sight line, pure pursuit in
            // the vertical plane - and the pre-strike miss grew with the target's speed (12
            // flights: the acceptance median 0.06 -> 0.27 m against a 2.5 m/s orbit, one steep
            // flight 0.41 -> 0.76 m against 5 m/s). What the plant does not deliver upward is
            // left to the elevation law.
        } else {
        const double a_z_raw = K_az_ * (v_z_desired - v_z);
        a_z = std::isfinite(a_z_raw) ? clamp(a_z_raw, -a_z_limit_, a_z_limit_)
                                     : (has_last_az_ ? last_a_z_ : 0.0);
        // ...and while a ground launch's climb bound is in force, at no more than
        // launch.climb_accel: the craft approaches the bound instead of running into it
        if (launch_climb_bound && launch_climb_accel_ > 0.0)
            a_z = clamp(a_z, -launch_climb_accel_, launch_climb_accel_);
        // LESO elevation channel: enters as a BOUNDED additive vertical term,
        // ramped in inside the terminal band only (at co-altitude el->0 its
        // vertical part ->0; unblended mid-course use would double-count the
        // climb objective against the cascaded altitude track above).
        if (leso.active && terminal_tilt_range_ > 1e-3 && r_gate < terminal_tilt_range_) {
            const double el_ramp = clamp((terminal_tilt_range_ - r_norm) / terminal_tilt_range_, 0.0, 1.0);
            a_z = clamp(a_z + el_ramp * clamp(leso.a_el * std::cos(los_el),
                                              -leso.el_term_max, leso.el_term_max),
                        -a_z_limit_, a_z_limit_);
        }
        }
        // The push's upward half (push_along): on both paths, before the slew, so that the whole
        // vertical command is one rate-limited quantity. On the cascade path the P-law then
        // absorbs it against the line's climb rate: without it a hard push (a 16 m/s^2 horizontal
        // command against the launch climb bound's 10 m/s^2) outran the climb in the launch
        // quarantine and the craft arrived 1 m low (AirSim, 2026-12-25, 2 flights).
        if (push_along) {
            a_z = clamp(a_z + a_fwd_up, -a_z_limit_, a_z_limit_);
        }
        // Slew limit |da_z/dt|: the z-estimate can jump O(10 m) in one cycle; ramp a_z instead of
        // stepping it (which would pitch the body over).
        if (has_last_az_ && t > last_az_t_) {
            const double dt_az = t - last_az_t_;
            if (dt_az > 0.0 && dt_az < 1.0) {
                a_z = clamp(a_z, last_a_z_ - a_z_slew_ * dt_az,
                            last_a_z_ + a_z_slew_ * dt_az);
            }
        }
        last_a_z_ = a_z;
        last_az_t_ = t;
        has_last_az_ = true;

        // ---- (B) Total horizontal acceleration (lateral + forward) ----------------------
        Eigen::Vector2d a_h_world = a_lat_world + a_fwd_world;
        if (leso.el_along_los) {
            // The elevation command's horizontal part, along the LOS (LesoInput::el_along_los):
            // -a_el*sin(lam_el) from the same limited a_el the vertical part is built from, so the
            // two realise a_el along e_el, bounded by LesoInput::a_el_max.
            // Delivery is bounded by the camera's field-of-regard clamp below (tf >= gimbal_window_min
            // - keep - los_el): a nose-up brake asks for a tilt the camera window may not allow.
            // With a_el 14 it is clipped below 34 / 47 / 57 deg of LOS elevation on the sim camera
            // (keep 13 deg) and below 45 / 57 / 66 deg on the real 51 deg lens (keep 8.6 deg) for
            // a_fwd -3 / -6 / -9 m/s^2 (+2..+5 deg for a_el 18). While clipped the delivered brake is
            // (a_z+g)*tan(gimbal_window_min - keep - los_el) in magnitude - 62-97 % of the request
            // with a_fwd -5.9 - and the camera sits on its window bound with the target `keep`
            // below the boresight.
            // Nose-down gate (hysteresis 0.75 / 0.70 of sin_pitch, the same 0.75 the budget below
            // engages at): in the deep-pitch regime the thrust-azimuth budget rotates a BACKWARD
            // horizontal command to within its cone of the LOS azimuth, which would turn this brake
            // into forward acceleration and leak ~2 m/s^2 into the lateral channel (the
            // pre-existing clamp, a new trigger - review 2026-12-16). There a backward part is
            // withheld (the flag-off law returns for it); forward parts are not rotated and pass.
            // The transition is a step of at most a_el_max*|sin(lam_el)|. Reachability: sin_pitch is
            // the forward-tilt measure, so the regime itself occurs in ordinary flight (up to 0.9
            // during the mid-course acceleration of the 20 m @ 5 m/s geometry at the yaml's speed
            // cap), but there the along-LOS part is a forward push (a_el < 0 after the climb
            // overshoot), which passes; a backward part in that regime was not seen in 83 flights.
            if (sin_pitch > 0.75) {
                along_pitch_ok_ = false;
            } else if (sin_pitch < 0.70) {
                along_pitch_ok_ = true;
            }
            const double a_bound = std::abs(leso.a_el_max);
            // (the live sin(lam_el) while the elevation law is valid, the last valid one while the
            // command ramps out after it is dropped: lam_el may be non-finite then)
            const double sin_el = vertical_pn ? std::sin(leso.lam_el) : el_sin_last_;
            const double a_along_full = clamp(-a_el_used * sin_el, -a_bound, a_bound);
            const double a_along = (a_along_full >= 0.0 || along_pitch_ok_) ? a_along_full : 0.0;
            a_h_world += a_along * e_los_xy;
            last_debug_.a_along = a_along;
        } else {
            along_pitch_ok_ = true;
            last_debug_.a_along = 0.0;
        }

        // ---- (C) Thrust-vector construction (quaternion / two-channel) -------------------
        // The desired attitude is built from the world-frame specific-force direction
        // d = [a_h, a_z+g] directly: body Z aligns with d, and the tilt is expressed in the
        // BORESIGHT-azimuth frame (tilt_fwd, tilt_left) — the exact former theta_cmd / -phi_cmd
        // at low tilt, still well-defined to +-180 deg. This replaces the Euler theta/phi
        // clamps + Euler P-laws, whose representation singularity at pitch +-90 deg and no-wrap
        // P-laws made the >65 deg regime (bench rig operating point, missile-mode dives)
        // unusable.
        const bool target_behind = std::abs(los_az_err) > (M_PI / 2.0);
        Eigen::Vector3d d(a_h_world(0), a_h_world(1), a_z + g);
        // Tilt cap (flight envelope): cap the tilt of d from vertical, preserving the tilt
        // azimuth; valid beyond 90 deg (cap > 90 lets the thrust axis pass horizontal for
        // missile-mode dives). Terminal range relaxes the cap (the old max_tilt_terminal roll
        // relaxation).
        const double tilt_cap = (r_gate < terminal_tilt_range_) ? max_tilt_terminal_rad_ : max_tilt_rad;
        const double a_h_mag = a_h_world.norm();
        // Horizontal acceleration after the azimuth-budget clamp below: when that clamp has
        // replaced d's horizontal part, the tilt cap below takes the capped direction from here.
        Eigen::Vector2d a_h_eff = a_h_world;
        if (a_h_mag > 1e-9) {
            const double tilt_raw = std::atan2(a_h_mag, d(2));
            // Thrust-azimuth pointing budget: a thrust-azimuth deviation delta from the LOS
            // swings the boresight azimuth by ~sin(pitch)*delta (the roll coupling above), so
            // the affordable deviation is the remaining keep-in-frame margin over that coupling.
            // At level pitch sin->0 and the budget is unbounded (flight banking untouched); at
            // the 90 deg dive the boresight ~ the thrust axis and the budget collapses onto the
            // LOS — exactly where pointing must be authoritative (bench: the bearing rate never
            // self-extinguishes, and a wandering thrust azimuth walks the target out of frame).
            const double az_ah = std::atan2(a_h_world(1), a_h_world(0));
            const double d_az = wrapAngle(az_ah - az_los);
            // Engage only in the deep-pitch regime (sin_pitch > 0.75, ~49 deg nose-down): with
            // the two-channel decomposition a STEADY bank does not rotate the camera plane (the
            // tilt channel's rotation is in-plane below the degeneracy), so the boresight cost of
            // a bank is transient only — clamping at moderate pitch just starves terminal lateral
            // authority. In the deep-pitch regime the tilt channel's axis rotates toward the
            // vertical and the boresight ~ the thrust axis, where the budget keeps pointing
            // authoritative (bench rig, missile-mode dives).
            const double fov_az_budget = fov_half_h_ * fov_keep_margin_ - std::abs(los_az_err);
            // clamp to [0, pi]: a NEGATIVE budget (error already past the keep-in-frame margin)
            // must PIN the thrust azimuth onto the LOS (d_az_max -> 0), not unbind it — at deep
            // pitch the boresight ~ the thrust axis, and an unbound PN azimuth makes the tilt
            // and heading channels fight over the same DOF (observed: a stuck compromise with
            // ~60 deg pointing error and ~100 deg residual roll on the rig).
            const double d_az_max = (sin_pitch > 0.75)
                ? clamp(fov_az_budget / std::max(sin_pitch, 0.75), 0.0, M_PI) : M_PI;
            if (std::abs(d_az) > d_az_max) {
                const double d_az_c = clamp(d_az, -d_az_max, d_az_max);
                a_h_eff = a_h_mag * Eigen::Vector2d(std::cos(az_los + d_az_c), std::sin(az_los + d_az_c));
                d(0) = a_h_eff(0);
                d(1) = a_h_eff(1);
            }
            if (tilt_raw > tilt_cap) {
                const Eigen::Vector2d s_xy = a_h_eff / a_h_mag;
                d = Eigen::Vector3d(std::sin(tilt_cap) * s_xy(0), std::sin(tilt_cap) * s_xy(1),
                                    std::cos(tilt_cap));
            }
        }
        // Spherical tilt parametrization of the desired thrust direction, in the
        // boresight-azimuth frame: (tilt_mag in [0, pi], tilt_az). Valid over the WHOLE sphere —
        // a (tilt_fwd, tilt_left) tangent parametrization z = z_hat + fwd*tan(tf) + left*tan(tl)
        // silently INVERTS the direction past 90 deg of tilt (tan flips sign), which a >90 deg
        // missile-dive command turned into a full-backward attitude flip.
        const Eigen::Vector2d fwd_h(std::cos(az_bore), std::sin(az_bore));
        const Eigen::Vector2d left_h(-std::sin(az_bore), std::cos(az_bore));
        const Eigen::Vector3d left_h3(-std::sin(az_bore), std::cos(az_bore), 0.0);
        // Rotate d about the horizontal left axis (exact at any tilt) — the pitch-plane clamp
        // operator for the field-of-regard limit and the fixed-mount FOV window.
        // The declared Eigen::Vector3d return type is REQUIRED: an auto-deduced return keeps
        // the lazy expression, which holds const& to the temporary from left_h3.cross(v)
        // destroyed at the end of the return statement — every caller then read a dangling
        // expression (garbage under gcc -O3, NaN under clang), so these clamps never actually
        // clamped before this was materialized.
        auto rotate_about_left = [&left_h3](const Eigen::Vector3d& v, double angle) -> Eigen::Vector3d {
            return v * std::cos(angle) + left_h3.cross(v) * std::sin(angle)
                 + left_h3 * left_h3.dot(v) * (1.0 - std::cos(angle));
        };
        // fwd-plane tilt (the former theta_cmd).
        double tf = std::atan2(d.head<2>().dot(fwd_h), d(2));
        last_debug_.tilt_fwd_raw = tf;
        // No static nose-up cap: controller.gimbal_nose_up_max_deg (35 deg, "the C20S +40 deg
        // up-travel") was an identity-mount figure removed on 2026-12-14. What bounds the
        // nose-up tilt on a tracking gimbal is where the target is in the image - the
        // field-of-regard limit right below - and the bridge's own MISSION window, which is
        // the camera's pitch relative to the body on any mount.

        // Field-of-regard limit (pitch-only gimbal with a body-relative MISSION window). A
        // plain tilt cap is blind to where the target is: with the camera on the window's
        // lower bound the boresight sits gimbal_window_min_ above the nose, i.e. at elevation
        // -tf + window_min, so the target stays inside the vertical keep zone only while
        //     los_el - (-tf + window_min) <= keep   <=>   tf >= window_min - los_el - keep.
        // Axial braking (nose-up) beyond that pushes the target out of the bottom of the image
        // while the tracker still reports a valid LOS. A target high above the horizon makes
        // the bound negative and the limit vanishes.
        double for_excess = 0.0;
        if (has_gimbal_ && enable_fov_clamp_ && !target_behind && gimbal_window_min_ > 0.0) {
            const double keep = fov_half_v_ * gimbal_window_keep_frac_;
            const double tf_lo_window = gimbal_window_min_ - los_el - keep;
            if (tf < tf_lo_window) {
                d = rotate_about_left(d, tf_lo_window - tf);
                tf = tf_lo_window;
            }
            // Diagnostic, independent of the attitude estimate (an attitude bias flies the real
            // nose higher than commanded and this limit cannot see it): how far the target
            // already is below the keep zone of the measured boresight.
            if (std::isfinite(boresight_el_meas)) {
                for_excess = std::max(0.0, (boresight_el_meas - los_el) - keep);
            }
        }
        last_debug_.for_excess = for_excess;

        if (enable_fov_clamp_ && has_gimbal_ && !target_behind) {
            // Semi-strapdown gimbal: the boresight is decoupled from body pitch (the gimbal
            // stabilizes it in the world frame), so a tilt clamp cannot keep the target in the
            // vertical FOV — ALTITUDE can. If the target approaches the bottom edge (los_el well
            // below the boresight), command a descent so the frame re-centers; symmetric for the
            // top edge. Overrides the PD a_z only near the edge (outer 30% of the half-FOV).
            // Affects only the throttle below (the tilt was built from the pre-override a_z).
            const double fov_keep = fov_half_v_ * fov_keep_margin_;
            // Boresight world elevation: prefer the ACTUAL camera orientation measured by the gimbal
            // (q_C_W) — this tracks the true boresight INCLUDING servo lag, so the vertical-FOV clamp
            // reacts to where the camera really points during pitch transients (closer to real HW).
            // With no measurement yet (no /fpv/gimbal msg), assume a level boresight.
            const double boresight_el = std::isfinite(boresight_el_meas)
                ? boresight_el_meas : 0.0;
            const double el_err = los_el - boresight_el;   // negative = target below boresight
            const double edge = 0.7 * fov_keep;
            // A tracking gimbal can put an upper target below its boresight (and vice versa).
            // Do not reverse altitude guidance solely to chase the camera's pointing error.
            if (el_err < -edge && dz_target < 0.0) {
                a_z = std::min(a_z, -8.0 * clamp((-el_err - edge) /
                                                 std::max(fov_keep - edge, 1e-3), 0.0, 1.0));
            } else if (el_err > edge && dz_target > 0.0) {
                a_z = std::max(a_z, 8.0 * clamp((el_err - edge) /
                                                std::max(fov_keep - edge, 1e-3), 0.0, 1.0));
            }
        } else if (enable_fov_clamp_ && !target_behind && r_gate < 15.0) {
            const double fov_hard = fov_half_v_;
            // tf_hi (nose-down): kept conservative (fov_hard - los_el - mount_pitch). The
            // geometrically correct form (mount_pitch + fov_hard - los_el) allows large nose-down
            // and was tested -> aggressive dive on low targets -> image smear -> overshoot.
            const double theta_hi = std::min(max_tilt_rad, fov_hard - los_el - mount_pitch_);
            // tf_lo (nose-up): CORRECT form to keep the target inside the vertical FOV.
            // boresight elev = mount_pitch - theta, so boresight <= los_el + fov_keep =>
            // theta >= mount_pitch - fov_keep - los_el. fov_keep leaves headroom so attitude
            // errors don't re-lose it.
            const double fov_keep_v = fov_half_v_ * fov_keep_margin_;
            const double theta_lo = std::max(-max_tilt_rad, mount_pitch_ - fov_keep_v - los_el);
            const double tf_lo = std::min(theta_lo, theta_hi);
            const double tf_hi2 = std::max(theta_lo, theta_hi);
            if (tf < tf_lo) {
                d = rotate_about_left(d, tf_lo - tf);
                tf = tf_lo;
            } else if (tf > tf_hi2) {
                d = rotate_about_left(d, tf_hi2 - tf);
                tf = tf_hi2;
            }
        }

        // ---- Ground-launch boost ---------------------------------------------------------
        // Runs AFTER the FOV override so it cannot be suppressed: the craft leaves the launcher
        // in the attitude it was mounted in, whatever the guidance asks, until the accelerometer
        // shows it free. From that tick nothing of the boost remains.
        last_debug_.a_z = a_z;
        bool launch_hold = false;
        if (launch_active_) {
            if (!launch_att_captured_ && R_b2n.allFinite()) {   // the launch attitude: where the craft was mounted
                launch_R_ = R_b2n;
                launch_z_ = R_b2n.col(2);
                launch_att_captured_ = true;
            }
            launch_axis_speed_ = v_own_world.allFinite() ? v_own_world.dot(launch_z_) : 0.0;
            const double held_for = t - launch_start_t_;
            // The previous tick's reading belongs to the latch-held set when the boost was still
            // on after it and it did not arm the detector: keep that range for the launch messages.
            if (launch_release_since_t_ < 0.0 && std::isfinite(launch_axis_accel_)) {
                if (!std::isfinite(launch_axis_accel_lo_) || launch_axis_accel_ < launch_axis_accel_lo_)
                    launch_axis_accel_lo_ = launch_axis_accel_;
                if (!std::isfinite(launch_axis_accel_hi_) || launch_axis_accel_ > launch_axis_accel_hi_)
                    launch_axis_accel_hi_ = launch_axis_accel_;
            }
            // The latch release. On the latch the accelerometer reads g cos(tilt) along the body
            // up axis whatever the thrust (the craft does not move); off it, that plus the whole
            // thrust accelerating the craft along its axis. The excess must persist for the
            // debounce, so one vibration spike on the latch is not a release.
            launch_axis_accel_ = std::numeric_limits<double>::quiet_NaN();
            if (launch_release_accel_ > 0.0) {
                if (std::isfinite(f_axis_up) && std::isfinite(R_b2n(2, 2)))
                    launch_axis_accel_ = f_axis_up - g * R_b2n(2, 2);
                if (launch_axis_accel_ > launch_release_accel_) {   // false when there is no reading
                    if (launch_release_since_t_ < 0.0) launch_release_since_t_ = t;
                } else {
                    launch_release_since_t_ = -1.0;
                }
            }
            const bool released = launch_release_since_t_ >= 0.0 &&
                                  (t - launch_release_since_t_) >= launch_release_debounce_;
            const bool timed_out = held_for > launch_max_duration_;
            // the fallback exit: the craft flies at exit_speed, climbing or along the launch axis
            const bool up_to_speed = v_z >= launch_exit_speed_ || launch_axis_speed_ >= launch_exit_speed_;
            if (released || up_to_speed || timed_out) {
                launch_active_ = false;
                launch_released_ = released;
                // with the launch's lateral cap on, the lateral reference continues from the
                // attitude the craft is in (attitude reference section)
                lateral_ref_from_launch_ = ground_launch_pn_ && launch_lateral_rate_max_ > 0.0;
                // Not a stall either when the accelerometer was already above its threshold and only
                // the debounce kept it from counting: the latch did open, right at the timeout.
                const bool latch_open_seen = released || launch_release_since_t_ >= 0.0;
                launch_stalled_ = timed_out && !(latch_open_seen || up_to_speed);
            } else {
                // The boost's thrust, thrust_g along the body axis, the same at any launch
                // inclination. The throttle below divides a_z + g by the body up axis' world-z
                // component (floored as there), so a_z + g = thrust_g * g * that cosine is
                // exactly a thrust of thrust_g * g. The guidance's vertical demand is NOT
                // followed meanwhile, not even as a maximum: along a tilted launch axis it is far
                // more than a floor (AirSim 2026-12-02: 25 m/s^2 of vertical demand at the 44 deg
                // tray is 4.9 g along the axis for over a second - 21 m/s and a 13 m/s climb at
                // the pass, 0.65-0.71 m beside the balloon in 3 of 4 flights, against 0.04-0.17 m
                // for the boost that ended earlier) and it resumes the moment the craft is free.
                // Keep the finite floor first in std::max so non-finite R_b2n(2,2) cannot leak through.
                // Note: last_a_z_ continues tracking the guidance demand upstream so a_z_slew_ is
                // intentionally not applied at boost exit (airborne climb/descent resumes immediately).
                const double cos_floor = std::max(std::cos(max_tilt_rad + 0.2), 0.25);
                const double cos_now = std::isfinite(R_b2n(2, 2)) ? std::max(cos_floor, R_b2n(2, 2)) : cos_floor;
                a_z = launch_thrust_g_ * g * cos_now - g;
                // The thrust axis as at the launch (the heading too, in the rate law below):
                // none of the guidance's tilt is followed until the boost ends
                d = launch_z_;
                launch_hold = true;
            }
        }

        last_debug_.a_z_final = a_z;

        // Recompute the spherical normal coordinates (tilt_fwd, tilt_left) in the boresight
        // frame after the clamps. The 2D vector u = tilt_mag * s_az has norm ||u|| = tilt_mag
        // in [0, pi] (valid past 90 deg for missile-mode dives, unlike tan() which inverted
        // past 90 deg) and has no polar-azimuth singularity at tilt=0 (where an independent
        // angular EMA/slew on s_az swung +-180 deg through full nose-up/nose-down pitch on
        // bank reversals).
        const double d_h_mag = d.head<2>().norm();
        const double tilt_mag_raw = std::atan2(d_h_mag, d(2));      // 0..pi (past 90 deg = dive)
        const Eigen::Vector2d s_az_raw = (d_h_mag > 1e-9) ? (d.head<2>() / d_h_mag) : fwd_h;
        double tilt_fwd  = tilt_mag_raw * s_az_raw.dot(fwd_h);
        double tilt_left = tilt_mag_raw * s_az_raw.dot(left_h);
        // NaN quarantine (attitude reference): a single non-finite guidance tick — e.g. a NaN
        // in the relative vector, which survives into d through the horizontal
        // acceleration — would otherwise be written into the EMA/slew states below and survive
        // the recursion forever (clamp(v, NaN, NaN) = NaN): every later tick then yields NaN
        // tilt, the rate law reads crn = NaN and freezes at zero while thrust continues.
        // Substitute the last finite filtered reference (level before the first tick); the
        // EMA/slew blocks then hold it exactly and the next clean tick resumes from
        // uncontaminated state.
        if (!std::isfinite(tilt_fwd) || !std::isfinite(tilt_left)) {
            tilt_fwd = last_tilt_fwd_f_;
            tilt_left = last_tilt_left_f_;
        }
        // The boost has just ended with the launch's lateral cap on: the lateral reference
        // continues from the attitude the craft is in at that moment - the thrust axis as held,
        // whatever the hand did to it meanwhile. The reference states followed the launch axis
        // (a vector fixed in the world) in the camera's frame throughout the hold, so a swing of
        // the launcher's heading during the boost leaves them short of the craft's own lateral
        // tilt in the frame it has now, and the rate law was handed that difference at the
        // release (AirSim 2026-12-17, hand-held launch: 0.4 s of roll at the release that started
        // the quarantine's pointing loss). From the craft's own attitude the reference moves under
        // the cap instead. The forward reference is left as it was: the launch's pitch-over keeps
        // its head start. (The launch axis itself is not the start: it does not turn with the
        // craft - adversarial review, 2026-12-18.)
        if (lateral_ref_from_launch_) {
            lateral_ref_from_launch_ = false;
            const Eigen::Vector3d z_held = R_b2n.col(2);
            const double z_held_h = z_held.head<2>().norm();
            if (z_held.allFinite() && z_held_h > 1e-9) {
                const double tilt_left_held = std::atan2(z_held_h, z_held(2)) *
                                              z_held.head<2>().normalized().dot(left_h);
                if (std::isfinite(tilt_left_held)) {
                    tilt_left = tilt_left_held;           // a boost that ended on the mission's first tick has no EMA/slew step to carry it
                    last_tilt_left_f_ = tilt_left_held;
                    last_tilt_left_ = tilt_left_held;
                }
            }
        }

        // ---- Attitude reference EMA low-pass ------------------------------------------------
        // Suppress camera-rate content / roll limit-cycle before the rate law. An EMA (vs the slew
        // governor below) is the right tool for a steady oscillation: it attenuates high-freq tilt
        // swings while preserving the slow PN turn bias. Applied to the boresight-frame normal
        // coordinates (tilt_fwd, tilt_left) so bank reversals pass smoothly through zero lateral
        // tilt instead of swinging the azimuth through +-90 deg (nose-up/nose-down pitch).
        if (has_last_att_ && att_ref_tc_ > 1e-6) {
            const double dt = t - last_att_t_;
            if (dt > 0.0 && dt < 1.0) {
                const double a_ref = clamp(dt / att_ref_tc_, 0.0, 1.0);
                tilt_fwd  = last_tilt_fwd_f_  + a_ref * (tilt_fwd  - last_tilt_fwd_f_);
                tilt_left = last_tilt_left_f_ + a_ref * (tilt_left - last_tilt_left_f_);
            }
        }
        last_tilt_fwd_f_  = tilt_fwd;
        last_tilt_left_f_ = tilt_left;

        // ---- Attitude reference slew governor ----------------------------------------------
        // Bound |d(tilt_fwd)/dt| and |d(tilt_left)/dt| so the desired thrust direction cannot flip
        // +-max_tilt in a single cycle. That flip is what bang-bangs the tilt channel into
        // +-max_body_rate saturation and drives the roll limit-cycle at high v_des. Mirrors the
        // axial_jerk_max_ slew limit above; uses dedicated state because the axial block already
        // overwrote last_t_/has_last_ for this cycle. Does NOT change steady-state authority.
        last_debug_.lateral_rate = max_att_rate_;   // the cap in force unless the block below tightens it
        if (has_last_att_) {
            const double dt = t - last_att_t_;
            if (dt > 0.0 && dt < 1.0) {
                const double max_dtilt = max_att_rate_ * dt;
                tilt_fwd  = clamp(tilt_fwd,  last_tilt_fwd_  - max_dtilt, last_tilt_fwd_  + max_dtilt);
                // In the launch quarantine the LATERAL reference may be slower still
                // (launch.lateral_rate_max): the camera sits near the thrust axis, so
                // the lateral tilt's rate is the camera azimuth's, and the tracker's box lags
                // that image motion into the quarantine law. The forward tilt keeps the common
                // governor: the launch's pitch-over is not held back.
                double lateral_rate = (launch_quarantine && launch_lateral_rate_max_ > 0.0)
                                                ? std::min(max_att_rate_, launch_lateral_rate_max_) : max_att_rate_;
                // ... and from the observer's activation on, controller.lateral_rate_max (0 = none)
                if (leso.active && lateral_rate_max_ > 0.0)
                    lateral_rate = std::min(lateral_rate, lateral_rate_max_);
                last_debug_.lateral_rate = lateral_rate;
                const double max_dtilt_l = lateral_rate * dt;
                tilt_left = clamp(tilt_left, last_tilt_left_ - max_dtilt_l, last_tilt_left_ + max_dtilt_l);
            }
        }
        last_tilt_fwd_  = tilt_fwd;
        last_tilt_left_ = tilt_left;
        last_att_t_     = t;
        has_last_att_   = true;

        last_debug_.tilt_fwd = tilt_fwd;
        last_debug_.tilt_left = tilt_left;
        const double tilt_mag = std::hypot(tilt_fwd, tilt_left);
        const Eigen::Vector2d s_az = (tilt_mag > 1e-9)
            ? ((tilt_fwd * fwd_h + tilt_left * left_h) / tilt_mag)
            : fwd_h;

        // ---- (C) Rate commands: TWO-CHANNEL decomposition ---------------------------------
        //   heading channel: rotation about the world vertical — moves the camera plane (and so
        //     the gimbal-compensated boresight) onto the LOS azimuth; never disturbs the thrust
        //     axis' tilt geometry. Gain K_yaw on the boresight-relative bearing error.
        //   tilt channel: rotation about the axis perpendicular to the boresight plane taking
        //     z_meas onto z_cmd (gain K_att) — tilts the thrust WITHIN the plane; never rotates
        //     the plane, so it never moves the boresight (below the 90 deg degeneracy where the
        //     two merge). At low pitch this reproduces the former Euler P-laws term by term
        //     (omega_x ~ K_att*roll err, omega_y ~ K_att*pitch err, omega_z ~ K_yaw*los_az).
        Eigen::Vector3d z_cmd(std::sin(tilt_mag) * s_az(0), std::sin(tilt_mag) * s_az(1),
                              std::cos(tilt_mag));
        const Eigen::Vector3d z_meas = R_b2n.col(2);
        const Eigen::Vector3d cr = z_meas.cross(z_cmd);
        const double crn = cr.norm();
        Eigen::Vector3d omega_world = Eigen::Vector3d::Zero();
        double yaw_roll_comp = 0.0;   // rad/s about the world vertical, against the tilt channel's swing of the camera
        // The camera-azimuth hold's diagnostics of THIS tick, cleared first: the boost's hold and
        // the hold-off law leave them here (the struct is not reset between missions)
        last_debug_.yaw_hold_swing = std::numeric_limits<double>::quiet_NaN();
        last_debug_.yaw_hold_sens = 0.0;
        last_debug_.yaw_hold_twist = 0.0;
        last_debug_.yaw_hold_world = 0.0;
        last_debug_.yaw_hold_fade = 0.0;
        if (launch_hold) {
            // Ground-launch boost with the attitude held: the rate command is the rotation from
            // the measured attitude back to the launch attitude, as a rotation vector in the
            // world frame (the geodesic), whatever the camera boresight. (The first version held
            // the thrust axis and the boresight azimuth instead; with the camera pointed steeply
            // on a tilted launcher that pair is unstable: a roll about the thrust axis moves the
            // boresight azimuth by 1 / sin(elevation) and the two channels feed each other.)
            const Eigen::Matrix3d back = launch_R_ * R_b2n.transpose();   // world rotation: current body axes -> launch axes
            const Eigen::Vector3d v(back(2, 1) - back(1, 2), back(0, 2) - back(2, 0), back(1, 0) - back(0, 1));   // 2 sin(angle) x axis
            const double cos_angle = std::clamp(0.5 * (back.trace() - 1.0), -1.0, 1.0);
            const double sin_angle = 0.5 * v.norm();
            const double angle = std::atan2(sin_angle, cos_angle);
            omega_world.setZero();
            if (angle > 1e-9) {
                if (back.trace() >= -0.99 && sin_angle > 1e-6) {
                    omega_world = (K_att * angle / (2.0 * sin_angle)) * v;
                } else {
                    // near-pi / exact-pi rotation: symmetrize (back + I) so small non-orthogonality does not amplify noise
                    const Eigen::Matrix3d sym = 0.5 * (back + back.transpose()) + Eigen::Matrix3d::Identity();
                    int best = 0;
                    sym.diagonal().maxCoeff(&best);
                    const Eigen::Vector3d axis = sym.col(best);
                    const double an = axis.norm();
                    if (an > 1e-12)
                        omega_world = (K_att * angle / an) * axis;
                }
            }
        } else {
            if (crn > 1e-9) {
                omega_world = (K_att * std::atan2(crn, z_meas.dot(z_cmd))) * (cr / crn);
            }
            // In a ground launch's quarantine, with launch.yaw_rate_max on: the
            // camera axis sits near the thrust axis, so the tilt channel's rotation swings the
            // camera's azimuth as it rolls the craft (about a degree per degree of roll while the
            // balloon is high), and the heading P-law alone trails that by its error. The swing
            // is known from the commanded rotation and the camera axis c (world, from the gimbal
            // pose). The camera is not fixed in the body: it sits on a pitch joint about the
            // body's y axis, and that joint turns to hold the camera's world elevation while the
            // body pitches (the bridge's MISSION loop; the simulator's plant holds the world
            // orientation). So the camera's azimuth rate is that of a body-fixed axis,
            // (w.z - (w.c) c.z) / |c_xy|^2, plus what the joint's own turn w_s adds through the
            // joint axis's vertical component: az_dot = (w.z - (w.c) c.z + w_s y_b.z) /
            // |c_xy|^2, w_s = -(w x c).z / (y_b x c).z being the joint rate that keeps the
            // camera's elevation - regularised where the joint has little authority (the camera
            // along the body's z: it cannot hold anything then, and the body-fixed form stands).
            // For a body-fixed camera the pitch-over of a rolled body swings the azimuth one
            // way; for the camera the gimbal actually holds it swings the other (adversarial
            // review, 2026-12-18: the body-fixed form had the wrong sign in 13-23 % of the
            // recorded hand-held launch ticks and over-predicted the rest by 4-25 %; this form
            // fits the recorded camera azimuth rate with a correlation of 0.86-0.99). The
            // heading channel turns against it, about the world vertical, where a rate moves
            // the camera azimuth one for one at any attitude. Fading out from 19 deg off the
            // zenith and off within 18 (cos^2(el) 0.1), where that direction turns fastest.
            if (launch_quarantine && launch_yaw_rate_max_ > 0.0 && std::isfinite(boresight_el_meas) &&
                omega_world.allFinite()) {
                const double c_hor2 = std::cos(boresight_el_meas) * std::cos(boresight_el_meas);
                // Near the zenith that direction turns fastest and the camera's azimuth is no
                // longer a sound quantity: the compensation fades out over cos^2(el) 0.2 -> 0.1
                // (about 65 -> 72 deg of camera elevation) instead of stepping off by the whole
                // budget (adversarial review, 2026-12-18).
                const double fade = clamp((c_hor2 - 0.1) / 0.1, 0.0, 1.0);
                if (fade > 0.0) {              // cos^2(el) > 0.1 here: no division to guard
                    const double c_hor = std::cos(boresight_el_meas);
                    const Eigen::Vector3d c_w(std::cos(az_bore) * c_hor, std::sin(az_bore) * c_hor,
                                              std::sin(boresight_el_meas));
                    // the pitch joint's axis in the world, and how fast it moves the camera's
                    // elevation: (y_b x c).z
                    const Eigen::Vector3d y_b = R_b2n.col(1);
                    const double authority = y_b.cross(c_w)(2);
                    const double w_s = clamp(-omega_world.cross(c_w)(2) * authority / (authority * authority + 0.04),
                                             -3.0 * max_body_rate_, 3.0 * max_body_rate_);
                    yaw_roll_comp = -fade * (omega_world(2) - omega_world.dot(c_w) * c_w(2) + w_s * y_b(2)) / c_hor2;
                }
            }
            // Camera-azimuth hold from the observer's activation on (controller.yaw_hold_rate_max;
            // 0 = off): the quantity the quarantine block above computes - the camera azimuth rate
            // the tilt channel's own rotation imparts through the pitch joint, read here from
            // omega_world before any heading term enters it - carried over the rest of the
            // mission. It is NOT added to omega_world(2): the hold joins the body rates at the
            // return, after the heading error law has taken its rail, so the error law keeps the
            // authority it had (the body-z rail max_yaw_rate alone) and the budget is the hold's.
            // The input is the COMMANDED tilt rotation, not the gyro: the swing and the hold pass
            // through the same rate loop, so a command-domain feed-forward is in phase with the
            // motion it cancels; a measured one would land one rate-loop time constant late and
            // carry the heading channel's own rotation. The camera axis is the newest gimbal
            // sample - the heading error's own reference, so the two share one epoch - and the
            // hold fades out towards the zenith as the quarantine's does.
            if (leso.active && yaw_hold_rate_max_ > 0.0 && std::isfinite(boresight_el_meas) &&
                omega_world.allFinite()) {
                const double c_hor2 = std::cos(boresight_el_meas) * std::cos(boresight_el_meas);
                const double fade = clamp((c_hor2 - 0.1) / 0.1, 0.0, 1.0);
                last_debug_.yaw_hold_fade = fade;
                if (fade > 0.0) {
                    const double c_hor = std::cos(boresight_el_meas);
                    const Eigen::Vector3d c_w(std::cos(az_bore) * c_hor, std::sin(az_bore) * c_hor,
                                              std::sin(boresight_el_meas));
                    const Eigen::Vector3d y_b = R_b2n.col(1);
                    const double swing = cameraAzimuthRate(omega_world, c_w, y_b, c_hor2, max_body_rate_);
                    // the camera azimuth's sensitivity to a rotation about the thrust axis (0 = none asked)
                    double sens = 0.0;
                    if (yaw_hold_twist_frac_ > 0.0)
                        sens = cameraAzimuthRate(z_meas, c_w, y_b, c_hor2, max_body_rate_);
                    // The thrust-axis part: -frac x swing / sens, Tikhonov-regularised with g0 = 0.25
                    // (0.0625 = g0^2): -swing/sens where |sens| >> g0, to 0 smoothly as sens -> 0,
                    // never beyond |swing| / (2 g0), continuous where sens changes its sign (the
                    // camera crossing the thrust axis) - a hard floor on |sens| would step it there,
                    // twice in every launcher engagement.
                    const double twist = clamp(-yaw_hold_twist_frac_ * swing * sens / (sens * sens + 0.0625),
                                               -yaw_hold_rate_max_, yaw_hold_rate_max_) * fade;
                    // The world-vertical part: what the thrust-axis part left of the swing, within
                    // a budget of its own - (1 - fraction) x budget, so the fraction 1 leaves the
                    // thrust axis alone entirely - and only while it can cancel: in full up to that
                    // budget (with the fraction 0 that is -fade x swing for |swing| <= budget: the
                    // quarantine's form), let go linearly beyond it, nothing from three times it. A
                    // swing the budget cannot cancel is one the tilt channel is making on purpose -
                    // a bank reversal, the terminal manoeuvre - and a world-vertical rotation that
                    // fails to cancel it still turns the thrust vector's azimuth with it: the lateral
                    // law sees the error, commands more, and the swing grows (AirSim 2026-12-29,
                    // budget 0.6 with a hard clamp on the acceptance geometry: the camera 0.8-4 deg
                    // off mid-course against 5-11 without the hold, but 24 deg against 12.5 in the
                    // last 0.6 s, where the swing ran at 2-3 rad/s, and the pre-strike miss 0.70 and
                    // 0.98 m against 0.55 and 0.36-0.39).
                    const double resid = swing + twist * sens;
                    const double world_budget = (1.0 - yaw_hold_twist_frac_) * yaw_hold_rate_max_;
                    const double mag = std::abs(resid);
                    double world = 0.0;
                    if (mag <= world_budget)
                        world = -resid;
                    else if (mag < 3.0 * world_budget)
                        world = -(resid / mag) * world_budget * (3.0 * world_budget - mag) / (2.0 * world_budget);
                    world *= fade;
                    last_debug_.yaw_hold_swing = swing;
                    last_debug_.yaw_hold_sens = sens;
                    last_debug_.yaw_hold_twist = twist;
                    last_debug_.yaw_hold_world = world;
                }
            }
            // The heading channel keeps its own law and its own budget (max_yaw_rate, on the
            // boresight-relative error); in a ground launch's quarantine the roll compensation is
            // added on top within launch.yaw_rate_max. The launch's budget is the
            // compensation's alone: an error - a bearing the tracker has just re-initialised on
            // elsewhere - is still turned towards at the former rate (AirSim 2026-12-18, orbit
            // 20 m at 10 m/s: with the whole budget behind the error law a re-initialised box 15
            // deg off was chased at 36 deg/s, and the balloon was out of the image for good).
            if (launch_quarantine && launch_yaw_rate_max_ > 0.0) {
                const double err_rate = (max_yaw_rate_ > 0.0) ? clamp(K_yaw * los_az_err, -max_yaw_rate_, max_yaw_rate_)
                                                              : K_yaw * los_az_err;
                omega_world(2) += err_rate + clamp(yaw_roll_comp, -launch_yaw_rate_max_, launch_yaw_rate_max_);
            } else {
                omega_world(2) += K_yaw * los_az_err + yaw_roll_comp;
            }
            if (leso.active) {
                // Yaw-lock feedforward (doc 7.1's zero-lag FOV lock in world-rate
                // form: the world-z rate that tracks the LOS azimuth plane IS x2_az
                // — no Euler conversion needed on this interface).
                omega_world(2) += leso.yaw_rate_ff;
            }
        }
        const Eigen::Vector3d omega_body = R_b2n.transpose() * omega_world;

        // ---- (B) Thrust: magnitude to realize the vertical component + tilt overhead --------
        // Throttle from the ACTUAL attitude, not the commanded tilt: during a hard brake the
        // attitude lags the command, and (a_z+g)/cos(commanded tilt) then over-thrusts
        // vertically -> brake-climb -> target exits the bottom of the (gimbal-horizontal) frame
        // at 5-7 m. T*cos(actual tilt) = a_z + g  =>  vertical accel tracks a_z regardless of
        // the attitude lag. R(2,2) = cos(actual tilt) with no Euler extraction; the floor
        // follows the tilt cap (cos(cap+0.2)) so an over-tilted body cannot blow the throttle
        // up, floored at 0.25 for caps beyond 90 deg.
        const double cos_tilt_actual = std::max(R_b2n(2, 2),
                                                std::max(std::cos(max_tilt_rad + 0.2), 0.25));
        // Thrust-axis drag feed-forward (axis_drag_coeff_): added here, to the magnitude alone -
        // the attitude reference above and the stored commands are the laws' own - and along the
        // MEASURED body up axis, the one the plant's drag acts on. v_own_world is zero before the
        // first IMU frame of a mission; a velocity or attitude that is not finite gives a product
        // that is not finite either, and that adds nothing.
        double axis_drag_ff = 0.0;
        if (axis_drag_coeff_ > 0.0) {
            const double v_up = R_b2n.col(2).dot(v_own_world);
            axis_drag_ff = axis_drag_coeff_ * v_up * std::abs(v_up);
            if (!std::isfinite(axis_drag_ff)) {
                axis_drag_ff = 0.0;
            }
        }
        const double throttle = clamp((a_z + g) / cos_tilt_actual + axis_drag_ff, 2.0, 50.0);

        // max_yaw_rate_ limits LOS-heading sweeps during guidance; during a body-attitude hold
        // body-Z gets the same max_body_rate_ as roll and pitch.
        double yaw_lim = (max_yaw_rate_ > 0.0 && !launch_hold) ? std::min(max_body_rate_, max_yaw_rate_) : max_body_rate_;
        if (launch_quarantine && launch_yaw_rate_max_ > 0.0 && !launch_hold)
            yaw_lim = std::min(max_body_rate_, launch_yaw_rate_max_ + yaw_lim);   // ...plus the compensation's
        Eigen::Vector3d rates(clamp(omega_body(0), -max_body_rate_, max_body_rate_),
                              clamp(omega_body(1), -max_body_rate_, max_body_rate_),
                              clamp(omega_body(2), -yaw_lim, yaw_lim));
        // The camera-azimuth hold's part joins here, after the error law has taken its rail: its
        // world-vertical rate as a world rotation mapped into the body (R^T of e_z x rate - the same
        // mapping every heading term gets); its thrust-axis part is what it is in the body, a
        // rotation about the body's own z (R^T b3 = e_zB). Added as the world vector b3 x rate it
        // would be read as body rates: a pitch-like turn of rate x sin(tilt) about the heading that
        // moves the thrust axis (found by controller_camera_hold_test, 2026-12-29). The body-z rail
        // grows by the hold's budget alone; roll and pitch keep max_body_rate.
        if (!std::isnan(last_debug_.yaw_hold_swing)) {
            const Eigen::Vector3d extra = R_b2n.transpose() * (Eigen::Vector3d::UnitZ() * last_debug_.yaw_hold_world)
                                        + Eigen::Vector3d::UnitZ() * last_debug_.yaw_hold_twist;
            rates += extra;
            const double yaw_lim_hold = std::min(max_body_rate_, yaw_lim + yaw_hold_rate_max_);
            rates = Eigen::Vector3d(clamp(rates(0), -max_body_rate_, max_body_rate_),
                                    clamp(rates(1), -max_body_rate_, max_body_rate_),
                                    clamp(rates(2), -yaw_lim_hold, yaw_lim_hold));
        }
        return {throttle, rates(0), rates(1), rates(2)};
    }
};
