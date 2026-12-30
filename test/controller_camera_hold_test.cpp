// The camera-azimuth hold from the observer's activation on (2026-12-29):
// AdvancedHybridController::set_yaw_hold_rate_max / set_yaw_hold_twist_frac / set_lateral_rate_max,
// and cameraAzimuthRate(), the free function the hold and the launch quarantine's roll
// compensation share the arithmetic of. The camera sits on a pitch joint, so the body carries its
// azimuth: the tilt channel's own rotation swings the camera azimuth at s = lambda_dot_c(omega_tilt)
// (the joint holding the camera's world elevation), the tracker's box lags that image motion and the
// lagging bearing reaches the observer as a false LOS rate. The hold turns the body against s from
// the observer's activation on, within its own budget, by two rotations: about the THRUST AXIS
// first, for yaw_hold_twist_frac of it (the thrust axis exactly fixed, the camera follows at
// g = lambda_dot_c(b3), Tikhonov-regularised in g), then about the WORLD VERTICAL for what is left
// (the quarantine's form: the camera azimuth 1:1, its elevation unchanged - and the thrust vector's
// azimuth with it, which is the price: with the camera near the thrust axis, holding the camera by
// this rotation holds the thrust vector). That part's budget is (1 - frac) x budget; it cancels in
// full up to the budget and lets a larger swing go (linearly to nothing at three times it): a swing
// the budget cannot cancel is one the tilt channel is making on purpose, and a world-vertical
// rotation that fails to cancel it still drags the thrust vector (AirSim 2026-12-29: budget 0.6
// with a hard clamp - the camera 24 deg off against 12.5 in the terminal phase, the miss 0.70 and
// 0.98 m against 0.55).
//  - all three at 0 (the defaults): every command as before;
//  - cameraAzimuthRate is the quarantine's four lines bit for bit, the camera azimuth's central
//    difference under the rotation (omega + w_s y_b), and linear in omega;
//  - the gates: the observer active, the budget on, a camera elevation to place the camera axis, never
//    during the boost's attitude hold (the diagnostics are cleared every tick);
//  - the hold joins the body rates AFTER the heading error law has taken its rail (max_yaw_rate): the
//    error law keeps its authority, the body-z rail grows by the hold's budget alone;
//  - the kinematics of the spec's Test 2 at 60 deg nose-down: the coordinated mapping p/r = -tan(theta),
//    a world-vertical rate leaves the tilt unchanged and precesses the thrust axis at psi sin(tilt), a
//    thrust-axis rate leaves the thrust axis exactly fixed and turns the camera azimuth at k g;
//  - the twist part: the Tikhonov form, its bound |swing| / (2 g0), continuous where the camera
//    crosses the thrust axis (sens changes sign), zero there; with the fraction 1 nothing goes to
//    the world-vertical part (the swing is let go where the camera sits on the thrust axis);
//  - the world-vertical part: in full up to (1 - frac) x budget, a linear let-go to nothing at
//    three times it, continuous at the budget and at three times it;
//  - the zenith fade cos^2(el) 0.2 -> 0.1;
//  - the lateral slew cap once the observer is active: tilt_left alone, tilt_fwd keeps max_att_rate;
//  - the setters' validation; roll and pitch inside max_body_rate in the hard case (the hold's p/q
//    component anti-aligned with the tilt channel's).
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_camera_hold_test.cpp -o /tmp/cch && /tmp/cch
#include "../src/advanced_hybrid_controller.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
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
            char buffer[320];
            std::snprintf(buffer, sizeof(buffer), "%s (got %.17g, want %.17g)", message, got, want);
            throw std::runtime_error(buffer);
        }
    }

    void near3(const Eigen::Vector3d &got, const Eigen::Vector3d &want, double tol, const char *message)
    {
        for (int k = 0; k < 3; ++k) {
            char buffer[220];
            std::snprintf(buffer, sizeof(buffer), "%s [%d]", message, k);
            near(got(k), want(k), tol, buffer);
        }
    }

    constexpr double DEG = M_PI / 180.0;
    constexpr double K_ATT = 5.0;        // the profile's attitude gain
    constexpr double K_YAW = 5.0;
    constexpr double K_AZ = 4.0;         // 1/s, vertical-speed tracking gain of the profile
    constexpr double G = 9.80665;
    constexpr double MAX_BODY = 3.0;     // rad/s, physics.max_body_rate
    constexpr double MAX_ATT = 2.0;      // rad/s, controller.max_att_rate
    constexpr double YAW_LIM = 0.15;     // rad/s, controller.max_yaw_rate
    constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
    const Eigen::Vector3d EZ = Eigen::Vector3d::UnitZ();

    // The controller as the node configures it for the AirSim interceptor profile, with a boost
    // whose release the accelerometer shows.
    AdvancedHybridController flight_controller()
    {
        AdvancedHybridController c(K_ATT, K_YAW, 40.0, 65.0, 0.6, 0.6, 0.65, 12.0, true,
                                   M_PI / 2.0, MAX_BODY, 12.0, MAX_ATT, 0.15, 68.0, 30.0);
        c.set_a_z_slew(20.0);
        c.set_gimbal(true);
        c.set_g(G);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(1.5, K_AZ, 25.0);
        c.set_range_smooth_tc(0.3);
        c.set_apn_gain(0.6, 40.0);
        c.set_vertical_braking(0.0, 0.5);
        c.set_terminal_arrival(1.4, 35.0);
        c.set_arrival_axial_cap(0.0, 4.0);
        c.set_terminal_speed_floor(12.0, 0.6);
        c.set_turn_radius_cap_factor(0.5);
        c.set_axial_deadband(0.05);
        c.set_lateral_tilt_attenuation(65.0, 85.0);
        c.set_lateral_bank_attenuation(45.0, 60.0);
        c.set_gimbal_window(20.0, 0.5);
        c.set_max_yaw_rate(YAW_LIM);
        c.set_launch_boost(4.0, 5.0, 2.0);
        c.set_launch_release(2.0, 0.02);
        return c;
    }

    // The three settings of the hold (controller.yaw_hold_rate_max, yaw_hold_twist_frac, lateral_rate_max).
    struct Hold {
        double rate = 0.0, frac = 0.0, lateral = 0.0;
    };
    const Hold OFF{};
    AdvancedHybridController held(const Hold &h)
    {
        AdvancedHybridController c = flight_controller();
        c.set_yaw_hold_rate_max(h.rate);
        c.set_yaw_hold_twist_frac(h.frac);
        c.set_lateral_rate_max(h.lateral);
        return c;
    }
    // ...with a ground launch's five quarantine settings (the profile's) armed for a ground launch
    // (the boost on its first tick) or a standing start.
    AdvancedHybridController quarantined(const Hold &h, int kind = 0)
    {
        AdvancedHybridController c = held(h);
        c.set_launch_climb_margin(1.5);
        c.set_launch_climb_accel(10.0);
        c.set_launch_lateral_rate_max(0.5);
        c.set_launch_los_rate_tau(0.3);
        c.set_launch_yaw_rate_max(1.2);
        if (kind == 0)
            c.begin_ground_launch();
        else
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

    const Eigen::Vector3d TARGET(60.0, 0.0, 45.0);   // 60 m ahead, 45 m up
    const double LOS_EL = std::atan2(45.0, 60.0);
    const Eigen::Vector3d STILL(3.0, 0.0, 0.0);
    const Eigen::Matrix3d LEVEL = Eigen::Matrix3d::Identity();

    // What one tick hands the controller. The craft level, its pitch gimbal looking at the target
    // (the camera's boresight elevation is the LOS elevation; NaN = no measurement), closing at 3 m/s.
    struct Frame {
        Eigen::Matrix3d R = LEVEL;
        double los_rate = 0.0;
        double camera_el = LOS_EL;
        Eigen::Vector3d v_own = STILL;
        double los_az_err = 0.0;
        double az_bore = NaN;           // NaN: the body's forward axis (boresightAzimuth)
        double v_fwd = 3.0;
        double f_axis = NaN;            // NaN: 9 m/s^2 along the body axis (held on the latch)
    };

    double boresightOf(const Frame &f)
    {
        return std::isfinite(f.az_bore) ? f.az_bore : boresightAzimuth(f.R, nullptr);
    }

    // ...at TARGET (LOS_EL is its elevation), the range in hand (LesoInput::range_valid).
    std::vector<double> tick(AdvancedHybridController &c, double t, const Frame &f = Frame(),
                             const LesoInput &leso = LesoInput())
    {
        LesoInput in = leso;
        in.range_valid = true;
        in.pn_n = 3.5;
        const double los_el = std::atan2(TARGET(2), TARGET.head<2>().norm());
        const double f_axis = std::isfinite(f.f_axis) ? f.f_axis : 9.0;
        return c.compute_control(f.R, boresightOf(f), f.los_az_err, TARGET, los_el, t,
                                 f.v_fwd, f.v_own(2), f.los_rate, Eigen::Vector3d::Zero(), f.camera_el,
                                 in, f.v_own, f_axis);
    }

    Eigen::Vector3d rates(const std::vector<double> &q)
    {
        return Eigen::Vector3d(q[1], q[2], q[3]);
    }

    LesoInput observer_active(double a_az = 18.0)
    {
        LesoInput active;
        active.active = true;
        active.vertical_pn = true;
        active.a_el = 0.0;
        active.lam_el = LOS_EL;
        active.a_az = a_az;
        return active;
    }

    // The camera axis the controller builds from the boresight azimuth and elevation (compute_control:
    // c_w, c_hor), and the squared cosine of its elevation.
    Eigen::Vector3d cameraAxis(double az_bore, double el)
    {
        const double c_hor = std::cos(el);
        return Eigen::Vector3d(std::cos(az_bore) * c_hor, std::sin(az_bore) * c_hor, std::sin(el));
    }

    // The hold's world-vertical part as the design states it (compute_control, after the
    // thrust-axis part): what is left of the swing, cancelled in full while it is within the
    // budget, let go linearly beyond it, nothing from three times it (the fade is applied after).
    double worldPart(double resid, double budget)
    {
        const double mag = std::abs(resid);
        if (mag <= budget)
            return -resid;
        if (mag < 3.0 * budget)
            return -(resid / mag) * budget * (3.0 * budget - mag) / (2.0 * budget);
        return 0.0;
    }

    // The fade towards the zenith the hold shares with the quarantine: cos^2(el) 0.2 -> 0.1.
    double holdFade(double camera_el)
    {
        const double c_hor2 = std::cos(camera_el) * std::cos(camera_el);
        return std::max(0.0, std::min(1.0, (c_hor2 - 0.1) / 0.1));
    }

    // The launch quarantine's four lines (compute_control, the block under
    // `launch_quarantine && launch_yaw_rate_max_ > 0.0`), verbatim at fade 1; the swing is their
    // negative (the quarantine's compensation turns against it).
    double quarantineFourLines(const Eigen::Vector3d &omega_world, const Eigen::Vector3d &c_w,
                               const Eigen::Matrix3d &R_b2n, double c_hor2, double max_rate)
    {
        const Eigen::Vector3d y_b = R_b2n.col(1);
        const double authority = y_b.cross(c_w)(2);
        const double w_s = clamp(-omega_world.cross(c_w)(2) * authority / (authority * authority + 0.04),
                                 -3.0 * max_rate, 3.0 * max_rate);
        const double fade = 1.0;
        const double yaw_roll_comp = -fade * (omega_world(2) - omega_world.dot(c_w) * c_w(2) + w_s * y_b(2)) / c_hor2;
        return -yaw_roll_comp;
    }

    // The camera azimuth's rate under a rotation `omega` of the body and the joint's own turn w_s
    // (the regularised rate that keeps the camera's elevation): the camera axis c turned by the
    // rotation vector h (omega + w_s y_b) against -h, azimuth difference over 2h.
    double cameraAzimuthFiniteDifference(const Eigen::Vector3d &c, const Eigen::Vector3d &y_b,
                                         const Eigen::Vector3d &omega, double max_rate,
                                         double joint_rate = NaN)
    {
        const double authority = y_b.cross(c)(2);
        const double w_s = std::isfinite(joint_rate) ? joint_rate :
            clamp(-omega.cross(c)(2) * authority / (authority * authority + 0.04),
                  -3.0 * max_rate, 3.0 * max_rate);
        const Eigen::Vector3d w = omega + w_s * y_b;
        const double wn = w.norm();
        const double h = 1e-5 / std::max(wn, 1.0);   // truncation ~(h |w|)^2 / 6, roundoff ~eps / (2 h)
        const Eigen::Vector3d k = w / wn;
        const double az_p = std::atan2(rotated(k, h * wn, c)(1), rotated(k, h * wn, c)(0));
        const double az_m = std::atan2(rotated(k, -h * wn, c)(1), rotated(k, -h * wn, c)(0));
        return std::remainder(az_p - az_m, 2.0 * M_PI) / (2.0 * h);
    }

    // The camera's elevation rate under the same turn (the body's omega, the joint's w_s): the
    // central difference of asin(c.z).
    double cameraElevationFiniteDifference(const Eigen::Vector3d &c, const Eigen::Vector3d &y_b,
                                           const Eigen::Vector3d &omega, double joint_rate)
    {
        const Eigen::Vector3d w = omega + joint_rate * y_b;
        const double wn = w.norm();
        const double h = 1e-5 / std::max(wn, 1.0);
        const Eigen::Vector3d k = w / wn;
        const double el_p = std::asin(std::max(-1.0, std::min(1.0, rotated(k, h * wn, c)(2))));
        const double el_m = std::asin(std::max(-1.0, std::min(1.0, rotated(k, -h * wn, c)(2))));
        return (el_p - el_m) / (2.0 * h);
    }

    // The joint angle that puts the camera (R_b2n * [cos j, 0, sin j]) at world elevation `el`:
    // the camera's height A cos j + B sin j (A = R(2,0) = -sin theta, B = R(2,2) = cos theta cos phi)
    // rises from -theta at j = 0 to its maximum sqrt(A^2 + B^2) at j = atan2(B, A) - past the
    // thrust axis - so the elevation is reached on [0, atan2(B, A)] when it is reached at all
    // (at roll 0: j = el + theta). NaN when the attitude cannot reach the elevation.
    double jointAngleForElevation(const Eigen::Matrix3d &R, double el)
    {
        const double A = R(2, 0), B = R(2, 2);
        const double top = std::atan2(B, A);
        if (std::sqrt(A * A + B * B) < std::sin(el) + 1e-6 || top <= 0.0)
            return NaN;
        double lo = 0.0, hi = top;
        for (int i = 0; i < 100; ++i) {
            const double mid = 0.5 * (lo + hi);
            const double z = A * std::cos(mid) + B * std::sin(mid);
            if (std::asin(std::max(-1.0, std::min(1.0, z))) < el)
                lo = mid;
            else
                hi = mid;
        }
        return 0.5 * (lo + hi);
    }

    // The thrust-axis reference the rate law is built from (compute_control: z_cmd from the
    // boresight-frame tilt reference).
    Eigen::Vector3d thrustReference(const AdvancedHybridController &c, double az_bore)
    {
        const double tf = c.last_debug_.tilt_fwd, tl = c.last_debug_.tilt_left;
        const double tilt_mag = std::hypot(tf, tl);
        const Eigen::Vector2d fwd_h(std::cos(az_bore), std::sin(az_bore));
        const Eigen::Vector2d left_h(-std::sin(az_bore), std::cos(az_bore));
        const Eigen::Vector2d s_az = (tilt_mag > 1e-9) ? ((tf * fwd_h + tl * left_h) / tilt_mag) : fwd_h;
        return Eigen::Vector3d(std::sin(tilt_mag) * s_az(0), std::sin(tilt_mag) * s_az(1), std::cos(tilt_mag));
    }

    // ---------------------------------------------------------------------------------------------
    void test_off_is_the_law_as_before()
    {
        // the three setters never called against called at 0, through a sequence with the observer
        // active, 30 deg of bank, the camera 40 deg up, a stepping lateral demand and an alternating
        // bearing error; the sequence is one the hold acts in (precondition: with a budget no swing
        // reaches, the world part is non-zero from the first tick)
        AdvancedHybridController plain = flight_controller(), zeroed = held(Hold{0.0, 0.0, 0.0}), on = held(Hold{20.0, 0.0, 0.0});
        int acting = 0;
        for (int i = 0; i < 80; ++i) {
            Frame f;
            f.R = rpy(30.0 * DEG, 20.0 * DEG, 0.0);
            f.camera_el = 40.0 * DEG;
            f.los_az_err = (i % 2) ? 0.3 : -0.3;
            const LesoInput leso = observer_active((i < 20) ? 18.0 : ((i < 40) ? -6.0 : 9.0));
            const double t = 10.0 + i * 0.01;
            const std::vector<double> a = tick(plain, t, f, leso), b = tick(zeroed, t, f, leso);
            (void)tick(on, t, f, leso);
            require(a == b, "with the three settings at 0 every command must be the former law's");
            if (std::abs(on.last_debug_.yaw_hold_world) > 0.1)
                ++acting;
        }
        require(acting >= 60, "this check wants the hold acting through most of the sequence");
    }

    void test_camera_azimuth_rate_is_the_quarantine_s_arithmetic()
    {
        // nose-down 10..60 deg, roll -45..45, the camera at world elevations 10..60 deg on its joint,
        // and world rotations: about each body axis, about the world vertical, an arbitrary one, and
        // the tilt channel's kind (perpendicular to the thrust axis)
        int compared = 0, differed = 0, differenced = 0, full_attitudes = 0, trued = 0;
        double worst = 0.0, worst_true = 0.0;
        for (double theta : {10.0, 25.0, 40.0, 50.0, 60.0}) {
            for (double phi : {-45.0, -20.0, 0.0, 20.0, 45.0}) {
                const Eigen::Matrix3d R = rpy(phi * DEG, theta * DEG, 0.0);
                const Eigen::Vector3d b3 = R.col(2);
                const Eigen::Vector3d tilt_axis = b3.cross(Eigen::Vector3d::UnitY()).normalized();
                const std::vector<Eigen::Vector3d> rotations = {
                    1.0 * R.col(0), 2.0 * R.col(1), 0.5 * R.col(2), 0.8 * EZ,
                    Eigen::Vector3d(0.3, -0.7, 1.1), 2.5 * tilt_axis};
                int e = 0;
                for (double el : {10.0, 30.0, 45.0, 60.0}) {
                    const double j = jointAngleForElevation(R, el * DEG);
                    if (!std::isfinite(j))
                        continue;
                    ++e;
                    const Eigen::Vector3d c_joint = R * Eigen::Vector3d(std::cos(j), 0.0, std::sin(j));
                    const double az_bore = std::atan2(c_joint(1), c_joint(0));
                    const double el_meas = std::asin(std::max(-1.0, std::min(1.0, c_joint(2))));
                    const double c_hor2 = std::cos(el_meas) * std::cos(el_meas);
                    const Eigen::Vector3d c_w = cameraAxis(az_bore, el_meas);
                    const Eigen::Vector3d y_b = R.col(1);
                    // the camera is on the joint: the controller's axis is the joint's, and sits in
                    // the plane perpendicular to the joint axis (the formula drops a term that is
                    // zero exactly there)
                    require((c_w - c_joint).norm() < 1e-12 && std::abs(c_w.dot(y_b)) < 1e-12,
                            "the camera axis must be the joint's");
                    require(std::abs(el_meas / DEG - el) < 1e-9, "the joint angle must place the camera's elevation");
                    require(cameraAzimuthRate(Eigen::Vector3d::Zero(), c_w, y_b, c_hor2, MAX_BODY) == 0.0,
                            "no rotation, no azimuth rate");
                    // a rotation about the world vertical turns the camera azimuth one for one and
                    // keeps its elevation (the joint has nothing to hold: w_s = 0)
                    near(cameraAzimuthRate(0.8 * EZ, c_w, y_b, c_hor2, MAX_BODY), 0.8, 1e-13,
                         "a world-vertical rotation turns the camera azimuth 1:1");
                    for (const Eigen::Vector3d &w : rotations) {
                        const double got = cameraAzimuthRate(w, c_w, y_b, c_hor2, MAX_BODY);
                        const double four = quarantineFourLines(w, c_w, R, c_hor2, MAX_BODY);
                        char message[160];
                        std::snprintf(message, sizeof(message), "theta %.0f phi %.0f el %.0f:", theta, phi, el);
                        require(got == four, message);      // bit for bit
                        ++compared;
                        if (got != 0.0)
                            ++differed;
                        // ...and the camera azimuth's central difference under the body's rotation
                        // and the joint's own REGULARISED turn, to 1e-9 relative: the algebra, with
                        // the regularised joint rate as its own input (the next comparison is the
                        // regularisation's cost)
                        const double fd = cameraAzimuthFiniteDifference(c_w, y_b, w, MAX_BODY);
                        if (std::abs(got) >= 0.1) {
                            const double err = std::abs(fd - got) / std::abs(got);
                            worst = std::max(worst, err);
                            near(fd, got, 1e-9 * std::abs(got), message);
                            ++differenced;
                        }
                        // ...and the same difference under the EXACT joint rate, the one that holds
                        // the camera's elevation (it does: the elevation's difference is 0): the
                        // regularised joint term is authority^2/(authority^2 + 0.04) of it, and with
                        // the body banked the joint's share of the azimuth rate is not zero (the
                        // term is w_s y_b.z) - so the formula reads low by up to 12 % of the total
                        // where the joint keeps 0.7 of its authority, more nearer the thrust axis
                        const double authority = y_b.cross(c_w)(2);
                        const double w_s_exact = -w.cross(c_w)(2) / authority;
                        near(cameraElevationFiniteDifference(c_w, y_b, w, w_s_exact), 0.0, 1e-7, message);
                        const double fd_true = cameraAzimuthFiniteDifference(c_w, y_b, w, MAX_BODY, w_s_exact);
                        if (std::abs(got) >= 0.1 && std::abs(authority) >= 0.7) {
                            worst_true = std::max(worst_true, std::abs(fd_true - got) / std::abs(got));
                            near(fd_true, got, 0.12 * std::abs(got), message);
                            ++trued;
                        }
                    }
                    // linear in omega where the joint rate's clamp is not met (|omega| <= 2.5 here)
                    const Eigen::Vector3d &w1 = rotations[0];
                    const Eigen::Vector3d &w2 = rotations[4];
                    const double f1 = cameraAzimuthRate(w1, c_w, y_b, c_hor2, MAX_BODY);
                    const double f2 = cameraAzimuthRate(w2, c_w, y_b, c_hor2, MAX_BODY);
                    const double f12 = cameraAzimuthRate(0.7 * w1 - 1.3 * w2, c_w, y_b, c_hor2, MAX_BODY);
                    near(f12, 0.7 * f1 - 1.3 * f2, 1e-12 * std::max({1.0, std::abs(f12), std::abs(f1), std::abs(f2)}),
                         "cameraAzimuthRate is linear in omega");
                }
                if (e == 4)
                    ++full_attitudes;
            }
        }
        require(compared >= 480 && differed >= 300, "the grid must reach the formula broadly");
        require(differenced >= 300 && full_attitudes >= 15, "most attitudes must reach all four camera elevations");
        std::printf("      cameraAzimuthRate: %d grid points, worst central-difference error %.2e relative;\n"
                    "      against the exact joint rate (the regularisation's cost): %d points, worst %.1f %%\n",
                    compared, worst, trued, 100.0 * worst_true);
        require(trued >= 200 && worst_true > 0.02, "the regularisation's cost must be reached and measured, not assumed zero");
        // the joint rate's clamp is the formula's too: the camera 11.5 deg off the zenith (authority
        // -cos(el) = -0.2 at roll 0), a 20 rad/s rotation about the horizontal axis that moves the
        // elevation most - the regularised joint rate would be +10, the clamp holds it at +9
        {
            const Eigen::Matrix3d R = rpy(0.0, 60.0 * DEG, 0.0);
            const double el = std::acos(0.2);
            const double j = jointAngleForElevation(R, el);
            require(std::isfinite(j), "the joint must reach the elevation near the zenith");
            const Eigen::Vector3d c_w = cameraAxis(0.0, el);
            const Eigen::Vector3d y_b = R.col(1);
            const double c_hor2 = 0.04;
            const Eigen::Vector3d w = 20.0 * Eigen::Vector3d(c_w(1), -c_w(0), 0.0).normalized();
            const double authority = y_b.cross(c_w)(2);
            near(authority, -0.2, 1e-12, "the joint's authority is -cos(el) at roll 0");
            const double w_s = clamp(-w.cross(c_w)(2) * authority / (authority * authority + 0.04), -9.0, 9.0);
            require(w_s == 9.0 && -w.cross(c_w)(2) * authority / (authority * authority + 0.04) > 9.0,
                    "this check wants the joint rate's clamp met");
            const double got = cameraAzimuthRate(w, c_w, y_b, c_hor2, MAX_BODY);
            require(got == quarantineFourLines(w, c_w, R, c_hor2, MAX_BODY), "clamped joint rate: still the quarantine's lines");
            near(cameraAzimuthFiniteDifference(c_w, y_b, w, MAX_BODY), got, 1e-9 * std::abs(got),
                 "clamped joint rate: the camera azimuth's difference under the clamped turn");
        }
    }

    void test_the_hold_acts_only_once_the_observer_is_active()
    {
        // a mission that starts in the air moving (the observer inactive before its first frame): all
        // three on against off, bank and camera elevation non-zero
        AdvancedHybridController off = flight_controller(), on = held(Hold{1.0, 1.0, 0.5});
        int quarantine_ticks = 0;
        for (int kind = 0; kind < 3; ++kind) {
            AdvancedHybridController a = (kind == 0) ? flight_controller() : quarantined(OFF, kind - 1);
            AdvancedHybridController b = (kind == 0) ? on : quarantined(Hold{1.0, 1.0, 0.5}, kind - 1);
            for (int i = 0; i < 60; ++i) {
                Frame f;
                f.R = rpy(20.0 * DEG, 45.0 * DEG, 30.0 * DEG);
                f.camera_el = 40.0 * DEG;
                f.los_rate = 0.3;
                const double t = i * 0.01;
                const std::vector<double> qa = tick(a, t, f), qb = tick(b, t, f);
                char message[120];
                std::snprintf(message, sizeof(message), "kind %d, tick %d: the hold must not act before the observer is active", kind, i);
                require(qa == qb, message);
                require(std::isnan(b.last_debug_.yaw_hold_swing) && b.last_debug_.yaw_hold_world == 0.0 &&
                        b.last_debug_.yaw_hold_twist == 0.0 && b.last_debug_.yaw_hold_sens == 0.0 && b.last_debug_.yaw_hold_fade == 0.0,
                        "before the observer is active the hold's diagnostics stay cleared");
                if (kind == 1 && i >= 4 && !b.launch_boost_active())
                    ++quarantine_ticks;
            }
        }
        require(quarantine_ticks >= 40, "this check wants the ground launch's quarantine covered after the boost");
        // ...the quarantine's own roll compensation acts in that window while the hold does not:
        // the yaw budget on in both arms changes both commands alike
        {
            AdvancedHybridController a = quarantined(Hold{0.0, 0.0, 0.0}), b = quarantined(Hold{1.0, 1.0, 0.0});
            int compensated = 0;
            for (int i = 0; i < 60; ++i) {
                Frame f;
                f.R = rpy(20.0 * DEG, 45.0 * DEG, 30.0 * DEG);
                f.camera_el = 40.0 * DEG;
                f.los_rate = 0.3;
                const std::vector<double> qa = tick(a, i * 0.01, f), qb = tick(b, i * 0.01, f);
                require(qa == qb, "in the launch quarantine the hold changes nothing");
                require(std::isnan(b.last_debug_.yaw_hold_swing), "in the launch quarantine the hold's swing is not computed");
                if (i >= 5 && std::abs(qa[3]) > 0.16)
                    ++compensated;      // the error law's rail is 0.15: more is the quarantine's compensation
            }
            require(compensated >= 10, "this check wants the quarantine's compensation acting in that window");
        }
        // the budget at 0: the fraction and the lateral cap alone act nothing of the hold
        {
            AdvancedHybridController off2 = flight_controller(), on2 = held(Hold{0.0, 1.0, 0.0});
            for (int i = 0; i < 20; ++i) {
                Frame f;
                f.R = rpy(20.0 * DEG, 45.0 * DEG, 30.0 * DEG);
                f.camera_el = 30.0 * DEG;
                require(tick(off2, i * 0.01, f, observer_active(3.0)) == tick(on2, i * 0.01, f, observer_active(3.0)),
                        "budget 0: the law as before, whatever the fraction");
                require(std::isnan(on2.last_debug_.yaw_hold_swing), "budget 0: no swing");
            }
        }
        // no camera elevation to place the camera axis: nothing
        {
            AdvancedHybridController off2 = flight_controller(), on2 = held(Hold{1.0, 1.0, 0.0});
            for (int i = 0; i < 20; ++i) {
                Frame f;
                f.R = rpy(20.0 * DEG, 45.0 * DEG, 30.0 * DEG);
                f.camera_el = NaN;
                require(tick(off2, i * 0.01, f, observer_active(3.0)) == tick(on2, i * 0.01, f, observer_active(3.0)),
                        "no camera elevation: the law as before");
                require(std::isnan(on2.last_debug_.yaw_hold_swing) && on2.last_debug_.yaw_hold_fade == 0.0,
                        "no camera elevation: swing NaN, fade 0");
            }
        }
        // the boost's attitude hold: the observer active and the budget on, after a tick the hold
        // acted in (a stale swing would otherwise be caught) - nothing of the hold joins while the
        // craft is on the latch, and the diagnostics are cleared
        {
            AdvancedHybridController a = flight_controller(), b = held(Hold{1.0, 1.0, 0.0});
            Frame f;
            f.R = rpy(20.0 * DEG, 45.0 * DEG, 30.0 * DEG);
            f.camera_el = 30.0 * DEG;
            (void)tick(a, 0.0, f, observer_active(3.0));
            (void)tick(b, 0.0, f, observer_active(3.0));
            require(std::isfinite(b.last_debug_.yaw_hold_swing) && std::abs(b.last_debug_.yaw_hold_twist) > 0.1,
                    "this check wants the hold acting on the tick before the launch (the fraction 1: the thrust-axis part)");
            a.begin_ground_launch();
            b.begin_ground_launch();
            for (int i = 1; i <= 3; ++i) {
                f.f_axis = G * f.R(2, 2);   // g cos(tilt) along the axis: the latch's reading, held
                const std::vector<double> qa = tick(a, i * 0.01, f, observer_active(3.0));
                const std::vector<double> qb = tick(b, i * 0.01, f, observer_active(3.0));
                require(b.launch_boost_active(), "this check wants the boost still running");
                require(qa == qb, "during the boost's attitude hold the hold must not join");
                require(std::isnan(b.last_debug_.yaw_hold_swing) && b.last_debug_.yaw_hold_sens == 0.0 &&
                        b.last_debug_.yaw_hold_twist == 0.0 && b.last_debug_.yaw_hold_world == 0.0 && b.last_debug_.yaw_hold_fade == 0.0,
                        "during the boost the hold's diagnostics are the cleared ones");
            }
        }
        // the observer active and the budget on: it acts (the precondition of every check above)
        for (int i = 0; i < 10; ++i) {
            Frame f;
            f.R = rpy(20.0 * DEG, 45.0 * DEG, 30.0 * DEG);
            f.camera_el = 30.0 * DEG;
            const std::vector<double> qa = tick(off, i * 0.01, f, observer_active(3.0));
            const std::vector<double> qb = tick(on, i * 0.01, f, observer_active(3.0));
            require(qa != qb, "observer active, budget on: the hold acts");
            require(std::isfinite(on.last_debug_.yaw_hold_swing) && std::abs(on.last_debug_.yaw_hold_twist) > 0.1,
                    "observer active, budget on: the swing is computed and the thrust-axis part non-zero (the fraction 1)");
        }
    }

    // With the fraction 0 the hold is the quarantine's form: world = clamp(-swing, +-B) x fade, added
    // to the body rates as a rotation about the world vertical. The swing is read off the hold-off
    // controller's published rates: omega_tilt = R rates_off minus the heading part (K_yaw x error +
    // yaw_rate_ff, both unsaturated here), and the published difference is exactly R^T (e_z x world)
    // where no clamp binds.
    void test_the_hold_is_the_quarantine_s_form()
    {
        const Eigen::Matrix3d R = rpy(20.0 * DEG, 45.0 * DEG, 30.0 * DEG);
        constexpr double B = 2.0, ERR = 0.02, FF = 0.05;
        AdvancedHybridController off = flight_controller(), on = held(Hold{B, 0.0, 0.0});
        Frame f;
        f.R = R;
        f.az_bore = 0.0;
        f.camera_el = 30.0 * DEG;
        f.los_az_err = ERR;
        LesoInput leso = observer_active(3.0);
        leso.yaw_rate_ff = FF;
        for (int i = 0; i < 6; ++i) {
            const double t = i * 0.01;
            const std::vector<double> q0 = tick(off, t, f, leso), q1 = tick(on, t, f, leso);
            require(q1[0] == q0[0], "the thrust is not the hold's business");
            require(std::abs(q0[1]) < 2.9 && std::abs(q0[2]) < 2.9 && std::abs(q0[3]) < 0.14,
                    "this check wants the hold-off rates inside the body clamps");
            const Eigen::Vector3d omega_world_off = R * rates(q0);
            const double heading = K_YAW * ERR + FF;                       // the heading error law's world-vertical rate
            const Eigen::Vector3d omega_tilt = omega_world_off - EZ * heading;
            const double az_bore = boresightOf(f);
            const double c_hor2 = std::cos(f.camera_el) * std::cos(f.camera_el);
            const Eigen::Vector3d c_w = cameraAxis(az_bore, f.camera_el);
            const double swing = cameraAzimuthRate(omega_tilt, c_w, R.col(1), c_hor2, MAX_BODY);
            char message[160];
            std::snprintf(message, sizeof(message), "tick %d:", i);
            near(on.last_debug_.yaw_hold_swing, swing, 1e-12, message);
            near(on.last_debug_.yaw_hold_sens, 0.0, 1e-15, "fraction 0: no sensitivity asked");
            near(on.last_debug_.yaw_hold_twist, 0.0, 1e-15, "fraction 0: no thrust-axis part");
            near(on.last_debug_.yaw_hold_fade, 1.0, 0.0, "30 deg of camera elevation: no fade");
            require(std::abs(swing) > 0.5, "this check wants a real swing");
            const double world = std::max(-B, std::min(B, -swing));
            near(on.last_debug_.yaw_hold_world, world, 1e-15, "fraction 0: world = clamp(-swing, +-B)");
            require(std::abs(world) < B, "this check wants the budget above the swing (no clamp)");
            const Eigen::Vector3d extra = R.transpose() * (EZ * on.last_debug_.yaw_hold_world);
            near3(rates(q1) - rates(q0), extra, 1e-15, "the hold joins as a rotation about the world vertical");
            require(std::abs(q1[1]) < 2.99 && std::abs(q1[2]) < 2.99 && std::abs(q1[3]) < YAW_LIM + B - 1e-3,
                    "this check wants the final clamp not binding");
            // the hold read the tilt channel's rotation BEFORE the heading term entered it: with the
            // heading part in it the swing would be larger by exactly that part (a world-vertical
            // rotation turns the camera azimuth one for one)
            const double swing_with_heading = cameraAzimuthRate(omega_tilt + EZ * heading, c_w, R.col(1), c_hor2, MAX_BODY);
            require(std::abs(swing_with_heading - swing - heading) < 1e-12 && heading > 0.1,
                    "this check wants the heading part visible in the swing if the hold read it");
        }
    }

    // The error law keeps its rail: with a bearing error the law answers beyond max_yaw_rate, the
    // body-z rate of tilt + error law is clamped at yaw_lim BEFORE the hold joins, and the total
    // body z never passes min(max_body_rate, yaw_lim + B). The hold's world part never passes B, and
    // with no heading error the camera azimuth rate under the whole command is 0 to 1e-12 when the
    // budget covers the swing, sign(swing) (|swing| - B) when it does not.
    void test_the_error_law_keeps_its_rail()
    {
        const Eigen::Matrix3d R = rpy(0.0, 60.0 * DEG, 0.0);
        const double yaw_lim = std::min(MAX_BODY, YAW_LIM);
        // the saturated error law (K_yaw x 0.3 = 1.5 rad/s of world rate) at 60 deg nose-down
        {
            AdvancedHybridController off = flight_controller(), on = held(Hold{1.0, 0.0, 0.0});
            Frame f;
            f.R = R;
            f.camera_el = 30.0 * DEG;
            f.los_az_err = 0.3;
            const std::vector<double> q0 = tick(off, 0.0, f, observer_active(2.0)), q1 = tick(on, 0.0, f, observer_active(2.0));
            near(std::abs(q0[3]), yaw_lim, 1e-12, "the error law's rail on body z is max_yaw_rate (the body clamp, not a world-rate clamp)");
            require(q0[3] > 0.0, "a positive bearing error turns the body positively about the vertical");
            const double world = on.last_debug_.yaw_hold_world;
            require(std::abs(world) <= 1.0 + 1e-15 && std::abs(world) > 0.5, "the hold's world part: within the budget, and acting");
            const double total = std::min(MAX_BODY, yaw_lim + 1.0);
            near(q1[3], std::max(-total, std::min(total, q0[3] + world * R(2, 2))), 1e-12,
                 "the hold joins the error law's saturated rail: rates_on.z = clamp(rates_off.z, yaw_lim) + world R(2,2)");
            require(std::abs(q1[3]) > yaw_lim + 1e-3 && std::abs(q1[3]) <= total + 1e-12,
                    "the total body z passes the error law's rail by the hold's share alone, never min(max_body_rate, yaw_lim + B)");
            near(q1[1], q0[1] + world * R(2, 0), 1e-12, "roll: the tilt + error law's, plus the hold's p component");
            near(q1[2], q0[2] + world * R(2, 1), 1e-12, "pitch: the tilt + error law's, plus the hold's q component");
        }
        // no heading error, the tilt channel unsaturated: the camera azimuth rate under the whole
        // command (cameraAzimuthRate of R rates) with the budget above the swing, and below it
        Frame frame;
        frame.R = R;
        frame.camera_el = 30.0 * DEG;
        AdvancedHybridController off = flight_controller();
        const std::vector<double> q0 = tick(off, 0.0, frame, observer_active(2.0));
        require(std::abs(q0[1]) < 2.9 && std::abs(q0[2]) < 2.9 && std::abs(q0[3]) < 0.14, "this check wants the hold-off rates unclamped");
        const Eigen::Vector3d omega_tilt = R * rates(q0);           // heading 0: the published world rotation is the tilt's
        const double c_hor2 = std::cos(frame.camera_el) * std::cos(frame.camera_el);
        const Eigen::Vector3d c_w = cameraAxis(boresightOf(frame), frame.camera_el);
        const double swing = cameraAzimuthRate(omega_tilt, c_w, R.col(1), c_hor2, MAX_BODY);
        require(std::abs(swing) > 0.5, "this check wants a real swing");
        require(std::abs(swing) > 0.9 && std::abs(swing) < 1.5,
                "this check wants the swing between 0.9 and 1.5 rad/s: every regime of the let-go reachable by the budget");
        for (double B : {2.0, 0.5, 0.2}) {
            AdvancedHybridController on = held(Hold{B, 0.0, 0.0});
            const std::vector<double> q1 = tick(on, 0.0, frame, observer_active(2.0));
            require(std::abs(q1[1]) < 2.99 && std::abs(q1[2]) < 2.99 && std::abs(q1[3]) < YAW_LIM + B - 1e-3,
                    "this check wants the final clamp not binding");
            const double world = on.last_debug_.yaw_hold_world;
            near(world, worldPart(swing, B), 1e-15,
                 "fraction 0: the world part in full up to the budget, the let-go beyond it, nothing from three times it");
            const double mag = std::abs(swing);
            if (mag <= B) {
                near(world, -swing, 1e-15, "within the budget: the whole swing (the quarantine's form)");
            } else if (mag < 3.0 * B) {
                require(world * swing < 0.0 && std::abs(world) > 0.0 && std::abs(world) < B,
                        "beyond the budget and under three times it: against the swing, below the budget");
                near(std::abs(world), B * (3.0 * B - mag) / (2.0 * B), 1e-15,
                     "...falling linearly from the budget at |swing| = B to nothing at |swing| = 3B");
            } else {
                require(world == 0.0, "from three times the budget on: nothing - the swing is let go");
            }
            const double residual = cameraAzimuthRate(R * rates(q1), c_w, R.col(1), c_hor2, MAX_BODY);
            near(residual, swing + world, 1e-12,
                 "the camera azimuth rate under the whole command: the swing plus the world part (0 within the budget)");
            near3(rates(q1) - rates(q0), R.transpose() * (EZ * world), 1e-15, "and the published difference is the world-vertical part");
        }
        // the let-go runs to THREE times the budget, not 2.5: with the budget at |swing| / 2.75 the
        // linear let-go is still in force (a quarter of the budget against the swing), and from
        // 3.5 times it nothing is asked
        for (double multiple : {2.75, 3.5}) {
            const double B = std::abs(swing) / multiple;
            AdvancedHybridController on = held(Hold{B, 0.0, 0.0});
            (void)tick(on, 0.0, frame, observer_active(2.0));
            const double world = on.last_debug_.yaw_hold_world;
            if (multiple < 3.0)
                near(world, -std::copysign(B * (3.0 * B - std::abs(swing)) / (2.0 * B), swing), 1e-15,
                     "2.75 x the budget: the let-go's line, a quarter of the budget against the swing");
            else
                require(world == 0.0, "3.5 x the budget: the swing is let go");
        }
        // continuity of the let-go at the budget and at three times it: the part is a continuous
        // function of the swing
        for (double s : {0.4999, 0.5, 0.5001, 1.4999, 1.5, 1.5001})
            require(std::abs(worldPart(s, 0.5) - worldPart(s * (1.0 - 1e-9), 0.5)) < 1e-6 && std::abs(worldPart(s, 0.5)) <= 0.5 + 1e-15,
                    "the let-go is continuous and never passes the budget");
        // with the thrust-axis part on (the fraction 1), body z gets world x R(2,2) + twist - R^T b3
        // is the body's z - and the final clamp is min(max_body_rate, yaw_lim + B): the budget
        // once, not two, and not max_body_rate. 30 deg nose-down, the camera 10 deg below the
        // horizon (sens 0.95), the lateral demand at its clamp, and the heading error law
        // saturated on the same side: error law -0.15, thrust-axis part -1.00, world part 0 (the
        // fraction 1): -1.15 asked and published - the rail is exactly reached.
        {
            const Eigen::Matrix3d R30 = rpy(0.0, 30.0 * DEG, 0.0);
            AdvancedHybridController off = flight_controller(), on = held(Hold{1.0, 1.0, 0.0});
            Frame f;
            f.R = R30;
            f.camera_el = -10.0 * DEG;
            f.los_az_err = -0.3;
            const std::vector<double> q0 = tick(off, 0.0, f, observer_active(18.0)), q1 = tick(on, 0.0, f, observer_active(18.0));
            const auto &d = on.last_debug_;
            require(std::abs(d.yaw_hold_twist) == 1.0 && d.yaw_hold_twist < 0.0 && std::abs(d.yaw_hold_sens) >= 0.5,
                    "this check wants the thrust-axis part at the budget, negative");
            require(d.yaw_hold_world == 0.0, "the fraction 1: nothing on the world-vertical part");
            near(q0[3], -YAW_LIM, 1e-12, "the error law saturates its rail on the same side (the tilt channel puts nothing on body z here)");
            const double sum = q0[3] + d.yaw_hold_world * R30(2, 2) + d.yaw_hold_twist;
            const double rail = std::min(MAX_BODY, YAW_LIM + 1.0);
            near(sum, -rail, 1e-12, "error law's rail + the hold's budget: the final rail exactly");
            near(q1[3], -rail, 1e-12, "the final body-z clamp is min(max_body_rate, yaw_lim + B) once the hold joins");
            require(rail < MAX_BODY - 1e-9 && rail < YAW_LIM + 2.0 - 1e-9,
                    "the rail is neither max_body_rate nor two budgets");
        }
    }

    // Spec Test 2, kinematics, at 60 deg nose-down (roll 0, then 20 deg).
    void test_spec_test_2_kinematics_at_60_deg_nose_down()
    {
        // (a) the coordinated mapping: a world-vertical rate psi reaches the body as
        //     psi x (R(2,0), R(2,1), R(2,2)) = psi x (-sin theta, cos theta sin phi, cos theta cos phi):
        //     p/r = -tan(theta) at roll 0. Read through the heading error law (unsaturated: K_yaw x
        //     0.02 = 0.1 rad/s) against no error, with no lateral and no axial demand so the two runs
        //     share the tilt channel exactly (a pure pitch-over about the body's y: nothing on p or r).
        for (double phi : {0.0, 20.0}) {
            const Eigen::Matrix3d R = rpy(phi * DEG, 60.0 * DEG, 0.0);
            AdvancedHybridController plain = flight_controller(), biased = flight_controller();
            Frame f;
            f.R = R;
            f.camera_el = 30.0 * DEG;
            // the axial law at its deadband: v_fwd = v_des_eff (read off a calibration tick), a_fwd = 0
            (void)tick(plain, 0.0, f, observer_active(0.0));
            f.v_fwd = plain.last_debug_.v_des_eff;
            plain = flight_controller();
            f.los_az_err = 0.0;
            const std::vector<double> q0 = tick(plain, 0.0, f, observer_active(0.0));
            f.los_az_err = 0.02;
            const std::vector<double> q1 = tick(biased, 0.0, f, observer_active(0.0));
            near(plain.last_debug_.a_fwd, 0.0, 1e-15, "this check wants no axial demand");
            require(plain.last_debug_.tilt_left == 0.0 && plain.last_debug_.tilt_fwd == 0.0,
                    "this check wants the tilt reference vertical (the craft's 60 deg off it, about the body's y)");
            const Eigen::Vector3d diff = rates(q1) - rates(q0);
            const Eigen::Vector3d want = (K_YAW * 0.02) * Eigen::Vector3d(R(2, 0), R(2, 1), R(2, 2));
            // p and r: the tilt channel's pure pitch-over puts nothing on them (its q is at the body
            // clamp, which hides the heading part's q at roll 20)
            near(diff(0), want(0), 1e-12, "a world-vertical rate maps to the body's p as psi x R(2,0)");
            near(diff(2), want(2), 1e-12, "...and to the body's r as psi x R(2,2)");
            if (phi == 0.0) {
                near(diff(1), 0.0, 1e-12, "at roll 0 nothing of it reaches q");
                near(diff(0) / diff(2), -std::tan(60.0 * DEG), 1e-12, "at roll 0: p/r = -tan(theta)");
            } else {
                near(diff(0) / diff(2), -std::tan(60.0 * DEG) / std::cos(phi * DEG), 1e-12,
                     "at roll 20: p/r = -tan(theta) / cos(phi)");
            }
            require(std::abs(diff(2)) < YAW_LIM && std::abs(q0[1]) < 2.9 && std::abs(q0[3]) < 0.14,
                    "this check wants the error law unsaturated and the roll unclamped on the hold-off side");
        }
        // (b) the hold's world-vertical part (fraction 0, no heading error, no clamp): the same mapping;
        //     under it alone the tilt is unchanged - d(b3.e_z)/dt = ((e_z world) x b3).e_z = 0 exactly -
        //     and the thrust axis precesses at |world| sin(tilt)
        for (double phi : {0.0, 20.0}) {
            const Eigen::Matrix3d R = rpy(phi * DEG, 60.0 * DEG, 0.0);
            const Eigen::Vector3d b3 = R.col(2);
            AdvancedHybridController off = flight_controller(), on = held(Hold{2.0, 0.0, 0.0});
            Frame f;
            f.R = R;
            f.camera_el = 30.0 * DEG;
            const std::vector<double> q0 = tick(off, 0.0, f, observer_active(2.0)), q1 = tick(on, 0.0, f, observer_active(2.0));
            require(std::abs(q0[1]) < 2.9 && std::abs(q0[2]) < 2.9 && std::abs(q1[1]) < 2.99 && std::abs(q1[2]) < 2.99 &&
                    std::abs(q1[3]) < YAW_LIM + 2.0 - 1e-3, "this check wants no clamp binding");
            const double world = on.last_debug_.yaw_hold_world;
            require(std::abs(world) > 0.3, "this check wants a real world part");
            const Eigen::Vector3d diff = rates(q1) - rates(q0);
            near3(diff, world * Eigen::Vector3d(R(2, 0), R(2, 1), R(2, 2)), 1e-12, "the hold's world part maps like every heading term");
            if (phi == 0.0)
                near(diff(0) / diff(2), -std::tan(60.0 * DEG), 1e-12, "the hold's part at roll 0: p/r = -tan(theta)");
            const Eigen::Vector3d d_b3 = (EZ * world).cross(b3);
            near(d_b3.dot(EZ), 0.0, 1e-15, "a pure world-vertical rate leaves the tilt unchanged: d(b3.e_z)/dt = 0");
            // the thrust axis's tilt off the vertical: 60 deg at roll 0, acos(cos 60 cos 20) at roll 20
            near(d_b3.norm(), std::abs(world) * b3.head<2>().norm(), 1e-12, "...and precesses the thrust axis at |world| sin(tilt)");
            if (phi == 0.0)
                near(d_b3.norm(), std::abs(world) * std::sin(60.0 * DEG), 1e-12, "at roll 0 the tilt is the pitch: |world| sin 60 deg");
            // the same from the published rates: the hold-off command's d(b3)/dt plus the hold's
            const Eigen::Vector3d d_on = (R * rates(q1)).cross(b3), d_off = (R * rates(q0)).cross(b3);
            near((d_on - d_off).dot(EZ), 0.0, 1e-15, "from the published rates: the hold adds no tilt rate");
        }
        // (c) the thrust-axis part alone (fraction 1, the camera 40 deg off the thrust axis where
        //     |sens| >= 0.5): the published difference minus the world part is a rotation about the
        //     thrust axis - the thrust-axis rate 0 exactly - and turns the camera azimuth at twist x sens
        {
            const Eigen::Matrix3d R = rpy(0.0, 30.0 * DEG, 0.0);
            const Eigen::Vector3d b3 = R.col(2);
            AdvancedHybridController off = flight_controller(), on = held(Hold{2.0, 1.0, 0.0});
            Frame f;
            f.R = R;
            f.camera_el = 20.0 * DEG;
            const std::vector<double> q0 = tick(off, 0.0, f, observer_active(2.0)), q1 = tick(on, 0.0, f, observer_active(2.0));
            require(std::abs(q0[1]) < 2.9 && std::abs(q0[2]) < 2.9 && std::abs(q1[1]) < 2.99 && std::abs(q1[2]) < 2.99 &&
                    std::abs(q1[3]) < YAW_LIM + 2.0 - 1e-3, "this check wants no clamp binding");
            const auto &d = on.last_debug_;
            require(std::abs(d.yaw_hold_sens) >= 0.5 && std::abs(d.yaw_hold_twist) > 0.1,
                    "this check wants the camera well off the thrust axis and the thrust-axis part acting");
            require(d.yaw_hold_world == 0.0, "the fraction 1: nothing goes to the world-vertical part");
            const Eigen::Vector3d twist_part = R * (rates(q1) - rates(q0)) - EZ * d.yaw_hold_world;   // in the world
            near3(twist_part, b3 * d.yaw_hold_twist, 1e-12, "the thrust-axis part is a rotation about the measured thrust axis");
            near((twist_part.cross(b3)).norm(), 0.0, 1e-15, "a rotation about the thrust axis leaves the thrust axis exactly fixed");
            const double c_hor2 = std::cos(f.camera_el) * std::cos(f.camera_el);
            const Eigen::Vector3d c_w = cameraAxis(boresightOf(f), f.camera_el);
            const Eigen::Vector3d y_b = R.col(1);
            near(d.yaw_hold_sens, cameraAzimuthRate(b3, c_w, y_b, c_hor2, MAX_BODY), 1e-15, "sens is the camera azimuth's sensitivity to the thrust axis");
            near(cameraAzimuthRate(twist_part, c_w, y_b, c_hor2, MAX_BODY), d.yaw_hold_twist * d.yaw_hold_sens, 1e-12,
                 "the camera azimuth rate under the thrust-axis part alone is twist x sens");
            near(cameraAzimuthFiniteDifference(c_w, y_b, twist_part, MAX_BODY), d.yaw_hold_twist * d.yaw_hold_sens,
                 1e-9 * std::abs(d.yaw_hold_twist * d.yaw_hold_sens), "...as the camera's central difference under it");
            // what the thrust-axis part leaves is the Tikhonov remainder, swing x g0^2 / (sens^2 + g0^2),
            // and with the fraction 1 nothing else acts: the camera azimuth rate under the whole
            // command is that remainder
            near(cameraAzimuthRate(R * rates(q1), c_w, y_b, c_hor2, MAX_BODY),
                 d.yaw_hold_swing * 0.0625 / (d.yaw_hold_sens * d.yaw_hold_sens + 0.0625), 1e-12,
                 "the fraction 1: the camera azimuth rate under the whole command is the Tikhonov remainder of the swing");
        }
        // (d) the two parts together (the fraction 0.5, budget 2.0): the thrust-axis part for half
        //     the swing, the world-vertical part - a rotation about the world vertical - for what is
        //     left, and the camera azimuth rate under the whole command is 0
        {
            const Eigen::Matrix3d R = rpy(0.0, 30.0 * DEG, 0.0);
            AdvancedHybridController off = flight_controller(), on = held(Hold{2.0, 0.5, 0.0});
            Frame f;
            f.R = R;
            f.camera_el = 20.0 * DEG;
            const std::vector<double> q0 = tick(off, 0.0, f, observer_active(2.0)), q1 = tick(on, 0.0, f, observer_active(2.0));
            const auto &d = on.last_debug_;
            require(std::isfinite(d.yaw_hold_swing) && std::abs(d.yaw_hold_twist) > 0.05 && std::abs(d.yaw_hold_world) > 0.05,
                    "this check wants both parts acting");
            const double resid = d.yaw_hold_swing + d.yaw_hold_twist * d.yaw_hold_sens;
            require(std::abs(resid) <= 1.0, "this check wants what the thrust-axis part leaves within the world part's budget (1 - frac) x B");
            near(d.yaw_hold_world, worldPart(resid, 1.0), 1e-15, "the world part: what the thrust-axis part left, within (1 - frac) x budget");
            near3(rates(q1) - rates(q0), R.transpose() * (EZ * d.yaw_hold_world) + EZ * d.yaw_hold_twist, 1e-12,
                 "the two parts join: the world-vertical one mapped like every heading term, the thrust-axis one as the body's z");
            const double c_hor2 = std::cos(f.camera_el) * std::cos(f.camera_el);
            const Eigen::Vector3d c_w = cameraAxis(boresightOf(f), f.camera_el);
            near(cameraAzimuthRate(R * rates(q1), c_w, R.col(1), c_hor2, MAX_BODY), 0.0, 1e-12,
                 "no heading error: the camera azimuth rate under the whole command is 0");
        }
    }

    // The thrust-axis part: twist = clamp(-swing sens / (sens^2 + 0.0625), +-B) x fade, bounded by
    // |swing| / 0.5 (g0 = 0.25: sens / (sens^2 + g0^2) peaks at 1 / (2 g0)), continuous where the
    // camera crosses the thrust axis, zero there.
    void test_the_twist_part()
    {
        // the form and its bound over attitudes and camera positions; the clamp at a small budget
        int exercised = 0;
        for (double theta : {20.0, 30.0, 45.0, 60.0}) {
            for (double el : {-10.0, 5.0, 20.0, 35.0, 50.0}) {
                for (double B : {2.0, 0.1}) {
                    const Eigen::Matrix3d R = rpy(10.0 * DEG, theta * DEG, 0.0);
                    AdvancedHybridController on = held(Hold{B, 1.0, 0.0});
                    Frame f;
                    f.R = R;
                    f.camera_el = el * DEG;
                    for (int i = 0; i < 3; ++i)
                        (void)tick(on, i * 0.01, f, observer_active(2.0));
                    const auto &d = on.last_debug_;
                    if (!std::isfinite(d.yaw_hold_swing) || std::abs(d.yaw_hold_swing) < 0.05 || std::abs(d.yaw_hold_sens) < 0.05)
                        continue;
                    ++exercised;
                    const double fade = std::max(0.0, std::min(1.0, (std::cos(f.camera_el) * std::cos(f.camera_el) - 0.1) / 0.1));
                    const double want = std::max(-B, std::min(B, -d.yaw_hold_swing * d.yaw_hold_sens / (d.yaw_hold_sens * d.yaw_hold_sens + 0.0625))) * fade;
                    char message[160];
                    std::snprintf(message, sizeof(message), "theta %.0f el %.0f B %.1f:", theta, el, B);
                    near(d.yaw_hold_twist, want, 1e-15, message);
                    require(std::abs(d.yaw_hold_twist) <= std::abs(d.yaw_hold_swing) / 0.5 * fade + 1e-15,
                            "the thrust-axis part never exceeds |swing| / (2 g0) x fade");
                    require(d.yaw_hold_world == 0.0, "the fraction 1: nothing goes to the world-vertical part, whatever is left of the swing");
                    if (B == 0.1)
                        require(std::abs(d.yaw_hold_twist) == 0.1 * fade, "a budget below the Tikhonov part clamps it at the budget");
                }
            }
        }
        require(exercised >= 24, "the twist form must be exercised broadly");
        // the continuity across the camera-on-thrust-axis attitude: 60 deg nose-down, roll 0, the
        // camera's elevation swept through 30 deg (where it sits on the thrust axis, sens = 0) in
        // steps of 0.1 deg; a hard floor on |sens| would step the part by 4 |swing| >= 0.4 rad/s there
        const Eigen::Matrix3d R = rpy(0.0, 60.0 * DEG, 0.0);
        double prev = NaN, prev_sens = NaN, max_step = 0.0, min_swing = 1e9, max_swing = 0.0, sens_before = NaN, sens_after = NaN;
        int sign_changes = 0;
        for (int k = 0; k <= 100; ++k) {
            const double el = (25.0 + 0.1 * k) * DEG;
            AdvancedHybridController on = held(Hold{1.0, 1.0, 0.0});
            Frame f;
            f.R = R;
            f.az_bore = 0.0;
            f.camera_el = el;
            for (int i = 0; i < 10; ++i)
                (void)tick(on, i * 0.01, f, observer_active(0.6));
            const auto &d = on.last_debug_;
            require(std::isfinite(d.yaw_hold_swing), "the sweep is inside the fade's range");
            min_swing = std::min(min_swing, std::abs(d.yaw_hold_swing));
            max_swing = std::max(max_swing, std::abs(d.yaw_hold_swing));
            if (std::isfinite(prev)) {
                max_step = std::max(max_step, std::abs(d.yaw_hold_twist - prev));
                if (prev_sens * d.yaw_hold_sens < 0.0)
                    ++sign_changes;
            }
            prev = d.yaw_hold_twist;
            prev_sens = d.yaw_hold_sens;
            if (k == 49) sens_before = d.yaw_hold_sens;
            if (k == 51) sens_after = d.yaw_hold_sens;
            if (k == 50) {
                // ON the thrust axis: the sensitivity is 0, the thrust-axis part 0, and with the
                // fraction 1 the world part is 0 too - the swing is let go there (only a rotation
                // about the world vertical could hold the camera on the thrust axis, and that one
                // turns the thrust vector with it); with the fraction 0 the world part takes the
                // whole swing (the quarantine's form)
                near(d.yaw_hold_sens, 0.0, 1e-12, "the camera on the thrust axis: no sensitivity to a rotation about it");
                near(d.yaw_hold_twist, 0.0, 1e-12, "the camera on the thrust axis: no thrust-axis part (a floor on |sens| would leave 4 x swing)");
                require(d.yaw_hold_world == 0.0, "the camera on the thrust axis, the fraction 1: the swing is let go");
                AdvancedHybridController vertical = held(Hold{1.0, 0.0, 0.0});
                Frame g2;
                g2.R = R;
                g2.az_bore = 0.0;
                g2.camera_el = el;
                for (int i = 0; i < 10; ++i)
                    (void)tick(vertical, i * 0.01, g2, observer_active(0.6));
                near(vertical.last_debug_.yaw_hold_world, worldPart(vertical.last_debug_.yaw_hold_swing, 1.0), 1e-15,
                     "the camera on the thrust axis, the fraction 0: the world part takes the whole swing");
            }
        }
        require(max_swing > 0.1 && min_swing > 0.05 && max_swing < 0.6,
                "this check wants a swing of 0.05-0.6 rad/s through the sweep (a floor on |sens| would step by 4x that; the Tikhonov slope x 0.1 deg stays under 0.02)");
        require(sign_changes == 1 && sens_before > 0.0 && sens_after < 0.0, "the sweep must cross the thrust axis once (sens changes sign)");
        require(max_step < 0.02, "the thrust-axis part must be continuous where the camera crosses the thrust axis (|d twist| < 0.02 rad/s per 0.1 deg)");
        std::printf("      twist sweep: |swing| %.2f-%.2f rad/s, largest step %.4f rad/s per 0.1 deg\n", min_swing, max_swing, max_step);
    }

    void test_the_zenith_fade()
    {
        // the camera 55 deg up: no fade; 65 deg: cos^2 0.179 -> fade 0.79; 72 deg: cos^2 0.096 -> off,
        // and the commands the hold-off controller's
        const Eigen::Matrix3d R = rpy(0.0, 60.0 * DEG, 0.0);
        for (double el : {55.0, 65.0, 72.0}) {
            AdvancedHybridController off = flight_controller(), on = held(Hold{2.0, 0.0, 0.0});
            Frame f;
            f.R = R;
            f.camera_el = el * DEG;
            const std::vector<double> q0 = tick(off, 0.0, f, observer_active(2.0)), q1 = tick(on, 0.0, f, observer_active(2.0));
            const auto &d = on.last_debug_;
            const double c_hor2 = std::cos(f.camera_el) * std::cos(f.camera_el);
            const double fade = std::max(0.0, std::min(1.0, (c_hor2 - 0.1) / 0.1));
            char message[120];
            std::snprintf(message, sizeof(message), "camera %.0f deg:", el);
            near(d.yaw_hold_fade, fade, 1e-15, message);
            if (el == 65.0) {
                require(fade > 0.5 && fade < 1.0, "this check wants the fade partly on at 65 deg");
                near(d.yaw_hold_fade, 0.786, 1e-3, "65 deg of camera elevation: the fade is 0.786");
            }
            if (el == 72.0) {
                require(std::isnan(d.yaw_hold_swing) && d.yaw_hold_twist == 0.0 && d.yaw_hold_world == 0.0 && d.yaw_hold_sens == 0.0,
                        "past the fade: swing NaN, no parts");
                require(q1 == q0, "past the fade the commands are the hold-off controller's");
                continue;
            }
            require(std::isfinite(d.yaw_hold_swing) && std::abs(d.yaw_hold_swing) > 0.5, "this check wants a real swing");
            near(d.yaw_hold_world, worldPart(d.yaw_hold_swing, 2.0) * fade, 1e-15, "world = the world part of the swing (in full here) x fade");
            near(d.yaw_hold_world, -d.yaw_hold_swing * fade, 1e-15, "...which is -swing x fade with the budget above the swing");
            near3(rates(q1) - rates(q0), R.transpose() * (EZ * d.yaw_hold_world), 1e-15, "and that, as a rotation about the world vertical, is the whole difference");
        }
        // the fade scales the let-go too: a budget below the swing at 65 deg gives the let-go value
        // x fade - neither the unfaded value nor the bare budget
        Frame f;
        f.R = R;
        f.camera_el = 65.0 * DEG;
        AdvancedHybridController probe = held(Hold{20.0, 0.0, 0.0});
        (void)tick(probe, 0.0, f, observer_active(2.0));
        const double swing = probe.last_debug_.yaw_hold_swing;
        require(std::isfinite(swing) && std::abs(swing) > 0.3, "this check wants a real swing at 65 deg");
        // the budget at half the swing: twice the budget, the middle of the let-go (B / 2)
        const double B = 0.5 * std::abs(swing);
        AdvancedHybridController on = held(Hold{B, 0.0, 0.0});
        (void)tick(on, 0.0, f, observer_active(2.0));
        near(on.last_debug_.yaw_hold_fade, holdFade(f.camera_el), 1e-15, "the fade at 65 deg");
        near(on.last_debug_.yaw_hold_world, worldPart(swing, B) * on.last_debug_.yaw_hold_fade, 1e-15,
             "the let-go is taken before the fade: world = worldPart(swing, B) x fade");
        near(on.last_debug_.yaw_hold_world, -std::copysign(0.5 * B, swing) * on.last_debug_.yaw_hold_fade, 1e-15,
             "...at twice the budget that is B / 2 against the swing, times the fade");
        require(std::abs(on.last_debug_.yaw_hold_world) > 0.0 && std::abs(on.last_debug_.yaw_hold_world) < B * on.last_debug_.yaw_hold_fade,
                "beyond the budget: something of the budget, not all of it");
        // the fade scales the thrust-axis part as well (fraction 1, the budget above it): the
        // Tikhonov form of the swing and the sensitivity, times the fade
        AdvancedHybridController twist = held(Hold{20.0, 1.0, 0.0});
        (void)tick(twist, 0.0, f, observer_active(2.0));
        const auto &td = twist.last_debug_;
        require(std::isfinite(td.yaw_hold_swing) && std::abs(td.yaw_hold_swing) > 0.3 && std::abs(td.yaw_hold_sens) > 0.2,
                "this check wants a real swing and a real sensitivity at 65 deg");
        const double sens = td.yaw_hold_sens;
        near(td.yaw_hold_twist,
             -td.yaw_hold_swing * sens / (sens * sens + 0.0625) * td.yaw_hold_fade, 1e-15,
             "the thrust-axis part: -swing x sens / (sens^2 + 0.25^2), times the fade");
        require(std::abs(td.yaw_hold_twist) < 20.0, "this check wants the budget above the thrust-axis part");
    }

    void test_the_lateral_slew_cap()
    {
        // the lateral demand steps at tick 10 (a_az 0 -> 18): the lateral reference slews at the cap
        const auto stepped = [](int i) { return (i < 10) ? 0.0 : 18.0; };
        // with the cap 0.5 and the observer active: 0.5 rad/s x dt a tick, the forward reference
        // keeps the common governor (identical to the uncapped one, and faster than the cap)
        {
            AdvancedHybridController off = flight_controller(), on = held(Hold{0.0, 0.0, 0.5});
            double prev_left = NaN, prev_fwd = NaN;
            int capped = 0, forward_faster = 0;
            for (int i = 0; i < 40; ++i) {
                Frame f;
                f.camera_el = 40.0 * DEG;
                const LesoInput leso = observer_active(stepped(i));
                const std::vector<double> q0 = tick(off, i * 0.01, f, leso), q1 = tick(on, i * 0.01, f, leso);
                const auto &d = on.last_debug_;
                // the first tick has no previous reference to slew from: the common governor's is reported
                near(d.lateral_rate, (i == 0) ? MAX_ATT : 0.5, 1e-15, "observer active, cap 0.5: last_debug_.lateral_rate is the cap in force");
                require(q1[0] == q0[0], "the thrust is not the lateral cap's business");
                require(d.tilt_fwd == off.last_debug_.tilt_fwd, "the forward reference keeps the common governor: the lateral cap does not hold it back");
                if (i >= 11) {
                    const double d_left = d.tilt_left - prev_left, d_fwd = d.tilt_fwd - prev_fwd;
                    require(d_left <= 0.5 * 0.01 + 1e-12 && d_left >= -1e-12, "the lateral reference moves at most cap x dt a tick");
                    require(std::abs(d_fwd) <= MAX_ATT * 0.01 + 1e-12, "...the forward reference at most max_att_rate x dt");
                    if (i <= 30) {
                        near(d_left, 0.005, 1e-12, "the demand exceeds the cap: exactly cap x dt a tick");
                        ++capped;
                        if (std::abs(d_fwd) > 0.005)
                            ++forward_faster;
                    }
                }
                prev_left = d.tilt_left;
                prev_fwd = d.tilt_fwd;
            }
            require(capped >= 15 && forward_faster >= 5, "this check wants the cap binding and the forward reference moving faster than it");
            // a tick with dt <= 0: the slew block does not run, and the cap in force is reported as
            // the common governor's
            Frame f;
            f.camera_el = 40.0 * DEG;
            (void)tick(on, 39.0 * 0.01, f, observer_active(18.0));
            near(on.last_debug_.lateral_rate, MAX_ATT, 1e-15, "a tick with dt <= 0 reports max_att_rate");
        }
        // the observer inactive: the cap does not act (the bearing-rate law's lateral demand, 2 rad/s)
        {
            AdvancedHybridController off = flight_controller(), on = held(Hold{0.0, 0.0, 0.5});
            double prev_left = NaN;
            int common = 0;
            for (int i = 0; i < 40; ++i) {
                Frame f;
                f.camera_el = NaN;
                f.los_rate = (i < 10) ? 0.0 : 0.3;
                const std::vector<double> q0 = tick(off, i * 0.01, f), q1 = tick(on, i * 0.01, f);
                near(on.last_debug_.lateral_rate, MAX_ATT, 1e-15, "observer inactive: the cap in force is max_att_rate");
                require(q1 == q0, "observer inactive: the cap changes no command");
                if (i >= 11) {
                    const double d_left = on.last_debug_.tilt_left - prev_left;
                    if (d_left > 0.005 + 1e-12)
                        ++common;
                }
                prev_left = on.last_debug_.tilt_left;
            }
            require(common >= 10, "this check wants the lateral reference running faster than 0.5 rad/s while the observer is inactive");
        }
        // lateral_rate_max 0: the commands equal the hold-off controller's
        {
            AdvancedHybridController off = flight_controller(), on = held(Hold{0.0, 0.0, 0.0});
            for (int i = 0; i < 40; ++i) {
                Frame f;
                f.camera_el = 40.0 * DEG;
                require(tick(off, i * 0.01, f, observer_active(stepped(i))) == tick(on, i * 0.01, f, observer_active(stepped(i))),
                        "lateral_rate_max 0: the former law");
                near(on.last_debug_.lateral_rate, MAX_ATT, 1e-15, "lateral_rate_max 0: max_att_rate reported");
            }
        }
    }

    void test_the_settings_are_validated()
    {
        typedef void (AdvancedHybridController::*Setter)(double);
        struct Case { Setter setter; const char *message; std::vector<double> bad; };
        const Case cases[] = {
            {&AdvancedHybridController::set_yaw_hold_rate_max, "yaw hold rate must be finite and nonnegative", {-1.0, NaN, std::numeric_limits<double>::infinity()}},
            {&AdvancedHybridController::set_yaw_hold_twist_frac, "yaw hold twist fraction must be finite", {NaN, std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}},
            {&AdvancedHybridController::set_lateral_rate_max, "lateral rate must be finite and nonnegative", {-1.0, NaN, std::numeric_limits<double>::infinity()}},
        };
        for (const Case &k : cases) {
            for (double bad : k.bad) {
                AdvancedHybridController c = flight_controller();
                bool thrown = false;
                try {
                    (c.*k.setter)(bad);
                } catch (const std::invalid_argument &exc) {
                    thrown = true;
                    require(std::string(exc.what()) == k.message, "the refusal must carry the header's message");
                }
                char message[160];
                std::snprintf(message, sizeof(message), "%s: a non-finite or negative setting is refused", k.message);
                require(thrown, message);
            }
        }
        // the fraction is clamped to [0, 1], not refused: 1.7 flies as 1.0, -0.3 as 0.0
        const Eigen::Matrix3d R = rpy(0.0, 30.0 * DEG, 0.0);
        Frame f;
        f.R = R;
        f.camera_el = 20.0 * DEG;
        AdvancedHybridController one = held(Hold{2.0, 1.0, 0.0}), above = held(Hold{2.0, 0.0, 0.0}), zero = held(Hold{2.0, 0.0, 0.0}), below = held(Hold{2.0, 0.0, 0.0});
        above.set_yaw_hold_twist_frac(1.7);
        below.set_yaw_hold_twist_frac(-0.3);
        std::vector<double> q1, q2, q0, qm;
        for (int i = 0; i < 3; ++i) {
            q1 = tick(one, i * 0.01, f, observer_active(2.0));
            q2 = tick(above, i * 0.01, f, observer_active(2.0));
            q0 = tick(zero, i * 0.01, f, observer_active(2.0));
            qm = tick(below, i * 0.01, f, observer_active(2.0));
            near(one.last_debug_.yaw_hold_twist, above.last_debug_.yaw_hold_twist, 0.0, "fraction 1.7 flies as 1.0");
            near(below.last_debug_.yaw_hold_sens, 0.0, 0.0, "fraction -0.3 asks no sensitivity: as 0.0");
            near(below.last_debug_.yaw_hold_twist, 0.0, 0.0, "fraction -0.3: no thrust-axis part");
        }
        require(q1 == q2 && q0 == qm && q1 != q0, "the clamped fractions fly as 1.0 and 0.0 (which differ here)");
    }

    // What an adversarial review of the hold's tests found untested by behaviour (2026-12-29): the
    // world part's budget and let-go at an intermediate fraction, the thrust-axis clamp at that
    // fraction, the body-z rail's min with max_body_rate, the roll/pitch re-clamp after the join,
    // and the joint-rate clamp's scale at the hold's two calls.
    void test_the_parts_the_review_found_untested()
    {
        // (a) the fraction 0.5 with both budgets binding: 30 deg nose-down, the camera 50 deg up,
        //     a small lateral demand (the swing 1.33 rad/s, the sensitivity 0.27). The thrust-axis
        //     part is clamped at the BUDGET (not at half of it), and the world part judges what it
        //     left within (1 - frac) x budget: the let-go of the remainder, not of the whole swing,
        //     and not with another budget
        {
            const Eigen::Matrix3d R = rpy(0.0, 30.0 * DEG, 0.0);
            Frame f;
            f.R = R;
            f.camera_el = 50.0 * DEG;
            AdvancedHybridController on = held(Hold{1.0, 0.5, 0.0});
            (void)tick(on, 0.0, f, observer_active(2.0));
            const auto &d = on.last_debug_;
            require(std::abs(d.yaw_hold_swing) > 0.5 && std::abs(d.yaw_hold_sens) > 0.2,
                    "this check wants a real swing and a real sensitivity");
            const double tikhonov = -0.5 * d.yaw_hold_swing * d.yaw_hold_sens / (d.yaw_hold_sens * d.yaw_hold_sens + 0.0625);
            require(std::abs(tikhonov) > 1.2 && std::abs(tikhonov) < 2.0, "this check wants the thrust-axis part well above its clamp");
            near(d.yaw_hold_twist, std::copysign(1.0, tikhonov), 1e-15,
                 "the thrust-axis clamp is the budget itself at the fraction 0.5, not half of it");
            const double resid = d.yaw_hold_swing + d.yaw_hold_twist * d.yaw_hold_sens;
            require(resid > 0.5 && resid < 1.5, "this check wants the remainder in the let-go at (1 - frac) x budget");
            near(d.yaw_hold_world, worldPart(resid, 0.5), 1e-15,
                 "the world part: what the thrust-axis part left, within (1 - frac) x budget");
            require(std::abs(d.yaw_hold_world - worldPart(resid, 0.75)) > 0.1,
                    "...not the value a (1 - frac^2) x budget would give");
            require(std::abs(d.yaw_hold_world - worldPart(d.yaw_hold_swing, 0.5)) > 0.1,
                    "...and not the let-go of the whole swing");
        }
        // (b) the body-z rail grows by the budget but never past max_body_rate: a budget far above
        //     it, level, the camera 50 deg up, the lateral demand at its clamp
        {
            Frame f;
            f.camera_el = 50.0 * DEG;
            AdvancedHybridController on = held(Hold{7.0, 0.0, 0.0});
            const std::vector<double> q = tick(on, 0.0, f, observer_active(18.0));
            const double world = on.last_debug_.yaw_hold_world;
            require(std::abs(world) > MAX_BODY + 0.5, "this check wants the world part beyond max_body_rate");
            near(q[3], std::copysign(MAX_BODY, world), 1e-12,
                 "the grown body-z rail is min(max_body_rate, yaw_lim + B): the budget never lifts the body clamp");
        }
        // (c) roll and pitch are re-clamped after the join: 50 deg of bank, the camera 65 deg up
        //     (the fade 0.79), a budget of 20 - the hold's p/q component aligns with the tilt
        //     channel's, and their sum passes max_body_rate before the re-clamp
        {
            const Eigen::Matrix3d R = rpy(-50.0 * DEG, 5.0 * DEG, 0.0);
            AdvancedHybridController off = flight_controller(), on = held(Hold{20.0, 0.0, 0.0});
            Frame f;
            f.R = R;
            f.camera_el = 65.0 * DEG;
            const std::vector<double> q0 = tick(off, 0.0, f, observer_active(18.0)), q1 = tick(on, 0.0, f, observer_active(18.0));
            const double world = on.last_debug_.yaw_hold_world;
            require(std::abs(q0[2] + world * R(2, 1)) > MAX_BODY + 0.1, "this check wants the pre-clamp pitch sum beyond max_body_rate");
            near(q1[2], std::copysign(MAX_BODY, q0[2] + world * R(2, 1)), 1e-12,
                 "roll and pitch are re-clamped at max_body_rate after the hold joins");
        }
        // (d) the joint-rate clamp's scale at the hold's two calls is 3 x max_body_rate, not the
        //     attitude reference's max_att_rate: 60 deg of bank, 44 deg nose-down, the camera on
        //     the horizon, the lateral demand at its clamp and a hard axial brake. The tilt
        //     channel's unclamped rotation there asks a regularised joint rate above 6 rad/s -
        //     inside the body clamp's 9, beyond max_att_rate's - and the swing is the one computed
        //     with the body clamp
        {
            const Eigen::Matrix3d R = rpy(60.0 * DEG, 44.0 * DEG, 0.0);
            AdvancedHybridController on = held(Hold{2.0, 0.0, 0.0});
            Frame f;
            f.R = R;
            f.camera_el = 0.0;
            f.v_fwd = 40.0;
            (void)tick(on, 0.0, f, observer_active(18.0));
            const auto &d = on.last_debug_;
            // the tilt channel's rotation as the controller forms it: K_att x the geodesic from the
            // measured thrust axis onto the reference, before any body clamp
            const Eigen::Vector3d z_meas = R.col(2), z_cmd = thrustReference(on, boresightOf(f));
            const Eigen::Vector3d cr = z_meas.cross(z_cmd);
            require(cr.norm() > 1e-6, "this check wants a tilt error");
            const Eigen::Vector3d omega = (K_ATT * std::atan2(cr.norm(), z_meas.dot(z_cmd)) / cr.norm()) * cr;
            const Eigen::Vector3d c_w = cameraAxis(boresightOf(f), 0.0);
            const Eigen::Vector3d y_b = R.col(1);
            const double authority = y_b.cross(c_w)(2);
            const double w_s = -omega.cross(c_w)(2) * authority / (authority * authority + 0.04);
            require(std::abs(w_s) > 3.0 * MAX_ATT && std::abs(w_s) < 3.0 * MAX_BODY,
                    "this check wants the regularised joint rate between the two clamps");
            near(d.yaw_hold_swing, cameraAzimuthRate(omega, c_w, y_b, 1.0, MAX_BODY), 1e-12,
                 "the joint-rate clamp at the hold's calls is 3 x max_body_rate");
            require(std::abs(d.yaw_hold_swing - cameraAzimuthRate(omega, c_w, y_b, 1.0, MAX_ATT)) > 0.1,
                    "...which the max_att_rate scale would change");
        }
    }

    // The hard case: 60 deg nose-down, the camera on the thrust axis (the swing all on p sin(theta)),
    // the thrust-axis error grown to 20 deg by the reference's 2 rad/s slew, budget 1.0, fraction 0.
    // Roll and pitch stay inside max_body_rate: the hold's p/q component anti-aligns with the tilt
    // channel's - their sum is smaller in magnitude than the tilt part alone.
    void test_roll_and_pitch_stay_inside_the_body_clamp_in_the_hard_case()
    {
        const Eigen::Matrix3d R = rpy(0.0, 60.0 * DEG, 0.0);
        const Eigen::Vector3d b3 = R.col(2);
        int at_twenty = 0;
        for (double a_az : {12.0, 14.0, 18.0}) {
            AdvancedHybridController off = flight_controller(), on = held(Hold{1.0, 0.0, 0.0});
            int checked = 0;
            for (int i = 0; i < 40; ++i) {
                Frame f;
                f.R = R;
                f.camera_el = 30.0 * DEG;
                const LesoInput leso = observer_active((i < 5) ? 0.0 : a_az);
                const double t = i * 0.01;
                const std::vector<double> q0 = tick(off, t, f, leso), q1 = tick(on, t, f, leso);
                const Eigen::Vector3d z_cmd = thrustReference(off, boresightOf(f));
                const double error_deg = std::atan2(b3.cross(z_cmd).norm(), b3.dot(z_cmd)) / DEG;
                const double world = on.last_debug_.yaw_hold_world;
                require(std::abs(world) <= 1.0 + 1e-15, "the world part never exceeds the budget");
                require(std::abs(q1[1]) < 3.0 && std::abs(q1[2]) < 3.0, "|p|, |q| < max_body_rate after the hold joins");
                if (i >= 5 && std::abs(world) > 0.1) {
                    const Eigen::Vector2d tilt(q0[1], q0[2]), hold(q1[1] - q0[1], q1[2] - q0[2]);
                    require(tilt.dot(hold) < 0.0, "the hold's p/q component anti-aligns with the tilt channel's");
                    require((tilt + hold).norm() < tilt.norm(), "their sum is smaller in magnitude than the tilt part alone");
                    if (error_deg > 18.0 && error_deg < 22.0)
                        ++at_twenty;
                    ++checked;
                }
            }
            char message[160];
            std::snprintf(message, sizeof(message), "a_az %.0f: this check wants the hold acting on most ticks", a_az);
            require(checked >= 30, message);
        }
        require(at_twenty >= 1, "this check wants the thrust-axis error passing through 20 deg");
    }
}

int main()
{
    const struct { const char *name; void (*fn)(); } tests[] = {
        {"off is the law as before", test_off_is_the_law_as_before},
        {"cameraAzimuthRate is the quarantine's arithmetic", test_camera_azimuth_rate_is_the_quarantine_s_arithmetic},
        {"the hold acts only once the observer is active", test_the_hold_acts_only_once_the_observer_is_active},
        {"the hold is the quarantine's form", test_the_hold_is_the_quarantine_s_form},
        {"the error law keeps its rail", test_the_error_law_keeps_its_rail},
        {"spec Test 2 kinematics at 60 deg nose-down", test_spec_test_2_kinematics_at_60_deg_nose_down},
        {"the thrust-axis part", test_the_twist_part},
        {"the zenith fade", test_the_zenith_fade},
        {"the lateral slew cap", test_the_lateral_slew_cap},
        {"the settings are validated", test_the_settings_are_validated},
        {"roll and pitch stay inside the body clamp in the hard case", test_roll_and_pitch_stay_inside_the_body_clamp_in_the_hard_case},
        {"the parts the review found untested", test_the_parts_the_review_found_untested},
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
    if (failed == 0)
        std::printf("controller_camera_hold_test: ALL PASS\n");
    return failed ? 1 : 0;
}
