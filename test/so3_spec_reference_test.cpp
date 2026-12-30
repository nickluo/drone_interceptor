// The spec's SO(3) law (doc/so3_decoupled_control_spec.md) as a test-only reference (test/so3_spec_reference.h),
// against closed forms and against the flying two-channel law's tail, with numbers a reader can run.
// The project decided not to fly the spec's literal law; this test is the evidence:
//  1. the reference's own math is right (vee, R_c0_b == the node's R_b2c_base_^T, the back-projection
//     == the node's pixelToLosNav, R_d a rotation, e_R == sin(theta) axis, -K e_R converges,
//     omega_ff == psi_dot R^T e_z) - so that what follows is the spec's law and not a typo;
//  2. the spec's Test 2 (60 deg nose-down, a_des constant, a 30 deg heading step) as a closed loop
//     with a rigid body carrying the vehicle's camera on a pitch joint that holds the camera's world
//     elevation: the verbatim law against the boresight-referenced variant against the flying tail
//     (rail 0.15) without and with the camera-azimuth hold (B 0.6, 1.0). Measured on both sides the
//     physics forces a choice between: the CAMERA azimuth error (pointing) and the thrust-axis
//     deviation (the lateral law's authority), plus the image roll and the body rates;
//  3. what the spec's only extra term - the twist about b3d - does to THIS seeker: the camera azimuth
//     rate per rad/s of twist and the image roll rate, for the camera 45/60/75/90 deg above the nose
//     at 60 deg nose-down, against the finite difference of the joint model (cameraAzimuthRate is
//     exact for it);
//  4. the restated flying tail IS the flying tail: its tilt part is tiltChannelRates bit for bit and,
//     tick by tick, its rates are those of AdvancedHybridController::compute_control on the same
//     inputs (the reference z_cmd reconstructed from last_debug_), with the hold off and on.
//
// g++ -std=c++17 -O1 -Wall -Wextra -Wno-unused-parameter -I/usr/include/eigen3 test/so3_spec_reference_test.cpp -o /tmp/so3_spec_reference_test && /tmp/so3_spec_reference_test
#include "../src/advanced_hybrid_controller.h"
#include "so3_spec_reference.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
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
            std::snprintf(buffer, sizeof(buffer), "%s (got %.9g, want %.9g)", message, got, want);
            throw std::runtime_error(buffer);
        }
    }

    constexpr double DEG = M_PI / 180.0;
    constexpr double G = 9.80665;
    constexpr double K_ATT = 5.0;        // the profile's attitude gain
    constexpr double K_YAW = 5.0;        // the profile's heading gain
    constexpr double RAIL = 0.15;        // controller.max_yaw_rate: the body-z rail of the heading error law
    constexpr double MAX_BODY = 3.0;     // the profile's body-rate clamp
    constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
    // The camera of the profile (1920 x 1200, fov 71.51 deg): fx = fy, the horizontal half-FOV 36 deg.
    constexpr double FX = 960.0 / std::tan(71.51 * DEG / 2.0);

    // The node's FLU(body)->RDF(cam) extrinsic (interceptor_node.cpp: R_b2c_base_, "a frame convention").
    Eigen::Matrix3d node_R_b2c_base()
    {
        Eigen::Matrix3d R;
        R << 0.0, -1.0, 0.0,
             0.0, 0.0, -1.0,
             1.0, 0.0, 0.0;
        return R;
    }

    // ZYX attitude: roll about x, pitch about y (NOSE-DOWN positive), yaw about z; body FLU -> world ENU.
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

    double angle_between(const Eigen::Matrix3d &A, const Eigen::Matrix3d &B)
    {
        const Eigen::Matrix3d E = A.transpose() * B;
        return std::acos(clamp(0.5 * (E.trace() - 1.0), -1.0, 1.0));
    }

    // log of a rotation: the rotation vector (the inverse of so3_spec::exp_so3).
    Eigen::Vector3d log_so3(const Eigen::Matrix3d &R)
    {
        const double a = std::acos(clamp(0.5 * (R.trace() - 1.0), -1.0, 1.0));
        if (a < 1e-12)
            return Eigen::Vector3d::Zero();
        return (a / (2.0 * std::sin(a))) * so3_spec::vee(R - R.transpose());
    }

    std::mt19937 &rng()
    {
        static std::mt19937 engine(20261229u);
        return engine;
    }

    Eigen::Matrix3d random_rotation(double max_angle = 170.0 * DEG)
    {
        std::normal_distribution<double> gauss(0.0, 1.0);
        std::uniform_real_distribution<double> angle(0.0, max_angle);
        Eigen::Vector3d v(gauss(rng()), gauss(rng()), gauss(rng()));
        v.normalize();
        return so3_spec::exp_so3(angle(rng()) * v);
    }

    double nose_azimuth(const Eigen::Matrix3d &R)
    {
        return std::atan2(R(1, 0), R(0, 0));
    }

    // The node's pixel path for a camera published as /fpv/gimbal does it: q_C_W in the FLU camera
    // frame, converted to RDF at intake (gimbal_callback), then the synthetic R_b2c = q^T R_b2n and
    // pixelToLosNav. R_c2w_flu: camera FLU -> world.
    Eigen::Vector3d node_sight_line(double u, double v, const Eigen::Matrix3d &R_b2n, const Eigen::Matrix3d &R_c2w_flu)
    {
        const Eigen::Quaterniond q_rdf = (Eigen::Quaterniond(R_c2w_flu).normalized()
                                          * Eigen::Quaterniond(node_R_b2c_base().transpose())).normalized();
        const Eigen::Matrix3d R_b2c = q_rdf.toRotationMatrix().transpose() * R_b2n;
        return pixelToLosNav(u, v, FX, FX, R_b2n, R_b2c);
    }

    // ---- 1. the reference's own math -------------------------------------------------------------

    void test_the_reference_s_math()
    {
        so3_spec::SO3DecoupledController ref;
        // vee / hat are inverses; vee reads the spec's indices
        for (int i = 0; i < 20; ++i) {
            const Eigen::Vector3d v = Eigen::Vector3d::Random();
            require((so3_spec::vee(so3_spec::hat(v)) - v).norm() < 1e-15, "vee(hat(v)) must give v back");
        }
        {
            Eigen::Matrix3d S;
            S << 0.0, -3.0, 5.0,
                 3.0, 0.0, -7.0,
                 -5.0, 7.0, 0.0;
            require((so3_spec::vee(S) - Eigen::Vector3d(7.0, 5.0, 3.0)).norm() < 1e-15,
                    "vee must be [S32, S13, S21]");
        }
        // R_c0_b is the node's R_b2c_base_ transposed, bit for bit
        require((ref.R_c0_b() - node_R_b2c_base().transpose()).cwiseAbs().maxCoeff() == 0.0,
                "the spec's R_C0^B must be the node's R_b2c_base_ transposed");
        near(ref.R_c0_b().determinant(), 1.0, 1e-15, "R_C0^B must be a rotation");
        // the dynamic extrinsic's optical axis: [cos alpha, 0, -sin alpha] in the body (nose-down positive)
        for (double a : {0.0, 30.0 * DEG, -60.0 * DEG, -110.0 * DEG}) {
            const Eigen::Vector3d axis = (so3_spec::rot_y(a) * ref.R_c0_b()).col(2);
            require((axis - Eigen::Vector3d(std::cos(a), 0.0, -std::sin(a))).norm() < 1e-15,
                    "the joint's optical axis must be (cos a, 0, -sin a)");
        }
        // the back-projection is the node's sight line; the spec's lambda_el is the world elevation
        for (int i = 0; i < 30; ++i) {
            const Eigen::Matrix3d R = random_rotation();
            const double eps = (45.0 + 65.0 * (i % 5) / 4.0) * DEG;       // the camera 45..110 deg above the nose
            const Eigen::Vector3d dir = Eigen::Vector3d::Random().normalized();
            const Eigen::Matrix3d R_c2n = R * so3_spec::rot_y(-eps) * ref.R_c0_b();   // RDF camera -> world
            const Eigen::Vector3d ray = R_c2n.transpose() * dir;
            if (ray(2) < 0.3)
                continue;
            const double u = FX * ray(0) / ray(2), v = FX * ray(1) / ray(2);
            so3_spec::StateInput s;
            s.R_bw = R;
            s.R_bw_img = R;
            s.alpha_g_img = -eps;
            s.alpha_g_now = -eps;
            s.uv = Eigen::Vector2d(u, v);
            s.K_inv = Eigen::Vector3d(1.0 / FX, 1.0 / FX, 1.0).asDiagonal();
            so3_spec::SO3DecoupledController verbatim, boresight(so3_spec::Params(), so3_spec::Variant::BoresightReferenced);
            const so3_spec::ControlOutput o = verbatim.step(s);
            // the camera's FLU frame -> world, as the bridge publishes it: x the optical axis, y the joint axis
            Eigen::Matrix3d R_c2w_flu;
            R_c2w_flu.col(0) = R_c2n.col(2);
            R_c2w_flu.col(1) = R.col(1);
            R_c2w_flu.col(2) = R_c2n.col(2).cross(R.col(1));
            const Eigen::Vector3d node_ray = node_sight_line(u, v, R, R_c2w_flu);
            require((o.r_w - node_ray).norm() < 1e-12, "the spec's world ray must be the node's pixelToLosNav ray");
            near(o.lambda_el, std::asin(clamp(dir(2), -1.0, 1.0)), 1e-12, "lambda_el must be the world elevation");
            near(boresight.step(s).lambda_az, wrapAngle(std::atan2(dir(1), dir(0)) - std::atan2(R_c2n(1, 2), R_c2n(0, 2))), 1e-12,
                 "the boresight variant's lambda_az must be the camera-referenced bearing");
        }
        // R_d is a rotation at random attitudes (both variants, the guard never fires here)
        for (int i = 0; i < 200; ++i) {
            so3_spec::StateInput s;
            s.R_bw = random_rotation();
            s.R_bw_img = s.R_bw;
            s.psi_curr = nose_azimuth(s.R_bw);
            s.a_des_w = 12.0 * Eigen::Vector3d::Random();
            for (so3_spec::Variant v : {so3_spec::Variant::Verbatim, so3_spec::Variant::BoresightReferenced}) {
                so3_spec::SO3DecoupledController c(so3_spec::Params(), v);
                const so3_spec::ControlOutput o = c.step(s);
                require((o.R_d.transpose() * o.R_d - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() < 1e-14,
                        "R_d must be orthonormal");
                near(o.R_d.determinant(), 1.0, 1e-14, "R_d must have det +1");
                require((o.R_d.col(2) - o.b3d).norm() < 1e-15, "b3d must be R_d's third column");
                require(!o.guard_used, "the Gram-Schmidt guard must not fire at a 75 deg tilt cone");
                // the header's e_R against the log map of R_d^T R (sin(theta) x axis), independent of its
                // formula (away from pi, where the log map's axis is ill-conditioned)
                const Eigen::Vector3d lk = log_so3(o.R_d.transpose() * s.R_bw);
                if (lk.norm() > 1e-9 && lk.norm() < 170.0 * DEG)
                    require((o.e_R - std::sin(lk.norm()) * lk / lk.norm()).norm() < 1e-12,
                            "the reference's e_R must be sin(theta) x the axis of R_d^T R");
                // the verbatim's nose azimuth: the projection of b1c onto the plane orthogonal to b3d is
                // proportional to (cos^2 tilt cos psi', sin psi') around the tilt's azimuth, so its azimuth
                // is atan(tan psi' / cos^2 tilt) up to the 180 deg the atan form loses
                if (v == so3_spec::Variant::Verbatim && std::abs(o.b3d(2)) > 0.3) {
                    const double tilt_az = std::atan2(o.b3d(1), o.b3d(0));
                    const double d = wrapAngle(o.psi_des - tilt_az);
                    const double want = tilt_az + std::atan2(std::sin(d), o.b3d(2) * o.b3d(2) * std::cos(d));
                    near(wrapAngle(nose_azimuth(o.R_d) - want), 0.0, 1e-12, "the constructed nose azimuth must be atan(tan psi / cos^2 tilt)");
                    if (std::abs(d) < 80.0 * DEG)
                        near(wrapAngle(nose_azimuth(o.R_d) - (tilt_az + std::atan(std::tan(d) / (o.b3d(2) * o.b3d(2))))), 0.0, 1e-12,
                             "within 80 deg of the tilt azimuth the nose azimuth is atan(tan psi / cos^2 tilt)");
                }
            }
        }
        // the inverse map: b1c at b1c_azimuth_for_nose gives the nose the asked azimuth
        for (double tilt : {10.0 * DEG, 45.0 * DEG, 60.0 * DEG, 74.0 * DEG}) {
            for (double alpha : {0.0, 1.3, -2.6}) {
                const Eigen::Vector3d b3d(std::sin(tilt) * std::cos(alpha), std::sin(tilt) * std::sin(alpha), std::cos(tilt));
                for (double nu : {-170.0 * DEG, -95.0 * DEG, -30.0 * DEG, 0.0, 40.0 * DEG, 120.0 * DEG, 175.0 * DEG}) {
                    const double psi = so3_spec::b1c_azimuth_for_nose(b3d, nu);
                    const Eigen::Vector3d b1c(std::cos(psi), std::sin(psi), 0.0);
                    Eigen::Vector3d b2d = b3d.cross(b1c).normalized();
                    const Eigen::Vector3d b1d = b2d.cross(b3d);
                    Eigen::Matrix3d R_d;
                    R_d.col(0) = b1d;
                    R_d.col(1) = b2d;
                    R_d.col(2) = b3d;
                    near(wrapAngle(nose_azimuth(R_d) - nu), 0.0, 1e-12,
                         "b1c_azimuth_for_nose must invert the spec's azimuth map");
                }
            }
        }
        // e_R == sin(theta) x axis for R = R_d Exp(theta axis)
        for (int i = 0; i < 100; ++i) {
            const Eigen::Matrix3d R_d = random_rotation();
            const Eigen::Vector3d axis = Eigen::Vector3d::Random().normalized();
            const double theta = (0.001 + 3.1 * (i % 10) / 9.0) * DEG * 30.0;
            const Eigen::Matrix3d R = R_d * so3_spec::exp_so3(theta * axis);
            const Eigen::Vector3d e_R = 0.5 * so3_spec::vee(R_d.transpose() * R - R.transpose() * R_d);
            require((e_R - std::sin(theta) * axis).norm() < 1e-12, "e_R must be sin(theta) x the axis");
        }
        // omega = -K e_R drives R onto R_d in a simple integration (an ideal rate loop at 1 kHz). With
        // an isotropic K the error angle obeys theta_dot = -K sin(theta), whose solution
        // tan(theta/2) = tan(theta0/2) e^(-K t) the run follows; the spec's K [8, 8, 3.5] converges
        // at the slow axis's rate.
        for (int i = 0; i < 10; ++i) {
            const Eigen::Matrix3d R_d = random_rotation();
            const double theta0 = (60.0 + 100.0 * i / 9.0) * DEG;
            const Eigen::Vector3d axis = Eigen::Vector3d::Random().normalized();
            Eigen::Matrix3d R = R_d * so3_spec::exp_so3(theta0 * axis);
            for (int k = 0; k < 500; ++k) {
                const Eigen::Vector3d e_R = 0.5 * so3_spec::vee(R_d.transpose() * R - R.transpose() * R_d);
                R = R * so3_spec::exp_so3(-8.0 * e_R * 1e-3);
            }
            near(std::tan(angle_between(R, R_d) / 2.0), std::tan(theta0 / 2.0) * std::exp(-8.0 * 0.5), 0.02 * std::tan(theta0 / 2.0) * std::exp(-4.0),
                 "with K isotropic the error angle must follow tan(theta/2) = tan(theta0/2) e^(-K t)");
        }
        for (int i = 0; i < 10; ++i) {
            const Eigen::Matrix3d R_d = random_rotation();
            Eigen::Matrix3d R = R_d * random_rotation(160.0 * DEG);
            const Eigen::Vector3d K(8.0, 8.0, 3.5);
            for (int k = 0; k < 5000; ++k) {
                const Eigen::Vector3d e_R = 0.5 * so3_spec::vee(R_d.transpose() * R - R.transpose() * R_d);
                R = R * so3_spec::exp_so3(-K.cwiseProduct(e_R) * 1e-3);
            }
            require(angle_between(R, R_d) < 1e-6, "-K e_R with the spec's K must drive R onto R_d in 5 s");
        }
        // omega_ff == psi_dot x (R(2,0), R(2,1), R(2,2)): a world-vertical rotation in the body frame
        for (int i = 0; i < 50; ++i) {
            so3_spec::StateInput s;
            s.R_bw = random_rotation();
            s.R_bw_img = s.R_bw;
            s.psi_curr = nose_azimuth(s.R_bw);
            const double lambda = -0.4 + 0.8 * (i % 7) / 6.0;
            s.uv = Eigen::Vector2d(FX * std::tan(lambda), 0.0);   // a target at lambda off the boresight, row 0
            s.K_inv = Eigen::Vector3d(1.0 / FX, 1.0 / FX, 1.0).asDiagonal();
            const so3_spec::ControlOutput o = ref.step(s);
            require((o.omega_ff_b - o.psi_dot_des * Eigen::Vector3d(s.R_bw(2, 0), s.R_bw(2, 1), s.R_bw(2, 2))).norm() < 1e-15,
                    "omega_ff must be psi_dot R^T e_z");
            // at zero bank and 60 deg nose-down that is (-psi_dot sin 60, 0, psi_dot cos 60): the spec's own reading
            if (i == 0) {
                s.R_bw = rpy(0.0, 60.0 * DEG, 0.0);
                s.R_bw_img = s.R_bw;
                s.psi_curr = 0.0;
                const so3_spec::ControlOutput o60 = ref.step(s);
                near(o60.omega_ff_b(0), -o60.psi_dot_des * std::sin(60.0 * DEG), 1e-15, "p_ff = -psi_dot sin(theta)");
                near(o60.omega_ff_b(1), 0.0, 1e-15, "q_ff = 0 at zero bank");
                near(o60.omega_ff_b(2), o60.psi_dot_des * std::cos(60.0 * DEG), 1e-15, "r_ff = psi_dot cos(theta)");
            }
        }
        // the Gram-Schmidt guard. Under the spec's own 75 deg cone it can never fire (b1c is horizontal,
        // so |b3d x b1c| >= cos 75 deg = 0.26 against the guard's 1e-3); with the cone off and a_des
        // huge, b3d is nearly horizontal and parallel to b1c: the construction must fall back on the
        // previous b2d, re-orthogonalise it against b3d and still give a rotation.
        {
            so3_spec::Params p;
            p.max_tilt_rad = 180.0 * DEG;
            so3_spec::SO3DecoupledController c(p);
            so3_spec::StateInput s;
            s.R_bw = rpy(0.0, 30.0 * DEG, 90.0 * DEG);
            s.R_bw_img = s.R_bw;
            s.psi_curr = 90.0 * DEG;                      // b1c across the tilt: b2d leans off the horizontal
            s.a_des_w = Eigen::Vector3d(5.0, 0.0, 0.0);
            so3_spec::ControlOutput o = c.step(s);
            require(!o.guard_used, "a tilted b3d must not fire the Gram-Schmidt guard");
            require(std::abs(o.b2d(2)) > 0.1, "the tilted construction's b2d must lean off the horizontal (the guard's input)");
            const Eigen::Vector3d b2d_prev = c.b2d_prev();
            s.psi_curr = 0.0;                             // b1c along the tilt azimuth, b3d nearly horizontal: parallel
            s.a_des_w = Eigen::Vector3d(1.0e4, 0.0, 0.0);
            o = c.step(s);
            require(o.guard_used, "a horizontal b3d with b1c along it must fire the Gram-Schmidt guard");
            require(o.R_d.allFinite(), "the guarded construction must stay finite");
            require((o.R_d.transpose() * o.R_d - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() < 1e-14
                        && std::abs(o.R_d.determinant() - 1.0) < 1e-14, "the guarded R_d must be a rotation");
            const Eigen::Vector3d want = (b2d_prev - b2d_prev.dot(o.b3d) * o.b3d).normalized();
            require((o.b2d - want).norm() < 1e-12, "the guarded b2d must be the re-orthogonalised previous b2d");
            near(o.b2d.dot(o.b3d), 0.0, 1e-15, "the guarded b2d must be orthogonal to b3d");
            require((c.b2d_prev() - b2d_prev).norm() == 0.0, "the guard must not overwrite the previous b2d");
        }
    }

    // ---- 2. the spec's Test 2 as a closed loop ---------------------------------------------------

    // A rigid body with the vehicle's camera on a pitch joint about the body's y axis. The joint
    // holds the camera's WORLD ELEVATION at the target's (the bridge's MISSION loop idealised); the
    // camera's azimuth is the body's. The body does not translate: the sight line is fixed in the
    // world and the measured error isolates the attitude law (the spec's constant a_des enters b3d
    // alone). The rate loop is the project's plant's: first order, 30 ms, 3 rad/s.
    struct Plant
    {
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();   // body FLU -> world
        Eigen::Vector3d w = Eigen::Vector3d::Zero();       // true body rates
        Eigen::Vector3d w_cmd = Eigen::Vector3d::Zero();   // commanded, held over the control tick
        double eps = 60.0 * DEG;                           // the camera's elevation above the nose (the joint)
        double el_target = 0.0;                            // the target's elevation = the camera's held elevation
        int unheld = 0;                                    // substeps the window could not hold the elevation
        bool enforce_window = true;                        // false: the finite-difference plants take the nearest solution
        static constexpr double kTau = 0.03, kRateMax = 3.0;
        static constexpr double kEpsMin = 45.0 * DEG, kEpsMax = 110.0 * DEG;   // the vehicle's MISSION window

        Eigen::Vector3d camera_axis() const
        {
            return R * Eigen::Vector3d(std::cos(eps), 0.0, std::sin(eps));
        }
        double camera_az() const
        {
            const Eigen::Vector3d c = camera_axis();
            return std::atan2(c(1), c(0));
        }
        double camera_el() const
        {
            return std::asin(clamp(camera_axis()(2), -1.0, 1.0));
        }
        // RDF camera -> world: the spec's R_bw R_cb(alpha_g) with alpha_g = -eps.
        Eigen::Matrix3d R_c2n(const Eigen::Matrix3d &R_c0_b) const
        {
            return R * so3_spec::rot_y(-eps) * R_c0_b;
        }
        // The camera frame (FLU: x the optical axis, y the joint axis, z up) in the world.
        Eigen::Matrix3d camera_frame() const
        {
            Eigen::Matrix3d R_c;
            R_c.col(0) = camera_axis();
            R_c.col(1) = R.col(1);
            R_c.col(2) = camera_axis().cross(R.col(1));
            return R_c;
        }
        // The rotation of the image about the optical axis relative to the start, integrated: the
        // camera's angular velocity along its optical axis. The joint's own turn (about the joint axis,
        // orthogonal to the optical axis) adds nothing along the axis, so it is the body's rotation's
        // component - what a tracker's frame-to-frame image rotation sees.
        double image_roll = 0.0;
        // The joint that puts the camera axis at the target's elevation: a cos + b sin = sin(el).
        void hold_elevation()
        {
            const double a = R(2, 0), b = R(2, 2);
            const double r = std::hypot(a, b);
            const double s = std::sin(el_target);
            bool held = false;
            if (r > 1e-9 && std::abs(s) <= r) {
                const double phi = std::atan2(b, a), ac = std::acos(s / r);
                if (!enforce_window) {
                    const double e1 = wrapAngle(phi + ac), e2 = wrapAngle(phi - ac);
                    eps = (std::abs(e1 - eps) < std::abs(e2 - eps)) ? e1 : e2;
                    return;
                }
                const double e1 = wrapAngle(phi + ac), e2 = wrapAngle(phi - ac);
                const bool in1 = e1 >= kEpsMin && e1 <= kEpsMax, in2 = e2 >= kEpsMin && e2 <= kEpsMax;
                if (in1 || in2) {
                    eps = (in1 && in2) ? (std::abs(e1 - eps) < std::abs(e2 - eps) ? e1 : e2) : (in1 ? e1 : e2);
                    held = true;
                } else {
                    eps = (std::abs(e1 - 0.5 * (kEpsMin + kEpsMax)) < std::abs(e2 - 0.5 * (kEpsMin + kEpsMax))) ? e1 : e2;
                }
            }
            if (!held) {
                ++unheld;
                eps = clamp(eps, kEpsMin, kEpsMax);
            }
        }
        void substep(double dt)
        {
            const Eigen::Vector3d cmd = w_cmd.cwiseMax(-kRateMax).cwiseMin(kRateMax);
            w += (cmd - w) * (dt / kTau);
            w = w.cwiseMax(-kRateMax).cwiseMin(kRateMax);
            R = R * so3_spec::exp_so3(w * dt);
            hold_elevation();
            image_roll += (R * w).dot(camera_axis()) * dt;
        }
    };

    // The flying two-channel law's tail, as compute_control's rate section (advanced_hybrid_controller.h,
    // (C) and the return): the tilt channel's geodesic rotation z_meas -> z_cmd, the camera-azimuth
    // hold read from that rotation alone (controller.yaw_hold_rate_max = B, yaw_hold_twist_frac =
    // frac: the thrust-axis rotation first, Tikhonov-regularised in the camera's sensitivity to it,
    // then the world-vertical rotation for what is left within (1 - frac) x B, cancelled in full up
    // to that budget and let go linearly to nothing at three times it), the heading error law on the
    // camera-referenced error added after it, the body rates through R^T and the body-z rail, then
    // the hold's two parts joined after the rail (the world-vertical one mapped like every heading
    // term, the thrust-axis one as the body's z). The expressions are the controller's own, in its
    // order, and the whole tail is pinned against compute_control itself, bit for bit, in
    // test_the_flight_tail_is_compute_control() for the fraction 0 and the fraction 1.
    Eigen::Vector3d flight_tail(const Eigen::Matrix3d &R, const Eigen::Vector3d &z_cmd, double e_az, double az_bore,
                                double cam_el, double B, double *swing_out = nullptr, double *world_out = nullptr,
                                double frac = 0.0, double *twist_out = nullptr)
    {
        const Eigen::Vector3d z_meas = R.col(2);
        const Eigen::Vector3d cr = z_meas.cross(z_cmd);
        const double crn = cr.norm();
        Eigen::Vector3d omega_world = Eigen::Vector3d::Zero();
        if (crn > 1e-9)
            omega_world = (K_ATT * std::atan2(crn, z_meas.dot(z_cmd))) * (cr / crn);
        // the hold, read from the tilt channel's rotation alone, before any heading term enters it
        // (swing NaN when the hold cannot act, as the controller's last_debug_ has it)
        double swing = NaN, world = 0.0, twist = 0.0;
        bool acted = false;
        if (B > 0.0 && std::isfinite(cam_el) && omega_world.allFinite()) {
            const double c_hor2 = std::cos(cam_el) * std::cos(cam_el);
            const double fade = clamp((c_hor2 - 0.1) / 0.1, 0.0, 1.0);
            if (fade > 0.0) {
                const double c_hor = std::cos(cam_el);
                const Eigen::Vector3d c_w(std::cos(az_bore) * c_hor, std::sin(az_bore) * c_hor, std::sin(cam_el));
                const Eigen::Vector3d y_b = R.col(1);
                swing = cameraAzimuthRate(omega_world, c_w, y_b, c_hor2, MAX_BODY);
                double sens = 0.0;
                if (frac > 0.0)
                    sens = cameraAzimuthRate(z_meas, c_w, y_b, c_hor2, MAX_BODY);
                twist = clamp(-frac * swing * sens / (sens * sens + 0.0625), -B, B) * fade;
                const double resid = swing + twist * sens;
                const double world_budget = (1.0 - frac) * B;
                const double mag = std::abs(resid);
                world = 0.0;
                if (mag <= world_budget)
                    world = -resid;
                else if (mag < 3.0 * world_budget)
                    world = -(resid / mag) * world_budget * (3.0 * world_budget - mag) / (2.0 * world_budget);
                world *= fade;
                acted = true;
            }
        }
        omega_world(2) += K_YAW * e_az;
        const Eigen::Vector3d omega_body = R.transpose() * omega_world;
        const double yaw_lim = std::min(MAX_BODY, RAIL);
        Eigen::Vector3d rates(clamp(omega_body(0), -MAX_BODY, MAX_BODY),
                              clamp(omega_body(1), -MAX_BODY, MAX_BODY),
                              clamp(omega_body(2), -yaw_lim, yaw_lim));
        if (acted) {
            rates += R.transpose() * (Eigen::Vector3d::UnitZ() * world) + Eigen::Vector3d::UnitZ() * twist;
            const double yaw_lim_hold = std::min(MAX_BODY, yaw_lim + B);
            rates = Eigen::Vector3d(clamp(rates(0), -MAX_BODY, MAX_BODY),
                                    clamp(rates(1), -MAX_BODY, MAX_BODY),
                                    clamp(rates(2), -yaw_lim_hold, yaw_lim_hold));
        }
        if (swing_out)
            *swing_out = swing;
        if (world_out)
            *world_out = world;
        if (twist_out)
            *twist_out = twist;
        return rates;
    }

    enum class Arm
    {
        Verbatim,
        Boresight,
        Flight,         // the flying tail, hold off
        FlightHold,     // the flying tail with the camera-azimuth hold at budget B on the world-vertical rate (fraction 0)
        FlightTwist     // the flying tail with the hold on the rotation about the thrust axis alone (fraction 1)
    };

    struct Metrics
    {
        double final_err = NaN;       // deg, camera azimuth error, mean over the last 0.25 s
        double final_nose_err = NaN;  // deg, body-yaw error, the same mean
        double overshoot = 0.0;       // deg, the farthest the camera went past the target
        double settle = NaN;          // s, after which |camera error| stays below 5 deg (NaN: never)
        double max_b3_dev = 0.0;      // deg, the thrust axis off b3d
        double max_roll = 0.0;        // deg, the image roll about the optical axis
        double int_abs_err = 0.0;     // deg s, the integral of |camera azimuth error|
        double max_p = 0.0, max_q = 0.0, max_r = 0.0;   // rad/s, commanded
        double max_swing = 0.0;       // rad/s, the hold's input (the flight arms)
        double max_world = 0.0;       // rad/s, the hold's world-vertical part (the flight arms)
        double max_twist = 0.0;       // rad/s, the hold's thrust-axis part (the twist arm)
        int unheld = 0;               // substeps the joint window could not hold the elevation
    };

    // One run of the spec's Test 2: the craft 60 deg nose-down on heading 0, a_des = (g tan 60, 0, 0)
    // FIXED IN THE WORLD (so b3d is the thrust axis it starts with, tilted 60 deg toward +x), the
    // target 30 deg to the left at elevation el_target: a 30 deg heading step. The camera is
    // el_target + 60 deg above the nose at the start. Vision is delay-free for every arm (the pixel
    // of the current pose), so the comparison is of the attitude laws alone.
    Metrics run_test2(Arm arm, double B, double el_target = 0.0, double T = 3.0)
    {
        Plant plant;
        plant.R = rpy(0.0, 60.0 * DEG, 0.0);
        plant.el_target = el_target;
        plant.eps = el_target + 60.0 * DEG;
        plant.hold_elevation();
        plant.unheld = 0;
        const double az_t = 30.0 * DEG;
        const Eigen::Vector3d dir(std::cos(el_target) * std::cos(az_t), std::cos(el_target) * std::sin(az_t), std::sin(el_target));
        const Eigen::Vector3d b3d = plant.R.col(2);
        const Eigen::Vector3d a_des(G * std::tan(60.0 * DEG), 0.0, 0.0);
        const so3_spec::Variant variant = (arm == Arm::Boresight) ? so3_spec::Variant::BoresightReferenced : so3_spec::Variant::Verbatim;
        so3_spec::SO3DecoupledController spec(so3_spec::Params(), variant);
        const Eigen::Matrix3d R_c0_b = node_R_b2c_base().transpose();
        Metrics m;
        const int ticks = static_cast<int>(std::lround(T / 0.01));
        std::vector<double> err(ticks + 1);
        for (int k = 0; k <= ticks; ++k) {
            const double cam_err = wrapAngle(az_t - plant.camera_az());
            err[k] = cam_err;
            m.max_b3_dev = std::max(m.max_b3_dev, std::acos(clamp(plant.R.col(2).dot(b3d), -1.0, 1.0)));
            m.max_roll = std::max(m.max_roll, std::abs(plant.image_roll));
            if (k == ticks)
                break;
            m.int_abs_err += std::abs(cam_err) * 0.01;
            Eigen::Vector3d cmd;
            if (arm == Arm::Verbatim || arm == Arm::Boresight) {
                const Eigen::Matrix3d R_c2n = plant.R_c2n(R_c0_b);
                const Eigen::Vector3d ray = R_c2n.transpose() * dir;
                so3_spec::StateInput s;
                s.R_bw = plant.R;
                s.R_bw_img = plant.R;
                s.alpha_g_img = -plant.eps;
                s.alpha_g_now = -plant.eps;
                s.body_pitch = std::asin(clamp(-plant.R(2, 0), -1.0, 1.0));
                s.psi_curr = nose_azimuth(plant.R);
                s.uv = Eigen::Vector2d(FX * ray(0) / ray(2), FX * ray(1) / ray(2));
                s.K_inv = Eigen::Vector3d(1.0 / FX, 1.0 / FX, 1.0).asDiagonal();
                s.a_des_w = a_des;
                cmd = spec.step(s).omega_cmd;
            } else {
                const Eigen::Matrix3d R_c2n = plant.R_c2n(R_c0_b);
                const double az_bore = boresightAzimuth(plant.R, &R_c2n);
                const double cam_el = std::asin(clamp(R_c2n(2, 2), -1.0, 1.0));
                double swing = 0.0, world = 0.0, twist = 0.0;
                cmd = flight_tail(plant.R, b3d, wrapAngle(az_t - az_bore), az_bore, cam_el, B, &swing, &world,
                                  (arm == Arm::FlightTwist) ? 1.0 : 0.0, &twist);
                if (!std::isnan(swing)) {
                    m.max_swing = std::max(m.max_swing, std::abs(swing));
                    m.max_world = std::max(m.max_world, std::abs(world));
                    m.max_twist = std::max(m.max_twist, std::abs(twist));
                }
            }
            m.max_p = std::max(m.max_p, std::abs(cmd(0)));
            m.max_q = std::max(m.max_q, std::abs(cmd(1)));
            m.max_r = std::max(m.max_r, std::abs(cmd(2)));
            plant.w_cmd = cmd;
            for (int i = 0; i < 10; ++i)
                plant.substep(0.001);
        }
        m.unheld = plant.unheld;
        double sum = 0.0;
        int n = 0;
        for (int k = ticks - 25; k <= ticks; ++k) {
            sum += err[k];
            ++n;
        }
        m.final_err = sum / n / DEG;
        m.final_nose_err = wrapAngle(az_t - nose_azimuth(plant.R)) / DEG;
        for (double e : err)
            m.overshoot = std::max(m.overshoot, -e);
        m.overshoot /= DEG;
        for (int k = 0; k <= ticks; ++k) {
            bool inside = true;
            for (int j = k; j <= ticks; ++j)
                inside = inside && std::abs(err[j]) < 5.0 * DEG;
            if (inside) {
                m.settle = k * 0.01;
                break;
            }
        }
        return m;
    }

    void print_test2_row(const char *name, const Metrics &m)
    {
        char settle[16];
        if (std::isnan(m.settle))
            std::snprintf(settle, sizeof(settle), "never");
        else
            std::snprintf(settle, sizeof(settle), "%.2f", m.settle);
        std::printf("%-28s | %7.2f | %8.2f | %12s | %9.2f | %7.2f | %9.2f | %10.2f | %5.2f | %5.2f | %5.2f | %7.3f | %7.3f %7.3f\n",
                    name, m.final_err, m.overshoot, settle,
                    m.max_b3_dev / DEG, m.final_nose_err, m.max_roll / DEG, m.int_abs_err / DEG, m.max_p, m.max_q, m.max_r,
                    m.max_swing, m.max_world, m.max_twist);
    }

    void test_the_spec_s_test2()
    {
        // The camera 60 deg above the nose at the start (30 deg off the thrust axis, elevation 0).
        std::printf("\nTest 2: 60 deg nose-down, a_des = g tan60 toward +x fixed in the world, a 30 deg heading step, the camera 60 deg\n"
                    "above the nose (30 deg off the thrust axis, elevation 0), 3 s at 100 Hz, rate loop 30 ms / 3 rad/s, vision delay-free.\n");
        std::printf("%-28s | %-7s | %-8s | %-12s | %-9s | %-7s | %-9s | %-10s | %-5s | %-5s | %-5s | %-7s | %-7s %-7s\n",
                    "arm", "cam err", "over-", "settle", "max b3", "nose", "max img", "int|cam|", "|p|", "|q|", "|r|", "swing", "world", "twist");
        std::printf("%-28s | %-7s | %-8s | %-12s | %-9s | %-7s | %-9s | %-10s | %-5s | %-5s | %-5s | %-7s | %-7s %-7s\n",
                    "", "deg", "shoot", "<5 deg, s", "dev deg", "err", "roll deg", "err deg s", "rad/s", "rad/s", "rad/s", "rad/s", "rad/s", "rad/s");
        const Metrics verbatim = run_test2(Arm::Verbatim, 0.0);
        const Metrics boresight = run_test2(Arm::Boresight, 0.0);
        const Metrics flight = run_test2(Arm::Flight, 0.0);
        const Metrics hold06 = run_test2(Arm::FlightHold, 0.6);
        const Metrics hold10 = run_test2(Arm::FlightHold, 1.0);
        const Metrics twist10 = run_test2(Arm::FlightTwist, 1.0);
        const Metrics twist20 = run_test2(Arm::FlightTwist, 2.0);
        print_test2_row("spec verbatim", verbatim);
        print_test2_row("spec boresight-referenced", boresight);
        print_test2_row("flight tail (rail 0.15)", flight);
        print_test2_row("flight tail + world B=0.6", hold06);
        print_test2_row("flight tail + world B=1.0", hold10);
        print_test2_row("flight tail + twist B=1.0", twist10);
        print_test2_row("flight tail + twist B=2.0", twist20);
        std::printf("joint window unable to hold the elevation, substeps: verbatim %d (its 58 deg of image roll twists the camera out of\n"
                    "the vehicle's window), boresight %d, flight %d, hold 0.6 %d, hold 1.0 %d\n",
                    verbatim.unheld, boresight.unheld, flight.unheld, hold06.unheld, hold10.unheld);
        std::fflush(stdout);
        for (const Metrics *m : {&boresight, &flight, &hold06, &hold10, &twist10, &twist20})
            require(m->unheld == 0, "the joint window must hold the camera's elevation through Test 2");
        // What the numbers support (the table above): on the spec's own Test 2 the verbatim law turns
        // the nose 42.9 deg PAST the step (the independent engineer's transcription: 42.6) with the
        // thrust axis 7.7 deg off b3d (theirs 7.9) - its e_R term and its feed-forward pull against each
        // other - so it fails the spec's criterion; the boresight-referenced law converges with a
        // 4.98 deg transient (theirs 4.5), inside the 5 deg criterion, by twisting about the thrust
        // axis (40 deg of image roll, r 0.62 rad/s).
        require(std::isnan(verbatim.settle) || verbatim.max_b3_dev > 5.0 * DEG,
                "the verbatim law must fail the spec's Test 2 criterion (no settling within 5 deg, or the thrust axis off by more than 5 deg)");
        require(std::abs(verbatim.final_nose_err) > 30.0 && verbatim.final_nose_err < 0.0,
                "the verbatim law must settle with the nose far past the step (42.9 deg; the e_R term and the feed-forward pull against each other)");
        require(!std::isnan(boresight.settle), "the boresight-referenced law must settle within 5 deg of the step");
        require(boresight.max_b3_dev < 5.0 * DEG, "the boresight-referenced law must keep the thrust axis within 5 deg of b3d");
        // The flight tail, the hold on the WORLD-VERTICAL rate: a smaller camera azimuth error (pointing)
        // at the price of a larger thrust-axis deviation (lateral authority): 19.5 / 10.5 deg s of
        // integrated error against 41.3, settling at 1.53 / 0.76 s against never within 3 s; the
        // thrust axis 15.8 / 18.1 deg against 14.3. Both sides are in the table.
        require(hold06.int_abs_err < flight.int_abs_err && hold10.int_abs_err < flight.int_abs_err,
                "the flight tail with the hold on the world-vertical rate must carry a smaller camera azimuth error than without");
        require(!std::isnan(hold06.settle) && !std::isnan(hold10.settle) && std::isnan(flight.settle),
                "with the hold on the world-vertical rate the flight tail must settle within 5 deg inside 3 s where without it does not");
        require(hold06.max_world <= 0.6 + 1e-12 && hold10.max_world <= 1.0 + 1e-12,
                "the world-vertical part must stay within its budget");
        require(hold10.max_b3_dev > flight.max_b3_dev + 3.0 * DEG && hold06.max_b3_dev > flight.max_b3_dev,
                "and it pays for the pointing with the thrust axis: a larger deviation than without the hold");
        // The hold on the THRUST-AXIS rotation alone (the fraction 1): the same pointing - 9.5 / 8.2
        // deg s, settling at 0.60 / 0.49 s - with the thrust axis no worse than without any hold
        // (13.0 / 12.9 against 14.3 deg: the rotation about the thrust axis never moves it, where the
        // world-vertical one dragged it to 18.1), nothing on the world-vertical part, the thrust-axis
        // part within its budget, and at the body-z rate the heading turn needs (|r| 1.15 / 1.68 rad/s).
        require(twist10.int_abs_err < flight.int_abs_err && twist20.int_abs_err < flight.int_abs_err,
                "the flight tail with the hold on the thrust-axis rotation must carry a smaller camera azimuth error than without");
        require(!std::isnan(twist10.settle) && !std::isnan(twist20.settle),
                "with the hold on the thrust-axis rotation the flight tail must settle within 5 deg inside 3 s");
        require(twist10.int_abs_err <= hold10.int_abs_err + 1e-9 && twist20.int_abs_err <= twist10.int_abs_err,
                "for the pointing the thrust-axis rotation is at least as good as the world-vertical one at the same budget");
        require(twist10.max_b3_dev <= flight.max_b3_dev && twist20.max_b3_dev <= flight.max_b3_dev,
                "the thrust-axis rotation leaves the lateral authority alone: the thrust axis no further off b3d than without any hold");
        require(twist10.max_b3_dev < hold10.max_b3_dev - 3.0 * DEG,
                "...where the world-vertical hold at the same budget drags the thrust axis more than 3 deg further");
        require(twist10.max_world == 0.0 && twist20.max_world == 0.0, "the fraction 1: nothing on the world-vertical part");
        require(twist10.max_twist <= 1.0 + 1e-12 && twist20.max_twist <= 2.0 + 1e-12 && twist20.max_twist > 1.0,
                "the thrust-axis part stays within its budget, and the larger budget is used");
        require(twist10.max_twist == 1.0, "this check wants the thrust-axis part at its budget in this step (the swing 0.97 rad/s, sens 0.5)");
        // The same step with the camera ON the thrust axis (90 deg above the nose, elevation 30): the
        // launcher's geometry. No law can turn that camera without turning the thrust axis, so the
        // twist that let the boresight-referenced law hold the thrust axis is inert here.
        std::printf("\nTest 2 with the camera on the thrust axis (90 deg above the nose, elevation 30 deg), otherwise as above:\n");
        const Metrics v90 = run_test2(Arm::Verbatim, 0.0, 30.0 * DEG);
        const Metrics b90 = run_test2(Arm::Boresight, 0.0, 30.0 * DEG);
        const Metrics f90 = run_test2(Arm::Flight, 0.0, 30.0 * DEG);
        const Metrics h90 = run_test2(Arm::FlightHold, 0.6, 30.0 * DEG);
        const Metrics t90 = run_test2(Arm::FlightTwist, 1.0, 30.0 * DEG);
        print_test2_row("spec verbatim", v90);
        print_test2_row("spec boresight-referenced", b90);
        print_test2_row("flight tail (rail 0.15)", f90);
        print_test2_row("flight tail + world B=0.6", h90);
        print_test2_row("flight tail + twist B=1.0", t90);
        print_test2_row("flight tail + twist B=1.0", t90);
        std::printf("joint window unable to hold the elevation, substeps: verbatim %d, boresight %d, flight %d, hold 0.6 %d\n",
                    v90.unheld, b90.unheld, f90.unheld, h90.unheld);
        std::fflush(stdout);
        for (const Metrics *m : {&b90, &f90, &h90})
            require(m->unheld == 0, "the joint window must hold the camera's elevation through the on-axis Test 2");
    }

    // ---- 3. the twist term on this seeker --------------------------------------------------------

    void test_the_twist_term_on_this_seeker()
    {
        const Eigen::Matrix3d R = rpy(0.0, 60.0 * DEG, 0.0);
        const Eigen::Vector3d b3 = R.col(2);
        const Eigen::Vector3d y_b = R.col(1);
        std::printf("\nA twist of 1 rad/s about the thrust axis at 60 deg nose-down, roll 0 (the joint holding the camera's elevation):\n");
        std::printf("%-10s | %-12s | %-14s | %-12s | %-10s | %-12s | %-12s\n", "camera eps", "az rate/rad/s", "closed form", "image roll", "thrust axis", "cam el rate", "fd check");
        std::printf("%-10s | %-12s | %-14s | %-12s | %-10s | %-12s | %-12s\n", "above nose", "cameraAzimuthRate", "cos(eps)/cos(eps-60)", "rate rad/s", "rate", "(held)", "az fd - law");
        double worst_fd = 0.0;
        for (double eps_deg : {45.0, 60.0, 75.0, 90.0}) {
            Plant p;
            p.R = R;
            p.el_target = (eps_deg - 60.0) * DEG;
            p.eps = eps_deg * DEG;
            p.enforce_window = false;
            p.hold_elevation();
            near(p.eps, eps_deg * DEG, 1e-12, "the joint must sit at the asked elevation above the nose");
            const Eigen::Vector3d c = p.camera_axis();
            const double el = std::asin(clamp(c(2), -1.0, 1.0));
            const double c_hor2 = std::cos(el) * std::cos(el);
            const double sens = cameraAzimuthRate(b3, c, y_b, c_hor2, MAX_BODY);
            const double roll_rate = b3.dot(c);
            const double closed = std::cos(eps_deg * DEG) / std::cos((eps_deg - 60.0) * DEG);
            // the finite differences through the plant: the body twisted by +-h about b3, the joint holding
            const double h = 1e-4;
            Plant pp = p, pm = p;
            pp.R = so3_spec::exp_so3(h * b3) * R;
            pm.R = so3_spec::exp_so3(-h * b3) * R;
            pp.hold_elevation();
            pm.hold_elevation();
            require(pp.unheld == 0 && pm.unheld == 0, "the joint must hold the elevation under the twist");
            const double az_fd = (wrapAngle(pp.camera_az() - p.camera_az()) - wrapAngle(pm.camera_az() - p.camera_az())) / (2.0 * h);
            // the camera frame's rotation about its optical axis: the log of its relative rotation, dotted with the axis
            const Eigen::Vector3d f0 = p.camera_axis();
            const Eigen::Matrix3d Rc0 = p.camera_frame();
            const double roll_fd = (log_so3(pp.camera_frame() * Rc0.transpose()).dot(f0)
                                    - log_so3(pm.camera_frame() * Rc0.transpose()).dot(f0)) / (2.0 * h);
            const double el_fd = (pp.camera_el() - pm.camera_el()) / (2.0 * h);
            near(sens, closed, 1e-12, "cameraAzimuthRate must equal cos(eps)/cos(eps - theta) for the twist");
            near(az_fd, sens, 1e-6, "cameraAzimuthRate must be the camera's azimuth rate under the twist (finite difference)");
            near(roll_rate, std::sin(eps_deg * DEG), 1e-15, "the image roll rate is sin(eps): the rotation along the optical axis");
            near(roll_fd, roll_rate, 1e-6, "the image roll rate must be the rotation of the camera frame about its optical axis");
            near(el_fd, 0.0, 1e-9, "the joint holds the camera's elevation under the twist");
            require((pp.R.col(2) - b3).norm() < 1e-15 && (pm.R.col(2) - b3).norm() < 1e-15,
                    "a twist about the thrust axis leaves the thrust axis exactly fixed");
            worst_fd = std::max(worst_fd, std::abs(az_fd - sens));
            std::printf("%-10.0f | %-12.4f | %-14.4f | %-12.4f | %-10.1e | %-12.1e | %-12.1e\n", eps_deg, sens, closed, roll_rate,
                        (pp.R.col(2) - b3).norm(), el_fd, az_fd - sens);
            // the claims: the twist moves this camera's azimuth at well under 1 rad/s per rad/s, and
            // less than it rolls the image once the camera is within 30 deg of the thrust axis
            require(sens < 0.8, "the twist's camera-azimuth rate must be below 0.8 rad/s per rad/s");
            if (eps_deg >= 60.0)
                require(sens < roll_rate, "within 30 deg of the thrust axis the twist must roll the image faster than it turns the azimuth");
        }
        // cameraAzimuthRate is the exact derivative of its model for general rotations: the regularised
        // joint (the camera turns in the body about y_B at w_s) for the as-flown form, and the exact
        // elevation hold for the closed form without the 0.04.
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        int checked = 0;
        for (int i = 0; i < 400; ++i) {
            Plant p;
            p.R = random_rotation();
            p.eps = (45.0 + 65.0 * unit(rng())) * DEG;
            p.el_target = p.camera_el();
            p.enforce_window = false;
            const Eigen::Vector3d w = 3.0 * Eigen::Vector3d::Random();
            const Eigen::Vector3d c = p.camera_axis();
            const double c_hor2 = c(0) * c(0) + c(1) * c(1);
            if (c_hor2 < 0.1)
                continue;
            const Eigen::Vector3d y_b = p.R.col(1);
            const double authority = y_b.cross(c)(2);
            const double law = cameraAzimuthRate(w, c, y_b, c_hor2, MAX_BODY);
            const double h = 1e-5;
            // the regularised model: c_b(h) = exp(h w_s y_B) c_b, c'(h) = exp(h w) R c_b(h)
            const double w_s = clamp(-(w.cross(c)(2)) * authority / (authority * authority + 0.04), -3.0 * MAX_BODY, 3.0 * MAX_BODY);
            const Eigen::Vector3d c_b(std::cos(p.eps), 0.0, std::sin(p.eps));
            auto model_az = [&](double hh) {
                const Eigen::Vector3d cb = so3_spec::exp_so3(hh * w_s * Eigen::Vector3d::UnitY()) * c_b;
                const Eigen::Vector3d cw = so3_spec::exp_so3(hh * w) * p.R * cb;
                return std::atan2(cw(1), cw(0));
            };
            const double fd = (wrapAngle(model_az(h) - model_az(0.0)) - wrapAngle(model_az(-h) - model_az(0.0))) / (2.0 * h);
            near((fd - law) / std::max(1.0, std::abs(law)), 0.0, 1e-6, "cameraAzimuthRate must be the derivative of the regularised joint model");
            // the exact elevation hold against the closed form without the regularisation
            if (std::abs(authority) > 0.3) {
                const double w_s_exact = -(w.cross(c)(2)) / authority;
                const double closed = (w(2) - w.dot(c) * c(2) + w_s_exact * y_b(2)) / c_hor2;
                auto exact_az = [&](double hh) {
                    Plant q = p;   // enforce_window inherited false: the nearest solution
                    q.R = so3_spec::exp_so3(hh * w) * p.R;
                    q.hold_elevation();
                    return q.camera_az();
                };
                const double fdx = (wrapAngle(exact_az(h) - p.camera_az()) - wrapAngle(exact_az(-h) - p.camera_az())) / (2.0 * h);
                near((fdx - closed) / std::max(1.0, std::abs(closed)), 0.0, 1e-6, "the closed form must be the exact joint's azimuth rate");
            }
            ++checked;
        }
        require(checked > 200, "the random camera-azimuth checks must run");
        // a case where the joint-rate clamp binds: a 20 rad/s rotation about x with the camera along +y
        {
            const Eigen::Vector3d c(0.0, 1.0, 0.0), y_b(0.98, 0.0, 0.2);
            const Eigen::Vector3d n = y_b.cross(c);
            const double eps = 45.0 * DEG;
            Plant p;
            p.R.col(0) = std::cos(eps) * c + std::sin(eps) * n;
            p.R.col(1) = y_b;
            p.R.col(2) = std::sin(eps) * c - std::cos(eps) * n;
            p.eps = eps;
            const Eigen::Vector3d w(20.0, 0.0, 0.0);
            const double authority = y_b.cross(c)(2);
            const double raw = -(w.cross(c)(2)) * authority / (authority * authority + 0.04);
            require(std::abs(raw) > 3.0 * MAX_BODY, "the clamp case must reach the joint-rate clamp");
            const double law = cameraAzimuthRate(w, c, y_b, 1.0, MAX_BODY);
            const Eigen::Vector3d c_b(std::cos(eps), 0.0, std::sin(eps));
            const double w_s = clamp(raw, -3.0 * MAX_BODY, 3.0 * MAX_BODY);
            const double h = 1e-6;
            auto model_az = [&](double hh) {
                const Eigen::Vector3d cb = so3_spec::exp_so3(hh * w_s * Eigen::Vector3d::UnitY()) * c_b;
                const Eigen::Vector3d cw = so3_spec::exp_so3(hh * w) * p.R * cb;
                return std::atan2(cw(1), cw(0));
            };
            const double fd = (wrapAngle(model_az(h) - model_az(0.0)) - wrapAngle(model_az(-h) - model_az(0.0))) / (2.0 * h);
            near(fd, law, 1e-6 * std::max(1.0, std::abs(law)), "cameraAzimuthRate must use the clamped joint rate");
        }
        std::printf("cameraAzimuthRate against the finite difference of its joint model: %d random rotations (regularised and exact\n"
                    "joint), the joint-rate clamp case apart; worst az fd - law in the ladder %.1e rad/s\n", checked, worst_fd);
    }

    // ---- 4. the restated flying tail is compute_control's tail -----------------------------------

    // The controller as the node configures it for the AirSim interceptor profile (the launch
    // quarantine test's flight_controller()).
    AdvancedHybridController flight_controller()
    {
        AdvancedHybridController c(K_ATT, K_YAW, 40.0, 65.0, 0.6, 0.6, 0.65, 12.0, true,
                                   M_PI / 2.0, 3.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_a_z_slew(20.0);
        c.set_gimbal(true);
        c.set_g(G);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(1.5, 4.0, 25.0);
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
        c.set_max_yaw_rate(RAIL);
        return c;
    }

    void test_the_flight_tail_is_compute_control()
    {
        const Eigen::Matrix3d R_c0_b = node_R_b2c_base().transpose();
        for (double frac : {0.0, 1.0}) {
        for (double B : {0.0, 0.6, 1.0}) {
            AdvancedHybridController c = flight_controller();
            c.set_yaw_hold_rate_max(B);
            c.set_yaw_hold_twist_frac(frac);
            int compared = 0, hold_ticks = 0, twist_ticks = 0;
            for (int i = 0; i < 240; ++i) {
                // a scripted attitude: banking and pitching around a 40 deg dive while the heading swings
                const double t = i * 0.01;
                const Eigen::Matrix3d R = rpy(25.0 * DEG * std::sin(2.0 * t), (40.0 + 15.0 * std::sin(3.0 * t + 1.0)) * DEG, 0.3 * t);
                const double eps = (45.0 + 40.0 * (0.5 + 0.5 * std::sin(0.7 * t))) * DEG;
                const Eigen::Matrix3d R_c2n = R * so3_spec::rot_y(-eps) * R_c0_b;
                const double az_bore = boresightAzimuth(R, &R_c2n);
                const double cam_el = std::asin(clamp(R_c2n(2, 2), -1.0, 1.0));
                const double los_az_err = 0.3 * std::sin(1.3 * t + 0.4);
                const double los_el = cam_el + 0.05 * std::sin(0.9 * t);
                const Eigen::Vector3d target(60.0 * std::cos(los_el) * std::cos(az_bore + los_az_err),
                                             60.0 * std::cos(los_el) * std::sin(az_bore + los_az_err),
                                             60.0 * std::sin(los_el));
                LesoInput in;
                in.active = true;
                in.vertical_pn = true;
                in.a_el = 2.0 * std::sin(0.5 * t);
                in.lam_el = los_el;
                in.a_az = 12.0 * std::sin(0.8 * t);
                in.range_valid = true;
                in.pn_n = 3.5;
                const Eigen::Vector3d v_own(12.0, 0.0, -3.0);
                const std::vector<double> out = c.compute_control(R, az_bore, los_az_err, target, los_el, t, 12.0, -3.0, 0.0,
                                                                  Eigen::Vector3d::Zero(), cam_el, in, v_own, 9.0);
                // the reference the controller flew this tick, rebuilt from its own diagnostics exactly as
                // its (C) block does
                const double tf = c.last_debug_.tilt_fwd, tl = c.last_debug_.tilt_left;
                const double tilt_mag = std::hypot(tf, tl);
                const Eigen::Vector2d fwd_h(std::cos(az_bore), std::sin(az_bore));
                const Eigen::Vector2d left_h(-std::sin(az_bore), std::cos(az_bore));
                const Eigen::Vector2d s_az = (tilt_mag > 1e-9) ? ((tf * fwd_h + tl * left_h) / tilt_mag) : fwd_h;
                const Eigen::Vector3d z_cmd(std::sin(tilt_mag) * s_az(0), std::sin(tilt_mag) * s_az(1), std::cos(tilt_mag));
                double swing = NaN, world = NaN, twist = NaN;
                const Eigen::Vector3d mine = flight_tail(R, z_cmd, los_az_err, az_bore, cam_el, B, &swing, &world, frac, &twist);
                char message[160];
                std::snprintf(message, sizeof(message), "tick %d, B %.1f, fraction %.0f: the restated tail must be compute_control's rates", i, B, frac);
                require(mine(0) == out[1] && mine(1) == out[2] && mine(2) == out[3], message);
                require(!std::isnan(c.last_debug_.yaw_hold_swing) == !std::isnan(swing), "the hold's gate must agree with compute_control's");
                if (!std::isnan(swing)) {
                    ++hold_ticks;
                    require(swing == c.last_debug_.yaw_hold_swing && world == c.last_debug_.yaw_hold_world &&
                            twist == c.last_debug_.yaw_hold_twist,
                            "the hold's swing and both its parts must be compute_control's, bit for bit");
                    if (frac > 0.0 && std::abs(twist) > 1e-3)
                        ++twist_ticks;
                    if (frac > 0.0)
                        require(world == 0.0, "with the fraction 1 nothing goes to the world-vertical part");
                    else
                        require(twist == 0.0 && c.last_debug_.yaw_hold_sens == 0.0, "with the fraction 0 no thrust-axis part is asked");
                }
                // with the heading term zero and the hold off, the tilt part is tiltChannelRates in p and q
                // (and in r wherever the rail does not bind): the geodesic of the flying law
                const Eigen::Vector3d tilt = tiltChannelRates(R, z_cmd, K_ATT, MAX_BODY);
                const Eigen::Vector3d tilt_only = flight_tail(R, z_cmd, 0.0, az_bore, cam_el, 0.0);
                require(tilt_only(0) == tilt(0) && tilt_only(1) == tilt(1), "the tilt part must be tiltChannelRates in p and q");
                if (std::abs(tilt(2)) <= RAIL)
                    require(tilt_only(2) == tilt(2), "the tilt part must be tiltChannelRates in r below the rail");
                ++compared;
            }
            require(compared == 240, "every tick must be compared");
            if (B > 0.0)
                require(hold_ticks > 100, "the hold must act on most of the scripted ticks");
            else
                require(hold_ticks == 0, "with the budget 0 the hold never acts");
            if (frac > 0.0 && B > 0.0)
                require(twist_ticks > 20, "with the fraction 1 the thrust-axis part must act on a good share of the ticks");
            std::printf("flight tail vs compute_control, fraction %.0f, B %.1f: %d ticks bit for bit, the hold acting on %d, the thrust-axis part on %d\n",
                        frac, B, compared, hold_ticks, twist_ticks);
        }
        }
    }
}

int main()
{
    test_the_reference_s_math();
    std::printf("reference math: vee, R_c0_b == R_b2c_base_^T, back-projection == pixelToLosNav, R_d a rotation, e_R == sin(theta) axis,\n"
                "-K e_R converges, omega_ff == psi_dot R^T e_z, the azimuth map and its inverse: PASS\n");
    test_the_spec_s_test2();
    test_the_twist_term_on_this_seeker();
    test_the_flight_tail_is_compute_control();
    std::printf("so3_spec_reference_test: ALL PASS\n");
    return 0;
}
