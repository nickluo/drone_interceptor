#pragma once

// REFERENCE, NOT FLIGHT CODE. A faithful C++ transcription of the SO3DecoupledController of
// doc/so3_decoupled_control_spec.md (section 6, its Python template), so that test/so3_spec_reference_test.cpp
// can put numbers behind the project's decision not to fly the spec's literal law. It is compared
// there, in the spec's own Test 2, with the flying two-channel law's tail; nothing in src/ includes
// it.
//
// Frames as the spec defines them (section 2.1): world ENU (z up), body FLU, camera RDF, and the
// camera's zero-joint mount in the body R_C0^B (optical axis = camera +Z = body +X). The joint
// angle alpha_g is the spec's: a right-hand rotation about the body's +Y, NOSE-DOWN POSITIVE
// (alpha_g > 0 looks down). The vehicle's "camera eps above the nose" is alpha_g = -eps, and its
// MISSION window [45, 110] deg above the nose is alpha_g in [-110, -45] deg.
//
// Two variants:
//   Verbatim             the spec's step() as written.
//   BoresightReferenced  the same law with its heading made consistent. The spec references
//                        lambda_az to the BODY YAW (F_L = R_z(psi_img)) and feeds the body yaw
//                        psi_des into b1c, but the constructed nose b1d = unit(b1c - (b1c.b3d) b3d)
//                        has the azimuth atan(tan psi / cos^2(tilt)), not psi: its e_R term and its
//                        feed-forward R^T [0,0,psi_dot] pull against each other. Here the error is
//                        the CAMERA azimuth's (the quantity the seeker's heading loop can act on
//                        1:1 with a world-vertical rotation), psi_des is the camera azimuth's
//                        lookahead, and b1c is built at the azimuth whose Gram-Schmidt projection
//                        puts the NOSE where that camera-referenced heading wants it: the inverse of
//                        the spec's azimuth map, applied to psi_des minus the camera-minus-nose
//                        azimuth offset of the current attitude (zero at zero bank). With the camera
//                        on the target and psi_dot = 0, R_d = R exactly: e_R and the feed-forward
//                        agree at the equilibrium.
// The defaults are the spec's: mass 1.5, g 9.80665, kr [8, 8, 3.5], kp_yaw_ibvs 2.0,
// max_yaw_rate 1.5, max_tilt 75 deg, max_omega [4, 4, 2], t_min 2, t_max 45; the gimbal command's
// clip [-80, +30] deg, the f_min guard 1.0 m/s^2 and the Gram-Schmidt guard 1e-3 are the spec's text
// (sections 4.1, 5.1, 5.2).

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>

namespace so3_spec
{

constexpr double kDeg = M_PI / 180.0;
constexpr double kPi = 3.14159265358979323846;

// (.)^vee: the antisymmetric matrix to its 3-vector (spec 5.3: [S32, S13, S21]); hat is its inverse.
inline Eigen::Vector3d vee(const Eigen::Matrix3d& S)
{
    return Eigen::Vector3d(S(2, 1), S(0, 2), S(1, 0));
}

inline Eigen::Matrix3d hat(const Eigen::Vector3d& v)
{
    Eigen::Matrix3d S;
    S << 0.0, -v(2), v(1),
         v(2), 0.0, -v(0),
         -v(1), v(0), 0.0;
    return S;
}

// The spec's rot_y / rot_z.
inline Eigen::Matrix3d rot_y(double angle)
{
    const double c = std::cos(angle), s = std::sin(angle);
    Eigen::Matrix3d R;
    R << c, 0.0, s,
         0.0, 1.0, 0.0,
         -s, 0.0, c;
    return R;
}

inline Eigen::Matrix3d rot_z(double angle)
{
    const double c = std::cos(angle), s = std::sin(angle);
    Eigen::Matrix3d R;
    R << c, -s, 0.0,
         s, c, 0.0,
         0.0, 0.0, 1.0;
    return R;
}

// exp of a rotation vector (Rodrigues): the plant's integration step and the e_R identity's tool.
inline Eigen::Matrix3d exp_so3(const Eigen::Vector3d& w)
{
    const double a = w.norm();
    if (a < 1e-12)
        return Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d K = hat(w / a);
    return Eigen::Matrix3d::Identity() + std::sin(a) * K + (1.0 - std::cos(a)) * (K * K);
}

inline double wrap_pi(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

inline double clip(double v, double lo, double hi)
{
    return std::max(lo, std::min(hi, v));
}

struct Params
{
    double mass = 1.5;
    double g = 9.80665;
    Eigen::Vector3d kr = Eigen::Vector3d(8.0, 8.0, 3.5);
    double kp_yaw_ibvs = 2.0;
    double max_yaw_rate = 1.5;      // rad/s
    double max_tilt_rad = 75.0 * kDeg;
    Eigen::Vector3d max_omega = Eigen::Vector3d(4.0, 4.0, 2.0);   // rad/s, per axis
    double t_min = 2.0;             // N
    double t_max = 45.0;            // N
    // The spec's text, not its dataclass: the gimbal command's clip (4.1), the zero guard (5.1),
    // the Gram-Schmidt guard (5.2), the yaw-rate derating above 55 deg of tilt (4.3).
    double gimbal_min = -80.0 * kDeg;
    double gimbal_max = 30.0 * kDeg;
    double f_min = 1.0;             // m/s^2
    double guard_eps = 1e-3;
    double derate_from = 55.0 * kDeg;
    double derate_span = 30.0 * kDeg;
    double yaw_scale_min = 0.3;
};

struct StateInput
{
    Eigen::Matrix3d R_bw = Eigen::Matrix3d::Identity();        // body -> world now
    Eigen::Matrix3d R_bw_img = Eigen::Matrix3d::Identity();    // body -> world at the exposure
    double alpha_g_img = 0.0;     // rad, the joint at the exposure (nose-down positive)
    double alpha_g_now = 0.0;     // rad, the joint now (BoresightReferenced reads the camera azimuth now)
    double body_pitch = 0.0;      // rad, the body pitch now (nose-down positive)
    double psi_curr = 0.0;        // rad, the body yaw now
    Eigen::Vector2d uv = Eigen::Vector2d::Zero();              // px, principal-point-relative
    Eigen::Matrix3d K_inv = Eigen::Matrix3d::Identity();       // K^-1
    Eigen::Vector3d a_des_w = Eigen::Vector3d::Zero();         // m/s^2, the PN output in the world
};

struct ControlOutput
{
    Eigen::Vector3d omega_cmd = Eigen::Vector3d::Zero();   // rad/s, body FLU [p, q, r], clipped
    double thrust_cmd = 0.0;                               // N
    double gimbal_pitch_cmd = 0.0;                         // rad
    double lambda_az = 0.0;                                // rad
    double lambda_el = 0.0;                                // rad
    // The intermediate values, for the tests.
    Eigen::Vector3d r_c = Eigen::Vector3d::UnitZ();        // the back-projected ray, RDF
    Eigen::Vector3d r_w = Eigen::Vector3d::UnitZ();        // the ray in the world
    Eigen::Matrix3d R_cb = Eigen::Matrix3d::Identity();    // camera -> body at the exposure
    double psi_img = 0.0;                                  // rad, the body yaw at the exposure
    Eigen::Matrix3d R_bl_img = Eigen::Matrix3d::Identity();
    double target_az_w = 0.0;                              // rad, the target's world azimuth (the ray's)
    double cam_az_img = 0.0;                               // rad, the camera's azimuth at the exposure
    double cam_az_now = 0.0;                               // rad, the camera's azimuth now
    double yaw_scale = 1.0;
    double psi_dot_des = 0.0;                              // rad/s
    double psi_des = 0.0;                                  // rad
    double nose_az_des = 0.0;                              // rad, BoresightReferenced: the nose azimuth b1c is built for
    Eigen::Vector3d f_des = Eigen::Vector3d::UnitZ() * 9.80665;
    Eigen::Vector3d b3d = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d b1c = Eigen::Vector3d::UnitX();
    Eigen::Vector3d b2d = Eigen::Vector3d::UnitY();
    Eigen::Vector3d b1d = Eigen::Vector3d::UnitX();
    Eigen::Matrix3d R_d = Eigen::Matrix3d::Identity();
    Eigen::Vector3d e_R = Eigen::Vector3d::Zero();
    Eigen::Vector3d omega_ff_b = Eigen::Vector3d::Zero();
    bool guard_used = false;                               // the Gram-Schmidt guard fired
};

enum class Variant
{
    Verbatim,
    BoresightReferenced
};

// The azimuth of the horizontal reference vector b1c whose Gram-Schmidt projection onto the plane
// orthogonal to b3d has the azimuth `nose_az`: the exact inverse of the spec's map
// nu = atan(tan psi / cos^2(tilt)) (around the tilt's own azimuth), written with atan2 so that the
// result stays in the half-plane of `nose_az` (no flip by 180 deg near nu = +-90 deg from the tilt
// azimuth). At zero tilt it is `nose_az` itself.
inline double b1c_azimuth_for_nose(const Eigen::Vector3d& b3d, double nose_az)
{
    const double tilt_az = std::atan2(b3d(1), b3d(0));
    const double cos2 = b3d(2) * b3d(2);
    const double delta = wrap_pi(nose_az - tilt_az);
    return tilt_az + std::atan2(cos2 * std::sin(delta), std::cos(delta));
}

class SO3DecoupledController
{
public:
    explicit SO3DecoupledController(const Params& p = Params(), Variant variant = Variant::Verbatim)
        : p_(p), variant_(variant)
    {
        // R_C0^B: the spec's (2.1); the node's R_b2c_base_ transposed (interceptor_node.cpp).
        R_c0_b_ << 0.0, 0.0, 1.0,
                  -1.0, 0.0, 0.0,
                   0.0, -1.0, 0.0;
    }

    const Params& params() const { return p_; }
    Variant variant() const { return variant_; }
    const Eigen::Matrix3d& R_c0_b() const { return R_c0_b_; }
    const Eigen::Vector3d& b3d_prev() const { return b3d_prev_; }
    const Eigen::Vector3d& b2d_prev() const { return b2d_prev_; }

    // The spec's step(), line for line.
    ControlOutput step(const StateInput& s, double dt_lookahead = 0.05)
    {
        ControlOutput o;
        // 1. Measurement de-rotation: the software virtual gimbal.
        Eigen::Vector3d r_c = s.K_inv * Eigen::Vector3d(s.uv(0), s.uv(1), 1.0);
        r_c.normalize();
        o.r_c = r_c;
        o.R_cb = rot_y(s.alpha_g_img) * R_c0_b_;
        o.psi_img = std::atan2(s.R_bw_img(1, 0), s.R_bw_img(0, 0));
        o.R_bl_img = rot_z(o.psi_img).transpose() * s.R_bw_img;
        o.r_w = s.R_bw_img * o.R_cb * r_c;
        o.target_az_w = std::atan2(o.r_w(1), o.r_w(0));
        const Eigen::Vector3d c_img = s.R_bw_img * o.R_cb.col(2);
        o.cam_az_img = std::atan2(c_img(1), c_img(0));
        if (variant_ == Variant::Verbatim) {
            const Eigen::Vector3d r_l = o.R_bl_img * o.R_cb * r_c;
            o.lambda_az = std::atan2(r_l(1), r_l(0));
            o.lambda_el = std::atan2(r_l(2), std::hypot(r_l(0), r_l(1)));
        } else {
            o.lambda_az = wrap_pi(o.target_az_w - o.cam_az_img);
            o.lambda_el = std::asin(clip(o.r_w(2), -1.0, 1.0));
        }

        // 2. The gimbal pitch command and the IBVS yaw command.
        o.gimbal_pitch_cmd = clip(-s.body_pitch - o.lambda_el, p_.gimbal_min, p_.gimbal_max);
        const double current_tilt = std::acos(clip(s.R_bw(2, 2), -1.0, 1.0));
        o.yaw_scale = clip(1.0 - std::max(0.0, current_tilt - p_.derate_from) / p_.derate_span,
                           p_.yaw_scale_min, 1.0);
        o.psi_dot_des = clip(p_.kp_yaw_ibvs * o.lambda_az, -p_.max_yaw_rate * o.yaw_scale,
                             p_.max_yaw_rate * o.yaw_scale);
        if (variant_ == Variant::Verbatim) {
            o.psi_des = s.psi_curr + o.psi_dot_des * dt_lookahead;
        } else {
            // The camera's azimuth now (the joint now, the attitude now), the lookahead on it, and
            // the nose azimuth that the camera-referenced heading stands for: psi_des minus the
            // camera-minus-nose azimuth offset of the current attitude.
            const Eigen::Vector3d c_now = s.R_bw * rot_y(s.alpha_g_now) * R_c0_b_.col(2);
            o.cam_az_now = std::atan2(c_now(1), c_now(0));
            o.psi_des = o.cam_az_now + o.psi_dot_des * dt_lookahead;
            const double offset = wrap_pi(o.cam_az_now - s.psi_curr);
            o.nose_az_des = o.psi_des - offset;
        }

        // 3. SO(3) attitude construction.
        o.f_des = s.a_des_w + Eigen::Vector3d(0.0, 0.0, p_.g);
        const double f_norm = o.f_des.norm();
        if (f_norm < p_.f_min) {
            o.b3d = b3d_prev_;
        } else {
            o.b3d = o.f_des / f_norm;
            const Eigen::Vector3d e3 = Eigen::Vector3d::UnitZ();
            const double cos_tilt = clip(o.b3d.dot(e3), -1.0, 1.0);
            if (std::acos(cos_tilt) > p_.max_tilt_rad) {
                const Eigen::Vector3d horiz = o.b3d - cos_tilt * e3;
                const double horiz_norm = horiz.norm();
                if (horiz_norm > 1e-6)
                    o.b3d = std::sin(p_.max_tilt_rad) * (horiz / horiz_norm) + std::cos(p_.max_tilt_rad) * e3;
            }
            b3d_prev_ = o.b3d;
        }
        const double b1c_az = (variant_ == Variant::Verbatim) ? o.psi_des : b1c_azimuth_for_nose(o.b3d, o.nose_az_des);
        o.b1c = Eigen::Vector3d(std::cos(b1c_az), std::sin(b1c_az), 0.0);
        Eigen::Vector3d c = o.b3d.cross(o.b1c);
        const double c_norm = c.norm();
        o.guard_used = false;
        if (c_norm < p_.guard_eps) {
            // Degenerate: reuse the last b2d and re-orthogonalise it.
            o.guard_used = true;
            o.b2d = b2d_prev_ - b2d_prev_.dot(o.b3d) * o.b3d;
            o.b2d.normalize();
        } else {
            o.b2d = c / c_norm;
            b2d_prev_ = o.b2d;
        }
        o.b1d = o.b2d.cross(o.b3d);
        o.R_d.col(0) = o.b1d;
        o.R_d.col(1) = o.b2d;
        o.R_d.col(2) = o.b3d;

        // 4. The attitude error and the coordinated yaw feed-forward.
        o.e_R = 0.5 * vee(o.R_d.transpose() * s.R_bw - s.R_bw.transpose() * o.R_d);
        o.omega_ff_b = s.R_bw.transpose() * Eigen::Vector3d(0.0, 0.0, o.psi_dot_des);
        Eigen::Vector3d omega_cmd = -p_.kr.cwiseProduct(o.e_R) + o.omega_ff_b;
        for (int i = 0; i < 3; ++i)
            omega_cmd(i) = clip(omega_cmd(i), -p_.max_omega(i), p_.max_omega(i));
        o.omega_cmd = omega_cmd;
        const Eigen::Vector3d b3_curr = s.R_bw.col(2);
        o.thrust_cmd = clip(p_.mass * o.f_des.dot(b3_curr), p_.t_min, p_.t_max);
        return o;
    }

private:
    Params p_;
    Variant variant_;
    Eigen::Matrix3d R_c0_b_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d b3d_prev_ = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d b2d_prev_ = Eigen::Vector3d::UnitY();
};

}  // namespace so3_spec
