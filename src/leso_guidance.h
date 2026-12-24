#pragma once

// LESO guidance backend — gyro-decoupled LOS filter + per-channel 3rd-order
// multi-rate LESO + eta (1/t_go) estimator for high-dynamic-target interception.
//
// The Python prototype (prototype/leso_core.py, closed-loop in
// prototype/sim_test_leso.py) is the 2026-11 design, not a mirror of this stack:
// it still scales the observer's input by a width prior (b0 = s/L_nom), filters
// eta with a Kalman filter and flies its own axial chain. The requirement, the
// principles and the scheme: doc/leso.md. The implementation, the parameters and
// the dated record of the decisions (later entries supersede earlier ones):
// doc/leso_dev_plan.md, section 0 and the log behind it. Highlights:
//   - Pole-matched ONE-SHOT correction per frame, applied at the measurement
//     epoch and re-propagated to now (NOT the proposal's batch gains — 2.76x/
//     3.29x too hot and discretely unstable past wo~25 at 30 Hz vision; nor the
//     ZOH held-innovation form, which carried a staircase bias into d-hat).
//   - ENU z-up basis {e_R, e_az, e_el}, right-handed (e_az x e_el = e_R);
//     leso.md's NED basis pasted verbatim mirrors the elevation channel.
//   - No estimator state and no target width enters the stack (since
//     2026-12-21; until then b0 = box size / focal / a FIXED width prior,
//     estimation.w_guess). The only notion of range is the SCALE-FREE range
//     R_sf = Vc_own / eta, the ownship closing speed over the optical
//     expansion = own closing speed x time-to-go. It scales the observer's
//     known ownship-acceleration input (b0 = 1 / R_sf) and is handed to the
//     node for the range-keyed gates (LesoOutput::range_sf). Its error is the
//     target's own radial motion (Vc_own / Vc_true) times the expansion's:
//     +8-40 % inside 45 m in the simulator's orbits (the balloon recedes along
//     the sight line), -20-35 % in the hover handover, p10-p90 +-25 % around
//     those (tools/airsim_diag recordings, 2026-12-18). Every command term
//     is scale-free (PN on the measured ownship closing speed, APN bias on
//     r_hat = Vc_own/eta).
//   - The optical expansion eta comes from a causal local slope of the box
//     size (EtaSlopeEstimator, 2026-11-30), not from the size Kalman filter,
//     which assumed 15% size noise and was clamped at 0.25. The quotient
//     Vc_own / eta is noisy (the fit's end-point slope) and its first fits
//     are off by 2-4x, so the stack forms R_sf from it with a ramp-free
//     robust smoother (updateRange): the median of R + ownship closing
//     displacement over a short window, less that displacement. The
//     expansion estimator is fed from the first accepted box, the launch
//     quarantine included: during the quarantine the box's growth lags the
//     launch acceleration by a family-dependent 20-80 % (measured), so the
//     range it gives is not formed at all (nothing measured inside the
//     quarantine enters it, whatever the caller steps) until the quarantine
//     is over - by then the fit has 2 s of history, and the smoother's
//     ring starts clean.
//   - eta is carried from the fit's newest frame to now with d eta/dt = eta^2
//     + u eta (exact for constant-V closing; it covers the box latency); the
//     legacy size Kalman filter below predicts eta += eta^2*dt the same way.
//   - Guards: |lam_dot|-scheduled N, eta-keyed authority ramp and close
//     attenuation, x2 deadband, the az channel's kinematic cos(el) inside the
//     a_lat_max clamp (cos^2(el) only by the declared default), d-hat feedforward
//     gated on b0 (default OFF), stale-vision taper, d_max = 15 rad/s^2.

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>

#include "utils.h"

namespace leso {

inline constexpr double kDefaultWo = 15.0;   // rad/s (sweeps: 15 beats 22/28)
inline constexpr double kEtaMin = 0.25;      // 1/s  (t_go <= 4 s)
inline constexpr double kEtaMax = 10.0;      // 1/s  (t_go >= 0.1 s)

// ---------------------------------------------------------------------------
// LOS basis (ENU z-up): lambda_az = atan2(q_y, q_x), lambda_el = +asin(q_z).
//   e_R  = [cos el cos az, cos el sin az,  sin el]
//   e_az = [-sin az,       cos az,        0     ]   (horizontal, CCW of LOS)
//   e_el = [-sin el cos az, -sin el sin az, cos el]  (z-comp +cos el: up)
// Right-handed: e_az x e_el = e_R. Channel dynamics (spherical kinematics):
//   ddot_lam = -b0 * a_M_perp + d,  b0 ~ 1/R,  d = a_T_perp/R + 2*eta*lam_dot.
// Sign check (az = el = 0): pursuer accel +e_az (+y) moves r = target - own
// toward -y => lam_az falls => the -b0*a_M term.
// ---------------------------------------------------------------------------
inline Eigen::Vector3d losRAz(double az, double el) {
    return {std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)};
}
inline Eigen::Vector3d losEAz(double az) {
    return {-std::sin(az), std::cos(az), 0.0};
}
inline Eigen::Vector3d losEEl(double az, double el) {
    return {-std::sin(el) * std::cos(az), -std::sin(el) * std::sin(az), std::cos(el)};
}

// ---------------------------------------------------------------------------
// Per-channel multi-rate 3rd-order LESO. State [x1, x2, x3] =
// [lambda, lambda_dot, d]. PURE predict on the measured ownship acceleration
// (one step per control tick of the node) + POLE-MATCHED ONE-SHOT correction
// per vision frame, at the measurement epoch (see the comment in visionUpdate:
// it replaces the proposal's Euler batch gains and a ZOH held-innovation variant).
// ---------------------------------------------------------------------------
struct LesoChannelConfig {
    double wo = kDefaultWo;          // observer bandwidth [rad/s]
    double d_max = 15.0;             // rad/s^2 clamp on x3 (true d <= ~10)
    double tau_d_relax = 1.5;        // s, x3 relaxation on long dropout
    double x2_max = 3.0;             // rad/s sanity clamp
    double innov_gate = 0.35;        // rad, glitch gate CAP on the innovation
    double stale_hold_s = 1.0;       // s, beyond this vision age: relax x3
    // Measurement-noise governor (AirSim close-range bbox jitter is 10-30x the
    // ROS-harness 1.5 px model; a fixed-wo one-shot correction then rails x2/d
    // and the yaw feedforward slams the boresight around, losing the target).
    // Scale the correction gains down with the EMA innovation magnitude.
    double innov_noise_ref = 0.02;   // rad, innovation |e| EMA considered clean
    double innov_gain_floor = 0.15;  // min gain scale (AirSim detector jitter
                                     // reaches ~0.4 rad/frame at close range)
    double innov_tau = 0.5;          // s, |e| EMA time constant
    int reject_reset_streak = 3;     // consecutive gate rejects -> soft reset
};

class MultiRateLESO3 {
public:
    explicit MultiRateLESO3(const LesoChannelConfig& cfg = LesoChannelConfig())
        : cfg_(cfg) {}

    void reset(double lam0, double t) {
        x_ = Eigen::Vector3d(lam0, 0.0, 0.0);
        t_meas_ = t;
        t_state_ = t;
        initialized_ = true;
        hist_n_ = 0;
        hist_head_ = 0;
    }

    bool initialized() const { return initialized_; }
    double lam() const { return x_(0); }
    double lamDot() const { return x_(1); }
    double dHat() const { return x_(2); }
    double lastMeasT() const { return t_meas_; }
    int gatesRejected() const { return gates_rejected_; }
    double lastInnov() const { return last_innov_; }       // rad, last innovation e
    double lastGainScale() const { return last_gain_scale_; }

    // New decoupled measurement at epoch t_meas. The observer state is at t_state_now
    // (>= t_meas: a bbox arrives ~50-100 ms AFTER its exposure), so the correction is
    // applied AT THE MEASUREMENT EPOCH and the state is then re-propagated to now with
    // the stored ownship-acceleration inputs (rewind / correct / replay).
    //
    // Why (2026-11-25, found by replaying a full-rate AirSim recording): the earlier
    // form computed the innovation against a FIRST-ORDER retrodicted state
    // (x1 - x2*lag) but added the pole-matched gains — designed for a correction at the
    // measurement epoch — to the CURRENT state. With lag = 87 ms (the real bbox latency;
    // the harness has 50 ms, which hid it) the innovation decay factor became
    // 1 - k1 - k2*T + k2*lag ~ 0.8-1.0 instead of the designed 0.22: x1 corrected slowly
    // while x2 kept taking full K2*e kicks. Measured on the recording: x2 error rms
    // 0.7-0.9 rad/s while the true LOS rate was 0.03-0.06 (sign agreement 30-45%), so
    // the lateral command was a random +-8 m/s^2 bang-bang.
    //
    // Correction at the epoch: x += K*e, K = [1-m^3, 3(1-m)^2(1+m)/(2T), (1-m)^3/T^2],
    // m = exp(-wo*T), T = frame interval — all eigenvalues of the discrete error map at
    // m (verified to 1e-5), unconditionally stable for any frame gap.
    // Tiered dropout policy: gap > 0.3 s RESETS; the innovation gate is adaptive
    // (10-sigma of measurement noise + predicted x2 drift over the gap, capped by
    // innov_gate); gap > 2 frames decays x3 (stale disturbance info).
    bool visionUpdate(double lam_meas, double t_meas, double t_state_now) {
        if (!initialized_) {
            reset(lam_meas, t_meas);
            return true;
        }
        const double gap = t_meas - t_meas_;
        if (gap <= 0.0) return false;                     // duplicate / out-of-order stamp
        if (gap > 0.3) {
            reset(lam_meas, t_meas);
            return true;
        }

        // ---- locate the interval that contains the measurement epoch
        Eigen::Vector3d x_at = x_;
        int k = -1;                                       // ring index of that interval
        double h = 0.0;                                   // partial step length to t_meas
        double u_k = 0.0;                                 // its input
        for (int n = 0; n < hist_n_; ++n) {
            const int idx = (hist_head_ + hist_n_ - 1 - n) % kHist;   // newest first
            const Snap& sn = hist_[idx];
            if (t_meas >= sn.t0 && t_meas < sn.t0 + sn.dt) {
                k = idx;
                if (sn.has_m && t_meas >= sn.tm) {
                    x_at = Eigen::Vector3d(sn.xm[0], sn.xm[1], sn.xm[2]);
                    h = t_meas - sn.tm;
                } else {
                    x_at = Eigen::Vector3d(sn.x0[0], sn.x0[1], sn.x0[2]);
                    h = t_meas - sn.t0;
                }
                u_k = sn.u;
                break;
            }
        }
        bool in_history = (k >= 0);
        double lead = 0.0;                                 // epoch ahead of the state [s]
        double lag_fb = 0.0;                               // fallback: epoch behind the state
        if (in_history) {
            if (h > 0.0) {                                // Euler partial step to the epoch
                x_at(0) += x_at(1) * h;
                x_at(1) += (x_at(2) - u_k) * h;
            }
        } else if (t_meas < t_state_) {
            // too old for the history (or none recorded yet): second-order retrodiction,
            // and the corrected state is re-propagated to t_state_ below with the last
            // input (the first-order form left x1 short by x2*lag)
            lag_fb = clamp(t_state_ - t_meas, 0.0, 0.2);
            x_at(0) += -x_at(1) * lag_fb + 0.5 * (x_at(2) - u_last_) * lag_fb * lag_fb;
            x_at(1) += -(x_at(2) - u_last_) * lag_fb;
        } else if (t_meas > t_state_) {
            // measurement epoch slightly AHEAD of the state (latency < one control period):
            // the innovation must be taken against the state predicted to the epoch, not
            // against the state at t_state_ — otherwise e carries a -lamdot*delta bias that
            // K2/K3 turn into a frame-rate ripple (seen: 3-frame limit cycle, x3 swinging
            // 0.05..0.48 around a true 0.25 rad/s^2 at lamdot = -1 rad/s)
            lead = std::min(t_meas - t_state_, 0.05);
            x_at(0) += x_at(1) * lead;
        }
        // else (t_meas == t_state_): correct the state in place

        double e = lam_meas - x_at(0);
        while (e > M_PI) e -= 2.0 * M_PI;
        while (e < -M_PI) e += 2.0 * M_PI;
        last_innov_ = e;
        const double gate = std::min(std::max(10.0 * std::sqrt(0.0015 * 0.0015 +
                                                    x_at(1) * x_at(1) * gap * gap), 0.05),
                                     cfg_.innov_gate);
        const double T = clamp(gap, 0.005, 0.3);
        if (std::abs(e) > gate) {
            ++gates_rejected_;
            if (++reject_streak_ < cfg_.reject_reset_streak) return false;
            // sustained rejects: the free-running state has diverged from the
            // measurements — re-initialise AT THE EPOCH (angle = measurement,
            // derivatives zero) and let the replay below carry it forward
            x_at = Eigen::Vector3d(lam_meas, 0.0, 0.0);
            reject_streak_ = 0;
            last_gain_scale_ = 0.0;
        } else {
            reject_streak_ = 0;
            if (gap > 0.067) {
                x_at(2) *= std::exp(-gap / 0.5);
            }
            // measurement-noise governor: scale the pole-matched gains with the
            // EMA innovation magnitude (clean -> full gain; noisy detector -> the
            // correction de-tunes instead of railing x2/d)
            const double a_innov = clamp(T / cfg_.innov_tau, 0.0, 1.0);
            innov_ema_ += a_innov * (std::abs(e) - innov_ema_);
            const double gain_scale = clamp(cfg_.innov_noise_ref /
                                                std::max(innov_ema_, 1e-6),
                                            cfg_.innov_gain_floor, 1.0);
            last_gain_scale_ = gain_scale;
            const double m = std::exp(-cfg_.wo * T);
            const double k1 = gain_scale * (1.0 - m * m * m);
            const double k2 = gain_scale * 3.0 * (1.0 - m) * (1.0 - m) * (1.0 + m) / (2.0 * T);
            const double k3 = gain_scale * (1.0 - m) * (1.0 - m) * (1.0 - m) / (T * T);
            // per-frame state-jump caps: K2*e can reach 3.9 rad/s in ONE frame at
            // wo=15/30 Hz — a single outlier then rails x2 before any gate reacts.
            x_at(0) += k1 * e;
            x_at(1) = clamp(clamp(x_at(1) + k2 * e, x_at(1) - 0.35, x_at(1) + 0.35),
                            -cfg_.x2_max, cfg_.x2_max);
            x_at(2) = clamp(clamp(x_at(2) + k3 * e, x_at(2) - 1.5, x_at(2) + 1.5),
                            -cfg_.d_max, cfg_.d_max);
        }

        // ---- replay forward to the state epoch with the stored inputs
        Eigen::Vector3d x = x_at;
        if (in_history) {
            {
                Snap& sk = hist_[k];
                sk.has_m = true;
                sk.tm = t_meas;
                for (int i = 0; i < 3; ++i) sk.xm[i] = x(i);
                const double rem = (sk.t0 + sk.dt) - t_meas;
                if (rem > 1e-9) {
                    x(0) += x(1) * rem;
                    x(1) += (x(2) - sk.u) * rem;
                }
            }
            // intervals AFTER k, oldest-first: each one restarts from the replayed state
            const int after = (hist_head_ + hist_n_ - 1 - k + kHist) % kHist;
            for (int n = 1; n <= after; ++n) {
                Snap& sn = hist_[(k + n) % kHist];
                for (int i = 0; i < 3; ++i) sn.x0[i] = x(i);
                sn.has_m = false;
                x(0) += x(1) * sn.dt;
                x(1) += (x(2) - sn.u) * sn.dt;
            }
            x(1) = clamp(x(1), -cfg_.x2_max, cfg_.x2_max);
            x(2) = clamp(x(2), -cfg_.d_max, cfg_.d_max);
        } else if (lead > 0.0) {
            // back-date the corrected state to t_state_ so the next step integrates a
            // full period from a consistent epoch
            x(0) -= x(1) * lead;
        } else if (lag_fb > 0.0) {
            // forward-date the corrected epoch state back to t_state_
            x(0) += x(1) * lag_fb + 0.5 * (x(2) - u_last_) * lag_fb * lag_fb;
            x(1) += (x(2) - u_last_) * lag_fb;
            x(1) = clamp(x(1), -cfg_.x2_max, cfg_.x2_max);
        }
        x_ = x;
        t_meas_ = t_meas;
        return true;
    }

    // One IMU/control-rate tick: PURE predict (a_M_perp measured, d held).
    // Vision older than stale_hold_s: relax d-hat toward 0. The interval is recorded
    // so a later-arriving measurement can be processed at its own epoch.
    void step(double dt, double t_now, double b0, double a_M_perp) {
        if (!initialized_ || dt <= 0.0) {
            t_state_ = t_now;
            return;
        }
        const double u = b0 * a_M_perp;
        u_last_ = u;
        push_snap(t_state_, dt, u);
        const double dx3 = ((t_now - t_meas_) > cfg_.stale_hold_s)
                               ? -x_(2) / cfg_.tau_d_relax : 0.0;
        x_(0) += x_(1) * dt;
        x_(1) = clamp(x_(1) + (x_(2) - u) * dt, -cfg_.x2_max, cfg_.x2_max);
        x_(2) = clamp(x_(2) + dx3 * dt, -cfg_.d_max, cfg_.d_max);
        t_state_ = t_now;
    }

private:
    // One predict interval of the state history: state at t0, the input u = b0*a_M_perp
    // applied over [t0, t0+dt], and (if a measurement fell inside it) the corrected
    // state xm at its epoch tm.
    struct Snap {
        double t0 = 0.0, dt = 0.0, u = 0.0;
        double x0[3] = {0.0, 0.0, 0.0};
        bool has_m = false;
        double tm = 0.0;
        double xm[3] = {0.0, 0.0, 0.0};
    };
    static constexpr int kHist = 64;      // 0.64 s at the 100 Hz control rate

    void push_snap(double t0, double dt, double u) {
        if (hist_n_ == kHist) {
            hist_head_ = (hist_head_ + 1) % kHist;
            --hist_n_;
        }
        Snap& s = hist_[(hist_head_ + hist_n_) % kHist];
        s = Snap();
        s.t0 = t0; s.dt = dt; s.u = u;
        for (int i = 0; i < 3; ++i) s.x0[i] = x_(i);
        ++hist_n_;
    }

    LesoChannelConfig cfg_;
    Eigen::Vector3d x_ = Eigen::Vector3d::Zero();
    bool initialized_ = false;
    double t_meas_ = -1.0;
    double t_state_ = -1.0;
    double innov_ema_ = 0.0;
    double last_innov_ = 0.0;
    double last_gain_scale_ = 1.0;
    int gates_rejected_ = 0;
    int reject_streak_ = 0;
    Snap hist_[kHist];
    double u_last_ = 0.0; // last predict input (fallback re-propagation)
    int hist_n_ = 0;      // number of valid intervals
    int hist_head_ = 0;   // ring index of the oldest
};

// ---------------------------------------------------------------------------
// Eta (1/t_go) filter: log-scale [xi, eta] Kalman, CV xi / eta^2 propagate.
// ---------------------------------------------------------------------------
struct EtaConfig {
    double q_eta = 0.02;       // (1/s)^2/s process PSD of eta (AirSim yaml 0.01)
    double sigma_px = 2.0;     // px, bbox size additive 1-sigma noise
    double sigma_frac = 0.0;   // MULTIPLICATIVE size noise (AirSim yaml 0.15 — its tracker
                               // over-bound jitter is +-15-25% of the size —
                               // dominant at large bboxes; a px-only model
                               // under-estimates r ~5x and the eta state gets
                               // slammed to its floor, starving PN lead:
                               // observed 14.55 m miss, 2026-11-19)
    double r_var_floor = 0.01; // absolute r floor
};

class EtaFilter {
public:
    explicit EtaFilter(const EtaConfig& cfg = EtaConfig()) : cfg_(cfg) {}

    void reset() { initialized_ = false; t_last_ = -1.0; s_ = 0.01; }

    bool initialized() const { return initialized_; }
    double s() const { return s_; }                       // last size = px/fx (~ W/R)
    double eta() const { return clamp(eta_, kEtaMin, kEtaMax); }
    double etaRaw() const { return eta_; }

    void update(double size_px, double fx, double t) {
        s_ = std::max(size_px, 1.0) / std::max(fx, 1.0);
        const double xi_meas = std::log(std::max(s_, 1e-4));
        // multiplicative + additive size-noise model with a floor (see
        // EtaConfig.sigma_frac)
        const double r_var = std::max({
            std::pow(cfg_.sigma_px / std::max(size_px, 1.0), 2),
            cfg_.sigma_frac * cfg_.sigma_frac,
            cfg_.r_var_floor });
        if (!initialized_) {
            xi_ = xi_meas;
            eta_ = 0.3;
            P_ = Eigen::Matrix2d::Zero();
            P_(0, 0) = r_var;
            P_(1, 1) = 0.25;
            initialized_ = true;
            t_last_ = t;
            return;
        }
        const double dt = clamp(t - t_last_, 0.005, 0.2);
        t_last_ = t;
        // predict: xi += eta*dt; eta += eta^2*dt (exact for constant-V closing;
        // a plain-CV predict under-estimates eta 30-50% mid-course)
        xi_ += eta_ * dt;
        eta_ = clamp(eta_ + eta_ * eta_ * dt, kEtaMin, kEtaMax);
        Eigen::Matrix2d F = Eigen::Matrix2d::Identity();
        F(0, 1) = dt;
        F(1, 1) = 1.0 + 2.0 * eta_ * dt;      // Jacobian of the eta^2 propagate
        Eigen::Matrix2d Q = Eigen::Matrix2d::Zero();
        Q(0, 0) = cfg_.q_eta * dt * dt * dt / 3.0;
        Q(0, 1) = Q(1, 0) = cfg_.q_eta * dt * dt / 2.0;
        Q(1, 1) = cfg_.q_eta * dt;
        P_ = F * P_ * F.transpose() + Q;
        // update on xi
        const double y = xi_meas - xi_;
        const double S = P_(0, 0) + r_var;
        const double k0 = P_(0, 0) / S;
        const double k1 = P_(1, 0) / S;
        xi_ += k0 * y;
        eta_ = clamp(eta_ + k1 * y, kEtaMin, kEtaMax);
        // Joseph form
        Eigen::Matrix2d IKH = Eigen::Matrix2d::Identity();
        IKH(0, 0) -= k0;
        IKH(0, 1) -= 0.0;
        Eigen::Matrix2d K; K << k0, 0.0, k1, 0.0;
        P_ = IKH * P_ * IKH.transpose() + K * Eigen::Matrix2d::Identity() * r_var * K.transpose();
    }

private:
    EtaConfig cfg_;
    double xi_ = 0.0, eta_ = 0.0, s_ = 0.01;
    Eigen::Matrix2d P_ = Eigen::Matrix2d::Identity() * 0.25;
    bool initialized_ = false;
    double t_last_ = -1.0;
};

// ---------------------------------------------------------------------------
// Optical expansion from the box size: a causal local slope.
//
// The box size s (px) of a target of apparent width W at range R is s = W fx / R, so
// eta = -d ln R / dt = d ln s / dt as long as W does not change. The EtaFilter above
// assumes 15% multiplicative size noise and a 10% variance floor and is clamped to
// >= 0.25. The boxes the tracker publishes have about 2% fast scatter (recordings of
// 2026-11-30), so that filter is far too slow (time constants of seconds), jumps at
// start-up, and sits on its floor for most of the flight beyond 35 m (true eta
// 0.11-0.23). This estimator takes the information as it is:
//   - per frame: the least-squares parabola of ln(sqrt(width * height)) against the
//     frame stamps over a window whose length follows eta (long when eta is small
//     and slowly changing, short when it is large), evaluated at the newest frame;
//     points off the fit by more than reject_sigma robust sigmas are dropped once
//     (a box that jumps when the detector re-initialises is not expansion);
//   - at any time: the fitted value is carried from the newest frame's stamp to now
//     with d eta / dt = eta^2 + u eta, u = (ownship acceleration along the sight
//     line) / ownship closing speed, which covers the box latency.
// On the recordings (50 flights, causal, tools/airsim_diag/width_prior): without
// the two additions below, eta / true eta = 0.90 / 0.94 / 0.89 / 0.84 / 0.81 at
// 35-50 / 25-35 / 15-25 / 10-15 / 5-10 m with p10-p90 within +-8..20%, against
// 1.21 / 0.78 / 0.72 / 0.70 / 0.63 within +-40..50% for the EtaFilter. Beyond 50 m
// (eta ~0.12: the box grows 0.1 px per frame) the spread stays wide.
// The bias left inside 25 m is not the target's appearance but the tracker: nanotrack
// updates the box size with  size <- size (1 - lr) + regressed lr  (lr = 0.348 x
// score x scale penalty, at most 0.348; the same line in the simulator tracker and
// in drone_tracker's nano_tracker.cpp) and does not filter the centre that way, so
// the published size lags its own stamp by a first-order filter of time constant
// (1 - lr) / lr per frame period - 0.07-0.12 s at 30 Hz (lr 0.22-0.33 on the
// recordings, 0.10 s at lr 0.25: size_tau) - and the lag costs more the faster the
// box grows: 13-36 % of the growth rate inside 15 m, 8-28 % of the size. The fit
// undoes it (undoSizeFilter). With that, on 102 recordings (Python reference,
// causal, tools/airsim_diag/width_prior/eta_delag.py): eta / true eta = 1.00 / 1.01 /
// 0.97 / 0.98 / 1.00 / 0.96 at 35-50 / 25-35 / 15-25 / 10-15 / 5-10 / 3-5 m (0.91 /
// 0.93 / 0.88 / 0.85 / 0.81 / 0.68 without, on the first 74), and the size x range
// is flat to 1.5 % from 35 m down to 10 m (it fell to 0.85 at 5-10 m without).
// In flight (the node's debug array against the truth; eta / true eta, median, 50-80 m then
// 35-50 ... 3-5 m): the 16 flights of tauC (2026-12-01, the estimator without the mark):
// 0.89 / 0.94 / 1.01 / 0.97 / 0.99 / 1.00 / 0.96, the EtaFilter on the same flights 2.26 /
// 1.20 / 0.76 / 0.74 / 0.71 / 0.65 / 0.57; the 12 new flights of 2026-12-02 (the estimator
// without the mark): 0.89 / 0.98 / 1.00 / 0.99 / 0.99 / 0.97 / 0.96. This stack replayed on
// 138 recordings (tools/airsim_diag/width_prior/stack_validate.py, with the tracker's marks):
// 0.84 (p10-p90 0.00-1.79) at 50-80 m, 0.97 (0.83-1.26) at 35-50 m, 1.01 / 0.98 / 0.98 / 0.99
// from 25 m down to 5 m, 0.89 at 3-5 m (the 0.00 is the 0.3 s before the first fit).
// Beyond 45 m no estimator gets around it: the expansion read from the box is the range's
// plus the rate of the target's apparent size, and the rate of the published box over the
// past 0.3 s, over the truth's mean of that time, is 1.10 (p10-p90 0.63-1.54) at 45-60 m
// against 1.08 (0.97-1.20) at 35-45 m and 1.09 (1.01-1.19) at 25-35 m. The published size's
// own scatter is small (0.3-0.6 % frame to frame in ln(box x range); the tests assume 2 %);
// the first fit, over 0.3 s, and the second after a tracker re-initialises are the weakest
// stretches. Below 0.5 1/s the expansion reaches the commands through the far-range
// authority ramp only - att = 0.15 + 0.85 eta_ema / att_eta_on (0.5) over a 0.5 s EMA, which
// scales both lateral commands: at a true 0.2 an estimate of 0 gives 0.3 of the authority
// the truth gives, one of 0.4 1.7 times - and through b0 = 1 / R_sf and the range-keyed gates.
// A box that changes level (a tracker re-initialising to its detector's box) must not
// pass for expansion. The tracker re-initialises its box early in every second engagement
// (on 138 recordings, from the tracker's log: 78 times 2.6-4.5 s after the mission start,
// i.e. within 2 s of the stack's quarantine ending, on 70 flights, at 45-58 m): the
// published box is then -2..+24 % off its old level at once (median +12 %) and -6..+10 %
// (median +4 %) 0.45 s later. Read as expansion that drove the estimate to ~0 for
// ~0.15 s (up to 0.44 s; recovering to 90 % took 0.2-0.7 s) and to ~2x (2-4x in a third
// of them) after it - and with it the authority. Two things deal with it:
//   - the tracker marks the first box it publishes after re-initialising (Detection2D id
//     "reanchored"; the simulator tracker and drone_tracker's target_observation.h alike).
//     The node passes the mark to LesoStack::visionUpdate, which hands it to the estimator with
//     the first frame fed to it (the marked one in the quarantine, else the first the channels
//     accept). Far out - with a fit to carry, and the box growing less than settle_growth over settle_time: beyond about 53 m at 20 m/s - the
//     frames of the settling time are skipped from the marked one on: the last fit is
//     carried, and the fit restarts on the settled frames alone (a new stretch; its first
//     fit waits for seven frames, so that the robust pass can reject a bad frame - until it
//     is made the gate is blind). Closer in the frames are worth more than the carried fit
//     and the gate below has the step;
//   - the gate, for a tracker that does not mark (and it was all there was until
//     2026-12-02): the newest frame is judged against the last fit carried to its stamp with
//     the model above (update); a frame off by more than max(gate_min, gate_grow x eta x
//     frame period, gate_px / size, 1.1 x the gap uncertainty) stays out of the fits, and
//     four in a row with the same offset are a level step. Closer in the step frames go
//     back into the fits at the new level and the older frames move there too (not within
//     kReanchorHold of the last one: the tracker's filter builds its lag up again and those
//     frames would pass for a second step); far out the settling time is skipped as above.
//     The gate alone caught 16 of the 78 (on 15 flights; 13 of them beyond 50 m): a jump
//     under about 3 px of the box (9-11 %) falls under its threshold within two or three
//     frames as the box settles and is fitted; a downward one of that size passes it at once.
// With the mark the skip starts on 62 of the 78 (the other 16 came before there was a fit
// to carry - 15 - or their marked frame never reached the stack); with the mark the gate
// itself keeps 0 frames out at 4-80 m (within 7 s before the pass: 1 of 17,485 frames in
// 2.5-80 m; 16 of 17,536 including the last frames inside 2.5 m, where 5 are post-contact).
// Over the 1.5 s after each
// of the 78 the mean relative error of the expansion (median over them) is 0.28 with the
// mark, 0.53 without it, 1.08 for the EtaFilter; the worst error's median 0.75, 1.10,
// 8.73. A mark without any step costs the carried settling time and the restart only
// (exact sizes: within 6 % of what the fit carried anyway).
// On synthetic changes (test/leso_eta_gate_test.cpp, leso_eta_slope_test.cpp; 2 % size
// noise) it stays within 18-38 % of the truth from the fifth frame on through an at-once
// level step of +-10..30 % at 12-35 m (the ungated estimator: 56-296 %), within 2-25 %
// while a far step is carried and 4-24 % over the eight fits after the restart, within 7 %
// through a single frame 10-40 % off (5-171 %); a re-initialisation of the recordings'
// shape (+13 % at once, +5 % settled) at 50 m: 32 % with the mark against 61 % without; a
// step of 7-8 % that the gate lets through: through the stack with exact sizes 1 % with
// the mark against 148 % without, with 3 % noise 12 % against 180 %. A dropout costs
// nothing extra (the frames after it are not gated; the last fit is carried until five
// new frames are in, nothing is fitted across the gap), a target that is passed brings the
// expansion down as the ungated one does within a frame or two, and a ramp of the
// regressor's size is growth for as long as it lasts (a +30 % / 0.3 s ramp at 35 m: 2.3 x
// for a moment against 5.7 ungated).
// Reference for the tests: the SlopeEta class of test/leso_eta_slope_reference.py (the same
// rules, in Python; it also prints the golden tables of test/leso_eta_slope_test.cpp). The
// ring keeps frames 0.2 s longer than the longest window (0.2 s in both): no fit sees them.
struct EtaSlopeConfig {
    double window_min = 0.3;    // s, shortest fit window
    double window_max = 1.5;    // s, longest fit window
    double window_gain = 0.4;   // s: window = clamp(gain / eta, min, max) - ln(size) changes
                                // by about `gain` over the window: long far out, short close in
    double reject_sigma = 3.0;  // robust sigmas beyond which a point is dropped; 0 = off
    double carry_max = 0.5;     // s, longest carry of the fit to "now" without a new frame
    double eta_max = 20.0;      // 1/s
    double eta_start = 0.15;    // 1/s, eta assumed for the window rule before the first fit
    double size_tau = 0.10;     // s, time constant of the tracker's box-size filter, undone;
                                // 0 = the tracker publishes its regressor's size unfiltered
    // The gate on the newest frame (EtaSlopeEstimator::update): it may enter a fit only within
    // max(gate_min, gate_grow * eta * frame period, gate_px / size, 1.1 x the gap uncertainty)
    // of where the last fit and the tracker's filter predict it.
    int gate_frames = 12;       // frames of interval the prediction may span (0.4 s); 0 = no gate
    double gate_min = 0.03;     // ln(size)
    double gate_grow = 1.0;     // the model's own error grows with the growth per frame
    double gate_px = 3.0;       // px: genuine growth of a small box arrives in 1 px steps
    double width_carry_cap = 0.75;   // eta dt of the width carry at most this (gain <= 4)
    // A level step is the tracker re-initialising its box (from its detector's): the published
    // size then moves on from the detector's box to the tracker's own for about settle_time. Far
    // out, where the box grows less than settle_growth over that time, those frames say less about
    // the expansion than the last fit carried does: they are skipped and the fit restarts on what
    // comes after. Closer in the step frames are moved to the new level and fitted as they are.
    // The skip starts with the box the tracker marks as re-initialised (update's tracker_reinit)
    // or, unmarked, when the gate has found the step.
    double settle_time = 0.4;   // s; 0 = never skipped
    double settle_growth = 0.15;   // ln(size) the box may grow over the settling time
};

class EtaSlopeEstimator {
public:
    // Enough frames for the longest window well above 30 Hz (160 frames = 1.6 s at 100 Hz).
    static constexpr int kCapacity = 160;
    static constexpr int kMinFrames = 5;       // a parabola is worth fitting from 5 points
    // Consecutive gated frames whose offsets agree, that make a level step (below).
    static constexpr int kReanchorFrames = 4;
    static constexpr double kReanchorHold = 0.3;  // s, no second level step within this of the last one
    // The tracker's frame period, for undoing its box-size filter and predicting a frame: it
    // only tells at more than about 3 1/s of growth (inside 5 m), where the result differs by
    // a few percent between 20 and 30 Hz.
    static constexpr double kSizeFramePeriod = 1.0 / 30.0;

    explicit EtaSlopeEstimator(const EtaSlopeConfig& cfg = EtaSlopeConfig()) : cfg_(cfg) {}

    void reset()
    {
        count_ = head_ = 0;
        flagged_.fill(false);
        n_off_ = 0;
        n_still_ = 0;
        off_.fill(0.0);
        t_run_ = -1.0;
        predicted_run_ = y_run_ = 0.0;
        stopped_ = false;
        t_reanchor_ = -1.0;
        t_settle_ = -1.0;
        settling_ = false;
        fresh_ = false;
        n_reinit_ = 0;
        t_since_ = -1.0;
        has_fit_ = false;
        eta_meas_ = window_ = sigma_ = 0.0;
        nfit_ = 0;
        fit_a_ = fit_b_ = fit_c_ = 0.0;
        t_latest_ = t_fit_ = t_width_ = -1.0;
        width_latest_ = 0.0;
        slope_raw_ = 0.0;
        n_gated_ = n_reanchored_ = n_released_ = 0;
    }

    bool hasFrames() const { return count_ > 0; }
    bool initialized() const { return has_fit_; }       // at least one fit
    double measured() const { return eta_meas_; }       // 1/s, expansion at the newest frame of the last
                                                        // fit (>= 0), the size filter undone (u = 0)
    double lastStamp() const { return t_latest_; }      // stamp of the newest frame
    double lastFitStamp() const { return t_fit_; }      // stamp of the newest frame of the last fit
    double window() const { return window_; }           // s, window of the last fit
    double fitSigma() const { return sigma_; }          // rms residual of the last fit (ln size)
    int fitFrames() const { return nfit_; }
    int gatedFrames() const { return n_gated_; }        // frames the gate kept out of the fits, in all
    int reanchors() const { return n_reanchored_; }     // box level steps the gate removed, in all
    int releases() const { return n_released_; }        // runs of gated frames the gate gave up on, in all
    int reinits() const { return n_reinit_; }          // boxes the tracker marked as re-initialised, skipped far out

    // A box measured at t_stamp, width and height in px. Frames arrive in stamp order; a
    // frame stamped before the newest one is ignored, a frame replayed within 4 ms of the
    // newest one too, and so is a degenerate box (width or height not above 1 px): it is no
    // measurement of the target. tracker_reinit: the tracker re-initialised its box on this
    // frame (the first frame after a loss, marked by the tracker; see the settling skip).
    // Returns true when the frame was consumed (stored or skipped in an active settle_time),
    // false when ignored before reaching the estimator state.
    bool update(double width_px, double height_px, double t_stamp, bool tracker_reinit = false)
    {
        if (hasFrames() && t_stamp < t_latest_)
            return false;
        if (!(width_px > 1.0) || !(height_px > 1.0))
            return false;
        // the same measurement a moment later (a replayed frame within 4 ms): no new information,
        // and as more points at one instant it would only weigh that instant up
        if (hasFrames() && t_stamp - t_latest_ < 0.12 * kSizeFramePeriod)
            return false;
        const double size = std::sqrt(width_px * height_px);
        if (!std::isfinite(size) || !std::isfinite(t_stamp))
            return false;
        const double D = kSizeFramePeriod;
        // A level step far out is the tracker re-initialising its box, which then settles for
        // about settle_time: the frames of that time are no measurement of the expansion and
        // are not stored - the last fit is carried -, and the first frame after them starts a
        // new stretch (the gap rule below): the fit restarts on the settled frames. The tracker
        // says so itself (tracker_reinit), or the gate finds it (the re-anchor further down,
        // after four gated frames). Only with a fit to carry, and only where the box grows less
        // than settle_growth over the settling time (closer in the frames are worth more than
        // the stale fit).
        if (tracker_reinit && has_fit_ && cfg_.settle_time > 0.0) {
            double e0 = 0.0, level = 1.0;
            undoSizeFilter(slope_raw_, 0.0, e0, level);
            if (e0 * cfg_.settle_time <= cfg_.settle_growth) {
                const double span = std::max(cfg_.settle_time, 3.0 * D);
                t_settle_ = settling_ ? std::max(t_settle_, t_stamp + span) : (t_stamp + span);
                settling_ = true;
                n_off_ = 0;
                ++n_reinit_;
            }
        }
        if (settling_) {
            if (t_stamp < t_settle_)
                return true;
            t_settle_ = -1.0;
            settling_ = false;
            fresh_ = true;
            stopped_ = false;
            flagged_.fill(false);
        }
        // a gap of three frames or more (a dropout, not a lost frame): what came before it is
        // not fitted together with what comes after
        if (!hasFrames() || t_stamp - t_latest_ >= 2.5 * D)
            t_since_ = t_stamp;
        // ring buffer: newest at (head_ + count_ - 1) % kCapacity
        if (count_ == kCapacity) {
            head_ = (head_ + 1) % kCapacity;
            --count_;
        }
        const int at = (head_ + count_) % kCapacity;
        t_[at] = t_stamp;
        y_[at] = std::log(size);
        flagged_[at] = false;
        ++count_;
        t_latest_ = t_stamp;

        // The gate: the newest frame against the last fit carried to its stamp with the
        // estimator's own model. Off by more than the threshold in ln(size), it is a step or a
        // glitch of the box, not expansion: it is flagged and stays out of the fits.

        double dy = 0.0, predicted = 0.0;
        if (has_fit_ && count_ >= 2) {
            double e0 = 0.0, level = 1.0;
            undoSizeFilter(slope_raw_, 0.0, e0, level);
            predicted = e0 * D;
            dy = y_[at] - y_[(at + kCapacity - 1) % kCapacity];    // this frame's growth, ln size
        }
        // dy also tells a box that stopped growing (the target is passed) from one that changed
        // level: the first does not grow frame to frame, the second grows on after the jump.
        // for the window only: a box that grows less than half of what the fit grows it by
        // (when that is 2 % a frame or more), or that clearly shrinks (3 % a frame: past the
        // closest approach) is slowing down - the window must not reach back for it
        const bool slowing = has_fit_ && count_ >= 2 &&
                             ((predicted >= 0.02 && dy < 0.5 * predicted) || dy < -cfg_.gate_min);
        bool gated = false;
        if (cfg_.gate_frames > 0 && has_fit_ && !fresh_) {
            const int k = std::max(1, static_cast<int>(std::lround((t_stamp - t_fit_) / D)));
            double yRun = 0.0, yStall = 0.0;
            if (k <= cfg_.gate_frames && predict(k, yRun, yStall)) {
                const double offset = y_[at] - yRun;
                double e0 = 0.0, level = 1.0;
                undoSizeFilter(slope_raw_, 0.0, e0, level);
                // (the fit's own residual is not in it: a poor fit must not blind the gate)
                // what a tracker that stalled meanwhile could explain: only where it can have
                // stalled, i.e. fewer frames delivered since the newest frame of the last fit than
                // frame periods passed. A run of gated frames is not a delivery gap - with the
                // bound on, the frame that ends such a run passes a threshold widened for nothing,
                // and the fit bridges the hole the run left and reads growth that is not there.
                int delivered = 0;
                for (int i = count_ - 2; i >= 0; --i) {
                    const int j = (head_ + i) % kCapacity;
                    if (!(t_[j] > t_fit_))
                        break;
                    ++delivered;
                }
                const double stall = (delivered < k - 1) ? 1.1 * std::abs(yStall - yRun) : 0.0;
                const double threshold = std::max(
                    std::max(cfg_.gate_min, std::max(cfg_.gate_grow * e0 * D, cfg_.gate_px / size)), stall);
                if (stopped_) {
                    // the box was found stopped (the target is passed): nothing is gated until a
                    // frame is consistent with the fit again (gating it frame by frame only froze
                    // the fit and the held width after the pass)
                    if (std::abs(offset) <= threshold)
                        stopped_ = false;
                } else if (std::abs(offset) > threshold) {
                    flagged_[at] = true;
                    ++n_gated_;
                    if (n_off_ == 0) {
                        t_run_ = t_stamp;                  // the run of gated frames this frame starts or goes on
                        predicted_run_ = predicted;        // what the box should grow per frame if nothing changed
                        y_run_ = y_[at];
                        n_still_ = 0;
                    }
                    // two gated frames in a row that do not grow and sit below the carried fit:
                    // the box stopped (the target is passed) - the frames go back into the fit at
                    // once, the expansion comes down. Below the fit is what tells it from a kick
                    // that entered the tracker's filter, whose frames shrink too but stay above it.
                    n_still_ = (offset < 0.0 && dy < std::max(0.25 * predicted_run_, 0.003)) ? n_still_ + 1 : 0;
                    off_[n_off_ % kReanchorFrames] = offset;    // the last kReanchorFrames offsets
                    ++n_off_;
                    // kReanchorFrames gated frames in a row. The box changed level (a tracker
                    // re-initialisation) when the offsets share a sign and either agree or the box
                    // grows on after the change about as before it (a quarter to three quarters
                    // short of it: the tracker's filter builds its lag up again after its
                    // re-initialisation, which drifts the offsets): a level step is no expansion -
                    // move the older frames to the new level and fit on. Otherwise, below the fit
                    // or of both signs: the box stopped growing or a transient passed - take the
                    // frames as they are, so the fit sees it. Otherwise above the fit (a ramp, a
                    // fit gone stale): hold, as the fit stands, up to three times as long - then
                    // the frames are taken as they are too.
                    if (n_still_ >= 2) {
                        unflagRun();
                        ++n_released_;
                        stopped_ = true;
                    } else if (n_off_ >= kReanchorFrames) {
                        double sorted[kReanchorFrames];
                        std::copy(off_.begin(), off_.end(), sorted);
                        std::sort(sorted, sorted + kReanchorFrames);
                        const double median = 0.5 * (sorted[kReanchorFrames / 2 - 1] + sorted[kReanchorFrames / 2]);
                        const bool sameSign = sorted[0] > 0.0 || sorted[kReanchorFrames - 1] < 0.0;
                        const bool agree = sorted[kReanchorFrames - 1] - sorted[0] <= std::max(0.4 * std::abs(median), 0.02);
                        const double grownPerFrame = (y_[at] - y_run_) / (kReanchorFrames - 1);
                        const bool growsAsBefore = grownPerFrame >= 0.25 * predicted_run_ && grownPerFrame <= 1.75 * predicted_run_ + 0.02;
                        // Not within kReanchorHold of the last one: for about 0.3 s after a
                        // re-initialisation the tracker's filter builds its lag up again, the
                        // published box grows slower than the fit grows it, and those frames below
                        // the fit would pass for a second step (given back, the fit sees the slower
                        // growth as it is).
                        const bool levelStep = sameSign && (agree || growsAsBefore) && t_stamp - t_reanchor_ >= kReanchorHold;
                        if (levelStep && cfg_.settle_time > 0.0 && e0 * cfg_.settle_time <= cfg_.settle_growth) {
                            // Far out (EtaSlopeConfig::settle_time): the box is still settling on its
                            // new level for longer than the growth over that time says anything - the
                            // frames of that time are skipped (the top of update), the last fit is
                            // carried, and the fit restarts on the settled frames alone (the skip is a
                            // gap: nothing is fitted across it); the frames of the run stay out
                            // (a decision that came late leaves at least three frame periods after
                            // the last stored frame: the gap rule must see a gap)
                            t_reanchor_ = t_stamp;
                            t_settle_ = std::max(t_run_ + cfg_.settle_time, t_stamp + 3.0 * D);
                            settling_ = true;
                            n_off_ = 0;
                            ++n_reanchored_;
                        } else if (levelStep) {
                            // closer in: the run's frames are at the new level, everything before
                            // it moves there too, and the fit goes on over both
                            t_reanchor_ = t_stamp;
                            for (int i = 0; i < count_; ++i) {
                                const int j = (head_ + i) % kCapacity;
                                if (flagged_[j]) {
                                    if (t_[j] >= t_run_)
                                        flagged_[j] = false;  // the run: at the new level
                                } else {
                                    y_[j] += median;          // everything before it
                                }
                            }
                            n_off_ = 0;
                            ++n_reanchored_;
                        } else if (!(median > 0.0 && sameSign) || n_off_ >= 3 * kReanchorFrames) {
                            unflagRun();
                            ++n_released_;
                        }
                    }
                } else {
                    n_off_ = 0;
                }
                gated = true;
            }
        }
        if (!gated) {
            n_off_ = 0;
            // nothing to predict from (the last fit is older than the horizon): holding on to
            // the flags would only keep the fit from resuming
            if (has_fit_ && cfg_.gate_frames > 0 && t_stamp - t_fit_ > cfg_.gate_frames * D)
                flagged_.fill(false);
        }

        // The newest ungated width with the size filter undone, and its stamp (widthAt; read by
        // the tests only - until 2026-12-21 this carry set b0). A gated frame does not replace it.
        if (!flagged_[at]) {
            double e0 = 0.0, level = 1.0;
            if (has_fit_)
                undoSizeFilter(slope_raw_, 0.0, e0, level);
            width_latest_ = std::max(width_px, 1.0) * level;
            t_width_ = t_stamp;
        }

        // frames older than the longest window can never enter a fit again
        while (count_ > 1 && t_[head_] < t_stamp - cfg_.window_max - 0.2) {
            head_ = (head_ + 1) % kCapacity;
            --count_;
        }
        const double span_all = t_stamp - t_[head_];
        if (span_all < cfg_.window_min)
            return true;                             // start-up: no full short window yet
        // window rule on the previous fit (eta_start before the first one or right after a skip):
        // long when eta is small and short when it is large; kept as it was when the box does
        // not grow (keyed on eta = 0 it would jump to the longest window and fit the growth
        // before the pass); the window grows with the data
        double window;
        if (!has_fit_ || fresh_)
            window = clamp(cfg_.window_gain / cfg_.eta_start, cfg_.window_min, cfg_.window_max);
        else if (slope_raw_ > 0.0 && !slowing)
            window = clamp(cfg_.window_gain / std::max(eta_meas_, 0.02), cfg_.window_min, cfg_.window_max);
        else
            window = window_;                      // the box does not grow, or grows less than half of what the fit grows it: as it was
        window = std::min(window, span_all);
        const double oldest = std::max(t_stamp - window, t_since_);

        // the frames inside the window, newest first, without the gated ones. Fewer than a fit
        // needs: no fit this time - the last fit stands and is carried (eta(), widthAt()), and
        // the gate keeps judging new frames against it - until enough consistent frames arrive,
        // or the last fit is older than the horizon (above).
        std::array<int, kCapacity> idx{};
        int n = 0;
        for (int i = count_ - 1; i >= 0; --i) {
            const int j = (head_ + i) % kCapacity;
            if (t_[j] < oldest)
                break;
            if (!flagged_[j])
                idx[n++] = j;
        }
        // After a skip the first fit waits for two more frames: the robust pass (below) needs
        // seven to be able to reject a bad frame, and until the fit is made the gate is blind
        // (the last fit is older than its horizon).
        if (n < kMinFrames + (fresh_ ? 2 : 0))
            return true;
        // The fit is evaluated at the newest frame it uses, never at the stamp of a gated frame
        // (that would be an extrapolation to a time without data).
        const double t_ref = t_[idx[0]];

        std::array<double, kCapacity> x{}, r{}, tmp{};
        double a = 0.0, b = 0.0, c = 0.0;
        if (!parabola(idx, n, t_ref, window, x, a, b, c))
            return true;
        if (cfg_.reject_sigma > 0.0 && n >= kMinFrames + 2) {
            // one robust pass: points off the fit by more than reject_sigma robust sigmas
            // (at least 0.004 in ln size) are dropped
            for (int i = 0; i < n; ++i)
                r[i] = y_[idx[i]] - (a + b * x[i] + c * x[i] * x[i]);
            const double med = median(tmp, r, n);
            for (int i = 0; i < n; ++i)
                tmp[i] = std::abs(r[i] - med);
            const double mad = median(tmp, tmp, n);
            const double threshold = std::max(cfg_.reject_sigma * 1.4826 * mad, 0.004);
            std::array<int, kCapacity> kept{};
            int m = 0;
            for (int i = 0; i < n; ++i)
                if (std::abs(r[i]) <= threshold)
                    kept[m++] = idx[i];
            if (m >= kMinFrames && m < n) {
                n = m;
                idx = kept;
                if (!parabola(idx, n, t_ref, window, x, a, b, c))
                    return true;
            }
        }
        double ss = 0.0;
        for (int i = 0; i < n; ++i) {
            const double e = y_[idx[i]] - (a + b * x[i] + c * x[i] * x[i]);
            ss += e * e;
        }
        sigma_ = n > 3 ? std::sqrt(ss / n) : 0.0;
        // slope of ln(size) at the newest frame of the fit (x = 0), per second: what the
        // tracker's filtered size does; undoSizeFilter turns it into the expansion
        slope_raw_ = b / window;
        double level = 1.0;
        undoSizeFilter(slope_raw_, 0.0, eta_meas_, level);
        if (idx[0] == at)                             // this frame is in the fit: its width is held
            width_latest_ = std::max(width_px, 1.0) * level;
        window_ = window;
        nfit_ = n;
        fit_a_ = a; fit_b_ = b; fit_c_ = c;
        t_fit_ = t_ref;
        has_fit_ = true;
        fresh_ = false;
        return true;
    }

    // eta at time t: the fitted value carried from the newest frame of the last fit over
    // dt = t - t_fit (at most carry_max) with d eta / dt = eta^2 + u eta.
    double eta(double t, double u = 0.0) const
    {
        if (!has_fit_)
            return 0.0;
        const double dt = std::clamp(t - t_fit_, 0.0, cfg_.carry_max);
        const double uu = (std::isfinite(u) && std::abs(u) > 1e-9) ? u : 0.0;
        double e0 = eta_meas_, level = 1.0;
        undoSizeFilter(slope_raw_, uu, e0, level);
        if (uu != 0.0) {
            const double ud = std::clamp(uu * dt, -30.0, 30.0);
            const double growth = std::exp(ud);
            const double den = 1.0 - e0 * (growth - 1.0) / uu;
            if (den <= 0.1)
                return cfg_.eta_max;
            return std::min(e0 * growth / den, cfg_.eta_max);
        }
        if (e0 * dt >= 0.9)
            return cfg_.eta_max;
        return std::min(e0 / (1.0 - e0 * dt), cfg_.eta_max);
    }

    // The box width at time t (test-only): the newest ungated width - with the tracker's size
    // filter undone - grown on with the expansion, s(t) = s / (1 - eta dt) (exact for a constant
    // closing speed), by at most 1 / (1 - width_carry_cap).
    double widthAt(double t, double u = 0.0) const
    {
        if (!hasFrames())
            return 0.0;
        // grown from the frame whose width is held; while newer frames are gated (not held) only
        // over the latency since the newest of them, not over the whole run
        const double dt = std::clamp(std::min(t - t_width_, (t - t_latest_) + 0.10), 0.0, cfg_.carry_max);
        if (!has_fit_)
            return width_latest_;
        double e0 = eta_meas_, level = 1.0;
        undoSizeFilter(slope_raw_, (std::isfinite(u) && std::abs(u) > 1e-9) ? u : 0.0, e0, level);
        return width_latest_ / std::max(1.0 - e0 * dt, 1.0 - cfg_.width_carry_cap);
    }

    // slope of ln(size) at the newest frame of the last fit as the tracker's filtered size has it (1/s)
    double rawSlope() const { return slope_raw_; }

private:
    // the frames of the current run of gated frames go back into the fits
    void unflagRun()
    {
        for (int i = 0; i < count_; ++i) {
            const int j = (head_ + i) % kCapacity;
            if (flagged_[j] && t_[j] >= t_run_)
                flagged_[j] = false;
        }
        n_off_ = 0;
    }

    // What the last fit and the tracker's filter expect at k frame periods after the fit:
    // yRun if the tracker kept running (k filter steps behind an unfiltered size that grows as
    // S / (1 - eta k D): a constant closing speed), yStall if it stalled and steps once now.
    // The two bound what a dropout can do to the published size. False when that is too far
    // ahead to predict, when the box shrinks (the model knows no shrinking; a box that shrinks
    // is past the pass or leaving: nothing to gate) or when the growth is faster than the model
    // holds.
    bool predict(int k, double& yRun, double& yStall) const
    {
        const double D = kSizeFramePeriod;
        if (k < 1 || k > cfg_.gate_frames)
            return false;
        double e0 = 0.0, level = 1.0;
        undoSizeFilter(slope_raw_, 0.0, e0, level);
        if (!(e0 > 0.0) || e0 * k * D >= 0.9)
            return false;
        const double lr = cfg_.size_tau > 0.0 ? D / (cfg_.size_tau + D) : 1.0;
        const double m0 = std::exp(fit_a_), s0 = m0 * level;
        double m = m0;
        for (int i = 1; i <= k; ++i)
            m = m * (1.0 - lr) + lr * (s0 / (1.0 - e0 * i * D));
        yRun = std::log(std::max(m, 1.0));
        yStall = std::log(std::max(m0 * (1.0 - lr) + lr * s0 / (1.0 - e0 * k * D), 1.0));
        return std::isfinite(yRun) && std::isfinite(yStall);
    }

    // The tracker's box size is a filtered copy of what its regressor sees (see the note
    // above the struct). A filter of time constant tau at frame period D obeys
    // m' = (S - m) / tau, so from the slope s of ln(m) at the newest frame
    //   size over filtered size   level = 1 + (tau / D) (1 - e^{-s D})   (exact for it)
    //   expansion                  eta = s + (eta^2 + u eta) / K,  K = level / (tau e^{-s D})
    // the curvature of ln(S) being d eta / dt = eta^2 + u eta, the model the estimate is
    // carried with; a first-order result in tau * eta (with the exact local slope of the filter
    // it reads 4 % high at eta 2, 18 % at eta 4, 43 % at eta 6). The root of
    // e^2 - (K - u) e + K s = 0 that tends to s as tau -> 0; with b = max(K - u, 2 sqrt(K s))
    // it is written without cancellation and stays continuous where the two roots meet
    // (s = K / 4 for u = 0: 3.85 1/s with tau 0.10 s at 30 Hz): beyond it the growth is faster
    // than the model holds and the estimate is sqrt(K s). The gain d eta / d s is unbounded at
    // that point (slope noise of 0.1 1/s gives about +-0.5 there, where every eta-keyed gate is
    // saturated). A shrinking box (s <= 0) keeps its slope; its level is held to at least 1 / 2
    // (a box leaving the frame is not halved again). For slow growth this is the first-order
    // filter in continuous time: level = 1 + tau s. tau is fixed while the tracker's lr is
    // 0.348 x score x scale penalty: at lr 0.22 .. 0.348 (0.25 on the recordings) the expansion
    // comes out about -5 .. +6 % off at 5 m.
    void undoSizeFilter(double s, double u, double& eta, double& level) const
    {
        const double tau = cfg_.size_tau;
        if (!std::isfinite(s)) {
            eta = 0.0;
            level = 1.0;
            return;
        }
        if (!(tau > 0.0)) {
            eta = clamp(s, 0.0, cfg_.eta_max);
            level = 1.0;
            return;
        }
        const double D = kSizeFramePeriod;
        const double g = std::exp(-std::clamp(s, -0.9 / tau, 60.0 / D) * D);   // e^{-s D}
        level = std::clamp(1.0 + (tau / D) * (1.0 - g), 0.5, 1.0 + tau / D);
        if (s <= 0.0) {
            eta = clamp(s, 0.0, cfg_.eta_max);
            return;
        }
        const double k = level / (tau * g);
        const double b = std::max(k - (std::isfinite(u) ? u : 0.0), 2.0 * std::sqrt(k * s));
        eta = clamp(2.0 * k * s / (b + std::sqrt(std::max(b * b - 4.0 * k * s, 0.0))), 0.0, cfg_.eta_max);
    }

    // the median of v[0..n) (the mean of the two middle values when n is even); scratch is
    // a spare buffer of the same size
    static double median(std::array<double, kCapacity>& scratch, const std::array<double, kCapacity>& v, int n)
    {
        for (int i = 0; i < n; ++i)
            scratch[i] = v[i];
        std::nth_element(scratch.begin(), scratch.begin() + n / 2, scratch.begin() + n);
        const double hi = scratch[n / 2];
        if (n % 2 == 1)
            return hi;
        const double lo = *std::max_element(scratch.begin(), scratch.begin() + n / 2);
        return 0.5 * (lo + hi);
    }

    // Least squares y = a + b x + c x^2 over the n indexed frames, x = (stamp - t_ref) /
    // window in [-1, 0]. False when the system is singular.
    bool parabola(const std::array<int, kCapacity>& idx, int n, double t_ref, double window,
                  std::array<double, kCapacity>& x, double& a, double& b, double& c) const
    {
        double s[5] = {0, 0, 0, 0, 0}, q[3] = {0, 0, 0};
        for (int i = 0; i < n; ++i) {
            const double xi = (t_[idx[i]] - t_ref) / window;
            x[i] = xi;
            const double yi = y_[idx[i]];
            double xp = 1.0;
            for (int k = 0; k < 5; ++k) {
                s[k] += xp;
                if (k < 3)
                    q[k] += xp * yi;
                xp *= xi;
            }
        }
        // normal equations S [a b c]^T = Q, Gaussian elimination with partial pivoting
        double m[3][4] = {{s[0], s[1], s[2], q[0]}, {s[1], s[2], s[3], q[1]}, {s[2], s[3], s[4], q[2]}};
        for (int col = 0; col < 3; ++col) {
            int piv = col;
            for (int row = col + 1; row < 3; ++row)
                if (std::abs(m[row][col]) > std::abs(m[piv][col]))
                    piv = row;
            if (!(std::abs(m[piv][col]) > 1e-12 * std::max(s[0], 1.0)))
                return false;
            if (piv != col)
                for (int k = col; k < 4; ++k)
                    std::swap(m[piv][k], m[col][k]);
            for (int row = col + 1; row < 3; ++row) {
                const double f = m[row][col] / m[col][col];
                for (int k = col; k < 4; ++k)
                    m[row][k] -= f * m[col][k];
            }
        }
        c = m[2][3] / m[2][2];
        b = (m[1][3] - m[1][2] * c) / m[1][1];
        a = (m[0][3] - m[0][2] * c - m[0][1] * b) / m[0][0];
        return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
    }

    EtaSlopeConfig cfg_;
    std::array<double, kCapacity> t_{}, y_{};   // stamps and ln sizes, ring
    std::array<bool, kCapacity> flagged_{};     // frames the gate keeps out of the fits
    std::array<double, kReanchorFrames> off_{}; // offsets of the last gated frames
    int count_ = 0, head_ = 0;                   // frames in the ring, index of the oldest
    int n_off_ = 0;                              // gated frames in a row
    int n_still_ = 0;                            // ... of those, the last ones that did not grow
    bool has_fit_ = false;
    double eta_meas_ = 0.0, window_ = 0.0, sigma_ = 0.0;
    int nfit_ = 0;
    double slope_raw_ = 0.0;                    // 1/s, slope of ln(size) at the newest fitted frame
    double fit_a_ = 0.0, fit_b_ = 0.0, fit_c_ = 0.0;   // the last fit, y = a + b x + c x^2
    double t_latest_ = -1.0;                    // stamp of the newest frame
    double t_fit_ = -1.0;                       // stamp of the newest frame of the last fit
    double t_width_ = -1.0;                     // stamp of the frame whose width is held
    double t_run_ = -1.0;                       // stamp of the first frame of the current run of gated frames
    double predicted_run_ = 0.0, y_run_ = 0.0;   // at its start: growth the fit expected per frame, ln size
    double t_since_ = -1.0;                     // stamp of the first frame after the last gap: fits start there
    bool stopped_ = false;                       // the box was found stopped: no gating until consistent again
    double t_reanchor_ = -1.0;                   // stamp of the last level step removed
    double t_settle_ = -1.0;                     // frames before this are skipped: a level step far out is settling
    bool settling_ = false;                      // active settle-skip flag (independent of timestamp sign)
    bool fresh_ = false;                          // a skip just ended: the first new fit needs two more frames
    int n_reinit_ = 0;                            // marked boxes that started a skip, in all
    double width_latest_ = 0.0;                 // px, the tracker's size filter undone
    int n_gated_ = 0, n_reanchored_ = 0, n_released_ = 0;
};

// ---------------------------------------------------------------------------
// Guidance-side configuration (leso.* node parameters, sigma_px from perception.bbox_size_std_dev, and a few struct-only defaults).
// ---------------------------------------------------------------------------
struct LesoParams {
    // normal channel
    double N = 5.5;                // navigation constant at slow LOS
    double N_low = 4.5;            // ... scheduled down to this at fast LOS
    double N_ldot_lo = 0.4;        // rad/s, |lam_dot| scheduling window
    double N_ldot_hi = 1.0;
    double k_nl = 0.5;             // m/s^2 smooth sliding-mode gain
    double delta_nl = 0.05;        // rad/s tanh width
    double d_ff_gain = 0.0;        // d-hat feedforward scale (default OFF)
    double b0_ff_gate = 0.10;      // d-hat ff engages only when b0 > this
    double a_ff_max = 4.0;         // m/s^2 accel clamp on the d-hat feedforward
    double a_lat_max = 12.0;       // m/s^2 per-channel clamp (HARNESS default;
                                   // the vehicle profile sets its own: [LESO-CFG] alat=)
    // endgame guards
    double eta_gain_cap = 2.5;     // unused: loaded by the node, never read (kept for compatibility)
    double vc_own_floor = 6.0;     // m/s, floor on the ownship-closing PN speed
                                   // (early flight / abeam geometry)
    // Scale-free APN bias: a_bias = (N/2)*kR*R_hat*(d_hat - 2*eta*lamdot),
    // R_hat = Vc_own/eta (survey 2026-11-20: 3.03m -> 0.05m vs 8 m/s^2 target;
    // kR MUST clamp <= 1 — kR=2 destabilizes). 0 disables.
    // Not a clean target-acceleration feedforward (adversarial review, 2026-12-16): the
    // observer's x3 lags the rising 2*eta*lamdot by ~20-25 %, so in the closing-dominated regime
    // d_eff is a 0.2-0.3 fraction of it with either sign (a cut of the PN term), and with
    // R_hat = v_pn/eta large (40-100 right after a launch's observer handover) the +-apn_a_max
    // clamp sets the magnitude rather than the target. channelCmd serves both channels, so the
    // bias enters the elevation command too. Keep 0 unless d_eff is made the target term first.
    double apn_kr = 0.5;
    double apn_a_max = 3.0;       // m/s^2 bias clamp
    double eta_atten_lo = 1.0;     // eta-keyed close attenuation window
    double eta_atten_hi = 3.0;
    double atten_floor = 0.4;
    // Ground launch, AZIMUTH channel only: applied when the stack is reset for a mission that
    // began with a ground launch (LesoStack::reset's second argument), nowhere else. A craft held
    // on its launch attitude until it is free has the target's lateral motion against it from its
    // first free tick: with the ramp's 15 % start and the close attenuation's 0.4 floor the
    // cross-track error it opens is worked off late and fast. AirSim 2026-12-03, latch-only
    // boost, orbit 10 m at 3 m/s, all hits: pre-strike miss 0.02-0.31 m (median 0.12, 7 flights)
    // with them, 0.26-0.46 m (median 0.33, 4 flights) without.
    double ground_launch_att_floor_az = 1.0;    // azimuth authority floor in place of the ramp's 0.15 start
    double ground_launch_atten_floor_az = 0.7;  // azimuth eta-keyed close-attenuation floor (the larger of it and atten_floor applies)
    // Azimuth zenith guard. The az command is the normal acceleration along e_az (horizontal,
    // perpendicular to the LOS azimuth) already; the transverse velocity along e_az is
    // R*cos(el)*lamdot_az, so the kinematic factor is ONE cos(el). The former fixed cos^2(el)
    // added a second. Measured worth in the geometry it failed (hand-held launch, balloon orbit
    // 10 m at 5 m/s, 50 m up, 2026-12-16: 20 of 20 flights passed 1-4 m beside, on the same side):
    // the LOS elevation is 22-46 deg over the last second and 50-60 deg only in its last ~0.2 s,
    // where 5*0.7*cos^2 is still >= 2 up to 41 deg - so the single cos is worth x1.1-1.4 over
    // most of the last second and x1.6-2 only at the very end; the bulk of that fix came from
    // the lateral turn-on authority (bank taper) and the closure speed, not from this factor.
    // What cos^2 protected: the 1/cos(el) amplification of az measurement noise and of lamdot_az
    // near the zenith (with one cos the command's noise gain equals the level-target case;
    // lamdot_az is 1/cos larger than the arc rate, so the N schedule turns down earlier). true
    // keeps the former guard; false applies the kinematic single factor (identical for a level
    // target).
    bool az_zenith_cos2 = true;
    double x2_deadband = 0.015;    // rad/s, deadband (HARNESS default; the vehicle profile its own)
    double x2_ctrl_tau = 0.02;     // s, EMA on the CONTROL-side lam_dot (HARNESS
                                   // default — terminal agility; the vehicle profile smooths more:
                                   // the raw x2 carries the detector's frame jitter)
    double stale_taper_s = 1.5;    // s without vision -> authority taper
    double stale_tau = 1.0;        // s, exponential decay of authority
    // FAR-RANGE authority ramp keyed on ETA (t_go proxy — scale-free; the
    // b0-keyed form leaked the W prior through L_nom into the trigger): the
    // launch/pitch-over phase delivers maximally-corrupted detections, and
    // full early authority bang-bangs the attitude before guidance settles
    // (AirSim camera-guard aborts within 2 s of airborne). eta ramped through
    // an EMA for gate stability; full authority inside ~2 t_go.
    double att_eta_on = 0.5;       // 1/s: authority ramps up as eta_ema rises
    double att_eta_tau = 0.5;      // s, eta EMA for the ramp
    // ---- Scale-Free Terminal (SFT): tau-law axial + bearing-only vertical.
    // The W-prior error is a near-constant range-scale k that corrupts every
    // r_est-keyed endgame quantity (observed w_est drift 0.56..1.9 -> 3x
    // scale -> early-gated stalls). SFT replaces the axial chain inside the
    // terminal with the CONSTANT-DECELERATION ARRIVAL law in scale-free
    // observables ONLY: Vc_des = 2*a_brk/eta (Vc^2 = 2*a*R with eta = Vc/R —
    // W cancels EXACTLY; eta measured, Vc_meas = OWNSHIP closing speed from
    // the IMU/strapdown own velocity projected on the LOS — no vision scale).
    // Trigger eta >= sft_eta_on (t_go <= 1/eta_on). The vertical rides the
    // bearing-only el channel (collision-course elevation nulling) instead of
    // the r_est-scaled dz cascade.
    bool   sft_enable  = false;
    double sft_eta_on  = 0.55;     // 1/s eta_ema terminal entry (0.8 never fired
                                   // in AirSim: the eta EMA peaked ~0.6 under
                                   // Kalman oscillation — slow_r1 passed at 23 m/s)
    double sft_range_on = 35.0;    // m, scale-free range inside which SFT may engage; the range gate is
                                   // required, 0 = SFT never engages (until 2026-12-21 a 40 px box gate)
    double sft_a_brk   = 4.0;      // m/s^2 design deceleration (slow terminal:
                                   // hits passed at ~13 m/s, misses at 21-24)
    double sft_k_ax    = 1.5;      // axial speed-loop gain
    double sft_a_ax_max = 8.0;     // m/s^2 axial accel clamp
    // Launch-phase quarantine: seconds after mission start during which the two angle
    // channels are HELD (the sight line is kept, the size still feeds the expansion
    // estimator, nothing is measured into the range) — the pitch-over delivers +-0.5 rad
    // LOS outliers (el swings 0.9->0.02 rad in 0.4 s) that would poison x2/d. 0 = off.
    double quarantine_s = 0.0;
    // observer / filters
    double wo = kDefaultWo;
    double d_max = 15.0;
    double innov_gate = 0.35;
    double sigma_px = 2.0;
    // eta-filter noise model (see EtaConfig): AirSim tracker size jitter is
    // dominantly MULTIPLICATIVE (+-15-25% over-bound variance), not additive-px
    double eta_q = 0.02;            // (1/s)^2/s (HARNESS; AirSim yaml 0.01)
    double eta_sigma_frac = 0.0;    // multiplicative 1-sigma (HARNESS; AirSim 0.15)
    double eta_r_floor = 0.01;      // absolute r floor
    // ---- optical expansion eta and the observer's input scale b0 (~1/R) ----
    enum class EtaEstimator { Kalman, Slope };
    EtaEstimator eta_estimator = EtaEstimator::Slope;      // EtaSlopeEstimator; Kalman = the EtaFilter
    double eta_window_min = 0.3;    // s, shortest fit window
    double eta_window_max = 1.5;    // s, longest fit window
    double eta_window_gain = 0.4;   // s, window = clamp(gain / eta, min, max)
    double eta_reject_sigma = 3.0;  // robust sigmas; 0 = no outlier rejection
    double eta_size_tau = 0.10;    // s, time constant of the tracker's box-size filter, undone
                                    // by the slope estimator (LesoParams::EtaEstimator::Slope)
    double eta_carry_max = 0.5;     // s, longest carry of the fit to now; beyond it the scale-free range
                                    // is dead-reckoned on the ownship closing speed
    // ---- the scale-free range R_sf = Vc_own / eta ----
    // Formed when the fit is fresh, eta > 0 and the ownship closing speed is at least
    // vc_own_floor (below it the quotient is the ratio of two small, uncertain numbers: the
    // target's radial motion is comparable to the closing speed), never during the launch
    // quarantine (the box's growth lags the launch acceleration there: nothing measured in
    // it enters the range). range_window_s is the robust smoother's window (updateRange);
    // 0 = the raw quotient. The smoother keeps 128 samples (1.28 s at the node's 100 Hz): a
    // longer window is that ring, nothing more.
    double range_window_s = 0.6;
};

// What the node hands the controller in place of a range while none is formed on the leso
// backend: far beyond every range-keyed gate, finite so that the ratios of the relative
// vector (dz / r_xy) stay defined.
inline constexpr double kRangeUnknown = 1.0e4;

inline EtaSlopeConfig etaSlopeCfg(const LesoParams& p)
{
    EtaSlopeConfig c;
    c.window_min = p.eta_window_min;
    c.window_max = p.eta_window_max;
    c.window_gain = p.eta_window_gain;
    c.reject_sigma = p.eta_reject_sigma;
    c.carry_max = p.eta_carry_max;
    c.size_tau = p.eta_size_tau;
    return c;
}

// Per-tick guidance output (consumed by AdvancedHybridController + the node).
struct LesoOutput {
    bool valid = false;
    double a_az = 0.0;             // m/s^2, along +e_az (signed)
    double a_el = 0.0;             // m/s^2, along +e_el (signed)
    double yaw_rate_ff = 0.0;      // rad/s, world-z rate feedforward (x2_az)
    double lam_az = 0.0, lam_el = 0.0;
    double lam_az_dot = 0.0, lam_el_dot = 0.0;
    double d_az = 0.0, d_el = 0.0;
    double b0 = 0.0, eta = 0.0;      // 1 / R_sf, 0 without a range (~1/R); 1/t_go
    double eta_meas = 0.0;          // 1/s, slope fit at the newest frame (not carried)
    double eta_legacy = 0.0;        // 1/s, the EtaFilter's value (kept running for comparison)
    double eta_slope_raw = 0.0;     // 1/s, slope of ln(size) as the tracker's filtered size has it
    int eta_gate_frames = 0;        // frames the gate kept out of the fits since the reset
    int eta_gate_reanchors = 0;     // box level steps the gate removed since the reset
    int eta_gate_releases = 0;      // runs of gated frames the gate gave up on since the reset
    int eta_tracker_reinits = 0;    // boxes the tracker marked as re-initialised whose settling time was skipped
    // ---- the scale-free range (ownship closing speed / optical expansion; no target width) ----
    double range_sf = 0.0;          // m, smoothed (LesoParams::range_window_s), carried on at the ownship
                                    // closing speed while the fit is stale; 0 = none yet
    double range_raw = 0.0;         // m, the last quotient ownship closing speed / expansion (diagnostic)
    bool   range_valid = false;     // a scale-free range is in hand (range_sf is meaningful): formed
                                    // outside the launch quarantine, and carried on since
    bool   range_measured = false;  // this tick's range_sf rests on a fresh fit (not carried on)
    double t_go = 0.0;              // s, 1 / eta; 0 when eta <= 0
    double eta_window = 0.0;        // s, window of the last fit; 0 = no fit yet
    double eta_fit_sigma = 0.0;     // rms residual of the last fit, ln size
    double eta_fit_age = 0.0;       // s, now - stamp of the newest frame of the last fit (a frozen
                                    // fit reads here, however fresh its frames)
    int eta_fit_n = 0;              // frames in the last fit
    double att = 1.0;              // combined stale/eta attenuation applied
    bool   sft_active = false;     // scale-free terminal engaged this tick
    double a_R_tau = 0.0;          // m/s^2 tau-law axial accel along e_R
    double el_term_full = 0.0;     // m/s^2 bearing-only vertical (el channel)
    double vc_own = 0.0;           // m/s measured ownship closing (for the
                                   // vertical ride-the-LOS law)
    // diagnostics (published on the debug topic; no control use)
    double x2_az_f = 0.0, x2_el_f = 0.0;   // control-side (EMA) lam_dot
    double eta_ema = 0.0;
    double innov_az = 0.0, innov_el = 0.0; // last observer innovation (rad)
    double gs_az = 1.0, gs_el = 1.0;       // noise-governor gain scale
    double fed_az = 0.0, fed_el = 0.0;     // last measurement fed to the observer
    double fed_t = -1.0;                   // its epoch
    bool   fed_ok = false;                 // accepted by both channels
    double a_pn_az = 0.0, a_bias_az = 0.0; // diagnostic: the two terms of the az command
                                            // before clamps/attenuation
};

class LesoStack {
public:
    explicit LesoStack(const LesoParams& p = LesoParams())
        : p_(p), az_(channelCfg(p)), el_(channelCfg(p)), eta_(etaCfg(p)), slope_(etaSlopeCfg(p)) {}

    void setParams(const LesoParams& p) {
        p_ = p;
        az_ = MultiRateLESO3(channelCfg(p));
        el_ = MultiRateLESO3(channelCfg(p));
        eta_ = EtaFilter(etaCfg(p));
        slope_ = EtaSlopeEstimator(etaSlopeCfg(p));
        reinit_pending_ = false;
    }
    // The mission epoch. ground_launch: this mission began with a ground launch (the node says so
    // when it arms the launch boost) - the azimuth channel's two ground-launch floors
    // (LesoParams::ground_launch_*) apply from this reset to the next one, and to nothing else.
    void reset(double t_reset = -1.0, bool ground_launch = false) {
        az_ = MultiRateLESO3(channelCfg(p_));
        el_ = MultiRateLESO3(channelCfg(p_));
        eta_.reset();
        slope_.reset();
        reinit_pending_ = false;
        x2_az_f_ = 0.0;
        x2_el_f_ = 0.0;
        size_idx_ = 0;
        hist_idx_ = 0;
        for (auto& v : size_hist_) v = 0.0;
        for (int i = 0; i < 5; ++i) { az_hist_[i] = 0.0; el_hist_[i] = 0.0; }
        t_reset_ = t_reset;
        eta_ema_ = 0.0;
        sft_range_ok_ = false;
        range_n_ = 0;
        range_head_ = 0;
        range_closed_ = 0.0;
        range_sf_ = 0.0;
        range_raw_ = 0.0;
        range_valid_ = false;
        range_measured_ = false;
        has_range_t_ = false;
        has_held_ = false;
        held_az_ = 0.0;
        held_el_ = 0.0;
        ground_launch_ = ground_launch;
    }

    bool initialized() const { return az_.initialized() && el_.initialized(); }
    bool groundLaunch() const { return ground_launch_; }
    // The scale-free range of the last step (m): meaningful once rangeValid() (see LesoOutput).
    double rangeSf() const { return range_sf_; }
    bool rangeValid() const { return range_valid_; }

    // Decoupled LOS measurement (world frame, from the timestamp-matched camera
    // pose + pixel ray) + bbox size. Returns false when the frame was rejected.
    // tracker_reinit: the tracker re-initialised its box on this frame (its message says so);
    // it reaches the expansion estimator with the first frame fed to it (the marked frame itself in the launch quarantine).
    bool visionUpdate(double lam_az_meas, double lam_el_meas, double size_px,
                      double fx, double t_cam, double t_state_now, double size_y_px = -1.0,
                      bool tracker_reinit = false) {
        reinit_pending_ = reinit_pending_ || tracker_reinit;
        // Launch-phase quarantine: the two angle channels are held (the pitch-over delivers
        // +-0.5 rad outliers that would poison x2/d), the frame is not wasted: the expansion
        // estimator is fed from the first accepted box, so that its fit has a history when the
        // quarantine ends, and the measured line of sight is kept for the ownship-closing
        // projection. Nothing is measured into the range meanwhile (range_valid stays false
        // until the quarantine is over).
        if (p_.quarantine_s > 0.0 && t_cam - t_reset_ < p_.quarantine_s) {
            held_az_ = lam_az_meas;
            held_el_ = lam_el_meas;
            has_held_ = true;
            if (slope_.update(size_px, size_y_px < 0.0 ? size_px : size_y_px, t_cam, reinit_pending_)) {
                reinit_pending_ = false;
            }
            return true;
        }
        // angle HAMPEL prefilter (passthrough + impulse replacement): AirSim's
        // angle channel carries impulsive +-0.4-0.9 rad single-frame spikes
        // (detector lock jumps during body rotation, 24.7 deg rms frame
        // jitter). A plain median adds ~66 ms lag to fast-smooth LOS rates;
        // Hampel passes the LATEST sample through unless it deviates
        // >3.5 sigma_MAD from the window median — impulses get replaced by
        // the median, smooth signals pass unlagged.
        az_hist_[hist_idx_ % 5] = lam_az_meas;
        el_hist_[hist_idx_ % 5] = lam_el_meas;
        ++hist_idx_;
        // Hampel only on a FULL window: the ring's zero-initialized slots
        // otherwise poison the median for the first 4 frames after every
        // reset (median=0 replaced real measurements with 0 -> phantom
        // negative lam_dot -> reverse turn; python mirror uses a growing
        // list and never had this)
        const double az_h = (hist_idx_ >= 5) ? hampel(az_hist_, 5, lam_az_meas) : lam_az_meas;
        const double el_h = (hist_idx_ >= 5) ? hampel(el_hist_, 5, lam_el_meas) : lam_el_meas;
        const bool ok_az = az_.visionUpdate(az_h, t_cam, t_state_now);
        const bool ok_el = el_.visionUpdate(el_h, t_cam, t_state_now);
        fed_az_ = az_h; fed_el_ = el_h; fed_t_ = t_cam;
        fed_ok_ = ok_az && ok_el;
        if (!(ok_az && ok_el)) return false;   // one glitched channel => reject
        // median-of-5 size prefilter: the tracker's over-bound jitter makes
        // single-frame sizes jump +-25% (observed 107.9->133->120 px through
        // closest approach); the median feeds the legacy EtaFilter only (the slope estimator takes the raw width and height)
        size_hist_[size_idx_ % 5] = size_px;
        ++size_idx_;
        double sorted[5];
        const int n = std::min(size_idx_, 5);
        for (int i = 0; i < 5; ++i) sorted[i] = size_hist_[i];
        std::sort(sorted, sorted + 5);
        const double size_med = sorted[n / 2];
        eta_.update(size_med, fx, t_cam);
        // the slope estimator reads the geometric mean of width and height: the lower
        // fast scatter (1.7% against 2.2%) and the steadier start-up
        if (slope_.update(size_px, size_y_px < 0.0 ? size_px : size_y_px, t_cam, reinit_pending_)) {
            reinit_pending_ = false;
        }
        return true;
    }

    // One control-rate tick: predict both channels with the measured ownship
    // world accel projected on the current LOS basis, then form the guarded
    // normal-channel commands. No width and no estimator state enters: the
    // observer's known input is scaled by b0 = 1 / R_sf, the scale-free range.
    // The node calls it only once the observer is initialized, i.e. after the launch
    // quarantine; called before that it returns valid false and no command.
    LesoOutput step(double t_now, double dt, const Eigen::Vector3d& a_world,
                    double v_des_cruise, double vc_own) {
        LesoOutput out;
        const bool init = initialized();
        const double az = init ? az_.lam() : (has_held_ ? held_az_ : 0.0);
        const double el = init ? el_.lam() : (has_held_ ? held_el_ : 0.0);
        const Eigen::Vector3d e_R = losRAz(az, el);
        const bool slope_eta = (p_.eta_estimator == LesoParams::EtaEstimator::Slope);
        // d eta / dt = eta^2 + u eta with u = (ownship acceleration along the sight line) /
        // ownship closing speed: carries the fit over the box latency
        const double u = (std::isfinite(vc_own) && std::abs(vc_own) > 1.0) ? a_world.dot(e_R) / vc_own : 0.0;
        const double eta = slope_eta ? slope_.eta(t_now, std::isfinite(u) ? u : 0.0) : eta_.eta();
        const bool quarantined = p_.quarantine_s > 0.0 && t_now - t_reset_ < p_.quarantine_s;
        updateRange(t_now, dt, eta, vc_own, slope_eta, quarantined);
        out.range_sf = range_sf_;
        out.range_raw = range_raw_;
        out.range_valid = range_valid_;
        out.range_measured = range_measured_;
        out.t_go = (std::isfinite(eta) && eta > 0.0) ? 1.0 / eta : 0.0;
        if (!init) {
            out.lam_az = az;                   // the measured sight line: the node projects the
            out.lam_el = el;                   // ownship closing speed on it meanwhile
            return out;
        }
        const Eigen::Vector3d e_az = losEAz(az);
        const Eigen::Vector3d e_el = losEEl(az, el);
        // the observer's known-input scale b0 ~ 1/R: the scale-free range (0 until it is formed:
        // the ownship lateral acceleration enters x3 for those few frames; x3 feeds no command)
        const double b0 = range_valid_ ? clamp(1.0 / std::max(range_sf_, 1e-3), 0.005, 2.0) : 0.0;
        az_.step(dt, t_now, b0, a_world.dot(e_az));
        el_.step(dt, t_now, b0, a_world.dot(e_el));

        out.valid = true;
        out.b0 = b0;
        out.eta = eta;
        out.eta_meas = slope_.measured();
        out.eta_slope_raw = slope_.rawSlope();
        out.eta_gate_frames = slope_.gatedFrames();
        out.eta_gate_reanchors = slope_.reanchors();
        out.eta_gate_releases = slope_.releases();
        out.eta_tracker_reinits = slope_.reinits();
        out.eta_legacy = eta_.eta();
        out.eta_window = slope_.window();
        out.eta_fit_sigma = slope_.fitSigma();
        out.eta_fit_n = slope_.fitFrames();
        out.eta_fit_age = slope_.initialized() ? std::max(t_now - slope_.lastFitStamp(), 0.0) : 0.0;
        out.lam_az = az_.lam();
        out.lam_el = el_.lam();
        out.lam_az_dot = az_.lamDot();
        out.lam_el_dot = el_.lamDot();
        out.d_az = az_.dHat();
        out.d_el = el_.dHat();
        out.yaw_rate_ff = out.lam_az_dot;

        // stale-vision authority taper
        const double vis_age = t_now - std::max(az_.lastMeasT(), el_.lastMeasT());
        const double att_stale = std::exp(-std::max(vis_age - p_.stale_taper_s, 0.0) / p_.stale_tau);
        // A ground launch raises the azimuth channel's two floors (LesoParams::ground_launch_*):
        // the craft has the target's lateral motion against it from its first free tick. Both are
        // attenuations: used as given in [0, 1], clamped to 1 above it, and a non-finite value
        // keeps the schedule's own floor.
        const double floor_far = ground_launch_ ? floorClamp(p_.ground_launch_att_floor_az, 0.15) : 0.15;
        const double floor_close = ground_launch_ ? floorClamp(p_.ground_launch_atten_floor_az, 0.4) : 0.4;
        // eta-keyed close attenuation (1 -> atten_floor over [lo, hi]); the azimuth channel's
        // floor is the ground-launch one
        const double att_eta_az = (eta > p_.eta_atten_lo)
            ? clamp((p_.eta_atten_hi - eta) / std::max(p_.eta_atten_hi - p_.eta_atten_lo, 1e-6),
                    std::max(p_.atten_floor, floor_close), 1.0)
            : 1.0;
        // far-range authority ramp: ETA-keyed (scale-free), EMA-smoothed
        eta_ema_ += clamp(dt / std::max(p_.att_eta_tau, 1e-3), 0.0, 1.0) * (eta - eta_ema_);
        const double att_far = 0.15 + 0.85 * clamp(eta_ema_ / std::max(p_.att_eta_on, 1e-6), 0.0, 1.0);
        // azimuth: the ramp floored for a ground launch. out.att is the attenuation APPLIED to a_az.
        out.att = att_eta_az * att_stale * std::max(att_far, floor_far);
        // the elevation channel (vertical PN) keeps full close-range authority: the
        // eta-keyed attenuation exists to damp the horizontal close-range weave, and
        // cutting the vertical law to 0.4 inside t_go < 1 s is what let the LOS
        // elevation rate run away in the terminal (2026-11-25). Neither ground-launch floor touches it:
        // its own ramp is what the cascade hands over to at quarantine_s.
        const double att_el = att_stale * att_far;

        // control-side lam_dot: EMA-smoothed + deadbanded inside channelCmd
        const double a_ctrl = clamp(dt / p_.x2_ctrl_tau, 0.0, 1.0);
        x2_az_f_ += a_ctrl * (az_.lamDot() - x2_az_f_);
        x2_el_f_ += a_ctrl * (el_.lamDot() - x2_el_f_);

        const double kinematic = p_.az_zenith_cos2 ? clamp(std::cos(el) * std::cos(el), 0.0, 1.0)  // zenith guard
                                                   : clamp(std::cos(el), 0.0, 1.0);                // ... kinematic factor
        out.a_az = channelCmd(x2_az_f_, az_.dHat(), eta, b0, vc_own, kinematic,
                              &out.a_pn_az, &out.a_bias_az) * out.att;
        out.a_el = channelCmd(x2_el_f_, el_.dHat(), eta, b0, vc_own, 1.0) * att_el;
        // ownship closing + filtered elevation for the controller's vertical law
        // (this assignment was lost in a later patch and the controller's
        // `leso.vc_own > 1.0` gates were dead until 2026-11-25 — found from a
        // full-rate recording: lout.vc_own == 0 in every debug frame)
        out.vc_own = vc_own;
        out.x2_az_f = x2_az_f_; out.x2_el_f = x2_el_f_; out.eta_ema = eta_ema_;
        out.innov_az = az_.lastInnov(); out.innov_el = el_.lastInnov();
        out.gs_az = az_.lastGainScale(); out.gs_el = el_.lastGainScale();
        out.fed_az = fed_az_; out.fed_el = fed_el_; out.fed_t = fed_t_; out.fed_ok = fed_ok_;
        // Scale-free terminal tau law (axial): constant-deceleration arrival
        // expressed with eta only; vc_own is ownship closing (no vision scale)
        // Trigger on the SUSTAINED eta EMA (raw eta spikes to 1-3 at 60 m from
        // transients on small bboxes — a spike-triggered tau law braked the
        // closure at 60 m and stalled it at 40.05 m, deterministically) AND a
        // RANGE gate: the smoothed scale-free range inside sft_range_on, latched.
        // Both smooth the same expansion (the EMA over att_eta_tau, the range over
        // range_window_s): together they delay the trigger and block small or brief
        // spikes, but neither is an independent check of it, and a large sustained
        // one passes both. Until 2026-12-21 the gate was a box width of 40 px,
        // independent of eta (a pixel gate moves with the target's width, hence the
        // range).
        // With sft_range_on 0 the range gate never passes: the terminal never engages.
        sft_range_ok_ = sft_range_ok_ ||
            (p_.sft_range_on > 0.0 && range_valid_ && range_sf_ <= p_.sft_range_on);
        if (p_.sft_enable && eta_ema_ >= p_.sft_eta_on && sft_range_ok_) {
            out.sft_active = true;
            // floor the commanded speed at the terminal floor so a residual
            // eta overestimate cannot brake below a kinetic pass
            const double vc_des = std::max(std::min(v_des_cruise,
                                                    2.0 * p_.sft_a_brk / std::max(eta_ema_, 1e-3)),
                                           0.45 * v_des_cruise);
            out.a_R_tau = clamp(p_.sft_k_ax * (vc_des - vc_own),
                                -p_.sft_a_ax_max, p_.sft_a_ax_max) * out.att;
            out.el_term_full = out.a_el * std::cos(el);  // bearing-only vertical
        }
        return out;
    }

private:
    // The scale-free range, each control tick (see the note at the top of the file).
    //
    //   X(t)        = integral of the ownship closing speed since the reset (displacement)
    //   measured    = the fit is fresh (age <= eta_carry_max), eta > 0, vc_own >= vc_own_floor,
    //                 and not inside the launch quarantine
    //   if measured: push R + X into a ring holding the last range_window_s seconds
    //   R_sf        = median(ring) - X(t)          (the newest sample alone under 5 in the window)
    //
    // For a target without radial motion R + X is constant, so the median rejects the
    // outliers of the quotient (first fits off by 2-4x) without lagging the closing; the
    // target's radial motion makes it drift and the median lags that drift by half a window
    // (about 0.2 m at a 20 % bias and 12 m/s). While the fit is stale no sample is added and
    // -X(t) carries the range on at the ownship closing speed: the dead-reckoning needs no
    // branch of its own.
    static constexpr int kRangeRing = 128;        // samples: 1.28 s at 100 Hz
    static constexpr int kRangeMinMedian = 5;     // fewer in the window: the newest sample alone

    void updateRange(double t_now, double dt, double eta, double vc_own, bool slope_eta,
                     bool quarantined)
    {
        const double vc = (std::isfinite(vc_own) && vc_own > 0.0) ? vc_own : 0.0;
        // the displacement advances by the time that actually passed since the last tick (not by
        // the observer's dt, which the caller may hold short): it has to match the range's own rate
        double elapsed = std::isfinite(dt) ? dt : 0.0;
        if (has_range_t_ && t_now > t_range_prev_ && (t_now - t_range_prev_) < 1.0)
            elapsed = t_now - t_range_prev_;
        if (elapsed > 0.0)
            range_closed_ += vc * elapsed;
        has_range_t_ = true;
        t_range_prev_ = t_now;
        // a fresh expansion: the slope estimator's fit within eta_carry_max of now, or (the
        // former Kalman filter, LesoParams::EtaEstimator::Kalman) that filter's state
        const bool fresh = slope_eta ? (slope_.initialized() && (t_now - slope_.lastFitStamp()) <= p_.eta_carry_max)
                                     : eta_.initialized();
        range_measured_ = !quarantined && fresh && std::isfinite(eta) && eta > 0.0 && vc >= p_.vc_own_floor;
        if (range_measured_) {
            range_raw_ = vc / eta;
            range_ring_[range_head_] = RangeSample{t_now, range_raw_ + range_closed_};
            range_head_ = (range_head_ + 1) % kRangeRing;
            range_n_ = std::min(range_n_ + 1, kRangeRing);
            range_valid_ = true;
        }
        if (!range_valid_) {
            range_sf_ = 0.0;
            return;
        }
        const int newest = (range_head_ + kRangeRing - 1) % kRangeRing;
        double d_hat = range_ring_[newest].de_ramped;
        if (p_.range_window_s > 0.0) {
            double values[kRangeRing];
            int n = 0;
            for (int i = 0; i < range_n_; ++i) {
                const RangeSample& s = range_ring_[(range_head_ + kRangeRing - 1 - i) % kRangeRing];   // newest first
                if (!(t_now - s.t <= p_.range_window_s))
                    break;
                values[n++] = s.de_ramped;
            }
            if (n >= kRangeMinMedian) {
                std::nth_element(values, values + n / 2, values + n);
                d_hat = values[n / 2];
                if (n % 2 == 0)
                    d_hat = 0.5 * (d_hat + *std::max_element(values, values + n / 2));
            }
        }
        range_sf_ = std::max(d_hat - range_closed_, 0.0);
    }

    // Hampel identifier over the 5-window w (n = valid count): the NEWEST
    // sample passes through unless it deviates > max(3.5*1.4826*MAD, 0.03 rad)
    // from the window median — then the median replaces it. Angle-wrapped.
    static double hampel(const double (&w)[5], int n, double newest) {
        double s[5], d[5];
        for (int i = 0; i < 5; ++i) { s[i] = w[i]; }
        std::sort(s, s + 5);
        const double med = s[n / 2];
        for (int i = 0; i < 5; ++i) d[i] = std::abs(w[i] - med);
        std::sort(d, d + 5);
        const double mad = d[n / 2];
        const double thr = std::max(3.5 * 1.4826 * mad, 0.03);
        double dev = newest - med;
        while (dev > M_PI) dev -= 2.0 * M_PI;
        while (dev < -M_PI) dev += 2.0 * M_PI;
        return std::abs(dev) > thr ? med : newest;
    }

    // A floor is an attenuation: [0, 1]; anything else (non-finite included) is the schedule's
    // own value.
    static double floorClamp(double v, double own)
    {
        return std::isfinite(v) ? clamp(v, 0.0, 1.0) : own;
    }

    static LesoChannelConfig channelCfg(const LesoParams& p) {
        LesoChannelConfig c;
        c.wo = p.wo;
        c.d_max = p.d_max;
        c.innov_gate = p.innov_gate;
        return c;
    }
    static EtaConfig etaCfg(const LesoParams& p) {
        EtaConfig e;
        e.sigma_px = p.sigma_px;
        e.sigma_frac = p.eta_sigma_frac;
        e.r_var_floor = p.eta_r_floor;
        e.q_eta = p.eta_q;
        return e;
    }

    // `scale` multiplies the demand inside the clamp: the azimuth channel's kinematic factor
    // (cos of the sight line's elevation), 1 for the elevation channel. The clamp is on the command
    // as the channel gives it out - the azimuth command is a horizontal acceleration, and the
    // factor is what the rotation of a steep sight line needs of it, not an attenuation. Until
    // 2026-12-21 the factor came after the clamp, and the ceiling of the azimuth command was
    // a_lat_max x cos(el): 9 m/s^2 at 60 deg, where a hand-held launch against an orbit of 20 m at
    // 8 m/s needs 11-14 (it hit 3 of 19 against 13 of 13 with the ceiling doubled).
    double channelCmd(double x2_f, double d_hat, double eta, double b0,
                      double vc_own, double scale, double* pn_out = nullptr, double* bias_out = nullptr) const {
        // x2_f: CONTROL-side (EMA-smoothed) lam_dot.
        // PN product on the OWNSHIP closing speed (survey 2026-11-20, passive-
        // seeker practice): a = N*Vc_own*lam_dot with Vc_own = v_own . e_R —
        // no vision scale enters it (neither eta_hat spikes nor the observer's
        // b0). k_own = Vc_own/Vc_true in [0.6,1.6] for <=4.5 m/s targets
        // keeps N_eff inside the [2.5,6] stability corridor by construction.
        // (The old N*eta_hat*x2/b0 product hit 562x effective gain on an eta
        // spike at 60 m and spun the vehicle around the target.)
        if (std::abs(x2_f) < p_.x2_deadband) x2_f = 0.0;
        const double n_eff = p_.N - (p_.N - p_.N_low) *
            clamp((std::abs(x2_f) - p_.N_ldot_lo) /
                  std::max(p_.N_ldot_hi - p_.N_ldot_lo, 1e-6), 0.0, 1.0);
        const double v_pn = std::max(vc_own, p_.vc_own_floor);
        double a_pn = n_eff * v_pn * x2_f;
        if (pn_out) *pn_out = a_pn;
        // scale-free APN bias (orbit-lead compensation, W-free)
        if (p_.apn_kr > 0.0 && eta_ema_ >= p_.sft_eta_on) {
            const double r_hat = v_pn / std::max(eta, 1e-3);
            const double d_eff = clamp(d_hat - 2.0 * eta * x2_f, -4.0, 4.0);
            const double a_bias = 0.5 * n_eff * p_.apn_kr * r_hat * d_eff;
            const double a_bias_c = clamp(a_bias, -p_.apn_a_max, p_.apn_a_max);
            if (bias_out) *bias_out = a_bias_c;
            a_pn += a_bias_c;
        }
        // d-hat feedforward: gated on b0 (close range; x3 noise / b0 explodes
        // at range) and clamped in ACCELERATION units
        const double a_dff = (b0 > p_.b0_ff_gate)
            ? clamp(p_.d_ff_gain * d_hat / std::max(b0, 1e-6),
                    -p_.a_ff_max, p_.a_ff_max)
            : 0.0;
        const double a_sm = p_.k_nl * std::tanh(x2_f / p_.delta_nl);
        return clamp((a_pn + a_dff + a_sm) * scale, -p_.a_lat_max, p_.a_lat_max);
    }

    LesoParams p_;
    MultiRateLESO3 az_, el_;
    EtaFilter eta_;
    EtaSlopeEstimator slope_;       // the expansion estimate (LesoParams::eta_estimator)
    double x2_az_f_ = 0.0;         // control-side smoothed lam_dot
    double x2_el_f_ = 0.0;
    double eta_ema_ = 0.0;                      // authority-ramp eta EMA
    bool   sft_range_ok_ = false;               // SFT's scale-free range gate (latched)
    // the scale-free range (updateRange)
    struct RangeSample { double t = 0.0; double de_ramped = 0.0; };
    std::array<RangeSample, kRangeRing> range_ring_{};
    int range_n_ = 0, range_head_ = 0;          // samples in the ring, index of the next write
    double range_closed_ = 0.0;                 // X(t): ownship closing displacement since the reset
    double range_sf_ = 0.0, range_raw_ = 0.0;   // m, the smoothed range and the last quotient
    bool range_valid_ = false, range_measured_ = false;
    bool has_range_t_ = false;                 // a tick has run since the reset
    double t_range_prev_ = 0.0;                // ... the time of the last one (the displacement's time base)
    bool has_held_ = false;                     // a box was seen before the observer's first measurement
    double held_az_ = 0.0, held_el_ = 0.0;      // ... its line of sight
    double size_hist_[5] = {0, 0, 0, 0, 0};   // median-of-5 size prefilter
    int size_idx_ = 0;
    bool reinit_pending_ = false;    // a marked frame was seen; it reaches the expansion estimator with the first frame fed to it (the marked one itself, in the quarantine or once the channels accept it)
    double az_hist_[5] = {0, 0, 0, 0, 0};      // Hampel angle windows
    double el_hist_[5] = {0, 0, 0, 0, 0};
    int hist_idx_ = 0;
    double t_reset_ = -1.0;                    // quarantine epoch (mission start)
    bool ground_launch_ = false;               // this mission began with a ground launch (reset's argument)
    double fed_az_ = 0.0, fed_el_ = 0.0, fed_t_ = -1.0;   // last fed measurement
    bool fed_ok_ = false;
};

}  // namespace leso
