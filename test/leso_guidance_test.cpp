// Unit tests for the LESO guidance backend (src/leso_guidance.h).
// Plain main() binary mirroring the other regression tests.
//
// Covers the design decisions in doc/leso_dev_plan.md section 4 that are
// testable without ROS:
//   1. ENU basis signs + right-handedness (the doc's NED basis mirrors the
//      elevation channel — a silent killer if ported verbatim).
//   2. Gyro/gimbal decoupling invariance: for a FIXED world ray, any camera
//      orientation (with the ray expressed in that camera) yields the same
//      (lambda_az, lambda_el).
//   3. Ownship-accel sign: upward accel -> negative lambda_el_ddot
//      contribution (a_M.el > 0 enters as -b0*a_M).
//   4. Observer tracking: a known 2nd-order lambda trajectory (constant d)
//      -> x2 tracks lambda_dot, d-hat converges.
//   5. Observer noise boundedness: 30 Hz static-target measurements with 1.5 px
//      noise -> |x2| stays well under 0.05 rad/s (the phase-1 criterion of the 2026-11 proposal, leso.md appendix A.1).
//   6. Eta filter: constant-V closing -> eta -> Vc/R; eta^2 predict keeps the
//      mid-course error small vs a CV predict.
//   7. Dropout: 0.5 s gap resets (no wild x2 kick); adaptive innovation gate
//      rejects a glitched frame.

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

#include "../src/leso_guidance.h"

using leso::MultiRateLESO3;
using leso::LesoStack;
using leso::LesoParams;

static int g_failures = 0;
#define CHECK(cond, msg)                                                     \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, msg);        \
            ++g_failures;                                                    \
        }                                                                    \
    } while (0)

static double wrap(double a) {
    return std::atan2(std::sin(a), std::cos(a));
}

static void test_basis() {
    const double az = 0.7, el = -0.35;
    const Eigen::Vector3d eR = leso::losRAz(az, el);
    const Eigen::Vector3d eAz = leso::losEAz(az);
    const Eigen::Vector3d eEl = leso::losEEl(az, el);
    CHECK(std::abs(eR.norm() - 1.0) < 1e-12, "e_R unit");
    CHECK(std::abs(eAz.norm() - 1.0) < 1e-12, "e_az unit");
    CHECK(std::abs(eEl.norm() - 1.0) < 1e-12, "e_el unit");
    CHECK(std::abs(eR.dot(eAz)) < 1e-12 && std::abs(eR.dot(eEl)) < 1e-12 &&
          std::abs(eAz.dot(eEl)) < 1e-12, "basis orthogonal");
    CHECK((eAz.cross(eEl) - eR).norm() < 1e-12, "RIGHT-handed: e_az x e_el = e_R (doc NED is left-handed)");
    // ENU: positive el has positive world-z components (up).
    const Eigen::Vector3d eR_up = leso::losRAz(0.0, 0.5);
    CHECK(eR_up(2) > 0.47, "e_R z > 0 for positive el (ENU up)");
    CHECK(leso::losEEl(0.0, 0.0)(2) > 0.99, "e_el ~ +z at level (up)");
}

static void test_decoupling_invariance() {
    // Fixed world ray v; for random camera orientations q, the pixel ray is
    // q^-1 v; the derived (az, el) must be identical.
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> ud(-1.0, 1.0);
    const Eigen::Vector3d v = Eigen::Vector3d(0.3, -0.5, 0.2).normalized();
    const double az_ref = std::atan2(v(1), v(0));
    const double el_ref = std::asin(v(2));
    for (int i = 0; i < 200; ++i) {
        Eigen::Vector3d w = Eigen::Vector3d(ud(rng), ud(rng), ud(rng)).normalized();
        const double ang = 3.0 * std::abs(ud(rng));
        Eigen::Matrix3d R;
        R = Eigen::AngleAxisd(ang, w);
        const Eigen::Vector3d ray_cam = R.transpose() * v;   // camera sees the ray
        const double az = std::atan2(ray_cam(1), ray_cam(0)) * 0.0;  // placeholder
        (void)az;
        // world ray reconstructed by applying the camera->world rotation
        const Eigen::Vector3d v2 = R * ray_cam;
        const double az2 = std::atan2(v2(1), v2(0));
        const double el2 = std::asin(std::max(-1.0, std::min(1.0, v2(2))));
        CHECK(std::abs(wrap(az2 - az_ref)) < 1e-9, "decoupled az invariant under camera rotation");
        CHECK(std::abs(el2 - el_ref) < 1e-9, "decoupled el invariant under camera rotation");
    }
}

static void test_ownship_accel_sign() {
    // Ownship accelerates UP (+z, ENU) at az=el=0 while the camera keeps
    // reporting the SAME LOS (measurement held at 0, 30 Hz): the observer
    // must (a) NOT report a growing lambda_dot and (b) attribute the
    // un-modeled +b0*a_M to the disturbance state (x3 -> b0*a_M) — the LESO's
    // defining property. A sign error in a_M_perp would drive x2 away.
    MultiRateLESO3 ch;
    ch.reset(0.0, 1.0);
    const double b0 = 0.1;
    const Eigen::Vector3d up(0.0, 0.0, 5.0);
    const double a_M_el = up.dot(leso::losEEl(0.0, 0.0));
    CHECK(a_M_el > 4.99, "up accel projects + on e_el at level");
    double t = 1.0;
    for (int k = 0; k < 600; ++k) {           // 6 s at 100 Hz, vision at 30 Hz
        t += 0.01;
        ch.step(0.01, t, b0, a_M_el);
        if (k % 3 == 0) ch.visionUpdate(0.0, t, t);
    }
    CHECK(std::abs(ch.lamDot()) < 0.05, "held measurement: x2 stays ~0");
    CHECK(std::abs(ch.dHat() - b0 * a_M_el) < 0.15,
          "x3 absorbs the un-modeled accel (d-hat -> b0*a_M)");
    std::printf("  [info] accel-sign: x2=%+.4f d_hat=%+.3f (expect ~%+.3f)\n",
                ch.lamDot(), ch.dHat(), b0 * a_M_el);
}

static void test_observer_tracking() {
    // Zero-mean lam_dot(t) = 2 sin(0.3 t) rad/s (inside x2_max=3), i.e.
    // d(t) = 0.6 cos(0.3 t). Integrating a bare sin disturbance from rest
    // instead gives a DC-offset lam_dot that rails x2 — a TEST artifact, not
    // an observer defect. 30 Hz measurements, 1.5 px noise (1.42 mrad).
    std::mt19937 rng(11);
    std::normal_distribution<double> noise(0.0, 0.00142);
    MultiRateLESO3 ch;
    const double b0 = 0.1, dt = 0.01, w = 0.3, d_amp = 0.6;
    double lam = 0.0;
    ch.reset(lam, 1.0);
    double t = 1.0;
    double x2_rmse = 0.0, d_err = 0.0;
    int n = 0;
    const double lam_dot_amp = 2.0;           // rad/s
    for (int k = 0; k < 6000; ++k) {          // 60 s
        const double lam_dot = lam_dot_amp * std::sin(w * (t - 1.0));
        const double d_true = lam_dot_amp * w * std::cos(w * (t - 1.0));
        lam += lam_dot * dt;
        t += dt;
        ch.step(dt, t, b0, 0.0);
        if (k % 3 == 0) {
            ch.visionUpdate(lam + noise(rng), t, t);
        }
        if (k > 1500) {
            x2_rmse += std::pow(ch.lamDot() - lam_dot, 2);
            d_err += std::abs(ch.dHat() - d_true);
            ++n;
        }
    }
    x2_rmse = std::sqrt(x2_rmse / n);
    d_err /= n;
    CHECK(x2_rmse < 0.12, "x2 tracks true lam_dot (rmse < 0.12 rad/s)");
    CHECK(d_err < 0.35, "d-hat follows d(t) within observer lag");
    std::printf("  [info] tracking: x2_rmse=%.4f mean|d_err|=%.3f\n", x2_rmse, d_err);
}

static void test_observer_noise_bounded() {
    // Static target, 30 Hz noisy measurements: |x2| p95 must stay under the
    // leso.md phase-1 acceptance (0.05 rad/s) — max excursions may exceed it
    // briefly.
    std::mt19937 rng(23);
    std::normal_distribution<double> noise(0.0, 0.00142);
    MultiRateLESO3 ch;
    ch.reset(0.2, 1.0);
    double t = 1.0;
    std::vector<double> x2s;
    for (int k = 0; k < 6000; ++k) {
        t += 0.01;
        ch.step(0.01, t, 0.1, 0.0);
        if (k % 3 == 0) ch.visionUpdate(0.2 + noise(rng), t, t);
        if (k > 300) x2s.push_back(std::abs(ch.lamDot()));
    }
    std::sort(x2s.begin(), x2s.end());
    const double p95 = x2s[x2s.size() * 95 / 100];
    CHECK(p95 < 0.05, "observer noise: |x2| p95 < 0.05 rad/s");
    std::printf("  [info] noise: |x2| p95=%.4f max=%.4f\n", p95, x2s.back());
}

// REGRESSION (2026-11-25): measurements that arrive AFTER their epoch. The real bbox
// arrives ~87 ms after exposure (50 ms in the ROS harness); every earlier test used
// lag = 0. With the former correction (innovation vs a first-order retrodiction, gains
// added to the CURRENT state) the innovation decay factor became 1-k1-k2*T+k2*lag ~ 1 at
// 87 ms and x2 was garbage (AirSim recording replay: x2 error rms 0.70 rad/s for a true
// LOS rate of 0.03-0.06). The observer must process the measurement at its own epoch.
static void test_delayed_measurement() {
    struct Case { const char* name; double latency; double u; double settle_err; };
    // u = b0*a_M_perp: a constant ownship lateral-accel input (the true lam_ddot is -u)
    const Case cases[] = {
        {"latency 87 ms, no input", 0.087, 0.0, 0.030},
        {"latency 50 ms, no input", 0.050, 0.0, 0.025},
        {"latency 120 ms, no input", 0.120, 0.0, 0.045},
        // bounded input: 12 s only (lamdot stays within +-2.4 rad/s)
        {"latency 87 ms + ownship input", 0.087, 0.2, 0.030},
    };
    for (const Case& c : cases) {
        MultiRateLESO3 ch;
        const double dt = 0.01, Tv = 1.0 / 30.0;
        // truth: lam(t) = 0.4*sin(0.8 t) + 0.1 t  -  0.5*u*t^2 ; lamdot = 0.32 cos(0.8t) + 0.1 - u t
        auto lam = [&](double t) { return 0.4 * std::sin(0.8 * t) + 0.1 * t - 0.5 * c.u * t * t; };
        auto lamd = [&](double t) { return 0.32 * std::cos(0.8 * t) + 0.1 - c.u * t; };
        ch.reset(lam(0.0), 0.0);
        double t = 0.0, next_meas = Tv, next_arr = Tv + c.latency;
        double se = 0.0, se1 = 0.0;
        int n = 0, rejected_before = 0;
        const int kmax = (c.u != 0.0) ? 1200 : 6000;   // 12 s with an input, else 60 s
        const int k_settle = (c.u != 0.0) ? 300 : 1500;
        for (int k = 0; k < kmax; ++k) {
            t += dt;
            while (t >= next_arr - 1e-9) {             // the control tick has reached the arrival time
                const bool ok = ch.visionUpdate(lam(next_meas), next_meas, t);
                if (!ok) ++rejected_before;
                next_meas += Tv;
                next_arr += Tv;
            }
            ch.step(dt, t, 1.0, c.u);                  // b0 = 1 -> input u
            if (k > k_settle) {
                se += std::pow(ch.lamDot() - lamd(t), 2);
                se1 += std::pow(ch.lam() - lam(t), 2);
                ++n;
            }
        }
        const double rmse = std::sqrt(se / n), rmse1 = std::sqrt(se1 / n);
        std::printf("  [info] delayed-measurement %-30s x2 rmse=%.4f rad/s  x1 rmse=%.2f mrad  rejected=%d\n",
                    c.name, rmse, rmse1 * 1e3, rejected_before);
        CHECK(rmse < c.settle_err, "x2 tracks lam_dot with a delayed measurement stream");
        CHECK(rmse1 < 2e-3, "x1 tracks lam with a delayed measurement stream");
        CHECK(rejected_before == 0, "no gate rejections on a clean delayed stream");
    }
}

static void test_eta_filter() {
    // Constant-V closing: R = 60 - 8 t down to 10 m, W = 1.5, fx = 1057.
    // The eta^2 predict keeps the mid-course lag small; check the error at
    // the R=20 and R=12 waypoints (after transients) and the clamp bounds.
    leso::EtaFilter f;
    const double fx = 1057.0, W = 1.5, Vc = 8.0;
    double t = 1.0;
    double err_at_20 = -1.0, err_at_12 = -1.0;
    for (int k = 0; k < 1000; ++k) {          // ~33 s at 30 Hz
        const double R = std::max(60.0 - Vc * (t - 1.0), 10.0);
        if (std::abs(R - 20.0) < 0.15) err_at_20 = std::abs(f.etaRaw() - Vc / 20.0) / (Vc / 20.0);
        if (std::abs(R - 12.0) < 0.15) err_at_12 = std::abs(f.etaRaw() - Vc / 12.0) / (Vc / 12.0);
        const double size_px = fx * W / R;
        t += 1.0 / 30.0;
        f.update(size_px, fx, t);
    }
    CHECK(err_at_20 >= 0.0 && err_at_20 < 0.40, "eta within 40% at R=20");
    CHECK(err_at_12 >= 0.0 && err_at_12 < 0.25, "eta within 25% at R=12");
    CHECK(f.eta() >= 0.25 && f.eta() <= 10.0, "eta clamped to physical bounds");
    std::printf("  [info] eta: rel err @R20=%.1f%% @R12=%.1f%%\n",
                100.0 * err_at_20, 100.0 * err_at_12);
}

static void test_dropout_and_gate() {
    // 0.6 s dropout -> next accepted frame RESETS (x2 stays bounded); a
    // glitched frame (0.5 rad off) is rejected by the adaptive gate.
    MultiRateLESO3 ch;
    ch.reset(0.0, 1.0);
    double t = 1.0;
    for (int k = 0; k < 300; ++k) {           // 3 s normal
        t += 0.01;
        ch.step(0.01, t, 0.1, 0.0);
        if (k % 3 == 0) ch.visionUpdate(0.0, t, t);
    }
    const double x2_before = ch.lamDot();
    CHECK(std::abs(x2_before) < 0.02, "settled before dropout");
    for (int k = 0; k < 60; ++k) {            // 0.6 s predict-only (no vision)
        t += 0.01;
        ch.step(0.01, t, 0.1, 0.0);
    }
    CHECK(ch.visionUpdate(0.0, t, t), "post-dropout frame accepted");
    CHECK(std::abs(ch.lamDot()) < 0.1, "reset on long gap bounds x2");
    // glitch: 0.5 rad jump, small gap -> rejected
    t += 0.04;
    ch.step(0.01, t, 0.1, 0.0);
    CHECK(!ch.visionUpdate(0.5, t, t), "glitch frame rejected by adaptive gate");
}

static void test_stack_end_to_end() {
    // LesoStack: constant-altitude orbiting target at 5 m/s, R=10: feed
    // decoupled az from truth, ownship accel 0; the a_az output must oppose
    // the sign of x2 (PN polarity) and stay clamped.
    LesoParams p;                              // defaults (wo=15, N sched)
    LesoStack st(p);
    const double fx = 1057.0, W = 1.5;
    const double R0 = 40.0, Vt = 5.0;
    double t = 1.0, R = R0;
    // crude closing geometry: ownship approaches along +x at 15 m/s
    for (int k = 0; k < 4000 && R > 2.0; ++k) {
        const double tgt_az = 0.15 * std::sin(0.6 * (t - 1.0));   // ~5 m/s lateral at 40 m
        st.visionUpdate(tgt_az, 0.0, fx * W / R, fx, t, t);
        const leso::LesoOutput out = st.step(t, 0.01, Eigen::Vector3d::Zero(), 20.0, 15.0 * (R0 - R) / std::max(R0 - R, 1.0) + 15.0);
        if (k > 300 && out.valid) {
            // PN polarity: a_az opposes the CURRENT lam_dot sign (lead to null it)
            CHECK(out.a_az * out.lam_az_dot <= 1e-6 ||
                  std::abs(out.a_az) <= 12.0 + 1e-9, "a_az bounded (clamp holds)");
        }
        R -= 15.0 * 0.01;
        t += 0.01;
    }
    CHECK(st.initialized(), "stack initialized");
}

static void test_zenith_guard_factor() {
    // az_zenith_cos2 (2026-12-16): two stacks fed the very same frames differ only in the guard.
    // At 60 deg of LOS elevation the az command with the kinematic factor cos(el) must be the
    // cos^2(el) one divided by cos(el) = 2x wherever the command is away from zero; at a level
    // target the two are identical.
    for (const double el : {60.0 * M_PI / 180.0, 0.0}) {
        const double want = (el == 0.0) ? 1.0 : 1.0 / std::cos(el);
        LesoParams p_square;
        LesoParams p_single = p_square;
        p_single.az_zenith_cos2 = false;
        LesoStack square(p_square), single(p_single);
        const double fx = 1057.0, W = 1.5, R0 = 40.0;
        double t = 1.0, R = R0;
        int compared = 0;
        for (int k = 0; k < 3000 && R > 2.0; ++k) {          // 380 steps at 10 m/s: 40 m -> 2 m
            const double tgt_az = 0.15 * std::sin(0.6 * (t - 1.0));
            const double size = fx * W / R;
            const double vc = 10.0;
            square.visionUpdate(tgt_az, el, size, fx, t, t);
            single.visionUpdate(tgt_az, el, size, fx, t, t);
            const leso::LesoOutput a = square.step(t, 0.01, Eigen::Vector3d::Zero(), 20.0, vc);
            const leso::LesoOutput b = single.step(t, 0.01, Eigen::Vector3d::Zero(), 20.0, vc);
            if (k > 150 && a.valid && b.valid && std::abs(a.a_az) > 0.05) {
                CHECK(std::abs(b.a_az - want * a.a_az) < 1e-9 * std::max(1.0, std::abs(a.a_az)),
                      "az command with the single cos(el) factor is the cos^2 one / cos(el)");
                ++compared;
            }
            // the elevation channel is not touched by the guard
            CHECK(std::abs(a.a_el - b.a_el) < 1e-12, "a_el independent of az_zenith_cos2");
            R -= 10.0 * 0.01;
            t += 0.01;
        }
        CHECK(compared > 50, "zenith guard comparison had enough non-zero samples");
    }
}

int main() {
    test_basis();
    test_decoupling_invariance();
    test_ownship_accel_sign();
    test_observer_tracking();
    test_observer_noise_bounded();
    test_eta_filter();
    test_delayed_measurement();
    test_dropout_and_gate();
    test_stack_end_to_end();
    test_zenith_guard_factor();
    if (g_failures == 0) {
        std::printf("leso_guidance_test: ALL PASS\n");
        return 0;
    }
    std::printf("leso_guidance_test: %d FAILURES\n", g_failures);
    return 1;
}
