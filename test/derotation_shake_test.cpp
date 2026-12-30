// The spec's Test 1 (doc/so3_decoupled_control_spec.md, section 8: a fixed target, the body shaken
// in roll and pitch, the de-rotated lambda_az / lambda_el flat) adapted to what a pitch-only joint can
// do, through the node's real de-rotation path: the /fpv/gimbal stream converted FLU -> RDF at intake as
// gimbal_callback does (q_rdf = q_flu * Quaterniond(R_b2c_base_ ^ T)), CameraPoseHistory::at(t_img) for
// the box's stamp, pixelToLosNav with the synthetic R_b2c = q_matched^T R_b2n. The camera joint holds
// the camera's WORLD ELEVATION on the target (the bridge's MISSION loop idealised); its azimuth follows
// the body and is NOT stabilised, so the roll shakes the camera's azimuth and the pose stream with it.
//
// What is pinned:
//  (i) with the stamp-matched pose the de-rotated line of sight (los_az = atan2(y, x), los_el = asin(z),
//      world ENU) has a p90 error below 0.3 deg and a peak-to-peak below 0.6 deg - the spec's 1.5 deg is
//      the headline; the recorded stream-vs-capture difference is 0.06 deg median / 0.20 deg p90 - for
//      the camera 45 and 60 deg above the nose with the roll amplitudes that keep the target inside the
//      36 deg half-FOV (45 / 28 deg), and with the spec's pitch shake clipped from 60 deg to the 30 deg
//      the vehicle's joint window [45, 110] deg allows;
//  (ii) the equivalent timing offset of the de-rotation, estimated by regressing the sight-line error
//      against (camera angular velocity x sight line) - the first-order effect of a stamp error - is
//      within one stream sample (24 ms at 42 Hz); and shifting every box's stamp by +-24 ms grows the
//      error on at least one side;
//  (iii) NEGATIVE CONTROLS, each of which must fail the criterion: the newest pose the node has at the
//      box's arrival (the 87 ms of latency) and the newest pose at exposure (a zero-order hold of the
//      stream) at camera angular rates of 200 and 400 deg/s, and a 15 ms stamp error at 400 deg/s (the
//      spec's "3-6 deg of false sight line").
//
// g++ -std=c++17 -O1 -Wall -Wextra -Wno-unused-parameter -I/usr/include/eigen3 test/derotation_shake_test.cpp -o /tmp/derotation_shake_test && /tmp/derotation_shake_test
#include "../src/advanced_hybrid_controller.h"
#include "../src/camera_pose_history.h"
#include "../src/guidance_limits.h"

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

    constexpr double DEG = M_PI / 180.0;
    constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
    // The camera of the profile (1920 x 1200, fov 71.51 deg): fx = fy, the horizontal half-FOV 36 deg.
    constexpr double FX = 960.0 / std::tan(71.51 * DEG / 2.0);
    constexpr double IMG_W = 1920.0, IMG_H = 1200.0, IMG_MARGIN = 8.0;
    constexpr double STREAM_HZ = 42.0;        // the /fpv/gimbal stream in AirSim
    constexpr double EXPO_HZ = 33.0;          // the tracker's frames
    constexpr double LATENCY = 0.087;         // s, the box reaches the node this long after the exposure
    constexpr double T0 = 1000.0;             // s, the clock the stamps run on (the history takes positive stamps)
    constexpr double kEpsMin = 45.0 * DEG, kEpsMax = 110.0 * DEG;   // the vehicle's MISSION window, camera above the nose

    // The node's FLU(body)->RDF(cam) extrinsic (interceptor_node.cpp: R_b2c_base_).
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

    // A shake: roll and pitch of the body in time, and the target's elevation (which the joint holds).
    struct Shake
    {
        double roll_amp;     // rad
        double roll_hz;
        double pitch0;       // rad, nose-down positive
        double pitch_amp;    // rad
        double pitch_hz;
        double el_target;    // rad, the target's elevation
    };

    struct Pose
    {
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        double eps = 60.0 * DEG;    // the camera's elevation above the nose
        bool held = true;           // the window could hold the elevation
    };

    // The body at time t with the joint that puts the camera axis at the target's elevation:
    // a cos(eps) + b sin(eps) = sin(el) with a = x_B.z, b = z_B.z; the solution inside the window, else
    // the clamp (the elevation is not held there).
    Pose pose_at(const Shake &s, double t)
    {
        Pose p;
        p.R = rpy(s.roll_amp * std::sin(2.0 * M_PI * s.roll_hz * t),
                  s.pitch0 + s.pitch_amp * std::sin(2.0 * M_PI * s.pitch_hz * t), 0.0);
        const double a = p.R(2, 0), b = p.R(2, 2);
        const double r = std::hypot(a, b), sn = std::sin(s.el_target);
        bool held = false;
        if (r > 1e-9 && std::abs(sn) <= r) {
            const double phi = std::atan2(b, a), ac = std::acos(sn / r);
            const double e1 = wrapAngle(phi + ac), e2 = wrapAngle(phi - ac);
            const bool in1 = e1 >= kEpsMin - 1e-9 && e1 <= kEpsMax + 1e-9, in2 = e2 >= kEpsMin - 1e-9 && e2 <= kEpsMax + 1e-9;
            if (in1 || in2) {
                p.eps = (in1 && in2) ? (std::abs(e1 - 60.0 * DEG) < std::abs(e2 - 60.0 * DEG) ? e1 : e2) : (in1 ? e1 : e2);
                held = true;
            } else {
                p.eps = clamp((std::abs(e1 - 77.5 * DEG) < std::abs(e2 - 77.5 * DEG)) ? e1 : e2, kEpsMin, kEpsMax);
            }
        } else {
            p.eps = clamp(p.eps, kEpsMin, kEpsMax);
        }
        p.held = held;
        return p;
    }

    // The camera's FLU frame -> world: x the optical axis (eps above the nose, in the body's x-z plane),
    // y the joint axis (the body's y), z = x x y. This is what the bridge publishes as q_C_W.
    Eigen::Matrix3d camera_flu_to_world(const Pose &p)
    {
        Eigen::Matrix3d R_c2w;
        R_c2w.col(0) = p.R * Eigen::Vector3d(std::cos(p.eps), 0.0, std::sin(p.eps));
        R_c2w.col(1) = p.R.col(1);
        R_c2w.col(2) = R_c2w.col(0).cross(R_c2w.col(1));
        return R_c2w;
    }

    // The camera's angular velocity (world) at time t: the central difference of its frame.
    Eigen::Vector3d camera_omega(const Shake &s, double t, double dt = 1e-3)
    {
        const Eigen::Matrix3d E = camera_flu_to_world(pose_at(s, t + dt)) * camera_flu_to_world(pose_at(s, t - dt)).transpose();
        const double a = std::acos(clamp(0.5 * (E.trace() - 1.0), -1.0, 1.0));
        if (a < 1e-15)
            return Eigen::Vector3d::Zero();
        const Eigen::Vector3d v(E(2, 1) - E(1, 2), E(0, 2) - E(2, 0), E(1, 0) - E(0, 1));
        return (a / (2.0 * std::sin(a))) * v / (2.0 * dt);
    }

    enum class Lookup
    {
        StampMatched,     // the node: the pose at the box's stamp
        NewestAtArrival,  // the node's latest_gimbal_q_ when the box lands: 87-111 ms newer than the exposure
        NewestAtExposure, // a zero-order hold of the stream: the last sample at or before the exposure
        StampShifted      // the pose at the box's stamp + a stamp error
    };

    struct Result
    {
        int boxes = 0, skipped = 0, unheld = 0, dropped = 0;
        double rate_rms = 0.0, rate_peak = 0.0;      // deg/s, the camera's angular rate at the exposures
        std::vector<double> err_az, err_el, err_tot; // deg, per box
        double p90 = NaN, peak = NaN, pp_az = NaN, pp_el = NaN;
        double dt_hat = NaN;                         // s, the equivalent timing offset (regression)
        double regression_pred = 0.0;                // sum |omega x target|^2, the regression's denominator
    };

    double percentile(std::vector<double> v, double q)
    {
        std::sort(v.begin(), v.end());
        const double pos = q * static_cast<double>(v.size() - 1);
        const size_t i = static_cast<size_t>(pos);
        const double f = pos - static_cast<double>(i);
        return (i + 1 < v.size()) ? v[i] * (1.0 - f) + v[i + 1] * f : v[i];
    }

    // The stream, the exposures and the node's de-rotation of every box over [0, T).
    Result run(const Shake &s, double T, Lookup policy, double shift = 0.0)
    {
        Result res;
        CameraPoseHistory history;                  // the node's
        std::vector<std::pair<double, Eigen::Quaterniond>> received;   // the stream as received so far (latest_gimbal_q_)
        const int n_stream = static_cast<int>(T * STREAM_HZ) + 8;
        int next_stream = 0;
        const int n_expo = static_cast<int>(T * EXPO_HZ);
        const Eigen::Vector3d target(std::cos(s.el_target), 0.0, std::sin(s.el_target));   // dead ahead, at el_target
        for (int m = 0; m < n_expo; ++m) {
            const double t_e = m / EXPO_HZ;
            const double t_a = t_e + LATENCY;       // the box lands
            const Pose pe = pose_at(s, t_e);
            res.unheld += pe.held ? 0 : 1;
            const Eigen::Vector3d omega = camera_omega(s, t_e);
            res.rate_rms += omega.norm() * omega.norm();
            res.rate_peak = std::max(res.rate_peak, omega.norm());
            // the pixel of the target in the RDF camera at the exposure
            const Eigen::Matrix3d R_c2n = camera_flu_to_world(pe) * node_R_b2c_base().transpose();   // RDF -> world
            const Eigen::Vector3d ray = R_c2n.transpose() * target;
            if (ray(2) <= 0.0) {
                ++res.skipped;
                continue;
            }
            const double u = FX * ray(0) / ray(2), v = FX * ray(1) / ray(2);
            if (std::abs(u) > IMG_W / 2.0 - IMG_MARGIN || std::abs(v) > IMG_H / 2.0 - IMG_MARGIN) {
                ++res.skipped;     // out of the image: the tracker has no box for this frame
                continue;
            }
            // the stream up to the arrival: gimbal_callback at each sample's stamp
            while (next_stream < n_stream && next_stream / STREAM_HZ <= t_a + 1e-12) {
                const double t_k = next_stream / STREAM_HZ;
                const Eigen::Quaterniond q_flu(camera_flu_to_world(pose_at(s, t_k)));
                // gimbal_callback: the FLU camera pose converted to RDF at intake, stamped at its publish time
                const Eigen::Quaterniond q_rdf = (q_flu.normalized() * Eigen::Quaterniond(node_R_b2c_base().transpose())).normalized();
                require(history.add(T0 + t_k, q_rdf), "the stream's stamps must be increasing");
                received.emplace_back(T0 + t_k, q_rdf);
                ++next_stream;
            }
            Eigen::Quaterniond q_m;
            if (policy == Lookup::StampMatched || policy == Lookup::StampShifted) {
                const auto matched = history.at(T0 + t_e + shift);
                if (!matched) {
                    ++res.dropped;   // the node: "Skipping bbox without a timestamp-matched camera pose"
                    continue;
                }
                q_m = *matched;
            } else {
                const double t_ref = T0 + ((policy == Lookup::NewestAtArrival) ? t_a : t_e);
                int newest = -1;
                for (int k = static_cast<int>(received.size()) - 1; k >= 0; --k) {
                    if (received[k].first <= t_ref + 1e-12) {
                        newest = k;
                        break;
                    }
                }
                if (newest < 0) {
                    ++res.dropped;
                    continue;
                }
                q_m = received[newest].second;
            }
            // bbox_callback: the synthetic R_b2c from the matched pose and the attitude now, then the sight line
            const Eigen::Matrix3d R_b2n_now = pose_at(s, t_a).R;
            const Eigen::Matrix3d R_b2c = q_m.normalized().toRotationMatrix().transpose() * R_b2n_now;
            const Eigen::Vector3d los = pixelToLosNav(u, v, FX, FX, R_b2n_now, R_b2c);
            const double err_az = wrapAngle(std::atan2(los(1), los(0)) - std::atan2(target(1), target(0))) / DEG;
            const double err_el = (std::asin(clamp(los(2), -1.0, 1.0)) - std::asin(clamp(target(2), -1.0, 1.0))) / DEG;
            res.err_az.push_back(err_az);
            res.err_el.push_back(err_el);
            res.err_tot.push_back(std::acos(clamp(los.dot(target), -1.0, 1.0)) / DEG);
            // the regression: a pose timing error dt turns the ray by dt (omega x target)
            const Eigen::Vector3d pred = omega.cross(target);
            const Eigen::Vector3d err_vec = los - target;
            res.dt_hat = std::isnan(res.dt_hat) ? 0.0 : res.dt_hat;
            res.dt_hat += err_vec.dot(pred);
            res.regression_pred += pred.dot(pred);
            ++res.boxes;
        }
        res.rate_rms = std::sqrt(res.rate_rms / n_expo) / DEG;
        res.rate_peak /= DEG;
        if (res.boxes > 0) {
            res.p90 = percentile(res.err_tot, 0.9);
            res.peak = *std::max_element(res.err_tot.begin(), res.err_tot.end());
            res.pp_az = *std::max_element(res.err_az.begin(), res.err_az.end()) - *std::min_element(res.err_az.begin(), res.err_az.end());
            res.pp_el = *std::max_element(res.err_el.begin(), res.err_el.end()) - *std::min_element(res.err_el.begin(), res.err_el.end());
            res.dt_hat = res.dt_hat / std::max(res.regression_pred, 1e-12);
        }
        return res;
    }

    bool passes(const Result &r)
    {
        return r.boxes > 0 && r.p90 < 0.3 && r.pp_az < 0.6 && r.pp_el < 0.6;
    }

    void print_row(const char *name, const Result &r)
    {
        std::printf("%-44s | %4d | %5d | %6.0f | %6.0f | %7.3f | %7.3f | %6.2f | %6.2f | %7.2f\n", name, r.boxes, r.skipped + r.dropped,
                    r.rate_rms, r.rate_peak, r.p90, r.peak, r.pp_az, r.pp_el, r.dt_hat * 1e3);
    }

    void print_header()
    {
        std::printf("%-44s | %-4s | %-5s | %-6s | %-6s | %-7s | %-7s | %-6s | %-6s | %-7s\n", "case", "box", "no bx", "rate", "peak", "p90", "peak", "pp az", "pp el", "dt_hat");
        std::printf("%-44s | %-4s | %-5s | %-6s | %-6s | %-7s | %-7s | %-6s | %-6s | %-7s\n", "", "", "", "rms d/s", "d/s", "deg", "deg", "deg", "deg", "ms");
    }

    // The largest roll amplitude (deg, whole degrees, from `start` down) whose every exposure over T keeps
    // the target inside the image: the camera's azimuth swings with the roll, atan(tan(eps) sin(roll))
    // at a level body, and the tracker has no box once it leaves the half-FOV.
    double largest_roll(Shake s, double start_deg, double T)
    {
        for (double amp = start_deg; amp >= 1.0; amp -= 1.0) {
            s.roll_amp = amp * DEG;
            if (run(s, T, Lookup::StampMatched).skipped == 0)
                return amp;
        }
        return 0.0;
    }

    void test_the_stamp_matched_path()
    {
        // The three shakes. The target 30 deg up; the camera's elevation above the nose eps = el + theta.
        // A: the camera 45 deg above the nose, the body 15 deg nose-down, roll at 1 Hz;
        // B: the camera 60 deg above the nose, the body 30 deg nose-down, roll at 1 Hz;
        // C: the spec's pitch shake clipped: theta = 47.5 + 30 sin(2 pi 0.5 t) keeps eps in [47.5, 107.5]
        //    inside the window (60 deg would leave it), with B's roll.
        // The roll amplitudes are the largest that keep the target inside the 36 deg half-FOV: at eps 45
        // the roll swings the camera's azimuth by about atan(tan(45) sin(roll)), 35 deg at 45 deg of roll.
        const double T = 3.0;
        const double amp_a = largest_roll({0.0, 1.0, 15.0 * DEG, 0.0, 0.5, 30.0 * DEG}, 45.0, T);
        const double amp_b = largest_roll({0.0, 1.0, 30.0 * DEG, 0.0, 0.5, 30.0 * DEG}, 28.0, T);
        const double amp_c = largest_roll({0.0, 1.0, 47.5 * DEG, 30.0 * DEG, 0.5, 30.0 * DEG}, 28.0, T);
        const Shake shakes[3] = {
            {amp_a * DEG, 1.0, 15.0 * DEG, 0.0, 0.5, 30.0 * DEG},
            {amp_b * DEG, 1.0, 30.0 * DEG, 0.0, 0.5, 30.0 * DEG},
            {amp_c * DEG, 1.0, 47.5 * DEG, 30.0 * DEG, 0.5, 30.0 * DEG}};
        char names[3][80];
        std::snprintf(names[0], sizeof(names[0]), "A: eps 45, roll +-%.0f @ 1 Hz", amp_a);
        std::snprintf(names[1], sizeof(names[1]), "B: eps 60, roll +-%.0f @ 1 Hz", amp_b);
        std::snprintf(names[2], sizeof(names[2]), "C: pitch 47.5+-30 @ 0.5 Hz, roll +-%.0f", amp_c);
        std::printf("\nTest 1: the de-rotation through CameraPoseHistory::at(t_img) + pixelToLosNav, a 42 Hz stream, 33 Hz exposures, 87 ms\n"
                    "latency, the target fixed 30 deg up dead ahead. Roll amplitudes: the largest (whole degrees) that keeps the target\n"
                    "inside the 36 deg half-FOV over the whole shake: %.0f deg with the camera 45 deg above the nose, %.0f deg at 60 deg,\n"
                    "%.0f deg through the pitch shake (45 deg of roll at eps 45 swings the camera 35 deg and loses 24 of 99 boxes). The\n"
                    "pitch shake is clipped from the spec's 60 deg to the 30 deg the joint window [45, 110] deg above the nose allows.\n",
                    amp_a, amp_b, amp_c);
        print_header();
        Result matched[3];
        for (int i = 0; i < 3; ++i) {
            matched[i] = run(shakes[i], T, Lookup::StampMatched);
            print_row(names[i], matched[i]);
        }
        require(amp_a >= 20.0 && amp_b >= 20.0 && amp_c >= 20.0, "the roll amplitudes must stay substantial");
        std::fflush(stdout);
        for (int i = 0; i < 3; ++i) {
            const Result &r = matched[i];
            require(r.skipped == 0 && r.dropped == 0 && r.unheld == 0, "every exposure must carry a box and a held elevation");
            require(passes(r), "the stamp-matched de-rotation must pass: p90 < 0.3 deg, peak-to-peak < 0.6 deg");
            require(std::abs(r.dt_hat) <= 1.0 / STREAM_HZ, "the equivalent timing offset must be within one stream sample (24 ms)");
        }
        // (ii) the stamps of the boxes shifted by +-24 ms (one stream sample): the error grows on at least
        // one side, and the regression recovers the applied error
        std::printf("the stamps of the boxes shifted by +-24 ms (one stream sample):\n");
        for (int i = 0; i < 3; ++i) {
            const Result plus = run(shakes[i], T, Lookup::StampShifted, 1.0 / STREAM_HZ);
            const Result minus = run(shakes[i], T, Lookup::StampShifted, -1.0 / STREAM_HZ);
            char label[80];
            std::snprintf(label, sizeof(label), "  %c, stamps +24 ms", 'A' + i);
            print_row(label, plus);
            std::snprintf(label, sizeof(label), "  %c, stamps -24 ms", 'A' + i);
            print_row(label, minus);
            require(!passes(plus) && !passes(minus), "a stamp error of one stream sample must fail the criterion on both sides");
            require(plus.p90 > matched[i].p90 && minus.p90 > matched[i].p90, "a stamp error of one stream sample must grow the p90 error");
            require(std::abs(plus.dt_hat - 1.0 / STREAM_HZ) < 0.006 && std::abs(minus.dt_hat + 1.0 / STREAM_HZ) < 0.006,
                    "the regression must recover the applied stamp error within 6 ms");
        }
        std::fflush(stdout);
    }

    void test_negative_controls()
    {
        // Shake A with its roll frequency scaled for camera angular rates (the peak of |omega_cam| over
        // the exposures, which scales with the frequency) of 200 and 400 deg/s. The expected false sight
        // line of a misaligned pose is its age x the camera's angular rate: 0-24 ms (12 on average) for a
        // zero-order hold of the stream at the exposure, 87-111 ms for the newest pose at the box's arrival.
        Shake base{45.0 * DEG, 1.0, 15.0 * DEG, 0.0, 0.5, 30.0 * DEG};
        base.roll_amp = largest_roll(base, 45.0, 3.0) * DEG;     // shake A's amplitude
        const Result r0 = run(base, 3.0, Lookup::StampMatched);
        std::printf("\nNegative controls on shake A (roll +-%.0f deg), the roll frequency scaled for camera angular rates of 200 and 400 deg/s:\n",
                    base.roll_amp / DEG);
        print_header();
        Shake fast = base;
        Result m400;
        for (double target_rate : {200.0, 400.0}) {
            Shake s = base;
            s.roll_hz = base.roll_hz * target_rate / r0.rate_peak;
            fast = s;
            const Result matched = run(s, 3.0, Lookup::StampMatched);
            if (target_rate > 300.0)
                m400 = matched;
            const Result arrival = run(s, 3.0, Lookup::NewestAtArrival);
            const Result exposure = run(s, 3.0, Lookup::NewestAtExposure);
            char label[80];
            std::snprintf(label, sizeof(label), "%.0f deg/s: stamp-matched", target_rate);
            print_row(label, matched);
            std::snprintf(label, sizeof(label), "%.0f deg/s: NEWEST at arrival (87-111 ms)", target_rate);
            print_row(label, arrival);
            std::snprintf(label, sizeof(label), "%.0f deg/s: newest at exposure (0-24 ms)", target_rate);
            print_row(label, exposure);
            std::printf("%-44s | rate x half the stream period: %.0f x 0.012 s = %.1f deg; rms rate x the 87-111 ms of latency: %.0f x 0.099 s = %.1f deg\n",
                        "", target_rate, target_rate * 0.5 / STREAM_HZ, arrival.rate_rms, arrival.rate_rms * (LATENCY + 0.5 / STREAM_HZ));
            require(matched.boxes > 0 && arrival.boxes > 0 && exposure.boxes > 0, "every control must de-rotate boxes");
            require(!passes(arrival), "the newest pose at arrival must fail the criterion");
            require(!passes(exposure), "a zero-order hold of the stream at the exposure must fail the criterion");
            require(arrival.p90 > 0.5 * arrival.rate_rms * LATENCY * 0.5, "the arrival control's p90 must be of the order rate x latency");
            require(arrival.p90 > exposure.p90, "a pose 87-111 ms stale must be worse than one 0-24 ms stale");
        }
        std::fflush(stdout);
        // a 15 ms stamp error at 400 deg/s: the spec's "3-6 deg of false sight line"
        std::printf("%-44s | note: at 400 deg/s the stamp-matched path's own peak-to-peak is %.2f deg (the slerp between two stream\n"
                        "%-44s | samples of a camera turning %.1f deg per sample); the criterion holds to about 300 deg/s\n",
                        "", m400.pp_az, "", m400.rate_peak / STREAM_HZ);
        const Result shifted = run(fast, 3.0, Lookup::StampShifted, 0.015);
        print_row("400 deg/s: stamps +15 ms", shifted);
        std::printf("%-44s | expected false sight line: %.0f deg/s x 0.015 s = %.1f deg at the peak rate (the rate varies over the cycle)\n",
                    "", fast.roll_hz * 0.0 + shifted.rate_peak, shifted.rate_peak * 0.015);
        require(!passes(shifted), "a 15 ms stamp error at 400 deg/s must fail the criterion");
        require(shifted.p90 > 0.3, "a 15 ms stamp error at 400 deg/s must exceed the 0.3 deg p90 criterion");
        require(std::abs(shifted.dt_hat - 0.015) < 0.004, "the regression must recover the 15 ms stamp error within 4 ms");
    }
}

int main()
{
    test_the_stamp_matched_path();
    test_negative_controls();
    std::printf("derotation_shake_test: ALL PASS\n");
    return 0;
}
