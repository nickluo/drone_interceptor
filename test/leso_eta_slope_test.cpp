// Unit tests for EtaSlopeEstimator, the optical-expansion estimate of the LESO backend
// (src/leso_guidance.h), and for the observer input scale b0 that uses it.
//
//   g++ -std=c++17 -O1 -I/usr/include/eigen3 test/leso_eta_slope_test.cpp -o /tmp/est && /tmp/est
//
// 1. Golden values: the estimator reproduces the Python reference
//    (test/leso_eta_slope_reference.py, which also prints these tables) on deterministic box
//    sequences, frame for frame - on the tracker's filtered sizes with the filter undone (the
//    defaults), on raw sizes with nothing to undo, and with the gate on a spiked sequence.
// 2. Behaviour on synthetic approaches whose boxes are exact sizes (size_tau = 0, no gate):
//    accuracy against the EtaFilter, outlier rejection, gaps, the closed-form carry, clamps,
//    start-up, reset, the ring buffer.
// 3. The gate on box-size steps and the limits of the undo.
// 4. Through LesoStack: the scale-free range and b0 = 1 / R_sf, and the node's defaults on tracker-filtered sizes.
// 5. The legacy configuration against values the committed stack (git HEAD of 2026-12-01)
//    produced on test/leso_legacy_scenario.h: it must not have moved.
#include "../src/leso_guidance.h"
#include "leso_legacy_scenario.h"

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <algorithm>
#include <utility>
#include <vector>

namespace
{
    int checks = 0, failures = 0;

    void check(bool condition, const char *message)
    {
        ++checks;
        if (!condition) {
            ++failures;
            std::printf("FAIL: %s\n", message);
        }
    }

    void near(double got, double want, double tol, const char *message)
    {
        if (!(std::abs(got - want) <= tol * std::max(1.0, std::abs(want)))) {
            char buffer[200];
            std::snprintf(buffer, sizeof(buffer), "%s (got %.10f, want %.10f)", message, got, want);
            check(false, buffer);
            return;
        }
        ++checks;
    }

    const double FX = 1057.0613149, W = 1.3;

    // The tracker's box-size filter (nanotrack: size <- size (1 - lr) + regressed lr) on an exact
    // size; lr = 0.348 x score x scale penalty, 0.25 in these tests (0.22-0.33 on the recordings)
    struct SizeFilter {
        double lr, w = 0.0, h = 0.0;
        void apply(double& width, double& height)
        {
            if (w > 0.0) {
                w = w * (1.0 - lr) + width * lr;
                h = h * (1.0 - lr) + height * lr;
            } else {
                w = width; h = height;
            }
            width = w; height = h;
        }
    };

    // The estimator for a sequence of exact sizes: nothing to undo, and no gate (a gate on exact
    // sizes would only ever see the spikes a test puts in on purpose)
    leso::EtaSlopeConfig unfiltered()
    {
        leso::EtaSlopeConfig cfg;
        cfg.size_tau = 0.0;
        cfg.gate_frames = 0;
        return cfg;
    }

    double lcg(int k) { return std::fmod(1103515245.0 * k + 12345.0, 2147483648.0) / 2147483648.0 - 0.5; }

    struct Frame { int k; double t, w, h, R; };

    // The sequence of the Python reference: 30 Hz, R = 70 - 10 tau - 1.5 tau^2, 3% noise on
    // width and height, a +40% spike on frame 60, frames 80..86 missing.
    std::vector<Frame> referenceSequence(bool spike = true, bool gap = true)
    {
        std::vector<Frame> f;
        for (int k = 0; k < 140; ++k) {
            if (gap && k >= 80 && k <= 86) continue;
            const double tau = k * (1.0 / 30.0), t = 20.0 + k * (1.0 / 30.0);
            const double R = 70.0 - 10.0 * tau - 1.5 * tau * tau;
            double w = std::floor(W * FX / R * (1.0 + 0.03 * lcg(k + 1)) * 1000.0 + 0.5) / 1000.0;
            double h = std::floor(1.35 * W * FX / R * (1.0 + 0.03 * lcg(k + 17)) * 1000.0 + 0.5) / 1000.0;
            if (spike && k == 60) {
                w = std::floor(w * 1.4 * 1000.0 + 0.5) / 1000.0;
                h = std::floor(h * 1.4 * 1000.0 + 0.5) / 1000.0;
            }
            f.push_back({k, t, w, h, R});
        }
        return f;
    }

    struct Golden { int k; double t, meas, window, sigma, e1, e0, e6, width, R; int nfit; };

    // Output of: python3 test/leso_eta_slope_reference.py (the reference, size_tau = 0, on referenceSequence())
    const Golden GOLDEN[] = {
        {4, 20.1333333333, 0.0000000000, 0.0000000000, 0.0000000000, 0.0000000000, 0.0000000000, 0.0000000000, 20.0620000000, 68.6400000000, 0},
        {8, 20.2666666667, 0.0000000000, 0.0000000000, 0.0000000000, 0.0000000000, 0.0000000000, 0.0000000000, 20.5180000000, 67.2266666667, 0},
        {9, 20.3000000000, 0.1616341613, 0.3000000000, 0.0074027172, 0.1685429391, 0.1640201750, 0.2057303814, 20.6290929524, 66.8650000000, 10},
        {10, 20.3333333333, 0.2300292154, 0.3333333333, 0.0073240256, 0.2413900957, 0.2348920995, 0.3051174395, 21.1978512584, 66.5000000000, 11},
        {30, 21.0000000000, 0.2104221675, 1.0000000000, 0.0061844142, 0.2204119827, 0.2144840657, 0.2757799304, 24.2522897438, 58.5000000000, 31},
        {59, 21.9666666667, 0.3461577838, 1.1700974344, 0.0061001006, 0.3672279022, 0.3572888317, 0.4945220115, 32.1681737355, 44.5316666667, 36},
        {60, 22.0000000000, 0.3596190578, 1.1555424109, 0.0064021801, 0.3819929351, 0.3716477015, 0.5183814531, 44.9777366137, 44.0000000000, 32},
        {61, 22.0333333333, 0.3619084422, 1.1555424109, 0.0064232892, 0.3845077835, 0.3740933200, 0.5224821155, 33.0329410204, 43.4650000000, 32},
        {62, 22.0666666667, 0.3694813744, 1.1052519182, 0.0066231612, 0.3928342617, 0.3821904781, 0.5361366067, 32.9879592883, 42.9266666667, 30},
        {63, 22.1000000000, 0.3691541070, 1.0825985495, 0.0066425100, 0.3924741833, 0.3818403200, 0.5355436422, 33.9251238933, 42.3850000000, 30},
        {79, 22.6333333333, 0.4931214299, 0.7957827491, 0.0044608078, 0.5304810346, 0.5160230104, 0.7805662082, 42.7220439879, 33.2650000000, 23},
        {87, 22.9000000000, 0.4931214299, 0.7957827491, 0.0044608078, 0.6739131521, 0.5983611804, 0.7805662082, 50.2354980572, 28.3850000000, 23},
        {88, 22.9333333333, 0.4931214299, 0.7957827491, 0.0044608078, 0.6964085354, 0.6105386003, 0.7805662082, 52.1651372360, 27.7600000000, 23},
        {89, 22.9666666667, 0.4931214299, 0.7957827491, 0.0044608078, 0.7202101127, 0.6232219693, 0.7805662082, 52.5994106954, 27.1316666667, 23},
        {95, 23.1666666667, 0.7734491435, 0.5633011823, 0.0056221387, 0.8549401978, 0.8313175067, 1.5419937538, 63.0918503880, 23.2916666667, 9},
        {110, 23.6666666667, 1.4144579050, 0.3000000000, 0.0009310980, 1.6684586565, 1.6207859156, 6.9347855482, 117.9387451324, 13.1666666667, 8},
        {120, 24.0000000000, 3.3253626352, 0.3000000000, 0.0072011755, 4.9040657412, 4.7456546843, 20.0000000000, 323.6897100489, 6.0000000000, 10},
        {124, 24.1333333333, 5.8973136707, 0.3000000000, 0.0123677575, 13.1137618045, 12.5677508959, 20.0000000000, 955.6118594229, 3.0400000000, 10},
    };

    // ---- 1. the Python reference, frame for frame ---------------------------------------------
    // The raw sequence (exact sizes with noise): the fit, the rejection, the window rule and the
    // carry, with nothing to undo.
    void testGolden()
    {
        leso::EtaSlopeEstimator e(unfiltered());
        const auto frames = referenceSequence();
        size_t g = 0;
        for (const Frame& f : frames) {
            e.update(f.w, f.h, f.t);
            if (g < std::size(GOLDEN) && GOLDEN[g].k == f.k) {
                const Golden& want = GOLDEN[g++];
                near(e.lastStamp(), want.t, 1e-9, "stamp of the newest frame");
                check(e.fitFrames() == want.nfit, "frames in the fit");
                if (want.nfit == 0) {
                    check(!e.initialized(), "no fit before the first full short window");
                    near(e.eta(f.t + 0.09, 0.3), 0.0, 1e-12, "eta is 0 before the first fit");
                    near(e.widthAt(f.t + 0.09), std::max(f.w, 1.0), 1e-12, "width before the first fit: the newest width");
                    continue;
                }
                near(e.measured(), want.meas, 1e-8, "fitted eta at the newest frame");
                near(e.window(), want.window, 1e-8, "window");
                near(e.fitSigma(), want.sigma, 1e-7, "fit residual");
                near(e.eta(f.t + 0.09, 0.3), want.e1, 1e-8, "carried to +0.09 s with u = 0.3");
                near(e.eta(f.t + 0.09, 0.0), want.e0, 1e-8, "carried to +0.09 s with u = 0");
                near(e.eta(f.t + 0.6, 0.3), want.e6, 1e-8, "carried to +0.6 s (stops at carry_max)");
                near(e.widthAt(f.t + 0.09), want.width, 1e-8, "width carried to +0.09 s");
            }
        }
        check(g == std::size(GOLDEN), "every golden frame was reached");
        check(frames.back().k == 139, "the sequence ran to its end");
    }

    // Output of: python3 test/leso_eta_slope_reference.py (the reference with its defaults on
    // R = 70 - 10 tau - 1.5 tau^2, exact sizes through the tracker's size filter).
    //   frame, stamp, eta at the newest frame, window, frames in the fit, eta(t + 0.09, u = 0.3),
    //   eta(t + 0.09, u = 0), width at t + 0.09, R at the stamp, true eta at the stamp
    struct GoldenFilter { int k, nfit; double t, meas, window, e1, e0, width, R, etaTrue; };
    const GoldenFilter GOLDEN_FILTER[] = {
        {9, 10, 20.3000000000, 0.1679579937, 0.3000000000, 0.1808156396, 0.1705358510, 20.9077967756, 66.8650000000, 0.1630150303},
        {10, 11, 20.3333333333, 0.1737926045, 0.3333333333, 0.1872039064, 0.1765541469, 21.0354544961, 66.5000000000, 0.1654135338},
        {30, 31, 21.0000000000, 0.2299433505, 1.0000000000, 0.2490589439, 0.2348025665, 24.0179792092, 58.5000000000, 0.2222222222},
        {60, 36, 22.0000000000, 0.3449286342, 1.1824538898, 0.3778912004, 0.3559795117, 32.2029007467, 44.0000000000, 0.3636363636},
        {79, 24, 22.6333333333, 0.5169064417, 0.7933785541, 0.5762109299, 0.5421270484, 43.2896017009, 33.2650000000, 0.5381031114},
        {100, 13, 23.3333333333, 0.9799713232, 0.4252375148, 1.1466160470, 1.0747626117, 75.3277028052, 20.0000000000, 1.0000000000},
        {110, 10, 23.6666666667, 1.5884581453, 0.3000000000, 1.9892310651, 1.8534262470, 121.7683924307, 13.1666666667, 1.5949367089},
        {120, 10, 24.0000000000, 3.8196331426, 0.3000000000, 6.5210853031, 5.8205439877, 346.9118946274, 6.0000000000, 3.6666666667},
        {124, 10, 24.1333333333, 8.7776342710, 0.3000000000, 20.0000000000, 20.0000000000, 1761.4185276982, 3.0400000000, 7.3684210526},
    };

    // The same approach, its exact sizes passed through the tracker's size filter, and the
    // estimator with its default size_tau: the Python reference frame for frame, and the
    // expansion and the carried width back at the truth from 58 m down to 13 m. The same filter
    // left in place costs about 2 % of the expansion and of the size at 58 m, 8-11 % of the
    // expansion and 3-8 % of the size from 49 m to 20 m, and 14 % of the expansion and 12 % of
    // the size at 13 m (what this test prints for size_tau 0).
    void testGoldenSizeFilter()
    {
        leso::EtaSlopeEstimator e;
        SizeFilter filter{0.25};
        double worst_eta = 0.0, worst_width = 0.0;
        for (int k = 0; k < 140; ++k) {
            const double tau = k * (1.0 / 30.0), t = 20.0 + k * (1.0 / 30.0);
            const double R = 70.0 - 10.0 * tau - 1.5 * tau * tau;
            double w = W * FX / R, h = 1.35 * W * FX / R;
            filter.apply(w, h);
            e.update(w, h, t);
            const GoldenFilter* want = nullptr;
            for (const GoldenFilter& g : GOLDEN_FILTER)
                if (g.k == k) want = &g;
            if (want) {
                near(e.lastStamp(), want->t, 1e-9, "stamp of the newest frame");
                near(e.measured(), want->meas, 1e-8, "expansion at the newest frame, the size filter undone");
                near(e.window(), want->window, 1e-8, "window");
                check(e.fitFrames() == want->nfit, "frames in the fit");
                near(e.eta(t + 0.09, 0.3), want->e1, 1e-8, "carried to +0.09 s with u = 0.3");
                near(e.eta(t + 0.09, 0.0), want->e0, 1e-8, "carried to +0.09 s with u = 0");
                near(e.widthAt(t + 0.09), want->width, 1e-8, "width carried to +0.09 s");
            }
            if (k >= 30 && k <= 110) {
                const double etaTrue = (10.0 + 3.0 * tau) / R;
                worst_eta = std::max(worst_eta, std::abs(e.measured() / etaTrue - 1.0));
                // the truth 90 ms on (eta = -d ln R / dt is 4-18 % higher over this range)
                const double R9 = 70.0 - 10.0 * (tau + 0.09) - 1.5 * (tau + 0.09) * (tau + 0.09);
                worst_width = std::max(worst_width, std::abs(e.widthAt(t + 0.09) * R9 / (W * FX) - 1.0));
            }
        }
        check(worst_eta < 0.06, "tracker-filtered sizes: the expansion is within 6% of the truth from 58 to 13 m");
        check(worst_width < 0.015, "tracker-filtered sizes: the carried width x range is within 1.5% from 58 to 13 m");
        std::printf("  [info] tracker-filtered sizes (lr 0.25), size_tau 0.10: worst error 58-13 m: expansion %.1f%%, carried size %.1f%%\n",
                    100 * worst_eta, 100 * worst_width);
        // Without the undo the same sizes give a low expansion and a low size: the published
        // size is a lagging copy, 1 / (1 + eta tau) short once the growth has settled.
        leso::EtaSlopeEstimator plain(unfiltered());
        SizeFilter again{0.25};
        double low_eta = 0.0, low_width = 0.0;
        for (int k = 0; k < 111; ++k) {
            const double tau = k * (1.0 / 30.0), t = 20.0 + k * (1.0 / 30.0);
            const double R = 70.0 - 10.0 * tau - 1.5 * tau * tau;
            double w = W * FX / R, h = 1.35 * W * FX / R;
            again.apply(w, h);
            plain.update(w, h, t);
            if (k >= 30 && k <= 110 && plain.initialized()) {
                low_eta = std::max(low_eta, 1.0 - plain.measured() * R / (10.0 + 3.0 * tau));
                low_width = std::max(low_width, 1.0 - plain.widthAt(t) * R / (W * FX));
            }
        }
        check(low_eta > 0.06, "without the undo the expansion is more than 6% low somewhere in 58-13 m");
        check(low_width > 0.06, "without the undo the size is more than 6% low somewhere in 58-13 m");
        std::printf("  [info] the same sizes, size_tau 0: expansion up to %.1f%% low, size up to %.1f%% low\n",
                    100 * low_eta, 100 * low_width);
    }

    // Output of: python3 test/leso_eta_slope_reference.py   (the reference with the gate on, size_tau = 0,
    //   on referenceSequence(): the +40 % box of frame 60 is gated)
    //   frame, frames in the fit, eta at the newest frame, window, frames gated so far, width at t + .09
    struct GoldenGate { int k, nfit; double meas, window, gated, width; };
    const GoldenGate GOLDEN_GATE[] = {
        {59, 36, 0.3461577838, 1.1700974344, 0, 32.1681737355},
        {60, 34, 0.3486877897, 1.1555424109, 1, 32.5665174624},
        {61, 34, 0.3584754057, 1.1555424109, 1, 33.0223944627},
        {62, 33, 0.3648289187, 1.1158366617, 1, 32.9736776031},
        {63, 32, 0.3703234969, 1.0964043130, 1, 33.9288174490},
        {79, 24, 0.5071049110, 0.8089252905, 1, 42.7783814588},
        {87, 24, 0.5071049110, 0.8089252905, 1, 50.3017435044},
        {88, 24, 0.5071049110, 0.8089252905, 1, 52.2339272944},
    };

    // The sequence of the Python reference's mark table: as referenceSequence() without the spike and without
    // the gap, the tracker re-initialising its box on frame `at` (x step from there on).
    std::vector<Frame> markSequence(double step = 1.08, int at = 30)
    {
        std::vector<Frame> f;
        for (int k = 0; k < 140; ++k) {
            const double tau = k * (1.0 / 30.0), t = 20.0 + k * (1.0 / 30.0);
            const double R = 70.0 - 10.0 * tau - 1.5 * tau * tau;
            double w = std::floor(W * FX / R * (1.0 + 0.03 * lcg(k + 1)) * 1000.0 + 0.5) / 1000.0;
            double h = std::floor(1.35 * W * FX / R * (1.0 + 0.03 * lcg(k + 17)) * 1000.0 + 0.5) / 1000.0;
            if (k >= at) {
                w = std::floor(w * step * 1000.0 + 0.5) / 1000.0;
                h = std::floor(h * step * 1000.0 + 0.5) / 1000.0;
            }
            f.push_back({k, t, w, h, R});
        }
        return f;
    }

    // Output of: python3 test/leso_eta_slope_reference.py (the reference with the gate on, size_tau = 0,
    //   on mark_sequence(): the tracker re-initialises its box on frame 30, +8 % from there, and marks that frame)
    //   frame, frames in the fit, eta at the newest frame, window, frames gated so far, level steps removed so far,
    //   marked boxes skipped so far, width at t + .09
    struct GoldenMark { int k, nfit; double meas, window, gated, reanchored, reinit, width; };
    const GoldenMark GOLDEN_MARK[] = {
        {29, 30, 0.2053952687, 0.9666666667, 0, 0, 0, 23.6970536430},
        {30, 30, 0.2053952687, 0.9666666667, 0, 0, 1, 23.8635124822},
        {31, 30, 0.2053952687, 0.9666666667, 0, 0, 1, 24.0323264293},
        {35, 30, 0.2053952687, 0.9666666667, 0, 0, 1, 24.7321620290},
        {40, 30, 0.2053952687, 0.9666666667, 0, 0, 1, 25.6664394543},
        {41, 30, 0.2053952687, 0.9666666667, 0, 0, 1, 25.8618297618},
        {42, 30, 0.2053952687, 0.9666666667, 0, 0, 1, 28.1524135287},
        {43, 30, 0.2053952687, 0.9666666667, 0, 0, 1, 28.8503146313},
        {47, 30, 0.2053952687, 0.9666666667, 0, 0, 1, 30.0005779085},
        {48, 7, 0.1786246644, 1.5000000000, 0, 0, 1, 29.7817784156},
        {49, 8, 0.3330184714, 1.5000000000, 0, 0, 1, 30.9836309269},
        {55, 14, 0.3496004648, 1.3346625975, 0, 0, 1, 33.1366117379},
        {60, 19, 0.3188553198, 1.2864912238, 0, 0, 1, 34.5659379890},
        {79, 18, 0.4808008150, 0.7966750341, 0, 0, 1, 46.0862474814},
    };

    // The tracker's mark on a level step the gate alone does not catch (3 px of a 23-px box is 13 %, the step
    // 8 %): the settling time is skipped from the marked frame on - twelve frames, none of them gated -, the
    // last fit is carried, and the fit restarts on seven settled frames; without the mark the step is fitted.
    // The approach's range runs through zero at frame 128: the runs stop at frame 100.
    void testGoldenMark()
    {
        leso::EtaSlopeConfig cfg = unfiltered();
        cfg.gate_frames = 12;
        leso::EtaSlopeEstimator e(cfg), unmarked(cfg), markOnly(cfg);
        // what an estimate did against the truth: over the settling time and up to the first new fit
        // (frames 31-47), and over the restart's first fits (48-60)
        double carried[3] = {0.0, 0.0, 0.0}, restart[3] = {0.0, 0.0, 0.0};
        // the carried value as the stack carries it, with the closing speed's own growth (10 + 3 tau: u = 3 / Vc)
        auto judge = [&](int which, const Frame& f, double eta) {
            const double err = std::abs(eta * f.R / (10.0 + 3.0 * (f.k / 30.0)) - 1.0);
            if (f.k >= 31 && f.k <= 47)
                carried[which] = std::max(carried[which], err);
            if (f.k >= 48 && f.k <= 60)
                restart[which] = std::max(restart[which], err);
        };
        size_t g = 0;
        for (const Frame& f : markSequence()) {
            if (f.k > 100)
                break;
            e.update(f.w, f.h, f.t, f.k == 30);
            unmarked.update(f.w, f.h, f.t);
            if (g < std::size(GOLDEN_MARK) && GOLDEN_MARK[g].k == f.k) {
                near(e.measured(), GOLDEN_MARK[g].meas, 1e-8, "marked: expansion at the newest frame");
                near(e.window(), GOLDEN_MARK[g].window, 1e-8, "marked: window");
                check(e.fitFrames() == GOLDEN_MARK[g].nfit, "marked: frames in the fit");
                check(e.gatedFrames() == GOLDEN_MARK[g].gated, "marked: frames gated so far");
                check(e.reanchors() == GOLDEN_MARK[g].reanchored, "marked: level steps removed so far");
                check(e.reinits() == GOLDEN_MARK[g].reinit, "marked: marked boxes skipped so far");
                near(e.widthAt(f.t + 0.09), GOLDEN_MARK[g].width, 1e-8, "marked: width carried to +0.09 s");
                ++g;
            }
            const double u = 3.0 / (10.0 + 3.0 * (f.k / 30.0));
            judge(0, f, e.eta(f.t, u));
            judge(1, f, unmarked.eta(f.t, u));
        }
        // the same frames without the step, frame 30 marked all the same: one carried settling time, nothing else
        for (const Frame& f : markSequence(1.0)) {
            if (f.k > 100)
                break;
            markOnly.update(f.w, f.h, f.t, f.k == 30);
            judge(2, f, markOnly.eta(f.t, 3.0 / (10.0 + 3.0 * (f.k / 30.0))));
        }
        check(g == std::size(GOLDEN_MARK), "marked: every golden frame was reached");
        char msg[260];
        std::snprintf(msg, sizeof msg, "the mark skips the settling time of a step the gate does not catch: within 15 %% of the truth over frames 31-47 (%.1f %%), within 50 %% over the restart's first fits (%.1f %%); skipped %d, gated %d, level steps removed %d",
                      100 * carried[0], 100 * restart[0], e.reinits(), e.gatedFrames(), e.reanchors());
        check(e.reinits() == 1 && e.gatedFrames() == 0 && e.reanchors() == 0 && carried[0] < 0.15 && restart[0] < 0.50, msg);
        std::snprintf(msg, sizeof msg, "without the mark the 8 %% step passes the gate and is fitted: off by %.0f %% over frames 31-47 and %.0f %% after, against %.1f %% and %.1f %% with it (skipped %d, gated %d)",
                      100 * carried[1], 100 * restart[1], 100 * carried[0], 100 * restart[0], unmarked.reinits(), unmarked.gatedFrames());
        check(unmarked.reinits() == 0 && unmarked.gatedFrames() == 0 && carried[1] > carried[0] + 0.3, msg);
        std::snprintf(msg, sizeof msg, "a mark without a step costs the carried settling time and the restart: within 15 %% of the truth over frames 31-47 (%.1f %%), within 50 %% over the restart (%.1f %%; skipped %d)",
                      100 * carried[2], 100 * restart[2], markOnly.reinits());
        check(markOnly.reinits() == 1 && carried[2] < 0.15 && restart[2] < 0.50, msg);
        std::printf("  [info] the tracker's mark (3 %% noise on width and height): worst error over frames 31-47 %.1f %% with the mark, %.0f %% without, %.1f %% with a mark but no step; over the restart's first fits %.1f %% / %.0f %% / %.1f %%\n",
                    100 * carried[0], 100 * carried[1], 100 * carried[2], 100 * restart[0], 100 * restart[1], 100 * restart[2]);
    }

    // The raw sequence with the gate on (nothing to undo): the +40 % box of frame 60 never enters
    // a fit, and the width the estimator carries (widthAt; a test-only carry) is not its width.
    void testGoldenGate()
    {
        leso::EtaSlopeConfig cfg = unfiltered();
        cfg.gate_frames = 12;
        leso::EtaSlopeEstimator e(cfg);
        const auto frames = referenceSequence();
        size_t g = 0;
        double previousWidth = 0.0;
        for (const Frame& f : frames) {
            e.update(f.w, f.h, f.t);
            if (g < std::size(GOLDEN_GATE) && GOLDEN_GATE[g].k == f.k) {
                near(e.measured(), GOLDEN_GATE[g].meas, 1e-8, "gated: expansion at the newest frame");
                near(e.window(), GOLDEN_GATE[g].window, 1e-8, "gated: window");
                check(e.fitFrames() == GOLDEN_GATE[g].nfit, "gated: frames in the fit");
                check(e.gatedFrames() == GOLDEN_GATE[g].gated, "gated: frames gated so far");
                check(e.reinits() == 0, "gated: gate skips never count as tracker reinits");
                near(e.widthAt(f.t + 0.09), GOLDEN_GATE[g].width, 1e-8, "gated: width carried to +0.09 s");
                if (f.k == 60)
                    check(e.widthAt(f.t) > previousWidth && e.widthAt(f.t) < 1.2 * previousWidth,
                          "a gated frame's width is not held: the width grew on from the frame before");
                if (f.k == 88)
                    check(e.reanchors() == 0, "one gated frame is not a level step");
                ++g;
            }
            previousWidth = e.widthAt(f.t);
        }
        check(g == std::size(GOLDEN_GATE), "every gated golden frame was reached");
    }

    // ---- 2. behaviour on synthetic approaches --------------------------------------------------
    void testAccuracyAgainstTheKalmanFilter()
    {
        // Constant closing at 20 m/s with 2% white noise on the width and the height, R from 60
        // to 5 m, frames at 30 Hz; the estimate is read 90 ms after each frame's stamp (the box
        // latency), like the node reads it, and compared with the truth at that time. The
        // EtaFilter runs with the acceptance profile's noise model (3 px, 15%, q 0.01) and is
        // read where it stands, at the stamp of its last frame.
        int seeds_ok = 0;
        for (int seed = 1; seed <= 5; ++seed) {
            unsigned state = 12345u * static_cast<unsigned>(seed);
            auto noise = [&state]() { state = state * 1664525u + 1013904223u; return state / 4294967296.0 - 0.5; };
            leso::EtaSlopeEstimator slope(unfiltered());
            leso::EtaConfig kc;
            kc.sigma_px = 3.0; kc.sigma_frac = 0.15; kc.q_eta = 0.01;
            leso::EtaFilter kalman(kc);
            std::vector<double> es, ek;
            for (int k = 0; k < 165; ++k) {
                const double t = 30.0 + k * (1.0 / 30.0), R = 60.0 - 20.0 * (k / 30.0);
                const double w = W * FX / R * (1.0 + 0.04 * noise()), h = 1.35 * W * FX / R * (1.0 + 0.04 * noise());
                slope.update(w, h, t);
                kalman.update(w, FX, t);
                if (R < 40.0 && R > 8.0) {
                    es.push_back(slope.eta(t + 0.09) * (R - 1.8) / 20.0 - 1.0);   // truth 90 ms on
                    ek.push_back(kalman.eta() * R / 20.0 - 1.0);
                }
            }
            std::sort(es.begin(), es.end());
            std::sort(ek.begin(), ek.end());
            const double ms = es[es.size() / 2], mk = ek[ek.size() / 2];
            const double lo = es[es.size() / 20], hi = es[es.size() * 19 / 20];
            const bool ok = std::abs(ms) < 0.06 && lo > -0.15 && hi < 0.15;
            seeds_ok += ok;
            if (seed == 1)
                std::printf("  [info] relative eta error from 40 to 8 m (5 seeds): slope median %+.1f%% (5-95%%: %+.1f..%+.1f%%), EtaFilter median %+.1f%%\n",
                            100 * ms, 100 * lo, 100 * hi, 100 * mk);
            check(std::abs(ms) < 0.10, "slope estimator: median error within 10%");
            check(lo > -0.22 && hi < 0.22, "slope estimator: 5-95% within +-22%");
        }
        check(seeds_ok >= 4, "slope estimator: median within 6% and 5-95% within +-15% on at least 4 of 5 seeds");
    }

    void testNoiseFreeClosing()
    {
        // R = 70 - 10 tau: eta = 10 / R. No noise: the parabola of ln(size) reproduces it closely.
        leso::EtaSlopeEstimator e(unfiltered());
        double worst = 0.0;
        for (int k = 0; k < 180; ++k) {
            const double tau = k * (1.0 / 30.0), t = 40.0 + k * (1.0 / 30.0), R = 70.0 - 10.0 * tau;
            e.update(W * FX / R, 1.35 * W * FX / R, t);
            if (R < 60.0 && R > 8.0 && e.initialized())
                worst = std::max(worst, std::abs(e.measured() * R / 10.0 - 1.0));
            // the width carried over 90 ms with the fitted expansion is the width 90 ms on:
            // s(t) = s / (1 - eta dt) is exact for a constant closing speed
            if (R < 60.0 && R > 8.0 && e.initialized())
                near(e.widthAt(t + 0.09), W * FX / (R - 0.9), 0.01, "carried width = width 90 ms later");
        }
        check(worst < 0.03, "noise-free: the fitted expansion is within 3% from 60 to 8 m");
    }

    void testOutlierRejection()
    {
        // A detector re-initialisation: one box 40% too large, seen by the robust pass alone
        // (the gate is off in these tests). With the rejection on the first fit is pulled by the
        // spike and the rejection then drops it; without it the estimate takes the spike. The
        // truth at that frame is 16 / 44 = 0.364.
        const auto frames = referenceSequence();
        double with = 0.0, without = 0.0;
        for (int pass = 0; pass < 2; ++pass) {
            leso::EtaSlopeConfig cfg = unfiltered();
            cfg.reject_sigma = pass == 0 ? 3.0 : 0.0;
            leso::EtaSlopeEstimator e(cfg);
            for (const Frame& f : frames) {
                e.update(f.w, f.h, f.t);
                if (f.k == 60)
                    (pass == 0 ? with : without) = e.measured();
            }
        }
        check(std::abs(with * 44.0 / 16.0 - 1.0) < 0.03, "with rejection: eta at the spike frame within 3% of the truth");
        check(without > with + 0.01, "without rejection the spike raises the estimate");
        std::printf("  [info] +40%% box on one frame: eta %.4f with rejection, %.4f without (true 0.3636)\n", with, without);
    }

    void testGapAndCarry()
    {
        leso::EtaSlopeEstimator e(unfiltered());
        for (int k = 0; k < 30; ++k)
            e.update(W * FX / (60.0 - k * 0.3), W * FX / (60.0 - k * 0.3), 50.0 + k * (1.0 / 30.0));
        const double t1 = e.lastStamp();
        near(e.eta(t1), e.measured(), 1e-12, "no carry at the frame's stamp");
        near(e.eta(t1 - 1.0), e.measured(), 1e-12, "before the frame's stamp: the stamp's value");
        near(e.widthAt(t1), 1.0 * W * FX / (60.0 - 29 * 0.3), 1e-9, "width at the stamp: the newest width");
        check(e.eta(t1 + 0.5) > e.measured(), "carried forward: eta grows");
        near(e.eta(t1 + 0.5), e.eta(t1 + 5.0), 1e-12, "the carry stops at carry_max (0.5 s)");
        near(e.widthAt(t1 + 0.5), e.widthAt(t1 + 5.0), 1e-12, "the width carry stops there too");
        // The closed form is the solution of d eta/dt = eta^2 + u eta: integrate the same ODE
        // (RK4, 2000 steps) from the fitted value and compare.
        int compared = 0;
        for (double e0 : {0.3, 1.2, 3.0})
            for (double u : {-0.8, 0.0, 0.25, 1.5}) {
                leso::EtaSlopeConfig cfg = unfiltered();
                cfg.window_min = 0.05; cfg.window_max = 0.05; cfg.window_gain = 1.0;
                leso::EtaSlopeEstimator s(cfg);
                const int n = 10; const double dtf = 0.01, te = 200.0 + (n - 1) * dtf;
                for (int k = 0; k < n; ++k) {                      // constant closing: s(t) = s0 / (1 - e0 (t - te))
                    const double t = 200.0 + k * dtf;
                    const double size = 40.0 / std::max(1.0 - e0 * (t - te), 0.05);
                    s.update(size, size, t);
                }
                const double dt = 0.2;
                double x = s.measured(); const double h = dt / 2000.0;
                for (int i = 0; i < 2000; ++i) {
                    const auto f = [&](double y) { return y * y + u * y; };
                    const double k1 = f(x), k2 = f(x + 0.5 * h * k1), k3 = f(x + 0.5 * h * k2), k4 = f(x + h * k3);
                    x += h / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4);
                }
                near(s.eta(te + dt, u), x, 1e-6, "closed-form carry = integrated d eta/dt = eta^2 + u eta");
                ++compared;
            }
        check(compared == 12, "the carry was compared on all 12 cases");
    }

    void testClampsStartUpResetAndRing()
    {
        leso::EtaSlopeEstimator e(unfiltered());
        check(!e.initialized() && !e.hasFrames(), "fresh estimator: no frames, no fit");
        check(e.widthAt(10.0) == 0.0, "no frames: width 0");
        for (int k = 0; k < 8; ++k)                               // 0.27 s: less than window_min
            e.update(30.0, 40.0, 10.0 + k * (1.0 / 30.0));
        check(e.hasFrames() && !e.initialized(), "frames, but no fit before a full short window");
        e.update(31.0, 41.0, 9.0);                                // stamped before the newest: ignored
        near(e.lastStamp(), 10.0 + 7.0 / 30.0, 1e-12, "a frame stamped earlier than the newest is ignored");
        for (int k = 8; k < 60; ++k)                               // shrinking target: slope < 0
            e.update(60.0 - k, 80.0 - k, 10.0 + k * (1.0 / 30.0));
        check(e.initialized() && e.measured() == 0.0, "a shrinking box gives eta 0, never negative");
        near(e.eta(e.lastStamp() + 1.0), 0.0, 1e-12, "eta 0 stays 0");
        for (int k = 0; k < 4000; ++k)                             // 10 s at 400 Hz through the 160-frame ring
            e.update(20.0 * std::exp(0.4 * (k % 400) / 400.0), 20.0 * std::exp(0.4 * (k % 400) / 400.0), 100.0 + k * 0.0025);
        check(e.initialized() && e.fitFrames() <= 160 && e.fitFrames() >= 5, "long stream through the ring: fits keep working");
        check(e.measured() <= 20.0, "eta never above eta_max");
        e.reset();
        check(!e.initialized() && !e.hasFrames() && e.fitFrames() == 0 && e.window() == 0.0, "reset clears everything");
        e.update(std::nan(""), 10.0, 1.0);
        check(!e.hasFrames(), "a non-finite size is ignored");
        e.update(10.0, 10.0, std::nan(""));
        check(!e.hasFrames(), "a non-finite stamp is ignored");
    }

    // ---- 3. the gate on box-size steps, and the limits of the undo ------------------------------
    // Exact 1/R sizes through the tracker's filter (lr 0.25), constant closing at 20 m/s (true
    // eta = 20 / R), one change of the published box at range atR: a level that stays (`step`,
    // multiplied into every later frame) or a single frame (`spike`). Reads the expansion at
    // every frame's stamp down to 6 m; `worst` is the largest error from the fifth frame after
    // the change on.
    struct GateRun { double worst; int gated, reanchored; };
    auto gatedApproach = [](double atR, double factor, bool level, bool gate) {
        leso::EtaSlopeConfig cfg;                        // the defaults: size_tau 0.10, gate on
        cfg.gate_frames = gate ? 12 : 0;
        leso::EtaSlopeEstimator e(cfg);
        SizeFilter filter{0.25};
        GateRun run{0.0, 0, 0};
        int since = -1;                                  // frames since the change, -1 before it
        for (int k = 0; k * (1.0 / 30.0) * 20.0 < 64.0; ++k) {
            const double tau = k * (1.0 / 30.0), t = 20.0 + k * (1.0 / 30.0), R = 70.0 - 20.0 * tau;
            double w = W * FX / R, h = 1.35 * W * FX / R;
            filter.apply(w, h);
            if (level ? (R < atR) : (R < atR && since < 0)) {
                w *= factor; h *= factor;
                if (since < 0) since = 0;
            }
            e.update(w, h, t);
            if (since >= 0) {
                if (since >= 5)
                    run.worst = std::max(run.worst, std::abs(e.measured() * R / 20.0 - 1.0));
                ++since;
            }
        }
        run.gated = e.gatedFrames(); run.reanchored = e.reanchors();
        return run;
    };

    void testGate()
    {
        // a level step: gated, then removed - the expansion never moves
        const GateRun stepOn = gatedApproach(14.0, 1.12, true, true);
        const GateRun stepOff = gatedApproach(14.0, 1.12, true, false);
        check(stepOn.reanchored == 1, "level step: gated, then re-anchored once");
        check(stepOn.worst < 0.04, "level step with the gate: the expansion stays within 4 % of the truth");
        check(stepOff.worst > 0.10, "level step without the gate: the expansion is off by more than 10 %");
        // a single frame 40 % off: gated, not a level step
        const GateRun spikeOn = gatedApproach(30.0, 1.40, false, true);
        const GateRun spikeOff = gatedApproach(30.0, 1.40, false, false);
        check(spikeOn.gated == 1 && spikeOn.reanchored == 0, "one frame off: gated once, no re-anchor");
        check(spikeOn.worst < 0.04, "one frame off with the gate: the expansion stays within 4 % of the truth");
        check(spikeOff.worst < 0.06, "one frame off, the robust pass alone (no gate): within 6 % at this range");
        std::printf("  [info] box at 14 m x1.12 from then on: worst eta error %.1f%% (gate) against %.1f%%; one frame x1.4 at 30 m: %.1f%% against %.1f%%\n",
                    100 * stepOn.worst, 100 * stepOff.worst, 100 * spikeOn.worst, 100 * spikeOff.worst);
        // a small box grows in 1 px steps: that is growth, not a level step
        leso::EtaSlopeConfig raw;
        raw.size_tau = 0.0;                              // integer sizes straight from a detector: no filter to undo
        leso::EtaSlopeEstimator small(raw);
        for (int k = 0; k < 90; ++k) {
            const double t = 60.0 + k * (1.0 / 30.0), R = 70.0 - 20.0 * k / 30.0;      // 20 -> 13 px wide
            small.update(std::floor(W * FX / R), std::floor(1.35 * W * FX / R), t);
        }
        const double Rlast = 70.0 - 20.0 * 89 / 30.0;
        check(small.gatedFrames() == 0 && small.reanchors() == 0, "integer sizes of a small box: the gate does not fire");
        check(std::abs(small.measured() * Rlast / 20.0 - 1.0) < 0.08, "integer sizes: the expansion is still within 8 % of the truth");
        std::printf("  [info] integer sizes, 20 -> 13 px: eta / true %.3f, gated %d\n", small.measured() * Rlast / 20.0, small.gatedFrames());
    }

    void testUndoLimits()
    {
        // exact exponential growth of rate s: the fit returns s; the undo maps it (it assumes the
        // tracker's filter, so an unfiltered exponential comes out high: that is the model)
        auto etaOf = [](double s) {
            leso::EtaSlopeEstimator e;                   // the defaults
            for (int k = 0; k < 40; ++k)
                e.update(20.0 * std::exp(s * k / 30.0), 20.0 * std::exp(s * k / 30.0), 10.0 + k / 30.0);
            near(e.rawSlope(), s, 1e-6, "an exponential has its rate fitted exactly");
            return e.measured();
        };
        // the two roots of the undo meet at s* = 3.85 (eta 7.0 there), steeply: d eta / d s ~ 10 around it
        const double below = etaOf(3.80), atLimit = etaOf(3.85), above = etaOf(3.90), far = etaOf(10.0);
        check(below > 6.4 && below < 7.2 && atLimit > 6.9 && atLimit < 7.6 && above > 7.3 && above < 8.1,
              "undo: through the meeting point of its roots (6.8, 7.2, 7.7 at s = 3.80, 3.85, 3.90)");
        check(above > atLimit && atLimit > below && above - below < 1.3, "undo: steep but continuous where its roots meet");
        std::printf("  [info] undo of an unfiltered exponential: s 3.80 -> eta %.3f, 3.85 -> %.3f, 3.90 -> %.3f, 10 -> %.2f\n", below, atLimit, above, far);
        check(far > 14.0 && far < 18.0, "undo: beyond the roots' limit the estimate saturates (sqrt(K s) = 16 at s = 10), not 2 s");
        check(etaOf(100.0) == 20.0, "undo: still clamped at eta_max");
        // the ownship term: a u that would leave no root keeps the estimate small, not eta_max
        leso::EtaSlopeEstimator slow;
        for (int k = 0; k < 40; ++k)
            slow.update(100.0 * std::exp(0.02 * k / 30.0), 100.0 * std::exp(0.02 * k / 30.0), 30.0 + k / 30.0);
        const double t1 = slow.lastStamp();
        check(std::abs(slow.measured() - 0.02) < 1e-3, "slow growth: the expansion is its rate");
        check(std::isfinite(slow.eta(t1, 50.0)) && slow.eta(t1, 50.0) < 1.0 && slow.eta(t1, 1e9) < 1.0,
              "an ownship term beyond the model: finite and small, not eta_max");
        near(slow.eta(t1, std::nan("")), slow.eta(t1, 0.0), 1e-12, "a NaN ownship term reads as 0");
        near(slow.widthAt(t1 + 0.09, std::nan("")), slow.widthAt(t1 + 0.09, 0.0), 1e-12, "width: a NaN ownship term reads as 0");
        near(slow.widthAt(t1 + 0.09, std::numeric_limits<double>::infinity()), slow.widthAt(t1 + 0.09, 0.0), 1e-12,
             "width: an infinite ownship term reads as 0");
        check(std::isfinite(slow.widthAt(t1 + 0.09, 1e300)) && slow.widthAt(t1 + 0.09, 1e300) < 1.1 * slow.widthAt(t1 + 0.09, 0.0),
              "width: an ownship term beyond the model keeps the carried width within 10 %");
        // the width carry is bounded: 1 / (1 - eta dt) up to eta dt = 0.75, 4x at most
        leso::EtaSlopeEstimator fast;
        for (int k = 0; k < 40; ++k)
            fast.update(200.0 * std::exp(5.0 * k / 30.0), 200.0 * std::exp(5.0 * k / 30.0), 50.0 + k / 30.0);
        const double t2 = fast.lastStamp(), at = fast.widthAt(t2);
        check(fast.measured() > 7.0 && fast.measured() < 12.0, "fast growth: the expansion is up");
        near(fast.widthAt(t2 + 0.3) / at, 4.0, 1e-12, "width carry: at most 4x (eta dt capped at 0.75)");
        near(fast.widthAt(t2 + 0.5) / at, 4.0, 1e-12, "width carry: still 4x at carry_max");
        // a box shrinking fast: its slope only, and the size held to at least half the published one
        auto levelOf = [](double s, int frames) {
            leso::EtaSlopeEstimator e;
            for (int k = 0; k < frames; ++k)
                e.update(1.0e6 * std::exp(s * k / 30.0), 1.0e6 * std::exp(s * k / 30.0), 70.0 + k / 30.0);
            const double w = 1.0e6 * std::exp(s * (frames - 1) / 30.0);
            return e.measured() == 0.0 ? e.widthAt(e.lastStamp()) / w : -1.0;
        };
        near(levelOf(-2.0, 30), 1.0 + 3.0 * (1.0 - std::exp(2.0 / 30.0)), 1e-9, "shrinking 2 /s: size over published = 1 + (tau / D) (1 - e^{-s D})");
        near(levelOf(-6.0, 30), 0.5, 1e-12, "shrinking 6 /s: the level is held at 1 / 2");
        near(levelOf(-20.0, 15), 0.5, 1e-12, "shrinking 20 /s: the level is held at 1 / 2, not collapsed");
    }

    // ---- 4. through LesoStack: the scale-free range and b0 = 1 / R_sf ---------------------------
    void testStackSources()
    {
        // Frames at 30 Hz, one control step per frame 90 ms after its stamp, noise-free closing
        // at 20 m/s (the target does not move radially): b0 x the true range (90 ms on) is 1 at
        // 15 m; with the tracker's size filter undone it is back at the truth too.
        auto run = [](double size_tau, bool filtered, double window, double* eta_ratio, double* range_ratio) {
            leso::LesoParams p;
            p.quarantine_s = 0.0; p.wo = 8.0; p.N = 5.0; p.N_low = 4.0; p.x2_ctrl_tau = 0.08; p.x2_deadband = 0.004; p.a_lat_max = 14.0;
            p.eta_size_tau = size_tau;
            p.range_window_s = window;
            leso::LesoStack st(p);
            SizeFilter filter{0.25};
            const double fx = 1057.0;
            for (int k = 0; k < 150; ++k) {
                const double t = 300.0 + k * (1.0 / 30.0), tau = k * (1.0 / 30.0);
                const double R = 60.0 - 20.0 * tau;
                double w = W * fx / R, h = 1.35 * W * fx / R;
                if (filtered)
                    filter.apply(w, h);
                st.visionUpdate(0.2, 0.1, w, fx, t, t, h);
                const auto out = st.step(t + 0.09, 0.01, Eigen::Vector3d::Zero(), 20.0, 20.0);
                if (out.valid && R < 15.0) {                        // first frame past 15 m: the truth is 90 ms on
                    *eta_ratio = out.eta / (20.0 / (R - 1.8));
                    *range_ratio = out.b0 * (R - 1.8);
                    return out.b0 * (R - 1.8);
                }
            }
            return 0.0;
        };
        double er = 0, rr = 0;
        const double exact = run(0.0, false, 0.6, &er, &rr);
        const double raw = run(0.0, false, 0.0, &er, &rr);
        // (the parabola is fitted to a function with a third derivative: a few per cent at
        // 15 m, as the carried width had)
        check(std::abs(exact - 1.0) < 0.05 && exact > 0.0 && std::abs(exact - raw) < 0.02,
              "scale-free range, noise-free closing: 1/R_sf x true R within 5 % at 15 m (smoothed), within 2 % of the raw quotient");
        check(std::abs(raw - 1.0) < 0.05 && raw > 0.0, "scale-free range, noise-free closing: the raw quotient within 5 %");
        std::printf("  [info] 1/R_sf x true R at 15 m, noise-free closing: smoothed %.3f, raw %.3f\n", exact, raw);
        const auto undone = std::pair<double, double>(run(0.10, true, 0.6, &er, &rr), er);
        double er2 = 0, rr2 = 0;
        const double plain = run(0.0, true, 0.6, &er2, &rr2);
        check(std::abs(undone.first - 1.0) < 0.02 && std::abs(undone.second - 1.0) < 0.03,
              "node defaults on tracker-filtered sizes at 15 m: 1/R_sf within 2 %, expansion within 3 %");
        check(plain < 0.95 && er2 < 0.95 && plain > 0.75 && er2 > 0.75,
              "the same sizes with the undo off: 1/R_sf and the expansion 5-25 % low");
        std::printf("  [info] node defaults on tracker-filtered sizes at 15 m: 1/R_sf x R %.3f, eta / true %.3f; undo off: %.3f, %.3f\n",
                    undone.first, undone.second, plain, er2);
        const double fx = 1057.0;

        // before the first fit: no range, b0 = 0 (the ownship lateral acceleration is x3's for those frames)
        {
            leso::LesoParams p;
            p.quarantine_s = 0.0;
            leso::LesoStack st(p);
            st.visionUpdate(0.2, 0.1, W * fx / 60.0, fx, 100.0, 100.0);
            const leso::LesoOutput out = st.step(100.0, 0.01, Eigen::Vector3d::Zero(), 20.0, 20.0);
            check(out.valid && !out.range_valid && !out.range_measured && out.range_sf == 0.0 &&
                  out.b0 == 0.0 && out.t_go == 0.0 && st.rangeSf() == 0.0 && !st.rangeValid(),
                  "before the first fit: no scale-free range, b0 = 0, no time-to-go");
        }
        // b0 is exactly 1 / R_sf within the clamps; a closing speed under the floor or not finite
        // measures nothing: the range is carried on at the ownship closing speed, everything finite
        {
            leso::LesoParams p;
            p.quarantine_s = 0.0; p.eta_size_tau = 0.0; p.range_window_s = 0.0;    // the raw quotient: an exact dead-reckoning
            leso::LesoStack st(p);
            for (int k = 0; k < 60; ++k)
                st.visionUpdate(0.2, 0.1, W * fx / (60.0 - 20.0 * k / 30.0), fx, 500.0 + k / 30.0, 500.0 + k / 30.0),
                    st.step(500.0 + k / 30.0, 1.0 / 30.0, Eigen::Vector3d::Zero(), 20.0, 20.0);
            const leso::LesoOutput finite = st.step(501.99, 0.01, Eigen::Vector3d::Zero(), 20.0, 20.0);
            check(finite.valid && finite.range_valid && finite.range_measured && finite.range_sf > 5.0,
                  "after 2 s of frames at 20 m/s: the scale-free range is valid and measured");
            check(finite.b0 == std::clamp(1.0 / std::max(finite.range_sf, 1e-3), 0.005, 2.0) && finite.b0 > 0.0,
                  "b0 is 1 / R_sf within the clamps");
            check(std::abs(finite.t_go * finite.eta - 1.0) < 1e-12, "t_go is 1 / eta");
            const leso::LesoOutput slow = st.step(502.00, 0.01, Eigen::Vector3d::Zero(), 20.0, 2.0);
            check(!slow.range_measured && slow.range_valid && std::abs(slow.range_sf - (finite.range_sf - 0.02)) < 1e-12 &&
                  std::abs(slow.b0 - 1.0 / (finite.range_sf - 0.02)) < 1e-12,
                  "a closing speed under the floor: nothing measured, the range carried on at 2 m/s");
            const leso::LesoOutput nanSpeed = st.step(502.01, 0.01, Eigen::Vector3d::Zero(), 20.0, std::nan(""));
            const leso::LesoOutput infSpeed = st.step(502.02, 0.01, Eigen::Vector3d::Zero(), 20.0, std::numeric_limits<double>::infinity());
            check(std::isfinite(nanSpeed.b0) && std::isfinite(infSpeed.b0) && std::isfinite(nanSpeed.range_sf) && std::isfinite(infSpeed.range_sf) &&
                  nanSpeed.range_sf == slow.range_sf && infSpeed.range_sf == slow.range_sf && !nanSpeed.range_measured,
                  "a closing speed that is not finite: the range holds, b0 and the range stay finite");
            // a long fit gap: the range is dead-reckoned to zero and stops there
            leso::LesoOutput last;
            for (int k = 0; k < 400; ++k)
                last = st.step(502.03 + k * 0.01, 0.01, Eigen::Vector3d::Zero(), 20.0, 20.0);
            check(last.range_valid && !last.range_measured && last.range_sf == 0.0 && last.b0 == 2.0,
                  "a fit gone stale: the range is carried on at the ownship closing speed, down to 0 (b0 at its clamp)");
        }
        // a reset drops the range with everything else: a second engagement starts without one,
        // whatever the first measured, and the carried quotient is gone too
        {
            leso::LesoParams p;
            p.quarantine_s = 0.0; p.eta_size_tau = 0.0;
            leso::LesoStack st(p);
            for (int k = 0; k < 60; ++k)
                st.visionUpdate(0.2, 0.1, W * fx / (60.0 - 20.0 * k / 30.0), fx, 300.0 + k / 30.0, 300.0 + k / 30.0),
                    st.step(300.0 + k / 30.0, 1.0 / 30.0, Eigen::Vector3d::Zero(), 20.0, 20.0);
            check(st.rangeValid(), "before the reset: a range");
            st.reset(400.0, false);
            const leso::LesoOutput after = st.step(400.0, 1.0 / 30.0, Eigen::Vector3d::Zero(), 20.0, 20.0);
            check(!after.range_valid && !after.range_measured && after.range_sf == 0.0 && after.range_raw == 0.0 &&
                  !st.rangeValid() && !after.valid && after.b0 == 0.0,
                  "after a reset: no range, nothing measured, the quotient gone, the observer waiting for its first measurement");
        }
        // one outlier box (3x its size: a tracker re-fitting it, not expansion) leaves the range
        // where it would have been without it
        {
            auto run = [fx](bool glitch) {
                leso::LesoParams p;
                p.quarantine_s = 0.0; p.eta_size_tau = 0.0; p.range_window_s = 0.6;
                leso::LesoStack st(p);
                for (int k = 0; k < 75; ++k) {
                    const double t = 600.0 + k / 30.0, R = 60.0 - 20.0 * k / 30.0;
                    st.visionUpdate(0.2, 0.1, W * fx / R * (glitch && k == 70 ? 3.0 : 1.0), fx, t, t);
                    st.step(t, 1.0 / 30.0, Eigen::Vector3d::Zero(), 20.0, 20.0);
                }
                return st.step(602.5, 1.0 / 60.0, Eigen::Vector3d::Zero(), 20.0, 20.0);
            };
            const leso::LesoOutput clean = run(false), with = run(true);
            check(clean.range_valid && clean.range_measured && std::abs(clean.range_sf - 10.0) < 0.5 &&
                  std::abs(with.range_sf - clean.range_sf) < 0.02 && std::abs(with.b0 - clean.b0) < 1e-4 &&
                  with.eta_gate_frames == 1,
                  "a box 3x its size for one frame: gated, the scale-free range and b0 as without it");
        }
        // the launch quarantine: the expansion estimator is fed, but nothing is measured and no
        // range exists until the quarantine is over (the box growth lags the launch acceleration);
        // the observer is not touched either
        {
            leso::LesoParams p;
            p.quarantine_s = 2.5; p.eta_size_tau = 0.0;
            leso::LesoStack st(p);
            st.reset(100.0, true);
            double measured_at = -1.0, valid_at = -1.0, first_range = -1.0;
            bool leak = false;
            for (int k = 0; k < 300; ++k) {
                const double t = 100.0 + k / 30.0, tau = k / 30.0;
                const double vc = std::min(20.0, 4.0 * tau);             // reaches the 6 m/s floor at 1.5 s
                const double R = 70.0 - 2.0 * tau * tau;                 // the integral of the closing speed
                st.visionUpdate(0.2, 0.1, W * fx / R, fx, t, t);
                const leso::LesoOutput out = st.step(t + 0.002, 1.0 / 30.0, Eigen::Vector3d::Zero(), 20.0, vc);
                if (tau < 2.5 - 1e-9) {
                    check(!out.valid && out.lam_az == 0.2 && out.lam_el == 0.1, "quarantine: the observer is held; the measured sight line is given out");
                    leak = leak || out.range_valid || out.range_measured || out.range_sf != 0.0;
                }
                if (out.range_measured && measured_at < 0.0) { measured_at = tau; first_range = out.range_sf; }
                if (out.range_valid && valid_at < 0.0) valid_at = tau;
            }
            check(!leak, "quarantine: no range and nothing measured while the quarantine lasts");
            check(measured_at >= 2.49 && measured_at < 2.6 && valid_at == measured_at,
                  "quarantine: the range is first measured, and valid, once the quarantine is over");
            check(std::abs(first_range - 57.5) < 4.0,        // 57.5 m: the closing speed's integral, 2.5 s in
                  "quarantine: the first range is the closing speed over the expansion, at the true range");
            std::printf("  [info] launch quarantine (2.5 s): first measured range %.1f m at %.2f s (57.5 m true)\n", first_range, measured_at);
        }
        // the legacy configuration (the size Kalman filter's expansion) forms the range too: b0 and
        // eta are that filter's, never the width's
        {
            leso::LesoParams p;
            p.quarantine_s = 0.0;
            p.eta_size_tau = 0.0;
            p.eta_estimator = leso::LesoParams::EtaEstimator::Kalman;
            leso::LesoStack st(p);
            for (int k = 0; k < 60; ++k)
                st.visionUpdate(0.2, 0.1, W * fx / (60.0 - 20.0 * k / 30.0), fx, 400.0 + k * (1.0 / 30.0), 400.0 + k * (1.0 / 30.0)),
                    st.step(400.0 + k * (1.0 / 30.0), 1.0 / 30.0, Eigen::Vector3d::Zero(), 20.0, 20.0);
            const auto out = st.step(401.4, 0.01, Eigen::Vector3d::Zero(), 20.0, 20.0);
            check(out.valid && out.eta == out.eta_legacy && out.range_valid && out.b0 > 0.0,
                  "legacy settings: eta is the EtaFilter's, and the range is formed from it");
            check(out.b0 >= 0.005 && out.b0 <= 2.0 && out.b0 == std::clamp(1.0 / std::max(out.range_sf, 1e-3), 0.005, 2.0),
                  "legacy b0 is 1 / R_sf within the clamps");
        }
        // a box that shrinks (the target is passed: the expansion turns negative) measures nothing:
        // no time-to-go, the range carried on at the ownship closing speed
        {
            leso::LesoParams p;
            p.quarantine_s = 0.0; p.eta_size_tau = 0.0; p.range_window_s = 0.0;
            leso::LesoStack st(p);
            const double top = W * fx / (60.0 - 20.0 * 59 / 30.0);
            leso::LesoOutput out;
            for (int k = 0; k < 75; ++k) {
                const double t = 800.0 + k / 30.0;
                const double size = (k < 60) ? W * fx / (60.0 - 20.0 * k / 30.0) : top * (1.0 - 0.02 * (k - 59));
                st.visionUpdate(0.2, 0.1, size, fx, t, t);
                out = st.step(t, 1.0 / 30.0, Eigen::Vector3d::Zero(), 20.0, 20.0);
            }
            check(out.range_valid && !out.range_measured && out.eta <= 0.0 && out.t_go == 0.0 &&
                  std::isfinite(out.range_sf) && out.range_sf >= 0.0 && std::isfinite(out.b0),
                  "a shrinking box: the expansion is not positive, nothing measured, the range carried on");
        }
        // far beyond anything real (a quotient of 600 m): b0 stops at its lower clamp
        {
            leso::LesoParams p;
            p.quarantine_s = 0.0; p.eta_size_tau = 0.0; p.range_window_s = 0.0;
            leso::LesoStack st(p);
            leso::LesoOutput out;
            for (int k = 0; k < 90; ++k) {
                const double t = 900.0 + k / 30.0;
                st.visionUpdate(0.2, 0.1, 100.0 * std::pow(1.002, k), fx, t, t);     // 0.06 /s
                out = st.step(t, 1.0 / 30.0, Eigen::Vector3d::Zero(), 20.0, 20.0);
            }
            check(out.range_valid && out.range_measured && out.range_sf > 200.0 && out.b0 == 0.005,
                  "a quotient beyond 200 m: b0 at its lower clamp (0.005)");
        }
        // a target three times as wide at the same range: the same sight line, the same expansion,
        // box sizes x3 - b0, the range and both commands are the same (no width enters the stack)
        {
            leso::LesoParams p;
            p.quarantine_s = 0.0; p.wo = 8.0; p.N = 5.0; p.N_low = 4.0; p.x2_ctrl_tau = 0.08; p.x2_deadband = 0.004; p.a_lat_max = 14.0;
            p.eta_size_tau = 0.0;
            leso::LesoStack narrow(p), wide(p);
            double worst = 0.0;
            for (int k = 0; k < 120; ++k) {
                const double t = 700.0 + k / 30.0, R = 60.0 - 15.0 * k / 30.0;
                const double az = 0.3 + 0.1 * std::sin(0.5 * k / 30.0), el = 0.2 + 0.05 * std::cos(0.3 * k / 30.0);
                narrow.visionUpdate(az, el, 100.0 * 60.0 / R, fx, t, t, 110.0 * 60.0 / R);
                wide.visionUpdate(az, el, 300.0 * 60.0 / R, fx, t, t, 330.0 * 60.0 / R);
                const Eigen::Vector3d a_world(3.0 * std::sin(0.2 * k), -2.0 * std::cos(0.1 * k), 1.0);
                const auto a = narrow.step(t + 0.002, 1.0 / 30.0, a_world, 20.0, 15.0);
                const auto b = wide.step(t + 0.002, 1.0 / 30.0, a_world, 20.0, 15.0);
                if (k > 40 && a.valid && b.valid && a.range_valid && b.range_valid)
                    worst = std::max(worst, std::max(std::abs(a.b0 - b.b0), std::max(std::abs(a.range_sf - b.range_sf),
                                std::max(std::abs(a.a_az - b.a_az), std::abs(a.a_el - b.a_el)))));
            }
            check(worst < 1e-9, "a target three times as wide: b0, the scale-free range and the commands are the same");
            std::printf("  [info] width x3 at the same range: largest difference of b0, range, a_az, a_el %.1e\n", worst);
        }
        // The azimuth clamp bounds the command the channel gives out: the kinematic factor sits
        // inside it, so the ceiling of the horizontal command is a_lat_max x att at any elevation of
        // the sight line (until 2026-12-21 the factor came after the clamp: a_lat_max x cos(el) x att).
        {
            // a target dead ahead at a fixed elevation, the sight line sweeping in azimuth at 0.5 rad/s,
            // the box growing at `eta` a second, the craft closing at 15 m/s: a saturated azimuth channel
            auto saturated = [](double el_deg, double eta, bool ground_launch, double sweep = 0.5) {
                leso::LesoParams p;
                p.quarantine_s = 0.0; p.eta_size_tau = 0.0; p.N = 5.0; p.N_low = 4.0; p.a_lat_max = 18.0;
                p.att_eta_on = 0.1; p.att_eta_tau = 0.1; p.x2_ctrl_tau = 0.02; p.x2_deadband = 0.004;
                p.az_zenith_cos2 = false;
                leso::LesoStack st(p);
                const double t0 = 1000.0, el = el_deg * std::acos(-1.0) / 180.0, fx = 1057.0, W = 1.3;
                st.reset(t0, ground_launch);
                leso::LesoOutput out;
                for (int k = 0; k < 400; ++k) {                       // 4 s at 100 Hz, a frame every third tick
                    const double t = t0 + k * 0.01, tau = k * 0.01;
                    if (k % 3 == 1)
                        st.visionUpdate(sweep * tau, el, 100.0 * std::exp(eta * tau), fx, t, t);
                    out = st.step(t + 0.002, 0.01, Eigen::Vector3d::Zero(), 20.0, 15.0);
                }
                return out;
            };
            const leso::LesoOutput level = saturated(0.0, 0.30, true);
            const leso::LesoOutput steep = saturated(60.0, 0.30, true);
            const leso::LesoOutput overhead = saturated(75.0, 0.30, true, 1.5);      // a faster sweep: 1.5 rad/s
            check(level.valid && steep.valid && overhead.valid && std::abs(level.att - 1.0) < 1e-9 &&
                  std::abs(steep.att - 1.0) < 1e-9 && std::abs(overhead.att - 1.0) < 1e-9,
                  "azimuth clamp: the observer is valid and the channels at full authority after 4 s");
            check(std::abs(level.a_pn_az * 1.0) > 18.0 && std::abs(steep.a_pn_az * std::cos(std::acos(-1.0) / 3.0)) > 18.0,
                  "azimuth clamp: the demand is above the clamp at both elevations");
            check(std::abs(std::abs(level.a_az) - 18.0) < 1e-9, "azimuth clamp: a level sight line saturates at a_lat_max");
            check(std::abs(std::abs(steep.a_az) - 18.0) < 1e-9,
                  "azimuth clamp: a 60 deg sight line saturates at a_lat_max too (was 9: the clamp, then cos(el))");
            check(std::abs(std::abs(overhead.a_az) - 18.0) < 1e-9,
                  "azimuth clamp: so does a 75 deg sight line (was 4.7)");
            check(std::abs(steep.a_el) < 0.5 && std::abs(steep.lam_el_dot) < 0.01,
                  "azimuth clamp: the elevation channel is untouched by the sight line's elevation");
            // where the channel does not saturate the factor still shapes the demand: the command is the
            // kinematic one (the azimuth demand x cos(el)), 9.5 at 75 deg against the 18 of a dropped factor
            const leso::LesoOutput demand75 = saturated(75.0, 0.30, true);
            const double kin75 = std::cos(75.0 * std::acos(-1.0) / 180.0);
            const double sm75 = 0.5 * std::tanh(0.5 / 0.05);                     // the channel's small-signal term k_nl tanh(x2 / delta_nl)
            check(std::abs(std::abs(demand75.a_az) - (std::abs(demand75.a_pn_az) + sm75) * kin75) < 0.02 &&
                  std::abs(std::abs(demand75.a_az) - 9.5) < 0.1 && std::abs(demand75.a_pn_az) > 30.0,
                  "azimuth clamp: unsaturated, the command is the demand x cos(el) - the factor is no longer a second ceiling");
            // the attenuations still bound it: not a ground launch (no floor of 1.0), a slow box (eta 0.05
            // against att_eta_on 0.1): the far-range ramp holds the channel at att_far = 0.15 + 0.85 x 0.5
            const leso::LesoOutput far60 = saturated(60.0, 0.05, false);
            check(far60.valid && std::abs(far60.att - 0.575) < 0.02 &&
                  std::abs(std::abs(far60.a_az) - 18.0 * far60.att) < 1e-9,
                  "azimuth clamp: the channel's attenuation still scales the ceiling (a_lat_max x att)");
            // and the elevation command is as before: the clamp on its own demand
            check(steep.a_el == 0.0, "azimuth clamp: elevation command unchanged (a dead-constant elevation)");
            std::printf("  [info] azimuth clamp: a_az at a saturated demand - level %.3f, 60 deg %.3f, 75 deg %.3f; far 60 deg %.3f at att %.3f\n",
                        std::abs(level.a_az), std::abs(steep.a_az), std::abs(overhead.a_az), std::abs(far60.a_az), far60.att);
        }
    }

    // ---- 5. the legacy configuration, pinned ------------------------------------------------------
    // The stack in its legacy configuration (the size Kalman filter's expansion), on the
    // engagement of leso_legacy_scenario.h. Re-pinned on 2026-12-21, when the width prior left
    // the stack: b0 is 1 / the scale-free range, formed from that filter's expansion, where it
    // was the median-of-5 box width over estimation.w_guess; the fields that move with b0
    // (Tick 702 field 0 was re-pinned the same afternoon, for the azimuth clamp's order: the
    // kinematic factor now sits inside the clamp, 8.1213 where the clamp-then-factor gave 7.9788.)
    // through the observer (x3, the rates, the commands, the innovations) moved with it, the
    // rest (the fed measurements, eta, its EMA, the authorities) are as before. A generator for
    // the table: leso_test::runEngagement on acceptanceParams with EtaEstimator::Kalman, the
    // ticks below, leso_test::legacyFields, %.17g, NAN for NaN. Any later edit that moves one of
    // them is a change of that configuration.
    struct LegacyPinned { int k; double v[leso_test::kLegacyFields]; };
    // Output of the committed stack: tick, then the fields in the order of leso_test::legacyFields
    // (a_az a_el yaw_rate_ff lam_az lam_el lam_az_dot lam_el_dot d_az d_el b0 eta att sft_active
    //  a_R_tau el_term_full vc_own x2_az_f x2_el_f eta_ema innov_az innov_el gs_az gs_el fed_az
    //  fed_el fed_t fed_ok a_pn_az a_bias_az); NAN where the stack produced NaN.
    const LegacyPinned LEGACY_PINNED[] = {
        {299, {-1.866973535520736, 1.0278074060649545, -0.069930207016659696, 0.57358156925191406, 0.19259254027709027, -0.069930207016659696, 0.013181232485567696, -0.12774821614412751, 0.019915826691666402, 0.046762962925877546,
                1.9961789284916172, 0.50191053575419142, 0, 0, 0, 14.987468671679197, -0.05992871049633644, 0.017867177378960042, 0.63432981903992502, 2.2658557090826648e-05, -0.00086045872881421182, 1, 1, 0.57428303907448308, 0.19203941656405227, 102.98000000000152, 1, -4.4908983554898736, 1.0465195878197431}},
        {330, {-2.4807226710948709, -0.17913137520648989, -0.095678111280297837, 0.54807572484040801, 0.19345330502658073, -0.095678111280297837, -0.01819118677688903, -0.12774821614412751, 0.019915826691666402, 0.18542390111237753,
                1.9961789284916172, 0.50191053575419142, 0, 0, 0, 15.348837209302323, -0.08943794388208566, -0.0076727448233104923, 1.2681689406121992, 2.2658557090826648e-05, -0.00086045872881421182, 1, 1, 0.57428303907448308, 0.19203941656405227, 102.98000000000152, 1, -6.8638422049042473, 2.2040836667715586}},
        {450, {-8.8318508741775243, 3.7271635152000329, -0.14291760546018881, 0.3979775622405996, 0.19784878171254569, -0.14291760546018881, 0.0020953747235504085, 0.01435919181050801, 0.071761268213099944, 0.016713549202966384,
                0.25, 1, 0, 0, 0, 16.363636363636363, -0.14287796709913292, 0.0079267633149886999, 0.60426528022320269, -0.00035255707666836944, -0.00092851634088036983, 1, 1, 0.4006582153886315, 0.19736758883585384, 104.48000000000229, 1, -11.690015489929056, 3}},
        {504, {-8.9998707338436272, -1.2571192220444536, -0.13937703504198587, 0.32383860192575409, 0.18996905348366433, -0.13937703504198587, -0.01692298435364803, 0.033227806584512153, 0.019828190147232312, 0.016346419319988644,
                0.25, 0.77729521027919068, 0, 0, 0, 16.688741721854303, -0.13795321891206935, -0.01737919024516741, 0.36899718251717101, -0.00050334689564102142, 0.00075163533117961201, 1, 1, 0.32637892743040475, 0.19066999935418247, 105.02000000000257, 1, -11.511328200609759, 0}},
        {645, {-1.1168430000372191, -0.93612094890523156, -0.005843918633761395, 0.2047262039389085, 0.15416871183936157, -0.005843918633761395, -0.011088884812491715, -0.0091636218461479367, -0.023684221559975831, 0.015692057476751502,
                0.25, 0.58671823687794755, 0, 0, 0, 17.315436241610737, -0.020294998643380722, -0.016580962125665597, 0.25689308051643978, -0.00084897819488874426, -0.0021942620510672639, 1, 1, 0.20441657339731928, 0.1533081090622036, 106.43000000000329, 1, -1.7570837751651764, 0}},
        {702, {8.1213382539661545, 8.1213382539661545, 0.025078291625319622, 0.2041193409327931, 0.13245147988601047, 0.025078291625319622, -0.041245783665578774, 0.098785921919181091, -0.0048684032173966132, 0.015447149671086525,
                0.25, 0.58009558956901097, 0, 0, 0, NAN, 0.014170722191222283, -0.043089169263638996, 0.25299740562883, 0.0011708217308653845, 0.00037589048402286718, 1, 1, 0.20420892355212639, 0.13345225756678608, 107.00000000000358, 1, NAN, 0}},
        {880, {7.6909752561112228, -2.3266928131786155, 0.14326144869144031, 0.37556301612841775, 0.062997115070136625, 0.14326144869144031, -0.037071042761496885, 0.036538394009489633, 0.015781974163610893, 0.015084241898156252,
                0.25, 0.57822123969494643, 0, 0, 0, 17.959183673469386, 0.14319017822460586, -0.041049480612105775, 0.2518948468793803, -0.00023126864978584294, 0.0016844300985471641, 1, 1, 0.37545044559140245, 0.06381701522061084, 108.8000000000045, 1, 12.857893554862565, 0}},
    };

    // The tracker's mark through the stack (LesoStack::visionUpdate's last argument): it reaches the
    // expansion estimator with the first frame fed to it (the first frame the channels accept in
    // this test, which runs without a quarantine), skips the settling time far out,
    // and the legacy configuration never sees it. A target closing head-on from 60 m at 10 m/s, 30 Hz,
    // exact sizes, whose tracker re-initialises its box +7 % on frame 45 (R 45 m, eta 0.22; the gate's
    // threshold at 30 px is 10 %, so the gate alone does not catch the step).
    void testStackMark()
    {
        const double fx = 1057.0613149, W = 1.3, v = 10.0, R0 = 60.0;
        struct Result { int reinits = 0, reanchors = 0; double worst = 0.0, worstLater = 0.0; std::vector<double> eta, b0; bool refused = false; };
        auto run = [&](bool mark, bool legacy, bool stampLikeTheOneBefore) {
            auto p = leso_test::acceptanceParams<leso::LesoParams>();
            p.quarantine_s = 0.0;
            if (legacy) {
                p.eta_estimator = leso::LesoParams::EtaEstimator::Kalman;
            }
            leso::LesoStack st(p);
            st.reset(100.0);
            Result r;
            for (int k = 0; k < 75; ++k) {
                const double t = 100.0 + k * (1.0 / 30.0), R = R0 - v * k * (1.0 / 30.0);
                const double size = W * fx / R * (k >= 45 ? 1.07 : 1.0);
                // the marked frame stamped like the one before it (a frame replayed): the channels refuse it
                const double tCam = (stampLikeTheOneBefore && k == 45) ? t - 1.0 / 30.0 : t;
                const bool ok = st.visionUpdate(0.3, 0.1, size, fx, tCam, t, size, mark && k == 45);
                if (k == 45 && stampLikeTheOneBefore)
                    r.refused = !ok;
                const leso::LesoOutput out = st.step(t + 0.002, 1.0 / 30.0, Eigen::Vector3d::Zero(), 20.0, v);
                r.reinits = out.eta_tracker_reinits;
                r.reanchors = out.eta_gate_reanchors;
                r.eta.push_back(out.eta);
                r.b0.push_back(out.b0);
                // the settling time and the six frames up to the first new fit; then from the restart's
                // fifth fit on
                if (k >= 46 && k <= 61)
                    r.worst = std::max(r.worst, std::abs(out.eta * R / v - 1.0));
                if (k >= 70)
                    r.worstLater = std::max(r.worstLater, std::abs(out.eta * R / v - 1.0));
            }
            return r;
        };
        const Result marked = run(true, false, false), refused = run(true, false, true), unmarked = run(false, false, false);
        char msg[260];
        std::snprintf(msg, sizeof msg, "the stack carries the tracker's mark to the expansion estimator: one marked box skipped (%d), no level step for the gate (%d), the expansion within 3 %% of the truth over the settling time (%.1f %%) and within 10 %% from the restart's fifth fit on (%.1f %%)",
                      marked.reinits, marked.reanchors, 100 * marked.worst, 100 * marked.worstLater);
        check(marked.reinits == 1 && marked.reanchors == 0 && marked.worst < 0.03 && marked.worstLater < 0.10, msg);
        std::snprintf(msg, sizeof msg, "a marked frame the channels refuse: the mark reaches the estimator with the next frame accepted (refused %d, skipped %d, within 3 %% over the settling time: %.1f %%, within 10 %% later: %.1f %%)",
                      refused.refused, refused.reinits, 100 * refused.worst, 100 * refused.worstLater);
        check(refused.refused && refused.reinits == 1 && refused.worst < 0.03 && refused.worstLater < 0.10, msg);
        std::snprintf(msg, sizeof msg, "without the mark the 7 %% step passes the gate and is fitted: nothing skipped (%d), the expansion off by %.0f %% against %.1f %% with it",
                      unmarked.reinits, 100 * unmarked.worst, 100 * marked.worst);
        check(unmarked.reinits == 0 && unmarked.worst > marked.worst + 0.2, msg);
        const Result legacy = run(true, true, false), legacyPlain = run(false, true, false);
        // (the slope estimator keeps running in the legacy configuration, for its diagnostics only: its
        // counter says one; the expansion and b0 the stack outputs do not move)
        bool same = legacy.eta.size() == legacyPlain.eta.size() && legacy.reinits == 1;
        for (size_t i = 0; same && i < legacy.eta.size(); ++i)
            same = legacy.eta[i] == legacyPlain.eta[i] && legacy.b0[i] == legacyPlain.b0[i];
        check(same, "the legacy configuration does not see the mark: expansion and b0 bit-identical with and without it");
        std::printf("  [info] the tracker's mark through the stack: worst error over the settling time %.1f %% with the mark, %.0f %% without; from the restart's fifth fit on %.1f %% / %.0f %%\n",
                    100 * marked.worst, 100 * unmarked.worst, 100 * marked.worstLater, 100 * unmarked.worstLater);
        // A marked frame refused by the channels followed by an unmarked frame ALSO refused must
        // keep the pending mark for the first accepted frame; and a marked frame accepted by the
        // channels yet ignored by EtaSlopeEstimator (< 4 ms replay or <= 1 px box) must also keep
        // the pending mark for the next valid frame.
        {
            enum class DropMode { TwoChannelRefused, ReplayUnder4ms, DegenerateBox };
            for (DropMode mode : {DropMode::TwoChannelRefused, DropMode::ReplayUnder4ms, DropMode::DegenerateBox}) {
                auto p = leso_test::acceptanceParams<leso::LesoParams>();
                p.quarantine_s = 0.0;
                leso::LesoStack st(p);
                st.reset(100.0);
                double worst = 0.0;
                int reinits = 0;
                for (int k = 0; k < 75; ++k) {
                    const double t = 100.0 + k * (1.0 / 30.0), R = R0 - v * k * (1.0 / 30.0);
                    double size = W * fx / R * (k >= 45 ? 1.07 : 1.0);
                    double tCam = t;
                    if (k == 45) {
                        if (mode == DropMode::TwoChannelRefused)
                            tCam = t - 1.0 / 30.0;
                        else if (mode == DropMode::ReplayUnder4ms)
                            tCam = (100.0 + 44 * (1.0 / 30.0)) + 0.002;
                        else if (mode == DropMode::DegenerateBox)
                            size = 0.8;
                    }
                    if (k == 46 && mode == DropMode::TwoChannelRefused)
                        tCam = t - 2.0 / 30.0;
                    st.visionUpdate(0.3, 0.1, size, fx, tCam, t, size, k == 45);
                    const leso::LesoOutput out = st.step(t + 0.002, 1.0 / 30.0, Eigen::Vector3d::Zero(), 20.0, v);
                    reinits = out.eta_tracker_reinits;
                    if (k >= 46 && k <= 61)
                        worst = std::max(worst, std::abs(out.eta * R / v - 1.0));
                }
                const char* label = mode == DropMode::TwoChannelRefused ? "two refused frames preserve pending mark"
                    : mode == DropMode::ReplayUnder4ms ? "<4 ms replay preserves pending mark"
                    : "<=1 px box preserves pending mark";
                char msg2[200];
                std::snprintf(msg2, sizeof msg2, "%s: reinits=%d, worst=%.1f%%", label, reinits, 100 * worst);
                check(reinits == 1 && worst < 0.05, msg2);
            }
        }
    }

    // Defensive edge cases around the settling skip and restart (six-round review fixes):
    //   1. Negative startup slope + low post-skip rate (18 Hz) does not deadlock window selection (#4).
    //   2. High-rate / jittered post-skip arrival within 12.5*D of t_fit_ is not gated (#3/#6).
    //   3. A post-skip dropout resumes at 5 frames (settling_/fresh_ cleared) and a second mark
    //      inside an active skip extends it cleanly.
    //   4. A gated run right before a mark clears without spurious level shifts; stopped_ is cleared
    //      when a skip finishes so post-restart spikes are gated (#5).
    //   5. Negative timestamps preserve parity with positive timestamps (#13).
    void testMarkEdgeCases()
    {
        // 1. Negative startup slope -> mark -> 18 Hz restart
        {
            leso::EtaSlopeEstimator e;
            for (int k = 0; k < 10; ++k) {
                const double s = 30.0 - 0.15 * k;
                e.update(s, s, 20.0 + k / 30.0);
            }
            check(e.initialized() && e.measured() == 0.0, "mark edge: negative startup fit gives eta 0");
            const double tMark = 20.0 + 10.0 / 30.0;
            e.update(30.0, 30.0, tMark, true);
            for (int j = 0; j < 25; ++j) {
                const double t = tMark + 0.42 + j * 0.055; // ~18.2 Hz (< 2.5*D gap), below 7 frames in 0.30 s
                const double R = 55.0 - 15.0 * (t - tMark);
                e.update(1.3 * 1057.0 / R, 1.3 * 1057.0 / R, t);
            }
            check(e.reinits() == 1 && e.fitFrames() >= 7 && e.eta(e.lastStamp()) > 0.20,
                  "mark edge: negative startup slope + 18 Hz post-skip rate restarts cleanly without deadlock");
        }
        // 2. Post-skip arrival with t_post - t_fit_ <= 12.5*D (< 16.7 ms pre-mark gap) is NOT gated
        {
            leso::EtaSlopeConfig cfg;
            cfg.size_tau = 0.0;
            leso::EtaSlopeEstimator e(cfg);
            const double v = 12.0, R0 = 55.0;
            for (int k = 0; k < 25; ++k) {
                const double t = 20.0 + k / 30.0, s = 1.3 * 1057.0 / (R0 - v * (k / 30.0));
                e.update(s, s, t);
            }
            const double tFit = e.lastFitStamp();
            const double tMark = tFit + 0.010; // 10 ms after t_fit_
            e.update(1.3 * 1057.0 / (R0 - v * (tMark - 20.0)) * 1.12, 1.3 * 1057.0 / (R0 - v * (tMark - 20.0)) * 1.12, tMark, true);
            const double tPost = tMark + 0.400; // tPost - tFit = 0.410 s (lround = 12 <= gate_frames)
            const double sPost = 1.3 * 1057.0 / (R0 - v * (tPost - 20.0)) * 1.12;
            e.update(sPost, sPost, tPost);
            check(e.reinits() == 1 && e.gatedFrames() == 0,
                  "mark edge: settled frame at t_fit + 0.410 s is not transiently gated against pre-skip fit");
            near(e.widthAt(tPost), sPost, 1e-6, "mark edge: width_latest updates immediately on first settled frame");
        }
        // 3. Post-skip dropout resumes at 5 frames; second mark inside skip extends it cleanly
        {
            leso::EtaSlopeConfig cfg;
            cfg.size_tau = 0.0;
            leso::EtaSlopeEstimator e(cfg);
            for (int k = 0; k < 30; ++k) {
                const double s = 1.3 * 1057.0 / (60.0 - 10.0 * (k / 30.0));
                e.update(s, s, 20.0 + k / 30.0);
            }
            // mark at k=30, second mark inside skip at k=36 -> skips until t_36 + 0.4 s
            for (int k = 30; k < 65; ++k) {
                const double t = 20.0 + k / 30.0, s = 1.3 * 1057.0 / (60.0 - 10.0 * (k / 30.0)) * 1.08;
                e.update(s, s, t, k == 30 || k == 36);
            }
            check(e.reinits() == 2 && e.lastFitStamp() > 21.6,
                  "mark edge: second mark inside skip extends skip and restarts cleanly");
            // now a 6-frame dropout from k=65..70 -> should resume on 5th frame (k=75), NOT 7th
            const double tBeforeGap = e.lastFitStamp();
            int resumeAt = -1;
            for (int k = 71; k <= 80; ++k) {
                const double t = 20.0 + k / 30.0, s = 1.3 * 1057.0 / (60.0 - 10.0 * (k / 30.0)) * 1.08;
                e.update(s, s, t);
                if (e.lastFitStamp() > tBeforeGap + 1e-6 && resumeAt < 0)
                    resumeAt = k - 70;
            }
            check(resumeAt == 5, "mark edge: post-skip dropout resumes at 5 frames (fresh_ cleared)");
        }
        // 4. stopped_ cleared at skip end (post-restart spike gated) + gated run interrupted by mark
        {
            leso::EtaSlopeConfig cfg;
            cfg.size_tau = 0.0;
            leso::EtaSlopeEstimator e(cfg);
            for (int k = 0; k < 30; ++k) {
                const double s = 1.3 * 1057.0 / (60.0 - 12.0 * (k / 30.0));
                e.update(s, s, 20.0 + k / 30.0);
            }
            // two -15 % flat frames set stopped_ = true
            const double sFlat = 1.3 * 1057.0 / (60.0 - 12.0 * (29.0 / 30.0)) * 0.85;
            e.update(sFlat, sFlat, 20.0 + 30.0 / 30.0);
            e.update(sFlat, sFlat, 20.0 + 31.0 / 30.0);
            // gated run of 2 frames, then mark at k=34
            for (int k = 32; k < 55; ++k) {
                const double t = 20.0 + k / 30.0, s = 1.3 * 1057.0 / (60.0 - 12.0 * (k / 30.0));
                e.update(s * (k < 34 ? 1.25 : 1.0), s * (k < 34 ? 1.25 : 1.0), t, k == 34);
            }
            const int gBefore = e.gatedFrames();
            const double tSpike = 20.0 + 55.0 / 30.0, sSpike = 1.3 * 1057.0 / (60.0 - 12.0 * (55.0 / 30.0)) * 1.5;
            e.update(sSpike, sSpike, tSpike);
            check(e.gatedFrames() == gBefore + 1 && e.measured() < 1.0,
                  "mark edge: stopped_ cleared after skip so spike on restart is gated");
        }
        // 5. Negative timestamps preserve exact parity with positive timestamps
        {
            leso::EtaSlopeConfig cfg = unfiltered();
            cfg.gate_frames = 12;
            leso::EtaSlopeEstimator pos(cfg), neg(cfg);
            for (const Frame& f : markSequence()) {
                pos.update(f.w, f.h, f.t, f.k == 30);
                neg.update(f.w, f.h, f.t - 100.0, f.k == 30);
            }
            check(pos.reinits() == neg.reinits() && pos.fitFrames() == neg.fitFrames(),
                  "mark edge: negative timestamps match positive timestamps on reinits and fitFrames");
            near(pos.measured(), neg.measured(), 1e-12, "mark edge: negative timestamps match measured eta");
        }
    }

    void testLegacyPinned()
    {
        auto p = leso_test::acceptanceParams<leso::LesoParams>();
        p.eta_estimator = leso::LesoParams::EtaEstimator::Kalman;
        leso::LesoStack st(p);
        size_t row = 0;
        leso_test::runEngagement(st, [&](int k, const leso::LesoOutput& o) {
            if (row >= std::size(LEGACY_PINNED) || LEGACY_PINNED[row].k != k)
                return;
            double v[leso_test::kLegacyFields];
            leso_test::legacyFields(o, v);
            for (int j = 0; j < leso_test::kLegacyFields; ++j) {
                char message[160];
                const double want = LEGACY_PINNED[row].v[j];
                if (std::isnan(want)) {
                    std::snprintf(message, sizeof message, "legacy tick %d field %d: NaN as pinned", k, j);
                    check(std::isnan(v[j]), message);
                } else {
                    std::snprintf(message, sizeof message, "legacy tick %d field %d: as pinned", k, j);
                    near(v[j], want, 1e-10, message);
                }
            }
            ++row;
        });
        check(row == std::size(LEGACY_PINNED), "legacy: every pinned tick was reached");
        std::printf("  [info] legacy configuration: %zu ticks x %d fields against the pinned values\n", row, leso_test::kLegacyFields);
    }
}

int main()
{
    try {
        testGolden();
        testGoldenSizeFilter();
        testGoldenGate();
        testGoldenMark();
        testAccuracyAgainstTheKalmanFilter();
        testNoiseFreeClosing();
        testOutlierRejection();
        testGapAndCarry();
        testClampsStartUpResetAndRing();
        testGate();
        testUndoLimits();
        testStackSources();
        testStackMark();
        testMarkEdgeCases();
        testLegacyPinned();
    }
    catch (const std::exception& error) {
        std::printf("FAIL: %s\n", error.what());
        ++failures;
    }
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
