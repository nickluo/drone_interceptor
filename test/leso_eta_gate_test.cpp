// Unit tests of the gate of EtaSlopeEstimator (src/leso_guidance.h): what it must do when the box
// changes level, and what it must not do when the tracker drops frames or the target is passed.
// The target is test/leso_eta_target.h (the tracker's size filter, 30 Hz). Every gated run is set
// against the same frames through the ungated estimator (gate_frames = 0).
//
//   g++ -std=c++17 -O1 -I/usr/include/eigen3 test/leso_eta_gate_test.cpp -o /tmp/gate && /tmp/gate
#include "../src/leso_guidance.h"
#include "leso_eta_target.h"

#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

namespace
{
    int checks = 0, failures = 0;

    void check(bool condition, const char* message)
    {
        ++checks;
        if (!condition) {
            ++failures;
            std::printf("FAIL: %s\n", message);
        }
    }

    // What the estimator did on a run, per delivered frame.
    struct Trace {
        std::vector<int> k;                  // frame
        std::vector<double> eta, width;      // expansion / truth at the stamp; carried width / truth 90 ms on
        std::vector<double> fitAge;          // s, stamp - stamp of the newest frame of the last fit
        std::vector<int> gated;              // frames gated so far
        std::vector<bool> skipped;           // the frame was not stored (the settling time of a level step far out)
    };

    std::unique_ptr<leso::EtaSlopeEstimator> make(bool gate)
    {
        leso::EtaSlopeConfig cfg;
        cfg.gate_frames = gate ? 12 : 0;
        return std::unique_ptr<leso::EtaSlopeEstimator>(new leso::EtaSlopeEstimator(cfg));
    }

    // A run of the target through the estimator. `adopt` frames after the tracker's
    // re-initialisation it reports the new level, so the width's truth is the new level from
    // then on. Past the closest approach the truth is < 0: eta holds the value itself.
    Trace run(const leso_test::EtaTarget& tg, int lastFrame, leso::EtaSlopeEstimator& e, int adopt = 4)
    {
        leso_test::EtaTarget copy = tg;
        Trace tr;
        leso_test::runTarget(copy, lastFrame, e, [&](const leso_test::EtaFrame& f) {
            const double tau = f.k / 30.0;
            const double etaTrue = tg.etaTrue(tau);
            const double level = (tg.stepFrame >= 0 && f.k >= tg.stepFrame + adopt) ? tg.step : 1.0;
            tr.k.push_back(f.k);
            tr.eta.push_back(etaTrue > 0.05 ? e.eta(f.t) / etaTrue : e.eta(f.t));
            tr.width.push_back(e.widthAt(f.t + 0.09) / (tg.sizeTrue(tau + 0.09) * level));
            tr.fitAge.push_back(f.t - e.lastFitStamp());
            tr.gated.push_back(e.gatedFrames());
            tr.skipped.push_back(f.t - e.lastStamp() > 1e-6);
        });
        return tr;
    }

    // the largest |x - 1| over the frames from k0 on (only where the range leaves room to judge);
    // how many frames were judged comes back in `judged` (a bound on nothing is no bound)
    double worstFrom(const Trace& tr, const std::vector<double>& x, int k0, double minRange = 0.0, const leso_test::EtaTarget* tg = nullptr, int* judged = nullptr,
                     int k1 = 1 << 30)
    {
        double worst = 0.0;
        int n = 0;
        for (size_t i = 0; i < tr.k.size(); ++i)
            if (tr.k[i] >= k0 && tr.k[i] <= k1 && (!tg || tg->range(tr.k[i] / 30.0) >= minRange)) {
                worst = std::max(worst, std::abs(x[i] - 1.0));
                ++n;
            }
        if (judged)
            *judged = n;
        return worst;
    }

    // frames from the first one at or after `back` until the fit uses that frame (its age < 1 ms)
    int resumeFrames(const Trace& tr, int back)
    {
        int n = 0;
        for (size_t i = 0; i < tr.k.size(); ++i) {
            if (tr.k[i] < back)
                continue;
            ++n;
            if (tr.fitAge[i] < 0.001)
                return n;
        }
        return 99;
    }

    // ---- 1. level steps: gated, then removed -----------------------------------------------
    void testLevelSteps()
    {
        struct Case { double atR, factor; const char* name; };
        const Case cases[] = {{30.0, 1.10, "+10 % at 30 m"}, {12.0, 1.10, "+10 % at 12 m"}, {20.0, 0.85, "-15 % at 20 m"},
                              {14.0, 0.80, "-20 % at 14 m"}, {35.0, 1.30, "+30 % at 35 m"}};
        for (const Case& c : cases) {
            for (double v : {20.0, 15.0}) {
                leso_test::EtaTarget tg; tg.v = v; tg.stepFrame = tg.frameAt(c.atR); tg.step = c.factor;
                const int last = std::min(tg.stepFrame + 14, tg.frameAt(5.0));
                auto on = make(true), off = make(false);
                const Trace a = run(tg, last, *on), b = run(tg, last, *off);
                int judgedEta = 0, judgedWidth = 0;
                // from the fifth frame after the step on, down to 8 m (inside it the expansion of
                // the fit itself lags, gate or no gate). The tracker's filter builds its lag up
                // again after its re-initialisation: for about 0.3 s the published box grows
                // slower than 1 / R (by up to its whole lag, 8-15 %), and the expansion read from
                // it with it - 18-34 % low for a few frames here, where the ungated one is off
                // by 85-300 %.
                const double worstOn = worstFrom(a, a.eta, tg.stepFrame + 5, 8.0, &tg, &judgedEta);
                const double worstOff = worstFrom(b, b.eta, tg.stepFrame + 5, 8.0, &tg);
                const double widthOn = worstFrom(a, a.width, tg.stepFrame + 6, 8.0, &tg, &judgedWidth);
                const double widthOff = worstFrom(b, b.width, tg.stepFrame + 6, 8.0, &tg);
                char msg[220];
                std::snprintf(msg, sizeof msg, "level step %s (V %.0f): frames judged, eta %d, width %d (a bound on nothing is no bound)", c.name, v, judgedEta, judgedWidth);
                check(judgedEta >= 1 && judgedWidth >= 1, msg);
                std::snprintf(msg, sizeof msg, "level step %s (V %.0f): re-anchored once (%d)", c.name, v, on->reanchors());
                check(on->reanchors() == 1, msg);
                bool skipped = false;
                for (bool q : a.skipped) skipped = skipped || q;
                std::snprintf(msg, sizeof msg, "level step %s (V %.0f): the box grows more than EtaSlopeConfig::settle_growth over the settling time - no frame is skipped, the step frames are fitted at the new level",
                              c.name, v);
                check(!skipped && a.fitAge[static_cast<size_t>(tg.stepFrame + 4)] < 0.001, msg);
                std::snprintf(msg, sizeof msg, "level step %s (V %.0f): the expansion within 45 %% from the 5th frame on, and nearer than the ungated's (%.1f %% against %.1f %%)",
                              c.name, v, 100 * worstOn, 100 * worstOff);
                check(worstOn < 0.45 && worstOn <= worstOff, msg);
                std::snprintf(msg, sizeof msg, "level step %s (V %.0f): the carried width takes the new level, within 15 %% from the 6th frame on (%.1f %% against %.1f %%)",
                              c.name, v, 100 * widthOn, 100 * widthOff);
                check(widthOn < 0.15 && widthOn <= widthOff, msg);
                if (v == 20.0)
                    std::printf("  [info] level step %s: worst eta error %.1f %% (ungated %.1f %%), width %.1f %% (ungated %.1f %%)\n", c.name,
                                100 * worstOn, 100 * worstOff, 100 * widthOn, 100 * widthOff);
            }
        }
        // Far out (the box grows less than EtaSlopeConfig::settle_growth over the settling time: at
        // 15 m/s from about 40 m, at 12 m/s from about 31 m) a level step is the tracker
        // re-initialising its box, which then settles for about 0.4 s: the frames of that time are
        // skipped - not stored -, the last fit is carried, and the fit restarts on the settled frames
        // alone (a new stretch, whose first fit waits for seven frames: it must be able to reject a
        // bad frame, as the gate is blind until it is made). The fit carried is the start-up fit here
        // (the target starts at 60 m: 0.6 s of noisy frames), so the expansion keeps its error of up
        // to 20 % for the settling time and the six frames up to the restart's first fit, in place of
        // the ungated's 2-5 x; the restart's first fits are over 0.2-0.43 s of 2 % noise: within 35 %.
        // The carried width stays at the old level through the skip and takes the new level with
        // the first frame stored after it.
        struct Far { double atR, factor, v; const char* name; };
        const Far far[] = {{50.0, 1.12, 15.0, "+12 % at 50 m, 15 m/s"}, {48.0, 1.20, 15.0, "+20 % at 48 m, 15 m/s"},
                           {54.0, 1.15, 15.0, "+15 % at 54 m, 15 m/s"}, {40.0, 1.10, 12.0, "+10 % at 40 m, 12 m/s"},
                           {44.0, 1.30, 12.0, "+30 % at 44 m, 12 m/s"}};
        for (const Far& c : far) {
            leso_test::EtaTarget tg; tg.v = c.v; tg.stepFrame = tg.frameAt(c.atR); tg.step = c.factor;
            const int last = std::min(tg.stepFrame + 45, tg.frameAt(5.0));
            auto on = make(true), off = make(false);
            const Trace a = run(tg, last, *on), b = run(tg, last, *off);
            int nSkipped = 0, firstSkipped = 1 << 30, lastSkipped = -1;
            for (size_t i = 0; i < a.k.size(); ++i) {
                if (!a.skipped[i]) continue;
                ++nSkipped; firstSkipped = std::min(firstSkipped, a.k[i]); lastSkipped = std::max(lastSkipped, a.k[i]);
            }
            const int after = firstSkipped == (1 << 30) ? tg.stepFrame + 12 : lastSkipped + 1;   // the first frame stored after the settling time
            const double worstCarried = worstFrom(a, a.eta, tg.stepFrame + 4, 0.0, nullptr, nullptr, after + 6);
            const double worstOffCarried = worstFrom(b, b.eta, tg.stepFrame + 4, 0.0, nullptr, nullptr, after + 6);
            const double worstRestart = worstFrom(a, a.eta, after + 7, 0.0, nullptr, nullptr, after + 14);
            const double worstOffRestart = worstFrom(b, b.eta, after + 7, 0.0, nullptr, nullptr, after + 14);
            const double worstLater = worstFrom(a, a.eta, after + 15, 0.0, nullptr, nullptr, after + 30);
            const double worstOffLater = worstFrom(b, b.eta, after + 15, 0.0, nullptr, nullptr, after + 30);
            // the carried width through the skip against the level the box had before the step
            double widthOldLevel = 0.0;
            for (size_t i = 0; i < a.k.size() && a.k[i] < after; ++i)
                if (a.k[i] >= tg.stepFrame + 4)
                    widthOldLevel = std::max(widthOldLevel, std::abs(a.width[i] * tg.step - 1.0));
            char msg[260];
            std::snprintf(msg, sizeof msg, "level step %s: gated %d frames, one level step removed (%d), reinits 0 (%d)", c.name, on->gatedFrames(), on->reanchors(), on->reinits());
            check(on->gatedFrames() == 4 && on->reanchors() == 1 && on->releases() == 0 && on->reinits() == 0, msg);
            std::snprintf(msg, sizeof msg, "level step %s: the frames of the settling time are skipped - the eight frames after the four gated ones, and no other (%d skipped, %d .. %d)",
                          c.name, nSkipped, firstSkipped, lastSkipped);
            check(nSkipped == 8 && firstSkipped == tg.stepFrame + 4 && lastSkipped == tg.stepFrame + 11, msg);
            std::snprintf(msg, sizeof msg, "level step %s: the fit restarts on the seventh frame after the settling time (%d), not on the frames before the step",
                          c.name, resumeFrames(a, after));
            check(resumeFrames(a, after) == 7, msg);
            std::snprintf(msg, sizeof msg, "level step %s: the expansion carried through the settling time and up to the restart's first fit, within 30 %% (%.1f %% against %.1f %% ungated)",
                          c.name, 100 * worstCarried, 100 * worstOffCarried);
            check(worstCarried < 0.30 && worstOffCarried > 0.3, msg);
            std::snprintf(msg, sizeof msg, "level step %s: the restart's first eight fits within 35 %% (%.1f %% against %.1f %% ungated)", c.name, 100 * worstRestart, 100 * worstOffRestart);
            check(worstRestart < 0.35 && worstRestart <= worstOffRestart, msg);
            std::snprintf(msg, sizeof msg, "level step %s: from 0.5 s after the restart on within 25 %% (%.1f %% against %.1f %% ungated)", c.name, 100 * worstLater, 100 * worstOffLater);
            check(worstLater < 0.25, msg);
            std::snprintf(msg, sizeof msg, "level step %s: the carried width stays at the box's old level through the skip, within 12 %% of it (%.1f %%)", c.name, 100 * widthOldLevel);
            check(widthOldLevel < 0.12, msg);
            std::printf("  [info] level step %s, skipped: worst eta error carried %.1f %% (ungated %.1f %%), restart %.1f %% (%.1f %%), later %.1f %% (%.1f %%)\n", c.name,
                        100 * worstCarried, 100 * worstOffCarried, 100 * worstRestart, 100 * worstOffRestart, 100 * worstLater, 100 * worstOffLater);
        }
        // The tracker's own mark (the box it publishes after re-initialising carries id "reanchored"):
        // the skip starts with the marked frame itself - no gated run, nothing for the gate to agree
        // on - and so covers steps the gate alone lets through (3 px of a small box is 10 %).
        {
            // a marked permanent step far out: twelve frames skipped from the marked one, none gated
            leso_test::EtaTarget tg; tg.v = 15.0; tg.stepFrame = tg.frameAt(50.0); tg.step = 1.12; tg.markFrame = tg.stepFrame;
            auto on = make(true);
            const Trace a = run(tg, std::min(tg.stepFrame + 45, tg.frameAt(5.0)), *on);
            int nSkipped = 0, firstSkipped = 1 << 30, lastSkipped = -1;
            for (size_t i = 0; i < a.k.size(); ++i) {
                if (!a.skipped[i]) continue;
                ++nSkipped; firstSkipped = std::min(firstSkipped, a.k[i]); lastSkipped = std::max(lastSkipped, a.k[i]);
            }
            const double worstCarried = worstFrom(a, a.eta, tg.stepFrame + 1, 0.0, nullptr, nullptr, tg.stepFrame + 18);
            const double worstLater = worstFrom(a, a.eta, tg.stepFrame + 27, 0.0, nullptr, nullptr, tg.stepFrame + 42);
            char msg[240];
            std::snprintf(msg, sizeof msg, "a marked level step far out: one marked box skipped (%d), nothing gated (%d), no level step for the gate (%d)", on->reinits(), on->gatedFrames(), on->reanchors());
            check(on->reinits() == 1 && on->gatedFrames() == 0 && on->reanchors() == 0, msg);
            std::snprintf(msg, sizeof msg, "a marked level step far out: the twelve frames from the marked one are skipped, and no other (%d skipped, %d .. %d)", nSkipped, firstSkipped, lastSkipped);
            check(nSkipped == 12 && firstSkipped == tg.stepFrame && lastSkipped == tg.stepFrame + 11, msg);
            std::snprintf(msg, sizeof msg, "a marked level step far out: the fit restarts on the seventh frame after the settling time (%d)", resumeFrames(a, tg.stepFrame + 12));
            check(resumeFrames(a, tg.stepFrame + 12) == 7, msg);
            std::snprintf(msg, sizeof msg, "a marked level step far out: the expansion carried through the settling time and up to the restart's first fit within 30 %% (%.1f %%), from 0.5 s after the restart on within 25 %% (%.1f %%)",
                          100 * worstCarried, 100 * worstLater);
            check(worstCarried < 0.30 && worstLater < 0.25, msg);
        }
        {
            // the shape of the recordings: the detector's box 8 % above where the tracker's own settles
            // (+5 % over the old level) - at once +13 %, within the gate's reach for a frame or two
            // only (3 px of a 27-px box is 11 %), so the step is fitted without the mark
            leso_test::EtaTarget tg; tg.v = 15.0; tg.stepFrame = tg.frameAt(50.0); tg.step = 1.05; tg.stepAtOnce = 1.08; tg.markFrame = tg.stepFrame;
            auto on = make(true);
            leso_test::EtaTarget plain = tg; plain.markFrame = -1;
            const int last = std::min(tg.stepFrame + 40, tg.frameAt(5.0));
            const Trace a = run(tg, last, *on), b = run(plain, last, *on);
            const double worstMarked = worstFrom(a, a.eta, tg.stepFrame + 1, 0.0, nullptr, nullptr, tg.stepFrame + 30);
            const double worstPlain = worstFrom(b, b.eta, tg.stepFrame + 1, 0.0, nullptr, nullptr, tg.stepFrame + 30);
            char msg[240];
            std::snprintf(msg, sizeof msg, "a settling re-initialisation the gate alone lets through: with the mark within 35 %% over the second after it (%.1f %%), without it off by %.0f %% (gated %d)",
                          100 * worstMarked, 100 * worstPlain, on->gatedFrames());
            check(worstMarked < 0.35 && worstPlain > worstMarked + 0.2, msg);
            std::printf("  [info] a settling re-initialisation at 50 m (+13 %% at once, +5 %% settled), 15 m/s: worst eta error over the second after it %.1f %% with the mark, %.0f %% without\n", 100 * worstMarked, 100 * worstPlain);
        }
        {
            // a mark without any step (exact sizes, so that the fit carried is exact): one carried
            // settling time and a restart, nothing else - the carry is the model's own
            leso_test::EtaTarget tg; tg.v = 15.0; tg.noise = 0.0; tg.markFrame = tg.frameAt(50.0);
            auto on = make(true);
            const Trace a = run(tg, tg.markFrame + 40, *on);
            const double worst = worstFrom(a, a.eta, tg.markFrame + 1, 0.0, nullptr, nullptr, tg.markFrame + 30);
            // the fit carried is the start-up fit (the tracker's filter builds its lag over the first
            // frames: 13 % high here): what the mark adds on top of the fit's own error is the carry
            const double before = worstFrom(a, a.eta, tg.markFrame - 3, 0.0, nullptr, nullptr, tg.markFrame - 1);
            char msg[240];
            std::snprintf(msg, sizeof msg, "a mark without a step (exact sizes): one marked box skipped (%d), the expansion over the second after it not further from the truth than the fit carried was (%.1f %% against %.1f %% before the mark)", on->reinits(), 100 * worst, 100 * before);
            check(on->reinits() == 1 && worst < before + 0.06, msg);
            // a mark before there is a fit to carry: nothing is skipped
            leso_test::EtaTarget early; early.v = 15.0; early.markFrame = 3;
            auto e = make(true);
            const Trace c = run(early, 40, *e);
            bool skipped = false;
            for (bool q : c.skipped) skipped = skipped || q;
            std::snprintf(msg, sizeof msg, "a mark before the first fit: nothing skipped (%d), the first fit at the usual time (age at frame 12: %.3f s)", e->reinits(), c.fitAge[12]);
            check(e->reinits() == 0 && !skipped && c.fitAge[12] < 0.001, msg);
            // a mark closer in (the box grows more than settle_growth over the settling time): the mark
            // starts no skip; the gate takes the step as it does without a mark
            leso_test::EtaTarget near_; near_.stepFrame = near_.frameAt(20.0); near_.step = 1.15; near_.markFrame = near_.stepFrame;
            auto n = make(true);
            const Trace d = run(near_, near_.stepFrame + 14, *n);
            skipped = false;
            for (bool q : d.skipped) skipped = skipped || q;
            std::snprintf(msg, sizeof msg, "a mark closer in: no skip on the mark's account (%d), the gate removes the level step (%d), no frame skipped", n->reinits(), n->reanchors());
            check(n->reinits() == 0 && n->reanchors() == 1 && !skipped, msg);
        }
        {
            // Back-to-back steps 0.2 s apart (< kReanchorHold = 0.3 s): the second step is within the
            // hold window (the tracker's filter is still rebuilding lag) and must not re-anchor again;
            // also a late gate far-out decision (rising positive offsets then 4 agreeing frames at k=34)
            // still enforces a >= 3-frame skip gap after the decision frame.
            leso::EtaSlopeConfig cfg;
            cfg.size_tau = 0.0;
            leso::EtaSlopeEstimator holdEst(cfg);
            for (int k = 0; k <= 35; ++k) {
                const double t = 20.0 + k / 30.0;
                double s = 1.3 * 1057.0 / (35.0 - 15.0 * (k / 30.0));
                if (k >= 25) s *= 1.15;
                if (k >= 31) s *= 0.87;   // second step confirms 0.20 s after the first (< 0.30 s hold)
                holdEst.update(s, s, t);
            }
            check(holdEst.reanchors() == 1 && holdEst.releases() == 1,
                  "kReanchorHold: no second re-anchor within 0.3 s of the first (second run released)");

            leso::EtaSlopeEstimator lateEst(cfg);
            for (int k = 0; k < 25; ++k) {
                const double t = 20.0 + k / 30.0, s = 1.3 * 1057.0 / (50.0 - 12.0 * (k / 30.0));
                lateEst.update(s, s, t);
            }
            // 9 geometrically rising positive offsets (0.15 * 1.4^j: range > 0.4*median so held),
            // then 2 more at the 9th offset -> decision at j=10 (k=35, 10*D after t_run_), so
            // t_run_ + 0.4 s is only 2*D past decision and the >= 3*D floor skips k=36,37,38.
            for (int j = 0; j < 11; ++j) {
                const double t = 20.0 + (25 + j) / 30.0, s = 1.3 * 1057.0 / (50.0 - 12.0 * ((25 + j) / 30.0));
                const double mult = std::exp(0.15 * std::pow(1.4, std::min(j, 8)));
                lateEst.update(s * mult, s * mult, t);
            }
            check(lateEst.reanchors() == 1 && lateEst.reinits() == 0, "late far gate decision removes 1 level step with reinits==0");
            const double tFitBefore = lateEst.lastFitStamp();
            const double multLast = std::exp(0.15 * std::pow(1.4, 8));
            int skippedAfterDecision = 0;
            for (int k = 36; k <= 50; ++k) {
                const double t = 20.0 + k / 30.0, s = 1.3 * 1057.0 / (50.0 - 12.0 * (k / 30.0)) * multLast;
                lateEst.update(s, s, t);
                if (t - lateEst.lastStamp() > 1e-6)
                    ++skippedAfterDecision;
            }
            check(skippedAfterDecision == 3 && lateEst.lastFitStamp() > tFitBefore + 1e-6,
                  "late far gate decision enforces >= 3*D skip gap so restart fits post-skip frames only");
        }
        // the same frames burst - six more 2.5 ms after the step frame, or six more with the very
        // same stamp: replayed frames are no measurement (they would weigh that instant up and,
        // not growing, passed for a box that stopped); judged by what the estimate does against
        // the ungated one on the same frames, not by the counters
        for (double spacing : {0.0025, 0.0}) {
            leso_test::EtaTarget tg; tg.stepFrame = tg.frameAt(20.0); tg.step = 1.15; tg.burstFrame = tg.stepFrame; tg.burst = 6; tg.burstDt = spacing;
            auto on = make(true), off = make(false);
            const Trace a = run(tg, tg.stepFrame + 10, *on), b = run(tg, tg.stepFrame + 10, *off);
            const double worstOn = worstFrom(a, a.eta, tg.stepFrame + 5, 8.0, &tg), worstOff = worstFrom(b, b.eta, tg.stepFrame + 5, 8.0, &tg);
            char msg[220];
            std::snprintf(msg, sizeof msg, "a burst of frames %.4f s apart after a level step is gated like single frames (%.3f against %.3f ungated, re-anchored %d)", spacing, worstOn, worstOff, on->reanchors());
            check(worstOn < 0.6 && worstOn <= worstOff - 0.2 && on->reanchors() == 1, msg);
        }
        // a small step at 8 m, 25 m/s: a short gated run that ends without a re-anchor must not leave
        // a hole for the fit to bridge (it read growth that was not there, and the width went to
        // 2.65 x the truth): the carried width against the truth from the step frame on, ungated in brackets
        {
            leso_test::EtaTarget tg; tg.v = 25.0; tg.stepFrame = tg.frameAt(8.0); tg.step = 1.05;
            auto on = make(true), off = make(false);
            const Trace a = run(tg, tg.stepFrame + 8, *on), b = run(tg, tg.stepFrame + 8, *off);
            const double widthOn = worstFrom(a, a.width, tg.stepFrame), widthOff = worstFrom(b, b.width, tg.stepFrame);
            char msg[220];
            std::snprintf(msg, sizeof msg, "level step +5 %% at 8 m, 25 m/s: the carried width not worse than ungated by more than 10 %% (%.2f against %.2f; gated %d, re-anchored %d)", widthOn, widthOff, on->gatedFrames(), on->reanchors());
            check(widthOn <= widthOff + 0.10, msg);
        }
        // a degenerate box (width or height not above 1 px) is no measurement
        auto d = make(true);
        run(leso_test::EtaTarget(), 40, *d);
        const double stamp = d->lastStamp();
        d->update(1.0, 40.0, stamp + 0.01);
        d->update(50.0, 0.5, stamp + 0.02);
        check(d->lastStamp() == stamp, "a box not above 1 px in width or height is ignored");
    }

    // ---- 2. one frame off ------------------------------------------------------------------
    void testKicks()
    {
        struct Case { double atR, factor; const char* name; };
        const Case cases[] = {{20.0, 1.40, "+40 % at 20 m"}, {15.0, 1.15, "+15 % at 15 m"}, {18.0, 0.70, "-30 % at 18 m"}, {25.0, 0.90, "-10 % at 25 m"}};
        for (const Case& c : cases) {
            for (double v : {20.0, 15.0}) {
                leso_test::EtaTarget tg; tg.v = v; tg.kickFrame = tg.frameAt(c.atR); tg.kick = c.factor;
                const int last = std::min(tg.kickFrame + 14, tg.frameAt(5.0));
                auto on = make(true), off = make(false);
                const Trace a = run(tg, last, *on), b = run(tg, last, *off);
                const double worstOn = worstFrom(a, a.eta, tg.kickFrame + 1), worstOff = worstFrom(b, b.eta, tg.kickFrame + 1);
                char msg[220];
                std::snprintf(msg, sizeof msg, "one frame %s (V %.0f): gated (%d gated, %d re-anchored)", c.name, v, on->gatedFrames(), on->reanchors());
                check(on->gatedFrames() >= 1 && on->reanchors() == 0, msg);
                std::snprintf(msg, sizeof msg, "one frame %s (V %.0f): the expansion stays within 12 %% (%.1f %% against %.1f %% ungated)",
                              c.name, v, 100 * worstOn, 100 * worstOff);
                check(worstOn < 0.12 && worstOn <= worstOff + 0.01, msg);
                if (v == 20.0)
                    std::printf("  [info] one frame %s: worst eta error %.1f %% (ungated %.1f %%), width %.1f %% (ungated %.1f %%)\n", c.name, 100 * worstOn, 100 * worstOff,
                                100 * worstFrom(a, a.width, tg.kickFrame + 1), 100 * worstFrom(b, b.width, tg.kickFrame + 1));
            }
        }
        // a kick that enters the tracker's filter (the published box jumps by a quarter of it and
        // decays back): its frames shrink frame to frame like a box that stopped, but they sit above
        // the fit - they must not be handed back to the fit as "stopped" (they were: at 25 m/s
        // the gate then cost more than it saved for seven frames)
        struct Carried { double atR, v, kick; const char* name; };
        const Carried carried[] = {{30.0, 25.0, 1.15, "+15 % at 30 m, 25 m/s"}, {30.0, 25.0, 1.20, "+20 % at 30 m, 25 m/s"},
                                  {20.0, 15.0, 1.15, "+15 % at 20 m, 15 m/s"}, {20.0, 15.0, 1.40, "+40 % at 20 m, 15 m/s"}, {25.0, 20.0, 1.40, "+40 % at 25 m, 20 m/s"}};
        for (const Carried& c : carried) {
            double sumOn = 0.0, sumOff = 0.0, worstWidth = 0.0, worstWidthOff = 0.0;
            for (unsigned seed = 0; seed < 8; ++seed) {
                leso_test::EtaTarget tg; tg.v = c.v; tg.kickFrame = tg.frameAt(c.atR); tg.kick = c.kick; tg.kickCarried = true; tg.noise = 0.02 + 0.002 * seed;
                auto on = make(true), off = make(false);
                const Trace a = run(tg, tg.kickFrame + 10, *on), b = run(tg, tg.kickFrame + 10, *off);
                for (size_t i = 0; i < a.k.size(); ++i)
                    if (a.k[i] > tg.kickFrame) {
                        sumOn += std::abs(a.eta[i] - 1.0); sumOff += std::abs(b.eta[i] - 1.0);
                        worstWidth = std::max(worstWidth, std::abs(a.width[i] - 1.0)); worstWidthOff = std::max(worstWidthOff, std::abs(b.width[i] - 1.0));
                    }
            }
            char msg[240];
            std::snprintf(msg, sizeof msg, "kick inside the tracker's filter %s (8 seeds): the expansion not worse than ungated (sum of errors %.2f against %.2f), the width not worse by more than 10 %% (%.2f against %.2f)", c.name, sumOn, sumOff, worstWidth, worstWidthOff);
            check(sumOn <= sumOff + 0.5 && worstWidth <= worstWidthOff + 0.10, msg);
        }
    }

    // ---- 3. dropouts: frames not delivered, the filter running or stalled ---------------------
    void testDropouts()
    {
        struct Case { double v, atR; int gap; const char* name; };
        const Case cases[] = {{15.0, 10.0, 6, "6 frames at 10 m, 15 m/s"}, {20.0, 14.0, 6, "6 frames at 14 m, 20 m/s"},
                              {20.0, 22.0, 8, "8 frames at 22 m, 20 m/s"}, {20.0, 16.0, 10, "10 frames at 16 m, 20 m/s"},
                              {25.0, 13.0, 6, "6 frames at 13 m, 25 m/s"}, {20.0, 40.0, 20, "20 frames at 40 m, 20 m/s"}};
        for (const Case& c : cases) {
            for (bool stall : {false, true}) {
                const char* filter = stall ? "stalled" : "running";
                leso_test::EtaTarget tg; tg.v = c.v; tg.gap = c.gap; tg.gapFrame = tg.frameAt(c.atR); tg.stall = stall;
                const int back = tg.gapFrame + c.gap;                 // the first frame after the gap
                const int last = std::min(back + 8, tg.frameAt(4.0));
                auto on = make(true), off = make(false);
                const Trace a = run(tg, last, *on), b = run(tg, last, *off);
                char msg[240];
                int gatedBefore = 0, gatedAfter = 0;
                for (size_t i = 0; i < a.k.size(); ++i) {
                    if (a.k[i] < back) gatedBefore = a.gated[i];
                    else gatedAfter = a.gated[i];
                }
                std::snprintf(msg, sizeof msg, "dropout %s, filter %s: no frame after the gap is gated (%d)", c.name, filter, gatedAfter - gatedBefore);
                check(gatedAfter == gatedBefore, msg);
                // nothing is fitted across the gap: the fit is back at the fifth frame after it
                const int resume = resumeFrames(a, back);
                std::snprintf(msg, sizeof msg, "dropout %s, filter %s: the fit is back at the fifth frame after the gap (%d)", c.name, filter, resume);
                check(resume == 5, msg);
                // until then the last fit is carried with d eta / dt = eta^2 (for at most carry_max, 0.5 s:
                // a longer dropout is carried flat): against the truth where the range leaves room (8 m or more)
                double carried = 0.0;
                for (size_t i = 0; i < a.k.size(); ++i)
                    if (a.k[i] >= back && a.k[i] < back + 4 && tg.range(a.k[i] / 30.0) >= 8.0)
                        carried = std::max(carried, std::abs(a.eta[i] - 1.0));
                const double bound = c.gap * (1.0 / 30.0) > 0.4 ? 0.25 : 0.10;
                std::snprintf(msg, sizeof msg, "dropout %s, filter %s: the carried expansion within %.0f %% until the fit is back (%.1f %%)", c.name, filter, 100 * bound, 100 * carried);
                check(carried < bound, msg);
                // after the gap the gate costs nothing against the ungated estimator on the same frames
                const double worstOn = worstFrom(a, a.eta, back + 5, 8.0, &tg), worstOff = worstFrom(b, b.eta, back + 5, 8.0, &tg);
                const double widthOn = worstFrom(a, a.width, back, 8.0, &tg), widthOff = worstFrom(b, b.width, back, 8.0, &tg);
                std::snprintf(msg, sizeof msg, "dropout %s, filter %s: the expansion not worse than ungated (%.1f %% against %.1f %%)", c.name, filter, 100 * worstOn, 100 * worstOff);
                check(worstOn <= worstOff + 0.01, msg);
                std::snprintf(msg, sizeof msg, "dropout %s, filter %s: the carried width not worse than ungated (%.1f %% against %.1f %%)", c.name, filter, 100 * widthOn, 100 * widthOff);
                check(widthOn <= widthOff + 0.01, msg);
                std::printf("  [info] dropout %s, filter %s: gated %d, carried %.1f %%, after the fit is back: eta %.1f %%, width %.1f %% (ungated %.1f %%, %.1f %%)\n", c.name, filter,
                            gatedAfter - gatedBefore, 100 * carried, 100 * worstOn, 100 * widthOn, 100 * worstOff, 100 * widthOff);
            }
        }
        // a gated frame does not outlive a long dropout: gated, 20 frames lost, and the flags are gone
        leso_test::EtaTarget tg; tg.kickFrame = tg.frameAt(30.0); tg.kick = 1.5; tg.gap = 20; tg.gapFrame = tg.kickFrame + 2;
        auto e = make(true);
        const int back = tg.gapFrame + tg.gap;
        const Trace a = run(tg, back + 7, *e);
        check(e->gatedFrames() == 1, "a kick, then a dropout: only the kick is gated");
        check(resumeFrames(a, back) == 5, "a kick, then a dropout: the fit is back at the fifth frame after the gap");
    }

    // ---- 4. the target is passed: the box stops growing and shrinks -------------------------
    void testPassed()
    {
        struct Case { double v, rMin; const char* name; };
        const Case cases[] = {{15.0, 5.0, "passing 5 m beside, 15 m/s"}, {15.0, 10.0, "passing 10 m beside, 15 m/s"}, {25.0, 3.0, "passing 3 m beside, 25 m/s"}};
        for (const Case& c : cases) {
            double worstOn = 0.0, worstOff = 0.0, widthOn = 0.0, widthOff = 0.0, blip = 0.0, widthLate = 0.0;
            int gated = 0, released = 0;
            for (unsigned seed = 0; seed < 10; ++seed) {
                leso_test::EtaTarget tg; tg.v = c.v; tg.rMin = c.rMin; tg.noise = 0.02 + 0.002 * seed;
                const int pass = tg.frameAt(0.0);                         // the closest approach: tau = r0 / v
                auto on = make(true), off = make(false);
                const Trace a = run(tg, pass + 12, *on), b = run(tg, pass + 12, *off);
                // past the closest approach the truth is < 0: what is reported must come down, and
                // the width must follow the box. The ungated estimator blips after the pass too
                // (its window, keyed on eta, lengthens when the fit's slope collapses and reaches
                // back into the growth). From five frames past: down, and the gate must not add to
                // the ungated's width error; in the two frames before: at most 2 1/s for one frame
                // (a frame gated as "not growing" holds the fit one frame longer).
                for (size_t i = 0; i < a.k.size(); ++i) {
                    if (a.k[i] < pass + 3)
                        continue;
                    widthOn = std::max(widthOn, std::abs(a.width[i] - 1.0));
                    widthOff = std::max(widthOff, std::abs(b.width[i] - 1.0));
                    if (a.k[i] < pass + 5) {
                        blip = std::max(blip, a.eta[i]);
                        continue;
                    }
                    worstOn = std::max(worstOn, a.eta[i]);
                    worstOff = std::max(worstOff, b.eta[i]);
                    widthLate = std::max(widthLate, std::abs(a.width[i] - 1.0) - std::abs(b.width[i] - 1.0));
                }
                gated += on->gatedFrames();
                released += on->releases();
            }
            char msg[240];
            std::snprintf(msg, sizeof msg, "%s: five frames past the closest approach the expansion is not above the ungated's by more than 0.2 1/s (%.2f against %.2f)", c.name, worstOn, worstOff);
            check(worstOn <= worstOff + 0.2, msg);
            std::snprintf(msg, sizeof msg, "%s: in frames 3-4 past the closest approach the reported expansion stays below 2 1/s (largest %.2f)", c.name, blip);
            check(blip < 2.0, msg);
            std::snprintf(msg, sizeof msg, "%s: the carried width five frames past the closest approach not worse than the ungated's by more than 25 %% (excess %.3f)", c.name, widthLate);
            check(widthLate <= 0.25, msg);
            std::printf("  [info] %s: largest expansion five frames past the closest approach: %.2f (ungated %.2f), in frames 3-4: %.2f; largest width error %.0f %% (ungated %.0f %%); gated %d, released %d in 10 seeds\n",
                        c.name, worstOn, worstOff, blip, 100 * widthOn, 100 * widthOff, gated, released);
        }
    }

    // ---- 5. a ramp of the regressor's size; the forced re-anchor --------------------------------
    void testRamp()
    {
        for (double perFrame : {0.08, 0.04}) {
            leso_test::EtaTarget tg; tg.rampFrame = tg.frameAt(30.0); tg.rampFrames = 12; tg.rampPerFrame = perFrame;
            auto on = make(true), off = make(false);
            const Trace a = run(tg, tg.rampFrame + 20, *on), b = run(tg, tg.rampFrame + 20, *off);
            int longestRun = 0, run = 0;
            for (size_t i = 1; i < a.k.size(); ++i) {
                run = a.gated[i] > a.gated[i - 1] ? run + 1 : 0;
                longestRun = std::max(longestRun, run);
            }
            char msg[240];
            std::snprintf(msg, sizeof msg, "regressor ramp %.0f %% per frame: no run of gated frames longer than the horizon (%d)", 100 * perFrame, longestRun);
            check(longestRun <= 12, msg);
            const double worstOn = worstFrom(a, a.eta, tg.rampFrame), worstOff = worstFrom(b, b.eta, tg.rampFrame);
            std::snprintf(msg, sizeof msg, "regressor ramp %.0f %% per frame: not worse than ungated by more than half (%.0f %% against %.0f %%)", 100 * perFrame, 100 * worstOn, 100 * worstOff);
            check(worstOn <= worstOff + 0.5, msg);
            std::printf("  [info] regressor ramp %.0f %% per frame for 12 frames at 30 m: gated %d, longest run %d, re-anchored %d, released %d; worst eta %.0f %% (ungated %.0f %%) - a ramp is growth for as long as it lasts\n",
                        100 * perFrame, on->gatedFrames(), longestRun, on->reanchors(), on->releases(), 100 * worstOn, 100 * worstOff);
        }
        // The forced re-anchor: gated frames in a row whose offsets never agree, sit above the
        // fit and keep growing (an unfiltered box closing at a constant speed, 0.4 /s at the
        // start, then ln(size) 0.1 j^2 above it at the j-th frame - not a level step, whose
        // offsets agree, nor a box that stopped): the fit stands for eleven such frames; at the
        // twelfth it has been held long enough and the frames are taken as they are.
        leso::EtaSlopeConfig cfg;
        cfg.size_tau = 0.0;                     // unfiltered sizes: the prediction is exact
        leso::EtaSlopeEstimator e(cfg);
        int longestRun = 0, run = 0;
        for (int k = 0; k < 58; ++k) {
            const double t = 100.0 + k / 30.0;
            double size = 100.0 / (1.0 - 0.4 * (k / 30.0));
            if (k >= 40 && k < 54) {
                const double j = k - 40;
                size *= std::exp(0.1 * j * j);
            }
            const int before = e.gatedFrames(), releasedBefore = e.releases();
            e.update(size, size, t);
            run = e.releases() > releasedBefore ? 0 : (e.gatedFrames() > before ? run + 1 : 0);
            longestRun = std::max(longestRun, run);
            if (k == 51)
                check(run == 11 && e.gatedFrames() == 11 && e.reanchors() == 0 && e.releases() == 0, "the hold: eleven gated frames in a row, the fit still standing");
            if (k == 52)
                check(e.gatedFrames() == 12 && e.releases() == 1 && e.reanchors() == 0, "the hold: at the twelfth the frames are taken as they are");
        }
        check(longestRun <= 12, "the hold: no run of gated frames longer than the horizon");
        // two more ways a run of four ends, each at the fourth frame: offsets below the fit that do
        // not agree (neither a level step nor a box that stopped growing: it grows on, erratically),
        // and offsets of both signs: the frames are given back as they are, nothing is shifted.
        struct Given { double o[4]; const char* name; };
        const Given given[] = {{{-0.30, -0.10, -0.35, -0.12}, "below the fit, disagreeing"}, {{0.10, -0.10, 0.10, -0.10}, "of both signs"}};
        for (const Given& g : given) {
            leso::EtaSlopeConfig cfg;
            cfg.size_tau = 0.0;
            leso::EtaSlopeEstimator e(cfg);
            for (int k = 0; k < 46; ++k) {
                const double t = 100.0 + k / 30.0;
                double size = 100.0 / (1.0 - 0.4 * (k / 30.0));
                if (k >= 40 && k < 44)
                    size *= std::exp(g.o[k - 40]);
                e.update(size, size, t);
                if (k == 42)
                    check(e.gatedFrames() == 3 && e.releases() == 0 && e.reanchors() == 0, "four gated frames: nothing before the fourth");
                if (k == 43) {
                    char msg[200];
                    std::snprintf(msg, sizeof msg, "a run of four gated frames %s is given back at the fourth (released %d, re-anchored %d)", g.name, e.releases(), e.reanchors());
                    check(e.gatedFrames() == 4 && e.releases() == 1 && e.reanchors() == 0, msg);
                }
            }
        }
    }
}

int main()
{
    testLevelSteps();
    testKicks();
    testDropouts();
    testPassed();
    testRamp();
    std::printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
