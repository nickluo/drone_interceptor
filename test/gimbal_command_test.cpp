// The MISSION gimbal pitch law (src/gimbal_command.h, 2026-12-29): the joint-angle form. The
// camera sits on a pitch joint, so the joint can only turn the camera axis inside its plane (the
// plane perpendicular to the joint axis); the law's error is the joint angle from the camera
// axis to the plane's point nearest the sight line, the command is clamp(gain * err + ff_los +
// body_ff * ff_body) as a camera FLU pitch rate (down positive) that apm_bridge executes on top of
// its own stabilisation, and the reference is the observer's sight line, or the measured one
// carried to now before that, while a box arrived within the vision timeout.
//
// Everything here is checked against a plant built independently of the law's formulas: a body
// attitude R_b2n (FLU -> world) and a joint angle rho (c_b = (cos rho, 0, -sin rho): rho > 0
// pitches the camera DOWN), the camera frame as the node derives it (c = column 2 of the RDF
// camera-to-world matrix, y_joint = -column 0), the error as the signed angle in the plane from an
// orthonormal basis, and the feed-forwards as central differences of that error. The law's own
// formulas are never the reference.
//  1. the joint angle against the independent one, random attitudes / joint angles / sight lines;
//  2. the signs (camera above the sight line: positive, the camera comes down), no fade at the
//     AIM pose (80 deg elevation): with the defaults the error-rate bound, not 0; the bound off:
//     full strength;
//  3. closed loop in the plant, the bound off: the error decays as a first-order law of time
//     constant 1 / gain (the exact Euler law (1 - gain dt)^n, and the time constant read off the
//     decay), gain 0 moves nothing;
//  3b. the error-rate bound: on gain x err alone and exactly; bit for bit the unbounded law below
//     it, continuous where it stops binding; the feed-forwards outside it and the overall clamp
//     outside that; in the loop a constant-rate segment then the first-order tail;
//  4. losRateVector is the central difference of the sight line under (az_rate, el_rate);
//  5. ff_los is the central difference of the error under the sight line's own motion;
//  6. ff_body is the central difference of the error under the body's rotation alone PLUS the
//     rotation about the joint axis the executor cancels (so the command does not contain it);
//     exactly 0 for a rotation about the thrust axis with the camera on target (10/30/50 deg off
//     the thrust axis, banks 0/30/45); in the loop, with the executor modelled as cancelling
//     omega.y_joint, body_ff 1 holds the error and body_ff 0 lets it grow;
//  7. the row offset atan(tan 60 / cos daz): the sight line above the image centre by that much
//     when the azimuth is off; the error is a property of the relative geometry alone (a rigid
//     rotation of body, camera plane and sight line changes nothing; the cone walk about the
//     camera axis with the camera on target is not an error);
//  8. invalid inputs: a NaN anywhere, the sight line beside the plane (projection below 0.2);
//  9. the clamp at kGimbalCommandRateMax (600 deg/s);
// 10. gimbalCommandReference: the source (observer / carried), the vision timeout (sticky across
//     frames: no per-frame box flag), require_observer, a NaN reference;
// 11. the camera pose's age gate (gimbalPoseFresh).
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/gimbal_command_test.cpp -o /tmp/gct && /tmp/gct
#include "../src/gimbal_command.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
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
            std::snprintf(buffer, sizeof(buffer), "%s (got %.17g, want %.17g, tol %.3g)", message, got, want, tol);
            throw std::runtime_error(buffer);
        }
    }

    constexpr double DEG = M_PI / 180.0;
    constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
    const Eigen::Vector3d EX = Eigen::Vector3d::UnitX();
    const Eigen::Vector3d EY = Eigen::Vector3d::UnitY();
    const Eigen::Vector3d EZ = Eigen::Vector3d::UnitZ();

    // ---- the plant ------------------------------------------------------------------------------
    // A body attitude (FLU -> world ENU) and the joint angle. The camera frame is RDF (x right,
    // y down, z optical) and sits on the body's +y axis: the optical axis c_b = (cos rho, 0,
    // -sin rho), the camera's down direction perpendicular to it in the body's x-z plane, the
    // camera's right = down x optical = -y_b.
    struct Plant {
        Eigen::Matrix3d R_b2n = Eigen::Matrix3d::Identity();
        double rho = 0.0;
    };

    Eigen::Matrix3d camera_R_b2c(double rho)
    {
        const double c = std::cos(rho), s = std::sin(rho);
        Eigen::Matrix3d R;
        R.col(0) = Eigen::Vector3d(0.0, -1.0, 0.0);
        R.col(1) = Eigen::Vector3d(-s, 0.0, -c);
        R.col(2) = Eigen::Vector3d(c, 0.0, -s);
        return R;
    }

    Eigen::Matrix3d camera_R_c2n(const Plant &p)
    {
        return p.R_b2n * camera_R_b2c(p.rho);
    }

    // as the node derives them: c = column 2, y_joint = -column 0 of the camera-to-world matrix
    Eigen::Vector3d camera_axis(const Plant &p) { return camera_R_c2n(p).col(2); }
    Eigen::Vector3d joint_axis(const Plant &p) { return -camera_R_c2n(p).col(0); }

    Eigen::Vector3d sightLine(double az, double el)
    {
        return Eigen::Vector3d(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));
    }

    Eigen::Matrix3d rotation(const Eigen::Vector3d &axis_unit, double angle)
    {
        return Eigen::AngleAxisd(angle, axis_unit).toRotationMatrix();
    }

    // ---- random cases (fixed seed) --------------------------------------------------------------
    struct Random {
        std::mt19937_64 engine{0x5EED20261229ULL};
        std::uniform_real_distribution<double> uniform{-1.0, 1.0};

        double in(double lo, double hi) { return lo + (hi - lo) * (0.5 * (uniform(engine) + 1.0)); }
        double signed01() { return uniform(engine); }
        Eigen::Vector3d unit()
        {
            Eigen::Vector3d v;
            do {
                v = Eigen::Vector3d(signed01(), signed01(), signed01());
            } while (v.squaredNorm() < 0.05 || v.squaredNorm() > 1.0);
            return v.normalized();
        }
        Eigen::Matrix3d rotation() { return ::rotation(unit(), in(0.0, M_PI)); }
        // A plant whose sight line keeps at least `min_projection` of its length on the plane.
        Plant plant(double min_projection, const Eigen::Vector3d *los = nullptr)
        {
            Plant p;
            p.R_b2n = rotation();
            p.rho = in(-80.0 * DEG, 80.0 * DEG);
            if (los == nullptr)
                return p;
            while (std::abs(los->dot(joint_axis(p))) > std::sqrt(1.0 - min_projection * min_projection)) {
                p.R_b2n = rotation();
                p.rho = in(-80.0 * DEG, 80.0 * DEG);
            }
            return p;
        }
    };

    // ---- the reference arithmetic (independent of the law) ---------------------------------------
    // The joint angle from the camera axis to the plane's point nearest the sight line, read as
    // the signed angle in the plane between an orthonormal basis built from the camera axis (a,
    // in the plane) and b = y x a: positive when the target is on the b side of the camera axis,
    // i.e. below it for a level camera (the camera must pitch down).
    double referenceJointAngle(const Eigen::Vector3d &c, const Eigen::Vector3d &y, const Eigen::Vector3d &los)
    {
        const double along = los.dot(y);
        const Eigen::Vector3d target = (los - along * y).normalized();
        const Eigen::Vector3d a = (c - c.dot(y) * y).normalized();
        const Eigen::Vector3d b = y.cross(a);
        return std::atan2(target.dot(b), target.dot(a));
    }

    double referenceError(const Plant &p, const Eigen::Vector3d &los)
    {
        return referenceJointAngle(camera_axis(p), joint_axis(p), los);
    }

    GimbalCommandInputs inputs(const Plant &p, const Eigen::Vector3d &los)
    {
        GimbalCommandInputs in;
        in.los = los;
        in.c = camera_axis(p);
        in.y_joint = joint_axis(p);
        return in;
    }

    // ---- the plant's step with the executor -------------------------------------------------------
    // Over dt the body turns by omega (world), the sight line is fixed; the executor holds the
    // camera's world orientation against the body's rotation ABOUT THE JOINT AXIS (the vendor
    // gimbal's lock on the vehicle, the simulator's world-held orientation) and applies the
    // command on top of it: the joint's body-relative angle moves by (rate - omega.y_joint) dt,
    // so the camera's rotation about the joint axis in the world is the command alone.
    void step(Plant &p, const Eigen::Vector3d &omega_world, double rate, double dt)
    {
        const double w = omega_world.norm();
        if (w > 0.0)
            p.R_b2n = rotation(omega_world / w, w * dt) * p.R_b2n;
        p.rho += (rate - omega_world.dot(joint_axis(p))) * dt;
    }

    // The joint angle read off the plant after the body (camera axis and joint axis with it, the
    // joint angle fixed) has been turned by omega * h: the error under the body's rotation alone.
    double errorUnderBodyRotation(const Plant &p, const Eigen::Vector3d &los, const Eigen::Vector3d &omega, double h)
    {
        Plant q = p;
        const double w = omega.norm();
        if (w > 0.0)
            q.R_b2n = rotation(omega / w, w * h) * p.R_b2n;
        return referenceError(q, los);
    }

    // The joint angle after the sight line moved by its own rate for h (its unit vector carried
    // along its velocity d(los)/dt, normalised).
    double errorUnderSightLineMotion(const Eigen::Vector3d &c, const Eigen::Vector3d &y,
                                     const Eigen::Vector3d &los, const Eigen::Vector3d &los_rate, double h)
    {
        return referenceJointAngle(c, y, (los + h * los_rate).normalized());
    }

    // The law with its error-rate bound off. The tests of the law's structure - the feed-forwards
    // as central differences, the first-order closed loop, the clamp of the sum - want
    // rate = gain x err + the feed-forwards; the bound itself is test 3b's, with the defaults.
    GimbalCommandParams unbounded()
    {
        GimbalCommandParams p;
        p.error_rate_max = 1e9;
        return p;
    }

    // ---- 1 ---------------------------------------------------------------------------------------
    void test_the_joint_angle()
    {
        Random rng;
        // the camera frame as the node derives it is the plant's: c = R_b2n c_b, y_joint = R_b2n e_y
        for (int k = 0; k < 200; ++k) {
            Plant p = rng.plant(0.0);
            const Eigen::Matrix3d R_b2c = camera_R_b2c(p.rho);
            near((R_b2c.transpose() * R_b2c - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff(), 0.0, 1e-15,
                 "R_b2c is orthonormal");
            near(R_b2c.determinant(), 1.0, 1e-15, "R_b2c is a rotation");
            near(camera_axis(p).dot(p.R_b2n * Eigen::Vector3d(std::cos(p.rho), 0.0, -std::sin(p.rho))), 1.0, 1e-15,
                 "the optical axis is R_b2n c_b");
            near((joint_axis(p) - p.R_b2n * EY).norm(), 0.0, 1e-15, "the joint axis is R_b2n e_y (the image-left axis)");
            near(camera_axis(p).dot(joint_axis(p)), 0.0, 1e-15, "the optical axis is perpendicular to the joint axis");
            const Eigen::Vector3d los = rng.unit();
            const double along = los.dot(joint_axis(p));
            if (1.0 - along * along < 0.04)
                continue;
            const GimbalCommandOutput out = gimbalPitchRateCommand(inputs(p, los), unbounded());
            require(out.ok, "a sight line with a projection of at least 0.2 is valid");
            near(out.err, referenceError(p, los), 1e-12, "the joint angle, random attitude / joint angle / sight line");
            near(out.rate, out.err * 3.0, 1e-15, "with no feed-forward the rate is the default gain times the error");
        }
        // the sight line in the plane: the error is the angle between the two, signed
        for (double delta : {-2.9, -1.0, -0.01, 0.01, 0.5, 2.9}) {
            Plant p = rng.plant(0.0);
            const Eigen::Vector3d y = joint_axis(p);
            const Eigen::Vector3d los = rotation(y, delta) * camera_axis(p);    // below the camera axis for delta > 0
            const GimbalCommandOutput out = gimbalPitchRateCommand(inputs(p, los), unbounded());
            require(out.ok, "in the plane the sight line is valid");
            near(out.err, delta, 1e-12, "the sight line in the plane: the error is the angle from the camera axis to it");
            require((out.rate > 0.0) == (delta > 0.0), "a positive rate turns the camera toward a target below it");
        }
        // the nearest point, not the sight line: with the azimuth off, the error is less than the
        // angle between the camera axis and the sight line
        {
            Plant p;                                  // level, camera on the body's x axis
            const Eigen::Vector3d los = sightLine(0.0, 60.0 * DEG);
            const Eigen::Vector3d c = camera_axis(p);
            const double total = std::acos(c.dot(los));
            const GimbalCommandOutput out = gimbalPitchRateCommand(inputs(p, los), unbounded());
            near(std::abs(out.err), total, 1e-12, "in the plane the nearest point is the sight line itself");
            // with the azimuth off, the nearest point is nearer than the sight line: the joint
            // angle is at most the total angle, and at least it minus the sight line's distance
            // from the plane
            const Eigen::Vector3d off = sightLine(40.0 * DEG, 30.0 * DEG);
            const GimbalCommandOutput out2 = gimbalPitchRateCommand(inputs(p, off), unbounded());
            const double total2 = std::acos(c.dot(off));
            require(std::abs(out2.err) <= total2 + 1e-12, "the joint angle is at most the angle to the sight line");
            require(std::abs(out2.err) >= total2 - std::asin(std::abs(off.dot(joint_axis(p)))) - 1e-12,
                    "and at most the sight line's distance from the plane nearer");
            require(std::abs(out2.err) < total2 - 0.1, "the nearest point is nearer than the sight line (30 deg up, 40 deg off)");
        }
    }

    // ---- 2 ---------------------------------------------------------------------------------------
    void test_the_signs()
    {
        // level body, camera axis at 80 deg elevation (the AIM pose: rho = -80 deg), the sight
        // line at 60 deg in the same azimuth: the camera is 20 deg above it
        Plant aim;
        aim.rho = -80.0 * DEG;
        near(std::asin(camera_axis(aim).z()), 80.0 * DEG, 1e-15, "the camera is at 80 deg elevation");
        const Eigen::Vector3d los60 = sightLine(0.0, 60.0 * DEG);
        // the defaults: gain x err = 60 deg/s is above the error-rate bound, so the command is the
        // bound - 15 deg/s DOWN towards the sight line. NO fade at the AIM pose: the first design
        // faded to 0 above 71.6 deg of camera elevation and deadlocked exactly there.
        GimbalCommandOutput out = gimbalPitchRateCommand(inputs(aim, los60), GimbalCommandParams{});
        require(out.ok, "the AIM pose is valid");
        near(out.err, 20.0 * DEG, 1e-15, "camera at 80 deg, sight line at 60 deg: the error is +20 deg");
        require(out.rate > 0.0, "a positive rate: the camera pitches down to the sight line");
        near(out.rate, kGimbalCommandErrorRateMax, 1e-15, "with the defaults the command is the bound (15 deg/s), not 0");
        // the bound off: the full proportional command
        out = gimbalPitchRateCommand(inputs(aim, los60), unbounded());
        near(out.rate, 60.0 * DEG, 1e-15, "NO fade at the AIM pose: the default gain 3 gives 3 x 20 deg = 60 deg/s");
        near(out.rate, 3.0 * out.err, 1e-15, "full strength: rate = gain x err, nothing else");
        // camera at 17 deg, sight line at 29 deg: the camera is 12 deg below it
        Plant low;
        low.rho = -17.0 * DEG;
        out = gimbalPitchRateCommand(inputs(low, sightLine(0.0, 29.0 * DEG)), unbounded());
        near(out.err, -12.0 * DEG, 1e-15, "camera at 17 deg, sight line at 29 deg: the error is -12 deg");
        require(out.rate < 0.0, "a negative rate: the camera pitches up to the sight line");
        near(out.rate, 3.0 * out.err, 1e-15, "full strength");
        // and the camera comes down in the plant: one step of the command lowers the elevation
        {
            Plant p = aim;
            const double rate = gimbalPitchRateCommand(inputs(aim, los60), unbounded()).rate;
            step(p, Eigen::Vector3d::Zero(), rate, 0.01);
            require(std::asin(camera_axis(p).z()) < 80.0 * DEG, "the command lowers the camera");
            require(std::abs(referenceError(p, los60)) < 20.0 * DEG, "... towards the sight line");
        }
    }

    // ---- 3b --------------------------------------------------------------------------------------
    // the error-rate bound: on gain x err alone, continuous where it stops binding, the
    // feed-forwards outside it, the overall clamp outside that; in the loop it turns the approach
    // into a constant-rate segment followed by the first-order tail
    void test_the_error_rate_bound()
    {
        near(kGimbalCommandErrorRateMax, 15.0 * DEG, 1e-15, "the bound is 15 deg/s");
        near(GimbalCommandParams{}.error_rate_max, kGimbalCommandErrorRateMax, 0.0, "the default parameter is the bound");
        Plant aim;
        aim.rho = -80.0 * DEG;
        const Eigen::Vector3d los60 = sightLine(0.0, 60.0 * DEG);
        // (a) gain x err = 60 deg/s above the bound: the command is exactly the bound, on the
        // side of the error (the camera 20 deg below the sight line is the sight line 20 deg past
        // the zenith, in the same vertical plane)
        GimbalCommandParams par;
        for (const Eigen::Vector3d &los : {los60, sightLine(0.0, 100.0 * DEG)}) {
            const GimbalCommandOutput out = gimbalPitchRateCommand(inputs(aim, los), par);
            require(out.ok && out.ff_los == 0.0 && out.ff_body == 0.0, "a still sight line and body: no feed-forward");
            near(std::abs(out.err), 20.0 * DEG, 1e-15, "20 deg of error on either side");
            require(out.rate == (out.err > 0.0 ? kGimbalCommandErrorRateMax : -kGimbalCommandErrorRateMax),
                    "above the bound the command is exactly the bound, on the side of the error");
        }
        // (b) continuous where it stops binding: at err = bound / gain (5 deg at gain 3) the bounded
        // and the unbounded commands are the same number; below it they are bit for bit, above it
        // the bounded one is the bound and the unbounded one asks for more
        for (double factor : {0.5, 0.9, 0.99, 1.0, 1.01, 1.1, 2.0}) {
            const double err = factor * kGimbalCommandErrorRateMax / par.gain;
            const Eigen::Vector3d los = sightLine(0.0, 80.0 * DEG - err);     // the camera at 80 deg, the sight line err below it
            const GimbalCommandInputs in = inputs(aim, los);
            const GimbalCommandOutput bounded = gimbalPitchRateCommand(in, par);
            const double free = gimbalPitchRateCommand(in, unbounded()).rate;
            require(std::abs(bounded.err - err) < 1e-12, "the error is the one asked for");
            if (factor < 1.0)
                require(bounded.rate == free, "below the bound the law is the unbounded one, bit for bit");
            else if (factor == 1.0)
                near(bounded.rate, free, 1e-15, "at the bound the two meet");
            else {
                require(bounded.rate == kGimbalCommandErrorRateMax, "above it: the bound");
                require(free > bounded.rate, "... and the unbounded law asks for more");
            }
        }
        // (c) the bound is on gain x err alone: the feed-forwards are added outside it, and the
        // overall clamp is outside that
        {
            GimbalCommandInputs in = inputs(aim, los60);
            in.los_rate = Eigen::Vector3d(0.3, -0.2, 0.1);
            in.omega_cmd = Eigen::Vector3d(0.5, 0.4, -0.2);
            par.body_ff = 1.0;
            const GimbalCommandOutput out = gimbalPitchRateCommand(in, par);
            const GimbalCommandOutput free = gimbalPitchRateCommand(in, unbounded());
            require(out.ok, "valid");
            require(out.ff_los == free.ff_los && out.ff_body == free.ff_body, "the bound does not touch the feed-forwards");
            require(out.rate == kGimbalCommandErrorRateMax + out.ff_los + out.ff_body,
                    "with 20 deg of error: the bound plus both feed-forwards, exactly");
            par.body_ff = 0.0;
            in.los_rate = 50.0 * Eigen::Vector3d(0.3, -0.2, 0.1);              // a feed-forward far past the clamp
            const GimbalCommandOutput big = gimbalPitchRateCommand(in, par);
            require(big.rate == std::clamp(kGimbalCommandErrorRateMax + big.ff_los, -kGimbalCommandRateMax, kGimbalCommandRateMax),
                    "the overall clamp is outside the bound");
            in.los_rate = Eigen::Vector3d::Zero();
            in.omega_cmd = Eigen::Vector3d::Zero();
            par.gain = 1e6;                                                     // a huge gain: the bound, not the clamp
            require(gimbalPitchRateCommand(in, par).rate == kGimbalCommandErrorRateMax,
                    "a huge gain stops at the bound with the feed-forwards at zero");
            par = GimbalCommandParams{};
        }
        // (d) in the loop: from 20 deg of error the camera turns at the bound until gain x err is
        // below it (5 deg at gain 3), then as (1 - gain dt)^n
        {
            Plant p = aim;
            const int steps = 400;
            std::vector<double> errs;
            for (int k = 0; k < steps; ++k) {
                const GimbalCommandOutput out = gimbalPitchRateCommand(inputs(p, los60), par);
                require(out.ok, "valid throughout");
                step(p, Eigen::Vector3d::Zero(), out.rate, 0.01);
                errs.push_back(referenceError(p, los60));
            }
            // 100 steps at 15 deg/s take 15 deg off the 20: 5 deg left, exactly at the bound
            near(errs[49], 20.0 * DEG - 50 * kGimbalCommandErrorRateMax * 0.01, 1e-12, "0.5 s: 7.5 deg off, the constant-rate segment");
            near(errs[99], 5.0 * DEG, 1e-12, "1.0 s: 5 deg left, where gain x err meets the bound");
            for (int k = 101; k < steps; ++k)
                near(errs[k], errs[100] * std::pow(1.0 - par.gain * 0.01, k - 100), 1e-12 * errs[100],
                     "... then the first-order tail from the error at the bound");
            require(std::abs(errs[100]) < 5.0 * DEG && errs.back() > 0.0 && errs.back() < 0.05 * DEG, "the tail closes without overshoot");
        }
    }

    // ---- 3 ---------------------------------------------------------------------------------------
    void test_the_closed_loop_is_first_order()
    {
        Random rng;
        for (double gain : {3.0, 10.0}) {
            for (double dt : {0.01, 0.001}) {
                const Eigen::Vector3d los = sightLine(0.3, 0.2);
                Plant p = rng.plant(0.6, &los);
                // start with the camera axis 0.4 rad off the sight line's projection, inside the plane
                {
                    const Eigen::Vector3d y = joint_axis(p);
                    const Eigen::Vector3d target = (los - los.dot(y) * y).normalized();
                    // a positive rotation about the joint axis pitches down (elevation minus the
                    // angle), so the camera 0.4 rad ABOVE the target is the target turned by -0.4
                    const Eigen::Vector3d c0 = (rotation(y, -0.4) * target).eval();
                    // the joint angle that puts the camera axis on c0: rho such that R_b2n c_b(rho) = c0
                    const Eigen::Vector3d c0_body = p.R_b2n.transpose() * c0;
                    p.rho = std::atan2(-c0_body.z(), c0_body.x());
                    near((camera_axis(p) - c0).norm(), 0.0, 1e-14, "the plant starts 0.4 rad off the target");
                }
                GimbalCommandParams par = unbounded();   // 0.4 rad x the gain is above the bound: 3b has it on
                par.gain = gain;
                const double err0 = referenceError(p, los);
                near(err0, 0.4, 1e-12, "the initial error");
                const int steps = static_cast<int>(std::lround(3.0 / dt));
                std::vector<double> errs;
                errs.reserve(steps);
                for (int k = 0; k < steps; ++k) {
                    const GimbalCommandOutput out = gimbalPitchRateCommand(inputs(p, los), par);
                    require(out.ok, "valid throughout");
                    step(p, Eigen::Vector3d::Zero(), out.rate, dt);
                    errs.push_back(referenceError(p, los));
                }
                // the exact Euler law: each step turns the camera by gain x err x dt towards the target
                for (int k = 0; k < steps; ++k) {
                    const double want = err0 * std::pow(1.0 - gain * dt, k + 1);
                    near(errs[k], want, 1e-9 * err0, "the error follows (1 - gain dt)^n exactly");
                    require(std::abs(errs[k]) <= std::abs(err0) * (1.0 + 1e-12), "the error never grows");
                }
                // the time constant read off the decay: 1 / gain, within the Euler step's own error
                // (dt / -ln(1 - gain dt) is 1.5 % (gain 3) / 5.1 % (gain 10) above 1 / gain at 100 Hz,
                // 0.1 % at 1 kHz)
                const double tol = (dt > 5e-3 ? 0.06 : 0.02) / gain;
                for (double t : {0.2, 0.5, 1.0, 2.0, 3.0}) {
                    const int k = static_cast<int>(std::lround(t / dt)) - 1;
                    const double tau = -t / std::log(errs[k] / err0);
                    near(tau, 1.0 / gain, tol, "the decay's time constant is 1 / gain");
                }
            }
        }
        // gain 0: the error does not move at all
        {
            const Eigen::Vector3d los = sightLine(0.3, 0.2);
            Plant p = rng.plant(0.6, &los);
            GimbalCommandParams par;
            par.gain = 0.0;
            const double err0 = referenceError(p, los);
            for (int k = 0; k < 300; ++k) {
                const GimbalCommandOutput out = gimbalPitchRateCommand(inputs(p, los), par);
                require(out.rate == 0.0, "gain 0 commands nothing");
                step(p, Eigen::Vector3d::Zero(), out.rate, 0.01);
            }
            require(referenceError(p, los) == err0, "gain 0: the error does not move");
        }
    }

    // ---- 4 ---------------------------------------------------------------------------------------
    void test_the_sight_line_rate_vector()
    {
        Random rng;
        for (int k = 0; k < 200; ++k) {
            const double az = rng.in(-M_PI, M_PI), el = rng.in(-88.0 * DEG, 88.0 * DEG);
            const double az_rate = rng.in(-3.0, 3.0), el_rate = rng.in(-3.0, 3.0);
            const double h = 1e-6;
            const Eigen::Vector3d got = losRateVector(az, el, az_rate, el_rate);
            const Eigen::Vector3d want = (sightLine(az + az_rate * h, el + el_rate * h) -
                                          sightLine(az - az_rate * h, el - el_rate * h)) / (2.0 * h);
            require((got - want).norm() <= 1e-9, "losRateVector is the central difference of the sight line");
            near(got.dot(sightLine(az, el)), 0.0, 1e-15, "the sight line's velocity is perpendicular to it");
            near(got.norm(), std::hypot(el_rate, az_rate * std::cos(el)), 1e-15,
                 "an azimuth rate turns the sight line at az_rate cos(el)");
        }
    }

    // ---- 5 ---------------------------------------------------------------------------------------
    void test_the_sight_line_feed_forward()
    {
        Random rng;
        const double h = 1e-6;
        for (int k = 0; k < 300; ++k) {
            const Eigen::Vector3d los = rng.unit();
            Plant p = rng.plant(0.3, &los);
            Eigen::Vector3d los_rate = Eigen::Vector3d(rng.in(-2.0, 2.0), rng.in(-2.0, 2.0), rng.in(-2.0, 2.0));
            if (k % 3 == 0)
                los_rate += 1.5 * joint_axis(p);      // a component along the joint axis, which the projection keeps
            if (k % 3 == 1)
                los_rate += 1.5 * camera_axis(p);     // ... and along the camera axis, which it drops
            GimbalCommandInputs in = inputs(p, los);
            in.los_rate = los_rate;
            const GimbalCommandOutput out = gimbalPitchRateCommand(in, unbounded());
            require(out.ok, "valid");
            const double cd = (errorUnderSightLineMotion(in.c, in.y_joint, los, los_rate, h) -
                               errorUnderSightLineMotion(in.c, in.y_joint, los, los_rate, -h)) / (2.0 * h);
            near(out.ff_los, cd, 1e-9 * std::max(1.0, std::abs(cd)),
                 "ff_los is the central difference of the error under the sight line's own motion");
            near(out.rate, std::clamp(3.0 * out.err + out.ff_los, -kGimbalCommandRateMax, kGimbalCommandRateMax), 1e-15,
                 "the rate is gain x err + ff_los");
            // the same motion written as azimuth / elevation rates of the sight line
            if (k % 2 == 0) {
                const double az = std::atan2(los.y(), los.x()), el = std::asin(std::clamp(los.z(), -1.0, 1.0));
                const Eigen::Vector3d rate_vec = losRateVector(az, el, 0.7, -0.4);
                in.los_rate = rate_vec;
                const GimbalCommandOutput out2 = gimbalPitchRateCommand(in, unbounded());
                const Eigen::Vector3d plus = sightLine(az + 0.7 * h, el - 0.4 * h), minus = sightLine(az - 0.7 * h, el + 0.4 * h);
                const double cd2 = (referenceJointAngle(in.c, in.y_joint, plus) - referenceJointAngle(in.c, in.y_joint, minus)) / (2.0 * h);
                near(out2.ff_los, cd2, 1e-9 * std::max(1.0, std::abs(cd2)),
                     "ff_los for a sight line moving in azimuth and elevation");
            }
        }
    }

    // in the loop: the sight line feed-forward against a moving target
    void test_the_sight_line_feed_forward_in_the_loop()
    {
        // a level camera on a target that moves in azimuth at 1.5 rad/s from an
        // azimuth offset of 0.3 rad (its projection on the camera plane rises as the offset
        // grows); with the feed-forward the camera axis stays on the projection, without it the
        // camera lags at ff_los / gain
        {
            const double az_rate = 1.5, el = 30.0 * DEG, daz0 = 0.3;
            double worst_with = 0.0, worst_without = 0.0, last_without = 0.0;
            for (int run = 0; run < 2; ++run) {
                Plant p;
                p.rho = -std::atan(std::tan(el) / std::cos(daz0));     // on the projection to start
                for (int k = 0; k < 50; ++k) {                          // 0.5 s at 100 Hz
                    const double az = daz0 + k * 0.01 * az_rate;
                    const Eigen::Vector3d los = sightLine(az, el);
                    GimbalCommandInputs in = inputs(p, los);
                    in.los_rate = run == 0 ? losRateVector(az, el, az_rate, 0.0) : Eigen::Vector3d::Zero();
                    const double rate = gimbalPitchRateCommand(in, unbounded()).rate;
                    step(p, Eigen::Vector3d::Zero(), rate, 0.01);
                    const double err = std::abs(referenceError(p, los));
                    if (run == 0)
                        worst_with = std::max(worst_with, err);
                    else {
                        worst_without = std::max(worst_without, err);
                        last_without = err;
                    }
                }
            }
            require(worst_with < 0.01, "with ff_los the camera stays on the moving target's projection");
            require(worst_without > 0.1 && last_without > 0.1, "without ff_los the camera lags the moving target");
        }
    }

    // ---- 6 ---------------------------------------------------------------------------------------
    void test_the_body_feed_forward()
    {
        Random rng;
        const double h = 1e-6;
        GimbalCommandParams par = unbounded();   // gain x err is compared with the feed-forward term here
        par.body_ff = 1.0;
        for (int k = 0; k < 300; ++k) {
            const Eigen::Vector3d los = rng.unit();
            Plant p = rng.plant(0.3, &los);
            const Eigen::Vector3d omega = Eigen::Vector3d(rng.in(-2.0, 2.0), rng.in(-2.0, 2.0), rng.in(-2.0, 2.0));
            GimbalCommandInputs in = inputs(p, los);
            in.omega_cmd = omega;
            const GimbalCommandOutput out = gimbalPitchRateCommand(in, par);
            require(out.ok, "valid");
            // under the body's rotation alone the camera axis and the joint axis turn with the
            // body: the error changes at ff_body PLUS the rotation about the joint axis (the
            // camera's own angle about the joint axis is carried by the body); that second term is
            // what the executor cancels, and the command must not contain it
            const double cd = (errorUnderBodyRotation(p, los, omega, h) - errorUnderBodyRotation(p, los, omega, -h)) / (2.0 * h);
            near(cd, out.ff_body - omega.dot(in.y_joint), 1e-9 * std::max(1.0, std::abs(cd)),
                 "the error's rate under the body's rotation is ff_body - omega.y_joint");
            // with body_ff 0 the body term is not even computed: the rate has none of it
            GimbalCommandParams off = unbounded();
            const GimbalCommandOutput out0 = gimbalPitchRateCommand(in, off);
            require(out0.ff_body == 0.0, "body_ff 0: no body feed-forward is computed");
            if (std::abs(3.0 * out.err) < kGimbalCommandRateMax && std::abs(3.0 * out.err + out.ff_body) < kGimbalCommandRateMax)
                near(out.rate - out0.rate, out.ff_body, 1e-15, "the rate differs by the body term alone");
            near(out0.rate, std::clamp(3.0 * out0.err + out0.ff_los, -kGimbalCommandRateMax, kGimbalCommandRateMax), 1e-15,
                 "without the body term the rate is gain x err + ff_los");
            near(out.rate, std::clamp(3.0 * out.err + out.ff_body, -kGimbalCommandRateMax, kGimbalCommandRateMax), 1e-15,
                 "the rate is gain x err + body_ff x ff_body");
        }
    }

    // ---- the body feed-forward on the thrust axis ---------------------------------------------------------
    // A rotation about the thrust axis with the camera on target: ff_body is exactly 0 - the
    // plane turns with the target, nothing for the joint to correct - for the camera 10/30/50 deg
    // off the thrust axis and banks 0/30/45 deg (and so is the body's rotation about the joint
    // axis, which the executor would cancel: nothing of this rotation reaches the joint).
    void test_the_body_feed_forward_on_the_thrust_axis()
    {
        GimbalCommandParams par;
        par.body_ff = 1.0;
        for (double off_axis : {10.0, 30.0, 50.0}) {
            for (double bank : {0.0, 30.0, 45.0}) {
                Plant p;
                p.rho = (off_axis - 90.0) * DEG;               // c_b = (sin a, 0, cos a): a off the thrust axis
                p.R_b2n = rotation(EX, bank * DEG);
                const Eigen::Vector3d c = camera_axis(p);
                near(c.dot(p.R_b2n * EZ), std::cos(off_axis * DEG), 1e-15, "the camera is off the thrust axis by a");
                const Eigen::Vector3d omega = p.R_b2n * EZ;   // 1 rad/s about the thrust axis
                GimbalCommandInputs in = inputs(p, c);          // on target
                in.omega_cmd = omega;
                const GimbalCommandOutput out = gimbalPitchRateCommand(in, par);
                require(out.ok, "valid");
                near(out.err, 0.0, 1e-15, "on target");
                near(out.ff_body, 0.0, 1e-15, "a rotation about the thrust axis with the camera on target: ff_body is exactly 0");
                near(out.rate, 0.0, 1e-15, "... and so is the command");
            }
        }
    }

    // ---- the body feed-forward in the loop -----------------------------------------------------------------
    // The body turns at 1 rad/s about a generic axis (a component about the joint
    // axis, which the executor cancels, and about both axes of the plane, which it does not),
    // the camera on target at the start. With body_ff 1 the command plus the executor's
    // stabilisation holds the error on target; with body_ff 0 the plane's turn carries the
    // target's projection away from the camera axis and the error grows (second order from an
    // on-target start: 0.055 rad after 1 s here against 0.0005 with the feed-forward).
    // The same at 100 Hz (the node's rate) and 1 kHz: the hold's residual is the Euler step's.
    void test_the_body_feed_forward_in_the_loop()
    {
        const Eigen::Vector3d omega_body = Eigen::Vector3d(1.0, 1.0, 1.0).normalized();
        for (double dt : {0.01, 0.001}) {
            for (double body_ff : {1.0, 0.0}) {
                Plant p;
                p.R_b2n = rotation(Eigen::Vector3d(1.0, -2.0, 0.5).normalized(), 1.1);
                p.rho = -60.0 * DEG;
                const Eigen::Vector3d los = camera_axis(p);    // on target
                GimbalCommandParams par2;
                par2.body_ff = body_ff;
                double peak_half = 0.0, peak_all = 0.0, final = 0.0;
                const int steps = static_cast<int>(std::lround(1.0 / dt));
                for (int k = 0; k < steps; ++k) {
                    const Eigen::Vector3d omega_world = p.R_b2n * omega_body;
                    GimbalCommandInputs in = inputs(p, los);
                    in.omega_cmd = omega_world;
                    const GimbalCommandOutput out = gimbalPitchRateCommand(in, par2);
                    require(out.ok, "valid throughout");
                    step(p, omega_world, out.rate, dt);
                    const double err = std::abs(referenceError(p, los));
                    if (k < steps / 2)
                        peak_half = std::max(peak_half, err);
                    peak_all = std::max(peak_all, err);
                    final = err;
                }
                if (body_ff == 1.0) {
                    require(peak_half < 1e-3, "body_ff 1: over 0.5 s the command plus the executor's stabilisation holds the error on target");
                    require(peak_all < 2e-3, "body_ff 1: ... and over 1 s");
                } else {
                    require(final > 0.03, "body_ff 0: the error grows under the body's rotation");
                }
            }
        }
    }

    // ---- 7 ---------------------------------------------------------------------------------------
    void test_the_row_offset()
    {
        // level body, camera axis at elevation e_c in azimuth 0 (the plane is the world's x-z
        // plane), sight line at elevation 60 deg and azimuth offset daz: the plane's nearest point
        // sits at atan(tan 60 / cos daz), above the sight line's elevation - the target is above
        // the image centre by that much - and the error is e_c minus that
        for (double e_c : {0.0, 17.0, 45.0}) {
            Plant p;
            p.rho = -e_c * DEG;
            for (double daz : {10.0, 20.0, 28.0, 45.0}) {
                const Eigen::Vector3d los = sightLine(daz * DEG, 60.0 * DEG);
                const GimbalCommandOutput out = gimbalPitchRateCommand(inputs(p, los), unbounded());
                const double row = std::atan(std::tan(60.0 * DEG) / std::cos(daz * DEG));
                require(row > 60.0 * DEG, "the nearest point is above the sight line's elevation");
                near(out.err, e_c * DEG - row, 1e-12, "err = e_c - atan(tan 60 / cos daz)");
            }
        }
    }

    // ---- the error is a property of the relative geometry alone -------------------------------------------
    void test_the_row_offset_is_frame_invariant()
    {
        // the error is a property of the relative geometry alone: a rigid rotation of body, camera
        // plane and sight line (a banked attitude carrying its camera and target) changes nothing
        Random rng;
        for (int k = 0; k < 100; ++k) {
            const Eigen::Vector3d los = sightLine(rng.in(-M_PI, M_PI), rng.in(-60.0, 60.0) * DEG);
            Plant p = rng.plant(0.3, &los);
            const Eigen::Matrix3d Q = rng.rotation();
            Plant q;
            q.R_b2n = Q * p.R_b2n;
            q.rho = p.rho;
            const GimbalCommandOutput a = gimbalPitchRateCommand(inputs(p, los), unbounded());
            const GimbalCommandOutput b = gimbalPitchRateCommand(inputs(q, Q * los), unbounded());
            require(a.ok && b.ok, "valid");
            near(b.err, a.err, 1e-12, "a rigid rotation of the whole configuration leaves the error alone");
            near(b.rate, a.rate, 1e-12, "... and the command");
            // the same camera (axis and joint axis) from a body pitched about the joint axis with
            // the joint compensating: the law reads the camera, not the body
            Plant r;
            r.R_b2n = p.R_b2n * rotation(EY, 0.7);
            r.rho = p.rho - 0.7;
            near((camera_axis(r) - camera_axis(p)).norm(), 0.0, 1e-15, "the same camera axis");
            near(gimbalPitchRateCommand(inputs(r, los), unbounded()).err, a.err, 1e-12,
                 "the same camera from another body attitude: the same error");
        }
        // the cone walk about the camera axis with the camera on target is not an error: the
        // plane turns with the camera axis, the target is still in it
        for (double beta : {10.0, 45.0, 90.0, 170.0}) {
            Plant p;
            p.rho = -35.0 * DEG;
            p.R_b2n = rotation(Eigen::Vector3d(0.2, 0.3, 0.9).normalized(), 0.8);
            const Eigen::Vector3d c = camera_axis(p);
            Plant q = p;
            q.R_b2n = rotation(c, beta * DEG) * p.R_b2n;
            near((camera_axis(q) - c).norm(), 0.0, 1e-15, "the camera axis is unchanged by a roll about it");
            const GimbalCommandOutput out = gimbalPitchRateCommand(inputs(q, c), unbounded());
            require(out.ok, "valid");
            near(out.err, 0.0, 1e-14, "a roll about the camera axis with the camera on target: no error");
        }
        // ... while the same roll with the sight line off the camera axis is one: the error of the
        // new plane, which is not the old one (the azimuth offset's row moves with the roll)
        {
            Plant p;
            p.rho = -20.0 * DEG;
            const Eigen::Vector3d los = sightLine(25.0 * DEG, 55.0 * DEG);
            const double err0 = gimbalPitchRateCommand(inputs(p, los), unbounded()).err;
            Plant q = p;
            q.R_b2n = rotation(camera_axis(p), 40.0 * DEG) * p.R_b2n;
            const double err1 = gimbalPitchRateCommand(inputs(q, los), unbounded()).err;
            near(err1, referenceError(q, los), 1e-12, "after the roll the error is the new plane's");
            require(std::abs(err1 - err0) > 0.1, "... which differs from the level plane's: the roll is not free when the sight line is off the axis");
        }
    }

    // ---- 8 ---------------------------------------------------------------------------------------
    void test_invalid_inputs()
    {
        Random rng;
        const Eigen::Vector3d los = sightLine(0.2, 0.3);
        Plant p = rng.plant(0.5, &los);
        const GimbalCommandInputs good = inputs(p, los);
        require(gimbalPitchRateCommand(good, unbounded()).ok, "the nominal case is valid");
        for (int field = 0; field < 5; ++field) {
            for (int bad = 0; bad < 2; ++bad) {
                const double value = bad == 0 ? NaN : std::numeric_limits<double>::infinity();
                for (int component = 0; component < 3; ++component) {
                    GimbalCommandInputs in = good;
                    Eigen::Vector3d *v[] = {&in.los, &in.los_rate, &in.c, &in.y_joint, &in.omega_cmd};
                    (*v[field])(component) = value;
                    const GimbalCommandOutput out = gimbalPitchRateCommand(in, unbounded());
                    require(!out.ok, "a non-finite input makes the command invalid");
                    require(out.rate == 0.0, "an invalid command's rate is exactly 0");
                    require(out.err == 0.0 && out.ff_los == 0.0 && out.ff_body == 0.0, "... with nothing else in it");
                }
            }
        }
        // the sight line beside the plane: within asin(0.98) of the joint axis
        const Eigen::Vector3d y = good.y_joint;
        const Eigen::Vector3d perp = good.c;                   // perpendicular to y
        for (double along : {1.0, 0.9999, 0.98, 0.9798, 0.9797, 0.9, 0.0}) {
            Eigen::Vector3d beside = along * y + std::sqrt(std::max(0.0, 1.0 - along * along)) * perp;
            GimbalCommandInputs in = good;
            in.los = beside;
            const GimbalCommandOutput out = gimbalPitchRateCommand(in, unbounded());
            if (along * along >= 1.0 - kGimbalCommandMinProjection * kGimbalCommandMinProjection) {
                require(!out.ok, "a sight line within asin(0.98) of the joint axis is invalid");
                require(out.rate == 0.0, "an invalid command's rate is exactly 0");
            } else {
                require(out.ok, "a sight line with a projection of at least 0.2 is valid");
                near(out.err, referenceJointAngle(in.c, in.y_joint, beside), 1e-12, "... with the joint angle");
            }
        }
        // the bound is kGimbalCommandMinProjection: 0.2, and asin(0.98) is the angle
        near(kGimbalCommandMinProjection, 0.2, 1e-15, "the projection bound");
        near(std::sqrt(1.0 - kGimbalCommandMinProjection * kGimbalCommandMinProjection), 0.979795897, 1e-8,
             "the bound is the sight line within asin(0.98) of the joint axis");
        // the other side of the joint axis, and the exact boundary from below
        {
            GimbalCommandInputs in = good;
            in.los = -0.999 * y + std::sqrt(1.0 - 0.998001) * perp;
            require(!gimbalPitchRateCommand(in, unbounded()).ok, "beside the plane on the other side: invalid");
        }
    }

    // ---- 9 ---------------------------------------------------------------------------------------
    void test_the_clamp()
    {
        near(kGimbalCommandRateMax, 600.0 * M_PI / 180.0, 1e-15, "the clamp is 600 deg/s in rad/s");
        near(kGimbalCommandRateMax, 10.471975511965977, 1e-15, "600 deg/s");
        GimbalCommandParams huge = unbounded();     // the bound off: the clamp of the sum is this test's subject
        huge.gain = 1e6;
        for (double elevation : {80.0, 17.0}) {
            Plant p;
            p.rho = -elevation * DEG;
            const Eigen::Vector3d los = sightLine(0.0, 60.0 * DEG);
            const GimbalCommandOutput out = gimbalPitchRateCommand(inputs(p, los), huge);
            require(out.ok, "valid");
            require(std::abs(out.rate) == kGimbalCommandRateMax, "a huge gain saturates at the clamp, exactly");
            require((out.rate > 0.0) == (out.err > 0.0), "... on the side of the error");
        }
        // the feed-forwards saturate too, and the clamp is not applied to the error or the terms
        Random rng;
        for (int k = 0; k < 100; ++k) {
            const Eigen::Vector3d los = rng.unit();
            Plant p = rng.plant(0.3, &los);
            GimbalCommandInputs in = inputs(p, los);
            in.los_rate = 50.0 * Eigen::Vector3d(rng.in(-1.0, 1.0), rng.in(-1.0, 1.0), rng.in(-1.0, 1.0));
            in.omega_cmd = 50.0 * Eigen::Vector3d(rng.in(-1.0, 1.0), rng.in(-1.0, 1.0), rng.in(-1.0, 1.0));
            GimbalCommandParams par = unbounded();
            par.gain = rng.in(0.0, 1e6);
            par.body_ff = 1.0;
            const GimbalCommandOutput out = gimbalPitchRateCommand(in, par);
            require(out.ok, "valid");
            require(std::abs(out.rate) <= kGimbalCommandRateMax, "the rate never exceeds the clamp");
            const double raw = par.gain * out.err + out.ff_los + par.body_ff * out.ff_body;
            near(out.rate, std::clamp(raw, -kGimbalCommandRateMax, kGimbalCommandRateMax), 1e-15,
                 "the rate is the clamp of the sum");
            require(std::abs(out.err) <= M_PI, "the error itself is never clamped");
        }
    }

    // ---- 10 --------------------------------------------------------------------------------------
    // the source of the reference: the observer's state, or the carried sight line
    void test_the_reference_source()
    {
        const double now = 1000.0;
        // (a) the observer valid, a box 0.1 s old: the observer's angles and rates
        {
            const GimbalCommandReference r = gimbalCommandReference(true, 0.5, 0.2, -0.3, 0.4, 9.0, 9.0, 9.0, 9.0,
                                                                   now, now - 0.1, false);
            require(r.valid && r.from_observer, "the observer's reference is valid and from the observer");
            near(r.az, 0.5, 0.0, "az"); near(r.el, 0.2, 0.0, "el");
            near(r.az_rate, -0.3, 0.0, "az_rate"); near(r.el_rate, 0.4, 0.0, "el_rate");
        }
        // (b) the observer not valid, a box 0.1 s old: the carried values
        {
            const GimbalCommandReference r = gimbalCommandReference(false, 0.5, 0.2, -0.3, 0.4, -1.5, 0.25, 0.75, -0.125,
                                                                   now, now - 0.1, false);
            require(r.valid && !r.from_observer, "the carried reference is valid and not from the observer");
            near(r.az, -1.5, 0.0, "az"); near(r.el, 0.25, 0.0, "el");
            near(r.az_rate, 0.75, 0.0, "az_rate"); near(r.el_rate, -0.125, 0.0, "el_rate");
        }
    }

    // ---- the reference's freshness -------------------------------------------------------------------------
    void test_the_reference_timeout()
    {
        const double now = 1000.0;
        // (c) the vision timeout: 0.499 s old valid, 0.501 s invalid; no box ever; a stale box
        // time; a NaN box time; a box time in the future; 0.3 s after the last box still valid
        for (double age : {0.0, 0.1, 0.3, 0.499}) {
            const GimbalCommandReference r = gimbalCommandReference(true, 0.1, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                                                   now, now - age, false);
            require(r.valid, "a box younger than the vision timeout is valid");
        }
        for (double age : {0.501, 0.6, 2.0, 10.0}) {
            const GimbalCommandReference r = gimbalCommandReference(true, 0.1, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                                                   now, now - age, false);
            require(!r.valid, "a box older than the vision timeout is invalid");
            require(!r.from_observer && r.az == 0.0 && r.el == 0.0, "an invalid reference carries nothing");
        }
        near(kGimbalCommandVisionTimeout, 0.5, 0.0, "the vision timeout is 0.5 s (the bridge's gimbal.los_timeout)");
        require(!gimbalCommandReference(true, 0.1, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, now, now - 10.0, false).valid,
                "no box and the last one 10 s ago: invalid");
        require(!gimbalCommandReference(true, 0.1, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, NaN, now - 0.1, false).valid,
                "a NaN now: invalid");
        // sticky across frames: the reference has no per-frame box flag, so a frame without a box
        // (the tracker's lost-target message) cannot drop the command - 0.3 s after the last box,
        // with the reference the carried sight line of that box, it is still valid and still the
        // observer's / the carried one (the node keeps the cache's carried sight line on such frames)
        for (int source = 0; source < 2; ++source) {
            const GimbalCommandReference r = source == 0
                ? gimbalCommandReference(true, 0.5, 0.2, -0.3, 0.4, 9.0, 9.0, 9.0, 9.0, now, now - 0.3, false)
                : gimbalCommandReference(false, 0.5, 0.2, -0.3, 0.4, -1.5, 0.25, 0.75, -0.125, now, now - 0.3, false);
            require(r.valid, "0.3 s after the last box the command is still valid");
            require(r.from_observer == (source == 0), "... from the source it had");
            near(r.az, source == 0 ? 0.5 : -1.5, 0.0, "az");
        }
        require(!gimbalCommandReference(true, 0.1, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, now, NaN, false).valid,
                "a NaN box time: invalid");
        require(!gimbalCommandReference(true, 0.1, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, now, now + 0.05, false).valid,
                "a box time in the future: invalid");
        require(!gimbalCommandReference(true, 0.1, 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, NaN, now - 0.1, false).valid,
                "a NaN now: invalid");
    }

    // ---- require_observer and the NaN reference -----------------------------------------------------------
    void test_the_reference_requirements()
    {
        const double now = 1000.0;
        // (d) require_observer: nothing before the observer is active, the observer's once it is
        {
            const GimbalCommandReference r = gimbalCommandReference(false, 0.5, 0.2, -0.3, 0.4, 9.0, 9.0, 9.0, 9.0,
                                                                   now, now - 0.1, true);
            require(!r.valid, "require_observer: no command before the observer is active");
            const GimbalCommandReference s = gimbalCommandReference(true, 0.5, 0.2, -0.3, 0.4, 9.0, 9.0, 9.0, 9.0,
                                                                   now, now - 0.1, true);
            require(s.valid && s.from_observer, "require_observer: the observer's command once it is active");
            near(s.az, 0.5, 0.0, "az"); near(s.el, 0.2, 0.0, "el");
        }
        // (e) a NaN reference is invalid whichever source it comes from
        for (int source = 0; source < 2; ++source) {
            for (int field = 0; field < 4; ++field) {
                double v[4] = {0.1, 0.2, 0.3, 0.4};
                v[field] = NaN;
                const GimbalCommandReference r = source == 0
                    ? gimbalCommandReference(true, v[0], v[1], v[2], v[3], 9.0, 9.0, 9.0, 9.0, now, now - 0.1, false)
                    : gimbalCommandReference(false, v[0], v[1], v[2], v[3], v[0], v[1], v[2], v[3], now, now - 0.1, false);
                require(!r.valid, "a NaN reference is invalid");
            }
        }
        // (f) sticky by construction: the function takes the observer's validity and the box's
        // arrival, nothing about whether the observer accepted the frame - a box 0.49 s old (past
        // the observer's own 0.3 s feed gate) with the observer active is still a valid command
        // from the observer's state
        {
            const GimbalCommandReference r = gimbalCommandReference(true, 0.5, 0.2, -0.3, 0.4, 9.0, 9.0, 9.0, 9.0,
                                                                   now, now - 0.49, false);
            require(r.valid && r.from_observer, "the command does not follow the observer's feed gate");
            near(r.az, 0.5, 0.0, "az");
        }
    }

    // ---- 11 --------------------------------------------------------------------------------------
    // the camera pose's age gate: nothing before the first /fpv/gimbal, fresh inside 0.1 s of its
    // arrival, not at or past it, never from the future, never on a NaN
    void test_the_pose_freshness()
    {
        near(kGimbalCommandPoseTimeout, 0.1, 0.0, "the pose timeout is 0.1 s (the bridge's gimbal.command_timeout)");
        const double now = 1000.0;
        require(!gimbalPoseFresh(now, NaN), "no pose ever (NaN): not fresh");
        require(!gimbalPoseFresh(now, std::numeric_limits<double>::infinity()), "an infinite arrival: not fresh");
        for (double age : {0.0, 0.005, 0.0999})
            require(gimbalPoseFresh(now, now - age), "a pose younger than the timeout is fresh");
        for (double age : {0.1, 0.1001, 0.11, 0.5, 10.0})
            require(!gimbalPoseFresh(now, now - age), "a pose at or past the timeout is not fresh");
        require(!gimbalPoseFresh(now, now + 0.001), "a pose dated in the future: not fresh");
        require(!gimbalPoseFresh(NaN, now), "a NaN now: not fresh");
        // the two timeouts are the bridge's own two: the command outlives no box by more than its
        // los_timeout and is computed on no pose older than its command_timeout
        require(kGimbalCommandPoseTimeout < kGimbalCommandVisionTimeout, "the pose is held to the tighter of the two");
    }
}

int main()
{
    const struct { const char *name; void (*fn)(); } tests[] = {
        {"the joint angle", test_the_joint_angle},
        {"the signs and the AIM pose", test_the_signs},
        {"the closed loop is first order", test_the_closed_loop_is_first_order},
        {"the error-rate bound", test_the_error_rate_bound},
        {"the sight line's rate vector", test_the_sight_line_rate_vector},
        {"the sight line feed-forward", test_the_sight_line_feed_forward},
        {"the sight line feed-forward in the loop", test_the_sight_line_feed_forward_in_the_loop},
        {"the body feed-forward", test_the_body_feed_forward},
        {"the body feed-forward on the thrust axis", test_the_body_feed_forward_on_the_thrust_axis},
        {"the body feed-forward in the loop", test_the_body_feed_forward_in_the_loop},
        {"the row offset", test_the_row_offset},
        {"the error is a property of the relative geometry alone", test_the_row_offset_is_frame_invariant},
        {"invalid inputs", test_invalid_inputs},
        {"the clamp", test_the_clamp},
        {"the reference's source", test_the_reference_source},
        {"the reference's freshness", test_the_reference_timeout},
        {"require_observer and the NaN reference", test_the_reference_requirements},
        {"the pose freshness", test_the_pose_freshness},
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
        std::printf("gimbal_command_test: ALL PASS\n");
    return failed ? 1 : 0;
}
