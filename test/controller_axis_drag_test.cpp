// The thrust-axis drag feed-forward (AdvancedHybridController::set_axis_drag_coeff, node parameter
// controller.axis_drag_coeff). Off (the default, and anything that is not finite and positive): the
// thrust command is what it was, whatever the craft's own velocity. On: the command adds
// coeff x v_up x |v_up| to the thrust MAGNITUDE alone - v_up is the ownship velocity's component
// along the MEASURED body up axis - so that a plant whose drag along that axis is coeff x v_up^2
// delivers the commanded acceleration up to its full thrust. The attitude reference, the stored
// commands and the launch boost are otherwise untouched.
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_axis_drag_test.cpp -o /tmp/cadr && /tmp/cadr
#include "../src/advanced_hybrid_controller.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>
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
            std::snprintf(buffer, sizeof(buffer), "%s (got %.6f, want %.6f)", message, got, want);
            throw std::runtime_error(buffer);
        }
    }

    constexpr double DEG = M_PI / 180.0;
    constexpr double G = 9.80665;
    constexpr double K_FWD = 2.5;
    constexpr double V_DES = 25.0;
    constexpr double A_LAT_MAX = 18.0;      // the observer's per-channel clamp
    constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
    constexpr double INF = std::numeric_limits<double>::infinity();
    // (m/s^2)/(m/s)^2 along the body up axis: the simulator plant's coefficient (four 0.1778 m
    // rotor discs, each counted four times over by the simulator's rotor drag factor, and the
    // body's top and bottom faces at the drag factor 1.3/4, per unit mass)
    constexpr double COEFF = 0.0396;
    // m/s^2, the simulator plant's full thrust: 4 x 22.76 N on 2 kg, times the air density ratio
    constexpr double T_MAX = 44.96;
    const double HALF_V = std::atan((960.0 / 1536.0) * std::tan(36.0 * DEG));
    const double HALF_H = std::atan((768.0 / 1536.0) * std::tan(36.0 * DEG));

    // The controller as the node configures it for the AirSim interceptor profile: the observer out
    // of its quarantine (vertical PN on, range valid), the push along the sight line at the profile's
    // speed-floor level, the launch boost never armed. `coeff` is the parameter under test.
    AdvancedHybridController controller(double coeff = 0.0, double v_des = V_DES)
    {
        AdvancedHybridController c(3.5, 5.0, 5.0, v_des, 65.0, HALF_V, HALF_H, 0.65, 12.0, true,
                                   M_PI / 2.0, 3.0, 5.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_a_z_slew(20.0);
        c.set_gimbal(true);
        c.set_g(G);
        c.set_vertical_climb(20.0, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(K_FWD, 4.0, 25.0, 0.0, 0.3, 15.0, 80.0);
        c.set_range_smooth_tc(0.3);
        c.set_terminal_arrival(1.4, 35.0);
        c.set_arrival_axial_cap(0.0, 4.0);
        c.set_terminal_speed_floor(23.0, 40.0, 0.6);
        c.set_scale_free_speed_laws(1.4554, 20.0, 34.0);
        c.set_turn_radius_cap_factor(1.0);
        c.set_axial_deadband(0.05);
        c.set_lateral_tilt_attenuation(65.0, 85.0);
        c.set_lateral_bank_attenuation(45.0, 60.0);
        c.set_gimbal_window(45.0, 0.5);
        c.set_max_yaw_rate(0.15);
        c.set_axial_along_los(true);
        c.set_axial_speed_floor_frac(0.8);
        c.set_axis_drag_coeff(coeff);
        return c;
    }

    // Body->world attitude: a craft pitched forward by `pitch` (its up axis tipped toward +x, the
    // target's side); world x ahead, z up, as the controller's.
    Eigen::Matrix3d attitude(double pitch)
    {
        return Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
    }

    // What one control tick is fed: the geometry (target dead ahead at r_xy, dz above), the speeds
    // the LAWS read (closing speed along the sight line, climb rate) and the two things the
    // feed-forward reads - the measured attitude and the ownship velocity in the world frame.
    struct Input {
        double r_xy = 40.0;     // m
        double dz = 30.0;       // m
        double closing = 12.0;  // m/s, own closing speed along the sight line
        double climb = 0.0;     // m/s, own climb rate
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        Eigen::Vector3d v_own = Eigen::Vector3d::Zero();
        bool quarantine = false;  // true: the observer still held (no scale-free range)
    };

    // A level craft on the collision course at 12 m/s: 30 m up at 40 m (36.87 deg), climbing at the
    // line's own rate (12 x 30/40 = 9 m/s). Its own velocity points along the sight line.
    Input on_course()
    {
        const double el = std::atan2(30.0, 40.0);
        Input in;
        in.climb = 12.0 * std::sin(el);
        in.v_own = Eigen::Vector3d(12.0 * std::cos(el), 0.0, in.climb);
        return in;
    }

    std::vector<double> tick(AdvancedHybridController &c, const Input &in, double t)
    {
        const Eigen::Vector3d relative(in.r_xy, 0.0, in.dz);
        const double los_el = std::atan2(in.dz, in.r_xy);
        LesoInput leso;
        leso.backend = true;
        leso.active = !in.quarantine;
        leso.vertical_pn = !in.quarantine;
        leso.el_along_los = true;
        leso.lam_el = los_el;
        leso.range_valid = !in.quarantine;
        return c.compute_control(in.R, 0.0, 0.0, relative, Eigen::Vector3d::Zero(), los_el, t,
                                 in.closing, 0.0, in.climb, 0.0, 0.0, Eigen::Vector3d::Zero(),
                                 los_el, false, false, leso, in.v_own);
    }

    // The commands of two controllers fed the same tick once the slews have settled: [0] carries the
    // feed-forward at `coeff`, [1] has none.
    std::pair<std::vector<double>, std::vector<double>> twins(const Input &in, double coeff)
    {
        auto with = controller(coeff), without = controller();
        for (int i = 0; i < 150; ++i) {
            (void)tick(with, in, 10.0 + i * 0.01);
            (void)tick(without, in, 10.0 + i * 0.01);
        }
        return {tick(with, in, 11.5), tick(without, in, 11.5)};
    }

    double feed_forward(const Input &in, double coeff)
    {
        const auto pair = twins(in, coeff);
        return pair.first[0] - pair.second[0];
    }

    // ---- closed loop ------------------------------------------------------------------------------
    // A point mass in the vertical plane (x ahead, z up) under the simulator's plant. The controller's
    // thrust is delivered along the craft's own up axis, which follows the attitude reference through
    // a first-order lag (the attitude loop); aerodynamic drag on the body's faces is quadratic in the
    // craft's speed component along each axis, `plant_drag` along the up axis and `nose_ratio` of it
    // along the nose axis (a tenth in the plant); the thrust saturates at the plant's full thrust. The
    // elevation law
    // is the textbook one built from the true geometry each tick, clamped as the observer clamps its
    // channels. Returns the state at `stop_xy` of horizontal range, flying from rest toward a target
    // 45 m up and 60 m ahead (36.9 deg).
    struct Pass {
        double zem = NaN;           // m, vertical offset from the target at the horizontal passage, straight on
        double speed = NaN;         // m/s, own speed there
        double closing = NaN;       // m/s, own speed along the final sight line there
        double climb = NaN;         // m/s, climb rate there
        double max_below = NaN;     // m, furthest below the straight launch-to-target line
        double min_below = NaN;     // m, ...and the least below it (negative: above it)
        double saturation_s = NaN;  // s, time spent at the plant's full thrust
    };
    Pass fly(double plant_drag, double coeff, double lag_s, double stop_xy = 5.0, double nose_ratio = 0.1)
    {
        auto c = controller(coeff);
        const double x_t = 60.0, z_t = 45.0, dt = 0.005;
        double x = 0.0, z = 0.0, vx = 0.0, vz = 0.0, pitch = 0.0, saturation_s = 0.0;
        Pass p;
        double max_below = -1e9, min_below = 1e9;
        for (int i = 1; i <= 4000; ++i) {
            Input in;
            in.r_xy = x_t - x;
            in.dz = z_t - z;
            in.closing = vx * in.r_xy + vz * in.dz;            // divided by the range below
            const double range = std::sqrt(in.r_xy * in.r_xy + in.dz * in.dz);
            in.closing /= range;
            in.climb = vz;
            in.R = attitude(pitch);
            in.v_own = Eigen::Vector3d(vx, 0.0, vz);
            const double el = std::atan2(in.dz, in.r_xy);
            const double v_perp = vx * std::sin(el) - vz * std::cos(el);      // turns the sight line up
            LesoInput leso;
            leso.backend = true;
            leso.active = true;
            leso.vertical_pn = true;
            leso.el_along_los = true;
            leso.lam_el = el;
            leso.range_valid = true;
            leso.a_el = std::clamp(5.0 * std::max(in.closing, 6.0) * v_perp / range, -A_LAT_MAX, A_LAT_MAX);
            const auto cmd = c.compute_control(in.R, 0.0, 0.0, Eigen::Vector3d(in.r_xy, 0.0, in.dz),
                                               Eigen::Vector3d::Zero(), el, i * dt, in.closing, 0.0, in.climb,
                                               0.0, 0.0, Eigen::Vector3d::Zero(), el, false, false, leso,
                                               in.v_own);
            pitch += (c.last_debug_.tilt_fwd - pitch) * dt / lag_s;
            const double thrust = std::min(cmd[0], T_MAX);
            saturation_s += (cmd[0] >= T_MAX) ? dt : 0.0;
            const double su = std::sin(pitch), cu = std::cos(pitch);
            const double v_up = vx * su + vz * cu, v_nose = vx * cu - vz * su;
            const double d_up = plant_drag * v_up * std::abs(v_up);
            const double d_nose = nose_ratio * plant_drag * v_nose * std::abs(v_nose);
            const double ax = thrust * su - d_up * su - d_nose * cu;
            const double az = thrust * cu - d_up * cu + d_nose * su - G;
            vx += ax * dt;
            vz += az * dt;
            x += vx * dt;
            z += vz * dt;
            const double below = z_t * (1.0 - in.r_xy / x_t) - z;                // > 0: below the straight line
            max_below = std::max(max_below, below);
            min_below = std::min(min_below, below);
            if (in.r_xy <= stop_xy) {
                p.zem = (z - z_t) + vz * (in.r_xy / std::max(vx, 1e-6));
                p.speed = std::sqrt(vx * vx + vz * vz);
                p.closing = in.closing;
                p.climb = vz;
                p.max_below = max_below;
                p.min_below = min_below;
                p.saturation_s = saturation_s;
                return p;
            }
        }
        return p;
    }

    void report(const char *name, const Pass &p)
    {
        std::printf("%-34s vertical offset at passage %+.2f m, speed %.1f m/s (%.1f along the sight line), climb %.1f m/s, "
                    "below the straight line %.2f .. %.2f m, %.2f s at full thrust\n",
                    name, p.zem, p.speed, p.closing, p.climb, p.min_below, p.max_below, p.saturation_s);
    }
}

int main()
{
    // ---- 1. off by default: the command does not read the craft's own velocity --------------------
    {
        Input in = on_course();
        in.v_own(2) += 8.0;                     // climbing 8 m/s faster than the sight line asks: along the up axis
        auto raw = controller();
        auto twin = twins(in, 0.0);
        for (int i = 0; i < 150; ++i)
            (void)tick(raw, in, 10.0 + i * 0.01);
        const auto cmd = tick(raw, in, 11.5);
        for (std::size_t i = 0; i < cmd.size(); ++i)
            require(cmd[i] == twin.second[i], "off: the command is the former one, bit for bit");
        near(feed_forward(in, 0.0), 0.0, 1e-12, "off: nothing is added");
        near(cmd[0], raw.last_debug_.a_z_final + G, 1e-9, "off: a level craft's thrust is its vertical command and its weight");

        // the class's own default, in a controller that was never given the setter
        const double HALF_V_ = HALF_V, HALF_H_ = HALF_H;
        AdvancedHybridController fresh(3.5, 5.0, 5.0, V_DES, 65.0, HALF_V_, HALF_H_, 0.65, 12.0, true,
                                       M_PI / 2.0, 3.0, 5.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        fresh.set_axial_deadband(0.05);
        fresh.set_g(G);
        for (int i = 0; i < 150; ++i)
            (void)tick(fresh, in, 10.0 + i * 0.01);
        const auto fresh_cmd = tick(fresh, in, 11.5);
        near(fresh_cmd[0], fresh.last_debug_.a_z_final + G, 1e-9, "the default is off: a fresh controller adds nothing");
    }

    // ---- 2. on: the speed along the up axis, squared; the coefficient, linear --------------------
    {
        Input in = on_course();
        in.v_own = Eigen::Vector3d(0.0, 0.0, 10.0);
        in.closing = 10.0 * std::sin(std::atan2(30.0, 40.0));
        in.climb = 10.0;
        const double ff10 = feed_forward(in, COEFF);
        near(ff10, COEFF * 100.0, 1e-9, "on: 10 m/s along the up axis adds coeff x 100");
        in.v_own(2) = 20.0;
        near(feed_forward(in, COEFF), COEFF * 400.0, 1e-9, "on: 20 m/s add coeff x 400");
        near(feed_forward(in, COEFF), 4.0 * ff10, 1e-9, "on: quadratic in the speed");
        near(feed_forward(in, 0.5 * COEFF), 0.5 * COEFF * 400.0, 1e-9, "on: linear in the coefficient");
        // it is on top of whatever the laws ask: another vertical command changes the base, not the addition
        const auto on_line = twins(in, COEFF);
        Input quicker = in;                     // the laws see 24 m/s of closure: a smaller push, another vertical command
        quicker.closing = 24.0;
        const auto pair = twins(quicker, COEFF);
        require(std::abs(pair.second[0] - on_line.second[0]) > 1.0, "test geometry: the vertical command differs");
        near(pair.first[0] - pair.second[0], COEFF * 400.0, 1e-9, "on: the same addition on top of another vertical command");
    }

    // ---- 3. it is the component along the MEASURED body up axis ----------------------------------
    {
        const double pitch = 40.0 * DEG, speed = 30.0;
        Input level = on_course();
        level.v_own = Eigen::Vector3d(speed, 0.0, 0.0);          // level, flying straight ahead
        level.closing = speed * std::cos(std::atan2(30.0, 40.0));
        level.climb = 0.0;
        near(feed_forward(level, COEFF), 0.0, 1e-12, "a level craft's speed along its nose adds nothing");
        Input side = level;
        side.v_own = Eigen::Vector3d(0.0, speed, 0.0);           // sliding sideways
        near(feed_forward(side, COEFF), 0.0, 1e-12, "nor does speed along the body's lateral axis");

        Input tipped = level;                                    // pitched forward 40 deg, flying straight ahead
        tipped.R = attitude(pitch);
        near(tipped.R.col(2).dot(tipped.v_own), speed * std::sin(pitch), 1e-12, "test geometry: the up axis sees speed x sin(pitch)");
        near(feed_forward(tipped, COEFF), COEFF * std::pow(speed * std::sin(pitch), 2), 1e-9,
             "pitched: speed x sin(pitch) along the up axis");

        Input along = level;                                     // pitched forward 40 deg, moving along its own up axis
        along.R = attitude(pitch);
        along.v_own = 25.0 * along.R.col(2);                      // 25 m/s along it
        near(feed_forward(along, COEFF), COEFF * 625.0, 1e-9, "moving along the up axis: its full speed, at any attitude");

        Input sinking = on_course();                             // level, sinking along its up axis: the drag helps
        sinking.v_own = Eigen::Vector3d(0.0, 0.0, -10.0);
        sinking.closing = -10.0 * std::sin(std::atan2(30.0, 40.0));
        sinking.climb = -10.0;
        near(feed_forward(sinking, COEFF), -COEFF * 100.0, 1e-9, "sinking along the up axis: the thrust is reduced by the drag");
    }

    // ---- 4. the magnitude alone -----------------------------------------------------------------------
    {
        Input in = on_course();
        in.v_own = Eigen::Vector3d(0.0, 0.0, 25.0);
        in.closing = 25.0 * std::sin(std::atan2(30.0, 40.0));
        in.climb = 25.0;
        auto with = controller(COEFF), without = controller();
        for (int i = 0; i < 150; ++i) {
            (void)tick(with, in, 10.0 + i * 0.01);
            (void)tick(without, in, 10.0 + i * 0.01);
        }
        const auto a = tick(with, in, 11.5), b = tick(without, in, 11.5);
        require(a[0] > b[0] + 1.0, "test geometry: the thrust differs");
        for (std::size_t i = 1; i < a.size(); ++i)
            require(a[i] == b[i], "the attitude commands are the former ones, bit for bit");
        near(with.last_debug_.a_fwd, without.last_debug_.a_fwd, 0.0, "the axial command is unchanged");
        near(with.last_debug_.a_z, without.last_debug_.a_z, 0.0, "the vertical command is unchanged");
        near(with.last_debug_.a_z_final, without.last_debug_.a_z_final, 0.0, "...as commanded to the thrust");
        near(with.last_debug_.tilt_fwd, without.last_debug_.tilt_fwd, 0.0, "the attitude reference is unchanged");
        near(with.last_debug_.tilt_left, without.last_debug_.tilt_left, 0.0, "...both axes");
        near(with.last_debug_.v_des_eff, without.last_debug_.v_des_eff, 0.0, "the speed demand is unchanged");
        near(with.last_debug_.a_along, without.last_debug_.a_along, 0.0, "the elevation law's along-LOS part is unchanged");
    }

    // ---- 5. a velocity that is not finite adds nothing -------------------------------------------------
    {
        const Input in = on_course();
        const double base = twins(in, 0.0).second[0];
        for (const Eigen::Vector3d &v : {Eigen::Vector3d(NaN, NaN, NaN), Eigen::Vector3d(12.0, NaN, 9.0),
                                         Eigen::Vector3d(0.0, 0.0, INF), Eigen::Vector3d(0.0, 0.0, -INF)}) {
            Input bad = in;
            bad.v_own = v;
            const auto pair = twins(bad, COEFF);
            require(std::isfinite(pair.first[0]), "a non-finite velocity leaves the thrust finite");
            near(pair.first[0], base, 1e-12, "a non-finite velocity adds nothing");
        }
    }

    // ---- 6. the coefficient's validation: nothing but a finite positive value switches it on ----------------
    {
        Input in = on_course();
        in.v_own = Eigen::Vector3d(0.0, 0.0, 20.0);
        in.closing = 20.0 * std::sin(std::atan2(30.0, 40.0));
        in.climb = 20.0;
        for (double coeff : {0.0, -COEFF, NaN, INF, -INF})
            near(feed_forward(in, coeff), 0.0, 1e-12, "zero, negative or non-finite: off");
        near(feed_forward(in, 1e-9), 1e-9 * 400.0, 1e-12, "any positive value: on");
    }

    // ---- 7. the thrust clamp still holds ----------------------------------------------------------------
    {
        Input fast = on_course();
        fast.v_own = Eigen::Vector3d(0.0, 0.0, 40.0);           // coeff x 1600 = 63 m/s^2
        fast.closing = 40.0 * std::sin(std::atan2(30.0, 40.0));
        fast.climb = 40.0;
        near(twins(fast, COEFF).first[0], 50.0, 1e-9, "the upper clamp holds");
        Input sinking = on_course();
        sinking.v_own = Eigen::Vector3d(0.0, 0.0, -25.0);       // -24.8 m/s^2, more than the laws ask
        sinking.closing = -25.0 * std::sin(std::atan2(30.0, 40.0));
        sinking.climb = -25.0;
        require(twins(sinking, 0.0).second[0] < COEFF * 625.0, "test geometry: the reduction is larger than the base thrust");
        near(twins(sinking, COEFF).first[0], 2.0, 1e-9, "the lower clamp holds");
    }

    // ---- 8. the launch boost: the held thrust too is delivered net of the drag ---------------------------
    // A ground launch whose latch never opens (no accelerometer, exit speed and timeout out of
    // reach): the boost holds 4 g along the launch axis, a level one here, while the craft is
    // already moving 10 m/s along it.
    {
        const auto boost = [&](double coeff) {
            auto c = controller(coeff);
            c.set_launch_boost(4.0, 100.0, 100.0);
            c.begin_ground_launch();
            Input in;
            in.r_xy = 80.0;
            in.dz = 46.7;
            in.closing = 10.0;
            in.climb = 10.0;
            in.v_own = Eigen::Vector3d(0.0, 0.0, 10.0);
            in.quarantine = true;
            for (int i = 0; i < 150; ++i)
                (void)tick(c, in, 10.0 + i * 0.01);
            require(c.launch_boost_active(), "test geometry: the boost is still running");
            return tick(c, in, 11.5);
        };
        const auto with = boost(COEFF), without = boost(0.0);
        near(without[0], 4.0 * G, 1e-9, "boost: 4 g along the launch axis");
        near(with[0] - without[0], COEFF * 100.0, 1e-9, "boost: plus the drag along that axis");
    }

    // ---- 9. closed loop on the simulator's plant --------------------------------------------------------
    {
        // with the plant's own coefficient the commanded acceleration is delivered: the flight is the
        // drag-free one (the thrust saturating nowhere in this geometry)
        const Pass free = fly(0.0, 0.0, 0.25, 5.0, 0.0);
        const Pass delivered = fly(COEFF, COEFF, 0.25, 5.0, 0.0);
        report("no drag", free);
        report("up-axis drag, feed-forward on", delivered);
        require(free.speed > 20.0, "test geometry: the laws bring the craft to their demand");
        near(delivered.speed, free.speed, 0.05, "on: the passage speed is the drag-free one");
        near(delivered.zem, free.zem, 0.05, "on: the vertical offset at the passage is the drag-free one");
        near(delivered.max_below, free.max_below, 0.05, "on: so is the track of the line");

        // without it the same drag costs more than 3 m/s at the passage
        const Pass uncorrected = fly(COEFF, 0.0, 0.25, 5.0, 0.0);
        report("up-axis drag, no feed-forward", uncorrected);
        require(uncorrected.speed < free.speed - 3.0, "off: the plant's drag costs more than 3 m/s at the passage");
        require(std::isfinite(uncorrected.speed), "test geometry: the craft gets there");

        // the coefficient must be the plant's own: half of it leaves half the drag, twice it over-thrusts
        const Pass half = fly(COEFF, 0.5 * COEFF, 0.25, 5.0, 0.0), twice = fly(COEFF, 2.0 * COEFF, 0.25, 5.0, 0.0);
        report("up-axis drag, half the coefficient", half);
        report("up-axis drag, twice the coefficient", twice);
        require(half.speed < delivered.speed - 0.3, "half the coefficient: slower than the drag-free passage");
        require(twice.speed > delivered.speed + 0.3, "twice the coefficient: faster than the drag-free passage");

        // the whole plant (the nose axis's drag is not fed forward, the loops carry it)
        const Pass plant_off = fly(COEFF, 0.0, 0.25), plant_on = fly(COEFF, COEFF, 0.25);
        report("the plant's drag, no feed-forward", plant_off);
        report("the plant's drag, feed-forward on", plant_on);
        require(plant_on.speed > plant_off.speed + 3.0, "on: the passage is more than 3 m/s faster than without the feed-forward");
        require(plant_on.max_below < plant_off.max_below, "on: it holds its line better than without the feed-forward");
        require(std::isfinite(plant_on.zem) && std::abs(plant_on.zem) < 1.5, "on: at the 5 m mark the craft is on the target, straight on");
        require(plant_on.zem < 0.5, "on: not from above");

        // the plant's full thrust is the bound: a demand the plant cannot hold is not reached, feed-forward or not
        require(fly(2.0 * COEFF, 2.0 * COEFF, 0.25).saturation_s > 0.5, "test geometry: twice the drag saturates the plant");
        require(fly(2.0 * COEFF, 2.0 * COEFF, 0.25).speed < free.speed, "on: the full thrust bounds what is delivered");
    }

    std::printf("controller_axis_drag_test: ALL PASS\n");
    return 0;
}
