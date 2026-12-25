// The axial push along the three-dimensional sight line (AdvancedHybridController::set_axial_along_los).
// Off (the default): a_fwd is horizontal, along the sight line's azimuth. On, while the target is
// above the craft, a positive a_fwd (a push) is split: a_fwd*cos(los_el) stays horizontal and
// a_fwd*sin(los_el) joins the vertical command before its slew, so
// accelerating toward an elevated target also builds the climb rate its collision course needs and
// the thrust axis leans toward the target; in the launch quarantine the standing start's and the
// ground launch's climb bounds then hold the cascade on the line's own climb rate (no lead), with
// the upward half on top of the cascade. A brake, a target below, level, or without a finite sight-line elevation: the former horizontal
// command.
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_axial_along_los_test.cpp -o /tmp/caal && /tmp/caal
#include "../src/advanced_hybrid_controller.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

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
    const double HALF_V = std::atan((960.0 / 1536.0) * std::tan(36.0 * DEG));
    const double HALF_H = std::atan((768.0 / 1536.0) * std::tan(36.0 * DEG));
    const double NaN = std::numeric_limits<double>::quiet_NaN();

    // The controller as the node configures it for the AirSim interceptor profile, with the
    // observer out of its quarantine (vertical PN on, range valid) and the launch boost never
    // armed: the axial and vertical channels alone shape the commands here.
    AdvancedHybridController controller(bool axial_along_los, double v_des = V_DES, double floor_frac = 0.0)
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
        c.set_axial_along_los(axial_along_los);
        c.set_axial_speed_floor_frac(floor_frac);
        return c;
    }

    struct State {
        double r_xy = 40.0;     // m, horizontal range, the target dead ahead (+x)
        double dz = 30.0;       // m, the target's height above the craft
        double v_xy = 12.0;     // m/s, own horizontal speed along the sight line
        double v_z = 0.0;       // m/s, own climb rate
        double a_el = 0.0;      // m/s^2, the elevation law's command
        bool finite_el = true;  // false: no sight-line elevation this tick
        bool quarantine = false;  // true: the observer still held, the cascade flies the climb
        bool has_own_velocity = true;
    };

    // One tick of a level craft whose pitch gimbal looks at the target (its boresight elevation is
    // the sight-line elevation, as a tracking gimbal's is).
    std::vector<double> tick(AdvancedHybridController &c, const State &s, double t)
    {
        const Eigen::Vector3d relative(s.r_xy, 0.0, s.dz);
        const double los_el = s.finite_el ? std::atan2(s.dz, s.r_xy) : NaN;
        LesoInput leso;
        leso.backend = true;
        leso.active = !s.quarantine;
        leso.vertical_pn = !s.quarantine;
        leso.el_along_los = true;
        leso.a_el = s.a_el;
        leso.lam_el = los_el;
        leso.range_valid = !s.quarantine;                // the quarantine: no scale-free range yet
        const Eigen::Vector3d v_own = s.has_own_velocity ? Eigen::Vector3d(s.v_xy, 0.0, s.v_z)
                                                         : Eigen::Vector3d(NaN, NaN, NaN);
        return c.compute_control(Eigen::Matrix3d::Identity(), 0.0, 0.0, relative, Eigen::Vector3d::Zero(),
                                 los_el, t, s.v_xy, 0.0, s.v_z, 0.0, 0.0, Eigen::Vector3d::Zero(),
                                 s.finite_el ? los_el : NaN, false, false, leso, v_own);
    }

    // The commands once the slews have settled on this state (150 ticks at 100 Hz).
    void settle(AdvancedHybridController &c, const State &s)
    {
        for (int i = 0; i < 150; ++i)
            (void)tick(c, s, 10.0 + i * 0.01);
    }

    // A point mass flying the commanded accelerations through a first-order lag (the attitude
    // response), from rest toward a stationary target; `drag` scales the plant's quadratic drag. The elevation law is the
    // textbook one built from the true geometry each tick: a_el = N x closing speed x LOS elevation
    // rate, clamped as the observer clamps its channels. Returns the state at `stop_xy` of
    // horizontal range.
    struct Pass {
        double zem = NaN;           // m, vertical offset from the target at the horizontal passage, straight on
        double el_deg = NaN;        // deg, sight-line elevation there
        double speed = NaN;         // m/s, own speed there
        double max_below = NaN;     // m, furthest below the straight launch-to-target line
        double min_below = NaN;     // m, ...and the least below it (negative: above it)
        double climb = NaN;         // m/s, climb rate there
    };
    Pass fly(bool axial_along_los, double lag_s, double stop_xy = 5.0, double drag = 0.0)
    {
        auto c = controller(axial_along_los);
        const double x_t = 60.0, z_t = 45.0, dt = 0.01;
        double x = 0.0, z = 0.0, vx = 0.0, vz = 0.0, ah = 0.0, az = 0.0;
        Pass p;
        double max_below = -1e9, min_below = 1e9;
        for (int i = 1; i <= 1500; ++i) {
            State s;
            s.r_xy = x_t - x;
            s.dz = z_t - z;
            s.v_xy = vx;
            s.v_z = vz;
            const double el = std::atan2(s.dz, s.r_xy);
            const double range = std::sqrt(s.r_xy * s.r_xy + s.dz * s.dz);
            const double v_perp = vx * std::sin(el) - vz * std::cos(el);      // turns the sight line up
            const double closing = vx * std::cos(el) + vz * std::sin(el);
            s.a_el = std::clamp(5.0 * std::max(closing, 6.0) * v_perp / range, -A_LAT_MAX, A_LAT_MAX);
            (void)tick(c, s, i * dt);
            const double split = axial_along_los ? std::max(std::cos(el), 0.0) : 1.0;
            const double ah_cmd = c.last_debug_.a_fwd * split + c.last_debug_.a_along;
            const double az_cmd = c.last_debug_.a_z;
            ah += (ah_cmd - ah) * dt / lag_s;
            az += (az_cmd - az) * dt / lag_s;
            // drag: quadratic along the craft's up axis (strong: the propeller discs) and much
            // weaker along its nose axis - the simulator's plant, scaled
            const double vh_along = vx * std::cos(el) + vz * std::sin(el);
            vx += (ah - drag * 0.2 * vh_along * std::abs(vh_along) * std::cos(el)) * dt;
            vz += (az - drag * vz * std::abs(vz)) * dt;
            x += vx * dt;
            z += vz * dt;
            const double below = z_t * (1.0 - s.r_xy / x_t) - z;                // > 0: below the straight line
            max_below = std::max(max_below, below);
            min_below = std::min(min_below, below);
            if (s.r_xy <= stop_xy) {
                p.zem = (z - z_t) + vz * (s.r_xy / std::max(vx, 1e-6));
                p.el_deg = el / DEG;
                p.speed = std::sqrt(vx * vx + vz * vz);
                p.climb = vz;
                p.max_below = max_below;
                p.min_below = min_below;
                return p;
            }
        }
        return p;
    }

    void report(const char *name, const Pass &p)
    {
        std::printf("%-22s vertical offset at passage %+.2f m, sight line %.1f deg, speed %.1f m/s, climb %.1f m/s, "
                    "below the straight line %.2f .. %.2f m\n",
                    name, p.zem, p.el_deg, p.speed, p.climb, p.min_below, p.max_below);
    }
}

int main()
{
    constexpr double K_AZ = 4.0;
    const double el = std::atan2(30.0, 40.0);         // 36.87 deg
    // 30 m up at 40 m, 12 m/s along the sight line, climbing at the line's own rate
    // (12 x 30/40 = 9 m/s): on the collision course and below the speed demand
    const State s{40.0, 30.0, 12.0, 9.0, 0.0, true, false, true};

    // ---- 1. off by default: the push is horizontal, no vertical command ------------------------
    {
        auto c = controller(false);
        settle(c, s);
        require(c.last_debug_.a_fwd > 1.0, "test geometry: the craft is accelerating");
        const double a_fwd = c.last_debug_.a_fwd;
        near(c.last_debug_.a_z, 0.0, 1e-9, "off: no elevation command, no vertical command");
        near(c.last_debug_.tilt_fwd_raw, std::atan2(a_fwd, G), 1e-6, "off: the forward tilt is a_fwd over g alone");
        const auto cmd = tick(c, s, 11.5);
        near(cmd[0], G, 1e-9, "off: a level craft's thrust is its weight");
    }

    // ---- 2. on, target above, on the course: the push is along the sight line -------------------
    {
        auto off = controller(false);
        auto on = controller(true);
        settle(off, s);
        settle(on, s);
        const double a_fwd = off.last_debug_.a_fwd;
        near(on.last_debug_.a_fwd, a_fwd, 1e-12, "on: the axial command a_fwd itself is unchanged");
        near(on.last_debug_.a_z, a_fwd * std::sin(el), 1e-9, "on: the upward half is a_fwd*sin(los_el)");
        near(on.last_debug_.tilt_fwd_raw, std::atan2(a_fwd * std::cos(el), G + a_fwd * std::sin(el)), 1e-6,
             "on: a_fwd*cos(los_el) horizontal, over g + a_fwd*sin(los_el)");
        // the thrust axis sits above the sight line by the angle that carries gravity across it
        const double axis_above_los = std::atan2(G * std::cos(el), a_fwd + G * std::sin(el));
        near((90.0 * DEG - el) - on.last_debug_.tilt_fwd_raw, axis_above_los, 1e-6,
             "on: the thrust axis is the push along the sight line plus gravity's support");
        const auto cmd = tick(on, s, 11.5);
        near(cmd[0], G + a_fwd * std::sin(el), 1e-9, "on: a level craft's thrust carries the upward half");
        require(cmd[0] < 50.0, "within the throttle clamp");
    }

    // ---- 3. on, target below / level / no elevation: the former horizontal push, bit for bit ---------
    {
        for (const State &q : {State{40.0, -30.0, 12.0, 0.0, 0.0, true, false, true},     // below the craft
                               State{40.0, 0.0, 12.0, 0.0, 0.0, true, false, true},      // level with it
                               State{40.0, 30.0, 12.0, 0.0, 0.0, false, false, true}}) { // no elevation this tick
            auto off = controller(false);
            auto on = controller(true);
            settle(off, q);
            settle(on, q);
            const auto a = tick(off, q, 11.5), b = tick(on, q, 11.5);
            for (std::size_t i = 0; i < a.size(); ++i)
                require(a[i] == b[i], "target below, level, or no elevation: the command is the former one");
        }
    }

    // ---- 3b. off the course: nothing but the push and the elevation law ------------------------
    // A climb-rate term on the line's rate was tried and took the lead out of the elevation law;
    // the vertical command is the push's upward half plus a_el*cos, whatever the climb rate is.
    {
        State slow = s;                                   // climbing 1 m/s less than the line asks
        slow.v_z = 8.0;
        auto off = controller(false);
        auto on = controller(true);
        settle(off, slow);
        settle(on, slow);
        const double a_fwd = off.last_debug_.a_fwd;
        near(off.last_debug_.a_z, 0.0, 1e-9, "off: a climb-rate shortfall reaches a_z through the elevation law only");
        near(on.last_debug_.a_z, a_fwd * std::sin(el), 1e-9, "on: the push's upward half, and nothing else");
        State high = slow;                                // the channel's clamp still holds
        high.v_z = -20.0;
        high.a_el = 18.0;
        settle(on, high);
        near(on.last_debug_.a_z, 18.0 * std::cos(el) + on.last_debug_.a_fwd * std::sin(el), 1e-9,
             "on: a_el*cos plus the upward half");
    }

    // ---- 3c. the launch quarantine: the climb bounds hold the cascade on the line, without their lead ------
    // A standing start 80 m from a target 46.7 m up, 2 m/s along the sight line: the line's climb rate
    // is 2 x 46.7 / 80 = 1.17 m/s. Off, the standing start's margin (2.5) leads it; on, it does not.
    {
        const State q{80.0, 46.7, 2.0, 0.0, 0.0, true, true, true};
        const double course = 2.0 * 46.7 / 80.0;
        auto rest = [&](bool axial_along_los, double margin, double dz) {
            auto c = controller(axial_along_los);
            c.set_standing_start_climb_margin(margin);
            c.begin_standing_start();
            State k = q;
            k.dz = dz;
            settle(c, k);
            return c.last_debug_.a_z;
        };
        const double push_up = (K_FWD * (0.12 * 20.0 - 0.05)) * std::sin(std::atan2(46.7, 80.0));   // quarantine ceiling 20
        near(rest(false, 2.5, 46.7), K_AZ * 2.5 * course, 1e-6, "off: margin x the line's climb rate, tracked from zero climb");
        near(rest(true, 2.5, 46.7), K_AZ * course + push_up, 1e-6,
             "on: the cascade holds the line's climb rate, no lead, and the push's upward half joins it");
        near(rest(true, 1.0, 46.7), K_AZ * course + push_up, 1e-6, "on: the margin does not matter");
        near(rest(false, 1.0, 46.7), K_AZ * course, 1e-6, "off: a margin of one is the same climb rate");
        near(rest(true, 2.5, -46.7), rest(false, 2.5, -46.7), 1e-9, "target below: the lead is kept, and no upward half");

        // a ground launch (launch.climb_margin, with launch.climb_accel as the vertical clamp): the
        // same two answers. The boost must be configured to arm a ground launch; with its fallback
        // exit speed under the state's 2 m/s it ends on the first tick, so the cascade is what runs.
        auto ground = [&](bool axial_along_los, double margin) {
            auto c = controller(axial_along_los);
            c.set_launch_boost(4.0, 0.5, 0.2);
            c.set_launch_climb_margin(margin);
            c.set_launch_climb_accel(10.0);
            c.begin_ground_launch();
            settle(c, q);
            return c.last_debug_.a_z;
        };
        require(ground(true, 1.5) != ground(true, 0.0), "test geometry: the ground launch's climb bound is in force");
        near(ground(false, 1.5), K_AZ * 1.5 * course, 1e-6, "off, ground launch: the margin leads the climb");
        near(ground(true, 1.5), K_AZ * course + push_up, 1e-6, "on, ground launch: the line's climb rate, no lead, plus the upward half");
    }

    // ---- 3c'. off is the default: a controller nobody has switched over flies the former law ---------------
    {
        const double HALF_V_ = HALF_V, HALF_H_ = HALF_H;
        AdvancedHybridController raw(3.5, 5.0, 5.0, V_DES, 65.0, HALF_V_, HALF_H_, 0.65, 12.0, true,
                                     M_PI / 2.0, 3.0, 5.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        raw.set_axial_deadband(0.05);
        raw.set_g(G);
        for (int i = 0; i < 150; ++i)
            (void)tick(raw, s, 10.0 + i * 0.01);
        near(raw.last_debug_.a_z, 0.0, 1e-9, "the default is off: no upward half");
        near(raw.last_debug_.tilt_fwd_raw, std::atan2(raw.last_debug_.a_fwd, G), 1e-6, "the default is off: a horizontal push");
    }

    // ---- 3d. a brake stays horizontal; a non-finite command is not split; the clamp and the slew hold --
    {
        // 26 m/s along the sight line against a demand of 25 (19.5 m/s of climb: under the v_climb
        // cap): a_fwd = 2.5*(25 - 26 - 0.05) = -2.6
        State brake{40.0, 30.0, 26.0, 26.0 * std::tan(el), 0.0, true, false, true};
        auto off = controller(false);
        auto on = controller(true);
        settle(off, brake);
        settle(on, brake);
        require(off.last_debug_.a_fwd < 0.0, "test geometry: the craft is braking");
        near(off.last_debug_.a_z, 0.0, 1e-9, "off: the brake has no vertical part");
        near(on.last_debug_.a_z, 0.0, 1e-9, "on: neither has it up the sight line - no descent");
        near(on.last_debug_.tilt_fwd_raw, std::atan2(off.last_debug_.a_fwd, G), 1e-6,
             "on: a brake is the horizontal command it was");
        const auto a = tick(off, brake, 11.5), b = tick(on, brake, 11.5);
        for (std::size_t i = 0; i < a.size(); ++i)
            require(a[i] == b[i], "a brake: the command is the former one, bit for bit");

        // no speed reading on the controller's first tick: no jerk limit yet, a_fwd itself is not
        // finite. It must not reach the vertical channel (clamp of a non-finite value returns the
        // upper limit: 25 m/s^2 of climb for the rest of the mission, with the tilt held).
        State lost = s;
        lost.v_xy = NaN;
        auto first_off = controller(false);
        auto first_on = controller(true);
        (void)tick(first_off, lost, 10.0);
        (void)tick(first_on, lost, 10.0);
        require(!std::isfinite(first_on.last_debug_.a_fwd), "test geometry: the axial command is not finite");
        require(std::isfinite(first_on.last_debug_.a_z), "on: the vertical command stays finite");
        near(first_on.last_debug_.a_z, first_off.last_debug_.a_z, 1e-9, "on: and is the former one");

        // a demand of 60 against the turn-radius cap at 50 m of range (32.4 m/s at factor 1.0):
        // the push is 2.5 x (0.2 x 32.4 - 0.05) = 16.1 m/s^2; with the elevation law at 20 the
        // vertical command is 20*cos + 16.1*sin = 25.7: clamped at the channel's 25
        State slow{40.0, 30.0, 2.0, 2.0 * std::tan(el), 20.0, true, false, true};
        auto hard = controller(true, 60.0);
        settle(hard, slow);
        const double push = 2.5 * (0.2 * std::sqrt(G * std::tan(65.0 * DEG) * 50.0) - 0.05);
        near(hard.last_debug_.a_fwd, push, 1e-6, "test geometry: the push is 16.1 m/s^2");
        require(push * std::sin(el) + 20.0 * std::cos(el) > 25.0, "test geometry: the sum exceeds the clamp");
        near(hard.last_debug_.a_z, 25.0, 1e-9, "on: the vertical clamp holds with the upward half");

        // the upward half is inside the slew: a step of the push moves a_z by at most a_z_slew*dt
        auto step = controller(true);
        settle(step, s);
        const double before = step.last_debug_.a_z;
        (void)tick(step, slow, 11.5);                     // the push jumps in one tick (jerk-limited), the climb demand with it
        const double first = step.last_debug_.a_z;
        require(std::abs(first - before) <= 20.0 * 0.01 + 1e-9,
                "the vertical command, upward half included, is slew-limited");
    }

    // ---- 3e. the speed floor as one level (controller.axial_speed_floor_frac) ----------------------
    // Below the floor the push is K_fwd*((1-frac)*v_des_eff - deadband). Off (0): the law's three
    // levels - 0.88 in the launch quarantine, 0.8 once the observer runs (its target-acceleration
    // reconstruction stays at zero here) - bit for bit as before.
    {
        const State q{80.0, 46.7, 2.0, 0.0, 0.0, true, true, true};      // the quarantine: demand = ceiling 20
        auto push = [&](double frac, bool quarantine) {
            auto c = controller(true, V_DES, frac);
            State k = s;
            if (quarantine) {
                k = q;
            } else {
                k.v_xy = 2.0;
                k.v_z = 2.0 * std::tan(el);
            }
            settle(c, k);
            return c.last_debug_.a_fwd;
        };
        near(push(0.0, true), K_FWD * (0.12 * 20.0 - 0.05), 1e-9, "off, quarantine: the 0.88 level");
        near(push(0.0, false), K_FWD * (0.20 * V_DES - 0.05), 1e-9, "off, observer running: the 0.8 level");
        near(push(0.6, true), K_FWD * (0.40 * 20.0 - 0.05), 1e-9, "0.6, quarantine: 40 percent of the demand");
        near(push(0.6, false), K_FWD * (0.40 * V_DES - 0.05), 1e-9, "0.6, observer running: the same level");
        near(push(0.1, false), K_FWD * (0.70 * V_DES - 0.05), 1e-9, "a level under 0.3 is clamped to 0.3");
        near(push(2.0, false), K_FWD * (0.05 * V_DES - 0.05), 1e-9, "a level over 0.95 is clamped to 0.95");
        near(push(NaN, true), K_FWD * (0.12 * 20.0 - 0.05), 1e-9, "a non-finite level is off");
        // above the floor the law is as before: the push tracks the demand, whatever the level
        State fast = s;
        fast.v_xy = 24.0;
        fast.v_z = 24.0 * std::tan(el);
        auto leveled = controller(true, V_DES, 0.6);
        settle(leveled, fast);
        near(leveled.last_debug_.a_fwd, K_FWD * (V_DES - 24.0 - 0.05), 1e-9, "above the floor: K_fwd*(v_des_eff - v)");
    }

    // ---- 4. closed loop, from rest: a target 45 m up and 60 m ahead (36.9 deg) --------------------
    // Through a 0.25 s attitude lag. With the push along the sight line the craft accelerates up
    // the line it starts on; with the horizontal push it gathers speed first and the elevation law
    // has to rotate its velocity up after it, which is where the low passes came from.
    {
        const Pass off = fly(false, 0.25), on = fly(true, 0.25);
        report("horizontal push", off);
        report("push along sight line", on);
        require(std::abs(on.zem) < 1.0, "on: at the 5 m mark the craft is on the target, straight on");
        require(on.zem < 0.5, "on: not from above");
        require(on.el_deg > 30.0, "on: still climbing at the target at 30 deg or more");
        require(on.speed >= 20.0, "on: at speed");
        require(on.climb > 8.0, "on: climbing");
        require(std::abs(on.min_below) < 0.5 && on.max_below < 0.5, "on: it stays on the straight launch-to-target line");
        require(off.max_below > 1.0, "off: the horizontal push takes the craft below the line first");
    }

    // ---- 5. the same with the plant's drag: the climb itself costs thrust -----------------------
    // 4 m/s^2 at 10 m/s of climb along the up axis, a fifth of that along the nose axis. The push is
    // open loop upward, so the craft sags below its line (2 m here) and the elevation law brings
    // it back with a climb: the sight line steepens, the approach is still from below, and the
    // craft is on the target at the 5 m mark. With the horizontal push it is 18 m low.
    {
        const Pass off = fly(false, 0.25, 5.0, 0.04), on = fly(true, 0.25, 5.0, 0.04);
        report("horizontal push, drag", off);
        report("push along sight line, drag", on);
        require(std::abs(on.zem) < 1.0, "on, with drag: at the 5 m mark the craft is on the target, straight on");
        require(on.zem < 0.5, "on, with drag: not from above");
        require(on.el_deg > 30.0, "on, with drag: still climbing at the target at 30 deg or more");
        require(on.speed >= 20.0, "on, with drag: at speed");
        require(on.max_below < 3.0, "on, with drag: never more than 3 m below its line");
    }

    std::printf("controller_axial_along_los_test: ALL PASS\n");
    return 0;
}
