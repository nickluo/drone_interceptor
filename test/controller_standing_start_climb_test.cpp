// A standing start's climb bound (AdvancedHybridController::set_standing_start_climb_margin).
// While the observer is in its launch quarantine, a mission that began from a hover
// (begin_standing_start) asks for no more climb than margin x (own horizontal speed along the sight
// line) x |dz| / horizontal range - the collision course's own climb rate, which the craft can only
// approach as it accelerates - instead of the v_climb cap. A ground launch, an airborne mission, a
// standing start with controller.ground_launch_pn off, or a margin of 0 keep the cascade as it was;
// above the quarantine the elevation PN owns the vertical channel either way.
//
// g++ -std=c++17 -O1 -I/usr/include/eigen3 test/controller_standing_start_climb_test.cpp -o /tmp/cssc && /tmp/cssc
#include "../src/advanced_hybrid_controller.h"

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

    void near(double got, double want, double tol, const char *message)
    {
        if (!(std::abs(got - want) <= tol)) {
            char buffer[200];
            std::snprintf(buffer, sizeof(buffer), "%s (got %.6f, want %.6f)", message, got, want);
            throw std::runtime_error(buffer);
        }
    }

    constexpr double DEG = M_PI / 180.0;
    constexpr double K_AZ = 4.0;          // 1/s, vertical-speed tracking gain of the profile
    constexpr double A_Z_LIMIT = 25.0;    // m/s^2
    constexpr double kMargin = 2.5;        // the profile's standing_start_climb_margin, and the controller's default
    constexpr double V_CLIMB = 20.0;      // m/s, physics.v_climb of the profile
    const double HALF_V = std::atan((960.0 / 1536.0) * std::tan(36.0 * DEG));
    const double HALF_H = std::atan((768.0 / 1536.0) * std::tan(36.0 * DEG));
    const double NaN = std::numeric_limits<double>::quiet_NaN();

    // The controller as the node configures it for the AirSim interceptor profile (the rail exit
    // test's flight_controller()), with the launch boost configured but never armed: the axial and
    // vertical channels alone shape the commands here.
    AdvancedHybridController flight_controller()
    {
        AdvancedHybridController c(5.0, 5.0, 60.0, 65.0, HALF_V, HALF_H, 0.65, 12.0, true,
                                   M_PI / 2.0, 3.0, 12.0, 2.0, 0.15, 68.0, 30.0);
        c.set_a_z_slew(20.0);
        c.set_gimbal(true);
        c.set_g(9.80665);
        c.set_vertical_climb(V_CLIMB, 20.0, 1.5, 2.0);
        c.set_guidance_tuning(1.5, K_AZ, A_Z_LIMIT);
        c.set_range_smooth_tc(0.3);
        c.set_apn_gain(0.6, 40.0);
        c.set_vertical_braking(0.0, 0.5);
        c.set_terminal_arrival(1.4, 35.0);
        c.set_arrival_axial_cap(0.0, 4.0);
        c.set_terminal_speed_floor(12.0, 0.6);
        c.set_turn_radius_cap_factor(0.8);
        c.set_axial_deadband(0.05);
        c.set_lateral_tilt_attenuation(65.0, 85.0);
        c.set_lateral_bank_attenuation(20.0, 45.0);
        c.set_gimbal_window(20.0, 0.5);
        c.set_max_yaw_rate(0.15);
        c.set_launch_boost(4.0, 5.0, 2.0);
        return c;
    }

    AdvancedHybridController standing_start(double margin = kMargin)
    {
        AdvancedHybridController c = flight_controller();
        c.set_standing_start_climb_margin(margin);
        c.begin_standing_start();
        return c;
    }

    struct State {
        double r_xy = 80.0;   // m, horizontal range, the target dead ahead (+x)
        double dz = 46.7;     // m, the target's height above the craft
        double v_xy = 2.0;    // m/s, own horizontal speed along the sight line
        double v_lat = 0.0;   // m/s, own horizontal speed across the sight line (a drift)
        double v_fwd_body = -1.0;   // m/s, the node's axial-speed proxy (-1: the same as v_xy)
        double v_z = 0.0;     // m/s, own climb rate
        bool has_own_velocity = true;
        bool elevation_pn = false;   // the observer out of its quarantine, vertical PN on
    };

    // One tick of a level craft whose pitch gimbal looks at the target (its boresight elevation
    // is the LOS elevation, as a tracking gimbal's is: without a measurement the field-of-view
    // override would take a level camera for real and demand a climb for a target 30 deg up).
    // Returns the vertical command after the slew (last_debug_.a_z).
    double tick(AdvancedHybridController &c, const State &s, double t)
    {
        const Eigen::Vector3d relative(s.r_xy, 0.0, s.dz);
        const double los_el = std::atan2(s.dz, s.r_xy);
        LesoInput leso;
        // the geometric range handed below is in hand (the node has a scale-free one only once
        // the observer is active; the laws are the same code): the speed caps and the terminal
        // floor read it, as they do for the craft this flies
        leso.range_valid = true;
        if (s.elevation_pn) {
            leso.active = true;
            leso.vertical_pn = true;
            leso.a_el = 5.0;
            leso.lam_el = std::atan2(s.dz, s.r_xy);
        }
        const Eigen::Vector3d v_own = s.has_own_velocity ? Eigen::Vector3d(s.v_xy, s.v_lat, s.v_z)
                                                         : Eigen::Vector3d(NaN, NaN, NaN);
        (void)c.compute_control(Eigen::Matrix3d::Identity(), 0.0, 0.0, relative,
                                los_el, t, s.v_fwd_body < 0.0 ? std::max(s.v_xy, 0.0) : s.v_fwd_body,
                                s.v_z, 0.0, Eigen::Vector3d::Zero(), los_el, leso, v_own);
        return c.last_debug_.a_z;
    }

    // The vertical command once the slew has settled on this state (150 ticks at 100 Hz).
    double settled(AdvancedHybridController c, const State &s)
    {
        double a_z = 0.0;
        for (int i = 0; i < 150; ++i)
            a_z = tick(c, s, 10.0 + i * 0.01);
        return a_z;
    }

    // A point mass flying the commands as accelerations (no attitude lag, no drag), from rest at
    // the origin towards a target 80 m ahead and 46.7 m up: the hover handover of 2026-12-17.
    struct Flight {
        double max_above_course = -1e9;   // m, highest the craft rose above the straight course
        double min_above_course = 1e9;    // m, ...and lowest below it
        double above_course_10 = NaN;     // m, at 10 m of horizontal range
        double t_10 = NaN;                // s, when that was
        double max_climb = 0.0;           // m/s
    };
    Flight fly(AdvancedHybridController c, double dt = 0.01)
    {
        Flight f;
        double x = 0.0, z = 0.0, vx = 0.0, vz = 0.0;
        for (int i = 1; i <= 1500; ++i) {
            State s;
            s.r_xy = 80.0 - x;
            s.dz = 46.7 - z;
            s.v_xy = vx;
            s.v_z = vz;
            (void)tick(c, s, i * dt);
            const double a_fwd = c.last_debug_.a_fwd;      // along the horizontal sight line
            const double a_z = c.last_debug_.a_z;
            vx += a_fwd * dt;
            vz += a_z * dt;
            x += vx * dt;
            z += vz * dt;
            const double course = 46.7 * (1.0 - s.r_xy / 80.0);   // the straight line's height here
            f.max_above_course = std::max(f.max_above_course, z - course);
            f.min_above_course = std::min(f.min_above_course, z - course);
            f.max_climb = std::max(f.max_climb, vz);
            if (!(f.t_10 == f.t_10) && s.r_xy <= 10.0) {
                f.above_course_10 = z - course;
                f.t_10 = i * dt;
            }
            if (s.r_xy <= 2.0 || vx <= 0.0)
                break;
        }
        return f;
    }
}

int main()
{
    // ---- 1. the bound, and what it replaces ------------------------------------------------------
    {
        State s;                                             // 80 m of range, 46.7 m below, 2 m/s along the sight line
        auto air = flight_controller();
        near(settled(air, s), A_Z_LIMIT, 1e-6, "airborne mission: the cascade asks for the v_climb cap, clamped");
        auto rest = standing_start();
        near(settled(rest, s), K_AZ * (kMargin * 2.0 * 46.7 / 80.0), 1e-6,
             "standing start: margin x own speed x dz / range, tracked from zero climb");
        s.v_z = 0.5;
        near(settled(standing_start(), s), K_AZ * (kMargin * 2.0 * 46.7 / 80.0 - 0.5), 1e-6,
             "...from the craft's own climb rate");
        near(settled(flight_controller(), s), A_Z_LIMIT, 1e-6, "reference: unbounded from 0.5 m/s");
    }

    // ---- 2. the margin scales it; 0 and the switch take it away ---------------------------------
    {
        State s;
        near(settled(standing_start(1.0), s), K_AZ * (2.0 * 46.7 / 80.0), 1e-6, "margin 1: on the collision course");
        near(settled(standing_start(2.0), s), K_AZ * (2.0 * 2.0 * 46.7 / 80.0), 1e-6, "margin 2");
        near(settled(standing_start(0.0), s), A_Z_LIMIT, 1e-6, "margin 0: the cascade as before");
        auto off = standing_start();
        off.set_ground_launch_pn(false);
        near(settled(off, s), A_Z_LIMIT, 1e-6, "controller.ground_launch_pn off: the former law");
        require(off.ground_launch(), "...the from-rest latch itself is untouched");
    }

    // ---- 3. at rest, moving away, without the craft's velocity, or at the target's altitude ------------
    {
        State s;
        s.v_xy = 0.0;
        s.v_z = 0.5;
        near(settled(standing_start(), s), -K_AZ * 0.5, 1e-6,
             "a craft at rest is held level: the course's climb rate is zero");
        s.v_xy = -3.0;
        near(settled(standing_start(), s), -K_AZ * 0.5, 1e-6, "moving away from the target: likewise");
        s = State();
        s.has_own_velocity = false;
        near(settled(standing_start(), s), A_Z_LIMIT, 1e-6,
             "without the craft's own velocity the bound is not applied (a zero bound would pin it down)");
        // the speed the bound keys on is the craft's own along the sight line - not its magnitude
        // (a 2 m/s drift buys no climb) and not the node's axial-speed proxy (which can differ:
        // it leaves out a target's axial motion and is taken along the camera heading)
        s = State();
        s.v_xy = 0.0;                                           // 2 m/s of speed, none of it towards the target
        s.v_lat = 2.0;
        s.v_z = 0.5;
        near(settled(standing_start(), s), -K_AZ * 0.5, 1e-6,
             "drifting sideways at 2 m/s with no closure: held level, whatever the speed's magnitude");
        s = State();
        s.v_fwd_body = 12.0;                                    // the proxy says 12, the craft closes at 2
        near(settled(standing_start(), s), K_AZ * (kMargin * 2.0 * 46.7 / 80.0), 1e-6,
             "the bound keys on the own velocity along the sight line, not on controller's axial-speed proxy");
        s = State();                                      // 0.9 m short of the target's ground point, 0.5 m below it
        s.r_xy = 0.9;
        s.dz = 0.5;
        s.v_xy = 0.05;
        // K_dz_up x the height error: the cascade's own demand, unbounded
        near(settled(standing_start(), s), K_AZ * (1.5 * 0.5), 1e-6,
             "inside a metre of horizontal range the course's climb rate is undefined: no bound, the craft may rise to it");
        s.r_xy = 0.5;
        s.dz = 46.7;
        s.v_xy = 2.0;
        near(settled(standing_start(), s), A_Z_LIMIT, 1e-6, "...and 46.7 m below it: the v_climb cap, as before");
        s = State();                                      // 3 m short, 2 m below, creeping at 1 m/s: still bounded
        s.r_xy = 3.0;
        s.dz = 2.0;
        s.v_xy = 1.0;
        near(settled(standing_start(), s), K_AZ * (kMargin * 1.0 * 2.0 / 3.0), 1e-6,
             "the guard is at one metre: inside the terminal the bound still holds a slow craft to the course");
        s = State();
        s.dz = 0.0;
        s.v_z = 0.5;
        near(settled(standing_start(), s), settled(flight_controller(), s), 1e-9, "at the target's altitude: as before");
        s.dz = -46.7;
        s.v_z = -0.5;                                     // sinking at half a metre per second
        near(settled(standing_start(), s), -K_AZ * (kMargin * 2.0 * 46.7 / 80.0 - 0.5), 1e-6,
             "a target below: the descent is bounded the same way, tracked from the craft's sink rate");
        near(settled(flight_controller(), s), -A_Z_LIMIT, 1e-6, "reference: unbounded descent");
        s = State();
        s.v_z = -0.5;
        near(settled(standing_start(), s), K_AZ * (kMargin * 2.0 * 46.7 / 80.0 + 0.5), 1e-6,
             "a target above, sinking: the climb command makes up the sink rate too");
    }

    // ---- 4. only a standing start ------------------------------------------------------------------
    {
        State s;
        auto launched = standing_start();
        launched.begin_ground_launch();
        require(!launched.standing_start(), "a ground launch clears a standing start");
        // ...and a launch from its launcher is not bounded: under the target 46.7 m up with 2 m/s
        // of closure the cascade still asks for the v_climb cap (the boost then owns the tick)
        State high;
        (void)tick(launched, high, 0.0);
        near(launched.last_debug_.a_z, A_Z_LIMIT, 1e-6, "a ground launch keeps the unbounded cascade");
        auto flown = standing_start();
        flown.reset_dynamic_state();
        require(!flown.standing_start() && !flown.ground_launch(), "the reset clears the latch with the other launch state");
        near(settled(flown, s), A_Z_LIMIT, 1e-6, "...and the cascade is unbounded again");
        bool thrown = false;
        auto bad = flight_controller();
        for (double v : {-0.1, NaN, std::numeric_limits<double>::infinity()}) {
            try {
                bad.set_standing_start_climb_margin(v);
            } catch (const std::invalid_argument &) {
                thrown = true;
            }
        }
        require(thrown, "a negative or non-finite margin is refused");
        near(settled(standing_start(kMargin), s), K_AZ * (kMargin * 2.0 * 46.7 / 80.0), 1e-6,
             "the refused values left the margin (2.5) in place");
        auto implicit = flight_controller();              // never told a margin: the controller's own
        implicit.begin_standing_start();
        near(settled(implicit, s), K_AZ * (kMargin * 2.0 * 46.7 / 80.0), 1e-6,
             "the controller's default margin is 2.5, the value the node declares");
    }

    // ---- 5. above the quarantine the elevation PN owns the vertical channel ------------------------
    {
        State s;
        s.elevation_pn = true;
        const double bounded = settled(standing_start(kMargin), s);
        near(bounded, 5.0 * std::cos(std::atan2(s.dz, s.r_xy)), 1e-3, "a_el x cos(lam_el)");
        near(settled(standing_start(0.0), s), bounded, 1e-9, "the bound changes nothing there");
    }

    // ---- 6. flying it: from rest towards a balloon 80 m ahead and 46.7 m up --------------------------
    {
        const Flight unbounded = fly(standing_start(0.0));
        const Flight course = fly(standing_start(1.0));
        const Flight lead = fly(standing_start(kMargin));
        std::printf("   unbounded: %.1f m above the course at worst, %.1f m/s of climb; margin 1.0: %+.1f/%+.1f m, "
                    "%.1f m/s; margin 2.5: %+.1f/%+.1f m, %.1f m/s\n",
                    unbounded.max_above_course, unbounded.max_climb, course.min_above_course, course.max_above_course,
                    course.max_climb, lead.min_above_course, lead.max_above_course, lead.max_climb);
        require(unbounded.max_above_course > 15.0,
                "the cascade as before: the craft climbs far above the course while it is still gathering speed");
        require(unbounded.max_climb > 15.0, "...at near the v_climb cap");
        require(std::abs(course.max_above_course) < 3.0 && std::abs(course.min_above_course) < 3.0,
                "margin 1: the craft runs onto the collision course and stays within a few metres of it");
        require(std::abs(course.above_course_10) < 1.5,
                "margin 1: on the course by 10 m of range");
        require(lead.min_above_course > -1.0 && lead.max_above_course < 18.0 && lead.above_course_10 < 11.5,
                "margin 2.5: below the course while it gathers speed, up to about 15 m above it afterwards");
        require(lead.max_above_course >= 0.0, "margin 2.5: it does take the lead over the course that margin 1 leaves");
        require(lead.max_climb < 0.75 * unbounded.max_climb && course.max_climb < 0.75 * unbounded.max_climb,
                "a fraction of the former climb rate");
        require(course.t_10 == course.t_10 && lead.t_10 == lead.t_10 &&
                std::abs(course.t_10 - unbounded.t_10) < 0.5 && std::abs(lead.t_10 - unbounded.t_10) < 0.5,
                "the bound holds back the climb, not the run towards the target");
    }
    std::printf("controller_standing_start_climb_test: all checks passed\n");
    return 0;
}
