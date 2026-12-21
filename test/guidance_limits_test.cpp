#include <cmath>
#include <initializer_list>
#include <limits>

#include "../src/guidance_limits.h"
#include "../src/imu_strapdown.h"

void require(bool condition)
{
    if (!condition)
        throw std::runtime_error("guidance or IMU math regression");
}

int main()
{
    require(bounded_target_axial_speed(2.5, -1, 3) == 1.5);
    require(bounded_target_axial_speed(5, -5, 3) == 0);
    require(bounded_target_axial_speed(5, 30, 3) == 0);
    require(bounded_target_axial_speed(5, -30, 3) == 0);
    require(bounded_target_axial_speed(2, -3.5, 3) == -1.5);
    require(terminal_speed_floor_cap(20, 1.5, 3, 120, 120, 0.02, 0.05) == 3);
    require(terminal_speed_floor_cap(20, 1.5, 3, 119, 120, 0.02, 0.05) == 1.5);
    require(terminal_speed_floor_cap(20, 1.5, 3, 120, 120, 0.06, 0.05) == 1.5);
    require(terminal_speed_floor_cap(2, 1.5, 3, 120, 120, 0.02, 0.05) == 2);
    bool invalid_terminal_floor = false;
    try {
        terminal_speed_floor_cap(20, 1.5, 3, 120, 0, 0.02, 0.05);
    } catch (const std::invalid_argument&) {
        invalid_terminal_floor = true;
    }
    require(invalid_terminal_floor);
    require(terminal_speed_floor_cap(20, 7, 12, 40, 40, -.15, .15) == 12);
    require(terminal_speed_floor_cap(20, 7, 12, 40, 40, -.16, .15) == 7);
    require(terminal_speed_floor_cap(20, 7, 0, 40, 40, 0, .15) == 7);
    require(terminal_speed_floor_cap(20, 15, 12, 40, 40, 0, .15) == 15);
    for (double capped : {0.0, .5, 2.0, 7.0, 12.0, 15.0, 20.0}) {
        require(terminal_speed_floor_cap(20, capped, 12, 300, 40, 0, .15) ==
                std::max(capped, 12.0));
        require(terminal_speed_floor_cap(20, capped, 0, 300, 40, 0, .15) == capped);
    }
    for (double invalid : {std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()}) {
        for (int index = 0; index < 7; ++index) {
            double inputs[] = {20, 2, 12, 80, 40, .01, .15};
            inputs[index] = invalid;
            bool rejected = false;
            try {
                terminal_speed_floor_cap(inputs[0], inputs[1], inputs[2], inputs[3],
                                         inputs[4], inputs[5], inputs[6]);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            require(rejected);
        }
    }
    for (int index : {0, 1, 2, 3, 4, 6}) {
        double inputs[] = {20, 2, 12, 80, 40, .01, .15};
        inputs[index] = -1;
        bool rejected = false;
        try {
            terminal_speed_floor_cap(inputs[0], inputs[1], inputs[2], inputs[3],
                                     inputs[4], inputs[5], inputs[6]);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected);
    }
    require(bounded_target_axial_speed(-1, -10, 3) == 0);
    require(bounded_target_axial_speed(5, 30, 0) == 0);
    bool invalid_speed_rejected = false;
    try {
        bounded_target_axial_speed(1, 1, -1);
    } catch (const std::invalid_argument&) {
        invalid_speed_rejected = true;
    }
    require(invalid_speed_rejected);
    double terminal_min = terminal_vision_range_minimum(1e9, 12, 18);
    require(terminal_min == 1e9);
    terminal_min = terminal_vision_range_minimum(terminal_min, 20.5, 19);
    require(terminal_min == 1e9); // Early scale reopening is not a terminal fly-through.
    terminal_min = terminal_vision_range_minimum(terminal_min, 8, 120);
    require(terminal_min == 8);
    require(terminal_vision_range_minimum(terminal_min, 18, 160) == 8);
    // The leso backend's anchor, where no width turns pixels into a range: the box must have grown by
    // kTerminalBoxGrowth over the last second (a ratio of the target's own box)
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        double grown_min = terminal_vision_range_grown(1e9, 14.7, 45, nan);      // no box remembered a second ago
        require(grown_min == 1e9);
        require(terminal_vision_range_grown(grown_min, 14.7, 45, 0.0) == 1e9);   // a degenerate one anchors nothing
        require(terminal_vision_range_grown(grown_min, 14.7, 0.0, 30.0) == 1e9);
        // the false capture of 2026-12-21 (batch b2_alat, a18_r3): the scale-free range dipped to 14.7 m
        // with the target 33 m away and the box grown 1.54x over the second: nothing anchored
        require(terminal_vision_range_grown(grown_min, 14.7, 45.0, 45.0 / 1.54) == 1e9);
        // a real pass (60 recorded ones read 1.98 and more at 15 m)
        grown_min = terminal_vision_range_grown(grown_min, 14.0, 70.0, 70.0 / 1.98);
        require(grown_min == 14.0);
        grown_min = terminal_vision_range_grown(grown_min, 9.0, 120.0, 120.0 / 2.7);
        require(grown_min == 9.0);
        require(terminal_vision_range_grown(grown_min, 22.9, 110.0, 110.0 / 2.1) == 9.0);   // a running minimum
        require(terminal_vision_range_grown(1e9, 12.0, 18.0, 10.0) == 12.0);        // exactly the factor anchors
        require(terminal_vision_range_grown(1e9, 12.0, 17.99, 10.0) == 1e9);        // just under does not
        require(terminal_vision_range_grown(1e9, 12.0, 36.0, 10.0) == 12.0);        // 3.6x: the tracker re-fit larger
        require(kTerminalBoxGrowth == 1.8);
        // the reopen's persistence: a run must last kReopenHoldS, an interrupted run starts over
        {
            double since = -1.0;
            require(!reopen_persisted(true, 100.00, since) && since == 100.00);     // the first reopened tick
            require(!reopen_persisted(true, 100.39, since) && since == 100.00);
            require(reopen_persisted(true, 100.40, since));                          // a craft that flew through keeps opening
            require(reopen_persisted(true, 101.20, since));
            require(!reopen_persisted(false, 101.21, since) && since == -1.0);       // the range dipped back: no run
            require(!reopen_persisted(true, 101.30, since) && since == 101.30);      // it starts over, not from 100.00
            require(!reopen_persisted(true, 101.69, since));
            require(reopen_persisted(true, 101.70, since));
            since = 99.0;                                                            // a clock that went backwards restarts the run
            require(!reopen_persisted(true, 98.5, since) && since == 98.5);
            require(kReopenHoldS == 0.4);
            bool rejected = false;
            try {
                reopen_persisted(true, std::numeric_limits<double>::quiet_NaN(), since);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            require(rejected);
        }
        for (double invalid : {std::numeric_limits<double>::infinity(), nan}) {
            for (int index = 0; index < 3; ++index) {
                invalid_speed_rejected = false;
                try {
                    terminal_vision_range_grown(index == 0 ? invalid : 1e9, index == 1 ? invalid : 12,
                                                index == 2 ? invalid : 20, 10);
                } catch (const std::invalid_argument&) {
                    invalid_speed_rejected = true;
                }
                require(invalid_speed_rejected);
            }
        }
    }
    for (double invalid : {std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()}) {
        for (int index = 0; index < 3; ++index) {
            invalid_speed_rejected = false;
            try {
                bounded_target_axial_speed(index == 0 ? invalid : 1,
                                           index == 1 ? invalid : -1,
                                           index == 2 ? invalid : 3);
            } catch (const std::invalid_argument&) {
                invalid_speed_rejected = true;
            }
            require(invalid_speed_rejected);
        }
    }
    require(braking_speed_limit(0, 6, .4) == 0);
    require(std::abs(braking_speed_limit(20, 10, 0) - 20) < 1e-9);
    double previous = 0;
    for (double distance : {.01, .1, 1.0, 5.0, 20.0, 45.0, 100.0}) {
        const double speed = braking_speed_limit(distance, 6, .4);
        require(speed > previous);
        require(speed * .4 + speed * speed / 12 <= distance + 1e-9);
        require(speed < braking_speed_limit(distance, 6, 0));
        require(speed > braking_speed_limit(distance, 6, .8));
        for (double delay : {.35, .5}) {
            const double limited = braking_speed_limit(distance, 6, delay);
            require(limited * delay + limited * limited / 12 <= distance + 1e-9);
        }
        previous = speed;
    }
    for (double invalid : {-1.0, std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()}) {
        for (int argument = 0; argument < 3; ++argument) {
            bool rejected = false;
            try {
                braking_speed_limit(argument == 0 ? invalid : 1,
                                    argument == 1 ? invalid : 6,
                                    argument == 2 ? invalid : .4);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            require(rejected);

            require(vertical_closure_speed_limit(20, 70, 45) == 20.0 * 45 / 70);
            require(vertical_closure_speed_limit(20, 70, 45) ==
                    vertical_closure_speed_limit(20, 140, 90));
            require(vertical_closure_speed_limit(5, 70, 45) == 5.0 * 45 / 70);
            require(vertical_closure_speed_limit(5, 10, -4) == 2);
            require(vertical_closure_speed_limit(0, 10, 4) == 0);
            require(vertical_closure_speed_limit(20, 10, 0) == 0);
            require(std::isinf(vertical_closure_speed_limit(0, 0, 4)));
            for (double invalid : {-1.0, std::numeric_limits<double>::infinity(),
                                   std::numeric_limits<double>::quiet_NaN()}) {
                rejected = false;
                try {
                    vertical_closure_speed_limit(invalid, 10, 4);
                } catch (const std::invalid_argument&) {
                    rejected = true;
                }
                require(rejected);
            }

            const Eigen::Quaterniond initial = Eigen::AngleAxisd(.7, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(.4, Eigen::Vector3d::UnitY());
            const Eigen::Vector3d body_rate(.2, .3, .1);
            Eigen::Quaterniond attitude = initial;
            Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
            const Eigen::Vector3d acceleration(3, -2, 1);
            const Eigen::Vector3d gravity(0, 0, 9.81);
            for (int i = 0; i < 200; ++i) {
                attitude = integrate_body_gyro(attitude, body_rate, .005);
                const Eigen::Quaterniond truth = initial * Eigen::Quaterniond(
                    Eigen::AngleAxisd(body_rate.norm() * (i + 1) * .005, body_rate.normalized()));
                const Eigen::Vector3d force = truth.conjugate() * (acceleration + gravity);
                velocity += (attitude * force - gravity) * .005;
            }
            const Eigen::Quaterniond expected = initial *
                Eigen::Quaterniond(Eigen::AngleAxisd(body_rate.norm(), body_rate.normalized()));
            require(attitude.angularDistance(expected) < 1e-10);
            require((velocity - acceleration).norm() < 1e-10);
            require(integrate_body_gyro(initial, Eigen::Vector3d::Zero(), .005)
                        .angularDistance(initial) < 1e-10);
            rejected = false;
            try {
                integrate_body_gyro(initial, body_rate, -1);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            require(rejected);
        }
    }
    bool rejected = false;
    try {
        braking_speed_limit(1, 0, .4);
    } catch (const std::invalid_argument&) {
        rejected = true;
    }
    require(rejected);
    // Terminal arrival vertical law: geometric dz/t_go requirement scaled by the margin.
    require(terminal_arrival_vertical_speed(2, 4, 12, 1.0) == 6.0);
    require(terminal_arrival_vertical_speed(2, 4, 12, 1.3) == 1.3 * 2 * 12 / 4);
    require(terminal_arrival_vertical_speed(-3, 6, 6, 1.0) == -3.0);
    require(terminal_arrival_vertical_speed(0, 6, 6, 1.3) == 0);
    require(terminal_arrival_vertical_speed(2, 12, 6, 1.0) ==
            terminal_arrival_vertical_speed(4, 24, 6, 1.0));
    require(terminal_arrival_vertical_speed(2, 4, 24, 1.0) ==
            2 * terminal_arrival_vertical_speed(2, 4, 12, 1.0));
    // height_error admits any finite value (negative = target below); only range/speed/margin
    // reject negatives, covered by the zero/negative loops below.
    for (double invalid : {std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()}) {
        for (int argument = 0; argument < 4; ++argument) {
            bool arrival_rejected = false;
            try {
                terminal_arrival_vertical_speed(argument == 0 ? invalid : 2,
                                                 argument == 1 ? invalid : 4,
                                                 argument == 2 ? invalid : 12,
                                                 argument == 3 ? invalid : 1.0);
            } catch (const std::invalid_argument&) {
                arrival_rejected = true;
            }
            require(arrival_rejected);
        }
    }
    for (double zero_range : {0.0, -1.0}) {
        bool arrival_rejected = false;
        try {
            terminal_arrival_vertical_speed(2, zero_range, 12, 1.0);
        } catch (const std::invalid_argument&) {
            arrival_rejected = true;
        }
        require(arrival_rejected);
    }
    for (double zero_speed : {0.0, -1.0}) {
        bool arrival_rejected = false;
        try {
            terminal_arrival_vertical_speed(2, 4, zero_speed, 1.0);
        } catch (const std::invalid_argument&) {
            arrival_rejected = true;
        }
        require(arrival_rejected);
    }
    // Arrival axial cap: inverse of the simultaneous-arrival profile w.r.t. closing speed.
    require(axial_speed_for_arrival(8, 16, 12.5, 1.0) == 8 * 16 / 12.5);
    require(axial_speed_for_arrival(8, 16, -12.5, 1.15) == 1.15 * 8 * 16 / 12.5);
    require(std::isinf(axial_speed_for_arrival(8, 0, 12.5, 1.15)));
    require(std::isinf(axial_speed_for_arrival(8, 16, 0, 1.15)));
    require(axial_speed_for_arrival(8, 16, 4, 1.0) == 2 * axial_speed_for_arrival(8, 8, 4, 1.0));
    for (double invalid : {std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()}) {
        for (int argument = 0; argument < 4; ++argument) {
            bool axial_rejected = false;
            try {
                axial_speed_for_arrival(argument == 0 ? invalid : 8,
                                         argument == 1 ? invalid : 16,
                                         argument == 2 ? invalid : 12.5,
                                         argument == 3 ? invalid : 1.15);
            } catch (const std::invalid_argument&) {
                axial_rejected = true;
            }
            require(axial_rejected);
        }
    }
    for (double bad : {-1.0, -1e-3}) {
        for (int argument : {0, 1, 3}) {
            bool axial_rejected = false;
            try {
                axial_speed_for_arrival(argument == 0 ? bad : 8,
                                         argument == 1 ? bad : 16,
                                         12.5,
                                         argument == 3 ? bad : 1.15);
            } catch (const std::invalid_argument&) {
                axial_rejected = true;
            }
            require(axial_rejected);
        }
    }
    for (int argument : {0, 3}) {  // zero climb / zero margin reject; zero distance returns inf
        bool axial_rejected = false;
        try {
            axial_speed_for_arrival(argument == 0 ? 0.0 : 8, 16, 12.5,
                                     argument == 3 ? 0.0 : 1.15);
        } catch (const std::invalid_argument&) {
            axial_rejected = true;
        }
        require(axial_rejected);
    }
    require(std::isfinite(axial_speed_for_arrival(8, 16, -1e-9, 1.15)) == false);

    // Image-speed cap given per metre of range -> the per-pixel gain for a camera and a target
    // (gain = slope * focal * width): one tuning for any camera and target.
    require(image_speed_gain_px(2.0, 1000.0, 0.5) == 1000.0);
    require(image_speed_gain_px(0.0 + 1.0, 50.0, 2.0) == 100.0);
    const double focal_sim = (1536.0 / 2.0) / std::tan(72.0 * M_PI / 360.0);
    const double slope = 2000.0 / (focal_sim * 1.3);
    // the AirSim calibration comes back bit-exactly on the simulator camera for its balloon...
    require(image_speed_gain_px(slope, focal_sim, 1.3) == 2000.0);
    // ...and the same cap at the same distance on another camera for another target
    const double focal_real = (1920.0 / 2.0) / std::tan(71.51 * M_PI / 360.0);
    const double gain_real = image_speed_gain_px(slope, focal_real, 0.8);
    require(std::abs(gain_real / (focal_real * 0.8) - slope) < 1e-12);
    require(std::abs(gain_real - 1552.38) < 0.01);
    for (int bad = 0; bad < 6; ++bad) {  // zero / negative / non-finite inputs reject
        bool rejected = false;
        try {
            image_speed_gain_px(bad == 0 ? 0.0 : (bad == 1 ? -1.0 : (bad == 2 ? std::numeric_limits<double>::quiet_NaN() : 1.0)),
                                 bad == 3 ? 0.0 : (bad == 4 ? std::numeric_limits<double>::infinity() : 100.0),
                                 bad == 5 ? 0.0 : 1.0);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected);
    }

    // The leso backend's scale-free range (2026-12-21): ownship closing speed / expansion, only
    // with a positive finite expansion and a closing speed of at least the floor; the floor
    // itself is included, vc_min 0 admits every positive speed.
    {
        auto r = scaleFreeRange(12.0, 0.4, 6.0);
        require(r.measured && r.range == 30.0);
        r = scaleFreeRange(6.0, 1.0, 6.0);
        require(r.measured && r.range == 6.0);
        r = scaleFreeRange(5.999, 1.0, 6.0);
        require(!r.measured && r.range == 0.0);
        r = scaleFreeRange(20.0, 0.0, 6.0);
        require(!r.measured && r.range == 0.0);
        r = scaleFreeRange(20.0, -0.5, 6.0);
        require(!r.measured);
        r = scaleFreeRange(std::numeric_limits<double>::quiet_NaN(), 0.4, 6.0);
        require(!r.measured);
        r = scaleFreeRange(std::numeric_limits<double>::infinity(), 0.4, 6.0);
        require(!r.measured);
        r = scaleFreeRange(20.0, std::numeric_limits<double>::quiet_NaN(), 6.0);
        require(!r.measured);
        r = scaleFreeRange(1e-300, 1e300, 6.0);
        require(!r.measured || std::isfinite(r.range));        // never an inf range
        r = scaleFreeRange(3.0, 0.5, 0.0);
        require(r.measured && r.range == 6.0);
        bool rejected = false;
        try {
            scaleFreeRange(12.0, 0.4, -1.0);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected);
    }
    // The terminal speed floor's law with the caller's notion of "observable" (the leso backend
    // hands the scale-free range gate, the pixel wrapper the box width): same law as the wrapper.
    {
        require(terminal_speed_floor_cap_observable(20, 7, 12, true, 0, .15) == 12);
        require(terminal_speed_floor_cap_observable(20, 7, 12, false, 0, .15) == 7);
        require(terminal_speed_floor_cap_observable(20, 7, 12, true, .16, .15) == 7);
        require(terminal_speed_floor_cap_observable(20, 15, 12, true, 0, .15) == 15);
        require(terminal_speed_floor_cap_observable(20, 15, 12, true, 0, .15) == 15);
        require(terminal_speed_floor_cap_observable(2, 1.5, 3, true, .02, .05) == 2);
        require(terminal_speed_floor_cap_observable(20, 7, 0, true, 0, .15) == 7);
        require(terminal_speed_floor_cap_observable(20, 7, 12, false, 50, .15) == 7);   // shut gate: the LOS rate is not read
        for (double capped : {0.0, .5, 2.0, 7.0, 12.0, 15.0, 20.0})
            require(terminal_speed_floor_cap_observable(20, capped, 12, true, 0, .15) == std::max(capped, 12.0));
        bool rejected = false;
        try {
            terminal_speed_floor_cap_observable(20, 2, 12, true, std::numeric_limits<double>::quiet_NaN(), .15);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected);
        rejected = false;
        try {
            terminal_speed_floor_cap_observable(20, 2, 12, true, 0, -.15);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected);
    }
}
