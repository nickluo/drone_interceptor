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
    // A pixel off the principal point is a sight line in the world: the pinhole ray through
    // fx/fy, turned by the camera extrinsic into the body and by the attitude into the world.
    {
        const Eigen::Matrix3d identity = Eigen::Matrix3d::Identity();
        require((pixelToLosNav(0.0, 0.0, 1000.0, 1000.0, identity, identity) -
                 Eigen::Vector3d(0.0, 0.0, 1.0)).norm() < 1e-12);
        require((pixelToLosNav(1000.0, 0.0, 1000.0, 1000.0, identity, identity) -
                 Eigen::Vector3d(1.0, 0.0, 1.0).normalized()).norm() < 1e-12);
        require((pixelToLosNav(0.0, -500.0, 1000.0, 1000.0, identity, identity) -
                 Eigen::Vector3d(0.0, -0.5, 1.0).normalized()).norm() < 1e-12);
        // a fixed camera on a rotated body: the camera ray turns with the body
        const Eigen::Matrix3d R_b2n = Eigen::AngleAxisd(.4, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
                                     Eigen::AngleAxisd(.3, Eigen::Vector3d::UnitY()).toRotationMatrix();
        require((pixelToLosNav(120.0, -80.0, 1000.0, 1100.0, R_b2n, identity) -
                 (R_b2n * Eigen::Vector3d(.12, -80.0 / 1100.0, 1.0).normalized()).normalized()).norm() < 1e-12);
        // the node's synthetic extrinsic of the semi-strapdown gimbal, R_b2c = q^T R_b2n (q the
        // camera's attitude in the world): the camera ray in the world, q x ray, whatever the body does
        const Eigen::Matrix3d q_c2n = Eigen::AngleAxisd(1.1, Eigen::Vector3d::UnitX()).toRotationMatrix() *
                                     Eigen::AngleAxisd(-.7, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const Eigen::Matrix3d R_b2c = q_c2n.transpose() * R_b2n;
        const Eigen::Vector3d ray_cam(.12, -80.0 / 1100.0, 1.0);
        require((pixelToLosNav(120.0, -80.0, 1000.0, 1100.0, R_b2n, R_b2c) -
                 (q_c2n * ray_cam).normalized()).norm() < 1e-12);
        require((pixelToLosNav(120.0, -80.0, 1000.0, 1100.0, R_b2n, R_b2c) -
                 pixelToLosNav(120.0, -80.0, 1000.0, 1100.0, identity, q_c2n.transpose())).norm() < 1e-12);
    }
    // The fly-through detector's anchor, where no target width turns pixels into a range: the box
    // must have grown by kTerminalBoxGrowth over the last second (a ratio of the target's own box)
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
                bool invalid_range_rejected = false;
                try {
                    terminal_vision_range_grown(index == 0 ? invalid : 1e9, index == 1 ? invalid : 12,
                                                index == 2 ? invalid : 20, 10);
                } catch (const std::invalid_argument&) {
                    invalid_range_rejected = true;
                }
                require(invalid_range_rejected);
            }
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

    // The scale-free range (2026-12-21): ownship closing speed / expansion, only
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
    // The terminal speed floor's law with the caller's notion of "observable" (the controller
    // hands the scale-free range gate): floored when observable and the LOS rate is stable, the
    // capped speed otherwise, and never above the cruise speed.
    {
        require(terminal_speed_floor_cap(20, 7, 12, true, 0, .15) == 12);
        require(terminal_speed_floor_cap(20, 7, 12, false, 0, .15) == 7);
        require(terminal_speed_floor_cap(20, 7, 12, true, .16, .15) == 7);
        require(terminal_speed_floor_cap(20, 7, 12, true, -.15, .15) == 12);   // the LOS rate by its magnitude
        require(terminal_speed_floor_cap(20, 7, 12, true, -.16, .15) == 7);
        require(terminal_speed_floor_cap(20, 7, 12, true, -.01, .15) == 12);
        require(terminal_speed_floor_cap(20, 15, 12, true, 0, .15) == 15);
        require(terminal_speed_floor_cap(20, 15, 12, true, 0, .15) == 15);
        require(terminal_speed_floor_cap(2, 1.5, 3, true, .02, .05) == 2);
        require(terminal_speed_floor_cap(20, 7, 0, true, 0, .15) == 7);
        require(terminal_speed_floor_cap(20, 7, 12, false, 50, .15) == 7);   // shut gate: the LOS rate is not read
        for (double capped : {0.0, .5, 2.0, 7.0, 12.0, 15.0, 20.0}) {
            require(terminal_speed_floor_cap(20, capped, 12, true, 0, .15) == std::max(capped, 12.0));
            require(terminal_speed_floor_cap(20, capped, 0, true, 0, .15) == capped);
        }
        bool rejected = false;
        try {
            terminal_speed_floor_cap(20, 2, 12, true, std::numeric_limits<double>::quiet_NaN(), .15);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected);
        rejected = false;
        try {
            terminal_speed_floor_cap(20, 2, 12, true, 0, -.15);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        require(rejected);
        // every non-finite argument rejects (the observable flag excepted), and so does a negative
        // speed, floor or threshold; a negative LOS rate is a rate
        for (double invalid : {std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()}) {
            for (int index : {0, 1, 2, 4, 5}) {
                double inputs[] = {20, 2, 12, 0, .01, .15};
                inputs[index] = invalid;
                rejected = false;
                try {
                    terminal_speed_floor_cap(inputs[0], inputs[1], inputs[2], true, inputs[4], inputs[5]);
                } catch (const std::invalid_argument&) {
                    rejected = true;
                }
                require(rejected);
            }
        }
        for (int index : {0, 1, 2, 5}) {
            double inputs[] = {20, 2, 12, 0, .01, .15};
            inputs[index] = -1;
            rejected = false;
            try {
                terminal_speed_floor_cap(inputs[0], inputs[1], inputs[2], true, inputs[4], inputs[5]);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            require(rejected);
        }
    }
}
