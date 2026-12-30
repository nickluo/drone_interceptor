#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>

// The MISSION gimbal pitch law (2026-12-29). The camera sits on a pitch joint, so the body
// carries the camera's azimuth and the joint carries its place in the body's x-z plane. In
// MISSION this node commands the joint's RATE and the gimbal executor (apm_bridge) carries the
// command out in place of its own image-row law while it is valid and fresh; the executor's own
// limits, window gate and protection apply to it unchanged.
//
// What the joint can do is one thing: turn the camera axis inside its plane. The best it can do
// for a sight line is to put the axis on the plane's point nearest the sight line - the sight
// line projected onto the plane, `target` below - which is also where the sight line has no
// vertical offset in the image and where the total angle between the optical axis and the sight
// line is the smallest the joint can reach. The bridge's own law nulls the box centre's offset in
// the image, so with `leso.aim_drop_m` at 0 the two laws have one target and a change between
// them moves nothing; with an aim offset the node's reference (once the observer is active) sits
// atan(aim_drop / range) below it - 0.3 deg at 20 m for the profile's 0.1 m.
//
//   err       the joint angle from the camera axis to `target`, about the joint axis (rad). It is
//             a property of the plane alone: a rigid turn of body, camera and sight line together
//             leaves it alone, and so does a body rotation about the CAMERA axis while the camera
//             is on target (the plane turns about the sight line) - though that turn does change
//             the camera's world elevation, which is the part of the "cone walk" that is not an
//             error the joint could correct. Any other body rotation with the sight line fixed
//             moves the nearest point: that is ff_body's term.
//   ff_los    the joint rate that keeps the axis on `target` as the sight line moves (rad/s).
//   ff_body   ... as the body's commanded rotation turns the joint axis and with it the plane
//             (rad/s). The executor cancels the body's rotation ABOUT the joint axis itself - the
//             vendor gimbal's lock on the vehicle; the simulator's bridge holds the optical axis
//             in the world and takes its single joint angle from it every tick, so its image-left
//             axis follows the body the same way - and this term needs none of that: a
//             feed-forward parameter, because the executor's behaviour under body rotation was
//             not measured on the vehicle. (A three-axis model holds the whole orientation: its
//             plane would not turn, and the term would be a mismatch there.)
//   rate      clamp(clamp(gain * err, +- error_rate_max) + ff_los + body_ff * ff_body,
//             +- kGimbalCommandRateMax), rad/s, the camera's rotation rate about its image-left
//             axis in the world on top of the executor's own stabilisation (camera FLU pitch, down
//             positive): the same quantity the bridge's law hands its executor.
//
// What the law follows and when it may (gimbalCommandReference below): the sight line the
// guidance flies, and a validity that reads the time of the last box and of the camera pose.
//
// kGimbalCommandErrorRateMax (rad/s): the bound on gain * err, the one part of the command that
// moves the target in the image (the feed-forwards follow the target and add none of that
// motion). A tracker follows an image motion only so fast: in the simulator nanotrack lost the
// balloon when the camera slewed at 35-50 deg/s towards an 8 deg row offset - the box stayed
// where it was, the measured sight line rose with the camera, and with gain 6 the command ran
// away until the camera pointed 60 deg off (2026-12-29, the hand-held scenario). The bridge's own
// law asks its gain of 2 on that offset plus the sight line's rate; under it the camera peaked at
// 14-25 deg/s in that launch and the tracker followed - so 15 deg/s on the proportional term is
// conservative for the simulator's tracker, and it leaves the law linear below a 5 deg error at
// gain 3.
inline constexpr double kGimbalCommandErrorRateMax = 15.0 * M_PI / 180.0;
struct GimbalCommandInputs
{
    Eigen::Vector3d los = Eigen::Vector3d::UnitX();          // the sight line to follow, world (unit)
    Eigen::Vector3d los_rate = Eigen::Vector3d::Zero();      // its angular rate, world (rad/s)
    Eigen::Vector3d c = Eigen::Vector3d::UnitX();            // the camera's optical axis, world (unit)
    Eigen::Vector3d y_joint = Eigen::Vector3d::UnitY();      // the joint axis, world: the camera's image-left axis (unit)
    Eigen::Vector3d omega_cmd = Eigen::Vector3d::Zero();     // the commanded body angular velocity, world (rad/s)
};

struct GimbalCommandParams
{
    double gain = 3.0;      // 1/s, on the joint angle error
    double error_rate_max = kGimbalCommandErrorRateMax;   // rad/s, the bound on gain * err
    double body_ff = 0.0;   // 0..1, on the plane's turn under the body's rotation
};

struct GimbalCommandOutput
{
    bool ok = false;        // every input finite, the sight line not beside the plane
    double rate = 0.0;      // rad/s, camera FLU pitch (down positive)
    double err = 0.0;       // rad
    double ff_los = 0.0;    // rad/s
    double ff_body = 0.0;   // rad/s
};

// rad/s: the executor's clamp (apm_bridge gimbal.tracking_max_rate, 600 deg/s)
inline constexpr double kGimbalCommandRateMax = 600.0 * M_PI / 180.0;
// the sight line must keep at least this much of its length when projected onto the joint plane
inline constexpr double kGimbalCommandMinProjection = 0.2;
// s: a box must have arrived within this for the command to be valid (apm_bridge gimbal.los_timeout)
inline constexpr double kGimbalCommandVisionTimeout = 0.5;
// s: the camera pose must have arrived within this for the command to be valid (apm_bridge
// gimbal.command_timeout; the bridge stops publishing /fpv/gimbal when the flight controller's
// attitude is stale)
inline constexpr double kGimbalCommandPoseTimeout = 0.1;

// Whether the camera pose the command is computed from is in hand: `pose_arrival` is when the
// last /fpv/gimbal message reached this node, on its own clock. A pose that never arrived (NaN),
// one dated in the future, or one older than kGimbalCommandPoseTimeout is not.
inline bool gimbalPoseFresh(double now, double pose_arrival)
{
    return std::isfinite(pose_arrival) && now - pose_arrival < kGimbalCommandPoseTimeout &&
           now >= pose_arrival;
}

// The sight line's angular rate in the world from its azimuth and elevation rates: the
// elevation direction at the sight line, and the azimuth direction scaled by cos(el).
inline Eigen::Vector3d losRateVector(double az, double el, double az_rate, double el_rate)
{
    const double ce = std::cos(el), se = std::sin(el), ca = std::cos(az), sa = std::sin(az);
    return el_rate * Eigen::Vector3d(-se * ca, -se * sa, ce) + ce * az_rate * Eigen::Vector3d(-sa, ca, 0.0);
}

// The joint rate at which the target axis moves under a change `dp` of the sight line's
// projection on the plane, `n` being that projection's length.
inline double targetAxisRateAlong(const Eigen::Vector3d &dp, const Eigen::Vector3d &target, double n,
                                  const Eigen::Vector3d &turn)
{
    return ((dp - target * target.dot(dp)) / n).dot(turn);
}

inline GimbalCommandOutput gimbalPitchRateCommand(const GimbalCommandInputs &in, const GimbalCommandParams &p)
{
    GimbalCommandOutput out;
    if (!in.los.allFinite() || !in.los_rate.allFinite() || !in.c.allFinite() ||
        !in.y_joint.allFinite() || !in.omega_cmd.allFinite())
        return out;
    const double along = in.los.dot(in.y_joint);        // the sight line's component along the joint axis
    const double n2 = 1.0 - along * along;               // the projected length squared (los is unit)
    if (!(n2 >= kGimbalCommandMinProjection * kGimbalCommandMinProjection))
        return out;
    const double n = std::sqrt(n2);
    const Eigen::Vector3d target = (in.los - along * in.y_joint) / n;   // the plane's point nearest the sight line
    // a joint rate turns the camera axis about this direction through the target: the target's
    // own motion along it is the joint rate that keeps the angle between the two unchanged,
    // whatever the angle is
    const Eigen::Vector3d turn = in.y_joint.cross(target);
    // the joint angle from the camera axis to the target: the error a joint rate closes
    out.err = std::atan2(in.y_joint.dot(in.c.cross(target)), in.c.dot(target));
    out.ff_los = targetAxisRateAlong(in.los_rate - in.los_rate.dot(in.y_joint) * in.y_joint, target, n, turn);
    if (p.body_ff != 0.0) {
        // The joint axis's turn under the body's rotation carries the plane with it. Of the sight
        // line's projection that turn changes two things: its length (the part along the joint
        // axis, -los.dy: irrelevant here, it lies along y_joint, perpendicular to the turn) and its
        // direction (-along.dy: the one kept).
        const Eigen::Vector3d dy = in.omega_cmd.cross(in.y_joint);
        out.ff_body = targetAxisRateAlong(-along * dy, target, n, turn);
    }
    // the error term bounded on its own (kGimbalCommandErrorRateMax), the feed-forwards on top
    out.rate = std::clamp(std::clamp(p.gain * out.err, -p.error_rate_max, p.error_rate_max) +
                          out.ff_los + p.body_ff * out.ff_body,
                          -kGimbalCommandRateMax, kGimbalCommandRateMax);
    out.ok = true;
    return out;
}

// What the law follows, and whether it may. `last_box_time` is when the last frame that carried
// a box arrived (the node's clock, `now`); it is all the validity reads, so the command stays
// valid through frames without a box and through frames the observer's gate rejects, and drops
// kGimbalCommandVisionTimeout after the last box whatever came in between. With the observer
// active the reference is its state as of its last step (at most one control tick old; on the
// ticks where the node does not step it - the capture hold and the terminal dropout - the node
// declares the command invalid instead of following a frozen state). Before the observer is
// active it is the measured sight line carried to now at its measured rate (`carried_*`: the
// guidance's own az_guid / el_guid, or on a frame without a box that sight line carried on to
// now). With `require_observer` there is no command before the observer is active.
struct GimbalCommandReference
{
    bool valid = false;
    double az = 0.0, el = 0.0, az_rate = 0.0, el_rate = 0.0;   // rad, rad/s
    bool from_observer = false;
};

inline GimbalCommandReference gimbalCommandReference(
    bool observer_valid, double lam_az, double lam_el, double lam_az_rate, double lam_el_rate,
    double carried_az, double carried_el, double carried_az_rate, double carried_el_rate,
    double now, double last_box_time, bool require_observer)
{
    GimbalCommandReference ref;
    const bool fresh = std::isfinite(last_box_time) &&
                       now - last_box_time < kGimbalCommandVisionTimeout && now >= last_box_time;
    if (!fresh || (require_observer && !observer_valid))
        return ref;
    if (observer_valid) {
        ref.az = lam_az; ref.el = lam_el; ref.az_rate = lam_az_rate; ref.el_rate = lam_el_rate;
    } else {
        ref.az = carried_az; ref.el = carried_el; ref.az_rate = carried_az_rate; ref.el_rate = carried_el_rate;
    }
    ref.valid = std::isfinite(ref.az) && std::isfinite(ref.el) &&
                std::isfinite(ref.az_rate) && std::isfinite(ref.el_rate);
    ref.from_observer = ref.valid && observer_valid;
    return ref;
}
