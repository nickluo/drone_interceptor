#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

inline double bounded_target_axial_speed(double own_speed, double relative_speed, double limit)
{
    if (!std::isfinite(own_speed) || !std::isfinite(relative_speed) ||
        !std::isfinite(limit) || limit < 0)
        throw std::invalid_argument("invalid target axial speed inputs");
    const double target_speed = own_speed + relative_speed;
    // A monocular scale error is not evidence of a target moving at the configured bound.
    return std::abs(target_speed) <= limit ? target_speed : 0.0;
}

inline double terminal_vision_range_minimum(double previous, double distance, double bbox_size)
{
    if (!std::isfinite(previous) || previous < 0 || !std::isfinite(distance) || distance < 0 ||
        !std::isfinite(bbox_size) || bbox_size < 0)
        throw std::invalid_argument("invalid terminal range inputs");
    return bbox_size >= 80 ? std::min(previous, distance) : previous;
}

// The same anchor where no pixel size means "close" (the leso backend's fly-through detector):
// the box must have grown by this factor over the last second. A ratio of one target's own box
// carries no width: a craft closing at 12-40 m/s first reads it at 15-50 m (1.98 and more at
// 15 m on 60 recorded passes of 2026-12-21), while a tracker box that steps - which drops the
// scale-free range to 0.4x for a few tenths of a second - read 1.54.
inline constexpr double kTerminalBoxGrowth = 1.8;

// The fly-through detector's other half on that backend: the range must stay beyond the minimum
// by its margin for this long before the pass counts. A craft that flew through keeps opening; the
// scale-free range near a pass does not - it jumps for a few tenths of a second when the expansion
// stumbles, which ended two engagements of 2026-12-21 0.33-0.40 s early.
inline constexpr double kReopenHoldS = 0.4;

// One tick of that persistence. `since` (kept by the caller, -1 = no run): the time the current run
// of reopened ticks began. Returns whether the run has lasted kReopenHoldS; resets `since` when the
// range is not reopened on this tick.
inline bool reopen_persisted(bool reopened_now, double t_now, double& since)
{
    if (!std::isfinite(t_now))
        throw std::invalid_argument("invalid reopen time");
    if (!reopened_now) {
        since = -1.0;
        return false;
    }
    if (!(since >= 0.0) || t_now < since)
        since = t_now;
    return t_now - since >= kReopenHoldS;
}

// `previous`: the running minimum so far; `distance`: the range the guidance holds; `bbox_now`
// and `bbox_one_second_ago`: the box sizes (px) now and a second ago - none a second ago (not
// finite, or 0) anchors nothing.
inline double terminal_vision_range_grown(double previous, double distance, double bbox_now,
                                          double bbox_one_second_ago)
{
    if (!std::isfinite(previous) || previous < 0 || !std::isfinite(distance) || distance < 0 ||
        !std::isfinite(bbox_now) || bbox_now < 0)
        throw std::invalid_argument("invalid terminal range inputs");
    const bool grown = std::isfinite(bbox_one_second_ago) && bbox_one_second_ago > 0 && bbox_now > 0 &&
                       bbox_now >= kTerminalBoxGrowth * bbox_one_second_ago;
    return grown ? std::min(previous, distance) : previous;
}

inline double braking_speed_limit(double distance, double deceleration, double delay)
{
    if (!std::isfinite(distance) || distance < 0 || !std::isfinite(deceleration) ||
        deceleration <= 0 || !std::isfinite(delay) || delay < 0)
        throw std::invalid_argument("invalid braking envelope");
    const double lag_velocity = deceleration * delay;
    return std::sqrt(lag_velocity * lag_velocity + 2 * deceleration * distance) - lag_velocity;
}

// The terminal speed floor's law: once the target is observable (`target_observable`) and the
// measured LOS is stable, the speed demand is floored. What "observable" means is the caller's:
// the box width in pixels (imm_ukf backend, below) or the scale-free range (leso backend).
inline double terminal_speed_floor_cap_observable(double cruise_speed, double capped_speed, double floor,
                                                   bool target_observable,
                                                   double los_rate, double los_rate_threshold)
{
    if (!std::isfinite(cruise_speed) || cruise_speed < 0 ||
        !std::isfinite(capped_speed) || capped_speed < 0 ||
        !std::isfinite(floor) || floor < 0 ||
        !std::isfinite(los_rate) || !std::isfinite(los_rate_threshold) ||
        los_rate_threshold < 0)
        throw std::invalid_argument("invalid terminal speed floor inputs");
    if (!target_observable || std::abs(los_rate) > los_rate_threshold)
        return capped_speed;
    return std::min(cruise_speed, std::max(capped_speed, floor));
}

// The same law keyed on the box width: a pixel threshold, which moves with the target's width
// (40 px is 38 m for the simulator's balloon and 27 m for the real target). The imm_ukf backend's.
inline double terminal_speed_floor_cap(double cruise_speed, double capped_speed, double floor,
                                        double bbox_size, double bbox_threshold,
                                        double los_rate, double los_rate_threshold)
{
    if (!std::isfinite(bbox_size) || bbox_size < 0 ||
        !std::isfinite(bbox_threshold) || bbox_threshold <= 0)
        throw std::invalid_argument("invalid terminal speed floor inputs");
    return terminal_speed_floor_cap_observable(cruise_speed, capped_speed, floor,
                                                bbox_size >= bbox_threshold, los_rate, los_rate_threshold);
}

// The scale-free range of the leso backend: the ownship closing speed over the optical
// expansion (own closing speed x time-to-go; no target width). Measurable only with a positive,
// finite expansion and a closing speed of at least vc_min: below that the quotient is the ratio
// of two small numbers whose difference - the target's own radial motion - is comparable to them.
struct ScaleFreeRange { bool measured; double range; };

inline ScaleFreeRange scaleFreeRange(double vc_own, double eta, double vc_min)
{
    if (!std::isfinite(vc_min) || vc_min < 0)
        throw std::invalid_argument("invalid scale-free range inputs");
    const bool measured = std::isfinite(vc_own) && std::isfinite(eta) && vc_own >= vc_min && eta > 0.0;
    return ScaleFreeRange{measured, measured ? vc_own / eta : 0.0};
}

// Per-pixel gain of the image-speed cap for a cap given per metre of range (the imm_ukf
// backend, which has a range from the width prior). The controller applies max(floor,
// gain_px / bbox_px) with bbox_px = focal * width / range, i.e. a cap of
// (gain_px / (focal * width)) * range: the slope in (m/s)/m (1/s) is the camera- and
// target-independent form of the tuning, and this is the gain for the camera and the target
// actually flown (the resolved focal length and the width prior). The leso backend applies the
// slope to its scale-free range directly (AdvancedHybridController::set_scale_free_speed_laws).
inline double image_speed_gain_px(double slope, double focal_px, double width_m)
{
    if (!std::isfinite(slope) || slope <= 0 ||
        !std::isfinite(focal_px) || focal_px <= 0 ||
        !std::isfinite(width_m) || width_m <= 0)
        throw std::invalid_argument("invalid image speed slope, focal length or target width");
    return slope * focal_px * width_m;
}

inline double vertical_closure_speed_limit(double horizontal_speed, double horizontal_distance,
                                          double height_error)
{
    if (!std::isfinite(horizontal_speed) || horizontal_speed < 0 ||
        !std::isfinite(horizontal_distance) || horizontal_distance < 0 ||
        !std::isfinite(height_error))
        throw std::invalid_argument("invalid closure geometry");
    if (horizontal_distance < 1e-3)
        return std::numeric_limits<double>::infinity();
    return horizontal_speed * std::abs(height_error) / horizontal_distance;
}

// Terminal arrival vertical speed: the geometric rate that nulls the remaining height error
// exactly by arrival (t_go = range / closing_speed), scaled by `margin` (>1 leaves headroom for
// the vertical tracking lag of the K_az/a_z_limit loop). Sign matches height_error: positive
// height error (target above) demands a climb.
inline double terminal_arrival_vertical_speed(double height_error, double range,
                                              double closing_speed, double margin)
{
    if (!std::isfinite(height_error) || !std::isfinite(range) || range <= 0 ||
        !std::isfinite(closing_speed) || closing_speed <= 0 ||
        !std::isfinite(margin) || margin < 0)
        throw std::invalid_argument("invalid terminal arrival geometry");
    return margin * height_error * closing_speed / range;
}

// Terminal arrival axial speed: the dual of the law above. Given the vertical rate the airframe
// is ACTUALLY delivering, the horizontal closure that lets that climb null the height error by
// arrival is margin * climb_rate * horizontal_distance / |height_error| (the inverse of
// vertical_closure_speed_limit). Returns infinity when the geometry cannot bind (no horizontal
// distance, no height error), so the caller can apply it as a plain cap.
inline double axial_speed_for_arrival(double climb_rate, double horizontal_distance,
                                      double height_error, double margin)
{
    if (!std::isfinite(climb_rate) || climb_rate <= 0 ||
        !std::isfinite(horizontal_distance) || horizontal_distance < 0 ||
        !std::isfinite(height_error) || !std::isfinite(margin) || margin <= 0)
        throw std::invalid_argument("invalid arrival axial geometry");
    if (horizontal_distance < 1e-3 || std::abs(height_error) < 1e-6)
        return std::numeric_limits<double>::infinity();
    return margin * climb_rate * horizontal_distance / std::abs(height_error);
}
