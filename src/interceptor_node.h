#pragma once

// InterceptorNode: the ROS2 node that wires the interceptor's guidance to the aircraft - the
// observer stack (leso_guidance.h: the gyro-decoupled line-of-sight filter, the optical
// expansion estimator, the scale-free range) and the controller (advanced_hybrid_controller.h).
// ODOMETRY-FREE: the IMU is the sole ego-motion source (orientation -> attitude, linear
// acceleration -> the ownship velocity integral); an optional radar relay (off in the profiles)
// gives a mid-course bearing, a trim of the ownship velocity and a cross-check of the boxes
// until the target is in the camera's view. Publishes collective thrust + body rates as
// quadrotor_msgs/ControlCommand.
// (Until 2026-12-28 the node also carried a relative IMM-UKF estimator and a second guidance
// backend over it; the leso backend reads neither, and both are gone.)
//
// Thread model: one MutuallyExclusive callback group for all subscriptions and one for the
// control timer; vision_mtx_ guards the radar track and the radar/vision handover state (and,
// nested, the observer stack on the bbox path), odom_mtx_ the IMU/strapdown state,
// control_cache_mtx_ the guidance cache written by the measurement callbacks and read by the
// control timer, leso_mtx_ the observer stack.

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/header.hpp>
#include <quadrotor_msgs/msg/control_command.hpp>
#include <quadrotor_msgs/msg/gimbal_command.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "utils.h"
#include "attitude_increment_inserter.h"
#include "camera_pose_history.h"
#include "imu_strapdown.h"
#include "advanced_hybrid_controller.h"
#include "gimbal_command.h"
#include "leso_guidance.h"

class InterceptorNode : public rclcpp::Node {
public:
    InterceptorNode();

private:
    void declare_parameters();
    void load_parameters();
    // Resolve cam_fx_/fy_/cx_/cy_ from camera.intrinsics or camera.fov_deg (no distortion model;
    // exactly one valid source is required or the node refuses to start). Must run before
    // anything consumes the intrinsics (the controller FOV clamp, pixel intake).
    void resolve_camera_intrinsics();
    void reset_control_cache();
    void start_control_timer();

    // Is vision currently delivering a consistent track? True when a validated box has been
    // seen within vision_lost_timeout_. Read by the radar relay only: it decides whether the radar
    // track may fill the guidance cache, and whether a vision loss ended in a miss.
    bool vision_delivering(double now) const;

    // ---- Radar relay -------------------------------------------------------------------------
    // Each report carries ONE object (target or interceptor) as a world-ENU nav_msgs/Odometry,
    // stamped with the MEASUREMENT epoch: the radar publisher holds every sample for the sensor
    // latency before sending, so header.stamp is genuinely in the past and the lag is recoverable.
    // A relative measurement needs both objects, so samples are paired by stamp.
    void radar_callback(const nav_msgs::msg::Odometry::SharedPtr msg, bool is_target);
    // Pairs the two tracks into the delay-compensated relative vector and its measured velocity:
    // what the relay's three consumers read (the ownship-velocity trim, the mid-course guidance
    // cache while vision delivers nothing, the bearing cross-check of the boxes before the vision
    // lock). The guidance takes no range from it: its range is the observer's scale-free one.
    void process_radar();
    // Mid-course guidance cache from the radar track while vision is absent: the sight line of
    // the relative pair and its rate from the measured relative velocity (differencing the
    // bearing of a 10 Hz, metre-noisy pair would inject noise straight into the lateral command).
    // has_bbox false and bbox_size 0: a frame of the radar track is no box.
    void fill_cache_from_radar(const Eigen::Vector3d& rel_pos, const Eigen::Vector3d& rel_vel,
                               double t_now, double dt_step);

    // The camera-vs-radar bearing gate a box must pass before the vision lock (radar.bbox_gate):
    // a detection off the radar track by more than radar.handover_max_bearing_err (widened by the
    // target's transverse motion over the radar delay) is a false positive - one of them fed to
    // the observer is enough to swing the line of sight. Called with vision_mtx_ held; `d_az_out`
    // receives the signed camera-minus-radar azimuth difference.
    bool bbox_matches_radar(const Eigen::Vector3d& los_nav, double* d_az_out);

    // The radar -> vision handover bookkeeping, run on every box while the radar relay is on.
    // Called with only radar-validated frames; bbox_ok false means "no usable detection this
    // frame". handover_frames_ consecutive validated frames spanning lock_min_duration_ lock the
    // guidance on vision; a validated box also keeps vision_delivering true. The systematic
    // camera/radar azimuth difference is smoothed here (bearing_err_ema_) for the radar track's
    // online yaw correction. Called with vision_mtx_ held.
    void update_vision_handover(bool bbox_ok, double t_now, double d_az);

    void bbox_callback(const vision_msgs::msg::Detection2D::SharedPtr msg);
    void control_timer_callback();
    void mission_launch_callback(const std_msgs::msg::Header::SharedPtr msg);
    void mission_callback(const std_msgs::msg::Bool::SharedPtr msg);

    // IMU: sole ego-motion input (ODOMETRY-FREE). Orientation -> attitude R_b2n; angular_velocity
    // -> the strapdown attitude and collision detection; linear_acceleration -> the strapdown
    // own-velocity integral dv_own = ∫(R_b2n·(f_imu − bias) − g)dτ and the per-camera-window
    // accumulator the bearing-rate law's lead term reads. The accumulator is drained by
    // bbox_callback each camera frame; it is a pure RELATIVE quantity per window, so there is no
    // long-term velocity drift in it.
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);

    // /fpv/gimbal (Imu): the orientation field is q_C_W in the FLU camera frame (x=fwd, y=left,
    // z=up) — the SAME convention as airsim_tracker and the hardware gimbal driver. This node's
    // guidance works in the RDF optical frame internally (x=right, y=down, z=fwd), so convert
    // FLU->RDF at intake:
    //   q_C_W_rdf = q_C_W_flu * R(R_b2c_base_^T),  since (FLU->ENU)*(RDF->FLU) = RDF->ENU.
    // R_b2c_base_ is the FLU(body)->RDF(cam) extrinsic. angular_velocity / orientation_covariance
    // are NOT consumed here. Every box is de-rotated with this stream at the box's stamp.
    void gimbal_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void attitudeIncrementCallback(const geometry_msgs::msg::Vector3Stamped::SharedPtr msg);

    // /mavros/extended_state (mavros_msgs/ExtendedState): the bridge's debounced landed
    // detector (relative altitude + confirm times). Read only at mission start: LANDED means
    // a GROUND launch that arms the controller's launch boost. Absent/stale data means "not
    // ground" — airborne handover and sim harnesses without the feed are unchanged.
    void extended_state_callback(const mavros_msgs::msg::ExtendedState::SharedPtr msg);

    // Initial body->camera mount: camera pitched -90 deg (optical axis along body +Z, up).
    Eigen::Matrix3d gimbal_R_b2c() const;

    void transition_to_state(MissionState new_state, const char* reason);
    void publish_mission_state(bool active);
    void stop();

    // ---- Camera / guidance configuration -----------------------------------------------------
    int cam_width_ = 640;
    int cam_height_ = 480;
    // Horizontal FOV in degrees; 0.0 = unset (resolved from camera.intrinsics instead).
    double cam_fov_deg_ = 0.0;
    // Resolved pinhole intrinsics (pixels). Set by resolve_camera_intrinsics() from either
    // camera.intrinsics (row-major K matrix, takes precedence) or a valid camera.fov_deg
    // (fx = fy = (W/2)/tan(fov/2), principal point at the image center). Pixel measurements
    // are made principal-point-relative (cx/cy subtracted) before they become sight lines.
    double cam_fx_ = 0.0;
    double cam_fy_ = 0.0;
    double cam_cx_ = 0.0;
    double cam_cy_ = 0.0;
    Eigen::Matrix3d R_b2c_ = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d R_b2c_base_ = Eigen::Matrix3d::Identity();
    // Semi-strapdown gimbal state (see parameter declaration for the convention).
    bool use_gimbal_ = false;
    // Camera-to-world quaternion q_C_W from /fpv/gimbal (Imu). Guarded by odom_mtx_.
    Eigen::Quaterniond latest_gimbal_q_ = Eigen::Quaterniond::Identity();
    bool gimbal_received_ = false;       // true once the first valid /fpv/gimbal msg arrives

    double dt_cam_ = 0.033;          // s, camera-frame dt (adaptive; updated from bbox timestamps)
    double last_bbox_cam_t_ = -1.0;  // last bbox timestamp (for dt_cam_ measurement)
    double control_rate_ = 100.0;

    std::unique_ptr<AdvancedHybridController> controller_;

    // The observer stack (leso_guidance.h): the per-angle LESO, the expansion estimator and the
    // scale-free range. It reads the measured sight line (pixel + matched camera pose) and the
    // ownship accel and closing speed; the guidance's relative vector is built from its two
    // angles and that range (the guidance-state block of the control timer, between its two
    // [guidance-state:...] marks). leso_mtx_ is taken INSIDE vision_mtx_ (bbox path) and
    // standalone in the control timer — never the reverse.
    leso::LesoParams leso_params_;
    leso::LesoStack leso_{leso_params_};
    std::mutex leso_mtx_;
    double last_leso_step_t_ = -1.0;
    double leso_yaw_ff_gain_ = 1.0;    // scale on x2_az heading feedforward
    double leso_yaw_ff_tau_ = 0.2;     // s, EMA on the yaw feedforward
    double leso_yaw_ff_max_ = 0.5;     // rad/s, cap on the yaw feedforward
    double leso_yaw_ff_ema_ = 0.0;
    double leso_prev_az_ = 0.0;        // previous tick's LOS: the basis of the ownship-closing projection;
    double leso_prev_el_ = 0.0;        // written by each observer step, read only from a mission's second step on
    // Full-rate diagnostics of the observer (std_msgs/Float64MultiArray on leso.debug_topic at
    // the control rate; empty topic disables). Layout is documented at the publish site in the .cpp.
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr leso_debug_pub_;
    std::string leso_debug_topic_;
    // MISSION gimbal pitch law (gimbal_command.h): the joint rate apm_bridge executes in MISSION
    // while the command is valid and fresh. No publisher = off, the bridge's own law.
    rclcpp::Publisher<quadrotor_msgs::msg::GimbalCommand>::SharedPtr gimbal_cmd_pub_;
    GimbalCommandParams gimbal_cmd_params_;
    bool gimbal_cmd_enable_ = false;
    bool gimbal_cmd_require_observer_ = false;
    double gcmd_last_box_time_ = std::numeric_limits<double>::quiet_NaN();   // node clock, when the last frame with a box arrived
    double gcmd_last_box_frame_ = -1.0;                                    // that frame's arrival time in the cache
    double gimbal_pose_arrival_ = std::numeric_limits<double>::quiet_NaN(); // node clock, when the last /fpv/gimbal message arrived
    rclcpp::TimerBase::SharedPtr gimbal_cmd_warn_timer_;                      // one shot: no subscriber on the command topic
    bool leso_vertical_pn_ = true;    // elevation PN as the vertical law
    bool leso_el_along_los_ = false;  // ... with its along-LOS part added (LesoInput::el_along_los)
    double leso_aim_drop_ = 0.0;       // m, aim below the visual centre
    leso::LesoOutput leso_dbg_;        // last LESO step output (diagnostics, and the previous tick's for the guidance)
    double leso_raw_az_ = 0.0;        // raw pixel+pose LOS of the last bbox (pre-observer)
    double leso_raw_el_ = 0.0;
    double leso_raw_t_ = -1.0;        // its header stamp
    double leso_raw_lat_ = 0.0;       // arrival wall time - stamp (transport latency)
    bool leso_raw_valid_ = false;
    bool leso_aim_drop_warned_ = false;  // said once that leso.aim_drop_m waits for a scale-free range
    bool leso_reinit_pending_ = false; // a box the tracker marked as re-initialised was seen; it reaches the
                                       // expansion estimator with the next frame fed to the LESO stack
    double leso_el_term_max_ = 3.0;    // m/s^2 terminal vertical el-term cap

    // ---- ROS interfaces ----------------------------------------------------------------------
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mission_sub_;
    rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr tracker_trigger_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<vision_msgs::msg::Detection2D>::SharedPtr bbox_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gimbal_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr attitude_inc_sub_;   // simulator attitude increments
    rclcpp::Subscription<mavros_msgs::msg::ExtendedState>::SharedPtr extended_state_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr radar_target_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr radar_own_sub_;
    rclcpp::Publisher<quadrotor_msgs::msg::ControlCommand>::SharedPtr control_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr mission_state_pub_;

    // ---- Radar relay state -------------------------------------------------------------------
    // Guarded by vision_mtx_ except the two latest samples (radar_mtx_) and the own-velocity
    // trim's flag and time (odom_mtx_).
    struct RadarSample {
        bool valid = false;
        double stamp = 0.0;                              // measurement epoch (NOT arrival time)
        Eigen::Vector3d pos = Eigen::Vector3d::Zero();    // world ENU
        Eigen::Vector3d vel = Eigen::Vector3d::Zero();    // world ENU
    };
    std::mutex radar_mtx_;
    RadarSample radar_target_;
    RadarSample radar_own_;
    bool radar_enable_ = false;
    std::string radar_topic_target_ = "/fpv/radar/target";
    std::string radar_topic_own_ = "/fpv/radar/interceptor";
    double radar_pair_window_ = 0.15;
    double radar_timeout_ = 1.0;
    double radar_max_delay_comp_ = 0.3;
    bool radar_own_vel_aiding_ = true;
    double radar_own_vel_tc_ = 5.0;
    double radar_own_vel_t_ = -1.0;
    bool own_vel_aided_ = false;
    bool radar_bbox_gate_ = true;
    double handover_max_bearing_err_ = 0.20;
    double radar_motion_gate_factor_ = 1.0;
    int handover_frames_ = 5;
    double lock_min_duration_ = 0.7;
    double vision_lost_timeout_ = 1.5;
    uint64_t radar_msg_target_ = 0;
    uint64_t radar_msg_own_ = 0;
    Eigen::Matrix3d radar_R_yaw_ = Eigen::Matrix3d::Identity();
    // Camera-vs-radar LOS azimuth discrepancy. A steady nonzero value is the radar/IMU world-frame
    // yaw mismatch and should be dialled out with radar.yaw_offset_deg; the node also applies its
    // EMA to the track as an online correction and logs it.
    double bearing_err_ema_ = 0.0;
    bool has_bearing_err_ = false;
    // The delay-compensated relative pair (guarded by vision_mtx_): its position is the range
    // reference of the bearing gate and of the re-intercept standoff, its measured velocity the
    // mid-course sight line's rate.
    Eigen::Vector3d radar_rel_pos_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d radar_rel_vel_ = Eigen::Vector3d::Zero();
    double radar_rel_time_ = -1.0;
    bool radar_has_rel_ = false;
    double radar_last_pair_t_ = -1.0;        // measurement epoch of the last consumed pair
    bool radar_track_announced_ = false;     // the BLIND_FLIGHT entry was logged for this track
    // Radar -> vision handover (guarded by vision_mtx_).
    bool vision_locked_ = true;      // radar disabled => vision owns guidance from the first frame
    int vision_frames_ = 0;
    double vision_lock_t0_ = -1.0;
    double last_vision_time_ = -1.0;
    // Re-intercept (radar.reintercept_enable): on a terminal vision-loss miss, re-engage the radar
    // relay for another pass instead of holding forever. had_terminal_attempt_ gates it to a vision
    // loss that followed a real terminal phase (it also arms the capture); reintercept_count_
    // bounds the attempts.
    bool reintercept_enable_ = false;
    int  reintercept_max_ = 2;
    double reintercept_kill_range_ = 1.0;
    double reintercept_min_range_ = 15.0;
    int reintercept_count_ = 0;
    bool had_terminal_attempt_ = false;
    double frozen_thrust_ = 0.0;
    double frozen_rate_x_ = 0.0;
    double frozen_rate_y_ = 0.0;
    double frozen_rate_z_ = 0.0;

    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::CallbackGroup::SharedPtr timer_callback_group_;

    // ---- Guidance cache (written by measurement callbacks, read by the control timer) ---------
    // What the control timer is handed between frames: the measured sight line of the last box
    // (carried on at its measured rates through a frame without one and over the box latency)
    // while the observer has no output - the launch quarantine -; afterwards the guidance reads
    // the observer's own angles and range.
    std::mutex control_cache_mtx_;
    struct ControlCacheData {
        bool valid = false;
        bool has_bbox = false;
        double los_az_world = 0.0;   // rad, the sight line in the world (ENU: az = atan2(y, x))
        double los_el = 0.0;         // rad, el = +asin(z)
        double los_rate = 0.0;       // rad/s, EMA of the measured azimuth bearing rate
        double los_el_rate = 0.0;    // rad/s, the elevation's bearing-rate EMA
        double source_time = 0.0;    // the frame's stamp
        double update_time = 0.0;    // its arrival (the control timer's clock)
        double bbox_size = 0.0;      // px, the box width (0 on a frame without a box)
        // Ownship world accel over the last camera window (IMU preintegration; the bearing-rate
        // law's lead input).
        Eigen::Vector3d a_own = Eigen::Vector3d::Zero();
    };
    ControlCacheData control_cache_;
    // The time of the last measurement step (a box message or a consumed radar pair): the
    // window the guidance cache's ownship accel is divided by. Guarded by vision_mtx_.
    double last_step_time_ = -1.0;

    MissionStateMachine mission_state_;

    // ---- Vision gate -------------------------------------------------------------------------
    // A frame with a usable box reached the guidance (or a radar fix arrived first): from there
    // the cache is filled on every frame and the observer is fed every validated box; before it
    // nothing of a frame reaches them. (Until 2026-12-28 the IMM-UKF estimator's `initialized`
    // stood here: it set on the first frame with a usable box, or on the first radar fix.)
    bool vision_initialized_ = false;      // guarded by vision_mtx_
    // Guards vision_initialized_, the radar track and the radar/vision handover state, and - taken
    // inside it, never the other way round - the observer stack on the bbox path.
    std::mutex vision_mtx_;

    // ---- IMU strapdown / ego state (guarded by odom_mtx_) -------------------------------------
    std::mutex odom_mtx_;
    // ODOMETRY-FREE ego state: attitude + preintegrated velocity change from the IMU only.
    Eigen::Matrix3d latest_R_b2n_ = Eigen::Matrix3d::Identity();   // body FLU -> world ENU
    CameraPoseHistory gimbal_history_;      // the /fpv/gimbal stream: every box is de-rotated with it (odom_mtx_)
    uint64_t attitude_inc_applied_ = 0;     // simulator attitude increments inserted into the strapdown attitude
    uint64_t attitude_inc_heard_ = 0;       // ... received from the bridge
    double attitude_inc_heard_imu_time_ = -1.0;   // IMU time of the last frame when one was heard (odom_mtx_)
    // Simulator attitude increments (bridge 0x17), each dated at the attitude time it belongs
    // to: inserted into the strapdown attitude at that time, between its own integration steps
    // (odom_mtx_). See attitude_increment_inserter.h.
    AttitudeIncrementInserter attitude_increment_inserter_;
    bool gyro_attitude_during_mission_ = false;
    bool mission_gyro_initialized_ = false;
    Eigen::Quaterniond mission_gyro_attitude_ = Eigen::Quaterniond::Identity();
    Eigen::Vector3d imu_bias_ = Eigen::Vector3d::Zero();           // accel bias (body frame)
    Eigen::Vector3d dv_own_accum_ = Eigen::Vector3d::Zero();       // ∫(R(f-b)-g)dt since last cam frame
    Eigen::Vector3d last_dv_own_ = Eigen::Vector3d::Zero();        // last drained camera window
    Eigen::Vector3d latest_a_world_ = Eigen::Vector3d::Zero();     // latest gravity-corrected world accel (the observer's known input)
    double latest_f_axis_ = std::numeric_limits<double>::quiet_NaN();  // accelerometer specific force along body up (m/s^2), guarded by odom_mtx_

    double last_imu_time_ = -1.0;
    double sim_start_time_ = -1.0;
    bool yaw_align_init_ = false;

    // PN lateral LOS bearing-rate EMA state (lambda_dot from the measured bearing).
    double prev_los_az_world_ = 0.0;
    double prev_los_t_ = -1.0;
    bool has_prev_los_ = false;
    double los_rate_ema_ = 0.0;
    // the elevation's bearing-rate EMA (same alpha as los_rate_ema_): carries the measured sight
    // line through a frame without a box and over the box latency while the observer has no output
    double los_el_rate_ema_ = 0.0;
    double prev_los_el_ = 0.0;

    // Terminal coast-on-dropout state: last good (detected) command + when/where it was captured.
    double last_bbox_time_ = 0.0;
    double last_good_range_ = 1e9;
    bool has_frozen_cmd_ = false;
    // Capture lockout: latched true once the UAV reaches capture_range of the target. After capture
    // the interceptor HOLDS (level-and-hold) for the rest of the mission — resuming normal guidance
    // on a reacquired-and-now-distant target is what flies the UAV off after a clean close approach.
    bool captured_ = false;
    // Brake-scoped ownship velocity (capture hold): seeded at capture from the last good closing
    // speed, then strapdown-integrated in imu_callback. Guarded by odom_mtx_.
    Eigen::Vector3d v_own_brake_ = Eigen::Vector3d::Zero();
    bool brake_vel_seeded_ = false;
    // Always-on ownship velocity (world frame) from IMU strapdown. Robust damping signal for the
    // vertical guidance: the vertical-rate P-law cascade needs its high-frequency content.
    // Drifts long-term from accel bias, but the high-frequency component (what damping needs) is
    // accurate; reset on mission launch.
    Eigen::Vector3d own_vel_ = Eigen::Vector3d::Zero();
    // Latest landed state from the bridge (guarded by odom_mtx_); stale/unknown = airborne.
    uint8_t landed_state_ = mavros_msgs::msg::ExtendedState::LANDED_STATE_UNDEFINED;
    double landed_state_t_ = -1.0;
    // A mission triggered in the air starts from rest (controller.standing_start): an RC takeoff
    // and hover handover. Declared, not measured - the node carries no velocity before the
    // trigger - so it must be off wherever missions start in the air moving. A ground launch
    // (landed state ON_GROUND) takes precedence over it.
    bool   standing_start_ = false;
    // Ground-launch boost configuration (launch.* params; the profile's values).
    bool   launch_enable_ = true;
    double launch_thrust_g_ = 4.0;
    double launch_release_accel_ = 2.0;      // m/s^2, body-axis acceleration that says the craft is free (0: not detected)
    double launch_release_debounce_ = 0.02;  // s, it must stay above that for this long
    double launch_exit_speed_ = 5.0;         // m/s, fallback exit: climb rate or speed along the launch axis
    double launch_max_duration_ = 2.0;       // s, safety timeout
    bool   launch_stall_warned_ = false;   // the "launch boost timed out" warning went out for this launch
    bool   launch_boost_armed_ = false;    // this mission armed the boost: its end is logged once, even if it ends inside its first tick
    bool   launch_end_logged_ = false;
    // Collision detection (AirSim/real HW only): a gyro spike vs the
    // last commanded body rate signals physical contact -> intercept success -> COMPLETED. Gated on
    // !use_simulation_: the ROS2 Python sim has ground-truth range and judges intercept externally.
    bool collision_detected_ = false;
    bool collision_detection_enable_ = false;
    double collision_min_bbox_px_ = 0.0;
    bool use_imu_axial_speed_ = false;
    double capture_range_ = 2.0;
    bool use_simulation_ = false;
    Eigen::Vector3d latest_gyro_ = Eigen::Vector3d::Zero();   // body angular velocity from the IMU
    // Min range seen this mission: read by the radar relay's re-intercept verdict (a closest
    // approach inside radar.reintercept_kill_range counts as a hit, no re-attempt).
    double min_range_seen_ = 1e9;
    // Vision-only running min of the guidance's range (advances only on cache.has_bbox frames). Anchors
    // range_reopened so the fly-through detector isn't poisoned by a radar-filled cache during
    // a radar re-engage. Reset on mission launch and on each re-intercept.
    double min_vision_range_ = 1e9;
    // The last second of box sizes with their stamps, newest last: the width-free witness of a real
    // terminal approach for the fly-through detector (terminal_vision_range_grown). A scale-free
    // range alone cannot be trusted with it: a tracker box that steps makes the expansion spike and
    // the range dip below 15 m 30 m from the target (2026-12-21).
    static constexpr int kBboxHistory = 128;
    std::vector<double> bbox_history_t_ = std::vector<double>(kBboxHistory, 0.0);
    std::vector<double> bbox_history_size_ = std::vector<double>(kBboxHistory, 0.0);
    int bbox_history_n_ = 0, bbox_history_head_ = 0;
    double bbox_history_stamp_ = -1.0;       // the stamp of the frame last remembered
    // The box size (px) remembered a second before t_now: the newest sample stamped at or before
    // t_now - 1 s and not older than t_now - 1.25 s; NaN when the memory holds none (the first
    // second of a mission, a dropout a second ago).
    double bbox_one_second_ago(double t_now) const;
    double reopen_since_ = -1.0;             // t of the current run of reopened range ticks

    double ctrl_coeff_ = 1.0;
    double g_ = 9.81;              // gravity (from physics.g config)
    Eigen::Vector3d last_cmd_ = Eigen::Vector3d::Zero();
};
