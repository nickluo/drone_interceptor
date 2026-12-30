Respond terse like smart caveman. All technical substance stay. Only fluff die.

Rules:
- Drop: articles (a/an/the), filler (just/really/basically), pleasantries, hedging
- Fragments OK. Short synonyms. Technical terms exact. Code unchanged.
- Pattern: [thing] [action] [reason]. [next step].
- Not: "Sure! I'd be happy to help you with that."
- Yes: "Bug in auth middleware. Fix:"

Switch level: /caveman lite|full|ultra|wenyan
Stop: "stop caveman" or "normal mode"

Auto-Clarity: drop caveman for security warnings, irreversible actions, user confused. Resume after.

Boundaries: code/commits/PRs written normal.

# drone_interceptor — Copilot Instructions

Vision-based drone interception. Single ROS2 node (`interceptor_node`): an observer stack (per-angle LESO on the de-rotated line of sight, the optical expansion, the scale-free range) + analytical controller (PN on the measured bearing rate until the observer is active, then its channel commands). No target estimator. See `AGENTS.md` for full reference.

## Architecture

```
InterceptorNode : public rclcpp::Node — ROS wiring, IMU strapdown, vision gate, radar relay, control timer, NO acados
leso_guidance.h                — observer stack: MultiRateLESO3, EtaSlopeEstimator, LesoStack (header-only)
advanced_hybrid_controller.h   — AdvancedHybridController: the guidance laws + attitude/thrust allocation (header-only)
utils.h                        — MissionStateMachine + fixed-size Eigen aliases (header-only)
guidance_limits.h              — pixelToLosNav, axial-speed / terminal speed floor / fly-through-anchor helpers
imu_strapdown.h                — gyro attitude integration
camera_pose_history.h          — timestamped camera orientation ring buffer (delay compensation)
attitude_increment_inserter.h  — simulator attitude increments, inserted at their own time
```

### Interceptor node

- `InterceptorNode : public rclcpp::Node` — fully standalone, no base class; the package's one node
  (`launch_interceptor.py`, yaml key `interceptor_node:`, ready line `Interceptor node ready (leso guidance, ODOMETRY-FREE, IMU strapdown).`)
- **No acados solver** — links only `m`. No codegen step needed.
- **What it measures about the target** — only what the observer stack does: the measured sight line
  (pixel + matched camera pose, `pixelToLosNav`) and the box's growth (optical expansion = slope of
  ln size). No estimator state, no width prior; the one range is the scale-free `R_sf = Vc_own / eta`
  (ownship closing speed over the optical expansion). (Until 2026-12-28 the node also carried a
  relative IMM-UKF estimator and a second guidance backend over it; both are gone.)
- **IMU strapdown**: odometry-free ego-motion from the IMU only — orientation → attitude, gyro →
  strapdown attitude integration + collision detection, linear_acceleration → per-camera-window `dv_own`
  and the always-on own velocity; the accelerometer bias is the `imu_bias` parameter (offline
  calibration, `test/imu_bias_calibration.py`)
- **Controller**: PN on the measured bearing rate while the observer has no output, the observer's
  channel commands once it has, FOV keep-in-frame guard, axial jerk limit, speed caps on the
  scale-free range, ground-launch boost (held attitude + `launch.thrust_g` until the accelerometer
  shows the craft free)
- **Control output**: `quadrotor_msgs::ControlCommand` — `collective_thrust` + body rates `[omega_x, omega_y, omega_z]`
- **Thread safety**: `std::mutex`; lock order `vision_mtx_` -> `leso_mtx_` on the bbox path, `leso_mtx_` alone in the timer
- **Topics** (all names overridable via `topics.*` params): imu=`/mavros/imu/data`, bbox=`/fpv/target_bbox`,
  gimbal=`/fpv/gimbal`, mission_launch=`/fpv/tracker_trigger`, mission=`/fpv/mission_start`,
  control=`/fpv/control_command`, mission_state=`/fpv/mission_state`, and - only while
  `gimbal.command_enable` is true (on in the profile since 2026-12-30) - gimbal_command=`/fpv/gimbal_command`
  (`quadrotor_msgs/msg/GimbalCommand`)
- **Radar relay (optional, `radar.enable`, off by default; never flown with this guidance - ROS harness only)**:
  `/fpv/radar/target` + `/fpv/radar/interceptor` (`nav_msgs/Odometry`, world ENU, `header.stamp` = measurement
  epoch) paired by stamp into a delay-compensated relative vector and its measured velocity: the mid-course
  sight line and its analytic rate while vision delivers nothing, a trim of the IMU own velocity, and a
  camera-vs-radar bearing gate on every box before the vision lock. The guidance's range is never the
  radar's. See `AGENTS.md` for the full contract.

## Build

```bash
cd ~/workspace/fpv_ws && colcon build --packages-select drone_interceptor
```

- C++17, Release mode, `ament_cmake`
- `interceptor_node` links: `m` only
- No codegen / no external solver dependencies beyond `Eigen3` (system package)

### Executable target

| Target | Source | Launch |
|--------|--------|--------|
| `interceptor_node` | `src/interceptor_node.cpp` | `launch_interceptor.py` |

## Conventions

- **Quaternion convention**: scalar-first `[w, x, y, z]` (differs from ROS `[x, y, z, w]`)
- **Control**: `[omega_x, omega_y, omega_z, thrust_accel]` as body rates + collective thrust (m/s²)
- **Naming**: `snake_case` vars/methods, `PascalCase` classes, `UPPER_CASE` constants, trailing `_` for members
- **Headers**: `#pragma once`, system → ROS → project
- **Eigen**: heavy use — fixed-size aliases (`Vector6d`, `Matrix6d`) and dynamic `VectorXd`
- **Comments**: mixed English and Chinese (中文)

## Key Files

| Path | Purpose |
|------|---------|
| `src/leso_guidance.h` | The observer stack: `MultiRateLESO3`, `EtaSlopeEstimator`, `LesoStack` (header-only) |
| `src/advanced_hybrid_controller.h` | `AdvancedHybridController` — the guidance laws + thrust allocation (header-only) |
| `src/gimbal_command.h` | The MISSION gimbal pitch law: the joint angle to the plane's nearest point to the sight line and its feed-forwards, as a rate for apm_bridge (header-only; the node alone includes it) |
| `test/gimbal_command_test.cpp` | The law: the joint angle, the signs, the feed-forwards as central differences, the error-rate bound, the clamp, the reference's sticky validity, the pose-age gate |
| `doc/gimbal_command_implementation.md` | The MISSION gimbal command (P17): why not the world elevation, the law, the node's publish, the bridge executor, the real-gimbal bench and the simulator batches |
| `src/interceptor_node.h` | Node class declaration (members, nested cache/sample structs) |
| `src/interceptor_node.cpp` | Node method definitions + `main()` |
| `src/utils.h` | MissionStateMachine, fixed-size Eigen aliases, `clamp` (header-only) |
| `src/guidance_limits.h` | `pixelToLosNav`, axial-speed / terminal speed floor / fly-through-anchor helpers (header-only) |
| `src/imu_strapdown.h` | gyro attitude integration (header-only) |
| `src/camera_pose_history.h` | timestamped camera orientation buffer (header-only) |
| `src/attitude_increment_inserter.h` | simulator attitude increments inserted at their own time (header-only) |
| `config/interceptor_params.yaml` | Runtime parameters - the REAL machine's profile since 2026-12-07 (real camera, calibrated imu_bias; simulators override those - see AGENTS.md "The guidance") |
| `config/harness_params.yaml` | The ROS harness's frozen profile (the values of 2026-12-07, before the real machine's went in) |
| `config/bench_rig_params.yaml` | The bench rig's profile (a copy of the main profile as it was before 2026-12-07 + rig overrides; keys it does not carry run at the node's declared defaults) |
| `prototype/ros2_sim_node.py` | ROS2 harness driving the real C++ node (incl. simulated radar relay) |
| `prototype/sim_test_leso.py`, `prototype/leso_core.py` | The 2026-11 pure-Python design of the observer, closed loop (not a mirror of the C++ stack) |
| `prototype/run_scenario.sh` | One-shot scenario runner: launches the node, drives it, prints the summary |
| `test/guidance_chain_test.cpp`, `test/guidance_chain_golden.h` | Bit identity of the observer stack and the controller on five synthetic engagements in closed loop, through a restatement of the node's leso glue (the restatement's limits are in the test's header) |
| `test/controller_camera_hold_test.cpp` | The camera-azimuth hold from the observer's activation on (`controller.yaw_hold_rate_max` / `yaw_hold_twist_frac` / `lateral_rate_max`; all 0 = the former law bit for bit) and `cameraAzimuthRate` |
| `test/attitude_decoupling_bench.cpp`, `test/attitude_decoupling_golden.h` | The hold's closed-loop bench on the golden test's Engagement; a law-on golden |
| `test/so3_spec_reference.h`, `test/so3_spec_reference_test.cpp` | The spec `doc/so3_decoupled_control_spec.md` as a reference implementation, its Test 2 against the flying tail, and the flying tail pinned bit for bit on `compute_control` |
| `test/derotation_shake_test.cpp` | The node's de-rotation under a roll and pitch shake (the spec's Test 1) and the negative controls that must fail |
| `doc/so3_decoupled_implementation.md` | The spec assessed clause by clause, the roll/azimuth coupling of the pitch-only gimbal, the hold and what it costs in flight |

## Pitfalls

- `use_simulation` defaults `False` in the launch — verify before sim runs
- Radar relay is OFF unless `radar.enable` / `launch_interceptor.py use_radar:=True`; never flown with
  this guidance (ROS harness only)
- The measured sight line rides on the focal length (`cam_fx_`: from `camera.intrinsics`, else from `camera.width_px` + `camera.fov_deg`):
  it turns pixels into angles and sets the controller's FOV half-angles (the observer stack reads the box
  size in pixels, a growth rate the same at any pixel scale). The launch defaults carry the REAL camera
  (1920x1200 / 71.51°) while `airsim_settings.json`'s camera "0" is 1536x960 / 72° - the AirSim mission
  writes the simulator camera into the node's profile; the bridge and the tracker carry their own copy of it
- `Eigen` is not declared in `package.xml` — rosdep won't install it; manual system install required
- The camera-azimuth hold (2026-12-29) is off in every profile for a reason: in the simulator the
  world-vertical hold points better and misses wider (acceptance, 8 pairs: camera error -0.59 deg,
  pre-strike miss +0.20 m); the thrust-axis rotation cuts the camera error 40-60 % only with the
  vehicle's yaw loop provisioned, and the hits and the pre-strike miss do not improve with it; the
  0.5 rad/s lateral cap is not flyable in the turning geometries. Pointing is not what limits the
  pre-strike miss. See AGENTS.md "Camera-azimuth hold" and `doc/so3_decoupled_implementation.md`.
- Rotations join the body rates in the BODY frame: a world-frame rotation vector added to the body
  rates is a different rotation (the first version of the hold's thrust-axis part moved the thrust axis).
- The MISSION gimbal command (2026-12-29, `gimbal.command_enable`, on in the profile since 2026-12-30) targets the
  plane's point nearest the sight line, never the camera's world elevation: a pitch-only joint cannot
  correct the elevation change a body rotation causes, and a fade towards the zenith deadlocks at the
  AIM pose. Its gain is bounded by what the tracker can follow: gain x row offset is image motion,
  and at gain 6 the simulator's tracker lost the balloon and the command ran away - hence
  `gimbal.error_rate_max` (15 deg/s). Pass `--param name=value` to the mission script, never
  `name:=value`. The camera-on-gimbal parameters live in the `gimbal:` block (`gimbal.use_gimbal`,
  `gimbal.gimbal_window_min_deg`, `gimbal.gimbal_window_keep_frac`; moved there on 2026-12-30 - the
  former `camera.` / `controller.` names are ignored silently). See AGENTS.md "MISSION gimbal
  command from the guidance node" and `doc/gimbal_command_implementation.md`.
