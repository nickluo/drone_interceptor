# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

Vision-based drone interception. A ROS2 (ament_cmake, C++17) package that runs a pursuer UAV to intercept a moving target using onboard vision (a 2D detection bbox). One node: a relative IMM-UKF target estimator with an analytical PN/IBVS controller — no acados, no codegen. (The former acados NMPC variants — quaternion and dual-quaternion — were removed; history is in git.)

`AGENTS.md` (`.github/copilot-instructions.md` carries an abridged copy of its architecture, build, conventions, key-files and pitfalls sections - no LESO backend and no full radar contract) is the authoritative, detailed reference for architecture, conventions, estimator design, and pitfalls. Read it for depth; this file gives the actionable summary and the exact commands.

## Build & Run

**Workspace root is `/home/nick/workspace/fpv_ws`** (this package lives at `src/drone_interceptor`).

### Manual dependencies (not in package.xml)

`Eigen3` must be installed on the system yourself — it is NOT declared in `package.xml`, so `rosdep` will not install it. `quadrotor_msgs` (the `ControlCommand` type) is also an external package dependency.

### Build

No codegen step — build directly:

```bash
cd /home/nick/workspace/fpv_ws
colcon build --packages-select drone_interceptor
source install/setup.bash
```

### Run

```bash
ros2 launch drone_interceptor launch_relative_imm_ukf.py   # the packaged profile: IMM-UKF estimator + leso guidance backend (guidance.backend: "leso")

# IMM-UKF with radar relay mid-course guidance (needs airsim_tracker/radar_launch.py running)
ros2 launch drone_interceptor launch_relative_imm_ukf.py use_radar:=True
```

The launch loads `config/relative_imm_ukf_params.yaml`. Note: `use_simulation` defaults to `False` in the launch — verify it before sim runs.

## Testing

- `colcon test --packages-select drone_interceptor` runs the tests wired in CMake (20: 18 C++ regression binaries, the static parameter test and the node startup test): `guidance_limits_test` (axial-speed / terminal-floor / vision-range math), `controller_thrust_test` (gimbal FOV thrust direction and vertical braking), `camera_pose_history_test` (timestamped pose buffer), `controller_launch_hold_test` (the held attitude and thrust of a latch launch, its fallback exits), `controller_launch_release_test` (the latch release from the accelerometer; 27 mutants killed), `controller_rail_exit_test` (bit identity of an airborne engagement and of the boost without an accelerometer reading against the tables recorded from commit 948629b, and of the observer stack against its table re-recorded on 2026-12-21 (the width-free stack, the azimuth clamp's order), plus the ground-launch-only guidance branches; 39 mutants of the four controller/stack tests all killed), `controller_gimbal_window_test`, `controller_arrival_axial_cap_test`, `controller_leso_el_term_test`, `controller_leso_along_los_test` (the elevation command's along-LOS part: one rate-limited a_el for both halves, the ramp to 0 while the elevation law is dropped, the backward-only nose-down gate; flag off = the former law), `controller_standing_start_climb_test` (a hover handover's climb held to the collision course's rate during the launch quarantine; 28 hand-written mutants of the law all killed, 3 survivors of the first version closed) `controller_scale_free_test` (the leso backend's scale-free relative vector and speed laws: the command is the same for boxes 8, 40 and 200 px wide, the launch ceiling and the 0.88 speed floor while the range is not trusted, the caps and the terminal floor's range gate on the trusted range, the dither off; 35 mutants of the stack, the controller and the node all killed by the C++ tests as well as by the static test), `controller_launch_quarantine_test` (a ground launch's five quarantine settings: the climb bound and its acceleration cap, the lateral reference's slew cap and continuity, the quarantine law's LOS-rate EMA, the heading's roll compensation of the camera on its pitch joint and its budget; all five 0 = the former law), `attitude_increment_inserter_test`, `leso_guidance_test`, `leso_eta_slope_test`, `leso_eta_gate_test`, and the static `leso_params_consistency_test` (declared defaults = `LesoParams` struct defaults and the boost's six `launch.*` keys = profile; other keys may differ (the launch block's five quarantine keys are declared 0) - a profile that omits one of them runs the declared, former value, so read `[LESO-CFG]` in the node log for the speed cap and bank taper too; the ground-launch gate's and the standing start's plumbing).
- `test/relative_imm_ukf_topics_test.py` — ROS graph regression (topics, params). Run with `python3 -m unittest` in the sourced workspace.
- Algorithm verification lives in `prototype/`:
  - `prototype/sim_test_relative_imm_ukf.py` — pure-Python mirror of the C++ IMM-UKF + PN/IBVS controller run against simplified quadrotor dynamics + camera model. This is the de-facto test for the estimator/controller.
  - `prototype/ros2_sim_node.py` — ROS2 simulation harness that publishes `/mavros/imu/data` + `/fpv/gimbal` + `/fpv/target_bbox` and consumes `/fpv/control_command`; runs scenarios (nominal, crossing, maneuvering, dropout, noise, wrong_w) producing the `*.csv`/`*_summary.txt`/`*.png` results in `prototype/`. It also simulates the radar relay (`radar_relay`, `radar_far`, `radar_maneuver`, `radar_only` scenarios, or `--radar` on any scenario) with the same noise/latency model as the AirSim radar node.
  - `prototype/run_scenario.sh <scenario>` — one-shot runner: launches the C++ node (auto-enabling `use_radar` for `radar*` scenarios), drives it, tears both down, prints the summary.
  - `test/leso_params_consistency_test.py` — static check that `leso.*` declare defaults equal the `LesoParams` struct defaults and that every yaml key is declared (`cd test && python3 -m unittest leso_params_consistency_test`); since 2026-12-21 also that the stack takes no width, that the node's guidance reads the estimator's state only through the control timer's `[guidance-state:...]` block, that the observer is fed the measured sight line, and that the controller's pixel gates sit behind the leso backend flag.

**LESO guidance backend** (`guidance.backend: leso`): a second, optional guidance path — per-angle 3rd-order LESO on the de-rotated line of sight, lateral law `N*Vc_own*lamdot`, elevation PN as the vertical law. **Width-free since 2026-12-21**: it reads no `estimation.w_guess`, no IMM-UKF state and no pixel threshold; its one notion of range is the scale-free `R_sf = Vc_own / eta` (ownship closing speed over the optical expansion), formed in `LesoStack::updateRange`, handed to the controller in the control timer's `[guidance-state:begin] ... [guidance-state:end]` block. See `AGENTS.md` "LESO guidance backend", `doc/leso.md` (requirements, principles, scheme), `doc/leso_dev_plan.md` (section 0: the implementation, parameter tables and tests; P6 ... P11: the dated record) and `tools/airsim_diag/README.md` (record → analyse → replay against AirSim; use it before tuning).
- **Debug array** (`/fpv/leso/debug` in the simulator, 90 values; the vehicle's profile sets no `leso.debug_topic`, so it publishes none): the node counts what it publishes and logs an ERROR (at most once per 5 s) when the array is not `kLesoDebugValues` long (it happened on 2026-12-01 and was caught again on 2026-12-21, in the first flight of a build): read the simulator's first flight of a build for "LESO debug array has", and keep `tools/airsim_diag/recorder.py`'s header in step (`test_the_debug_array_layout_is_shared_with_the_recorder`).

## Architecture (big picture)

```text
interceptor_node_relative_imm_ukf.h    — node class declaration (members, nested cache/sample structs)
interceptor_node_relative_imm_ukf.cpp  — node method definitions + main()
relative_imm_ukf.h                     — UnscentedKalmanFilter10D + RobustIMMEstimator10D + RelativeIMMUKFEstimator
advanced_hybrid_controller.h           — AdvancedHybridController (PN/IBVS guidance + thrust allocation)
utils.h                                — MissionStateMachine, Eigen aliases, clamp
guidance_limits.h                      — bounded axial speed / terminal speed floor / vision-range helpers
imu_strapdown.h                        — gyro attitude integration
camera_pose_history.h                  — timestamped camera orientation ring buffer (delay compensation)
```

- **Estimator stack** (`relative_imm_ukf.h`, header-only): 10D relative state `[r(3) v_rel(3) a_t(3) W(1)]` in a gravity-aligned world frame; IMM over 3 motion models (Singer, coordinated turn, rotor — accel-relaxation, no drag), each a UKF with robust Cholesky; monocular pinhole `[u, v, size]` measurements plus linear radar `[r, v_rel]` updates; ego-motion from IMU strapdown preintegration (odometry-free).

- **Controller** (`advanced_hybrid_controller.h`, header-only): PN + IBVS with FOV keep-in-frame guard, axial jerk limit, terminal speed floor, close-range lateral decay, and a ground-launch boost (armed when the bridge's landed state is ON_GROUND at the mission trigger; the only one since 2026-12-04): the craft sits on the launcher's latch (卡扣) in its mounted attitude; the whole attitude is held and the thrust is `launch.thrust_g` of thrust-to-weight along the body axis **until the accelerometer shows the craft free** - body-axis acceleration = specific force along body up - g cos(tilt), zero while it is held, above `launch.release_accel` for `launch.release_debounce` - after which the guidance owns everything (`exit_speed` is the fallback for a detector that does not fire, `max_duration` the timeout). For such missions three from-rest lateral settings apply (`controller.ground_launch_pn`, `leso.ground_launch_att_floor_az`, `leso.ground_launch_atten_floor_az`); the same three, without the boost, serve a mission triggered in the air **from rest** - an RC takeoff and hover handover - when `controller.standing_start` is declared (off by default: it must be off wherever missions start in the air moving, and needs the leso backend), together with a fourth, vertical one that is the standing start's alone: `controller.standing_start_climb_margin` holds its climb during the quarantine to the collision course's rate instead of `physics.v_climb` from the first tick (SIMULATOR EVIDENCE ONLY: the craft keeps its handover altitude for about its first second, nose down 20-25 deg to accelerate, before it climbs); nothing that starts in the air moving gets them. A ground launch (launcher or hand, not a hover handover) has five settings for the observer's launch quarantine (2026-12-18; they sit in the profile's `launch:` block after the boost's keys, declared 0 like the controller's own, so a profile that omits them keeps the former law): `launch.climb_margin` (the profile: 1.5) and `launch.climb_accel` (10; the climb bounded to the collision course the craft is realising and its acceleration capped), `launch.lateral_rate_max` (0.5 rad/s; the lateral tilt reference's slew cap, and the reference continues from the craft's attitude when the boost ends), `launch.los_rate_tau` (0.3 s; an EMA on the quarantine law's LOS rate) and `launch.yaw_rate_max` (the profile: 1.2 rad/s; the heading turns against the camera-azimuth swing the tilt channel's roll imparts to the camera on its pitch joint - the error law keeps `controller.max_yaw_rate`). All five 0 in the node = the former law. The airborne and held-boost engagements are bit-identical to commit 948629b, and the observer stack to its table re-recorded on 2026-12-21 (`controller_rail_exit_test`).
- **Node** (`interceptor_node_relative_imm_ukf.{h,cpp}`): ROS wiring, parameter load/validate, radar relay pairing/handover/re-anchor, mission state machine, capture/brake/coast logic, control timer.
- **Radar relay** (optional, `radar.enable`, off by default): `/fpv/radar/target` + `/fpv/radar/interceptor` (`nav_msgs/Odometry`, world ENU, `header.stamp` = measurement epoch) are differenced into a relative `[r, v_rel]` linear UKF update, giving mid-course guidance while the target is still outside the camera FOV. On visual acquisition the target width is fixed from `bbox_size * r_radar / focal` and locked, anchoring the monocular terminal range. Producer is `airsim_tracker/radar_relay_node.py`. Full contract in `AGENTS.md`.
- **Control flow** (`imm_ukf` backend): vision bbox → relative-state IMM-UKF → guidance (PN mid-course, IBVS/FOV-guarded terminal) → `quadrotor_msgs::ControlCommand` = `collective_thrust` + body rates `[omega_x, omega_y, omega_z]`, published on `/fpv/control_command` every control tick (`control.rate`, 100 Hz in the profiles). On the `leso` backend (the packaged profile's) the guidance instead reads the measured sight line through `LesoStack` and the scale-free range (the control timer's `[guidance-state:...]` block); the IMM-UKF keeps running for its logs and that backend's users.

ROS2 topics (overridable via `topics.*` params): subs `/mavros/imu/data`, `/fpv/target_bbox`, `/fpv/gimbal`, `/fpv/attitude_increment` (simulator only), `/mavros/extended_state` (the bridge's landed state), `/fpv/tracker_trigger` (Header, frame_id `MISSION`/`OFF`/`DISMISS`), `topics.mission` (std_msgs/Bool, the ROS harness's trigger); pubs `/fpv/control_command`, `/fpv/mission_state`, and `leso.debug_topic` (the 90-value array) when it is set.

## Conventions that cause silent bugs if ignored

- **Quaternion order is scalar-first `[w, x, y, z]`** — NOT ROS's `[x, y, z, w]`. Mixing these up silently corrupts attitude.
- **Camera FLU vs estimator RDF frames**: `/fpv/gimbal` orientation is q_C_W in the FLU camera frame (x=fwd, y=left, z=up); the estimator works in the RDF optical frame (x=right, y=down, z=fwd). Conversion happens at intake — don't mix them.
- **Control vector** is `[omega_x, omega_y, omega_z, thrust_accel]` (body rates + collective thrust in m/s²).
- **The focal length (`cam_fx_` / `cam_fy_`) derives from `camera.intrinsics`, else from `camera.width_px` + `camera.fov_deg`** — on the `imm_ukf` backend the width handover and terminal monocular range are only as good as it; on the `leso` backend it turns pixels into sight-line angles and sets the camera's field-of-view half-angles (it reaches the legacy eta filter as well). `airsim_settings.json` must match these before any AirSim run.
- **Parameter plumbing**: `declare_parameter` defaults override C++ struct defaults whenever a yaml omits the key — keep them equal; `leso_.setParams(p)` must run after every `p.*` assignment. Check the `[LESO-CFG]` line in the node log. The boost's six `launch.*` keys are the one group declared at the profile's values; the launch block's five quarantine keys (`launch.climb_margin` … `launch.yaw_rate_max`) are 0 like the controller's.
- **LESO vision correction** happens at the measurement epoch (the bbox arrives ~87 ms after exposure) and is then re-propagated — never innovate against a retrodicted state while correcting the current one.
- **Gimbal MISSION window**: the pitch-only camera cannot point below nose + 45° (bridge `gimbal.pitch_mission_max` 45). Guidance must respect it: `controller.gimbal_window_min_deg` (0 = off; vehicle and AirSim profile 45) limits nose-up (axial braking) via `AdvancedHybridController::set_gimbal_window`; without it a braking pull-up at 18-52 m dragged the camera off the balloon in 4 of 30 flights (`doc/leso_dev_plan.md` "P7 续 2").
- **Axial push along the sight line** (`controller.axial_along_los`, on in the profile): toward a target above the craft a positive `a_fwd` acts along the 3-D sight line (horizontal part along its azimuth, upward part added to `a_z` before its slew), so the craft accelerates up the straight line from below and the thrust axis leans toward the target; brakes stay horizontal; the launch quarantine's climb bounds take no lead. Flown with `controller.axial_speed_floor_frac` 0.9, `turn_radius_cap_factor` 1.0, `terminal_speed_floor` 30 (range gate 44 m), `v_des` 30, `K_fwd` 2.5, `arrival_axial_margin` 0 (`AGENTS.md` "LESO guidance backend", `doc/leso_dev_plan.md` "P12").
- **Thrust-axis drag feed-forward** (`controller.axis_drag_coeff`; 0.028 in the profile - the vehicle's estimate for the terminal phase, the low end of the rotor models' band, above the bare-disc lower bound 0.0193 its geometry gives; the AirSim mission script writes the simulator plant's 0.0396): the drag along the body up axis (AirSim's propeller discs) is quadratic in the craft's speed along it and is inside the accelerometer reading, so the thrust magnitude adds coeff x v_up x |v_up| and the laws' acceleration is delivered up to the plant's full thrust. There is no simulator thrust calibration error (the rotor chain is 1:1). Near full thrust the push must stay gentle (speed-floor level 0.9) or it starves the vertical channel (`AGENTS.md` "LESO guidance backend", `doc/leso_dev_plan.md` "P13").
- **AirSim batches are fragile**: no harness runs, rebuilds or mission-script edits while one is in flight.
- **Acceptance-scenario launch timing**: the launcher is released on the first interceptor control
  command (user decision 2026-11-26). Since 2026-12-04 that command is the held boost's for every
  backend and launcher (user decision "一律使用有保持助推"; `launch.attitude_hold` and
  `--launch-attitude-hold` are gone, and so is the rate hand-over ramp
  `control.launch_rate_delay_s` / `launch_rate_ramp_s`): thrust_g along the body axis at zero body
  rates until the accelerometer shows the craft free, then the guidance. Count `Ground launch
  detected` per interceptor.log in every batch - the bridge says IN_AIR when the SITL baro drifts,
  and such flights have no boost at all. Launch-phase attitude failures (body jams in / is snapped
  by the tray) are a simulator effect: diagnose with `tools/airsim_diag/launch_health.py`, never by
  re-timing the launch. See AGENTS.md "Launch boost in AirSim".
- **UE memory**: the off-screen editor grows ~50 GB over a day; restart it (with the ABSOLUTE
  path to Blocks.uproject) before long batches, or balloon staging starts failing.
- Headers order: `#pragma once`, then system → ROS → project. Naming: `snake_case` members/methods, `PascalCase` classes, `UPPER_CASE` constants, trailing `_` for members. Comments are intentionally mixed English/中文.

## Communication preference

The user prefers terse, low-fluff responses ("caveman" style — drop articles/filler/pleasantries, fragments OK, technical terms exact). This applies to prose only; **code, commits, and PRs are written normally.** Drop the terse style for security warnings, irreversible actions, or when the user seems confused. (Source: `AGENTS.md` header.)

## Key references

- `AGENTS.md` — full architecture, conventions, estimator design, radar-relay contract, and pitfalls table. Read this for anything not covered above.
- `prototype/sim_test_relative_imm_ukf.py` — the verified Python mirror the C++ estimator follows.
