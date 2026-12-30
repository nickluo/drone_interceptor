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

# drone_interceptor — Agent Instructions

Vision-based drone interception. Single ROS2 node (`interceptor_node`): an observer stack (per-angle LESO on the de-rotated line of sight, the optical expansion, the scale-free range) + analytical controller (proportional navigation on the measured bearing rate until the observer is active, then its channel commands). No target estimator. (The former acados NMPC variants — quaternion and dual-quaternion — were removed; history is in git.)

## Architecture

```
InterceptorNode : public rclcpp::Node — ROS wiring, IMU strapdown, vision gate, radar relay, control timer, NO acados
leso_guidance.h                — observer stack: MultiRateLESO3 (per LOS angle), EtaSlopeEstimator, LesoStack (header-only)
advanced_hybrid_controller.h   — AdvancedHybridController: the guidance laws + attitude/thrust allocation (header-only)
utils.h                        — MissionStateMachine + fixed-size Eigen aliases (header-only)
guidance_limits.h              — pixelToLosNav, axial-speed / terminal speed floor / fly-through-anchor helpers
imu_strapdown.h                — gyro attitude integration
camera_pose_history.h          — timestamped camera orientation ring buffer (delay compensation)
attitude_increment_inserter.h  — simulator attitude increments, inserted at their own time
```

### Interceptor node

- `InterceptorNode : public rclcpp::Node` — fully standalone, no base class; the package's one node
  (`src/interceptor_node.{h,cpp}`, `launch/launch_interceptor.py`, yaml top-level key `interceptor_node:`,
  ready line `Interceptor node ready (leso guidance, ODOMETRY-FREE, IMU strapdown).`)
- **No acados solver** — links only `m`. No codegen step needed.
- **What the node measures about the target** — only what the observer stack does: the measured sight line
  (pixel + matched camera pose, `pixelToLosNav` in `src/guidance_limits.h`) and the box's growth (the
  optical expansion = slope of ln size, `EtaSlopeEstimator`). No estimator state, no width prior; the
  one range is the scale-free `R_sf = Vc_own / eta` (below). (Until 2026-12-28 the node also carried a
  relative IMM-UKF estimator and a second guidance backend over it; both are gone, and with them the
  IMU dv/width plumbing, the observability dither, the pixel gates, the target-axial feed-forward,
  the close-range lateral decay and the size-Kalman expansion filter.)
- **IMU strapdown**: odometry-free ego-motion from the IMU alone — orientation → attitude
  (`estimation.gyro_attitude_during_mission`: gyro-propagated over the mission, seeded from the FC
  attitude), angular_velocity → the strapdown attitude and collision detection, linear_acceleration →
  the per-camera-window `dv_own` (the bearing-rate law's lead input) and the always-on own velocity
  `own_vel_` (the observer's closing speed, the vertical loop's damping), both ∫(R(f−bias)−g)dt; the
  accelerometer bias is the `imu_bias` parameter (offline calibration, `test/imu_bias_calibration.py`)
- **Controller**: PN on the measured bearing rate while the observer has no output, the observer's
  two channel commands once it has, FOV keep-in-frame guard, axial jerk limit, speed caps on the
  scale-free range, ground-launch boost (the launch block's first six keys: `enable`, `thrust_g`, `release_accel`,
  `release_debounce`, `exit_speed`, `max_duration`; armed when the bridge's landed state is ON_GROUND
  at the mission trigger; the only boost since 2026-12-04). The craft sits on the launcher's latch
  (卡扣) in its mounted attitude and the boost's one job is to get it off: the whole attitude is held
  and the thrust is `launch.thrust_g` of thrust-to-weight along the body axis until the accelerometer
  shows the craft free - body-axis acceleration = specific force along body up - g cos(tilt), zero
  while it is held whatever the thrust, above `launch.release_accel` for `launch.release_debounce` -
  and the guidance owns thrust, tilt and lateral motion from that tick (node log: `Launch boost
  ended at t+... by the latch release`). `launch.exit_speed` (climb rate or speed along the launch
  axis) is the fallback for a detector that does not fire (no reading, `release_accel` 0, a threshold
  above what the craft accelerates at), `launch.max_duration` the timeout (`launch_stalled()`, a
  "timed out" warning carrying the acceleration range while the craft was held). Tests:
  `test/controller_launch_release_test.cpp` (the release), `test/controller_launch_hold_test.cpp`
  (the hold, the fallback exits), `test/controller_rail_exit_test.cpp` (bit identity of the observer
  stack against its table re-recorded on 2026-12-21 - the width-free stack, the azimuth clamp's
  order - plus the from-rest law tests).
- **From-rest settings** - for a mission that began from rest: on the launcher, which the
  node decides at the trigger from the landed state, or hovering, which is declared with
  `controller.standing_start` (an RC takeoff and hover handover; the node carries no velocity before
  the trigger, so it cannot see rest for itself - off wherever missions start in the air moving).
  A ground launch takes precedence over it, and it never arms the boost
  (`begin_standing_start` latches the gate only): with it an airborne trigger logs
  `Standing start (triggered in the air ...)`. The three settings:
  `controller.ground_launch_pn` (the bearing-rate law during the observer's launch quarantine at
  the observer's navigation constant and the craft's own closing speed) and
  `leso.ground_launch_att_floor_az` / `leso.ground_launch_atten_floor_az` (the observer's azimuth
  channel without the 15 % authority start and the 0.4 close floor; handed over with
  `LesoStack::reset(t, from_rest)`). Pre-strike miss median 0.12 m against 0.33 m without
  (2026-12-03, latch launches). Hover handover into a 20 m orbit at 5 m/s engaged at the orbit's
  far point (2026-12-07, interleaved): 3 of 3 hits, lateral offset median 0.24 m, miss median 0.34 m,
  against 2 of 3, 0.85 m, 0.89 m with the former airborne law. All three off = the former lateral
  law everywhere.
  A fourth from-rest law is the standing start's alone (2026-12-17, SIMULATOR EVIDENCE ONLY):
  `controller.standing_start_climb_margin` (default 2.5, 0 = off, under `controller.ground_launch_pn`)
  holds the cascade's climb during the quarantine to margin x (own horizontal speed along the
  sight line) x height error / horizontal range - the collision course's climb rate - instead of
  `physics.v_climb` from the first tick, which put a hovering craft 25 m above the course within
  3 s (AirSim, hover handover, orbit 20 m at 5 m/s). The craft keeps its handover altitude for
  about its first second, nose down 20-25 deg to accelerate: check the ground clearance at the
  handover altitude before the first real one. The profile's `controller.standing_start` is false:
  a real hover handover must pass it true (the simulator's mission script writes it).
  Tests: `test/controller_rail_exit_test.cpp` (the from-rest laws),
  `test/controller_standing_start_climb_test.cpp`.
- **A ground launch's quarantine settings** (2026-12-18, SIMULATOR EVIDENCE ONLY): five `launch.*`
  parameters - the profile's `launch:` block, after the boost's six keys, and declared next to those
  in the node - for a mission that began on a launcher or in a hand while the observer is held in
  its launch quarantine, each 0 = off (the node's default, the controller's struct's own) = the law
  as before. Unlike the boost's keys, a profile that omits them does not get the main profile's
  values (the frozen harness profile and the bench profile keep the former law):
  `launch.climb_margin` (the profile: 1.5) and `launch.climb_accel` (10):
  the cascade's climb is capped at margin x the collision course's climb rate the craft is
  realising, and the vertical acceleration at that value meanwhile - the craft approaches the bound
  instead of running into it at the a_z clamp; `launch.lateral_rate_max` (0.5 rad/s):
  the lateral tilt reference's slew cap, and the reference continues from the attitude the craft
  was held in when the boost ends; `launch.los_rate_tau` (0.3 s): an EMA on the
  measured LOS rate the quarantine law reads; `launch.yaw_rate_max` (1.2 rad/s): the
  heading channel turns against the camera-azimuth swing the tilt channel's roll imparts (the
  camera axis from the gimbal pose), within this budget - the error law keeps `controller.max_yaw_rate`.
  They act under `controller.ground_launch_pn`, for a ground launch only: a standing start keeps
  the laws its hover handover has flown on, and nothing of them lasts past the quarantine.
  Tests: `test/controller_launch_quarantine_test.cpp`;
  `[LESO-CFG] ... lnClimb=<margin>/<accel> lnLat=.. lnTau=.. lnYaw=..` says what flew. The three
  pointing settings last only while the observer is held; the climb bound is latched like the
  standing start's (a later dropout of the elevation law runs the cascade bounded). The heading's
  compensation is the azimuth rate of the camera the pitch joint actually holds (it keeps the
  camera's world elevation), not of a body-fixed axis.
- **Camera-azimuth hold from the observer's activation on** (2026-12-29; `controller.yaw_hold_rate_max`
  / `yaw_hold_twist_frac` / `lateral_rate_max`, all 0 in every profile = the law as before, bit for
  bit). The camera sits on a pitch joint about the body's y axis, so the body carries its azimuth:
  the tilt channel's own rotation - a bank, a pitch-over with bank on - swings the camera azimuth at
  `s = lambda_dot_c(omega_tilt)` (`cameraAzimuthRate` in `src/advanced_hybrid_controller.h`: the
  arithmetic of the launch quarantine's `yaw_roll_comp`: exact algebra for the joint rate it is
  given, but its regularised joint rate is authority^2/(authority^2 + 0.04) of the one that holds
  the camera's elevation, so with the body banked the swing reads low - up to about 10 % of the
  total near 0.75 of the joint's authority, far more within a few degrees of the thrust axis;
  checked on recordings against the measured camera azimuth rate, correlation 0.89-0.96), the
  tracker's box lags that image motion, and the lagging bearing reaches the observer
  as a false LOS rate. The quarantine turns against it (`launch.yaw_rate_max`); from the observer's
  activation on nothing does - in the simulator the camera is 5-11 deg off mid-course in the
  acceptance geometry after the quarantine and 10-28 deg off in azimuth in the user geometry, where
  the lateral manoeuvre drags the camera azimuth back at about 1 rad/s while the heading loop sits on
  its 0.15 rad/s rail. With the budget on (`yaw_hold_rate_max`, rad/s) the hold turns the body
  against the swing from the activation on: `yaw_hold_twist_frac` of it on a rotation about the
  THRUST AXIS (it never moves the thrust axis; the camera follows it at
  `g = cos(eps) / cos(eps - theta)` at zero bank - 0.45-0.92 over the acceptance flight, 0 with the
  camera on the axis - regularised so that it goes to nothing there; it rolls the image at
  `k (b3 . c)`), the rest on a rotation about the WORLD VERTICAL (1:1 on the camera azimuth, the
  elevation unchanged - and the thrust vector's azimuth turns with it) within `(1 - frac) x budget`,
  cancelled in full up to that budget and let go linearly to nothing at three times it. The hold
  joins the body rates after the heading error law has taken its rail: the error law keeps
  `controller.max_yaw_rate`, the body-z clamp grows by the budget alone. `lateral_rate_max` (rad/s;
  0 = `max_att_rate`) caps the lateral tilt reference's slew from the activation on. The input is
  the COMMANDED tilt rotation, the camera axis the newest gimbal sample. `[LESO-CFG] ...
  hold=<budget>/<frac> lat=<cap>` and a 10 Hz `hold swing=.. sens=.. twist=.. world=.. fade=.. lat=..`
  log line say what ran.
  What it does in flight (AirSim 2026-12-29, interleaved on one instance, paired by flight index):
  the world-vertical hold points better and misses wider (acceptance, 8 pairs: camera error -0.59 deg
  in 8 of 8 pairs, pre-strike miss +0.20 m in 6 of 8, p = 0.047) - the hold is proportional to the
  tilt channel's own command, and with the camera near the thrust axis holding the camera is holding
  the thrust vector. The thrust-axis rotation depends on the yaw rate loop: with the simulator's
  P-only loop it realises 71-74 % of the twist and the user geometry drops from 4/4 to 3/11; with the
  vehicle's loop provisioned it realises 99 % and the camera error falls in every geometry (paired
  -1.5 deg acceptance 6 pairs, -2.7 deg user 16 pairs, -3.7 deg hand-held 8 pairs, all p <= 0.031)
  while the hits and the pre-strike miss do not improve (6/6 vs 6/6, 15/16 vs 15/16, 2/8 vs 2/8;
  user miss +0.15 m, p = 0.27; the hand-held misses move from lateral to vertical). Pointing is not
  what limits the pre-strike miss: the base law passes behind the balloon in 28 of 30 flights
  (`doc/so3_decoupled_implementation.md` section 5.5). The 0.5 rad/s lateral cap is not flyable in
  the turning geometries (the closed-loop bench: the 10 m orbit at 6 m/s 40 m short with the camera
  52-158 deg off). Keep the three at 0. The spec
  `doc/so3_decoupled_control_spec.md` is assessed clause by clause in
  `doc/so3_decoupled_implementation.md`: its frames and its SO(3) algebra are consistent with the
  node's, its heading reference, its full-attitude twist term and its yaw budget do not fit this
  seeker, and its own law fails its own Test 2 when transcribed literally (the nose 42.9 deg past
  the step, the thrust axis 7.7 deg off, against its 5 deg criterion).
  Tests: `test/controller_camera_hold_test.cpp`, `test/attitude_decoupling_bench.cpp` (with
  `test/attitude_decoupling_golden.h`), `test/so3_spec_reference_test.cpp`,
  `test/derotation_shake_test.cpp`, and the static `test_camera_hold_settings` in
  `test/leso_params_consistency_test.py`.
- **MISSION gimbal command from the guidance node** (2026-12-29; `gimbal.command_enable`, on in the profile since 2026-12-30;
  false = nothing is published and apm_bridge's own line-of-sight law moves the camera, as before;
  `gimbal.command_require_observer` is false - the node's law from the first box: an A/B on
  2026-12-30 gained nothing from waiting for the observer; `doc/gimbal_command_implementation.md`).
  The camera sits on a pitch joint, so the joint can
  only turn the camera axis inside the body's x-z plane: the best it can do for a sight line is the
  plane's point nearest it, which is also where the image row is centred and the total angle between
  the optical axis and the sight line is the smallest. `src/gimbal_command.h` (header-only, included
  by the node alone): `err` = the joint angle from the camera axis to that point about the joint axis
  (the camera's image-left axis), `ff_los` = the joint rate the sight line's own motion asks, `ff_body`
  = the joint rate the body's commanded rotation asks as it turns the plane, `rate = clamp(clamp(gimbal.
  tracking_gain * err, +- gimbal.error_rate_max) + ff_los + gimbal.body_feedforward * ff_body, +-600
  deg/s)` in camera FLU pitch (down) positive ON TOP of the executor's own stabilisation (the vendor
  gimbal's lock and the simulator's re-extracted joint angle each cancel the body's rotation about the
  joint axis: the command has no such term). With the switch on the node publishes
  `quadrotor_msgs/msg/GimbalCommand` on `topics.gimbal_command` on every tick that gets past the
  control timer's own early returns (no usable guidance cache, or one 2.5 s stale); the ticks that
  return early publish nothing. The capture hold and the terminal dropout (COAST) return before the
  observer's step, so on those ticks the command is published invalid: the bridge's own law takes the
  camera, as it did before the command existed (with the frozen observer state the feed-forward slewed
  the camera at the terminal rates - the final check of 2026-12-29). apm_bridge executes it while it
  is valid and younger than its `gimbal.command_timeout` (0.1 s) and runs its own law otherwise. Valid
  while all of these hold: a frame with a box arrived within 0.5 s (the bridge's `los_timeout`) -
  counted from that frame alone, so a later frame without a box (the tracker's lost-target message) or
  one the observer's gate rejects does not drop it; the camera pose arrived within 0.1 s (the bridge
  stops publishing `/fpv/gimbal` when the flight controller's attitude goes stale; with
  `gimbal.use_gimbal` false the command is never valid); the sight line is not beside the joint axis;
  neither the capture hold nor the terminal dropout is active. The reference is the observer's sight
  line once it is active (its last step's, at most one tick old), before that the measured one
  carried to now. Why not the spec's section 4.1 (the camera's world elevation,
  feed-forward of the body pitch): a fade towards the zenith deadlocks at the AIM pose (camera 80 deg
  up); the elevation change under a body rotation about the thrust axis is not an error the joint can
  correct (the axis is already on the plane's nearest point; `ff_body` is exactly 0 there); and "world
  elevation error = image row error" is false - the image row is centred at `atan(tan(lambda)/cos(daz))`,
  which is what the bridge's `1/cos` term does right.
  **The gain is bounded by what the tracker can follow.** `tracking_gain * err` is the camera's turn
  towards the target, i.e. the target's motion in the image; `ff_los` follows the target and adds none.
  When the tracker cannot follow that image motion its box stays put, the measured sight line turns
  with the camera, and the command carries the camera away. Wave 7 (no bound yet): gain 6 asked for
  48 deg/s and more on the hand-held launch's 8 deg row offset and in 2 of 6 flights pointed the
  camera 60 deg off the balloon. `gimbal.error_rate_max` (15 deg/s) bounds that term alone - the
  law is linear below a 5 deg error at gain 3 - and is conservative for the simulator's tracker: under
  the bridge's own law the camera turns at about 22 deg/s in that launch and the tracker follows, and
  gain 3 without the bound never ran away. The vehicle's lens is twice the simulator's in pixels and
  its tracker's limit was never measured: set the bound there before raising the gain.
  Gain 3, not 4: the vehicle's lens is about 2000 px while the yaml says 71.51 deg, so the node's
  pixel-to-angle error is 1.4-1.5x the true one.
  Log lines: `[GIMBAL-CMD] topic= gain= ff= requireObserver=` at start, `gcmd valid= obs= elRefDeg=
  errDeg= ffLos= ffBody= cmd=` at 10 Hz on the ticks it acts (angles in deg, the rest rad/s), and a
  one-shot warning when nobody subscribes (a bridge older than the command, or its switch false).
  The bridge logs each change of law with its reason: `executing the guidance node's rate command`,
  `... rate command is invalid (valid = false); own LOS law` (a command arrived, not valid),
  `no fresh rate command from the guidance node; own LOS law` (none arrived).
  Evidence: the real C20S on the bench through the real bridge (`apm_bridge/test/gimbal_bench/
  mission_live.py --command-law 1.5`, the harness acting as the guidance node) ALL PASS - the 88/75/
  60/48/60 deg ladder within 0.03 deg, a NaN rate, a stamp ahead of the clock and a negative stamp
  rejected with the node alive, the fallback and hold when the stream stops, the MISSION window gate
  at its bound. Simulator (two interleaved batches on one instance, 78 + 56 flights): the image-row
  error fell in every scenario (median 1.88 -> 1.42 deg in the user geometry, 0.97 -> 0.71 deg in the
  acceptance one, at gain 3) while hits and pre-strike miss did not change for the base and gain 3
  (all their flights hit, the paired miss within 0.1 m). In the hand-held geometry, where the base
  itself hits 1 in 6-8, gain 6 without the bound carried the camera 60 deg off in 2 of 6 flights; with
  the bound (wave 8) gain 3 hit 2/8 and gain 6 4/8. Bound on against bound off in one batch: the miss
  was smaller in 6 of 8 quads (2 ties, median -0.36 m) - with no mechanism behind it: both arms read
  the same sight line and their cameras turned alike. A confirmation batch (wave 9, 18 flights) flew
  the final binaries.
  On 2026-12-30 the user had the switch turned on in the profile (the main profile is the
  vehicle's). Wave 10 (78 flights, triplets of base / ro0 / ro1): waiting for the observer before
  the first command (`gimbal.command_require_observer`) gained nothing - hits 10 vs 9, 8 vs 8 and
  4 vs 1 (McNemar p = 1.0, 1.0, 0.25), and its launch-phase image-row error is the base's - so it
  stays false. Wave 11 (44 flights, the shipped profile against the command off): hand-held 5/10
  vs 4/10 by the batch's verdict (4 vs 4 by strict strike: on's extra hit is a 0.97 m graze) with
  the miss medians within 0.06 m, latch and fast 4/4 in both arms. Wave 12 (the hover
  handover, 24 flights): hits 8 vs 8 over 12 pairs, a third of each arm's flights lost to the
  tracker (at the 92 m handover the detector's confidence sits on its threshold; it loses the
  balloon or re-initialises onto another object, and the guidance and the camera follow it), the
  miss where both hit nominally against the command (4 worse / 1 tied of 5), the tracker events
  of the first 3 s up by half with the command on (45 vs 30, p = 0.105); two flights with the
  return flown came back, the bridge on its own law from the capture on. A tracker
  re-initialisation can end in a false capture at 25 m (wave 10, user r8: the box-size step
  read as approach) - an observer issue, not the camera law's.
  Still open on the vehicle (the implementation doc's section 7): the measured
  lens in `camera.intrinsics` of both yaml files; the tracker's follow limit on the vehicle, which
  sets `gimbal.error_rate_max`; the vendor lock's residual under a hand-rotated base (decides
  `gimbal.body_feedforward`); a closed loop with the real FC on the bench; one clock for both nodes.
  Tests: `test/gimbal_command_test.cpp` (18 cases), the static `test_gimbal_command_settings` in
  `test/leso_params_consistency_test.py` (the switch on in the profile, the command topic present),
  `test/interceptor_topics_test.py` (nine cases), `test/interceptor_node_startup_test.py` (three cases:
  the profile as shipped, the command switched off, and gimbal.use_gimbal switched off).
- **The `gimbal:` group** (2026-12-30, the user's instruction): everything about the camera on its
  pitch gimbal sits in one block - `gimbal.use_gimbal` (the camera attitude comes from
  `/fpv/gimbal`; false = a fixed mount, the camera pitched -90 deg), the MISSION window
  `gimbal.gimbal_window_min_deg` / `gimbal.gimbal_window_keep_frac` (nose-up is limited to keep the
  target inside the bottom of the image; 0 = off; pairs with the bridge profiles'
  `gimbal.pitch_mission_max` = 90 - it) and the command law's five keys of the next bullet. The
  three moved here from `camera` and `controller` with their leaf names, declared defaults and
  values unchanged. The node no longer declares the old names, and a key it does not declare is
  ignored silently: a profile copy or a `--param camera.use_gimbal=...` carrying one neither
  errors nor takes effect (the camera would run on a fixed mount, the window off). The static
  `test_gimbal_group` pins the block, its order, the values in the three profiles and the old
  names' absence; the start-up test reads the switch at run time (with `gimbal.use_gimbal:=false`
  and the command on, the load warns once).
- **The `gimbal:` group** (2026-12-30, the user's instruction): everything about the camera on its
  pitch gimbal sits in one block - `gimbal.use_gimbal` (the camera attitude comes from
  `/fpv/gimbal`; false = a fixed mount, the camera pitched -90 deg), the MISSION window
  `gimbal.gimbal_window_min_deg` / `gimbal.gimbal_window_keep_frac` (nose-up is limited to keep the
  target inside the bottom of the image; 0 = off; pairs with the bridge profiles'
  `gimbal.pitch_mission_max` = 90 - it) and the command law's five keys of the next bullet. The
  three moved here from `camera` and `controller` with their leaf names, declared defaults and
  values unchanged. The node no longer declares the old names, and a key it does not declare is
  ignored silently: a profile copy or a `--param camera.use_gimbal=...` carrying one neither
  errors nor takes effect (the camera would run on a fixed mount, the window off). The static
  `test_gimbal_group` pins the block, its order, the values in the three profiles and the old
  names' absence; the start-up test reads the switch at run time (with `gimbal.use_gimbal:=false`
  and the command on, the load warns once).
- **Vision gate** (`vision_initialized_`): set on the first frame with a usable box (which also
  sets `had_terminal_attempt_`) or on the first radar fix; before it nothing of a frame reaches the
  guidance cache or the observer, from it every frame does (radar on: every radar-validated one
  until the vision lock). Locks: `vision_mtx_` guards the gate, the
  radar track and the handover state and - taken inside it, never the other way round - the observer
  stack on the bbox path (`leso_mtx_`); `leso_mtx_` alone in the control timer; `odom_mtx_` the
  IMU/strapdown state; `control_cache_mtx_` the guidance cache the measurement callbacks write and
  the timer reads.
- **Control output**: `quadrotor_msgs::ControlCommand` — `collective_thrust` + body rates `[omega_x, omega_y, omega_z]`
- **Thread safety**: `std::mutex`
- **Topics** (all names overridable via `topics.*` params): imu=`/mavros/imu/data`, bbox=`/fpv/target_bbox`,
  gimbal=`/fpv/gimbal` (every box is de-rotated with this stream at the box's stamp: no tracker
  publishes a camera pose with its boxes), attitude_increment=`/fpv/attitude_increment`
  (simulator only, see Pitfalls), extended_state=`/mavros/extended_state` (the bridge's landed state,
  read at mission start), mission_launch=`/fpv/tracker_trigger`, mission=`/fpv/mission_start`,
  control=`/fpv/control_command`, mission_state=`/fpv/mission_state`, and - only while
  `gimbal.command_enable` is true (on in the profile since 2026-12-30) - gimbal_command=`/fpv/gimbal_command`
  (`quadrotor_msgs/msg/GimbalCommand`)

### Radar relay mid-course guidance

Optional second measurement source, off by default (`radar.enable`; off in every profile). Carries
the interceptor to the target before the target is inside the camera FOV, then hands over to vision.
Since 2026-12-28 reduced to what needs no estimator: the relay gives a bearing, a rate and a
velocity trim, never a range (the guidance's range is the observer's scale-free one). Never flown
with this guidance — ROS harness only.

- **Input**: two `nav_msgs/Odometry` at ~10 Hz — `/fpv/radar/target` and `/fpv/radar/interceptor`,
  world ENU, `twist.linear` in the SAME world frame (radar measures ground velocity, not body).
  `header.stamp` is the **measurement epoch**, not the publish time — that is how the node recovers
  the 50-100 ms link latency.
- **Pairing** (`process_radar`): samples matched by stamp within `radar.pair_window`; `t_meas =
  min(stamps)`, and a pair whose epoch was already consumed is dropped, so a dropped leg skips
  rather than fuses a mismatched pair.
- **The relative pair**: `r = p_t - p_i`, `v_rel = v_t - v_i`, rotated from the radar world frame by
  `radar.yaw_offset_deg` and by the online yaw correction (below); `r` is extrapolated over the lag
  (`now - t_meas`, capped at `radar.max_delay_comp`) along `v_rel`. The IMU `dv_own` accumulator is
  drained at the pair's epoch as it is at a box's. A fix opens the vision gate as a box does.
- **Ownship velocity trim**: the radar's interceptor track corrects the IMU strapdown `own_vel_`,
  which otherwise integrates unbounded from the MISSION trigger (a long wait for GUIDED is enough
  to poison it). `radar.own_vel_tc` must stay LONG (~5 s): `own_vel_` also damps the vertical loop,
  and blending in a 10 Hz lag-delayed velocity at a short time constant makes that loop oscillate.
- **Mid-course cache** (`fill_cache_from_radar`, while vision delivers nothing): the sight line of
  the pair with an ANALYTIC LOS rate `(r x v)_z / |r_xy|^2` from the measured relative velocity —
  differencing a 10 Hz metre-noisy bearing would inject noise straight into the lateral command —
  and `bbox_size = 0` (terminal brake stays disarmed). The guidance reads it through the control
  timer's guidance-state block like a box's sight line; no scale-free range is in hand until vision
  forms one. Logs `Radar handover start` and `[RADAR] meas=...`.
- **Bearing gate before the lock** (`bbox_matches_radar`, `radar.bbox_gate`): every box is checked
  against the radar bearing until the vision lock. A detection whose LOS is more than
  `radar.handover_max_bearing_err` off the radar track — widened by `radar.motion_gate_factor x
  v_perp x max_delay_comp / r` for a crossing target — is "no detection" (`[BBOX-REJECT]`) and never
  reaches the observer: one phantom box fed to it is enough to swing the line of sight. After the
  lock vision is terminal-authoritative (at close range the radar's metre-level noise makes the
  camera-radar bearing disagree by 12-30 deg for the REAL target; gating then rejects good boxes).
- **Frame cross-check and online yaw correction**: the camera-minus-radar azimuth difference of every
  validated frame is logged (`[FRAME] cam-radar az diff=... (motion-corrected ..., yaw_ema ...)`),
  its motion term (target transverse velocity x delay / range) removed, and smoothed
  (`bearing_err_ema_`). `process_radar` rotates the track by that EMA (sanity cap 0.5 rad), so the
  radar/IMU world-frame yaw mismatch that `radar.yaw_offset_deg` is for is dialled out online; a
  steady nonzero value in the log is what that parameter would carry by hand.
- **Visual lock** (`update_vision_handover`): `radar.handover_frames` consecutive validated frames
  spanning at least `radar.lock_min_duration` lock the guidance on vision (`[HANDOVER] Visual
  lock`, `-> TRACKING`) and set `had_terminal_attempt_` (it arms the capture and the re-intercept).
  Vision gone > `radar.vision_lost_timeout` hands guidance ownership back to radar.
- **Re-intercept** (`radar.reintercept_enable`, off): on a terminal vision-loss MISS (a real terminal
  phase, vision gone past `vision_lost_timeout`, closest approach > `radar.reintercept_kill_range`)
  the radar relay is re-engaged for another pass once the radar shows the target beyond
  `radar.reintercept_min_range`, at most `radar.reintercept_max` times (`[REINTERCEPT]`).
  Since the relay was reduced to what needs no estimator (2026-12-28) this no longer completes:
  on the ROS harness `radar_reintercept` hits 0/3 (the node before the reduction: 3/3) and
  `radar_only` 0/3 (was 1/3); the parameter is kept for now (keep, disable or delete is an open
  decision - `doc/leso_dev_plan.md`, P15 section 4).
- **States**: `INITIALIZING -> BLIND_FLIGHT` on radar acquisition, `-> TRACKING` on visual lock.
  Vision gone > `radar.vision_lost_timeout` reverts to radar.
- **Producer**: `airsim_tracker/radar_relay_node.py` (see that package). It also publishes
  `/fpv/radar_state` (`std_msgs/Int8`, same encoding as `/fpv/tracker_state`) which `apm_bridge`
  uses to allow the MISSION trigger on a radar lock alone.

### The guidance

`src/leso_guidance.h` (observer stack) + `src/advanced_hybrid_controller.h` (controller).
**Width-free**: the guidance reads no target width, no estimator state and no pixel threshold -
its commands are the same for a target of any width; the box size in pixels enters only as growth:
the slope that is the optical expansion, and a 1 s growth ratio in the fly-through capture.
Design record and verification: `doc/leso.md` for the requirements, the principles and the scheme;
`doc/leso_dev_plan.md` for the implementation (section 0 is the current state; "P6" ... "P15" the
dated record).

- `src/leso_guidance.h`: `MultiRateLESO3` (3rd-order LESO per LOS angle), `EtaSlopeEstimator`
  (the optical expansion = 1/t_go as a causal local slope of ln box size), `LesoStack` (laws +
  guards + the scale-free range). The size-Kalman expansion filter that preceded the slope estimator
  (`leso::EtaFilter`, `leso.eta_estimator = kalman`) was removed on 2026-12-28.
- **The scale-free range** `R_sf = Vc_own / eta` (`LesoStack::updateRange`): the ownship
  closing speed (IMU strapdown own velocity on the sight line) over the optical expansion
  (the box-size slope fit) - own closing speed x time-to-go, no target knowledge. Formed
  (`range_valid`) when the fit is fresh, the expansion positive and the closing speed at least
  `LesoParams::vc_own_floor` (6 m/s, a struct default and not a node parameter: below it the quotient
  is the ratio of two small numbers) - never
  during the launch quarantine, where the box's growth lags the launch acceleration by 20-80 %
  (measured): the expansion estimator is fed from the first box, nothing measured there enters
  the range, and it forms at the quarantine's end. Smoothed as the median of `R + ownship
  closing displacement` over `leso.range_window_s` (0.6 s) less that displacement (the raw
  quotient's first fits are off 2-4x; the median rejects them without lagging the closing);
  carried on at the ownship closing speed while the fit is stale.
- **The observer's input scale** `b0 = clamp(1 / R_sf, 0.005, 2)`, 0 while no range is in hand:
  `LesoStack::step(t, dt, a_world, v_des,
  vc_own)` takes no width.
- **Measurement**: the measured sight line (pixel + matched camera pose), `leso.aim_drop_m`
  below the box centre at the scale-free range. ENU basis, `lam_az = atan2(y,x)`,
  `lam_el = +asin(z)` — the 2026-11 proposal's NED basis (now leso.md's appendix A.1) mirrors the
  elevation channel if copied verbatim.
  (`leso.use_estimator_los`, which until 2026-12-21 fed the IMM-UKF's bearing instead, is gone: over
  285 recorded flights the two differed by 0.5 mrad (median), and inside 10 m the filtered one
  moved with the width prior - 15-80 mrad for one a quarter of the target's width.)
- **The guidance's relative vector** (the control timer's `[guidance-state:begin] ...
  [guidance-state:end]` block, its only source): direction = the observer's own state once it is
  active, before that the measured sight line carried over the box latency at its measured rates;
  magnitude = `R_sf`, or `leso::kRangeUnknown` while none is formed. It is what the controller and
  the node's capture / dropout decisions read.
- **Two lateral laws, one of them transitional**: the observer's azimuth channel once it is active
  (`a = N*Vc_own*lamdot`, ownship closing speed — no vision scale); before that - the ticks before
  its first frame, a from-rest mission's launch quarantine - the bearing-rate law
  (`AdvancedHybridController::compute_control`, the observer's `else`): PN at `kQuarantineN` (2.0) on
  `min(v_des, v_pn_ref)`, or for a mission that began from rest under `controller.ground_launch_pn`
  at the observer's navigation constant (`LesoInput::pn_n` = `leso.N`) on `min(v_des, max(v_pn_ref,
  own closing speed))`, with an optional target-acceleration lead (`controller.K_apn`) that acts
  only when `controller.K_apn_max_range` is 0: no scale-free range is in hand while this law runs
  (the range is formed inside the observer's step), so the gate never opens otherwise. No dither, no
  pixel gate, no close-range lateral decay. `a_az` is applied on the basis of the relative vector
  the controller is handed (`e_perp_xy`): lateral and heading must share one basis. Vertical law =
  elevation PN (`leso.vertical_pn`), else the cascaded altitude track.
- **The node's fly-through capture** (`control_timer_callback`, since 2026-12-21
  afternoon): `range_reopened` (range bottomed below 15 m, then 8 m beyond it) arms only once the
  box has grown by `kTerminalBoxGrowth` (1.8) over the last second (`terminal_vision_range_grown`,
  `src/guidance_limits.h`: a ratio of the target's own box, no width) and the scale-free range is in
  hand, and the reopen must last `kReopenHoldS` (0.4 s, `reopen_persisted`). Why:
  the scale-free range alone cannot be trusted with it - a tracker box that steps spikes the
  expansion and drops the range below 15 m 30 m from the target (capture 1.2 s early, 9 m short),
  and near a pass the range jumps up for a few tenths of a second when the expansion stumbles
  (captures 0.33-0.40 s early, 3.7-8 m short). Measured on recorded passes: box ratio 1.98 and more
  at 15 m, 1.54 at the false dip. A plausibility gate on the range itself (new quotient against the
  smoother's) was tried and reverted: it locks onto the garbage first fits
  (`~/workspace/intercept_miss_20261221/analysis/gate/`).
- Observer: predict in the control timer (`control.rate`, 100 Hz in the profile) + pole-matched
  ONE-SHOT correction **at the measurement
  epoch**, then re-propagation to now with the stored ownship-accel inputs (state history
  ring). The bbox lands ~87 ms after exposure (50 ms in the ROS harness); taking the
  innovation against a retrodicted state but correcting the current one made the observer
  unstable (x2 error 0.7 rad/s for a true 0.03). `test_delayed_measurement` guards it.
- **The azimuth clamp** (`LesoStack::channelCmd`, since the afternoon of 2026-12-21): `leso.a_lat_max`
  bounds the command as the channel gives it out - the kinematic factor cos(el) sits inside the
  clamp, the attenuations (`att`) outside: the ceiling is a_lat_max x att at any elevation of the
  sight line. Until then the factor came after the clamp (a_lat_max x cos(el) x att: 9 m/s^2 at
  60 deg), where a hand-held launch against an orbit of 20 m at 8 m/s needs 11-14: 3 hits of 19
  against 6 of 8 with the clamp moved, and `leso.a_lat_max` 40 (13 of 13 there) lost a latch flight
  of three in the standard set (`doc/leso_dev_plan.md` "P9"). In the standard scenarios the azimuth
  demand stays under 18 until the last 1.5 s, and they flew 18/18 with the change.
- Injection into `AdvancedHybridController::compute_control` through `LesoInput` (before the
  `v_own_world` and `f_axis_up` arguments; default-constructed = observer inactive and no range: the
  bearing-rate law and the cascaded altitude track run; there is no backend flag).
- **Steep-shot climb floor** (`controller.vertical_floor_el_deg`, 55 in the profile, 0 = off, since
  2026-12-21 evening): while the target is above and the sight line is at least this steep, the
  elevation channel may not command a descent (a_el floored at 0, before the el_along_los rate
  limit). Near a target orbiting almost overhead the sight line's elevation rate swings to +-1 rad/s
  and the channel rails to -a_lat_max of "stop climbing" for half the mid-course while the craft is
  10-30 m below - the climb decays 13 -> 9.6 m/s and the craft arrives 2-3 m low. The standard
  scenarios' descent-while-below commands sit below 55 deg for 93 % of their ticks, so the floor
  barely touches them (its A/B: user-scenario miss medians 2.62 -> 0.68 m / 1.92 -> 1.16 m;
  handheld lost one flight of one batch; `doc/leso_dev_plan.md` "P10").
- Gimbal MISSION window (`gimbal.gimbal_window_min_deg` = 90 - bridge
  `gimbal.pitch_mission_max`, 0 = off; vehicle and AirSim profile 45): the pitch-only camera cannot
  point below nose + 45 deg, so the controller limits nose-up (axial braking) to
  `tf >= window - los_el - keep` (`set_gimbal_window`, `doc/leso_dev_plan.md` "P7 续 2").
  Without it a braking pull-up at 18-52 m dragged the camera off the balloon in 4 of 30
  flights. `last_debug_` exposes a_fwd / v_des_eff / tilt references / `for_excess`
  (d69-73 of the debug stream).
- Axial push along the sight line (`controller.axial_along_los`, on in the profile; "P12" of
  `doc/leso_dev_plan.md`): toward a target above the craft a positive `a_fwd` is split over the
  3-D sight line - `a_fwd*cos(los_el)` along its azimuth, `a_fwd*sin(los_el)` added to `a_z`
  before its slew - so the craft accelerates up the straight line it starts on: the approach is
  from below, the sight line keeps its elevation, and the thrust axis sits
  `atan(g*cos(el)/(a_fwd + g*sin(el)))` off it (set by gravity: a harder push points closer).
  A brake stays horizontal; a target below is not split. In the launch quarantine the two climb
  bounds hold the cascade on the line's climb rate with no lead. The profile flies it with
  `controller.axial_speed_floor_frac` 0.9 (one speed-floor level in place of the scene-adaptive
  0.88/0.82/0.8; 0.8 until the thrust-axis drag feed-forward went in - see the next bullet),
  `turn_radius_cap_factor` 1.0, `terminal_speed_floor` 30 with its range gate at 44 m, `v_des` 30,
  `K_fwd` 2.5, and `arrival_axial_margin` 0 (that cap limited the craft's OWN speed against its
  climb and brought it to a stand-off against a target receding at 4 m/s). Do not add a
  climb-rate term (K_az x (v_h tan(el) - v_z)) under the elevation law: it is pure pursuit in the
  vertical plane and took the lead out (pre-strike miss 0.06 -> 0.27 m). Tests:
  `test/controller_axial_along_los_test.cpp`, `test/interceptor_node_startup_test.py` (the node
  itself starts on the profile - a format literal placed after the comma once segfaulted every
  flight of a batch while the controller tests passed).
- Thrust-axis drag feed-forward (`controller.axis_drag_coeff`; "P13" of `doc/leso_dev_plan.md`):
  the drag along the body up axis is quadratic in the craft's own speed along it - in AirSim the
  propeller discs, 0.0396 x v_up^2 m/s^2, 79 % of the plant's 45.5 m/s^2 at 30 m/s - and the
  accelerometer reports the specific force net of it, so at speed the laws' acceleration commands
  were not delivered while most of the thrust went unused (the "0.71 x commanded thrust" reading;
  the rotor chain itself delivers 1:1 - there is nothing to recalibrate). The thrust MAGNITUDE now
  adds coeff x v_up x |v_up|, v_up = ownship velocity along the MEASURED body up axis; attitude
  reference and stored commands are untouched. The coefficient is the plant's own: the AirSim
  mission script writes the simulator's (`SIM_AXIS_DRAG_COEFF`, in the static test's
  `MISSION_WRITES` allow-list), the profile carries the vehicle's own: 0.028, an estimate for the
  terminal phase (full throttle, 20-30 m/s along the axis) at the LOW end of the band the rotor
  models give (0.03-0.05; the craft's one axial-flight record lands there too) - kept low on
  purpose: a coefficient above the true loss over-thrusts, one below it only leaves speed to the
  axial law's feedback. The same drag model with the bare discs is its lower bound: 0.0193 (four
  7 inch discs and the body top face at 1.225 kg/m^3 on 1.067 kg); a spinning rotor loses more
  thrust in axial flight than a solid disc of its size loses to drag (that record: 1.6-2.3x the
  geometric value at 8 m/s). Do not switch the simulator to its purely geometric drag
  (0.0103): the simulator's rotor drag factor 4 is the realistic one ("P14"). It delivers
  the command only up to the plant's full thrust: with the feed-forward on, a 0.8 speed-floor
  level (a 12.9 m/s^2 push) asked for more than the 10-20 m/s^2 left over the drag at 25-30 m/s
  of closure, the thrust axis went to 45-55 deg and saturated, and 4 of 5 launcher flights passed
  0.8-1.9 m low; at 0.9 (a 7.4 m/s^2 push) nothing saturated outside the steep geometry. Judge the
  plant by (IMU specific force along the axis + coeff x v_up^2) against the command, never by
  |a| / command. Test: `test/controller_axis_drag_test.cpp`.
- Node plumbing: `leso.*` parameters -> `leso::LesoParams` -> `leso_.setParams(p)`, which
  MUST run after every `p.*` assignment. **`declare_parameter` defaults override the struct
  defaults** whenever a profile omits a key — keep them equal
  (`test/leso_params_consistency_test.py`, static: the declared defaults, every declared parameter
  read, every profile key declared, the launch block, the harness profile, the mission script's
  writes, the single-backend node's invariants, the debug array layout; the one group declared at
  the profile's values rather than a struct's is the boost's six `launch.*` keys, the launch block's
  five quarantine keys (2026-12-18) are declared like the controller's, 0 = the law as before, and
  the ground-launch gate reaches the observer only through `LesoStack::reset`'s second argument,
  taken from the landed state before that reset).
  `[LESO-CFG]` in the node log is the effective configuration (`Rwin=` the range smoother's window,
  `imgFloor=` the image cap's floor, `launchV=` the quarantine speed ceiling, `termR=` the
  terminal floor's range gate, `imgSlope=` the image cap's slope; it ends `... axLos=<0/1>
  axFrac=<x.xx> drg=<x.xxxx>`, the startup test pins that tail; no width is printed);
  The diagnostics array (`leso.debug_topic`: `/fpv/leso/debug` in the simulator; empty in this
  profile, so the vehicle publishes none) carries 90 values per control tick; where it is published,
  the node logs an ERROR (at most once per 5 s) when it is not `kLesoDebugValues` long: read the
  simulator's first flight of a build for "LESO debug array has".
- **The controller's range-keyed laws** (`LesoInput::range_valid`,
  `test/controller_scale_free_test.cpp`): every range gate reads the
  scale-free range - turn-radius cap, terminal tilt relax, arrival envelope - and no pixel
  threshold gates anything: the terminal speed floor's gate is `controller.terminal_speed_range`
  (44 m in the profile) in place of a pixel threshold; the image speed cap is
  `max(controller.visual_speed_floor, controller.visual_speed_slope x R_sf)` while the range is
  known. While no range is in hand - the observer's launch quarantine, or none measured since -
  the speed demand is capped at `controller.quarantine_speed_ceiling` (20 m/s) and the caps wait;
  the axial law's speed floor is `controller.axial_speed_floor_frac` (0.9 in the profile; 0 = the
  law's scene-adaptive 0.88 / 0.82 / 0.8).
- **Accuracy, and what it costs** (flights and recordings of 2026-12-21, on this observer stack;
  `doc/leso_dev_plan.md` "P8"): `R_sf / R` is `(Vc_own / Vc_true) / (eta / eta_true)`. Median by
  true range on the acceptance and fast geometries: 0.75-0.92 at 80-35 m, 1.05-1.09 at 25-8 m,
  and 1.5 at 35-25 m, where the expansion dips to 0.65-0.9 of the truth for half a second (the
  width-based estimator this stack replaced did the same; it only scheduled gains there). The
  hover handover reads 0.76-0.91 throughout (`Vc_own / Vc_true` 0.74-0.83: the target closes), the
  user geometry 1.9 at 25-15 m (its closing speed sits near the 6 m/s measurement floor). p10-p90
  about +-25 % around those. The range-keyed gates therefore fire 4-6 m from where the width-based
  range put them. Wider smoother windows did not remove the dip (`analysis/sf_window.py` in the
  evidence directory). `R_sf` serves soft laws and gates with margin only - nothing divides by it
  or uses it inside 5 m. Measured when the stack took over from the width-based backend (P8,
  2026-12-21; the batches of the changes since are in `doc/leso_dev_plan.md`, P9-P15): the
  six-scenario batch 18/18 hits, 18/18 returns, all six passed (that backend 17/18), flown with the
  yaml's own 0.8 m prior. Interleaved against it (prior 1.3 m) both arms hit on every one of 24
  pairs; the pre-strike miss median was 4 cm wider on the acceptance geometry (7/7 pairs), within
  noise on fast, handheld and hover, 9 cm and 19 cm narrower on latch and user. With a wrong prior
  the width-based backend degraded (acceptance: 0.17 m at the right prior, 0.41 m at 0.54x, 1.05 m
  and a miss at 0.35x, 0.32 m at 2.2x; user: 3 misses in 4 flights) while the width-free node, fed
  the same priors, hit every flight.
- **Limits**: a mission triggered in the air while moving has an unknown initial velocity
  (the strapdown own velocity starts at zero at the trigger): `R_sf` forms only once the
  closing speed passes 6 m/s and is then off by the initial velocity's component along the
  sight line (the bearing-rate law has the same blind spot). The bench profile
  (`config/bench_rig_params.yaml`) carries no `leso.*` block: every key it does not carry - the
  whole observer block, the from-rest settings, the image cap, the quarantine ceiling, the bank
  taper - runs at the node's declared defaults (wo 15, N 5.5, a_lat_max 12, `quarantine_s` 0, bank
  taper 20/45, image cap and quarantine ceiling off, `controller.ground_launch_pn` on), not the
  main profile's values; its header lists them.
- `config/interceptor_params.yaml` is the REAL machine's profile since 2026-12-07:
  `leso.*` and the controller keys in it are the control parameters the AirSim mission
  flies. Since 2026-12-14 (user decision) the mission script does not tune the nodes: this file
  is the only source of the interceptor's tuning and `apm_bridge/parameters/sitl_parameters.yaml`
  of the bridge's (gimbal mount, travel, AIM, MISSION window, tracking loop), and the static test
  checks, whenever `betaflight/` sits next to the workspace, that the mission script's
  `apply_interceptor_profile` writes nothing but the simulator's values. (Until then it rewrote
  the leso block, the gimbal window, the heading-rate limit and more from its own code - and wrote
  a tracking loop of the bridge's too, 140 deg/s with no feedforward against the vehicle's 600 and
  1.0, which is how the simulator stayed healthy while the vehicle could not track below its AIM
  line.) Not the same on the two sides, by design: `camera.*` and `imu_bias` (the vehicle's: real
  camera intrinsics, calibrated accelerometer bias) and what scales with the mission or the
  target - `controller.v_des`, `leso.aim_drop_m` (where the hit point sits below the box). A
  simulator must not inherit those: the AirSim mission (`betaflight/src/test/sitl/airsim_intercept_mission.py`)
  reads the profile under `interceptor_node`, launches `launch_interceptor.py`, waits for
  `Interceptor node ready`, and writes nine keys into the profile it generates - `imu_bias` `[0, 0, 0]`,
  the simulator camera (`camera.width_px`, `camera.height_px`, `camera.fov_deg` from
  `--img-w/--img-h/--hfov`), `controller.v_des` (`--guidance-speed`),
  `controller.axis_drag_coeff` (the simulator plant's), `leso.debug_topic`, `leso.aim_drop_m`
  (the balloon's) and `controller.standing_start` for a scripted hover handover - and nothing else;
  `launch_interceptor.py` zeroes `imu_bias` for `use_simulation:=true`, and the ROS harness runs
  on a frozen copy of the 2026-12-07 profile, `config/harness_params.yaml`
  (`run_scenario.sh`, `run_one.sh`, `sweep_fov.py`; the simulator's image model reads it through
  `--node-params`; alone of the three it still carries `physics.drag_coeff`, which only the
  harness's plant reads - the node does not declare it). What scales with the CAMERA is written
  camera-independent and derived by the node: `controller.visual_speed_slope` is the image cap per
  metre of range ((m/s)/m), applied to the scale-free range directly.
  Per-run overrides: `betaflight/src/test/sitl/airsim_intercept_mission.py --param k=v`.
  `airsim_scenario_batch.py` recognises the interceptor by its binary name, `interceptor_node`.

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
| `src/interceptor_node.h` | Node class declaration (members, nested cache/sample structs) |
| `src/interceptor_node.cpp` | Node method definitions + `main()` |
| `src/utils.h` | MissionStateMachine, fixed-size Eigen aliases, `clamp` (header-only) |
| `src/guidance_limits.h` | `pixelToLosNav`, axial-speed / terminal speed floor / fly-through-anchor helpers (header-only) |
| `src/imu_strapdown.h` | gyro attitude integration (header-only) |
| `src/camera_pose_history.h` | timestamped camera orientation buffer (header-only) |
| `src/attitude_increment_inserter.h` | simulator attitude increments inserted at their own time (header-only) |
| `config/interceptor_params.yaml` | Runtime parameters - the REAL machine's profile (see "The guidance") |
| `config/harness_params.yaml` | The ROS harness's frozen profile (the values of 2026-12-07, before the real machine's went in) |
| `config/bench_rig_params.yaml` | The bench rig's profile (a copy of the main profile as it was before 2026-12-07 + rig overrides; keys it does not carry run at the node's declared defaults) |
| `prototype/ros2_sim_node.py` | ROS2 harness driving the real C++ node (incl. simulated radar relay) |
| `prototype/sim_test_leso.py`, `prototype/leso_core.py` | The 2026-11 pure-Python design of the observer, closed loop (not a mirror of the C++ stack) |
| `prototype/run_scenario.sh` | One-shot scenario runner: launches the node, drives it, prints the summary |
| `test/guidance_chain_test.cpp`, `test/guidance_chain_golden.h` | Bit identity of the observer stack and the controller on five synthetic engagements in closed loop, through a restatement of the node's leso glue (what the restatement leaves out is listed in the test's header), against tables recorded from commit 2f012bd |

## Pitfalls

- `use_simulation` defaults `False` in the launch — verify before sim runs
- Radar relay is OFF unless `radar.enable` / `launch_interceptor.py use_radar:=True`; never flown
  with this guidance (ROS harness only)
- The measured sight line is only as good as the focal length (`cam_fx_`, from `camera.intrinsics`, else from
  `camera.width_px` and `camera.fov_deg`): it turns pixels into angles, and the controller's FOV
  half-angles come from it (the observer stack reads the box size in pixels, a growth rate that is
  the same at any pixel scale). The launch defaults carry the REAL camera (1920x1200 / 71.51°, 2026-12-07);
  `airsim_settings.json`'s camera "0" is 1536x960 / 72° — a focal error corrupts the
  sight line. For an AirSim run the mission writes the simulator camera into the node's profile;
  the bridge (`sitl_parameters.yaml`) and the tracker carry their own copy of it. Align them
  before any AirSim run.
- `Eigen` is not declared in `package.xml` — rosdep won't install it; manual system install required
- AirSim LESO facts (2026-11-25 recordings): the FC accel-fused attitude is 5-9 deg nose-up
  during the dive, so run `estimation.gyro_attitude_during_mission: true` for strapdown;
  the balloon's bbox centre is ~0.40 m above the pawn origin the mission scores (camera
  0.3 m fwd / 0.2 m up) -> `leso.aim_drop_m` 0.20; the raw body-up specific force is only
  ~0.71x of the commanded collective thrust, which is AirSim's axial aerodynamic drag (the
  `motor_parameters` chain itself delivers 1:1); the mission samples truth at ~15 Hz, so the
  scored distance overstates the closest approach by 0.1-0.5 m at 20-25 m/s (report also
  carries `closest_distance_interp_m`).
- Never run `run_scenario.sh`, `colcon build`, or edit the mission script while an AirSim
  batch is in flight: the harness pkills every interceptor node, a rebuild swaps the binary
  under the running batch, and the mission script is re-read per flight.
- Acceptance-scenario launch timing: the launcher is released on the first interceptor control
  command (user decision 2026-11-26). Since 2026-12-04 that first command is the held boost's -
  thrust_g along the body axis at zero body rates, for every launcher (user
  decision "一律使用有保持助推", which supersedes the earlier `launch.attitude_hold false` for the
  AirSim tray; `--launch-attitude-hold` is gone) - and the guidance's pitch-over starts when the
  accelerometer shows the craft free: on the unlatched tray at lift-off. Keep the mission script's
  `--launcher-release-delay` at 0 in the acceptance scenario. The rate hand-over ramp
  (`control.launch_rate_delay_s` / `launch_rate_ramp_s`) is gone with the unheld boost: 0 in every
  profile, it doubled the slide back down the tray, and with the hold it would have scaled the
  hold's own correction.
- Launch boost in AirSim (`Launch boost ended ... by the latch release` in interceptor.log; in a
  recording `imu.csv` az against `leso.csv` d65). What to know:
  - A ground launch is recognised only if the bridge's landed state says ON_GROUND at the trigger.
    When the bridge's landed detector says IN_AIR while the craft is armed and parked on the
    launcher, no boost, no hold and no ground-launch lateral settings are armed, and the craft
    leaves the pad rotating under the guidance's first command: 5 of 13 launched flights in the
    user's 2026-12-04 morning runs, 5 of 79 in the batches of 2026-12-07 (user scenario 3 of 17).
    Cause, found 2026-12-08: the simulator profile's airborne threshold (0.1 m) sat inside the
    barometer noise (0.23 m per 20 Hz environment frame, 0.11 m after the 20-frame EMA and again in
    the single-frame ground reference) plus the launcher's tracking after arming (2-6 cm), and the
    frame-to-frame vertical speed kept IN_AIR until disarm. Fixed in the bridge (`landed_state.h`,
    apm_bridge README "Landed state"): threshold 0.5 m, 100-frame EMA, 0.3 s speed window. Nothing
    can force the verdict (a `launch.force`-style parameter was proposed and not built). Count
    `Ground launch detected` per interceptor.log in every batch and void the flights without it;
    when one is missing, the node's `Landed state at the trigger:` line and the bridge's
    `Tracker Triggered : MISSION` line say what the detector saw.
  - The AirSim latch stand-in is a timer (`--launcher-release-delay`), not a force threshold: at 0.5
    it opens with the motors still spooling (actual thrust ~1 g; the commanded one is 4 g). On the
    unlatched tray (delay 0) the craft sits until the ramping thrust carries it: the boost ends at
    lift-off: 2026-12-04, t+0.26-0.28 s after MISSION at 45-50 deg launch axes, with the craft
    8-13 cm down the tray slope and 5-60 mm off it (the pitch-over then reaches 100 deg/s).
    With the 0.5 s stand-in the boost ends at t+0.58-0.61 s.
  - From the handover the thrust axis is 1.5 deg off the launch attitude after 20 cm of travel and
    4.5 deg after 40 cm (latch flights): compare with the real launcher's guide length.
  - Judge the launch phase with `tools/airsim_diag/launch_health.py` (jam <= 48 ms, snap < 500
    deg/s, attitude error < 5 deg at +1..+6 s) and the interceptor.log line above. The jam metric is
    blind while the boost holds (the commanded rate is ~0 by design): `gyro_holds.py --min-ms 10`
    and `jam_scan.py` cover it, and the supervisor does not report launcher collisions below 1 m.
  - The boost that ended at a speed instead of the release (the rule before 2026-12-03) kept pushing
    0.25 s along the 47 deg launch axis after the latch opened: +5 m/s horizontal, a 5.1 s engagement
    (against 6.8 s), 4.6 m of cross-track when the observer took over and a 1 s near-zero-thrust
    phase - 1.0-1.4 m misses, 1 hit in 12. Ending it at the release: 16/16 hits, pre-strike miss
    0.02-0.31 m (median 0.11).
  - Do not cap `physics.v_climb` lower for it (10 m/s: 0/3, 1.4-1.6 m low at the pass).
  - Real launcher: the speed fallback keys on the strapdown velocity, which has no at-rest clamp -
    under strong latch vibration a rectified accelerometer bias could walk it to exit_speed inside
    max_duration. Every real launch must end `by the latch release`; `by the fallback speed exit`
    while the craft is still held is that signature (the fix would be to freeze the strapdown
    integration while the landed state says ON_GROUND and the detector has not fired).
- After a balloon strike at these speeds (17-19 m/s) the simulator's collision response spins the
  body to 40-60 rad/s and it ends up inverted, with saturated guidance commands for 0.8-3.1 s; the
  craft falls 20-45 m before the one-key RTH takes over. If RTH engages below ~5 m it flies home low
  and lands on the ground beside the launcher (0.7-1.0 m from home, height -2 m): the script reports
  `RTH FAIL: disarmed before home landing`. Both launch modes (2026-12-03: 5 of 16 latch launches, 2
  of 9 acceptance flights); clusters by chance (4 of 5 in one batch, 0 of 4 in the next). Not a
  guidance or launch problem: look at `cmd.csv` (saturated rates), `imu.csv` gyro and the console's
  `RTH t+0.0s ... alt` line.
  Launch-phase attitude failures (FC attitude 8-52 deg off for the rest of the
  flight) come from the simulator side of the chain, not from the timing: diagnose with
  `tools/airsim_diag/launch_health.py` and `gyro_holds.py`, fix in the simulator/FC, never by
  re-timing the launch.
- UE memory: the off-screen editor grows ~50 GB over a day; restart it (with the ABSOLUTE
  path to Blocks.uproject) before long batches, or balloon staging starts failing.
- The SITL controller's gyro standing still while the body turns (the "launch jam", solved
  2026-11-27): not the simulator - its frames carried the right twist throughout - but the
  simulator controller's scheduler starving its gyro, filtering and PID tasks for 30-800 ms
  after one scheduler pass that took more than about two gyro periods (the motors hold
  their last outputs, every other task keeps running). Dozens of times per flight, fatal when
  one hit the launch. Fixed by the gap guard in `betaflight/src/main/scheduler/scheduler.c`,
  a fallback that only acts when the realtime tasks are a period late (simulator builds
  only; the earlier 8-46 deg launch attitude errors were this too). If it recurs:
  `tools/airsim_diag/gyro_holds.py <run>` lists the holds, and with `SITL_SCHED_TRACE=5` in
  the batch's environment `tools/airsim_diag/sched_trace.py <run>` shows the controller's own
  traces, each checked against its reported gyro; `SITL_SCHED_GUARD=0` reproduces the old
  behaviour (the controller writes both settings into sitl.log). The simulator attitude increments (next
  bullet) never fired for it: in 120 acceptance flights the plugin's twist never lagged its
  attitude in the launch window.
- Simulator attitude increments (2026-11-26): when the simulator moves the body without a
  twist (a kinematics lock or a teleport; so far only when injected) the AirSim plugin sends
  a DATED rotation and the controller inserts it into its attitude at that time (its `att_us`). This node must
  do the same in its strapdown attitude: `AttitudeIncrementInserter`
  (`src/attitude_increment_inserter.h`) inserts each one between its own gyro steps, at the
  time of its stamp, whenever the message arrives. Never right-multiply it onto the current
  attitude: a rotation vector belongs to one instant's body axes, and in a roll-pitch launch
  manoeuvre that leaves degrees behind (2.6 deg for a 60 deg step at 200/250 deg/s). Outside a
  mission the node follows the controller attitude, which already contains it. The strapdown
  attitude is re-seeded from the controller at mission start: an increment heard BEFORE the
  seed frame is in that attitude (dropped), one heard after it is not (inserted) - the
  controller applies an increment, then builds the IMU frame that contains it and announces
  it just before that frame. The node therefore does not seed within 20 ms of hearing an
  increment (`kIncrementTransitS`), so "heard before" cannot be a delivery re-order. The
  controller dates increments with its own attitude task's clock, off the IMU grid: a
  date inside an integration step splits that step (`onStep` takes the rate and dt).
- Bridge time stamps in simulator sessions (2026-11-26, review finding): the bridge client
  maps the first 4 bytes of a telemetry frame onto the host clock and runs its "timeline went
  backwards = FC reboot" test on it. The motors frame 0x13 starts with motor data, so with
  `custom_link_motors_stream` ON the time-sync model was reset by every 0x13 and every ROS
  stamp was the arrival time. Fixed in `apm_bridge` (`custom_link/frame_time.h`: only frames
  that start with `ts_us` are mapped). If IMU stamp spacing looks like arrival jitter again
  (std ~0.6 ms on a 5.4 ms period) or the bridge log never prints `Custom link: rtt`, that
  is this bug, not the FC.
- Every box is de-rotated with the `/fpv/gimbal` stream at the box's stamp, in AirSim as on the
  vehicle: no tracker publishes a camera pose with its boxes. Until 2026-11-30 the AirSim
  tracker published the image's true capture pose (`/fpv/bbox_camera_pose`) and this node
  preferred it. That was added on 2026-11-26 because the simulated camera "dragged" (the
  bridge set a body-relative camera pose from a body pose read ~24 ms before render), so the
  slerped stream pose put 1-2.4 deg one-frame jumps into the raw line-of-sight elevation.
  Since 2026-11-27 the simulator has a gimbal plant (`~/Documents/AirSim/settings.json`, camera
  `Gimbal.ServoTimeConstant: 0.02` s; the bridge sends world orientations) and the drag is gone
  (image offset's lag behind the pitch rate ~20 ms -> ~0, `tools/airsim_diag/camera_drag.py
  <run>...`). The two paths then sit within 0.06 deg (median) / 0.2 deg (p90) of each other.
  The capture pose is a path the vehicle never takes, so it was removed (the publisher in
  airsim_tracker, the subscription and `cameraPoseForImage` here) - and it had never been
  used for every box: its message reached this node after the box for about 20% of the valid
  boxes, which took the stream anyway. Do not read the old node log line "N boxes with their
  own pose, M from the /fpv/gimbal stream" as valid boxes only: M counts the empty ones too.
  No difference of the two paths was found on the collision-free pass (10 flights on the
  stream alone within 0.02 m of 10 on the old path). `tools/airsim_diag/bbox_pose_compare.py`
  measures the two poses apart on recordings that still carry the topic. A settings file
  without the plant key, or a plugin built before that date, brings the drag back - and now
  straight into the measurement.
- **A hit strikes the balloon, and the "closest approach" is measured after the strike.** The
  interceptor arrives at 17-19 m/s climbing from below and hits the underside of the balloon's
  collision hull about 0.74 m from its truth origin; the impulse takes 3-19 m/s and the climb
  away, and the quad keeps moving under the balloon while the distance keeps shrinking for
  another ~0.15 s. The recorded closest approach (200 Hz minimum, `summarize.true_cpa`) lies
  after that in ~80% of hits, so for hits `cpa / up / behind / cross` describe the collision
  response - about 0.6-0.7 m with a -0.5 m "lateral offset" - not the guidance. The pass
  itself is `miss / miss_up / miss_cross / miss_behind` (`summarize.contact_geometry`: last
  truth sample before the strike, relative position and velocity carried straight on):
  median 0.16 m, p90 0.29 m, max 0.41 m over 235 hits (2026-11-27..30), 0.12 m above and
  0.07 m to one side of the truth origin. `ab_summary.py` shows both; everything reported as
  "过靶高度偏差 / 横向偏差 / 最近距" before 2026-11-30 used the post-strike figures and
  needs reading again (found by an independent audit; e.g. the "cap lowers the height offset
  by 0.1 m" was the cap changing how often the minimum lands before the strike). The
  mission's own scored distance (15 Hz samples, the hit criterion) is the same kind of
  number: fine as a hit test, not as a measure of accuracy.
- The rest of the drag (2026-11-27, later the same day): with relative poses the simulator formed
  the camera's target from the airframe pose when the call landed while the bridge had computed
  it from a pose read 10-15 ms earlier (+5 ms median, upper quartile +12 ms). The bridge's
  MISSION/HORIZON now send world orientations instead (`airsim.world_orientation_commands`, on
  in `sitl_parameters.yaml`; lag -2.6 ms, quartiles -2.8..-2.2, `gimbal_world_orientation_test`
  in apm_bridge). It needs the simulator plugin with the RPC `simSetCameraOrientationWorld` -
  the bridge log then says `AirSim gimbal API: simSetCameraOrientationWorld failed: ... could not
  find function` and the `/fpv/gimbal` stream stops: update the plugin (cosys_airsim
  `docs/betaflight_sitl.md`, "Rebuilding": the RPC lives in the prebuilt `libAirLib.a`) or set the
  parameter to false. After changing the camera path, plugin or bridge, run
  `tools/airsim_diag/camera_command_check.py` (paused, frame by frame).
- A mission that aborts before arming with `launch surface not reached safely` (1 of 532, run
  `plant2_capoff_r25`, 2026-11-27) was a simulator race, not the launch: the placement teleport
  (`simSetVehiclePose`, 30 m above the surface, the vehicle must land on its own collision)
  landed between the two halves of the simulator's tick, so the pawn was moved by a SWEEP from the
  spawn point - blocked by the underside of the launch structure - instead of being teleported.
  The physics pose fell through the surface (ground contact is reported by the pawn). Fixed in
  the plugin (`MultirotorPawnSimApi`, `pose_word_`); `tools/airsim_diag/teleport_race_check.py N`
  repeats that teleport at the worst moment on demand (old code 0 of 2 landed, new code 3 of 3).
- `tools/airsim_diag/` — record (all streams + 40 Hz truth) -> analyse -> replay through the
  real `leso::LesoStack`. Use it before tuning anything.
- The simulator's camera is semi-strapdown like the vehicle's (2026-12-29): in MISSION the bridge's
  AirSim gimbal takes the tracking loop's pitch rate, expresses the camera's world orientation
  relative to the body, keeps only the pitch joint angle and rebuilds a pure joint rotation
  (`apm_bridge/src/airsim_gimbal.cpp`), so the camera's azimuth follows the body's roll and yaw; only
  the elevation is stabilised. The statement in `doc/leso_dev_plan.md` (P9) that the simulator's
  camera yaw is world-stabilised is wrong (noted there): the 2026-12-29 morning acceptance
  batch's `peak_midcourse_camera_error_deg` is 7.7-23.3 deg (acceptance and user geometries). AirSim does exercise the roll-to-azimuth
  coupling.
- Rotations join the body rates in the BODY frame. The first version of the camera-azimuth hold
  added its thrust-axis part as the world vector `z_meas * rate` to the body rates, which reads as a
  pitch-like turn of `rate x sin(tilt)` that moves the thrust axis (2026-12-29; found by
  `test/controller_camera_hold_test.cpp`, refused by the static test since). One wave of A/B was
  flown on that build before the unit test existed and was voided: land the unit test of a new term
  before flying it, and read a smoke flight that shows no effect of the new term as a defect until
  the unit test says otherwise.
- The simulator's yaw rate loop is P-only (`p_yaw` 10, `i_yaw` 0): it realises 71-74 % of a body-yaw
  command of 1-2 rad/s and lags it (node log, 2026-12-29), where the vehicle's loop (p 28 / i 46 /
  f 84) would not. Anything that needs the body to yaw under-delivers in the simulator.
  `airsim_scenario_batch.py --extra=--fc-cli --extra="set p_yaw = 28"` (one token per line)
  provisions the vehicle's loop for a flight.
- The closed-loop bench (`test/attitude_decoupling_bench.cpp`) ranked the thrust-axis rotation first
  and the flights did not confirm it: its camera joint tracks the target's elevation with a 0.02 s
  lag where the bridge's loop takes about 0.5 s, and its tracker has no sensitivity to image roll.
  Read its tables as ratios between arms, and check the arm that is supposed to change a quantity
  with a recorded flight before spending a wave on it.
- Pointing is not what limits the pre-strike miss (2026-12-29). With the camera error cut 40-60 % in
  three geometries the hits and the miss did not improve; the base law's own lateral miss is a lead
  deficit - it passes behind the balloon in 28 of 30 flights (median 0.06 / 0.21 / 0.85 m along the
  balloon's velocity in the acceptance, user and hand-held 10 m @ 6 m/s geometries). A better camera
  error is worth reporting as pointing, not as guidance.
- The tracker's box lags the true pixel by about 55 ms (a first-order fit on a full-rate recording,
  2026-12-29), so wherever the pixel speed is changing the measured LOS rate is biased
  (`observer_error.py`, `activation_transient.py` in the evidence directory): when two arms differ in
  what the observer reads right after its activation, look at the pixel speed before the law.
- The thrust-azimuth budget in `compute_control` (`sin_pitch > 0.75`) never engages in these
  engagements: the vehicle flies nose-up (the truth's body x points 20-33 deg up after the observer's
  activation), so `sin_pitch = -R_b2n(2,0)` is negative. Do not read the heading error as eating the
  lateral authority through it.
- The node's azimuth is the ENU one, from east towards north (`atan2(north, east)`): with the balloon
  due north of the launcher the node logs `az=1.6`. An analysis script that takes it from north
  reads a 90 deg error.
- The joint angle, not the camera's world elevation, is what a pitch-only gimbal can correct.
  Under a body rotation about the thrust axis the camera's elevation changes while its axis stays
  on the plane's nearest point to the sight line: no joint motion helps, and a law that feeds the
  elevation change forward fights the right target. The camera error has three parts
  (`airsim/pointing_parts.py` in the evidence directory of 2026-12-29, on `trajectory.csv`'s
  `cam_q*` columns; `synth_pointing_parts.py` checks its formulas on known geometries): `joint`,
  the target's row offset in the image - the only part a pitch joint corrects, zero with the row
  centred whatever the roll; `out`, the sight line's angle off the joint plane - the column
  offset, the body's to carry; and the world elevation / azimuth difference, a split of the total
  that mixes the two whenever the image is rolled (with the sight line 15 deg off the plane and
  the image rolled 30 deg, the plane's nearest point sits several degrees off the sight line's
  elevation with the row error at zero: `el` is not the joint's part). Read `joint` and `out` for
  what each axis still owes; `el` / `az` only against the field of view.
- A camera law that nulls an image offset through a tracker asks for image motion: gain x offset is
  the speed at which the target moves in the image, and a tracker follows only so fast. Past its
  limit the box stays where it was, the measured sight line turns with the camera, the feed-forward
  reads that as target motion, and the command carries the camera away. The simulator's nanotrack
  lost the balloon at a sustained 35-50 deg/s of it (2026-12-29: gain 6 on a hand-held launch's 8
  deg row offset, camera 60 deg off in 2 of 6 flights; gain 3 at 27-35 deg/s did not). The
  signature in the tracker's log is `YOLO detection jump` with the tracked box and the detector's
  box far apart, then `Target lost`; the node's `gcmd` line shows `elRef` rising with the camera.
  `gimbal.error_rate_max` bounds that term alone; the vehicle's limit in pixels per second is not
  measured. Read the tracker's log before blaming a law that runs through it.
- Which law ran is in the bridge's log, not the node's: `executing the guidance node's rate command`
  on every change to the command, `... is invalid (valid = false); own LOS law` when a command
  arrived and was not valid, `no fresh rate command ...; own LOS law` when none arrived. Before the
  reason was logged (wave 7) a tracker dropout and a stopped stream read the same. When no command
  was ever executed, neither line appears at all: a post-flight check must look for the presence of
  `executing`, not the absence of `own LOS law`.
- `trajectory.csv` ends with `cam_qx..cam_qw` (the camera's orientation, camera -> world x y z w;
  47 columns, `TRAJECTORY_COLUMNS` in the mission script). Append only after `cl_abort`: analyses read
  the first 43 by position.
- `--param name=value`, never `name:=value`: the mission script splits on `=`, so `:=` writes a key
  `name:` that the node does not declare, the node ignores it silently, and the arm flies the base law
  under its own label (2026-12-29: the design said `:=`; a critic caught it before a batch). Check the
  first flight of each arm: the parameter in `report.json`'s `param_overrides`, the feature's own log
  line in `mission/interceptor.log`, and for the bridge the `executing ...` line in
  `mission/bridge.log` (`airsim/check_arms.py`).
- The total camera error cannot see a change in the elevation channel: in the user geometry the
  elevation error is about 1.5 deg against 12-14 deg of azimuth error, and 12 pairs detect 0.44 deg
  of the total. Measure the part.
- The two executors differ at the MISSION window bound: the simulator pins the joint and the camera
  follows the body's pitch (body-locked), the vehicle holds its world orientation with the rate at
  zero. Elevation errors at the bound in the simulator are not the vehicle's.
- On the real gimbal the bridge sends STOP on exit; afterwards `gbc_stat` reads 2 and nothing is
  executed until a START. The bridge publishes `/fpv/gimbal` only while the FC attitude is fresh
  (200 ms): a bench harness that stops feeding the fake FC sees the pose stream stop.

## LESO diagnosis tooling

See `tools/airsim_diag/README.md`. `batch.sh <tag> <N>` flies N recorded flights;
`summarize.py <tag...>` tabulates scored / interpolated / true closest approach with exact
Clopper-Pearson lower bounds; `replay_leso.cpp` replays a recording through the real
observer stack (`leso::LesoStack`) so a change is judged on the same flight.
The debug array (`leso.csv`, `d0..d89` by position): `d34..d40` and `d75` are NaN since
2026-12-28 (the positions of the former estimator's states and of the size Kalman filter's
expansion, kept so nothing later shifts); `d86..d89` are the scale-free range's flags, the
bearing's source and whether an expansion fit exists.
`attitude_error.py <run...>` shows what a step of the TRUE attitude (a launcher snap, or one
injected with `airsim_intercept_mission.py --truth-snap T:ROLL:PITCH:YAW`) did to the
controller's and to this node's attitude, and how fast the simulator's correction healed it;
`launch_health.py <run>` is the launch-phase check (stalls, true attitude snaps, droop).
