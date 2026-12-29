#!/usr/bin/env bash
# Run one harness scenario end-to-end: launch the C++ node, drive it with the ROS2 sim
# harness, then tear both down. Logs land in /tmp/interceptor_<scenario>.node.log.
#
#   ./run_scenario.sh nominal
#   ./run_scenario.sh radar_reintercept radar_reintercept_enable:=true   # override a launch arg

SCEN="${1:?usage: run_scenario.sh <scenario> [node_param:=val ...] [extra sim args...]}"
shift || true
# Leading key:=val args are forwarded to `ros2 launch` as node-param overrides (the launch args
# declared in launch_interceptor.py, e.g. radar_reintercept_enable). The first arg without '='
# starts the sim args (everything after is passed to ros2_sim_node.py). The caller's
# extra_params:= is kept apart so that it can be merged after the scenario's own (below).
LPARAMS=""
CALLER_EXTRA=""
while [ $# -gt 0 ]; do
    case "$1" in
        extra_params:=*) CALLER_EXTRA="$CALLER_EXTRA,${1#extra_params:=}" ;;
        *=*) LPARAMS="$LPARAMS $1" ;;
        *) break ;;
    esac
    shift
done

WS=/home/nick/workspace/fpv_ws
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

# The harness profile. config/interceptor_params.yaml is the REAL machine's profile since
# 2026-12-07 (the AirSim control parameters, the real camera, the calibrated imu_bias); the
# scenarios were tuned and validated on the values that file carried before, so they
# run on a frozen copy of it: config/harness_params.yaml (ideal detector, 1.5 px noise; the
# deployed hardening in the real machine's yaml once took orbit_fast from 5/5 to 0/3:
# doc/leso_dev_plan.md, P4 续 item 4). The simulator's image model (ros2_sim_node.py) reads the
# same file through --node-params. A caller's own profile (parameters:=...) replaces it.
HARNESS_PARAMS="$WS/src/drone_interceptor/config/harness_params.yaml"

# Radar scenarios (name starting with "radar"): the launch file OVERRIDES radar.enable with the
# use_radar launch arg (default False), so the node needs use_radar:=true whatever the profile
# carries. Non-radar scenarios never publish a track, so the node stays pure-vision for them
# (exercises the no-radar path).
case "$SCEN" in
    radar*) LPARAMS="$LPARAMS use_radar:=true" ;;
    # High-pitch scenarios of the quaternion attitude layer: raise the thrust tilt cap past the
    # flight 65/68 deg envelope to the missile-mode/bench 95 deg (the yaml keeps the flight
    # profile; the real rig/bench brings its own profile). No radar in the bench scenarios
    # (keep the bench chain minimal - pure vision).
    rig_*) LPARAMS="$LPARAMS extra_params:=physics.max_tilt_deg=95.0,physics.max_tilt_terminal_deg=95.0,controller.a_lat_tilt_start_deg=50.0" ;;
    dive) LPARAMS="$LPARAMS extra_params:=physics.max_tilt_deg=95.0,physics.max_tilt_terminal_deg=95.0" ;;
esac
# One parameters file and one extra_params for the launch. ros2 launch keeps only the LAST
# extra_params:= of a line, so the scenario's token and the caller's are merged here, the
# scenario's first: launch_interceptor.py's _parse_extra_params keeps the last value a key
# is given, so where both set a key the caller's wins.
REST=""
SCEN_EXTRA=""
NODE_PARAMS="$HARNESS_PARAMS"
for token in $LPARAMS; do
    case "$token" in
        extra_params:=*) SCEN_EXTRA="$SCEN_EXTRA,${token#extra_params:=}" ;;
        parameters:=*) NODE_PARAMS="${token#parameters:=}" ;;
        *) REST="$REST $token" ;;
    esac
done
EXTRA="${SCEN_EXTRA}${CALLER_EXTRA}"
[ -n "$EXTRA" ] && REST="$REST extra_params:=${EXTRA#,}"
LPARAMS="$REST parameters:=$NODE_PARAMS"
NODE_LOG="${TMPDIR:-/tmp}/interceptor_${SCEN}.node.log"
SIM_LOG="${TMPDIR:-/tmp}/interceptor_${SCEN}.sim.log"
rm -f "$NODE_LOG" "$SIM_LOG"

ros2 launch drone_interceptor launch_interceptor.py \
    use_simulation:=true $LPARAMS >"$NODE_LOG" 2>&1 &
LAUNCH_PID=$!
sleep 4

# the simulator's image model must use the camera and physics of the profile the node runs on
python3 "$WS/src/drone_interceptor/prototype/ros2_sim_node.py" --scenario "$SCEN" \
    --node-params "$NODE_PARAMS" "$@" >"$SIM_LOG" 2>&1
SIM_RC=$?

kill -INT $LAUNCH_PID 2>/dev/null
for _ in $(seq 1 20); do kill -0 $LAUNCH_PID 2>/dev/null || break; sleep 0.25; done
kill -KILL $LAUNCH_PID 2>/dev/null
pkill -f 'drone_interceptor/interceptor_node' 2>/dev/null   # the installed path: also a stale node of the old name
wait $LAUNCH_PID 2>/dev/null

echo "=== sim rc=$SIM_RC | logs: $NODE_LOG $SIM_LOG ==="
cat "$WS/src/drone_interceptor/prototype/ros2_sim_${SCEN}_summary.txt" 2>/dev/null
